#include "RoadBinary.hpp"
#include "../road/NodeMarkings.hpp"
#include "../debug/DebugLog.hpp"
#include <array>
#include <map>
#include <set>
#include <limits>

namespace
{
	constexpr uint32 kMaxNodeCount              = 2'000'000;
	constexpr uint32 kMaxEdgeCount              = 2'000'000;
	constexpr uint32 kMaxAttachmentPerNode      = 512;
	constexpr uint32 kMaxSignalPhaseCount       = 128;
	constexpr uint32 kMaxConnPerSignalPhase     = 2048;
	constexpr uint32 kMaxLanePerEdge            = 64;
	constexpr uint32 kMaxPartPerEdge            = 256;
	constexpr uint32 kMaxSignPerEdge            = 256;
	constexpr uint32 kMaxRoadObjectCount        = 1'000'000;
	constexpr uint32 kMaxRouteCount             = 200'000;
	constexpr uint32 kMaxRouteEdgeCount         = 200'000;

	// v18〜24 の既存 1 バイトを維持する。未使用だった上位ビットがゼロなら PC・標準。
	constexpr uint8 kChangeRight = 1 << 0;
	constexpr uint8 kBidirectional = 1 << 1;
	constexpr uint8 kTimber = 1 << 2;
	constexpr uint8 kNewRail = 1 << 3;
	constexpr uint8 kWeatheredRail = 1 << 4;

	/// @brief 運用と軌道の外観を独立に符号化する。列車の予約は実行時だけ保持する。
	uint8 laneFlags(const Lane& lane)
	{
		uint8 flags = (lane.canChangeLaneRight ? kChangeRight : 0) | (lane.bidirectional ? kBidirectional : 0);
		if (lane.type == LaneType::Rail)
		{
			if (lane.sleeper == SleeperMaterial::Timber) { flags |= kTimber; }
			if (lane.railCondition == RailCondition::New) { flags |= kNewRail; }
			if (lane.railCondition == RailCondition::Weathered) { flags |= kWeatheredRail; }
		}
		return flags;
	}

	/// @brief 旧形式の道路と両方向単線も同じフラグから復元する。
	void restoreLaneFlags(Lane& lane, uint8 flags)
	{
		lane.canChangeLaneRight = (flags & kChangeRight) != 0;
		lane.bidirectional = (flags & kBidirectional) != 0;
		if (lane.type == LaneType::Rail)
		{
			lane.sleeper = (flags & kTimber) ? SleeperMaterial::Timber : SleeperMaterial::Concrete;
			lane.railCondition = (flags & kWeatheredRail) ? RailCondition::Weathered
				: (flags & kNewRail) ? RailCondition::New : RailCondition::Standard;
		}
	}

	bool validateCount(uint32 count, uint32 maxAllowed, StringView label)
	{
		if (count <= maxAllowed)
		{
			return true;
		}

		DebugLog::print(U"[RoadBinary] Invalid count for {}: {} > {}"_fmt(label, count, maxAllowed));
		return false;
	}

	/// @brief バイナリ形式で表現できる UTF-8 文字列長かを検査する。
	bool validString(const String& text)
	{
		constexpr size_t kMaxStringBytes = 65535;
		return validateCount(static_cast<uint32>(Min(text.toUTF8().size(), kMaxStringBytes + 1)),
			static_cast<uint32>(kMaxStringBytes), U"string.bytes");
	}

	/// @brief 文字列を uint16 長さ + UTF-8 バイト列で書き出す
	void writeString(BinaryWriter& w, const String& s)
	{
		const std::string u8 = s.toUTF8();
		const uint16 len = static_cast<uint16>(u8.size());
		w.write(len);
		if (len > 0) w.write(u8.data(), len);
	}

	/// @brief writeString と対称に文字列を読み込む
	bool readString(BinaryReader& r, String& out)
	{
		uint16 len = 0;
		if (!r.read(len)) return false;
		if (len == 0) { out.clear(); return true; }
		std::string buf(len, '\0');
		if (r.read(buf.data(), len) != static_cast<int64>(len)) return false;
		out = Unicode::FromUTF8(buf);
		return true;
	}

	/// @brief Coordinates retain the double precision used by the live road graph.
	bool validPosition(const Vec3& position)
	{
		return IsFinite(position.x) && IsFinite(position.y) && IsFinite(position.z);
	}

	/// @brief Versions 19+ store doubles; version 18 retains its float layout.
	bool readPosition(BinaryReader& reader, uint16 version, Vec3& position)
	{
		if (version >= 19)
		{
			if (!reader.read(position.x) || !reader.read(position.y) || !reader.read(position.z)) { return false; }
		}
		else
		{
			float x = 0, y = 0, z = 0;
			if (!reader.read(x) || !reader.read(y) || !reader.read(z)) { return false; }
			position = Vec3{x,y,z};
		}
		return validPosition(position);
	}


	constexpr uint32 kConnectionIdentityMagic = 0x4449434Cu; // LCID
	constexpr uint16 kConnectionIdentitySchema = 1;
	constexpr uint32 kMaxConnectionsPerNode = 262144;
	using MovementKey = std::array<int, 4>;

	/// @brief Full-width topology identity; no edge or lane bits are truncated.
	MovementKey movementKey(const LaneConnection& connection)
	{
		return {connection.fromEdgeId, connection.fromLaneIndex, connection.toEdgeId, connection.toLaneIndex};
	}

	/// @brief Validate identities without requiring authored phases to serve every movement.
	bool validConnectionIdentity(const RoadNetwork& network, const RoadNode& node, String* error = nullptr)
	{
		if (error) { *error = U"道路の車線接続が不正です（交差点 {}）。保存を中止しました"_fmt(node.id); }
		if (node.nextConnectionId < 0 || node.nextConnectionId == std::numeric_limits<int>::max()
			|| node.laneConnections.size() > kMaxConnectionsPerNode) { return false; }
		HashSet<int> ids;
		std::set<MovementKey> keys;
		for (const auto& connection : node.laneConnections)
		{
			const auto* from = network.getEdge(connection.fromEdgeId);
			const auto* to = network.getEdge(connection.toEdgeId);
			if (connection.id < 0 || connection.id >= node.nextConnectionId || !ids.insert(connection.id).second
				|| !keys.insert(movementKey(connection)).second || !from || !to
				|| (from->nodeA != node.id && from->nodeB != node.id)
				|| (to->nodeA != node.id && to->nodeB != node.id)
				|| connection.fromLaneIndex < 0 || connection.toLaneIndex < 0
				|| connection.fromLaneIndex >= static_cast<int>(from->lanes.size())
				|| connection.toLaneIndex >= static_cast<int>(to->lanes.size())) { return false; }
		}
		if (node.signalPlacement)
		{
			for (size_t phaseIndex = 0; phaseIndex < node.signalPlacement->phases.size(); ++phaseIndex)
			{
				for (const int id : node.signalPlacement->phases[phaseIndex].greenConnectionIds)
				{
					if (!ids.contains(id))
					{
						if (error)
						{
							*error = U"信号の接続参照が不正です。旧形式の街の場合は、新規生成するか、バックアップを残して対応する旧バージョンを使ってください。\n交差点 {} / フェーズ {} / 接続 {}"_fmt(node.id, phaseIndex + 1, id);
						}
						return false;
					}
				}
			}
		}
		return true;
	}

	/// @brief Required v20 global trailer preserves allocation history and logical movement IDs.
	bool writeConnectionIdentities(BinaryWriter& writer, const RoadNetwork& network)
	{
		uint32 count = 0;
		for (const auto& node : network.nodes()) { count += (node.id >= 0); }
		if (!writer.write(kConnectionIdentityMagic) || !writer.write(kConnectionIdentitySchema) || !writer.write(count)) { return false; }
		for (const auto& node : network.nodes())
		{
			if (node.id < 0) { continue; }
			if (!writer.write(static_cast<int32>(node.id)) || !writer.write(static_cast<int32>(node.nextConnectionId))
				|| !writer.write(static_cast<uint32>(node.laneConnections.size()))) { return false; }
			for (const auto& connection : node.laneConnections)
			{
				if (!writer.write(static_cast<int32>(connection.id))) { return false; }
				for (const int component : movementKey(connection))
				{
					if (!writer.write(static_cast<int32>(component))) { return false; }
				}
			}
		}
		writer.flush();
		return true;
	}

	/// @brief Validate the entire identity trailer, then restore IDs/order without changing paths.
	bool readConnectionIdentities(BinaryReader& reader, RoadNetwork& network, const HashSet<int>& expectedNodes)
	{
		uint32 magic = 0, count = 0; uint16 schema = 0;
		if (!reader.read(magic) || magic != kConnectionIdentityMagic || !reader.read(schema)
			|| schema != kConnectionIdentitySchema || !reader.read(count) || count != expectedNodes.size()) { return false; }
		struct RestoredIdentity
		{
			int nodeId, nextId;
			Array<LaneConnection> connections;
		};
		Array<RestoredIdentity> restored;
		HashSet<int> seenNodes;
		for (uint32 index = 0; index < count; ++index)
		{
			int32 nodeId = -1, nextId = -1; uint32 connectionCount = 0;
			if (!reader.read(nodeId) || !reader.read(nextId) || !reader.read(connectionCount)
				|| !expectedNodes.contains(nodeId) || !seenNodes.insert(nodeId).second || connectionCount > kMaxConnectionsPerNode) { return false; }
			const auto* node = network.getNode(nodeId);
			if (!node || connectionCount != node->laneConnections.size()
				|| reader.size() - reader.getPos() < static_cast<int64>(connectionCount) * 20)
			{
				DBG_LOG(U"[RoadBinary] Invalid connection table node={} saved={} rebuilt={} remaining={}"_fmt(
					nodeId, connectionCount, node ? static_cast<int>(node->laneConnections.size()) : -1, reader.size() - reader.getPos()));
				return false;
			}
			std::map<MovementKey, LaneConnection> current;
			for (const auto& connection : node->laneConnections)
			{
				if (!current.emplace(movementKey(connection), connection).second) { return false; }
			}
			RestoredIdentity entry{nodeId, nextId, {}};
			for (uint32 movement = 0; movement < connectionCount; ++movement)
			{
				int32 id = -1; MovementKey key;
				if (!reader.read(id)) { return false; }
				for (int& component : key) { if (!reader.read(component)) { return false; } }
				const auto it = current.find(key);
				if (it == current.end())
				{
					DBG_LOG(U"[RoadBinary] Unmatched connection node={} id={} from={}:{} to={}:{}"_fmt(
						nodeId, id, key[0], key[1], key[2], key[3]));
					return false;
				}
				auto connection = it->second; connection.id = id;
				entry.connections << std::move(connection);
				current.erase(it);
			}
			RoadNode candidate = *node;
			candidate.laneConnections = entry.connections; candidate.nextConnectionId = nextId;
			if (!current.empty() || !validConnectionIdentity(network, candidate)) { return false; }
			restored << std::move(entry);
		}
		if (reader.getPos() != reader.size()) { return false; }
		for (auto& entry : restored)
		{
			auto* node = network.getNode(entry.nodeId);
			node->laneConnections = std::move(entry.connections); node->nextConnectionId = entry.nextId;
		}
		return true;
	}

}

bool RoadBinary::write(const FilePath& path, int32 cx, int32 cy,
                       const Array<RoadNode>& nodes,
                       const Array<RoadEdge>& edges)
{
	// tombstone を除いた現役ノード/エッジだけを、チャンク単位の道路スナップショットとして直列化する。
	// tombstone を除外した有効エントリのみ書き出す
	Array<RoadNode> vn;
	Array<RoadEdge> ve;
	for (const auto& n : nodes) if (n.id >= 0) vn << n;
	for (const auto& e : edges) if (e.id >= 0) ve << e;
	for (const auto& node : vn)
	{
		if (!validPosition(node.position)) { return false; }
	}
	for (const auto& edge : ve)
	{
		if (!validPosition(edge.ctrlA) || !validPosition(edge.ctrlB)) { return false; }
	}

	if (!validateCount(static_cast<uint32>(vn.size()), kMaxNodeCount, U"nodeCount")
		|| !validateCount(static_cast<uint32>(ve.size()), kMaxEdgeCount, U"edgeCount")) { return false; }
	for (const auto& node : vn)
	{
		if (!validateCount(static_cast<uint32>(node.attachments.size()), kMaxAttachmentPerNode, U"node.attachments")) { return false; }
		if (!node.signalPlacement) { continue; }
		const auto& signal = *node.signalPlacement;
		if (signal.pedestrianControl > PedestrianControl::BothDiagonals) { return false; }
		if (!validString(signal.signalDefId) || !validateCount(static_cast<uint32>(signal.phases.size()), kMaxSignalPhaseCount, U"signal.phases")) { return false; }
		for (const auto& phase : signal.phases)
		{
			if (!validateCount(static_cast<uint32>(phase.greenConnectionIds.size()), kMaxConnPerSignalPhase, U"signal.connections")) { return false; }
		}
	}
	for (const auto& edge : ve)
	{
		if (!validateCount(static_cast<uint32>(edge.lanes.size()), kMaxLanePerEdge, U"edge.lanes")
			|| !validateCount(static_cast<uint32>(edge.parts.size()), kMaxPartPerEdge, U"edge.parts")
			|| !validateCount(static_cast<uint32>(edge.signs.size()), kMaxSignPerEdge, U"edge.signs")) { return false; }
		for (const auto& part : edge.parts) { if (!validString(part.defId)) { return false; } }
	}

	BinaryWriter w{ path };
	if (!w) return false;

	// ---- ヘッダー (30 bytes) ----
	w.write(kMagic);
	w.write(kVersion);
	w.write(cx);
	w.write(cy);
	w.write(static_cast<uint32>(vn.size()));
	w.write(static_cast<uint32>(ve.size()));
	w.write(uint32{ 0 });   // planCount  (未実装)
	w.write(uint32{ 0 });   // lightCount (未実装)

	// ---- RoadNode レコード ----
	for (const auto& n : vn)
	{
		w.write(n.id);
		w.write(n.position.x);
		w.write(n.position.y);
		w.write(n.position.z);
		w.write(static_cast<uint8>(n.type));
		w.write(static_cast<uint32>(n.attachments.size()));
		for (const auto& att : n.attachments)
		{
			w.write(att.edgeId);
			w.write(att.lateralOffset);
			w.write(static_cast<uint8>(att.isThrough ? 1 : 0));
			w.write(static_cast<uint8>(att.control));
		}

		// SignalPlacement
		const bool hasSignal = n.signalPlacement.has_value();
		w.write(static_cast<uint8>(hasSignal ? 1 : 0));
		if (hasSignal)
		{
			const auto& sp = *n.signalPlacement;
			writeString(w, sp.signalDefId);
			w.write(sp.yawOffset);
			w.write(static_cast<uint8>(sp.pedestrianControl));
			// フェーズ定義
			w.write(static_cast<uint32>(sp.phases.size()));
			for (const auto& ph : sp.phases)
			{
				w.write(ph.duration);
				w.write(static_cast<uint32>(ph.greenConnectionIds.size()));
				for (const int cid : ph.greenConnectionIds) w.write(static_cast<int32>(cid));
			}
		}
	}

	// ---- RoadEdge レコード ----
	for (const auto& e : ve)
	{
		w.write(e.id);
		w.write(e.nodeA);
		w.write(e.nodeB);
		w.write(e.ctrlA.x);
		w.write(e.ctrlA.y);
		w.write(e.ctrlA.z);
		w.write(e.ctrlB.x);
		w.write(e.ctrlB.y);
		w.write(e.ctrlB.z);
		w.write(static_cast<uint8>(e.roadType));
		w.write(e.speedLimit);
		w.write(e.length);
		w.write(e.planId);
		w.write(e.cutoffA);
		w.write(e.cutoffB);
		w.write(static_cast<uint8>(e.edgeState));
		w.write(e.constructionStartTime);
		w.write(e.borderNodeA);
		w.write(e.borderNodeB);
		w.write(static_cast<uint32>(e.lanes.size()));
		for (const auto& lane : e.lanes)
		{
			w.write(lane.offsetA_L);
			w.write(lane.offsetA_R);
			w.write(lane.offsetB_L);
			w.write(lane.offsetB_R);
			w.write(lane.nominalWidth);
			w.write(static_cast<uint8>(lane.dir));
			w.write(static_cast<uint8>(lane.op));
			w.write(static_cast<uint8>(lane.type));
			w.write(static_cast<uint8>(lane.lineLeft));
			w.write(static_cast<uint8>(lane.lineRight));
			w.write(static_cast<uint8>(lane.canChangeLaneLeft ? 1 : 0));
			w.write(laneFlags(lane));
		}

		// v2: useElevation
		w.write(static_cast<uint8>((e.useElevation ? 1 : 0) | (e.tunnel ? 2 : 0) | (e.designGrade ? 4 : 0) | (e.farmAccess ? 8 : 0) | (!e.electrified ? 16 : 0) | (e.depotTrack ? 32 : 0) | (e.leveeRoad ? 64 : 0)));

		// v3: parts（道路部品配列）
		w.write(static_cast<uint32>(e.parts.size()));
		for (const auto& p : e.parts)
		{
			writeString(w, p.defId);
			w.write(p.offsetA_L);
			w.write(p.offsetA_R);
			w.write(p.offsetB_L);
			w.write(p.offsetB_R);
			w.write(static_cast<uint8>(p.build));
			w.write(static_cast<uint8>(p.type));
			w.write(static_cast<uint8>(p.placement));
			w.write(static_cast<uint8>(p.envelopeRole));
			w.write(p.repeatSpacing);
			w.write(p.repeatJitter);
			w.write(static_cast<uint8>(p.useDefinitionRepeatSpacing ? 1 : 0));
			w.write(static_cast<uint8>(p.useDefinitionRepeatJitter ? 1 : 0));
		}

		// signs（道路標識配置）
		w.write(static_cast<uint32>(e.signs.size()));
		for (const auto& s : e.signs)
		{
			w.write(static_cast<uint8>(s.type));
			w.write(s.nodeEndId);
			w.write(s.arcOffset);
			w.write(s.lateralOffset);
			w.write(s.poleHeight);
			w.write(s.yawOffset);
			w.write(static_cast<int32>(s.auxValue));
			w.write(static_cast<uint8>(s.autoGenerated ? 1 : 0));
		}

		// guideSigns は roads.bin から分離し、
		// global/guide_signs.json + cache PNG に保存する（plan/21_guide_sign_spec.md）
	}

	return true;
}

namespace
{
	/// @brief 道路本体を一度だけ読み、末尾の拡張レコードへ reader を進める。
	bool readSnapshot(BinaryReader& r, Array<RoadNode>& outNodes, Array<RoadEdge>& outEdges, uint16& version)
	{
		// ---- ヘッダー ----
		uint32 magic;
		if (!r.read(magic) || magic != RoadBinary::kMagic) return false;
		version = 0;
		// v18 uses float coordinates, v19 double coordinates/routes, v20 double coordinates with
		// float routes and movement identities, and v21 combines double routes with identities.
		if (!r.read(version) || version < 18 || version > RoadBinary::kVersion)
		{
			DebugLog::print(Format(U"[RoadBinary] Unsupported save version: ", version, U" (expected 18..", RoadBinary::kVersion, U")"));
			return false;
		}

		int32  cx, cy;
		if (!r.read(cx) || !r.read(cy)) return false;
		uint32 nodeCount, edgeCount, planCount, lightCount;
		if (!r.read(nodeCount) || !r.read(edgeCount) || !r.read(planCount) || !r.read(lightCount)) return false;
		if (!validateCount(nodeCount, kMaxNodeCount, U"nodeCount")) return false;
		if (!validateCount(edgeCount, kMaxEdgeCount, U"edgeCount")) return false;

		// ---- RoadNode レコード ----
		for (uint32 i = 0; i < nodeCount; ++i)
		{
			RoadNode n;
			uint8 type;
			uint32 edgeCnt;

			if (!r.read(n.id)) return false;
			if (!readPosition(r, version, n.position)) { return false; }
			if (!r.read(type) || !r.read(edgeCnt)) return false;
			if (type > static_cast<uint8>(NodeType::Diverge)) { return false; }
			if (!validateCount(edgeCnt, kMaxAttachmentPerNode, U"node.edgeCnt")) return false;

			n.type = static_cast<NodeType>(type);

			// attachment の全フィールドを読む
			for (uint32 j = 0; j < edgeCnt; ++j)
			{
				EdgeAttachment att;
				if (!r.read(att.edgeId) || !r.read(att.lateralOffset)) return false;
				uint8 isThrough, ctrl;
				if (!r.read(isThrough) || !r.read(ctrl)) return false;
				att.isThrough = (isThrough != 0);
				att.control = static_cast<TrafficControl>(ctrl);
				n.attachments << att;
			}

			// SignalPlacement
			{
				uint8 hasSignal;
				if (!r.read(hasSignal)) return false;
				if (hasSignal != 0)
				{
					SignalPlacement sp;
					if (!readString(r, sp.signalDefId)) return false;
					if (!r.read(sp.yawOffset)) { return false; }
					if (version >= 25)
					{
						uint8 control;
						if (!r.read(control) || control > static_cast<uint8>(PedestrianControl::BothDiagonals)) { return false; }
						sp.pedestrianControl = static_cast<PedestrianControl>(control);
					}
					// フェーズ定義
					uint32 phaseCnt;
					if (!r.read(phaseCnt)) return false;
					if (!validateCount(phaseCnt, kMaxSignalPhaseCount, U"signal.phaseCnt")) return false;
					for (uint32 pi = 0; pi < phaseCnt; ++pi)
					{
						SignalPhaseDef ph;
						if (!r.read(ph.duration)) return false;
						uint32 gCnt;
						if (!r.read(gCnt)) return false;
						if (!validateCount(gCnt, kMaxConnPerSignalPhase, U"signal.greenCnt")) return false;
						for (uint32 gi = 0; gi < gCnt; ++gi)
						{
							int32 cid;
							if (!r.read(cid)) return false;
							ph.greenConnectionIds << cid;
						}
						sp.phases << std::move(ph);
					}
					n.signalPlacement = std::move(sp);
				}
			}

			outNodes << n;
		}

		// ---- RoadEdge レコード ----
		for (uint32 i = 0; i < edgeCount; ++i)
		{
			RoadEdge e;
			uint8 rt, es;
			uint32 laneCnt;

			if (!r.read(e.id)) return false;
			if (!r.read(e.nodeA) || !r.read(e.nodeB)) return false;
			if (!readPosition(r, version, e.ctrlA) || !readPosition(r, version, e.ctrlB)) { return false; }
			if (!r.read(rt)) return false;
			e.roadType = static_cast<RoadType>(rt);
			if (!r.read(e.speedLimit) || !r.read(e.length) || !r.read(e.planId) || !r.read(e.cutoffA) || !r.read(e.cutoffB)) return false;
			if (!r.read(es)) return false;
			e.edgeState = static_cast<EdgeState>(es);
			if (!r.read(e.constructionStartTime)) return false;
			if (!r.read(e.borderNodeA) || !r.read(e.borderNodeB) || !r.read(laneCnt)) return false;
			if (!validateCount(laneCnt, kMaxLanePerEdge, U"edge.laneCnt")) return false;
			e.lanes.resize(laneCnt);
			for (uint32 j = 0; j < laneCnt; ++j)
			{
				Lane& lane = e.lanes[j];
				uint8 dir, op, ltype, lineL, lineR, canL, canR;
				if (!r.read(lane.offsetA_L) || !r.read(lane.offsetA_R) || !r.read(lane.offsetB_L) || !r.read(lane.offsetB_R) || !r.read(lane.nominalWidth)) return false;
				if (!r.read(dir) || !r.read(op) || !r.read(ltype) || !r.read(lineL) || !r.read(lineR) || !r.read(canL) || !r.read(canR)) return false;
				lane.dir   = static_cast<LaneDir>(dir);
				lane.op    = static_cast<OpState>(op);
				lane.type  = static_cast<LaneType>(ltype);
				lane.lineLeft  = static_cast<LineType>(lineL);
				lane.lineRight = static_cast<LineType>(lineR);
				lane.canChangeLaneLeft  = (canL != 0);
				restoreLaneFlags(lane, canR);
			}
			e.laneVehicles = Array<Array<int>>(e.lanes.size());

			// useElevation
			{
				uint8 elev;
				if (!r.read(elev)) return false;
				e.useElevation = (elev & 1) != 0;
				e.designGrade = (elev & 4) != 0;
				e.farmAccess = (elev & 8) != 0;
				e.electrified = (elev & 16) == 0;
				e.depotTrack = (elev & 32) != 0;
				e.leveeRoad = (elev & 64) != 0;
				e.tunnel = (elev & 2) != 0;
			}

			// parts
			{
				uint32 partCnt;
				if (!r.read(partCnt)) return false;
				if (!validateCount(partCnt, kMaxPartPerEdge, U"edge.partCnt")) return false;
				e.parts.clear();
				e.parts.reserve(partCnt);
				for (uint32 p = 0; p < partCnt; ++p)
				{
					RoadPart part;
					uint8 bs, pt;
					if (!readString(r, part.defId)) return false;
					if (!r.read(part.offsetA_L) || !r.read(part.offsetA_R) || !r.read(part.offsetB_L) || !r.read(part.offsetB_R) || !r.read(bs) || !r.read(pt)) return false;
					part.build = static_cast<BuildState>(bs);
					part.type  = static_cast<RoadPartType>(pt);
					uint8 placement, envelopeRole;
					if (!r.read(placement) || !r.read(envelopeRole)) return false;
					part.placement = static_cast<RoadPartPlacement>(placement);
					part.envelopeRole = static_cast<RoadPartEnvelopeRole>(envelopeRole);
					if (!r.read(part.repeatSpacing) || !r.read(part.repeatJitter)) return false;
					uint8 useDefSpacing, useDefJitter;
					if (!r.read(useDefSpacing) || !r.read(useDefJitter)) return false;
					part.useDefinitionRepeatSpacing = (useDefSpacing != 0);
					part.useDefinitionRepeatJitter = (useDefJitter != 0);
					e.parts << part;
				}
			}

			// signs（道路標識配置）
			{
				uint32 signCnt;
				if (!r.read(signCnt)) return false;
				if (!validateCount(signCnt, kMaxSignPerEdge, U"edge.signCnt")) return false;
				e.signs.clear();
				e.signs.reserve(signCnt);
				for (uint32 si = 0; si < signCnt; ++si)
				{
					RoadSignPlacement s;
					uint8 stype, autoGen;
					int32 aux;
					if (!r.read(stype) || !r.read(s.nodeEndId) || !r.read(s.arcOffset) || !r.read(s.lateralOffset) || !r.read(s.poleHeight) || !r.read(s.yawOffset) || !r.read(aux) || !r.read(autoGen)) return false;
					s.type = static_cast<RoadSignType>(stype);
					s.auxValue = static_cast<int>(aux);
					s.autoGenerated = (autoGen != 0);
					e.signs << s;
				}
			}

			outEdges << e;
		}

		return true;
	}
}

bool RoadBinary::read(const FilePath& path, Array<RoadNode>& outNodes, Array<RoadEdge>& outEdges)
{
	BinaryReader reader{path};
	if (!reader) { return false; }
	Array<RoadNode> nodes;
	Array<RoadEdge> edges;
	uint16 version = 0;
	if (!readSnapshot(reader, nodes, edges, version)) { return false; }
	// 途中失敗時に呼出側へ未完成のレコードを残さない。
	outNodes.append(std::move(nodes));
	outEdges.append(std::move(edges));
	return true;
}

bool RoadBinary::writeGlobal(const FilePath& path, const RoadNetwork& network, String* error)
{
	if (error) { *error = U"roads.bin を保存できません"; }
	// Reject invalid authored references before opening or truncating the destination.
	for (const auto& node : network.nodes())
	{
		if (node.id >= 0 && !validConnectionIdentity(network, node, error)) { return false; }
	}
	if (error) { *error = U"roads.bin を保存できません"; }
	// 基本道路スナップショットの後ろに、グローバル管理の道路オブジェクトと路線情報を追記する。
	if (!validateCount(static_cast<uint32>(network.objects().size()), kMaxRoadObjectCount, U"objects")
		|| !validateCount(static_cast<uint32>(network.routes().size()), kMaxRouteCount, U"routes")
		|| !validateCount(static_cast<uint32>(network.plans().size()), kMaxRouteCount, U"plans")
		|| !validateCount(static_cast<uint32>(network.manualMarkings().size()), 8192, U"markings")) { return false; }
	for (const auto& route : network.routes())
	{
		if (route.id < 0) { continue; }
		if (!validString(route.name) || !validateCount(static_cast<uint32>(route.edgeIds.size()), kMaxRouteEdgeCount, U"route.edges")) { return false; }
	}
	for (const auto& plan : network.plans())
	{
		if (plan.id < 0) { continue; }
		if (!validString(plan.name) || !validString(plan.routeName) || !validString(plan.originName) || !validString(plan.destName)
			|| !validateCount(static_cast<uint32>(plan.edgeIds.size()), kMaxRouteEdgeCount, U"plan.edges")
			|| !validateCount(static_cast<uint32>(plan.viaPoints.size()), kMaxRouteEdgeCount, U"plan.via")) { return false; }
	}
	if (!write(path, 0, 0, network.nodes().toArray(), network.edges().toArray()))
		return false;

	// RoadObject をファイル末尾に追記
	BinaryWriter w{ path, OpenMode::Append };
	if (!w) return false;

	Array<RoadObject> validObjects;
	for (const auto& obj : network.objects())
		if (obj.id >= 0) validObjects << obj;

	w.write(static_cast<uint32>(validObjects.size()));
	for (const auto& obj : validObjects)
	{
		w.write(obj.id);
		w.write(obj.parentEdgeId);
		w.write(obj.arcPos);
		w.write(obj.lateralOffset);
		w.write(static_cast<uint8>(obj.type));
		w.write(obj.scale);
		w.write(obj.yawOffset);
		w.write(obj.heightOverride);
		w.write(obj.columnLeft);
		w.write(obj.columnRight);
	}

	// RoadRoute 配列
	Array<RoadRoute> validRoutes;
	for (const auto& r : network.routes())
		if (r.id >= 0) validRoutes << r;

	w.write(static_cast<uint32>(validRoutes.size()));
	for (const auto& rt : validRoutes)
	{
		w.write(rt.id);
		w.write(static_cast<uint8>(rt.kind));
		writeString(w, rt.name);
		w.write(static_cast<int32>(rt.number));
		w.write(static_cast<uint32>(rt.edgeIds.size()));
		for (const int eid : rt.edgeIds) w.write(static_cast<int32>(eid));
		w.write(static_cast<float>(rt.color.r));
		w.write(static_cast<float>(rt.color.g));
		w.write(static_cast<float>(rt.color.b));
	}

	Array<RoadPlan> validPlans;
	for (const auto& plan : network.plans())
		if (plan.id >= 0) validPlans << plan;

	w.write(static_cast<uint32>(validPlans.size()));
	for (const auto& plan : validPlans)
	{
		w.write(plan.id);
		writeString(w, plan.name);
		writeString(w, plan.routeName);
		w.write(static_cast<int32>(plan.routeId));
		writeString(w, plan.originName);
		writeString(w, plan.destName);
		w.write(static_cast<uint8>(plan.roadType));
		w.write(static_cast<uint8>(plan.state));
		w.write(static_cast<uint32>(plan.edgeIds.size()));
		for (const int eid : plan.edgeIds) w.write(static_cast<int32>(eid));
		w.write(static_cast<uint32>(plan.viaPoints.size()));
		for (const Vec3& point : plan.viaPoints)
		{
			w.write(point.x);
			w.write(point.y);
			w.write(point.z);
		}
		w.write(plan.totalCost);
		w.write(plan.totalLength);
		const bool hasStart = plan.constructionStart.has_value();
		w.write(static_cast<uint8>(hasStart ? 1 : 0));
		if (hasStart) w.write(*plan.constructionStart);
		w.write(plan.constructionDuration);
		const bool hasCompletion = plan.completionDate.has_value();
		w.write(static_cast<uint8>(hasCompletion ? 1 : 0));
		if (hasCompletion) w.write(*plan.completionDate);
	}
	Array<RoadMarkingPlacement> validMarkings;
	for (const RoadMarkingPlacement& marking : network.manualMarkings())
	{
		if (marking.id >= 0 || !marking.autoGenerated)
		{
			validMarkings << marking;
		}
	}
	w.write(static_cast<uint32>(validMarkings.size()));
	for (const RoadMarkingPlacement& marking : validMarkings)
	{
		w.write(static_cast<int32>(marking.id));
		w.write(static_cast<uint8>(marking.kind));
		w.write(static_cast<uint8>(marking.scope));
		w.write(static_cast<uint8>(marking.overrideMode));
		w.write(static_cast<int32>(marking.edgeId));
		w.write(static_cast<int32>(marking.nodeId));
		w.write(static_cast<int32>(marking.nodeEndId));
		w.write(marking.arcOffset);
		w.write(marking.lateralCenter);
		w.write(marking.width);
		w.write(marking.length);
		w.write(marking.angleOffset);
		w.write(static_cast<uint8>(marking.autoGenerated ? 1 : 0));
	}
	// v22: 手で設定したノード内の区画線・導流帯（接続の識別子の末尾トレーラより前）。
	{
		Array<const RoadNode*> custom;
		for (const auto& node : network.nodes()) { if (node.id >= 0 && node.customMarkings) { custom << &node; } }
		w.write(static_cast<uint32>(custom.size()));
		for (const RoadNode* node : custom)
		{
			w.write(static_cast<int32>(node->id));
			const auto edited=NodeMarkings::curves(*node->customMarkings);
			w.write(static_cast<uint32>(edited.lines.size()));
			for (const auto& line : edited.lines)
			{
				w.write(static_cast<int32>(line.from.edgeId)); w.write(line.from.lateral);
				w.write(static_cast<int32>(line.to.edgeId)); w.write(line.to.lateral);
				w.write(static_cast<uint8>(line.type));
			}
			w.write(static_cast<uint32>(edited.zones.size()));
			for (const auto& zone : edited.zones)
			{
				w.write(static_cast<int32>(zone.leftLine)); w.write(static_cast<int32>(zone.rightLine)); w.write(static_cast<uint8>(zone.pattern));
			}
		}
	}
	// v26: 生成時に確定した車線境界と減少矢印。対象の辺だけを保存し、空配列も区別する。
	uint32 marked=0;
	for (const auto& edge : network.edges()) { if (edge.id>=0 && edge.laneMarkings) { ++marked; } }
	w.write(marked);
	for (const auto& edge : network.edges())
	{
		if (edge.id<0 || !edge.laneMarkings) { continue; }
		w.write(static_cast<int32>(edge.id));
		w.write(static_cast<uint32>(edge.laneMarkings->size()));
		for (const auto& p : *edge.laneMarkings)
		{
			w.write(static_cast<uint8>(p.kind));
			w.write(static_cast<uint8>(p.boundaryType));
			w.write(static_cast<uint8>(p.opposingTraffic));
			w.write(p.nodeEndId); w.write(p.laneIndex);
			w.write(p.arcOffset); w.write(p.lateralCenter); w.write(p.lateralEnd);
			w.write(p.width); w.write(p.length); w.write(p.angleOffset);
			if (const auto* dash=std::get_if<MarkingDash>(&p.shape))
			{
				w.write(dash->stroke); w.write(dash->gap); w.write(dash->phase);
			}
		}
	}
	const bool success = writeConnectionIdentities(w, network);
	if (success && error) { error->clear(); }
	return success;
}

bool RoadBinary::readGlobal(const FilePath& path, RoadNetwork& destination, bool preserveSnapshot)
{
	// 基本道路を復元した後、付帯情報を順に読み足して RoadNetwork 全体を再生する。
	BinaryReader r{path};
	if (!r) { return false; }
	Array<RoadNode> nodes;
	Array<RoadEdge> edges;
	uint16 version = 0;
	if (!readSnapshot(r, nodes, edges, version)) { return false; }
	HashSet<int> savedNodeIds;
	for (const auto& node : nodes)
	{
		if (node.id < 0 || !savedNodeIds.insert(node.id).second) { return false; }
	}
	if (preserveSnapshot)
	{
		for (const auto& edge : edges)
		{
			if (!IsFinite(edge.cutoffA) || !IsFinite(edge.cutoffB) || edge.cutoffA < 0 || edge.cutoffB < 0)
			{
				return false;
			}
		}
	}
	RoadNetwork network;
	// Raw insertion rebuilds topology incrementally. Restore the serialized state
	// after insertion so through attachments, node kinds and geometry stay intact.
	for (const auto& saved : nodes)
	{
		RoadNode detached = saved; detached.attachments.clear();
		network.addNodeRaw(detached);
	}
	for (const auto& edge : edges) { network.addEdgeRaw(edge); }
	for (const auto& saved : nodes)
	{
		auto* node = network.getNode(saved.id);
		if (!node) { return false; }
		node->type = saved.type; node->attachments = saved.attachments;
	}
	for (const auto& saved : edges)
	{
		auto* edge = network.getEdge(saved.id);
		if (!edge) { return false; }
		edge->cutoffA = saved.cutoffA; edge->cutoffB = saved.cutoffB;
		edge->parts = saved.parts;
	}
	for (const auto& saved : nodes) { network.rebuildLaneConnections(saved.id); }
	if (preserveSnapshot)
	{
		// Authoritative snapshots keep their persisted node kinds and signal programs.
		for (const auto& saved : nodes)
		{
			if (RoadNode* node = network.getNode(saved.id))
			{
				node->type = saved.type;
				node->signalPlacement = saved.signalPlacement;
			}
			network.updateLaneConnectionPaths(saved.id);
		}
	}

	// 自動生成 signs を再計算
	if (!preserveSnapshot) { network.recomputeAllAutoSigns(); }

	// 末尾追記領域から道路オブジェクトと路線を読み戻し、最後に逆引きインデックスを張り直す。
	// RoadObject を読み込み
	uint32 objCount;
	if (!r.read(objCount)) return false;
	if (!validateCount(objCount, kMaxRoadObjectCount, U"objCount")) return false;
	for (uint32 i = 0; i < objCount; ++i)
	{
		RoadObject obj;
		if (!r.read(obj.id) ||
			!r.read(obj.parentEdgeId) ||
			!r.read(obj.arcPos) ||
			!r.read(obj.lateralOffset))
		{
			return false;
		}
		uint8 objType;
		if (!r.read(objType) ||
			!r.read(obj.scale) ||
			!r.read(obj.yawOffset) ||
			!r.read(obj.heightOverride))
		{
			return false;
		}
		if (version >= 23 && (!r.read(obj.columnLeft) || !r.read(obj.columnRight))) { return false; }
		obj.type = static_cast<RoadObjectType>(objType);
		network.addObject(obj);
	}

	// RoadRoute 配列
	uint32 routeCount;
	if (!r.read(routeCount)) return false;
	if (!validateCount(routeCount, kMaxRouteCount, U"routeCount")) return false;
	for (uint32 i = 0; i < routeCount; ++i)
	{
		int32 rid;
		uint8 kind;
		String name;
		int32 number;
		if (!r.read(rid) || !r.read(kind) || !readString(r, name) || !r.read(number))
		{
			return false;
		}

		uint32 edgeCount;
		if (!r.read(edgeCount)) return false;
		if (!validateCount(edgeCount, kMaxRouteEdgeCount, U"route.edgeCount")) return false;
		Array<int> edgeIds;
		edgeIds.reserve(edgeCount);
		for (uint32 j = 0; j < edgeCount; ++j)
		{
			int32 eid;
			if (!r.read(eid)) return false;
			edgeIds << eid;
		}

		float cr, cg, cb;
		if (!r.read(cr) || !r.read(cg) || !r.read(cb)) return false;

		RoadRoute route;
		route.id = rid;
		route.kind = static_cast<RoadRouteKind>(kind);
		route.name = std::move(name);
		route.number = static_cast<int>(number);
		route.edgeIds = std::move(edgeIds);
		route.color = ColorF{ cr, cg, cb };
		network.addRouteRaw(route);
	}

	uint32 planCount;
	if (!r.read(planCount)) return false;
	if (!validateCount(planCount, kMaxRouteCount, U"planCount")) return false;
	for (uint32 i = 0; i < planCount; ++i)
	{
		RoadPlan plan;
		int32 routeId;
		uint8 roadType;
		uint8 state;
		if (!r.read(plan.id) ||
			!readString(r, plan.name) ||
			!readString(r, plan.routeName) ||
			!r.read(routeId) ||
			!readString(r, plan.originName) ||
			!readString(r, plan.destName) ||
			!r.read(roadType) ||
			!r.read(state))
		{
			return false;
		}
		plan.routeId = routeId;
		plan.roadType = static_cast<RoadType>(roadType);
		plan.state = static_cast<PlanState>(state);

		uint32 edgeCount;
		if (!r.read(edgeCount)) return false;
		if (!validateCount(edgeCount, kMaxRouteEdgeCount, U"plan.edgeCount")) return false;
		plan.edgeIds.reserve(edgeCount);
		for (uint32 j = 0; j < edgeCount; ++j)
		{
			int32 eid;
			if (!r.read(eid)) return false;
			plan.edgeIds << eid;
		}

		uint32 viaCount;
		if (!r.read(viaCount)) return false;
		if (!validateCount(viaCount, kMaxRouteEdgeCount, U"plan.viaCount")) return false;
		plan.viaPoints.reserve(viaCount);
		for (uint32 j = 0; j < viaCount; ++j)
		{
			Vec3 point;
			if (version == 19 || version >= 21)
			{
				if (!r.read(point.x) || !r.read(point.y) || !r.read(point.z)) return false;
			}
			else
			{
				float x, y, z;
				if (!r.read(x) || !r.read(y) || !r.read(z)) return false;
				point = Vec3{ x, y, z };
			}
			plan.viaPoints << point;
		}

		if (!r.read(plan.totalCost) || !r.read(plan.totalLength)) return false;
		uint8 hasStart;
		if (!r.read(hasStart)) return false;
		if (hasStart)
		{
			GameTime start;
			if (!r.read(start)) return false;
			plan.constructionStart = start;
		}
		if (!r.read(plan.constructionDuration)) return false;
		uint8 hasCompletion;
		if (!r.read(hasCompletion)) return false;
		if (hasCompletion)
		{
			GameTime completion;
			if (!r.read(completion)) return false;
			plan.completionDate = completion;
		}
		network.addPlanRaw(plan);
	}
	network.clearManualMarkings();
	uint32 markingCount = 0;
	if (!r.read(markingCount)) return false;
	if (!validateCount(markingCount, 8192, U"roadMarkingCount")) return false;
	for (uint32 i = 0; i < markingCount; ++i)
	{
		RoadMarkingPlacement marking;
		int32 id, edgeId, nodeId, nodeEndId;
		uint8 kind, scope, overrideMode, autoGenerated;
		if (!r.read(id) || !r.read(kind) || !r.read(scope) || !r.read(overrideMode)
			|| !r.read(edgeId) || !r.read(nodeId) || !r.read(nodeEndId)
			|| !r.read(marking.arcOffset) || !r.read(marking.lateralCenter)
			|| !r.read(marking.width) || !r.read(marking.length) || !r.read(marking.angleOffset)
			|| !r.read(autoGenerated))
		{
			return false;
		}
		marking.id = static_cast<int>(id);
		marking.kind = static_cast<RoadMarkingKind>(kind);
		marking.scope = static_cast<RoadMarkingScope>(scope);
		marking.overrideMode = static_cast<RoadMarkingOverrideMode>(overrideMode);
		marking.edgeId = static_cast<int>(edgeId);
		marking.nodeId = static_cast<int>(nodeId);
		marking.nodeEndId = static_cast<int>(nodeEndId);
		marking.autoGenerated = (autoGenerated != 0);
		network.addManualMarking(marking);
	}
	if (version >= 22)
	{
		uint32 count = 0;
		if (!r.read(count) || !validateCount(count, kMaxNodeCount, U"nodeMarkings")) { return false; }
		for (uint32 i = 0; i < count; ++i)
		{
			int32 nodeId = -1; uint32 lineCount = 0, zoneCount = 0;
			if (!r.read(nodeId) || !r.read(lineCount) || !validateCount(lineCount, 4096, U"nodeMarkings.lines")) { return false; }
			Array<NodeMarkingLine> lines;
			for (uint32 j = 0; j < lineCount; ++j)
			{
				NodeMarkingLine line; int32 fromEdge = -1, toEdge = -1; uint8 type = 0;
				if (!r.read(fromEdge) || !r.read(line.from.lateral) || !r.read(toEdge) || !r.read(line.to.lateral) || !r.read(type)) { return false; }
				if (type > static_cast<uint8>(LineType::DashedWhiteThick)) { return false; }
				line.from.edgeId = fromEdge; line.to.edgeId = toEdge; line.type = static_cast<LineType>(type);
				lines << line;
			}
			if (!r.read(zoneCount) || !validateCount(zoneCount, 4096, U"nodeMarkings.zones")) { return false; }
			Array<NodeMarkingZone> zones;
			for (uint32 j = 0; j < zoneCount; ++j)
			{
				int32 left = -1, right = -1; uint8 pattern = 0;
				if (!r.read(left) || !r.read(right) || !r.read(pattern) || pattern > static_cast<uint8>(NodeZonePattern::Chevron)) { return false; }
				zones << NodeMarkingZone{ left, right, static_cast<NodeZonePattern>(pattern) };
			}
			if (RoadNode* node = network.getNode(nodeId))
			{
				NodeMarkings::setCustom(*node,{std::move(lines),std::move(zones)});
			}
		}
	}
	if (version>=26)
	{
		uint32 marked;
		if (!r.read(marked) || marked>edges.size()) { return false; }
		for (uint32 i=0;i<marked;++i)
		{
			int32 id;
			uint32 count;
			if (!r.read(id) || !r.read(count)) { return false; }
			auto* edge=network.getEdge(id);
			if (!edge || edge->laneMarkings || count>5*edge->lanes.size()) { return false; }
			Array<RoadMarkingPlacement> placements;
			for (uint32 j=0;j<count;++j)
			{
				uint8 kind,type,opposing;
				RoadMarkingPlacement p;
				p.edgeId=id;
				if (!r.read(kind) || !r.read(type) || !r.read(opposing) || !r.read(p.nodeEndId) || !r.read(p.laneIndex)
					|| !r.read(p.arcOffset) || !r.read(p.lateralCenter) || !r.read(p.lateralEnd)
					|| !r.read(p.width) || !r.read(p.length) || !r.read(p.angleOffset)) { return false; }
				if (!IsFinite(p.arcOffset) || !IsFinite(p.lateralCenter) || !IsFinite(p.lateralEnd) || !IsFinite(p.angleOffset)
					|| !IsFinite(p.width) || !IsFinite(p.length) || p.width<=0 || p.length<=0) { return false; }
				p.kind=static_cast<RoadMarkingKind>(kind);
				p.boundaryType=static_cast<LineType>(type);
				p.opposingTraffic=opposing!=0;
				if (p.kind==RoadMarkingKind::DirectionArrow)
				{
					if (p.laneIndex<0 || p.laneIndex>=static_cast<int>(edge->lanes.size())
						|| (p.nodeEndId!=edge->nodeA && p.nodeEndId!=edge->nodeB)) { return false; }
					p.shape=MarkingForm::LaneDropArrow;
				}
				else if (p.kind!=RoadMarkingKind::LaneLine || type>static_cast<uint8>(LineType::DashedWhiteThick)) { return false; }
				else if (p.boundaryType==LineType::DashedWhite || p.boundaryType==LineType::DashedWhiteThick)
				{
					MarkingDash dash;
					if (!r.read(dash.stroke) || !r.read(dash.gap) || !r.read(dash.phase) || !IsFinite(dash.phase)
						|| !IsFinite(dash.stroke+dash.gap) || dash.stroke<.1f || dash.gap<.1f
						|| dash.phase<0 || dash.phase>dash.stroke+dash.gap) { return false; }
					p.shape=dash;
				}
				placements << p;
			}
			edge->laneMarkings=std::make_shared<const Array<RoadMarkingPlacement>>(std::move(placements));
		}
	}
	if (version >= 20)
	{
		Array<int> changedTurns;
		// Pairing depends on attachment order. Reconstruct once with the complete saved
		// ordering before matching stable identities; restore authored state afterwards.
		for (const auto& saved : nodes)
		{
			RoadNode* node = network.getNode(saved.id);
			if (!node) { return false; }
			node->attachments = saved.attachments;
			// 上で現行配分を計算済み。接続先の追加・置換で nextConnectionId が進み、削除だけなら本数が減る。
			const int nextId = node->nextConnectionId;
			const size_t count = node->laneConnections.size();
			network.rebuildLaneConnections(saved.id, version < 24);
			if (version < 24 && (node->nextConnectionId != nextId || node->laneConnections.size() != count))
			{
				changedTurns << saved.id;
			}
			node->attachments = saved.attachments;
			node->signalPlacement = saved.signalPlacement;
		}
		if (!readConnectionIdentities(r, network, savedNodeIds))
		{
			DBG_LOG(U"[RoadBinary] Invalid connection identities path={} version={} offset={}"_fmt(path, version, r.getPos()));
			return false;
		}
		// 旧接続を検証してから更新する。同じ動きの ID はそのまま、変更された動きだけ信号の割当も更新する。
		for (const int id : changedTurns) { network.rebuildLaneConnections(id); }
	}
	network.rebuildEdgeRouteIndex();
	network.rebuildPlanEdgeLinks();
	// Current snapshots retain authored construction timing and financial estimates.
	if (!preserveSnapshot) { network.rebuildAllPlanStats(); }

	destination = std::move(network);
	return true;
}
