#include "RoadNetwork.hpp"
#include "RoadPriority.hpp"
#include "RightTurn.hpp"
#include <array>
#include <map>
#include <limits>
#include <stdexcept>
#include "RoadGeometry.hpp"
#include "../debug/DebugLog.hpp"
#include "../world/World.hpp"

namespace
{
	/// @brief 接続ベジェの端点から制御点までの距離。
	/// @details 交差点の右左折では最低 5m とるが、端点間の距離の半分を超えると曲線が行き過ぎて折り返す
	///   （短い継ぎ目の接続で車が一瞬後退し、急カーブとして扱われた）。端点間の半分までに抑える。
	double connectionHandle(double dist)
	{
		return Min(Max(dist * 0.33, 5.0), dist * 0.5);
	}

	/// @brief カットオフ位置での車線端点（ワールド座標・接線・方向符号）を計算する
	struct LaneEndpoint
	{
		Vec3  worldPos;  ///< 車線中心のワールド座標
		Vec3  tangent;   ///< ベジェ接線ベクトル
		float dirSign;   ///< Forward: +1, Backward: -1
	};

	LaneEndpoint calcLaneEndpoint(
		const CubicBezier& bez, const RoadEdge& edge, const Lane& lane,
		int nodeId)
	{
		const bool isNodeA = (edge.nodeA == nodeId);
		const float cutoff = isNodeA ? edge.cutoffA : edge.cutoffB;
		const float arc = isNodeA
			? cutoff
			: (bez.totalLength - cutoff);

		const Vec3 pos = bez.positionAt(arc);
		const Vec3 tan = bez.tangentAt(arc);

		// 車線オフセットを適用
		const float ft = (bez.totalLength > 0.0f) ? (arc / bez.totalLength) : 0.0f;
		const float offset = lane.centerAt(ft);
		const Vec3 perp = tangentToRight(tan);

		return {
			pos + perp * static_cast<double>(offset),
			tan,
			(lane.dir == LaneDir::Forward) ? 1.0f : -1.0f
		};
	}

	/// @brief 新規接続と切り口更新で同じ方向・同じ制御点を使う。高速、短い継ぎ目、生活道路は従来形。
	CubicBezier connectionPath(const RoadNetwork& roads, const RoadNode& node, const RoadEdge& from, const RoadEdge& to,
		const CubicBezier& fromCurve, const CubicBezier& toCurve, int fromIndex, int toIndex)
	{
		const auto& lane = from.lanes[fromIndex];
		const auto a = calcLaneEndpoint(fromCurve, from, lane, node.id);
		const auto b = calcLaneEndpoint(toCurve, to, to.lanes[toIndex], node.id);
		const double handle = connectionHandle(a.worldPos.distanceFrom(b.worldPos));
		// 接続先の選択には道路軸を使い、拡幅の横移動は走行曲線の制御点にだけ加える。
		const Vec3 startDir = RoadGeometry::laneTangent(a.tangent, lane, fromCurve.totalLength) * a.dirSign;
		const Vec3 endDir = RoadGeometry::laneTangent(b.tangent, to.lanes[toIndex], toCurve.totalLength) * b.dirSign;
		const CubicBezier curve{ a.worldPos, a.worldPos + startDir.normalized() * handle,
			b.worldPos - endDir.normalized() * handle, b.worldPos };
		if (node.type != NodeType::Intersection || node.attachments.size() < 3 || from.id == to.id
			|| from.roadType != RoadType::Arterial || to.roadType != RoadType::Arterial
			|| from.lanes.size() < 2 || to.lanes.size() < 2 || fromCurve.totalLength <= 0 || toCurve.totalLength <= 0
			|| RoadPriority::through(roads, node)) { return curve; }
		// 片側一車線でも、分離帯が広いと通常の曲線は対向右折と中心で重なり得る。
		if (from.lanes.size() < 3 && !from.parts.any([](const RoadPart& part)
		{
			return part.type == RoadPartType::Median && part.build == BuildState::Built;
		})) { return curve; }
		const float t = from.nodeA == node.id ? from.cutoffA / fromCurve.totalLength : 1.f - from.cutoffB / fromCurve.totalLength;
		const double width = Math::Lerp(lane.offsetA_R - lane.offsetA_L, lane.offsetB_R - lane.offsetB_L, t);
		if (a.dirSign * b.dirSign * a.tangent.xz().cross(b.tangent.xz()) >= -RightTurn::kStraightCos) { return curve; }
		const float u = to.nodeA == node.id ? to.cutoffA / toCurve.totalLength : 1.f - to.cutoffB / toCurve.totalLength;
		const auto& destination = to.lanes[toIndex];
		const double offset = destination.centerAt(u);
		double inner = offset;
		for (const auto& other : to.lanes)
		{
			if (other.dir != destination.dir || !other.allows(TransportMode::Road)
				|| (other.op != OpState::Open && other.op != OpState::Provisional)
				|| other.type == LaneType::KeepOut || other.type == LaneType::TrafficIsland
				|| other.type == LaneType::ParkingBay || other.type == LaneType::EmergencyStop) { continue; }
			if ((other.centerAt(u) - inner) * b.dirSign > 0) { inner = other.centerAt(u); }
		}
		const Vec2 reference = b.worldPos.xz() + tangentToRight(b.tangent).xz() * (inner - offset);
		return RightTurn::path(curve, node.position.xz(), width, reference);
	}
}

HashTable<int, Vec2> RoadNetwork::buildEdgeDirs(int nodeId) const
{
	const RoadNode* node = getNode(nodeId);
	if (!node) return {};

	HashTable<int, Vec2> edgeDirs;
	for (const auto& att : node->attachments)
	{
		const auto bez = getBezier(att.edgeId);
		const RoadEdge* e = getEdge(att.edgeId);
		if (!bez || !e) continue;
		Vec3 tan;
		if (e->nodeA == nodeId)
			tan = -bez->tangent(0.0f);
		else
			tan = bez->tangent(1.0f);
		edgeDirs[att.edgeId] = Vec2{ tan.x, tan.z }.normalized();
	}
	return edgeDirs;
}

Array<Array<int>> RoadNetwork::buildStraightPairs(int nodeId,
                                                   const HashTable<int, Vec2>& edgeDirs) const
{
	const RoadNode* node = getNode(nodeId);
	if (!node) return {};

	constexpr float kOppositeAngleThreshold = static_cast<float>(Math::QuarterPi);
	HashSet<int> selected;
	Array<Array<int>> pairs;

	for (const auto& att : node->attachments)
	{
		if (selected.contains(att.edgeId)) continue;
		selected.insert(att.edgeId);

		const auto dirIt = edgeDirs.find(att.edgeId);
		if (dirIt == edgeDirs.end()) continue;
		const Vec2 opposite = -dirIt->second;

		int bestEdge = -1;
		float bestAngle = kOppositeAngleThreshold;
		for (const auto& other : node->attachments)
		{
			if (other.edgeId == att.edgeId || selected.contains(other.edgeId)) continue;
			const auto otherIt = edgeDirs.find(other.edgeId);
			if (otherIt == edgeDirs.end()) continue;
			const float angle = static_cast<float>(std::acos(std::clamp(
				opposite.dot(otherIt->second), -1.0, 1.0)));
			if (angle < bestAngle)
			{
				bestAngle = angle;
				bestEdge = other.edgeId;
			}
		}

		Array<int> pair;
		pair << att.edgeId;
		if (bestEdge >= 0)
		{
			pair << bestEdge;
			selected.insert(bestEdge);
		}
		pairs << std::move(pair);
	}
	return pairs;
}

void RoadNetwork::rebuildLaneConnections(int nodeId, bool legacyTurns)
{
	RoadNode* node = getNode(nodeId);
	if (!node) return;
	const bool hadSignalPlacement = node->signalPlacement.has_value();

	// 旧接続の論理キー → ID マッピングを保持（信号フェーズの greenConnectionIds を維持するため）
	const auto makeKey = [](int fromEdge, int fromLane, int toEdge, int toLane)
	{
		return std::array<int,4>{fromEdge,fromLane,toEdge,toLane};
	};
	std::map<std::array<int,4>, int> oldKeyToId;
	HashSet<int> previousConnectionIds, previousEdgeIds;
	for (const auto& conn : node->laneConnections)
	{
		oldKeyToId[makeKey(conn.fromEdgeId, conn.fromLaneIndex, conn.toEdgeId, conn.toLaneIndex)] = conn.id;
		previousConnectionIds.insert(conn.id);
		previousEdgeIds.insert(conn.fromEdgeId);
		previousEdgeIds.insert(conn.toEdgeId);
	}

	node->laneConnections.clear();

	const auto allEdgeIds = node->edgeIds();
	if (allEdgeIds.size() < 2)
	{
		// All movements vanished; retain only intentionally empty all-red phases.
		if (node->signalPlacement)
		{
			node->signalPlacement->phases.remove_if([](const SignalPhaseDef& phase) { return !phase.greenConnectionIds.isEmpty(); });
		}
		return;
	}

	// ── エッジ方向マップ・直進ペア構築 ──
	const auto edgeDirs = buildEdgeDirs(nodeId);
	const auto pairs    = buildStraightPairs(nodeId, edgeDirs);

	// ── 車線参照 ──
	struct LaneRef
	{
		int   edgeId;
		int   laneIndex;
		float driverOffset; // 運転者視点の左右（負=左、正=右）
	};

	// Entry 車線（交差点に進入）を収集、運転者視点で左→右ソート
	auto collectEntryLanes = [&](int edgeId) -> Array<LaneRef>
	{
		const RoadEdge* edge = getEdge(edgeId);
		if (!edge || !edge->isRoadbedBuilt()) return {};
		Array<LaneRef> result;
		for (int i = 0; i < static_cast<int>(edge->lanes.size()); ++i)
		{
			const Lane& lane = edge->lanes[i];
			if (!lane.allows(TransportMode::Road) || (lane.op != OpState::Open && lane.op != OpState::Provisional)) continue;
			const bool exits =
				(lane.dir == LaneDir::Forward  && edge->nodeB == nodeId) ||
				(lane.dir == LaneDir::Backward && edge->nodeA == nodeId);
			if (!exits) continue;
			const bool isAtA = (edge->nodeA == nodeId);
			const float center = lane.centerAt(isAtA ? 0.0f : 1.0f);
			const float drvOff = (lane.dir == LaneDir::Forward) ? center : -center;
			result << LaneRef{ edgeId, i, drvOff };
		}
		result.sort_by([](const LaneRef& a, const LaneRef& b) { return a.driverOffset < b.driverOffset; });
		return result;
	};

	// Exit 車線（交差点から退出）を収集、オフセット昇順ソート
	auto collectExitLanes = [&](int edgeId) -> Array<LaneRef>
	{
		const RoadEdge* edge = getEdge(edgeId);
		if (!edge || !edge->isRoadbedBuilt()) return {};
		Array<LaneRef> result;
		for (int i = 0; i < static_cast<int>(edge->lanes.size()); ++i)
		{
			const Lane& lane = edge->lanes[i];
			if (!lane.allows(TransportMode::Road) || (lane.op != OpState::Open && lane.op != OpState::Provisional)) continue;
			const bool enters =
				(lane.dir == LaneDir::Forward  && edge->nodeA == nodeId) ||
				(lane.dir == LaneDir::Backward && edge->nodeB == nodeId);
			if (!enters) continue;
			const bool isAtA = (edge->nodeA == nodeId);
			const float center = lane.centerAt(isAtA ? 0.0f : 1.0f);
			const float drvOff = (lane.dir == LaneDir::Forward) ? center : -center;
			result << LaneRef{ edgeId, i, drvOff };
		}
		result.sort_by([](const LaneRef& a, const LaneRef& b) { return a.driverOffset < b.driverOffset; });
		return result;
	};

	// LaneConnection を生成して追加
	auto addConn = [&](const LaneRef& from, const LaneRef& to)
	{
		const RoadEdge* fromEdge = getEdge(from.edgeId);
		const RoadEdge* toEdge   = getEdge(to.edgeId);
		if (!fromEdge || !toEdge) return;
		const auto fromBez = getBezier(from.edgeId);
		const auto toBez   = getBezier(to.edgeId);
		if (!fromBez || !toBez) return;

		LaneConnection conn;
		const auto key = makeKey(from.edgeId, from.laneIndex, to.edgeId, to.laneIndex);
		if (const auto it = oldKeyToId.find(key); it != oldKeyToId.end())
			conn.id = it->second;
		else
		{
			if (node->nextConnectionId == std::numeric_limits<int>::max())
			{
				throw std::overflow_error("Road lane connection IDs exhausted");
			}
			conn.id = node->nextConnectionId++;
		}
		conn.fromEdgeId    = from.edgeId;
		conn.fromLaneIndex = from.laneIndex;
		conn.toEdgeId      = to.edgeId;
		conn.toLaneIndex   = to.laneIndex;
		conn.path = connectionPath(*this, *node, *fromEdge, *toEdge, *fromBez, *toBez, from.laneIndex, to.laneIndex);
		node->laneConnections << std::move(conn);
	};

	// N本のEntry車線をM本のExit車線に振り分けて接続を生成
	auto distribute = [&](const Array<LaneRef>& entries, const Array<LaneRef>& exits)
	{
		const int N = static_cast<int>(entries.size());
		const int M = static_cast<int>(exits.size());
		if (N == 0 || M == 0) return;

		if (M >= N)
		{
			// Exit が多い: 各 Entry に floor(M/N) 本、一番右に残り全て
			const int per = M / N;
			int ei = 0;
			for (int i = 0; i < N; ++i)
			{
				const int count = (i == N - 1) ? (M - ei) : per;
				for (int j = 0; j < count; ++j)
					addConn(entries[i], exits[ei + j]);
				ei += count;
			}
		}
		else
		{
			// Entry が多い: 各 Exit に floor(N/M) 本、一番右 Exit に残り全て
			const int per = N / M;
			int ni = 0;
			for (int j = 0; j < M; ++j)
			{
				const int count = (j == M - 1) ? (N - ni) : per;
				for (int i = 0; i < count; ++i)
					addConn(entries[ni + i], exits[j]);
				ni += count;
			}
		}
	};

	// ── 自動車専用道どうしの節点（本線の継ぎ目・分合流・変速車線の始終点・料金所前の往復路の分かれ目） ──
	// 交差点の方向別配分ではなく、節点での車線の横位置が近いものどうしをつなぐ。
	// 合流するランプは変速車線へ、本線の各車線はそのまま隣の区間の同じ位置の車線へ入る。
	const bool oneWayExpressway = node->attachments.size() >= 2 && node->attachments.all([&](const EdgeAttachment& attachment)
	{
		const RoadEdge* edge = getEdge(attachment.edgeId);
		return edge && edge->roadType == RoadType::Expressway && !edge->lanes.isEmpty();
	});
	if (oneWayExpressway)
	{
		struct Placed { LaneRef ref; Vec3 position; Vec2 heading; };
		Array<Placed> entries, exits;
		const auto place = [&](const LaneRef& ref)
		{
			const RoadEdge* edge = getEdge(ref.edgeId);
			const auto curve = getBezier(ref.edgeId);
			if (!curve) { return Placed{ ref, node->position, Vec2{ 1, 0 } }; }
			const auto end = calcLaneEndpoint(*curve, *edge, edge->lanes[ref.laneIndex], nodeId);
			const Vec3 travel = end.tangent * end.dirSign;
			const Vec2 heading = Vec2{ travel.x, travel.z }.lengthSq() > 1e-12 ? Vec2{ travel.x, travel.z }.normalized() : Vec2{ 1, 0 };
			return Placed{ ref, end.worldPos, heading };
		};
		for (const auto& attachment : node->attachments)
		{
			for (const auto& ref : collectEntryLanes(attachment.edgeId)) { entries << place(ref); }
			for (const auto& ref : collectExitLanes(attachment.edgeId)) { exits << place(ref); }
		}
		// 左の車線から順に見て、同じ距離なら左（路肩側）を選ぶ。
		entries.sort_by([](const Placed& a, const Placed& b) { return a.ref.driverOffset < b.ref.driverOffset; });
		exits.sort_by([](const Placed& a, const Placed& b) { return a.ref.driverOffset < b.ref.driverOffset; });
		// 節点の切り欠きで車線端は前後にずれるため、進行方向に直交する横位置だけを比べる。
		// 向きの基準は車線の最も多い区間（本線）。斜めに入るランプを基準にすると前後のずれが横位置に混ざる。
		Vec2 heading{ 1, 0 }; size_t widest = 0;
		for (const auto* group : { &entries, &exits })
		{
			for (const auto& placed : *group)
			{
				const size_t lanes = getEdge(placed.ref.edgeId)->lanes.size();
				if (lanes > widest) { widest = lanes; heading = placed.heading; }
			}
		}
		const auto horizontal = [&](Vec3 a, Vec3 b) { const Vec2 d{ a.x - b.x, a.z - b.z }; return Abs(heading.x * d.y - heading.y * d.x); };
		// 往復路の節点で、反対向きの車線へ折り返す接続を作らない。
		const auto sameWay = [](const Placed& entry, const Placed& exit) { return entry.heading.dot(exit.heading) > .2; };
		Array<bool> served(exits.size(), false);
		for (const auto& entry : entries)
		{
			size_t best = exits.size(); double nearest = Math::Inf;
			for (size_t i = 0; i < exits.size(); ++i)
			{
				if (exits[i].ref.edgeId == entry.ref.edgeId || !sameWay(entry, exits[i])) { continue; }
				const double distance = horizontal(entry.position, exits[i].position);
				if (distance < nearest - .05) { nearest = distance; best = i; }
			}
			if (best < exits.size()) { addConn(entry.ref, exits[best].ref); served[best] = true; }
		}
		// 分流先（ランプ・すり付け区間の車線）にも、最も近い進入車線からつなぐ。
		for (size_t i = 0; i < exits.size(); ++i)
		{
			if (served[i]) { continue; }
			const Placed* best = nullptr; double nearest = Math::Inf;
			for (const auto& entry : entries)
			{
				if (entry.ref.edgeId == exits[i].ref.edgeId || !sameWay(entry, exits[i])) { continue; }
				const double distance = horizontal(entry.position, exits[i].position);
				if (distance < nearest - .05) { nearest = distance; best = &entry; }
			}
			if (best) { addConn(best->ref, exits[i].ref); }
		}
		return;
	}

	// ── 方向種別 ──
	enum class TurnDir { AllDirections, Left, StraightLeft, Straight, StraightRight, Right };

	// ── 各ペアのエッジについて方向別接続を生成 ──
	for (const auto& pair : pairs)
	{
		for (const int entryEdgeId : pair)
		{
			const auto entryDirIt = edgeDirs.find(entryEdgeId);
			if (entryDirIt == edgeDirs.end()) continue;

			// ペア相手
			int pairedEdgeId = -1;
			if (pair.size() == 2)
				pairedEdgeId = (pair[0] == entryEdgeId) ? pair[1] : pair[0];

			// Entry 車線を収集
			auto entryLanes = collectEntryLanes(entryEdgeId);
			if (entryLanes.isEmpty()) continue;
			const int A = static_cast<int>(entryLanes.size());

			// ペア相手の Exit 車線
			auto pairedExits = (pairedEdgeId >= 0) ? collectExitLanes(pairedEdgeId) : Array<LaneRef>{};
			const int B = static_cast<int>(pairedExits.size());

			// 左右エッジを判定し、運転者から見た左から右の順に並べる。
			const Vec2 entryDir = entryDirIt->second;
			const Vec2 straightDir = (pairedEdgeId >= 0 && edgeDirs.count(pairedEdgeId))
				? edgeDirs.at(pairedEdgeId) : -entryDir;

			struct EdgeAngle { int edgeId; float angle; };
			Array<EdgeAngle> leftEdges, rightEdges;

			for (const auto& att : node->attachments)
			{
				if (att.edgeId == entryEdgeId || att.edgeId == pairedEdgeId) continue;
				const auto otherIt = edgeDirs.find(att.edgeId);
				if (otherIt == edgeDirs.end()) continue;

				const Vec2 otherDir = otherIt->second;
				// 外積: 正→右、負→左（運転者視点）
				const float cross = static_cast<float>(entryDir.x * otherDir.y - entryDir.y * otherDir.x);
				const float angleDot = static_cast<float>(std::clamp(
					straightDir.dot(otherDir), -1.0, 1.0));
				const float angle = static_cast<float>(std::acos(angleDot));

				if (cross < 0.0f)
					leftEdges << EdgeAngle{ att.edgeId, angle };
				else if (cross > 0.0f)
					rightEdges << EdgeAngle{ att.edgeId, angle };
			}

			leftEdges.sort_by([legacyTurns](const EdgeAngle& a, const EdgeAngle& b) { return legacyTurns ? a.angle < b.angle : a.angle > b.angle; });
			rightEdges.sort_by([](const EdgeAngle& a, const EdgeAngle& b) { return a.angle < b.angle; });

			// 左右 Exit 車線プールを構築（角度順に連結）
			Array<LaneRef> leftExitPool, rightExitPool;
			for (const auto& le : leftEdges)
				leftExitPool.append(collectExitLanes(le.edgeId));
			for (const auto& re : rightEdges)
				rightExitPool.append(collectExitLanes(re.edgeId));

			const int L = static_cast<int>(leftExitPool.size());
			const int R = static_cast<int>(rightExitPool.size());

			// ── Phase 1: 方向割り当て ──
			Array<TurnDir> laneDirs(A, TurnDir::Straight);

			if (A == 1)
			{
				laneDirs[0] = TurnDir::AllDirections;
			}
			else if (legacyTurns && B == 0)
			{
				// v23 までの保存データの照合用。余った進入車線に出口がなかったケースも再現する。
				const int left = Min(L, A - Min(R, (A + 1) / 2));
				const int right = Min(R, A - left);
				for (int i = 0; i < left; ++i) { laneDirs[i] = TurnDir::Left; }
				for (int i = 0; i < right; ++i) { laneDirs[A - 1 - i] = TurnDir::Right; }
			}
			else if (B == 0)
			{
				// 直進先がないときは全進入車線を曲がれる方向に振る。狭い出口への合流は distribute が扱う。
				if (L + R == 0) continue;
				const int leftCount = L == 0 ? 0 : R == 0 ? A
					: Clamp((A * L + (L + R) / 2) / (L + R), 1, A - 1);
				for (int i = 0; i < A; ++i)
					laneDirs[i] = i < leftCount ? TurnDir::Left : TurnDir::Right;
			}
			else if (A <= B)
			{
				laneDirs[0]     = TurnDir::StraightLeft;
				laneDirs[A - 1] = TurnDir::StraightRight;
			}
			else // A > B
			{
				int numLeft  = Min((A - B) / 2, L);
				int numRight = Min((A - B + 1) / 2, R);

				for (int i = 0; i < numLeft; ++i)
					laneDirs[i] = TurnDir::Left;
				for (int i = 0; i < numRight; ++i)
					laneDirs[A - 1 - i] = TurnDir::Right;

				// 補正: L>0 かつ左折なしなら一番左を左折直進に
				if (L > 0 && numLeft == 0)
					laneDirs[0] = TurnDir::StraightLeft;
			}

			// ── Phase 2: 方向別に接続を生成 ──
			Array<LaneRef> straightEntries, leftEntries, rightEntries;

			for (int i = 0; i < A; ++i)
			{
				switch (laneDirs[i])
				{
				case TurnDir::AllDirections:
					for (const auto& ex : pairedExits)    addConn(entryLanes[i], ex);
					for (const auto& ex : leftExitPool)   addConn(entryLanes[i], ex);
					for (const auto& ex : rightExitPool)  addConn(entryLanes[i], ex);
					break;
				case TurnDir::Straight:
					straightEntries << entryLanes[i];
					break;
				case TurnDir::StraightLeft:
					straightEntries << entryLanes[i];
					leftEntries     << entryLanes[i];
					break;
				case TurnDir::StraightRight:
					straightEntries << entryLanes[i];
					rightEntries    << entryLanes[i];
					break;
				case TurnDir::Left:
					leftEntries << entryLanes[i];
					break;
				case TurnDir::Right:
					rightEntries << entryLanes[i];
					break;
				}
			}

			distribute(straightEntries, pairedExits);
			distribute(leftEntries, leftExitPool);

			// 右折も進入・退出とも左から右の順で対応させ、並走する車線を交差させない。
			if (legacyTurns) { rightEntries.reverse(); }
			distribute(rightEntries, rightExitPool);
		}
	}

	// ── 自動信号設置 ──
	constexpr int kAutoSignalThreshold = 8;
	bool hasMajorApproach=false;
	for(const auto& attachment:node->attachments)
	{
		const RoadEdge* edge=getEdge(attachment.edgeId);
		if(!edge || edge->farmAccess) { continue; }
		hasMajorApproach |= edge->roadType==RoadType::Arterial || edge->roadType==RoadType::Highway
			|| (edge->roadType==RoadType::LocalRoad && edge->lanes.size()>2);
	}
	// 細い生活道路・畦道だけなら、接続数の多い四差路でも無信号とする。
	// 片側二車線では直進と右左折の接続数が多くても、細い脇道のたびに信号を設けない。
	if (hasMajorApproach && static_cast<int>(node->laneConnections.size()) > kAutoSignalThreshold
		&& !RoadPriority::through(*this,*node))
	{
		if (!node->signalPlacement)
		{
			SignalPlacement sp;
			sp.signalDefId = U"signal_3lamp";
			sp.phases = buildDefaultSignalPhases(nodeId);
			node->signalPlacement = sp;
		}
	}

	// Signal newly attached roads; retain authored controls on existing approaches.
	// Both source and destination refs count, including a previously outgoing-only arm.
	if (node->signalPlacement)
	{
		for (auto& attachment : node->attachments)
		{
			const RoadEdge* edge = getEdge(attachment.edgeId);
			if ((!hadSignalPlacement || !previousEdgeIds.contains(attachment.edgeId))
				&& edge && edge->lanes.any([](const Lane& lane) { return lane.allows(TransportMode::Road); }))
			{
				attachment.control = TrafficControl::Signal;
			}
		}

		// Preserve authored timing and surviving movement IDs. New movements receive
		// separate default groups, rather than sharing a potentially conflicting phase.
		auto& phases = node->signalPlacement->phases;
		if (!phases.isEmpty())
		{
			HashSet<int> currentIds, coveredIds;
			for (const auto& connection : node->laneConnections) { currentIds.insert(connection.id); }
			for (size_t index = phases.size(); index > 0; --index)
			{
				auto& phase = phases[index - 1];
				const bool hadMovements = !phase.greenConnectionIds.isEmpty();
				phase.greenConnectionIds.remove_if([&](int id) { return !currentIds.contains(id); });
				if (hadMovements && phase.greenConnectionIds.isEmpty()) { phases.remove_at(index - 1); }
			}
			for (const auto& phase : phases)
			{
				for (const int id : phase.greenConnectionIds) { coveredIds.insert(id); }
			}
			for (auto phase : buildDefaultSignalPhases(nodeId))
			{
				phase.greenConnectionIds.remove_if([&](int id)
				{
					return previousConnectionIds.contains(id) || coveredIds.contains(id);
				});
				if (!phase.greenConnectionIds.isEmpty()) { phases << std::move(phase); }
			}
		}
	}
}

void RoadNetwork::updateLaneConnectionPaths(int nodeId)
{
	RoadNode* node = getNode(nodeId);
	if (!node) return;

	for (auto& conn : node->laneConnections)
	{
		const RoadEdge* fromEdge = getEdge(conn.fromEdgeId);
		const RoadEdge* toEdge   = getEdge(conn.toEdgeId);
		if (!fromEdge || !toEdge) continue;

		const auto fromBez = getBezier(conn.fromEdgeId);
		const auto toBez   = getBezier(conn.toEdgeId);
		if (!fromBez || !toBez) continue;

		if (conn.fromLaneIndex >= static_cast<int>(fromEdge->lanes.size())) continue;
		if (conn.toLaneIndex   >= static_cast<int>(toEdge->lanes.size()))   continue;

		conn.path = connectionPath(*this, *node, *fromEdge, *toEdge, *fromBez, *toBez, conn.fromLaneIndex, conn.toLaneIndex);
	}
}

Array<SignalPhaseDef> RoadNetwork::buildDefaultSignalPhases(int nodeId) const
{
	const RoadNode* node = getNode(nodeId);
	if (!node) return {};

	constexpr float kMinPhaseDuration = 5.0f;       // 実時間秒
	constexpr float kDurationPerConnection = 2.0f;  // 実時間秒

	// エッジ方向マップ・直進ペア構築
	const auto edgeDirs = buildEdgeDirs(nodeId);
	const auto pairs    = buildStraightPairs(nodeId, edgeDirs);

	// フェーズの生成
	Array<SignalPhaseDef> phases;
	for (const auto& pair : pairs)
	{
		SignalPhaseDef phase;
		for (const auto& conn : node->laneConnections)
		{
			for (const int eid : pair)
			{
				if (conn.fromEdgeId == eid)
				{
					phase.greenConnectionIds << conn.id;
					break;
				}
			}
		}

		if (phase.greenConnectionIds.isEmpty()) continue;

		phase.duration = Max(
			static_cast<float>(phase.greenConnectionIds.size()) * kDurationPerConnection,
			kMinPhaseDuration);
		phases << std::move(phase);
	}

	return phases;
}
