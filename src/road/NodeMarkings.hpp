#pragma once
#include "RoadNetwork.hpp"

/// @brief ノード内（分合流部・交差点）の区画線と導流帯。
/// @details 市街地の指導線と隅切りは JunctionGuidance で路面に合わせて組み立てる。
///   保存する端点対の自動生成は、自動車専用道だけが 3 本以上集まる節点（高速道路の分岐・合流）で、
///   車線の左右の境界線を切り口から切り口へ引き、同じ点から別の道路へ分かれる（または別の道路から同じ点へ集まる）
///   2 本の線の間を導流帯にする。利用者が編集したノード（RoadNode::customMarkings）は保存された線・導流帯をそのまま使う。
namespace NodeMarkings
{
	struct Set
	{
		Array<NodeMarkingLine> lines;
		Array<NodeMarkingZone> zones;
	};

	/// @brief 線種の強さ。2 本の道路で線種が違う境界は強いほうを引く（実線 > 太い破線 > 破線）。
	inline int strength(LineType type)
	{
		switch (type)
		{
		case LineType::None: return 0;
		case LineType::DashedWhite: return 1;
		case LineType::DashedWhiteThick: return 2;
		case LineType::SolidWhite: return 3;
		case LineType::SolidYellow: return 4;
		case LineType::DoubleYellow: return 5;
		}
		return 0;
	}

	inline LineType stronger(LineType a, LineType b) { return strength(a) >= strength(b) ? a : b; }

	/// @brief 自動で引くノードか（自動車専用道だけが 3 本以上集まる分合流部）。
	inline bool automaticApplies(const RoadNetwork& network, const RoadNode& node)
	{
		if (node.attachments.size() < 3) { return false; }
		for (const auto& attachment : node.attachments)
		{
			const auto* edge = network.getEdge(attachment.edgeId);
			if (!edge || edge->roadType != RoadType::Expressway) { return false; }
		}
		return true;
	}

	/// @brief 中央無標示で、両側に外側線を指定した生活道路。無区画の路地や農道には足さない。
	inline bool localOutlines(const RoadEdge& edge)
	{
		if (edge.roadType != RoadType::LocalRoad || edge.farmAccess || edge.lanes.isEmpty()
			|| edge.lanes.size() > 2 || !edge.hasRoadLanes()) { return false; }
		return edge.lanes.front().lineLeft == LineType::SolidWhite && edge.lanes.back().lineRight == LineType::SolidWhite
			&& (edge.lanes.size() == 1 || (edge.lanes.front().lineRight == LineType::None && edge.lanes.back().lineLeft == LineType::None));
	}

	/// @brief 付加車線付き幹線と、車線数が少なくても中央帯の広いバイパス。
	inline bool wideStreet(const RoadEdge& edge)
	{
		return edge.roadType == RoadType::Arterial && (edge.lanes.size() >= 3
			|| edge.parts.any([](const RoadPart& part) { return part.type == RoadPartType::Median && part.build == BuildState::Built; }));
	}

	/// @brief 高速用の舗装延長や端点編集を起動せず、市街地の描画候補だけを選ぶ。
	inline bool streetApplies(const RoadNetwork& network, const RoadNode& node)
	{
		if (node.type != NodeType::Intersection || node.attachments.size() < 3 || node.customMarkings) { return false; }
		bool outlined = false;
		bool wide = false;
		for (const auto& arm : node.attachments)
		{
			const auto* edge = network.getEdge(arm.edgeId);
			if (!edge || !edge->isRoadbedBuilt() || !edge->hasRoadLanes() || edge->hasRailLanes()
				|| (edge->roadType != RoadType::Arterial && edge->roadType != RoadType::LocalRoad)
				|| (edge->edgeState != EdgeState::Open && edge->edgeState != EdgeState::Existing)) { return false; }
			outlined |= localOutlines(*edge);
			wide |= wideStreet(*edge);
		}
		return outlined || (wide && !node.laneConnections.isEmpty());
	}

	/// @brief 切り口間を結ぶ線を使うノードか（手で設定した、または高速の自動対象）。
	inline bool applies(const RoadNetwork& network, const RoadNode& node)
	{
		return node.customMarkings || automaticApplies(network, node);
	}

	/// @brief 道路のノード側の切り口での車線の境界（横位置と線種）。横位置の小さい順。
	inline Array<std::pair<float, LineType>> boundaries(const RoadEdge& edge, int nodeId)
	{
		const bool atA = edge.nodeA == nodeId;
		Array<std::pair<float, LineType>> result;
		const auto add = [&](float lateral, LineType type)
		{
			for (auto& [existing, existingType] : result)
			{
				if (Abs(existing - lateral) < .05f) { existingType = stronger(existingType, type); return; }
			}
			result << std::pair{ lateral, type };
		};
		for (const auto& lane : edge.lanes)
		{
			add(atA ? lane.offsetA_L : lane.offsetB_L, lane.lineLeft);
			add(atA ? lane.offsetA_R : lane.offsetB_R, lane.lineRight);
		}
		result.sort_by([](const auto& a, const auto& b) { return a.first < b.first; });
		return result;
	}

	inline bool sameEnd(const NodeLineEnd& a, const NodeLineEnd& b) { return a.edgeId == b.edgeId && Abs(a.lateral - b.lateral) < .05f; }

	inline Set automatic(const RoadNetwork& network, int nodeId)
	{
		Set set;
		const RoadNode* node = network.getNode(nodeId);
		if (!node || !automaticApplies(network, *node)) { return set; }
		const auto addLine = [&](NodeLineEnd from, NodeLineEnd to, LineType type)
		{
			if (type == LineType::None) { return; }
			for (auto& line : set.lines)
			{
				if (sameEnd(line.from, from) && sameEnd(line.to, to)) { line.type = stronger(line.type, type); return; }
			}
			set.lines << NodeMarkingLine{ from, to, type };
		};
		// 線は車線接続ではなく、つながる 2 本の道路で進行方向の横位置がそろう車線境界どうしを結ぶ。
		// （分合流点の車線接続は 1 車線ずれて結ばれることがあり、それに沿うと線が車線を斜めに横切る。）
		struct Boundary { float travel; float raw; LineType type; };
		const auto travelBoundaries = [&](const RoadEdge& edge, bool outgoing) -> Array<Boundary>
		{
			const bool atA = edge.nodeA == nodeId;
			Array<Boundary> result;
			for (const auto& lane : edge.lanes)
			{
				// 独自の外周線を持つ場内車路など、両側無標示の車線へランプの線を分岐させない。
				if (!lane.allows(TransportMode::Road) || (lane.lineLeft==LineType::None && lane.lineRight==LineType::None)) { continue; }
				// 流入側はノードへ向かう車線、流出側はノードから出る車線だけ。
				const bool laneForward = lane.dir == LaneDir::Forward;
				const bool towardNode = laneForward ? !atA : atA;
				if (outgoing == towardNode) { continue; }
				// 進行方向の左右。A→B に走る車線は raw のまま、B→A は反転。
				const bool travelForward = laneForward;
				const float l = atA ? lane.offsetA_L : lane.offsetB_L, r = atA ? lane.offsetA_R : lane.offsetB_R;
				const auto add = [&](float raw, LineType type)
				{
					const float travel = travelForward ? raw : -raw;
					for (auto& existing : result)
					{
						if (Abs(existing.travel - travel) < .05f) { existing.type = stronger(existing.type, type); return; }
					}
					result << Boundary{ travel, raw, type };
				};
				add(l, travelForward ? lane.lineLeft : lane.lineRight);
				add(r, travelForward ? lane.lineRight : lane.lineLeft);
			}
			return result;
		};
		HashSet<int64> linked;
		for (const auto& connection : node->laneConnections) { linked.insert(static_cast<int64>(connection.fromEdgeId) * 1000003 + connection.toEdgeId); }
		for (const auto& fromAttachment : node->attachments)
		{
			const RoadEdge* from = network.getEdge(fromAttachment.edgeId);
			if (!from) { continue; }
			const auto fromBoundaries = travelBoundaries(*from, false);
			for (const auto& toAttachment : node->attachments)
			{
				const RoadEdge* to = network.getEdge(toAttachment.edgeId);
				if (!to || to->id == from->id || !linked.contains(static_cast<int64>(from->id) * 1000003 + to->id)) { continue; }
				for (const auto& b : travelBoundaries(*to, true))
				{
					for (const auto& a : fromBoundaries)
					{
						// 片方だけ線のない境界（料金所側の 2 車線の中央など）は、もう一方の線を節点の中へ延ばす。
						if (Abs(a.travel - b.travel) >= .3f || stronger(a.type, b.type) == LineType::None) { continue; }
						addLine(NodeLineEnd{ from->id, a.raw }, NodeLineEnd{ to->id, b.raw }, stronger(a.type, b.type));
					}
				}
			}
		}
		// 導流帯: 同じ点から別の道路へ分かれる 2 本（分流）、別の道路から同じ点へ集まる 2 本（合流）の間。
		// 1 つの分合流につき、開いた側の端どうしが最も近い（向かい合う内側の）2 本だけを使う。
		const auto endPosition = [&](const NodeLineEnd& end) -> Vec2
		{
			const RoadEdge* edge = network.getEdge(end.edgeId);
			const auto bez = network.getBezier(end.edgeId);
			if (!edge || !bez) { return node->position.xz(); }
			const float s = edge->nodeA == nodeId ? 0.0f : bez->totalLength;
			const Vec3 p = bez->positionAt(s) + tangentToRight(bez->tangentAt(s)) * static_cast<double>(end.lateral);
			return p.xz();
		};
		// 導流帯は本線（車線境界の破線のある車道）の分合流だけ。ランプどうしの分岐（料金所側）は分離帯がすぐ始まり、
		// 線の間の舗装がほとんど残らないので、縁の線だけを引く。
		bool rampOnly = true;
		for (const auto& attachment : node->attachments)
		{
			const RoadEdge* edge = network.getEdge(attachment.edgeId);
			if (edge && edge->lanes.any([](const Lane& lane) { return lane.lineLeft == LineType::DashedWhite || lane.lineRight == LineType::DashedWhite; })) { rampOnly = false; }
		}
		struct Candidate { int i, j; int edgeLow, edgeHigh; double gap; };
		Array<Candidate> candidates;
		for (size_t i = 0; i < set.lines.size(); ++i)
		{
			for (size_t j = i + 1; j < set.lines.size(); ++j)
			{
				const auto& p = set.lines[i];
				const auto& q = set.lines[j];
				const bool split = sameEnd(p.from, q.from) && p.to.edgeId != q.to.edgeId;
				const bool join = sameEnd(p.to, q.to) && p.from.edgeId != q.from.edgeId;
				if (!split && !join) { continue; }
				const NodeLineEnd& openP = split ? p.to : p.from;
				const NodeLineEnd& openQ = split ? q.to : q.from;
				candidates << Candidate{ static_cast<int>(i), static_cast<int>(j),
					Min(openP.edgeId, openQ.edgeId), Max(openP.edgeId, openQ.edgeId), endPosition(openP).distanceFrom(endPosition(openQ)) };
			}
		}
		for (size_t k = 0; k < candidates.size(); ++k)
		{
			const auto& c = candidates[k];
			bool best = true;
			for (size_t m = 0; m < candidates.size() && best; ++m)
			{
				const auto& o = candidates[m];
				if (m == k || o.edgeLow != c.edgeLow || o.edgeHigh != c.edgeHigh) { continue; }
				// 同じ 2 本の道路の間の分合流（共有する端が違っても同じ導流帯）は、最も近い組だけ残す。
				if (o.gap < c.gap - 1e-6 || (Abs(o.gap - c.gap) <= 1e-6 && m < k)) { best = false; }
			}
			if (best && !rampOnly) { set.zones << NodeMarkingZone{ c.i, c.j, NodeZonePattern::Chevron }; }
		}
		return set;
	}

	/// @brief 描画に使う線と導流帯。手で設定したノードは保存した内容、そうでなければ自動。
	inline Set effective(const RoadNetwork& network, int nodeId)
	{
		const RoadNode* node = network.getNode(nodeId);
		if (!node) { return {}; }
		if (node->customMarkings) { return Set{ node->markingLines, node->markingZones }; }
		return automatic(network, nodeId);
	}
}
