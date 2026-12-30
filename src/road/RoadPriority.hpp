#pragma once
#include "RoadNetwork.hpp"

/// @brief 信号の自動設置、脇道の一時停止と交差点内の区画線で同じ幹線を使う。
namespace RoadPriority
{
	struct Through
	{
		const RoadEdge* first;
		const RoadEdge* second;

		[[nodiscard]] bool contains(int id) const { return first->id == id || second->id == id; }
	};

	/// @brief 直進する幹線に生活道路が取り付く丁字路・十字路。信号、分合流、同格の交差道路は除く。
	[[nodiscard]] inline Optional<Through> through(const RoadNetwork& network,const RoadNode& node)
	{
		if (node.signalPlacement || node.attachments.size() < 3 || node.attachments.size() > 4) { return none; }
		const RoadEdge* a = nullptr;
		const RoadEdge* b = nullptr;
		float sideWidth = 0;
		for (const auto& arm : node.attachments)
		{
			const auto* edge = network.getEdge(arm.edgeId);
			if (!edge || edge->useElevation || edge->tunnel || !edge->hasRoadLanes() || !edge->isRoadbedBuilt()
				|| arm.control == TrafficControl::Signal) { return none; }
			if (edge->roadType == RoadType::Arterial)
			{
				if (arm.control != TrafficControl::None || b) { return none; }
				if (a) { b = edge; } else { a = edge; }
			}
			else
			{
				if (edge->roadType != RoadType::LocalRoad || edge->lanes.size() > 2) { return none; }
				sideWidth = Max(sideWidth,edge->totalWidth());
			}
		}
		if (!a || !b || a->lanes.size() != b->lanes.size() || a->lanes.size() < 2) { return none; }
		// 駅前の広い歩道で総幅が並んでも、中央線のある幹線に細い生活道路が出る関係は変わらない。
		if (sideWidth > Min(a->totalWidth(),b->totalWidth()) * .82f)
		{
			const auto laneWidth = [&](const RoadEdge& edge)
			{
				float width = 0;
				for (const auto& lane : edge.lanes)
				{
					width += edge.nodeA == node.id ? lane.offsetA_R - lane.offsetA_L : lane.offsetB_R - lane.offsetB_L;
				}
				return width;
			};
			if (a->lanes.front().lineRight == LineType::None || b->lanes.front().lineRight == LineType::None) { return none; }
			const float mainWidth = Min(laneWidth(*a),laneWidth(*b));
			for (const auto& arm : node.attachments)
			{
				if (arm.edgeId == a->id || arm.edgeId == b->id) { continue; }
				const auto& side = *network.getEdge(arm.edgeId);
				if (side.speedLimit >= Min(a->speedLimit,b->speedLimit) || laneWidth(side) > mainWidth - .4f
					|| (side.lanes.size() == 2 && side.lanes.front().lineRight != LineType::None)) { return none; }
			}
		}

		const auto heading = [&](const RoadEdge& road)
		{
			const Vec2 outward = ((road.nodeA == node.id ? road.ctrlA : road.ctrlB) - node.position).xz();
			return outward.lengthSq() > 1e-8 ? outward.normalized() : Vec2{0,0};
		};
		const Vec2 first = heading(*a), second = heading(*b);
		if (first.dot(second) > -.90) { return none; }
		for (const auto& arm : node.attachments)
		{
			if (arm.edgeId == a->id || arm.edgeId == b->id) { continue; }
			const Vec2 side = heading(*network.getEdge(arm.edgeId));
			if (side.lengthSq() < .5 || Max(Abs(first.dot(side)),Abs(second.dot(side))) > .72) { return none; }
		}
		return Through{a,b};
	}
}
