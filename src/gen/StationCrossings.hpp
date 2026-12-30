#pragma once
#include "../road/JunctionCrossings.hpp"
#include "../railway/TrainNetwork.hpp"

namespace StationCrossings
{
	/// @brief 新規生成時、駅前広場かターミナルに近い広歩道の信号交差点を一駅につき一か所まで選ぶ。
	/// @details 駅に一番近い隅から向かいの隅へ一つだけ横断を追加する。手動の指定は変更しない。
	inline void install(RoadNetwork& roads, const Array<TrackNode>& stationsInCity)
	{
		constexpr double kReach = 140.;
		constexpr float kMinimumWidth = 2.f, kWideSidewalk = 2.5f;
		Array<Vec2> stations;
		for (const auto& station : stationsInCity)
		{
			if (!station.isValid() || !station.isPassengerStation()
				|| (!station.forecourt && station.stationKind != StationKind::Terminal)) { continue; }
			stations << (station.forecourt ? station.forecourt->streetAccess : station.entrance.value_or(station.position)).xz();
		}
		if (stations.isEmpty()) { return; }
		Array<int> candidates;
		for (const auto& node : roads.nodes())
		{
			if (node.id < 0 || !node.signalPlacement || node.attachments.size() != 4
				|| node.signalPlacement->pedestrianControl != PedestrianControl::Concurrent) { continue; }
			if (stations.any([&](Vec2 station) { return station.distanceFromSq(node.position.xz()) <= Square(kReach); }))
			{
				candidates << node.id;
			}
		}
		for (const auto& station : stations)
		{
			double best = Square(kReach);
			Optional<int> selected;
			auto mode = PedestrianControl::Exclusive;
			for (const int id : candidates)
			{
				const auto& node = *roads.getNode(id);
				const double distance = station.distanceFromSq(node.position.xz());
				if (distance >= best || node.signalPlacement->pedestrianControl != PedestrianControl::Concurrent) { continue; }
				const auto plan = JunctionCrossings::build(roads, node, PedestrianControl::BothDiagonals);
				if (!plan.separated()) { continue; }
				double narrowest = Math::Inf, widest = 0;
				for (const auto& arm : plan.arms)
				{
					for (const auto& part : roads.getEdge(arm.edgeId)->parts)
					{
						if (part.type != RoadPartType::Sidewalk || part.build != BuildState::Built) { continue; }
						const double width = arm.atA ? part.widthA() : part.widthB();
						narrowest = Min(narrowest, width);
						widest = Max(widest, width);
					}
				}
				if (narrowest < kMinimumWidth || widest < kWideSidewalk) { continue; }
				best = distance;
				selected = id;
				const auto reach = [&](const JunctionCrossings::Diagonal& line)
				{
					return Min(station.distanceFromSq(plan.corners[line.from].point().xz()),
						station.distanceFromSq(plan.corners[line.to].point().xz()));
				};
				mode = reach(plan.diagonals[0]) <= reach(plan.diagonals[1])
					? PedestrianControl::DiagonalA : PedestrianControl::DiagonalB;
			}
			if (selected) { roads.getNode(*selected)->signalPlacement->pedestrianControl = mode; }
		}
	}
}
