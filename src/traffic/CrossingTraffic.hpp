#pragma once
#include "LaneVehicleIndex.hpp"
#include "TrafficCommon.hpp"

namespace JunctionCrossings
{
	/// @brief 自由運転車は弧長を更新しないため、車体の現在位置を四つの横断歩道の外縁と照合する。
	[[nodiscard]] inline bool drivenInside(const Plan& plan, const Vehicle& car)
	{
		constexpr double kHeightTolerance = 2.5, kHalfWidth = 1.25;
		const Vec3 heading{ Sin(car.heading), 0, Cos(car.heading) };
		const Vec3 right = tangentToRight(heading);
		const double halfLength = TrafficSpawn::vehicleLength(car.type) * .5;
		bool sameLevel = false;
		for (const auto& arm : plan.arms)
		{
			const Vec3 outward = tangentToRight(arm.left - arm.right);
			const Vec3 delta = car.position - arm.left.lerp(arm.right, .5);
			const double extent = Abs(outward.dot(heading)) * halfLength + Abs(outward.dot(right)) * kHalfWidth;
			if (outward.dot(delta) > arm.halfDepth + extent) { return false; }
			sameLevel |= Abs(delta.y) < kHeightTolerance;
		}
		return sameLevel;
	}

	/// @brief 全方向の旋回車、停止線を越えた流入車、流出車の後端を同じスナップショットで確かめる。
	[[nodiscard]] inline bool occupied(int node, const Plan& plan, const LaneVehicleIndex& traffic,
		const SimGraph& graph, const Optional<Vehicle>& driven)
	{
		if (!traffic.nodeVehicles(node).isEmpty()) { return true; }
		if (driven && drivenInside(plan, *driven)) { return true; }
		for (const auto& arm : plan.arms)
		{
			const auto* edge = graph.getEdge(arm.edgeId);
			if (!edge) { return true; }
			for (int lane = 0; lane < static_cast<int>(edge->lanes.size()); ++lane)
			{
				const auto nearest = traffic.neighbors(edge->id, lane, arm.atA ? 0.f : edge->length, arm.atA, -1);
				if (nearest.front && arm.occupied(nearest.front->arc, nearest.front->length,
					TrafficCommon::isForwardLane(*edge, lane))) { return true; }
			}
		}
		return false;
	}

	/// @brief 停止線を越えた車は交差点を退出させる。未進入車は粗い更新でも停止線手前で止める。
	[[nodiscard]] inline Optional<float> stopLimit(float distanceToMouth, float stopLine, float length, float margin)
	{
		const float distance = distanceToMouth - stopLine - length * .5f;
		if (distance < 0) { return none; }
		return Max(0.f, distance - margin);
	}
}
