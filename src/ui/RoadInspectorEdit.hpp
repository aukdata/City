#pragma once
#include "../road/RoadNetwork.hpp"

/// @brief Apply road inspector edits through the scene's network notification callback.
namespace RoadInspectorEdit
{
	/// @brief 一般道の一様な断面だけを対象に、車線幅の変更に合わせて路肩・歩道を幅を保って移動する。
	inline bool resizeCarriageway(RoadEdge& edge,float delta)
	{
		if ((edge.roadType!=RoadType::Arterial && edge.roadType!=RoadType::LocalRoad)
			|| edge.tunnel || edge.useElevation || edge.lanes.isEmpty() || !edge.isRoadbedBuilt()) { return false; }
		float lo=Math::InfF,hi=-Math::InfF;
		for (const auto& l : edge.lanes)
		{
			if (l.type!=LaneType::Normal || Abs(l.offsetA_L-l.offsetB_L)>.001f || Abs(l.offsetA_R-l.offsetB_R)>.001f
				|| l.offsetA_R-l.offsetA_L<2.5f) { return false; }
			lo=Min(lo,l.offsetA_L);
			hi=Max(hi,l.offsetA_R);
		}
		const float scale=1.f+delta/(hi-lo);
		for (const auto& l : edge.lanes)
		{
			if (!InRange((l.offsetA_R-l.offsetA_L)*scale,2.5f,4.25f)) { return false; }
		}
		const float mid=(hi+lo)*.5f;
		const auto move=[&](float& x) { x+=(Clamp(x,lo,hi)-mid)*(scale-1.f); };
		for (auto& lane : edge.lanes)
		{
			move(lane.offsetA_L); move(lane.offsetA_R); move(lane.offsetB_L); move(lane.offsetB_R);
			lane.nominalWidth=lane.offsetA_R-lane.offsetA_L;
		}
		for (auto& part : edge.parts)
		{
			move(part.offsetA_L); move(part.offsetA_R); move(part.offsetB_L); move(part.offsetB_R);
		}
		return true;
	}

	/// @brief Preserve section widget identities and refresh connectivity before notifying simulation.
	template <class Edit, class Notify>
	[[nodiscard]] inline bool editSections(RoadNetwork& network,
		RoadEdge& edge, Edit&& edit, Notify&& notify)
	{
		if (!edit(edge))
		{
			return false;
		}
		network.rebuildNodeConnectivity(edge.nodeA, edge.nodeB);
		notify(edge.nodeA, edge.nodeB);
		return true;
	}

	/// @brief Preserve the numeric widget's value identity and commit only actual speed changes.
	template <class Edit, class Notify>
	[[nodiscard]] inline bool editSpeedLimit(RoadEdge& edge, Edit&& edit,
		Notify&& notify)
	{
		const float previousSpeedLimit = edge.speedLimit;
		edit(edge.speedLimit);
		if (edge.speedLimit == previousSpeedLimit)
		{
			return false;
		}
		notify(edge.nodeA, edge.nodeB);
		return true;
	}
}
