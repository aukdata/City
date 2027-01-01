#pragma once
#include "RoadNetwork.hpp"

/// @brief 敷設時の分割除外と運行時の踏切生成で同じ交差条件を使う。
inline Optional<LevelCrossing> levelCrossingSite(const RoadEdge& rail, const CubicBezier& track,
	const RoadEdge& road, const CubicBezier& curve)
{
	if (!rail.hasRailLanes() || rail.lanes.size()!=1 || rail.useElevation || rail.tunnel || rail.depotTrack
		|| road.roadType!=RoadType::LocalRoad || road.lanes.size()>2 || !road.hasRoadLanes()
		|| road.hasRailLanes() || road.useElevation || road.tunnel) { return none; }
	const Vec2 a=track.p0.xz(), u=track.p3.xz()-a, b=curve.p0.xz(), v=curve.p3.xz()-b;
	const double det=u.cross(v);
	if (Abs(det)<.998*rail.length*road.length || Abs(det)<.01) { return none; }
	const float x=static_cast<float>((b-a).cross(v)/det*rail.length);
	const float y=static_cast<float>((b-a).cross(u)/det*road.length);
	if (Min(x,rail.length-x)<90 || y<road.cutoffA+24 || road.length-y<road.cutoffB+24) { return none; }
	const auto [left,right]=road.structuralSpanAt(y/road.length);
	const double width=Max(Abs(left),Abs(right));
	const Vec3 position=curve.positionAt(y);
	if (width>6.5 || position.distanceFrom(track.positionAt(x))>.24
		|| Abs(curve.tangentAt(y).dot(track.tangentAt(x)))>.06) { return none; }
	return LevelCrossing{road.id,rail.id,y,x,position,Vec3{v.x,0,v.y}.normalized(),width};
}
