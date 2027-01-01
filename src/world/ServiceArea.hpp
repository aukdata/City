#pragma once
#include "ParkingLayout.hpp"
#include "../road/RoadNetwork.hpp"
#include "../road/RoadGeometry.hpp"
#include "World.hpp"

/// @brief 一方通行の休憩施設。通路左の駐車列と売店の間を専用の歩道で結ぶ。
struct ServiceArea
{
	Vec3 center, along, left;
	double arc, grade, rise, shopWidth;
	int count;
	static constexpr double pitch = ParkingLayout::kBayWidth + .25;
	static constexpr double aisle = 7., row = 12.8, walk = 17., door = 20.;
	double halfRow() const { return count * pitch * .5; }
	double gate() const { return halfRow() + 14.; }
	double bay(int i) const { return (i + .5) * pitch - halfRow(); }

	/// @brief 取付部で横断勾配をつけ、通路・車室・停車姿勢を同じ高さにする。
	Vec3 at(double x, double z, double up = 0.) const
	{
		return center + along*x + left*z + Vec3{0, grade*x + rise*Clamp((z-2.)/(aisle-2.),0.,1.) + up, 0};
	}

	/// @brief 直線通路の両端に入出庫用の余裕を残す。分割・撤去で収まらなくなった車室は使わない。
	static Optional<ServiceArea> layout(const RoadEdge& edge, const CubicBezier& curve, const RoadObject& object, const World& world)
	{
		if (edge.lanes.size()!=1 || edge.lanes.front().dir!=LaneDir::Forward || !isPassable(edge,0)) { return none; }
		const float s = object.arcPos;
		const double room = Min(s-edge.cutoffA,curve.totalLength-s-edge.cutoffB);
		const int bays = Min(object.scale>1.2f ? 28 : 12, static_cast<int>((room-21.)*2/pitch));
		if (bays<4) { return none; }
		Vec3 center = curve.positionAt(s);
		const Vec3 tangent = curve.tangentAt(s), left = -tangentToRight(tangent);
		const Vec3 along{left.z,0,-left.x};
		const auto ground = [&](Vec3 p) { return world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z)); };
		center.y = RoadGeometry::markingY(edge,center,ground(center));
		ServiceArea area{center,along,left,s,tangent.y/Max(.001,tangent.xz().length()),0.,Min(bays*pitch,object.scale>1.2f ? 32. : 15.),bays};
		for (double x : {-area.gate(),area.gate()})
		{
			const Vec3 p = curve.positionAt(static_cast<float>(s+x));
			if (area.at(x,0).xz().distanceFrom(p.xz())>.12 || Abs(area.at(x,0).y-(edge.usesDesignHeight()?p.y:ground(p))-kRoadLineLift)>.18) { return none; }
		}
		double raise = 0;
		for (double x=-area.gate();x<=area.gate();x+=4.)
		{
			for (const double z : {aisle,row,walk,door})
			{
				const Vec3 p = area.at(x,z);
				raise = Max(raise,ground(p)+.08-p.y);
			}
		}
		area.rise=Min(.65,raise);
		return area;
	}
};
