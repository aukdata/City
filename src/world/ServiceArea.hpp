#pragma once
#include "ParkingLayout.hpp"
#include "../road/RoadNetwork.hpp"
#include "../road/RoadGeometry.hpp"
#include "World.hpp"

/// @brief 休憩施設の車室・場内通路・歩道。x は進行方向、z は本線から店舗に向かう方向。
struct ServiceArea
{
	Vec3 center, along, left;
	double arc, grade, rise, shopWidth;
	int cars, trucks;
	bool garden;
	static constexpr double pitch = ParkingLayout::kBayWidth + .25;
	static constexpr double truckPitch=5.5, truckRow=16.5, truckHalf=7.25, turnRadius=11.;
	static constexpr Vec2 truckAxis{.6,.8};
	static constexpr double truckAisle=truckRow-truckHalf*truckAxis.y-turnRadius*(1.-truckAxis.x);
	static constexpr double aisle = 28.5, row = 34.3, walk = 39., door = 42.;
	static constexpr double taper = 58., lead = 70.;
	int count() const { return cars+trucks; }
	bool heavy(int i) const { return i>=cars; }
	double halfRow() const { return cars*.5*pitch+3.+(garden ? 6. : 0.); }
	double gate() const { return halfRow()+lead; }

	/// @brief 中央の横断口と、余裕がある土地では駐車列の途中にも植栽帯を確保する。
	double bay(int i) const
	{
		const bool freight=heavy(i);
		const int n=freight ? trucks : cars;
		const int j=(freight ? i-cars : i)-n/2;
		const int k=j<0 ? -j-1 : j;
		const double gap=garden && k>=n/4 ? 6. : 0.;
		return (j<0 ? -1. : 1.)*((freight ? 6. : 3.)+(k+.5)*(freight ? truckPitch : pitch)+gap);
	}

	/// @brief 分岐・合流のすり付け。車路の中心軌跡と舗装の外周を同じ曲線から求める。
	static double blend(double t) { t=Clamp(t,0.,1.); return t*t*(3.-2.*t); }
	double boundary(double x) const
	{
		return 2.5+39.5*blend((gate()-Abs(x))/taper);
	}

	/// @brief 取付部で横断勾配をつけ、通路・車室・停車姿勢を同じ高さにする。
	Vec3 at(double x, double z, double up = 0.) const
	{
		return center + along*x + left*z + Vec3{0, grade*x + rise*Clamp((z-2.)/10.,0.,1.) + up, 0};
	}

	/// @brief 直線通路の両端に入出庫用の余裕を残す。分割・撤去で収まらなくなった車室は使わない。
	static Optional<ServiceArea> layout(const RoadEdge& edge, const CubicBezier& curve, const RoadObject& object, const World& world)
	{
		if (edge.lanes.size()!=1 || edge.lanes.front().dir!=LaneDir::Forward || !isPassable(edge,0)) { return none; }
		const float s = object.arcPos;
		const double room = Min(s-edge.cutoffA,curve.totalLength-s-edge.cutoffB);
		const bool large=object.scale>1.2f;
		const Vec3 centerPoint=curve.positionAt(s);
		const Vec3 tangent=curve.tangentAt(s), left=-tangentToRight(tangent);
		const Vec3 along{left.z,0,-left.x};
		const auto ground=[&](Vec3 p) { return world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z)); };
		ServiceArea area{centerPoint,along,left,s,tangent.y/Max(.001,tangent.xz().length()),0.,0.,0,0,false};
		area.center.y=RoadGeometry::markingY(edge,centerPoint,ground(centerPoint));
		const int pairs=Min(large ? 23 : 13,static_cast<int>((room-lead-11.)/pitch));
		if (pairs<6) { return none; }
		// 外周まで平坦で、標準台数を削らずに列を分割できる土地だけを緑地型にする。
		double relief=0.;
		for (double x : {-pairs*pitch,0.,pairs*pitch})
		{
			const Vec3 base=area.at(x,0);
			for (double z : {truckRow,door,door+12.})
			{
				relief=Max(relief,Abs(static_cast<double>(ground(area.at(x,z))-ground(base))));
			}
		}
		area.garden=room>=pairs*pitch+lead+17. && relief<.85;
		area.cars=pairs*2;
		area.trucks=2*static_cast<int>((pairs*pitch-6.)/truckPitch);
		area.shopWidth=Min(large ? 56. : 25.,area.halfRow()*1.32);
		for (double x : {-area.gate(),area.gate()})
		{
			const Vec3 p = curve.positionAt(static_cast<float>(s+x));
			if (area.at(x,0).xz().distanceFrom(p.xz())>.12 || Abs(area.at(x,0).y-(edge.usesDesignHeight()?p.y:ground(p))-kRoadLineLift)>.18) { return none; }
		}
		double raise = 0;
		for (double x=-area.gate();x<=area.gate();x+=4.)
		{
			for (const double z : {truckAisle,truckRow,aisle,row,walk,door})
			{
				if (z>area.boundary(x)) { continue; }
				const Vec3 p = area.at(x,z);
				raise = Max(raise,ground(p)+.08-p.y);
			}
		}
		area.rise=Min(1.2,raise);
		return area;
	}
};
