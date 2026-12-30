#pragma once
#include "ZoneGrid.hpp"

/// @brief 路面の白線、車両の経路、降車後の歩行に共通の平面駐車場の寸法 [m]。
struct ParkingLayout
{
	static constexpr double kBayWidth = 2.65, kBayDepth = 5.5;
	static constexpr double kTurnClearance=3.5, kSideCourtDepth=11.2, kGateHalf=1.7;
	Vec2 mouth, along, across;
	double length, width;
	int count;
	bool single;
	double pitch, rowOffset, aisle;
	double approach = 0.; ///< 道路境界から奥の車室列までの専用通路の長さ [m]。

	Optional<Vec2> sideGate; ///< 建物の脇を通って奥の車路へ直角に入る場合の道路側入口。

	ParkingLayout(Vec2 front, Vec2 inward, double depth, double span)
		: mouth{ front }, along{ inward }, across{ -inward.y, inward.x }, length{ depth }, width{ span }
		, count{ Max(1, static_cast<int>(Round(span < 10. ? span / kBayWidth : depth / 2.6))) }, single{ span < 16. }
		, pitch{ (span < 10. ? span : depth) / count }, rowOffset{ span * .5 - 2.8 }, aisle{ single && span >= 10. ? -2.65 : 0. } {}

	/// @brief 駐車場の独立した区画と、建物グリッドにある小規模な時間貸しを同じ形にする。
	static Optional<ParkingLayout> from(const Chunk& chunk, const LandPatch& patch)
	{
		if (patch.type==LandPatchType::OpenParking && patch.polygon.size()==6)
		{
			// L字の敷地。入口を結ぶ辺は5→0。左右どちらに曲がる場合も角の外側が長辺となる。
			const auto& p=patch.polygon;
			const int outer=p[0].distanceFromSq(p[1])>p[5].distanceFromSq(p[4]) ? 0 : 5;
			const int far=outer==0 ? 1 : 4;
			const int back=outer==0 ? 2 : 3;
			const Vec2 gate=(p[0]+p[5])*.5;
			const double depth=p[outer].distanceFrom(p[far]);
			const double span=p[far].distanceFrom(p[back]);
			const double neck=depth-kSideCourtDepth;
			const double length=span-kGateHalf-kTurnClearance;
			if (neck<1. || length<2*kBayWidth-.01) { return none; }
			const Vec2 inward=(p[far]-p[outer])/depth, row=(p[back]-p[far])/span;
			ParkingLayout court{gate+inward*(neck+kSideCourtDepth*.5)+row*kTurnClearance,row,length,kSideCourtDepth};
			court.sideGate=gate;
			court.approach=neck;
			court.aisle=court.across.dot(inward)>0 ? -2.65 : 2.65;
			court.count=Max(2,static_cast<int>(Round(length/kBayWidth)));
			court.pitch=length/court.count;
			return court;
		}
		if (patch.type == LandPatchType::OpenParking && patch.polygon.size() == 8)
		{
			const auto& p = patch.polygon;
			const double depth = p[2].distanceFrom(p[3]), span = p[2].distanceFrom(p[5]);
			if (depth < 5. || span < 10.) { return none; }
			ParkingLayout layout{(p[2]+p[5])*.5,(p[3]-p[2])/depth,depth,span};
			layout.approach = p[0].distanceFrom(p[1]);
			layout.aisle = ((p[1]+p[6])*.5 - layout.mouth).dot(layout.across);
			return layout;
		}
		if (patch.type == LandPatchType::OpenParking && patch.polygon.size() == 4)
		{
			const auto& p = patch.polygon;
			const double depth = p[0].distanceFrom(p[1]), span = p[0].distanceFrom(p[3]);
			if (depth < 2.5 || span < 2.5 || (span < 10. && depth < 5.)) { return none; }
			return ParkingLayout{ (p[0] + p[3]) * .5, (p[1] - p[0]) / depth, depth, span };
		}
		if (patch.sourceParcelKey < 0 || patch.polygon.size() < 3) { return none; }
		const Point cell{ static_cast<int>(patch.sourceParcelKey & 255), static_cast<int>((patch.sourceParcelKey >> 8) & 255) };
		if (cell.x >= ZONE_CELLS || cell.y >= ZONE_CELLS) { return none; }
		const auto& building = chunk.buildingGrid[cell];
		if (building.type != BuildingType::Parking && building.type != BuildingType::OfficeTower) { return none; }
		const Vec2 center = ZoneGrid::cellCenterXZ(chunk.coord, cell.x, cell.y) + Vec2{ building.offsetX, building.offsetZ };
		const Vec2 inward{ -Sin(building.angle), Cos(building.angle) };
		const double span = buildingFootprintXZ(building.type);
		if (building.type==BuildingType::OfficeTower)
		{
			// 前庭を含む模型の実寸で側方通路と裏庭を区切る。側方は最低3.6m空ける。
			const auto& site=kOfficeTowerShapes[building.towerVariant(chunk.coord.x*ZONE_CELLS+cell.x,chunk.coord.y*ZONE_CELLS+cell.y)];
			const double half=span*.5, gap=half-site.siteHalfWidth;
			if (gap<2.9) { return none; }
			const Vec2 lateral{inward.y,-inward.x};
			const double drive=site.siteHalfWidth+gap*.5;
			const Vec2 gate=center+lateral*drive-inward*(half-.18);
			const Polygon parcel{patch.polygon};
			const auto inside=[&](const ParkingLayout& layout)
			{
				return layout.outline().all([&](Vec2 point) { return parcel.contains(point); });
			};
			const double rear=half-.15-site.rearEdge;
			if (gap>=3.6 && rear>=9.2)
			{
				// 角を曲がる空間を3.5m残してから奥の車室列を始める。
				const Vec2 start=center+lateral*(drive-3.5)+inward*(site.rearEdge+rear*.5);
				ParkingLayout yard{start,-lateral,drive-3.5+half-1.,rear};
				yard.sideGate=gate;
				yard.aisle=2.6;
				yard.count=static_cast<int>(yard.length/kBayWidth);
				yard.pitch=yard.length/yard.count;
				if (inside(yard) && parcel.contains(gate+lateral*1.7) && parcel.contains(gate-lateral*1.7)
					&& parcel.contains(yard.corner()+lateral*1.7)) { return yard; }
			}
			// 建物裏の奥行が足りない場合は正面から直接入れる1〜2台だけを置く。
			ParkingLayout front{gate,inward,kBayDepth,Min(2*kBayWidth,gap-.2)};
			if (inside(front)) { return front; }
			return none;
		}
		return ParkingLayout{ center - inward * (span * .5), inward, span, span };
	}

	/// @brief 小間口は通路を設けず、道路に面した各車室から直接出入りする。
	bool direct() const { return !sideGate && width < 10.; }
	bool hasRow(double side) const { return !single || side * aisle < 0; }
	Vec2 bayMouth(int i) const { return mouth + across * ((i + .5) * pitch - width * .5); }
	/// @brief 片側だけに車室のある駐車場は入口を空いている側に寄せる。
	Vec2 gate() const { return sideGate.value_or(mouth + across * aisle - along * approach); }
	/// @brief 建物脇の通路と車室列の中心線が交わる点。
	Vec2 corner() const { return gate()+across*((mouth-gate()).dot(across)+aisle); }
	Vec2 entranceDirection() const { return sideGate ? (aisle>0 ? -across : across) : along; }
	Vec2 line(int index, double side) const { return mouth + along * (index * pitch) + across * (side * rowOffset); }
	Vec2 stall(int index, double side) const { return line(index, side) + along * (pitch * .5); }
	Array<Vec2> outline() const
	{
		const Vec2 v = across * (width * .5), back = mouth + along * length;
		return { mouth - v, back - v, back + v, mouth + v };
	}
};
