#pragma once
#include "ZoneGrid.hpp"

/// @brief 路面の白線、車両の経路、降車後の歩行に共通の平面駐車場の寸法 [m]。
struct ParkingLayout
{
	static constexpr double kBayWidth = 2.65, kBayDepth = 5.5;
	Vec2 mouth, along, across;
	double length, width;
	int count;
	bool single;
	double pitch, rowOffset, aisle;
	double approach = 0.; ///< 道路境界から奥の車室列までの専用通路の長さ [m]。

	ParkingLayout(Vec2 front, Vec2 inward, double depth, double span)
		: mouth{ front }, along{ inward }, across{ -inward.y, inward.x }, length{ depth }, width{ span }
		, count{ Max(1, static_cast<int>(Round(span < 10. ? span / kBayWidth : depth / 2.6))) }, single{ span < 16. }
		, pitch{ (span < 10. ? span : depth) / count }, rowOffset{ span * .5 - 2.8 }, aisle{ single && span >= 10. ? -2.65 : 0. } {}

	/// @brief 駐車場の独立した区画と、建物グリッドにある小規模な時間貸しを同じ形にする。
	static Optional<ParkingLayout> from(const Chunk& chunk, const LandPatch& patch)
	{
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
		if (building.type != BuildingType::Parking) { return none; }
		const Vec2 center = ZoneGrid::cellCenterXZ(chunk.coord, cell.x, cell.y) + Vec2{ building.offsetX, building.offsetZ };
		const Vec2 inward{ -Sin(building.angle), Cos(building.angle) };
		const double span = buildingFootprintXZ(building.type);
		return ParkingLayout{ center - inward * (span * .5), inward, span, span };
	}

	/// @brief 小間口は通路を設けず、道路に面した各車室から直接出入りする。
	bool direct() const { return width < 10.; }
	bool hasRow(double side) const { return !single || side * aisle < 0; }
	Vec2 bayMouth(int i) const { return mouth + across * ((i + .5) * pitch - width * .5); }
	/// @brief 片側だけに車室のある駐車場は入口を空いている側に寄せる。
	Vec2 gate() const { return mouth + across * aisle - along * approach; }
	Vec2 line(int index, double side) const { return mouth + along * (index * pitch) + across * (side * rowOffset); }
	Vec2 stall(int index, double side) const { return line(index, side) + along * (pitch * .5); }
	Array<Vec2> outline() const
	{
		const Vec2 v = across * (width * .5), back = mouth + along * length;
		return { mouth - v, back - v, back + v, mouth + v };
	}
};
