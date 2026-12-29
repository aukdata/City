#pragma once
#include "ParcelRoadIndex.hpp"

/// @brief 地上街路の外縁から正面までを結ぶ敷地。住宅の路地状部分も途中で狭めない。
struct SiteEntrance
{
	Vec2 curb, facade, halfWidth;

	SiteEntrance(Vec2 center, Vec2 inward, double distanceToCurb, const Building& building)
		: curb{ center - inward * distanceToCurb }
		, facade{ center - inward * (building.depth() * .5) }
		, halfWidth{ Vec2{ inward.y, -inward.x } * (building.type == BuildingType::Parking ? 1.8 : 1.2) } {}

	/// @brief 敷地と結合するときは正面に少し食い込ませ、障害物検査では道路と自棟の縁を除く。
	ParcelGeometry::Quad strip(double start, double end) const
	{
		const Vec2 inward = (facade - curb).normalized();
		const Vec2 a = curb + inward * start, b = facade + inward * end;
		return { a - halfWidth, a + halfWidth, b + halfWidth, b - halfWidth };
	}

	/// @brief 細長い敷地も含め、道路から正面までの全幅が同じ敷地に収まっているか。
	bool containedIn(const Array<Vec2>& outline) const
	{
		const Polygon lot{ outline };
		if (!lot) { return false; }
		// 路面と地表の描画を分ける数cmの隙間と境界上の丸めを除く。
		const auto quad = strip(Max(.07, GenerationSettings::get().development_parcelRoadGap + .01), .05);
		const Polygon passage{ Array<Vec2>(quad.begin(), quad.end()) };
		if (!passage) { return false; }
		for (const auto& outside : Geometry2D::Subtract(passage, lot))
		{
			if (outside.area() > .001) { return false; }
		}
		return true;
	}

	/// @brief 通路の内側を横切る交通施設・他の建物・他の通路がないか。
	bool clear(const ParcelRoadIndex& obstacles) const
	{
		const double margin = GenerationSettings::get().parcels_roadMargin + .12;
		return facade.distanceFrom(curb) <= margin + .02 || !obstacles.overlaps(strip(margin, -.02));
	}
};
