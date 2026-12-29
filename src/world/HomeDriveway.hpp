#pragma once
#include "ZoneGrid.hpp"

/// @brief 戸建ての前庭か建物脇に収まる1台分の土間と、前面道路に向かう車路。
struct HomeDriveway
{
	Vec2 mouth, center;
	double x, length;
	bool roof;

	/// @brief 敷地の縁から家に向かって車路を測る。玄関・隣家・旗竿地の狭い通路には置かない。
	[[nodiscard]] static Optional<HomeDriveway> from(const Building& house,Vec2 origin,const LandPatch& patch)
	{
		if (house.type!=BuildingType::Detached || patch.polygon.size()<3) { return none; }
		const Vec2 across{Cos(house.angle),Sin(house.angle)}, inward{-across.y,across.x};
		const double half=house.depth()*.5;
		const auto& outline=patch.polygon;
		// 三つの測線を敷地境界で切り、車庫の背面から道路まで必要な間口が続くことを確認する。
		const auto frontage=[&](double x,double back)
		{
			double low=-Math::Inf;
			int count=0;
			for (size_t i=0;i<outline.size();++i)
			{
				const Vec2 a=outline[i]-origin,b=outline[(i+1)%outline.size()]-origin;
				const double ax=a.dot(across),bx=b.dot(across);
				if ((ax<=x)==(bx<=x)) { continue; }
				const double z=a.lerp(b,(x-ax)/(bx-ax)).dot(inward);
				if (z>=back) { continue; }
				low=Max(low,z);
				++count;
			}
			return (count%2) ? low : Math::Inf;
		};
		const double preferred=(patch.materialVariant&1u) ? 1. : -1.;
		for (const bool beside : {false,true})
		for (const double side : {preferred,-preferred})
		{
			const double x=side*(beside ? house.frontage()*.5+1.84 : 3.29);
			const double back=beside ? 1.05 : -half-.34;
			const double edge=Max({frontage(x-1.42,back),frontage(x,back),frontage(x+1.42,back)});
			const double length=back-edge-.18;
			if (length<5.15 || length>13.5 || edge> -half-.2) { continue; }
			bool clipped=false;
			for (const Vec2 v : outline)
			{
				const Vec2 d=v-origin;
				if (Abs(d.dot(across)-x)<1.42 && d.dot(inward)>edge+.02 && d.dot(inward)<back) { clipped=true; break; }
			}
			if (clipped) { continue; }
			const Vec2 mouth=origin+across*x+inward*(edge+.09);
			return HomeDriveway{mouth,mouth+inward*(length-2.62),x,length,(patch.materialVariant>>4)%3!=0};
		}
		return none;
	}
};
