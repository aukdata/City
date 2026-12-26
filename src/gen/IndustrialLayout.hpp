#pragma once
#include "SettlementPlan.hpp"

/// @brief 実測した都市と同じく、大きな工業地1か所と小さな工業地数か所を市街地の縁に置く。
namespace IndustrialLayout
{
	/// @brief 工業地の全体が街の外形の内側にあるか。
	inline bool insideOutline(const UrbanMorphology::Plan& plan, const RectF& area)
	{
		if (plan.footprint.empty()) { return true; }
		constexpr double kPerimeter=60; ///< 工業地を囲む街路が外形の内側に通る幅。
		for (int row=0;row<=4;++row) { for (int col=0;col<=4;++col)
		{
			if (plan.footprint.outlineDistance(area.pos+Vec2{area.w*col/4.0,area.h*row/4.0})<kPerimeter) { return false; }
		} }
		return true;
	}

	/// @brief 中心街・駅・公園から離れた縁の候補から、街ごとに決まる乱数で選ぶ。
	/// @param shoreAlongPositiveZ 地区座標のz正方向が水際なら、最大の工業地を水際に寄せる。
	inline void place(UrbanMorphology::Plan& plan, bool shoreAlongPositiveZ)
	{
		using UrbanMorphology::Origin;
		plan.industrialEstates.clear();
		if (plan.scale>1 || plan.origin==Origin::Planned || plan.origin==Origin::Rural) { return; }
		const auto& settings=GenerationSettings::get();
		const bool city=plan.scale==0;
		const double size=city ? 1.0 : settings.settlements_townScale;
		const bool needsMain=city && plan.industry.w<=0;
		const int smallCount=city ? settings.settlements_smallEstateCount : 1;
		const RectF town{-plan.halfExtent.x,-plan.halfExtent.y,plan.halfExtent.x*2,plan.halfExtent.y*2};
		for (int index=needsMain ? 0 : 1;index<=smallCount;++index)
		{
			const bool main=index==0;
			// 細長い街でも、奥行が街の幅の3分の1を超えないように縮める。
			const Vec2 wanted=(main ? Vec2{settings.settlements_mainEstateLength,settings.settlements_mainEstateDepth}
				: Vec2{settings.settlements_smallEstateLength,settings.settlements_smallEstateDepth})*size;
			double bestScore=-Math::Inf; RectF best{0,0,0,0};
			for (int side=0;side<4;++side)
			{
				const bool alongX=side<2;
				const double extentAlong=alongX ? plan.halfExtent.x : plan.halfExtent.y,extentAcross=alongX ? plan.halfExtent.y : plan.halfExtent.x;
				const double length=Min(wanted.x,extentAlong*.8),depth=Min(wanted.y,extentAcross*.35);
				for (const double offset : {-.7,-.42,.42,.7})
				{
					const double along=Clamp(offset*extentAlong,-extentAlong+length*.5,extentAlong-length*.5);
					// 街の外形が矩形より内側にある所では、外形の中に収まるまで内側へ寄せる。
					double across=0; bool fitted=false;
					for (double inset=0;inset<=extentAcross*.45 && !fitted;inset+=UrbanMorphology::Footprint::kCell)
					{
						across=(side%2 ? 1 : -1)*(extentAcross-depth*.5-inset);
						fitted=insideOutline(plan,RectF{Arg::center=(alongX ? Vec2{along,across} : Vec2{across,along}),alongX ? SizeF{length,depth} : SizeF{depth,length}});
					}
					if (!fitted) { continue; }
					const Vec2 center=alongX ? Vec2{along,across} : Vec2{across,along};
					const RectF area{Arg::center=center,alongX ? SizeF{length,depth} : SizeF{depth,length}};
					if (!town.stretched(1).contains(area)) { continue; }
					// 幹線の入口がある軸の上は、街の玄関として空けておく。
					if (area.stretched(settings.settlements_estateAxisClearance).contains(alongX ? Vec2{0,across} : Vec2{across,0})) { continue; }
					const auto distanceTo=[&](Vec2 point)
					{
						return point.distanceFrom(Vec2{Clamp(point.x,area.x,area.x+area.w),Clamp(point.y,area.y,area.y+area.h)});
					};
					const auto clearOf=[&](Vec2 point,double distance) { return distanceTo(point)>=distance*size; };
					bool available=clearOf(plan.oldCore,settings.settlements_estateCoreClearance)
						&& (!plan.station || clearOf(*plan.station,settings.settlements_estateCoreClearance));
					for (const auto& core : plan.centers)
					{
						available&=clearOf(core.position,Min(settings.settlements_estateCoreClearance,core.radius*UrbanStructure::profile(plan.structure).coreRadiusRatio+40));
					}
					available&=!(plan.civic && plan.civic->stretched(20).intersects(area)) && !(plan.industry.w>0 && plan.industry.stretched(60).intersects(area));
					available&=!plan.neighborhoodParks.any([&](const Polygon& park) { return park.boundingRect().stretched(20).intersects(area); });
					available&=!plan.industrialEstates.any([&](const RectF& other) { return other.stretched(settings.settlements_estateSpacing*size).intersects(area); });
					if (!available) { continue; }
					double score=UrbanMorphology::patchValue(plan,center,50,0x1D057ULL+index);
					if (main && shoreAlongPositiveZ && side==1) { score+=2; }
					if (score>bestScore) { bestScore=score; best=area; }
				}
			}
			if (best.w>0) { plan.industrialEstates << best; }
		}
	}
}
