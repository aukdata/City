#include "TestCases.hpp"
#include "TestRunner.hpp"
#include "src/gen/IndustrialLayout.hpp"

namespace
{
	using namespace UrbanMorphology;

	Plan cityPlan(Origin origin, UrbanStructure::Type structure, uint64 salt)
	{
		Site site; site.shoreDistance = 400;
		Plan plan = makePlan(origin, 0, site, mix(salt + 1), true);
		UrbanStructure::apply(plan, structure);
		IndustrialLayout::place(plan, origin == Origin::Port || structure == UrbanStructure::Type::CoastalHubs);
		return plan;
	}

	void testIndustryAtTheEdge(TestContext& context)
	{
		using Type = UrbanStructure::Type;
		int plans = 0, withMain = 0, estates = 0;
		for (const auto origin : { Origin::Castle, Origin::Market, Origin::Port, Origin::Industrial })
		{
			for (const auto structure : { Type::None, Type::Metropolitan, Type::HistoricGrid, Type::TransitCorridor, Type::CoastalHubs,
				Type::PlannedGrid, Type::ConstrainedLinear, Type::RegionalHub })
			{
				for (uint64 salt = 0; salt < 8; ++salt)
				{
					const Plan plan = cityPlan(origin, structure, salt);
					++plans;
					withMain += plan.industry.w > 0 || !plan.industrialEstates.isEmpty();
					estates += static_cast<int>(plan.industrialEstates.size());
					for (size_t i = 0; i < plan.industrialEstates.size(); ++i)
					{
						const RectF& estate = plan.industrialEstates[i];
						context.expect(!estate.contains(plan.oldCore) && !(plan.station && estate.contains(*plan.station)), U"工業地は中心街と駅を含まない");
						context.expect(Max(Abs(estate.center().x) / plan.halfExtent.x, Abs(estate.center().y) / plan.halfExtent.y) > .6, U"工業地は市街地の縁に置く");
						context.expect(!plan.civic || !plan.civic->intersects(estate), U"城址や寺社と重ならない");
						context.expect(sample(plan, estate.center()).district == District::Industry, U"工業地の用途が土地利用に反映される");
						for (size_t other = i + 1; other < plan.industrialEstates.size(); ++other)
						{
							context.expect(!estate.intersects(plan.industrialEstates[other]), U"工業地どうしは離れている");
						}
					}
					Plan restored = plan;
					UrbanStructure::restoreLayout(restored, UrbanStructure::saveLayout(plan));
					context.expect(restored.industrialEstates == plan.industrialEstates, U"保存して読み込んでも工業地の位置は変わらない");
					Plan legacy = plan;
					legacy.industrialEstates.clear();
					restored.industrialEstates = plan.industrialEstates;
					UrbanStructure::restoreLayout(restored, UrbanStructure::saveLayout(legacy));
					context.expect(restored.industrialEstates.isEmpty(), U"工業地のない以前の保存データには足さない");
				}
			}
		}
		context.expect(withMain == plans, U"大きな街には必ず工業地がある");
		context.expect(estates >= plans * 2, U"大きな工業地のほかに、小さな工業地が散らばる");
	}

	void testIndustryShare(TestContext& context)
	{
		// 実測した10都市では、用途地域のうち工業系と準工業の合計が8〜26%を占めた。
		int industry = 0, urban = 0, centre = 0;
		for (uint64 salt = 0; salt < 12; ++salt)
		{
			const Plan plan = cityPlan(Origin::Market, UrbanStructure::Type::TransitCorridor, salt);
			for (double z = -plan.halfExtent.y; z < plan.halfExtent.y; z += 40) for (double x = -plan.halfExtent.x; x < plan.halfExtent.x; x += 40)
			{
				++urban;
				if (sample(plan, { x, z }).district != District::Industry) { continue; }
				++industry;
				centre += radialRatio(plan, { x, z }) < .3;
			}
		}
		const double share = industry / static_cast<double>(urban);
		context.expect(InRange(share, .04, .2), U"工業地の面積は実測した都市の範囲に近い: {:.3f}"_fmt(share));
		context.expect(centre == 0, U"中心街のすぐ外までは工業地が入り込まない");
	}

	void testPatchesAreGrouped(TestContext& context)
	{
		const Plan plan = cityPlan(Origin::Castle, UrbanStructure::Type::None, 5);
		constexpr double kSize = 100;
		int selected = 0, total = 0;
		for (int z = -40; z < 40; ++z) for (int x = -40; x < 40; ++x)
		{
			const Vec2 corner{ x * kSize, z * kSize };
			const double value = patchValue(plan, corner + Vec2{ 1, 1 }, kSize, 9);
			context.expect(value == patchValue(plan, corner + Vec2{ 99, 99 }, kSize, 9), U"同じ区域の中では用途の判定が揃う");
			++total; selected += value < .2;
		}
		context.expect(Abs(selected / static_cast<double>(total) - .2) < .03, U"区域の割合は設定どおりになる");
	}
}

void registerCityLayoutTests(TestRunner& runner)
{
	runner.add(U"CityLayout.IndustryAtTheEdge", testIndustryAtTheEdge);
	runner.add(U"CityLayout.IndustryShare", testIndustryShare);
	runner.add(U"CityLayout.PatchesAreGrouped", testPatchesAreGrouped);
}
