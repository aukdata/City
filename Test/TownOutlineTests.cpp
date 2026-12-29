#include "TestCases.hpp"
#include "TestRunner.hpp"
#include "src/gen/IndustrialLayout.hpp"
#include "src/gen/TownOutline.hpp"

namespace
{
	using namespace UrbanMorphology;
	using Use = Footprint::Use;

	Plan cityPlan(uint64 salt)
	{
		Site site; site.shoreDistance = 4000;
		Plan plan = makePlan(Origin::Castle, 0, site, mix(salt + 1), true);
		UrbanStructure::apply(plan, UrbanStructure::Type::None);
		return plan;
	}

	/// @brief 標高 10 m の平野。水面は標高 0 m。
	TownOutline::Terrain plain()
	{
		return { [](Vec2) { return 10.0; }, [](Vec2) { return 0.0; } };
	}

	int count(const Footprint& footprint, Use use)
	{
		int cells = 0;
		for (const Point cell : step(footprint.cells.size())) { cells += footprint.at(cell) == use; }
		return cells;
	}

	void testPlainKeepsIrregularTown(TestContext& context)
	{
		for (uint64 salt = 0; salt < 8; ++salt)
		{
			const Plan plan = cityPlan(salt);
			const auto result = TownOutline::build(plan, plain());
			context.expect(result.coreFits, U"平野では中心街が収まる");
			context.expect(result.bridges.isEmpty(), U"川がなければ橋を作らない");
			context.expect(InRange(result.builtShare, .6, .97), U"平野でも矩形いっぱいにはならず、縁が不規則になる: {:.2f}"_fmt(result.builtShare));
			context.expect(result.footprint.at(plan.oldCore) == Use::Built, U"中心街は市街地になる");
			context.expect(result.footprint.cells == TownOutline::build(plan, plain()).footprint.cells, U"同じ街からは同じ外形ができる");
		}
	}

	/// @brief 平地の総面積が同じでも、旧街道に沿って市街地の向きが変わる。崖や水面は造成しない。
	void testCityFollowsApproaches(TestContext& context)
	{
		int before = 0, after = 0;
		for (uint64 salt = 0; salt < 6; ++salt)
		{
			Plan plan = cityPlan(salt);
			UrbanStructure::apply(plan, UrbanStructure::Type::Metropolitan);
			auto terrain = plain();
			const auto base = TownOutline::build(plan, terrain);
			const Vec2 toward = plan.halfExtent * Vec2{-.92, .96};
			terrain.approaches << Line{Vec2{0, 0}, toward};
			const auto grown = TownOutline::build(plan, terrain);
			context.expect(grown.coreFits && grown.footprint.at(plan.oldCore) == Use::Built, U"新しい街道があっても旧市街を保つ");
			context.expect(grown.footprint.cells == TownOutline::build(plan, terrain).footprint.cells, U"同じ地形と街道からは同じ街が育つ");
			for (const Point cell : step(grown.footprint.cells.size()))
			{
				const Vec2 point = grown.footprint.center(cell);
				if (point.distanceFrom(toward) > 330) { continue; }
				before += base.footprint.at(cell) == Use::Built;
				after += grown.footprint.at(cell) == Use::Built;
			}
			const double ridge = toward.y * .68;
			terrain.height = [=](Vec2 p) { return 10. + Max(0., 90. - Abs(p.y - ridge)) * .65; };
			terrain.water = [=](Vec2 p) { return p.x < toward.x * .9 ? 50. : 0.; };
			const auto shaped = TownOutline::build(plan, terrain);
			for (const Point cell : step(shaped.footprint.cells.size()))
			{
				if (shaped.footprint.at(cell) != Use::Built) { continue; }
				const Vec2 p = shaped.footprint.center(cell);
				context.expect(p.x >= toward.x * .9 && Abs(p.y - ridge) > 70, U"街道があっても水面と急斜面を避ける");
			}
		}
		context.expect(after > before + 60, U"旧街道が向かう郊外には家並みが続く: {} → {}"_fmt(before, after));
	}

	void testRiverSplitsTown(TestContext& context)
	{
		for (uint64 salt = 0; salt < 8; ++salt)
		{
			const Plan plan = cityPlan(salt);
			const double river = -plan.halfExtent.x * .55;
			auto terrain = plain();
			terrain.height = [&](Vec2 point) { return Abs(point.x - river) < 60 ? -3.0 : 10.0; };
			const auto result = TownOutline::build(plan, terrain);
			int opposite = 0;
			for (const Point cell : step(result.footprint.cells.size()))
			{
				if (result.footprint.at(cell) != Use::Built) { continue; }
				const double x = result.footprint.center(cell).x;
				context.expect(Abs(x - river) >= 60, U"川の中は市街地にしない");
				opposite += x < river;
			}
			if (!result.coreFits) { continue; }
			context.expect(opposite > 0 && !result.bridges.isEmpty(), U"広い対岸は橋で結んで街を続ける");
			for (const Line& bridge : result.bridges)
			{
				context.expect((bridge.begin.x < river) != (bridge.end.x < river), U"橋は川の両岸を結ぶ");
				context.expect(bridge.length() <= GenerationSettings::get().districtRoads_outlineMaximumBridge, U"橋の長さは上限を超えない");
			}

			// 橋を架けられないほど広い水面の向こうには街を広げない。
			terrain.height = [&](Vec2 point) { return Abs(point.x - river) < 200 ? -3.0 : 10.0; };
			const auto wide = TownOutline::build(plan, terrain);
			for (const Point cell : step(wide.footprint.cells.size()))
			{
				context.expect(wide.footprint.at(cell) != Use::Built || wide.footprint.center(cell).x > river || !wide.bridges.isEmpty(), U"橋のない対岸に市街地を残さない");
			}
			context.expect(wide.bridges.isEmpty(), U"400 m の水面には橋を架けない");
		}
	}

	void testSteepSlopeStaysOpen(TestContext& context)
	{
		const Plan plan = cityPlan(3);
		const double foot = plan.halfExtent.y * .5;
		auto terrain = plain();
		terrain.height = [&](Vec2 point) { return 10 + Max(0.0, point.y - foot) * .3; };
		const auto result = TownOutline::build(plan, terrain);
		int above = 0, below = 0;
		for (const Point cell : step(result.footprint.cells.size()))
		{
			if (result.footprint.at(cell) != Use::Built) { continue; }
			(result.footprint.center(cell).y > foot + Footprint::kCell ? above : below) += 1;
		}
		context.expect(above == 0, U"勾配 30% の斜面には街を広げない");
		context.expect(below > 200, U"ふもとの平地には街が残る");

		terrain.height = [&](Vec2 point) { return point.distanceFrom(plan.oldCore) < 400 ? -5.0 : 10.0; };
		context.expect(!TownOutline::build(plan, terrain).coreFits, U"中心街が水没する場所は街にしない");
	}

	void testFarmlandPockets(TestContext& context)
	{
		int farm = 0, built = 0;
		for (uint64 salt = 0; salt < 8; ++salt)
		{
			Plan plan = cityPlan(salt);
			plan.footprint = TownOutline::build(plan, plain()).footprint;
			const int before = count(plan.footprint, Use::Built);
			TownOutline::leaveFarmland(plan);
			farm += count(plan.footprint, Use::Farm); built += count(plan.footprint, Use::Built);
			context.expect(before == count(plan.footprint, Use::Farm) + count(plan.footprint, Use::Built), U"田畑は市街地の中から置き換える");
			for (const Point cell : step(plan.footprint.cells.size()))
			{
				if (plan.footprint.at(cell) != Use::Farm) { continue; }
				const Vec2 center = plan.footprint.center(cell);
				context.expect(radialRatio(plan, center) > .3, U"街の中央には田畑を残さない");
				context.expect(plan.footprint.builtDistance(center) < 0 && plan.footprint.outlineDistance(center) > 0, U"田畑は外形の内側で、市街地の外側");
			}
		}
		const double share = farm / static_cast<double>(farm + built);
		context.expect(InRange(share, .02, .25), U"郊外に田畑が混ざる: {:.3f}"_fmt(share));
	}

	void testFootprintIsSaved(TestContext& context)
	{
		Plan plan = cityPlan(5);
		plan.footprint = TownOutline::build(plan, plain()).footprint;
		TownOutline::leaveFarmland(plan);
		Plan restored = cityPlan(5);
		UrbanStructure::restoreLayout(restored, UrbanStructure::saveLayout(plan));
		context.expect(restored.footprint.cells == plan.footprint.cells, U"保存して読み込んでも外形と田畑は変わらない");
		for (const Vec2 point : { Vec2{ 0, 0 }, plan.halfExtent * .9, plan.halfExtent * Vec2{ -.7, .3 } })
		{
			context.expect(Abs(restored.footprint.builtDistance(point) - plan.footprint.builtDistance(point)) < .01, U"境界までの距離も一致する");
		}
	}
}

void registerTownOutlineTests(TestRunner& runner)
{
	runner.add(U"TownOutline.PlainKeepsIrregularTown", testPlainKeepsIrregularTown);
	runner.add(U"TownOutline.CityFollowsApproaches", testCityFollowsApproaches);
	runner.add(U"TownOutline.RiverSplitsTown", testRiverSplitsTown);
	runner.add(U"TownOutline.SteepSlopeStaysOpen", testSteepSlopeStaysOpen);
	runner.add(U"TownOutline.FarmlandPockets", testFarmlandPockets);
	runner.add(U"TownOutline.FootprintIsSaved", testFootprintIsSaved);
}
