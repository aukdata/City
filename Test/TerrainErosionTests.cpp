#include "TestCases.hpp"
#include "TestRunner.hpp"
#include "src/world/World.hpp"
#include "src/gen/GenerationSettings.hpp"

namespace
{
	constexpr int kSamples = 512;
	constexpr double kStep = static_cast<double>(WORLD_SIZE) / kSamples;

	Grid<float> survey(uint64 seed)
	{
		World world;
		world.setGenerationParams(seed, WORLD_SIZE, WORLD_SIZE);
		Grid<float> heights(kSamples + 1, kSamples + 1);
		for (const Point cell : step(heights.size())) { heights[cell] = world.computeHeight(static_cast<float>(cell.x * kStep), static_cast<float>(cell.y * kStep)); }
		return heights;
	}

	Vec2 gradient(const Grid<float>& heights, Point cell)
	{
		return Vec2{ heights[cell.y][cell.x + 1] - heights[cell.y][cell.x - 1], heights[cell.y + 1][cell.x] - heights[cell.y - 1][cell.x] } / (2 * kStep);
	}

	/// @brief 実測した日本の7地域（20 km 四方）と同じ見方で、勾配の内訳を比べる。
	void testSlopeDistribution(TestContext& context)
	{
		for (const uint64 seed : { 42ULL, 7ULL })
		{
			const auto heights = survey(seed);
			int land = 0, flat = 0, steep = 0, mountains = 0;
			std::array<int, 8> directions{};
			for (int y = 1; y < kSamples; ++y)
			{
				for (int x = 1; x < kSamples; ++x)
				{
					if (heights[y][x] < .5) { continue; }
					const Vec2 slope = gradient(heights, { x, y });
					const double grade = slope.length();
					++land; flat += grade < .03; steep += grade > .2;
					if (grade < .15) { continue; }
					++mountains;
					++directions[static_cast<size_t>((std::atan2(slope.y, slope.x) + Math::Pi) / Math::TwoPi * 8) % 8];
				}
			}
			const double flatShare = flat / static_cast<double>(land), steepShare = steep / static_cast<double>(land);
			context.expect(InRange(flatShare, .3, .75), U"平野と盆地が陸の半分前後を占める: {:.2f}"_fmt(flatShare));
			context.expect(InRange(steepShare, .1, .5), U"山地は急な斜面でできている: {:.2f}"_fmt(steepShare));
			// 谷が格子の方向や1方向にそろうと、斜面の向きが偏る。
			for (const int count : directions) { context.expect(InRange(count / static_cast<double>(mountains), .06, .21), U"斜面は特定の向きに偏らない: {:.3f}"_fmt(count / static_cast<double>(mountains))); }
		}
	}

	/// @brief 川の計算に使う面には、海へ流れ出ない大きな窪地がほとんどない。
	void testValleysDrain(TestContext& context)
	{
		const auto heights = survey(42);
		int pits = 0, land = 0;
		for (int y = 1; y < kSamples; ++y)
		{
			for (int x = 1; x < kSamples; ++x)
			{
				const float height = heights[y][x];
				if (height < 30) { continue; }
				++land; bool lowest = true;
				for (const Point offset : { Point{ -1, 0 }, Point{ 1, 0 }, Point{ 0, -1 }, Point{ 0, 1 }, Point{ -1, -1 }, Point{ 1, -1 }, Point{ -1, 1 }, Point{ 1, 1 } }) { lowest &= heights[y + offset.y][x + offset.x] > height; }
				pits += lowest;
			}
		}
		context.expect(pits < land * .03, U"谷は下流へつながり、孤立した窪みは少ない: {} / {}"_fmt(pits, land));
	}

	/// @brief 生成方式を切り替えても同じ流域を使い、水面付近を盛り上げずに流域の外へ段丘を作る。
	void testRiverTerraces(TestContext& context)
	{
		constexpr uint64 kSeed = 20260316;
		World legacy, current;
		legacy.setGenerationParams(kSeed, WORLD_SIZE, WORLD_SIZE, TerrainVersion::Original);
		current.setGenerationParams(kSeed, WORLD_SIZE, WORLD_SIZE);
		legacy.generateSourceWater();
		current.generateSourceWater();
		// 旧方式も同じ流路を再生成でき、既存の区間別の水量を復元できる。
		legacy.prepareSourceWaterForNewGame();
		const double stored = legacy.sourceWater()->ownedVolume();
		const FilePath path = U"TestResults/legacy_terrain_water.bin";
		context.expect(legacy.saveSourceWater(path), U"旧地形の水量を保存できる");
		legacy.generateSourceWater();
		context.expect(legacy.loadSourceWater(path) && legacy.verifySourceWater(path), U"旧地形の水量を区間ごとに復元できる");
		context.expectNear(legacy.sourceWater()->ownedVolume(), stored, .001, U"地形再生成後も貯水量を保つ");
		const auto& old = legacy.rivers().reaches;
		const auto& now = current.rivers().reaches;
		context.expect(!now.isEmpty() && old.size() == now.size(), U"段丘で水系を分断しない");
		if (old.size() != now.size() || now.isEmpty()) { return; }
		int narrower = 0, unchanged = 0;
		bool linked = true, downstream = true;
		for (size_t i = 0; i < now.size(); ++i)
		{
			linked &= old[i].start == now[i].start && old[i].end == now[i].end;
			downstream &= now[i].endHalfWidth >= now[i].halfWidth && now[i].halfWidth > 0;
			narrower += now[i].halfWidth < GenerationSettings::get().rivers_minimumHalfWidth;
			unchanged += now[i].halfWidth == old[i].halfWidth;
		}
		context.expect(linked && downstream, U"河道と水位を維持し、合流後に川幅が狭まらない");
		context.expect(narrower > 100 && unchanged > narrower, U"源流は細く、下流は従来の流量に応じた幅に戻る");
		int terraces = 0, flat = 0, shore = 0;
		for (int z = 0; z < WORLD_SIZE; z += 256) for (int x = 0; x < WORLD_SIZE; x += 256)
		{
			const auto a = legacy.computeHeight(static_cast<float>(x), static_cast<float>(z));
			const auto b = current.computeHeight(static_cast<float>(x), static_cast<float>(z));
			const auto river = current.rivers().nearest({x, z});
			if (river.reach >= 0 && river.distance < river.halfWidth)
			{
				shore += b > river.surface + .1;
				continue;
			}
			if (a < 5 || a > 100) { continue; }
			terraces += b - a > 6;
			flat += Abs(b - a) < 1;
		}
		context.expect(terraces > 100 && flat > terraces, U"平野に宅地や耕地用の平場を残しつつ段丘ができる: 平場={} 段丘={}"_fmt(flat, terraces));
		context.expectEqual(shore, 0, U"水面を突き抜ける段丘を作らない");
	}

	void testDeterministic(TestContext& context)
	{
		const auto first = survey(42);
		const auto other = survey(7);
		context.expect(first == survey(42), U"同じシードからは同じ地形ができる");
		context.expect(first != other, U"シードが違えば地形も違う");
	}
}

void registerTerrainErosionTests(TestRunner& runner)
{
	runner.add(U"Terrain.SlopeDistribution", testSlopeDistribution);
	runner.add(U"Terrain.ValleysDrain", testValleysDrain);
	runner.add(U"Terrain.RiverTerraces", testRiverTerraces);
	runner.add(U"Terrain.ErosionDeterministic", testDeterministic);
}
