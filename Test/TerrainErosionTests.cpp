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
	runner.add(U"Terrain.ErosionDeterministic", testDeterministic);
}
