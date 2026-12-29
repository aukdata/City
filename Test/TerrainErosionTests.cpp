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
		current.setGenerationParams(kSeed, WORLD_SIZE, WORLD_SIZE, TerrainVersion::RiverTerraces);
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

	/// @brief 実地形の山から出た各沢が合流し、同じ水路で水量と川幅が下流に向かって増す。
	void testMountainStreams(TestContext& context)
	{
		RiverNetwork plain;
		plain.generate(16384., 16384., [](double x, double) { return x * .002; }, {}, false, true, TerrainVersion::MountainStreams);
		context.expect(plain.waterSources.isEmpty() && plain.reaches.isEmpty(), U"山のない平野に集水だけで川を湧かせない");
		World world;
		world.setGenerationParams(20260316, WORLD_SIZE, WORLD_SIZE);
		world.generateSourceWater();
		const auto& reaches = world.rivers().reaches;
		const auto* water = world.sourceWater();
		const auto& channels = water->channels();
		context.expect(!reaches.isEmpty() && reaches.size() == channels.size(), U"地形と通水計算で同じ水系を使う");
		if (reaches.isEmpty() || reaches.size() != channels.size()) { return; }
		world.prepareSourceWaterForNewGame();
		Array<int> incoming(reaches.size(), 0);
		Array<double> area(reaches.size(), 0.), flow(reaches.size(), 0.);
		bool connected = true, widening = true;
		for (size_t i = 0; i < reaches.size(); ++i)
		{
			const auto& reach = reaches[i];
			widening &= reach.endHalfWidth >= reach.halfWidth && reach.start.y >= reach.end.y;
			const int next = channels[i].downstream;
			if (next < 0) { connected &= next == -2; continue; }
			connected &= reach.end == reaches[next].start;
			widening &= reaches[next].halfWidth >= reach.endHalfWidth;
			++incoming[next];
			area[next] += reach.catchment;
			flow[next] += water->channelFlow(i);
		}
		int springs = 0, upland = 0, junctions = 0, highJoins = 0;
		bool conserved = true;
		double widest = 0, lowest = Math::Inf;
		HashTable<Point, Grid<float>> terrain;
		int sampled = 0, exposed = 0;
		TextWriter rows{ U"TestResults/mountain_streams.csv" };
		rows.writeln(U"id,x,z,altitude,width,downstream,branches,flow");
		for (size_t i = 0; i < reaches.size(); ++i)
		{
			const auto& reach = reaches[i];
			const Vec2 p = reach.start.xz();
			const double width = reach.halfWidth * 2;
			widest = Max(widest, width);
			if (!incoming[i])
			{
				++springs;
				lowest = Min(lowest, reach.start.y);
				double rise = 0;
				for (const Point offset : {Point{-1,0}, Point{1,0}, Point{0,1}, Point{0,-1}})
				{
					const Vec2 q = p + Vec2{offset} * 400;
					rise = Max(rise, world.computeHeight(static_cast<float>(q.x), static_cast<float>(q.y)) - reach.start.y);
				}
				upland += reach.start.y > 50 && rise > 30;
				connected &= channels[i].inlet > 0 && width < 8;
			}
			if (incoming[i] >= 2)
			{
				++junctions;
				highJoins += reach.start.y > 100;
				conserved &= Abs(reach.catchment - area[i]) < 1. && Abs(water->channelFlow(i) - flow[i]) < .01;
			}
			// 実際に描画する地表の三角形が沢を塞いでいないか、山間の区間を調べる。
			if (width < 10 && reach.start.y > 100)
			{
				const Point chunk{ static_cast<int>(p.x / CHUNK_SIZE), static_cast<int>(p.y / CHUNK_SIZE) };
				if (!terrain.contains(chunk)) { terrain.emplace(chunk, world.buildHeightMap(chunk).heightMap); }
				const float ground = sampleHeightMap(terrain.at(chunk), chunk, static_cast<float>(p.x), static_cast<float>(p.y));
				exposed += water->sample(p.x, p.y, ground).depth <= .003;
				++sampled;
			}
			rows.writeln(U"{},{:.1f},{:.1f},{:.1f},{:.2f},{},{},{:.2f}"_fmt(i, p.x, p.y, reach.start.y, width,
				channels[i].downstream, incoming[i], water->channelFlow(i)));
		}
		BinaryWriter relief{ U"TestResults/mountain_streams.f32" };
		for (int z = 0; z <= kSamples; ++z) for (int x = 0; x <= kSamples; ++x)
		{
			relief.write(world.computeHeight(static_cast<float>(x * kStep), static_cast<float>(z * kStep)));
		}
		context.expect(sampled > 1000 && exposed < sampled * .01, U"沢の中心で地表が水面に出ない。露出={} / {}"_fmt(exposed, sampled));
		context.expect(connected && springs == static_cast<int>(water->sourceCount()), U"小さな沢から途切れず同じ水位で海へ流れる");
		context.expect(springs > 80 && lowest > 40 && upland > springs * .85,
			U"平野の途中で始まらず谷頭から流れる。水源={} 山地={} 最低標高={:.1f}m"_fmt(springs, upland, lowest));
		context.expect(junctions > springs * .6 && highJoins > 10 && conserved,
			U"山あいから合流し、流域と流量を合算する。合流={} 山地={}"_fmt(junctions, highJoins));
		context.expect(widening && widest > 85, U"谷の細い沢が平野の大河になる。最大幅={:.1f}m"_fmt(widest));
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
	runner.add(U"Terrain.MountainStreams", testMountainStreams);
	runner.add(U"Terrain.ErosionDeterministic", testDeterministic);
}
