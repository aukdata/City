#include <filesystem>
#include <fstream>
#include "../gen/GenerationSettings.hpp"
#include "World.hpp"
#include "TerrainErosion.hpp"
#include <array>
#include <cmath>
#include "../sim/ParallelJobs.hpp"
#include <queue>
#include <map>

void World::reserveChunks()
{
	// 全チャンクを先に確保して座標だけ割り当て、後続処理は固定インデックスで参照できるようにする。
	m_chunks.reserve(WORLD_CHUNKS * WORLD_CHUNKS);
	for (int cy = 0; cy < WORLD_CHUNKS; ++cy)
		for (int cx = 0; cx < WORLD_CHUNKS; ++cx)
			m_chunks.emplace_back(Point{ cx, cy });
}

void World::installChunkDirect(Point coord, HeightMapResult&& hmr)
{
	// 生成済み地形結果を指定チャンクへ直接注入し、高さ範囲と開発可否の初期状態も揃える。
	if (!isValidCoord(coord)) return;

	Chunk& chunk = m_chunks[coordToIndex(coord)];
	chunk.heightMap = std::move(hmr.heightMap);
	chunk.heightMin = hmr.heightMin;
	chunk.heightMax = hmr.heightMax;
	chunk.isUrbanizationArea = true;
}

void World::update(Vec3 cameraWorldPos)
{
	// カメラ中心チャンクが変わった時だけ active 範囲を張り直し、描画・更新対象キャッシュを更新する。
	const Point newChunk = worldToChunkCoord(cameraWorldPos);

	if (newChunk == m_cameraChunk)
		return;

	m_cameraChunk = newChunk;
	bool activeChanged = false;

	for (auto& chunk : m_chunks)
	{
		if (chunk.state == ChunkState::Active)
		{
			const int dx = chunk.coord.x - m_cameraChunk.x;
			const int dy = chunk.coord.y - m_cameraChunk.y;
			if (Abs(dx) > ACTIVE_RANGE || Abs(dy) > ACTIVE_RANGE)
			{
				chunk.state = ChunkState::Sleeping;
				activeChanged = true;
			}
		}
	}

	for (int dy = -ACTIVE_RANGE; dy <= ACTIVE_RANGE; ++dy)
	{
		for (int dx = -ACTIVE_RANGE; dx <= ACTIVE_RANGE; ++dx)
		{
			const Point coord{ m_cameraChunk.x + dx, m_cameraChunk.y + dy };
			if (Chunk* chunk = getChunk(coord))
			{
				if (chunk->state != ChunkState::Active)
					activeChanged = true;
				chunk->state = ChunkState::Active;
			}
		}
	}

	if (activeChanged)
		rebuildActiveChunkCache();
}

const Chunk* World::getChunk(Point coord) const
{
	if (!isValidCoord(coord) || static_cast<size_t>(coordToIndex(coord))>=m_chunks.size()) return nullptr;
	const Chunk& chunk = m_chunks[coordToIndex(coord)];
	if (chunk.heightMap.isEmpty()) return nullptr;
	return &chunk;
}

Chunk* World::getChunk(Point coord)
{
	if (!isValidCoord(coord) || static_cast<size_t>(coordToIndex(coord))>=m_chunks.size()) return nullptr;
	Chunk& chunk = m_chunks[coordToIndex(coord)];
	if (chunk.heightMap.isEmpty()) return nullptr;
	return &chunk;
}

void World::rebuildActiveChunkCache()
{
	// Active 状態のチャンク参照だけを配列化し、毎フレームの走査対象を絞る。
	m_activeChunks.clear();
	m_activeChunksConst.clear();
	for (auto& chunk : m_chunks)
	{
		if (chunk.state == ChunkState::Active)
		{
			m_activeChunks << &chunk;
			m_activeChunksConst << &chunk;
		}
	}
}

const Array<Chunk*>& World::getActiveChunks()
{
	return m_activeChunks;
}

const Array<const Chunk*>& World::getActiveChunks() const
{
	return m_activeChunksConst;
}

float World::sampleHeight(float wx, float wz) const
{
	const int cx = static_cast<int>(Math::Floor(wx / CHUNK_SIZE));
	const int cz = static_cast<int>(Math::Floor(wz / CHUNK_SIZE));
	const Chunk* chunk = getChunk({ cx, cz });
	if (!chunk)
		return 0.0f;
	return chunk->getHeight(wx, wz);
}

namespace
{
	/// @brief 0から width までを滑らかに 0 から 1 へ変える。
	double transitionBetween(double distance, double width)
	{
		const double t = Clamp(distance / width, 0.0, 1.0);
		return t * t * (3 - 2 * t);
	}
}

void World::setGenerationParams(uint64 seed, float mapWidth, float mapDepth, TerrainVersion version)
{
	m_terrainVersion = version;
	// 地形生成で参照する乱数種とマップ寸法をまとめて差し替え、Perlin も同じ種で再初期化する。
	m_seed     = seed;
	m_mapWidth = mapWidth;
	m_mapDepth = mapDepth;
	m_perlin   = PerlinNoise{ seed };
	m_rivers=RiverNetwork{};
	m_sourceWater.reset(); m_waterBacklog = m_lastWaterLog = 0.0;
	uint64 state = seed;
	const auto random = [&]()
	{
		state += 0x9e3779b97f4a7c15ULL;
		uint64 value = state;
		value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
		value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
		return static_cast<double>((value ^ (value >> 31)) >> 11) / 9007199254740992.0;
	};
	const double angle = random() * Math::TwoPi;
	m_landAxis = {Cos(angle), Sin(angle)};
	m_terrainPhase = random() * Math::TwoPi;
	// 伊勢湾の奥へ木曽川が注ぐように、湾の奥と内陸の盆地を同じ軸に並べる。
	m_bayCenter = GenerationSettings::get().terrain_mainAxisOffset * Sin(m_terrainPhase) * Min(mapWidth, mapDepth);
	buildMacroTerrain();
	buildLandforms();
}

double World::inlandDistance(Vec2 point) const
{
	// 水平方向の長さは地図の短辺に対する比で決める。
	const auto& settings=GenerationSettings::get();
	const double scale=Min(m_mapWidth,m_mapDepth);
	const Vec2 p=point-Vec2{m_mapWidth*.5,m_mapDepth*.5};
	const double u=p.dot(m_landAxis),v=p.dot(Vec2{-m_landAxis.y,m_landAxis.x});
	// Warp the coast in two dimensions so small valleys branch off the larger bays.
	const double shoreV=v+scale*settings.terrain_largeWarpAmplitude*m_perlin.noise2D(u/(scale*settings.terrain_largeWarpScale),v/(scale*settings.terrain_largeWarpScale))
		+scale*settings.terrain_smallWarpAmplitude*m_perlin.noise2D(u/(scale*settings.terrain_smallWarpScale)+settings.terrain_smallWarpNoiseOffset,v/(scale*settings.terrain_smallWarpScale));
	const double bay=std::exp(-Square((shoreV-m_bayCenter)/(scale*settings.terrain_mainBayWidth)));
	const double secondBay=std::exp(-Square((shoreV+scale*settings.terrain_secondaryBayOffset)/(scale*settings.terrain_secondaryBayWidth)));
	const double coast=scale*(settings.terrain_coastOffset+settings.terrain_mainBayDepth*bay+settings.terrain_secondaryBayDepth*secondBay)
		+scale*settings.terrain_capeAmplitude*Sin(shoreV/(scale*settings.terrain_capeScale)+m_terrainPhase)
		+scale*settings.terrain_inletAmplitude*m_perlin.noise2D(shoreV/(scale*settings.terrain_inletScale),settings.terrain_inletNoiseOffset)
		+scale*settings.terrain_shoreDetailAmplitude*m_perlin.noise2D(shoreV/(scale*settings.terrain_shoreDetailScale),settings.terrain_shoreDetailNoiseOffset);
	return u-coast;
}

double World::seabedHeight(double inland) const
{
	const auto& settings=GenerationSettings::get();
	const double scale=Min(m_mapWidth,m_mapDepth),relief=Min(1.0,scale/settings.terrain_fullReliefMapSize);
	return -settings.terrain_seaDepth*relief*(1-std::exp(inland/(scale*settings.terrain_seaShelfWidth)));
}

/// @brief 重い地形計算は共有格子に一度だけ行い、16m地表と地図は補間で参照する。
void World::buildMacroTerrain()
{
	const auto& settings = GenerationSettings::get();
	const int columns = Max(2, static_cast<int>(Ceil(m_mapWidth / settings.terrain_macroSampleStep)));
	const int rows = Max(2, static_cast<int>(Ceil(m_mapDepth / settings.terrain_macroSampleStep)));
	m_macroStepX = m_mapWidth / columns;
	m_macroStepZ = m_mapDepth / rows;
	const TerrainErosion::Region region{ m_seed, m_mapWidth, m_mapDepth, m_landAxis, m_bayCenter, [this](Vec2 point) { return inlandDistance(point); } };
	const auto evolved = TerrainErosion::evolve(region, Size{ columns + 1, rows + 1 });
	m_headwaters = evolved->headwaters;
	m_terrainEvolution = { evolved->uplifted, evolved->eroded, evolved->deposited, evolved->upliftMetres, evolved->erosionMetres, evolved->depositionMetres };
	m_macroTerrain = Grid<Float2>(columns + 1, rows + 1);
	ParallelJobs::run(rows + 1, [&](int z)
	{
		for (int x = 0; x <= columns; ++x)
		{
			const double inland = inlandDistance(Vec2{ x * m_macroStepX, z * m_macroStepZ });
			auto& value = m_macroTerrain[{x, z}];
			if (inland <= 0) { value = Float2{ Min(-.05, seabedHeight(inland)), 0 }; continue; }
			if (evolved->height[z][x] < 0) { value = Float2{ Min(-.3f, evolved->height[z][x]), 0 }; continue; }
			// 海底の傾きとそろえた浜を作り、海岸線が格子の角に沿わないようにする。
			const double height = Clamp(static_cast<double>(evolved->height[z][x]), Min(settings.terrain_beachHeight, inland * .06), Max(.05, inland * settings.terrain_talusSlope));
			value = Float2{ height, evolved->relief[z][x] * transitionBetween(inland, 250.0) };
		}
	});
	// 地図の端につながる水面だけを海とみなす。
	m_macroOcean = Grid<uint8>(columns + 1, rows + 1, 0);
	Array<Point> pending;
	const auto visit = [&](Point cell)
	{
		if (!m_macroOcean.inBounds(cell) || m_macroOcean[cell] || m_macroTerrain[cell].x > 0) { return; }
		m_macroOcean[cell] = 1; pending << cell;
	};
	for (int x = 0; x <= columns; ++x) { visit({ x, 0 }); visit({ x, rows }); }
	for (int z = 0; z <= rows; ++z) { visit({ 0, z }); visit({ columns, z }); }
	for (size_t index = 0; index < pending.size(); ++index)
	{
		for (const Point offset : { Point{ -1, 0 }, Point{ 1, 0 }, Point{ 0, -1 }, Point{ 0, 1 } }) { visit(pending[index] + offset); }
	}
}

/// @brief 侵食面の高低差から尾根と支谷を際立たせ、流路を除く平野に段丘を残す。
/// @details 集水と流路の決定には元の侵食面を使う。補正は全チャンクで共有し、流路を作り直す場合も累積させない。
void World::buildLandforms()
{
	m_landform.clear();
	if (m_terrainVersion == TerrainVersion::Original) { return; }
	const auto size = m_macroTerrain.size();
	m_landform.assign(size, 0.f);

	// 川の両岸に連続した低地を残す。合流点では最も近い岸を使い、大きな川ほど氾濫原を広げる。
	Grid<float> clearance(size, 1.f);
	for (const auto& reach : m_rivers.reaches)
	{
		const Vec2 p = (reach.start.xz() + reach.end.xz()) * .5;
		const double width = Max(reach.halfWidth, reach.endHalfWidth);
		// 支谷は水際だけを保護して山の起伏を残し、本流の低地に広い氾濫原を取る。
		const double plain = m_terrainVersion >= TerrainVersion::MountainStreams ? transitionBetween(width, 22.) : 1.;
		const double inner = width + Math::Lerp(44., 100., plain), fringe = Math::Lerp(85., 170., plain) + width;
		const double radius = inner + fringe;
		const int left = Max(0, static_cast<int>((p.x - radius) / m_macroStepX));
		const int top = Max(0, static_cast<int>((p.y - radius) / m_macroStepZ));
		const int right = Min(size.x - 1, static_cast<int>((p.x + radius) / m_macroStepX));
		const int bottom = Min(size.y - 1, static_cast<int>((p.y + radius) / m_macroStepZ));
		for (int z = top; z <= bottom; ++z) for (int x = left; x <= right; ++x)
		{
			auto& weight = clearance[z][x];
			if (weight <= 0) { continue; }
			const double square = Square(p.x - x * m_macroStepX) + Square(p.y - z * m_macroStepZ);
			if (square < radius * radius)
			{
				weight = Min(weight, static_cast<float>(transitionBetween(Sqrt(square) - inner, fringe)));
			}
		}
	}
	const auto& settings = GenerationSettings::get();
	const double scale = Min(1., Min(m_mapWidth, m_mapDepth) / settings.terrain_fullReliefMapSize);
	ParallelJobs::run(size.y, [&](int z)
	{
		for (int x = 0; x < size.x; ++x)
		{
			const double height = m_macroTerrain[z][x].x, relief = m_macroTerrain[z][x].y;
			if (height <= 1 || clearance[z][x] == 0) { continue; }
			// 近くの斜面と数百m先の山腹の両方から相対的に高い所が尾根、低い所が谷筋。
			const auto prominence = [&](double radius)
			{
				const int dx = Max(1, static_cast<int>(Round(radius / m_macroStepX)));
				const int dz = Max(1, static_cast<int>(Round(radius / m_macroStepZ)));
				double sum = 0;
				for (int j = -1; j <= 1; ++j) for (int i = -1; i <= 1; ++i)
				{
					if (i == 0 && j == 0) { continue; }
					sum += Max(0.f, m_macroTerrain[Clamp(z + j * dz, 0, size.y - 1)][Clamp(x + i * dx, 0, size.x - 1)].x);
				}
				return height - sum / 8;
			};
			const double spur = prominence(160), ridge = prominence(480);
			const double mountain = transitionBetween(relief - 32., 125.);
			const double reliefGain = Clamp(.42 * spur + .27 * ridge, -28., 54.);
			// 段丘面は緩やかに続き、縁だけが斜面になる。支谷では段丘を途切れさせる。
			const double u = x * m_macroStepX, v = z * m_macroStepZ;
			const double belt = m_perlin.noise2D(u / 1750. + 17.3, v / 1750. + 29.7)
				+ .38 * m_perlin.noise2D(u / 610. + 53., v / 610. - 17.);
			const double remnant = transitionBetween(belt - .23, .28) * transitionBetween(ridge + 14., 14.);
			const double terrace = remnant * (10. + 25. * transitionBetween(belt - .45, .38));
			// 低地では孤立した小さな盛り上がりを均し、田畑や街の続く緩斜面を残す。
			const double plain = -Clamp(.36 * spur + .16 * ridge, 0., 4.) * (1. - remnant);
			const double offset = Math::Lerp(terrace + plain, reliefGain, mountain);
			m_landform[z][x] = static_cast<float>(Max(-height * .25, offset) * scale * clearance[z][x] * transitionBetween(height - 1., 14.));
		}
	});
}

/// @brief 地区境界でも連続する広域の起伏補正 [m]。
double World::landformHeight(double x, double z) const
{
	if (m_landform.isEmpty()) { return 0; }
	const double u = Clamp(x / m_macroStepX, 0., m_landform.width() - 1.), v = Clamp(z / m_macroStepZ, 0., m_landform.height() - 1.);
	const int col = Min(static_cast<int>(m_landform.width()) - 2, static_cast<int>(u));
	const int row = Min(static_cast<int>(m_landform.height()) - 2, static_cast<int>(v));
	return Math::Lerp(Math::Lerp(m_landform[row][col], m_landform[row][col + 1], u - col),
		Math::Lerp(m_landform[row + 1][col], m_landform[row + 1][col + 1], u - col), v - row);
}

void World::computeBiomeParams(float wx, float wz, float& outBase, float& outAmp) const
{
	const double x = Clamp(wx / m_macroStepX, 0.0, m_macroTerrain.width() - 1.0), z = Clamp(wz / m_macroStepZ, 0.0, m_macroTerrain.height() - 1.0);
	const int col = Min(static_cast<int>(m_macroTerrain.width()) - 2, static_cast<int>(x));
	const int row = Min(static_cast<int>(m_macroTerrain.height()) - 2, static_cast<int>(z));
	const auto a = m_macroTerrain[{col, row}], b = m_macroTerrain[{col + 1, row}];
	const auto c = m_macroTerrain[{col, row + 1}], d = m_macroTerrain[{col + 1, row + 1}];
	outBase = static_cast<float>(Math::Lerp(Math::Lerp(a.x, b.x, x - col), Math::Lerp(c.x, d.x, x - col), z - row));
	outAmp = static_cast<float>(Math::Lerp(Math::Lerp(a.y, b.y, x - col), Math::Lerp(c.y, d.y, x - col), z - row));
	// 海側の急な水深変化を陸の四隅と直線補間すると、斜めの浜が64mごとの階段になる。
	// 外海に接する浅瀬だけ周囲4×4点を3次Bスプラインでつなぐ。深い沖や高い崖の
	// 影響を抑え、海岸の向きやチャンク境界によらず地形・水域・河口で同じ高さを使う。
	if (m_terrainVersion < TerrainVersion::CoastalShelf || outBase <= -9.f || outBase >= 6.f) { return; }
	const auto cubic = [](double t)
	{
		const double s=1.-t;
		return std::array<double,4>{s*s*s/6., (4.-6.*t*t+3.*t*t*t)/6., (4.-6.*s*s+3.*s*s*s)/6., t*t*t/6.};
	};
	const auto u=cubic(x-col), v=cubic(z-row);
	double marine=0., beach=0.;
	for (int j=0; j<4; ++j) for (int i=0; i<4; ++i)
	{
		const Point at{Clamp(col+i-1,0,static_cast<int>(m_macroOcean.width())-1),
			Clamp(row+j-1,0,static_cast<int>(m_macroOcean.height())-1)};
		const double weight=u[i]*v[j];
		marine+=weight*m_macroOcean[at];
		beach+=weight*Clamp(static_cast<double>(m_macroTerrain[at].x),-3.5,4.);
	}
	if (marine <= 0. || marine >= 1.) { return; }
	const double edge=transitionBetween(marine,.09)*transitionBetween(1.-marine,.10);
	const double shallow=transitionBetween(outBase+9.,7.)*transitionBetween(6.-outBase,4.);
	const double bar=.23*m_perlin.noise2D(wx/89.+11.,wz/89.)+.075*m_perlin.noise2D(wx/38.,wz/38.+31.);
	outBase=static_cast<float>(Math::Lerp(static_cast<double>(outBase),beach+bar,edge*shallow));
}

BiomeType World::getBiome(float wx, float wz) const
{
	const auto& settings = GenerationSettings::get();
	float base, relief; computeBiomeParams(wx, wz, base, relief);
	if (base < 0)
	{
		const int x=Clamp(static_cast<int>(Round(wx/m_macroStepX)),0,static_cast<int>(m_macroOcean.width())-1);
		const int z=Clamp(static_cast<int>(Round(wz/m_macroStepZ)),0,static_cast<int>(m_macroOcean.height())-1);
		// 水際の格子は陸側へ丸められることがあるので、隣の格子も見る。
		for (int dz=-1; dz<=1; ++dz) for (int dx=-1; dx<=1; ++dx)
		{
			const Point cell{x+dx,z+dz};
			if (m_macroOcean.inBounds(cell) && m_macroOcean[cell]) { return BiomeType::Ocean; }
		}
		return BiomeType::Lake;
	}
	if (base > settings.terrain_mountainRangeBiomeHeight) { return BiomeType::MountainRange; }
	if (base > settings.terrain_mountainBiomeHeight) { return BiomeType::Mountain; }
	if (relief > settings.terrain_foothillBiomeRelief) { return BiomeType::Foothill; }
	if (relief > settings.terrain_hillBiomeRelief) { return base < settings.terrain_coastalHillHeight ? BiomeType::CoastalHill : BiomeType::Hill; }
	if (base < settings.terrain_coastalPlainHeight) { return BiomeType::CoastalPlain; }
	return BiomeType::Basin;
}

float World::computeBaseHeight(float wx, float wz) const
{
	float base, relief; computeBiomeParams(wx, wz, base, relief);
	if (base < 0) { return base; }
	const auto& settings = GenerationSettings::get();
	// 平野にはゆるい微地形だけを足し、水際では消す。
	const double plain = (m_perlin.octave2D0_1(wx * settings.terrain_plainFrequency, wz * settings.terrain_plainFrequency, 3, .5) - .5)
		* settings.terrain_plainDetail * Clamp((base - 1.0) / 8.0, 0.0, 1.0);
	// 侵食の計算より細かい沢と小尾根。周囲の高低差に応じて足し、谷底は平らに残す。
	const double rugged = transitionBetween(relief - settings.terrain_hillBiomeRelief, settings.terrain_ruggedRelief - settings.terrain_hillBiomeRelief);
	double fine = 0;
	if (rugged > 0)
	{
		double weight = 1, total = 0, gain = 1, frequency = settings.terrain_ridgeFrequency;
		for (int octave = 0; octave < settings.terrain_ridgeOctaves; ++octave)
		{
			const double signal = Square(1 - Abs(m_perlin.noise2D(wx * frequency + 37.0 * octave, wz * frequency - 91.0 * octave))) * weight;
			fine += signal * gain; total += gain;
			weight = Clamp(signal * 1.6, 0.0, 1.0); gain *= .5; frequency *= 2.03;
		}
		fine = (fine / total - .35) * rugged * Min(settings.terrain_mountainDetailLimit, relief * settings.terrain_mountainDetail);
	}
	return static_cast<float>(Max(.05, base + plain + fine));
}
HeightMapResult World::buildHeightMap(Point chunkCoord) const
{
	// 1 チャンク分の格子点高さをまとめて生成し、最小・最大標高も同時に記録する。
	constexpr float cellSize = static_cast<float>(CHUNK_SIZE) / HEIGHT_CELLS;
	Grid<float> hm(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, 0.0f);
	float lo =  1e30f;
	float hi = -1e30f;
	for (int row = 0; row <= HEIGHT_CELLS; ++row)
	{
		for (int col = 0; col <= HEIGHT_CELLS; ++col)
		{
			const float wx = chunkCoord.x * CHUNK_SIZE + col * cellSize;
			const float wz = chunkCoord.y * CHUNK_SIZE + row * cellSize;
			const float h  = computeHeight(wx, wz);
			hm[{ col, row }] = h;
			if (h < lo) lo = h;
			if (h > hi) hi = h;
		}
	}
	return { std::move(hm), lo, hi };
}

double World::riverGroundHeight(double x,double z) const
{
	// 山地の川は細部の起伏ではなく、侵食で刻んだ広域の谷に沿って流す。細部の起伏まで拾うと、
	// 水面が上流の窪みの高さに縛られて下流で谷底より深い溝になる。平地は細部の起伏も含めた高さを使う。
	float base, amplitude; computeBiomeParams(static_cast<float>(x), static_cast<float>(z), base, amplitude);
	const double full = computeBaseHeight(static_cast<float>(x), static_cast<float>(z));
	return Math::Lerp(full, static_cast<double>(base), Clamp((amplitude - 15.0) / 30.0, 0.0, 1.0));
}

void World::generateRivers()
{
	m_rivers.generate(m_mapWidth,m_mapDepth,
		[this](double x,double z) { return riverGroundHeight(x,z); },
		[this](double x,double z) { return getBiome(static_cast<float>(x),static_cast<float>(z))==BiomeType::Ocean; },false,true,m_terrainVersion,m_headwaters);
	buildLandforms();
}

void World::generateSourceWater(bool riversEnabled,bool routedRivers)
{
	const Stopwatch timer{StartImmediately::Yes};
	m_rivers = RiverNetwork{};
	const auto height = [this](double x,double z) { return riverGroundHeight(x,z); };
	const auto marine = [this](double x,double z) { return getBiome(static_cast<float>(x),static_cast<float>(z)) == BiomeType::Ocean; };
	if (riversEnabled) { m_rivers.generate(m_mapWidth,m_mapDepth,height,marine,!routedRivers,routedRivers,m_terrainVersion,m_headwaters); }
	buildLandforms();
	std::vector<SourceWater::Source> sources;
	for (const auto& source : m_rivers.waterSources) { sources.push_back({source.position.x,source.position.y,source.rate}); }
	const auto bed=[this](double x,double z) { return (computeHeight(static_cast<float>(x+8),static_cast<float>(z-8))
		+computeHeight(static_cast<float>(x-8),static_cast<float>(z+8)))*.5; };
	m_sourceWater = std::make_unique<SourceWater>(m_mapWidth,m_mapDepth,bed,marine,sources);
	// 海岸の川の水源が水の格子で海の格子に入ると受け付けられず、その川が干上がる。近くの陸の格子へ移して作り直す。
	if (m_sourceWater->rejectedSources()>0)
	{
		const auto& grid=m_sourceWater->grid();
		for (auto& source : sources)
		{
			const int cellX=static_cast<int>(Floor(source.x/grid.cellSize)),cellZ=static_cast<int>(Floor(source.z/grid.cellSize));
			if (cellX>=0 && cellZ>=0 && cellX<grid.width && cellZ<grid.height && !m_sourceWater->ocean(cellX,cellZ)) { continue; }
			double nearest=Math::Inf;
			for (int dz=-4; dz<=4; ++dz) for (int dx=-4; dx<=4; ++dx)
			{
				const int x=cellX+dx,z=cellZ+dz;
				if (x<0 || z<0 || x>=grid.width || z>=grid.height || m_sourceWater->ocean(x,z) || dx*dx+dz*dz>=nearest) { continue; }
				nearest=dx*dx+dz*dz; source.x=(x+.5)*grid.cellSize; source.z=(z+.5)*grid.cellSize;
			}
		}
		m_sourceWater = std::make_unique<SourceWater>(m_mapWidth,m_mapDepth,bed,marine,sources);
	}
	std::vector<SourceWater::Channel> channels;channels.reserve(m_rivers.reaches.size());
	std::map<std::pair<double,double>,int> downstream;
	for (std::size_t i=0;i<m_rivers.reaches.size();++i) { const auto& reach=m_rivers.reaches[i];downstream[{reach.start.x,reach.start.z}]=static_cast<int>(i); }
	for (const auto& reach:m_rivers.reaches)
	{
		const auto found=downstream.find({reach.end.x,reach.end.z});
		const int next=found!=downstream.end() ? found->second : marine(reach.end.x,reach.end.z) ? -2 : -1;
		channels.push_back({reach.start.x,reach.start.z,reach.end.x,reach.end.z,reach.start.y,reach.end.y,
			reach.halfWidth*2,reach.endHalfWidth*2,Max(.5,GenerationSettings::get().rivers_bedDepth+reach.incision),next,0});
	}
	std::size_t mapped=0;
	for (const auto& source:m_rivers.waterSources)
	{
		const auto found=downstream.find({source.position.x,source.position.y});
		const auto nearest=m_rivers.nearest(source.position);
		const int index=found!=downstream.end() ? found->second : nearest.reach;
		if (index>=0) { channels[static_cast<std::size_t>(index)].inlet+=source.rate;++mapped; }
	}
	if (!channels.empty()) { m_sourceWater->configureChannels(std::move(channels)); }
	DBG_LOG(U"[RiverWater] reaches={} mappedSources={}/{} initialStored={}m3"_fmt(m_rivers.reaches.size(),mapped,sources.size(),m_sourceWater->ownedVolume()));
	m_waterBacklog = m_lastWaterLog = 0.0;
	DBG_LOG(U"[SourceWater] initialized seed={} grid={}x{} spacing={}m sources={} rejected={} seaCells={} seaLevel=0 sinkOnly=1 setupMs={:.2f}"_fmt(
		m_seed,m_sourceWater->grid().width,m_sourceWater->grid().height,m_sourceWater->grid().cellSize,
		m_sourceWater->sourceCount(),m_sourceWater->rejectedSources(),m_sourceWater->oceanCells(),timer.msF()));
}

bool World::saveSourceWater(FilePathView path) const
{
	if (!m_sourceWater) { return false; }
	std::ofstream stream{std::filesystem::path{String{path}.toWstr()},std::ios::binary};
	if (!stream || !m_sourceWater->write(stream)) { return false; }
	stream.flush(); return static_cast<bool>(stream);
}

bool World::verifySourceWater(FilePathView path) const
{
	if (!m_sourceWater) { return false; }
	std::ifstream stream{std::filesystem::path{String{path}.toWstr()},std::ios::binary};
	return stream && m_sourceWater->read(stream,false);
}

bool World::loadSourceWater(FilePathView path)
{
	if (!m_sourceWater) { return false; }
	std::ifstream stream{std::filesystem::path{String{path}.toWstr()},std::ios::binary};
	const bool valid=stream && m_sourceWater->read(stream);
	DBG_LOG(U"[SourceWater] restore path={} valid={} t={}s stored={}m3 seaIn={}m3 balance={}m3"_fmt(
		path,valid,m_sourceWater->elapsed(),m_sourceWater->ownedVolume(),m_sourceWater->inflow(),m_sourceWater->balanceError()));
	return valid;
}

float World::waterBedHeight(double x,double z) const
{
	const Point coord{static_cast<int>(Floor(x/CHUNK_SIZE)),static_cast<int>(Floor(z/CHUNK_SIZE))};
	if (getChunk(coord)) { return sampleHeight(static_cast<float>(x),static_cast<float>(z)); }
	return computeHeight(static_cast<float>(x),static_cast<float>(z));
}

double World::waterSurfaceHeight(double x,double z) const
{
	if (!m_sourceWater) { return m_rivers.waterLevel({x,z}); }
	const auto water = m_sourceWater->sample(x,z,waterBedHeight(x,z));
	return water.depth > 0.003 || water.ocean ? water.head : 0.0;
}

double World::waterPlanningHeight(double x,double z) const
{
	return Max(waterSurfaceHeight(x,z),m_rivers.waterLevel({x,z}));
}

void World::prepareSourceWaterForNewGame()
{
	if (!m_sourceWater || m_sourceWater->channels().empty() || m_sourceWater->sourceCount()==0 || m_sourceWater->elapsed()!=0) { return; }
	const Stopwatch timer{StartImmediately::Yes};
	// Real point-source supply creates the initial river; no water is painted onto dry land.
	constexpr int kPreparationSteps=3600;
	m_sourceWater->advanceMany(kPreparationSteps,6.0);
	m_lastWaterLog=m_sourceWater->elapsed();
	DBG_LOG(U"[SourceWater] preparedNewGame t={}s steps={} sources={} injected={}m3 stored={}m3 seaOut={}m3 seaIn={}m3 balance={}m3 wallMs={:.2f}"_fmt(
		m_sourceWater->elapsed(),kPreparationSteps,m_sourceWater->sourceCount(),m_sourceWater->injected(),m_sourceWater->ownedVolume(),
		m_sourceWater->outflow(),m_sourceWater->inflow(),m_sourceWater->balanceError(),timer.msF()));
}

void World::advanceSourceWater(double gameSeconds)
{
	if (!m_sourceWater || gameSeconds <= 0.0) { return; }
	m_waterBacklog += gameSeconds*60.0;
	constexpr double kStep = 6.0;
	if (m_waterBacklog < kStep) { return; }
	const Stopwatch timer{StartImmediately::Yes};
	m_sourceWater->advance(kStep); m_waterBacklog -= kStep;
	if (m_sourceWater->elapsed()-m_lastWaterLog >= 600.0)
	{
		m_lastWaterLog = m_sourceWater->elapsed();
		DBG_LOG(U"[SourceWater] t={:.1f}s stepMs={:.3f} backlog={:.2f}s sources={} injected={:.6f}m3 stored={:.6f}m3 seaOut={:.6f}m3 seaIn={:.6f}m3 balance={:.9g}m3"_fmt(
			m_sourceWater->elapsed(),timer.msF(),m_waterBacklog,m_sourceWater->sourceCount(),m_sourceWater->injected(),
			m_sourceWater->ownedVolume(),m_sourceWater->outflow(),m_sourceWater->inflow(),m_sourceWater->balanceError()));
	}
}

float World::computeHeight(float wx,float wz) const
{
	return static_cast<float>(m_rivers.carveHeight({wx,wz},computeBaseHeight(wx,wz) + landformHeight(wx,wz)));
}

void World::setGridHeights(const Array<GridHeight>& values)
{
	for (const auto& value : values)
	{
		for (int cz=Max(0,(value.z-1)/HEIGHT_CELLS);cz<=Min(WORLD_CHUNKS-1,value.z/HEIGHT_CELLS);++cz)
		{
			for (int cx=Max(0,(value.x-1)/HEIGHT_CELLS);cx<=Min(WORLD_CHUNKS-1,value.x/HEIGHT_CELLS);++cx)
			{
				if (auto* chunk=getChunk({cx,cz})) { chunk->heightMap[{value.x-cx*HEIGHT_CELLS,value.z-cz*HEIGHT_CELLS}]=value.height; chunk->markMeshDirty(); }
			}
		}
	}
	if (!m_sourceWater || values.isEmpty()) { return; }
	// 川床は周りの格子点の高さだけで決まる。高さをすべて書いた後に、影響するセルを1回ずつ更新する。
	const auto& grid = m_sourceWater->grid();
	const double spacing = grid.cellSize;
	std::vector<bool> visited(static_cast<size_t>(grid.width)*grid.height,false);
	for (const auto& value : values)
	{
		const int cx = static_cast<int>(value.x*16.0/spacing), cz = static_cast<int>(value.z*16.0/spacing);
		for (int bz = Max(0,cz-1); bz <= Min(static_cast<int>(grid.height)-1,cz+1); ++bz)
		{
			for (int bx = Max(0,cx-1); bx <= Min(static_cast<int>(grid.width)-1,cx+1); ++bx)
			{
				const size_t index = static_cast<size_t>(bz)*grid.width+bx;
				if (visited[index]) { continue; }
				visited[index] = true;
				m_sourceWater->setBed(bx,bz,waterBedHeight((bx+0.5)*spacing,(bz+0.5)*spacing));
			}
		}
	}
}

void World::setGridHeight(int x,int z,float height)
{
	for (int cz=Max(0,(z-1)/HEIGHT_CELLS);cz<=Min(WORLD_CHUNKS-1,z/HEIGHT_CELLS);++cz)
		for (int cx=Max(0,(x-1)/HEIGHT_CELLS);cx<=Min(WORLD_CHUNKS-1,x/HEIGHT_CELLS);++cx)
		{
			if (auto* chunk=getChunk({cx,cz})) { chunk->heightMap[{x-cx*HEIGHT_CELLS,z-cz*HEIGHT_CELLS}]=height; chunk->markMeshDirty(); }
		}
	if (m_sourceWater)
	{
		const double spacing = m_sourceWater->grid().cellSize;
		const int cx = static_cast<int>(x*16.0/spacing), cz = static_cast<int>(z*16.0/spacing);
		for (int dz = -1; dz <= 1; ++dz)
		{
			for (int dx = -1; dx <= 1; ++dx)
			{
				const int bx = cx+dx, bz = cz+dz;
				if (bx >= 0 && bz >= 0 && bx < m_sourceWater->grid().width && bz < m_sourceWater->grid().height)
				{
					m_sourceWater->setBed(bx,bz,waterBedHeight((bx+0.5)*spacing,(bz+0.5)*spacing));
				}
			}
		}
	}
}
