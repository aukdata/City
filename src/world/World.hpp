#pragma once
#include "Chunk.hpp"
#include "../gen/TerrainType.hpp"
#include "../gen/RiverNetwork.hpp"
#include "../sim/SourceWater.hpp"

/// @brief チャンク管理クラス
/// @details 64×64 固定サイズワールド。カメラ周辺 5×5 チャンクをアクティブに保つ。
class World
{
public:
	// World は固定サイズチャンク集合と地形生成パラメータを持ち、参照と活性管理を仲介する。
	/// @brief カメラ位置を渡してアクティブチャンクを更新する
	void update(Vec3 cameraWorldPos);

	/// @brief 地形生成パラメータをセットする（generate() 前に呼ぶこと）
	void setGenerationParams(uint64 seed, float mapWidth, float mapDepth, TerrainVersion version = TerrainVersion::MountainStreams);
	TerrainVersion terrainVersion() const { return m_terrainVersion; }

	/// @brief 64×64 チャンク分の配列を事前確保する
	void reserveChunks();
	/// @brief 基本地形から流域を生成する。高さマップ生成前、または保存地形の復帰前に呼ぶ。
	void generateRivers();
	/// @brief Carve connected riverbeds and banks; only sources supply water and the sea drains it.
	void generateSourceWater(bool riversEnabled = true,bool routedRivers = true);
	/// @brief Establish fresh rivers from point-source supply during new-game loading, without advancing the calendar.
	void prepareSourceWaterForNewGame();
	/// @brief One bounded coarse step per frame, with hydraulic seconds tied to calendar minutes.
	void advanceSourceWater(double gameSeconds);
	/// @brief Preserve water and its exact mass ledger within the existing atomic save transaction.
	bool saveSourceWater(FilePathView path) const;
	bool verifySourceWater(FilePathView path) const;
	bool loadSourceWater(FilePathView path);
	double sourceWaterBacklog() const { return m_waterBacklog; }
	void restoreWaterBacklog(double value) { m_waterBacklog=IsFinite(value) && value>=0.0 ? value : 0.0; }
	const SourceWater* sourceWater() const { return m_sourceWater.get(); }
	/// @brief Sample exactly the visible installed terrain, falling back before chunks exist.
	float waterBedHeight(double x,double z) const;
	const RiverNetwork& rivers() const { return m_rivers; }
	/// @brief Area counts and moved thickness from the terrain evolution pass.
	struct TerrainEvolutionStats { int uplifted=0, eroded=0, deposited=0; double upliftMetres=0, erosionMetres=0, depositionMetres=0; };
	const TerrainEvolutionStats& terrainEvolution() const { return m_terrainEvolution; }
	/// @brief Actual source-fed surface; dry riverbeds have no water.
	double waterSurfaceHeight(double x,double z) const;
	/// @brief Expected river stage used for bridge and parcel clearance before water arrives.
	double waterPlanningHeight(double x,double z) const;
	/// @brief 共有格子点を隣接チャンクにも反映する（地形整形用）。
	void setGridHeight(int x,int z,float height);
	/// @brief 地形格子の1点（隣り合うチャンクで共有する点は1つに数える）の新しい高さ。
	struct GridHeight { int x=0, z=0; float height=0; };
	/// @brief 多数の格子点の高さをまとめて変える。結果は setGridHeight を順に呼ぶのと同じ。
	void setGridHeights(const Array<GridHeight>& values);


	/// @brief 事前計算済みの HeightMapResult をチャンクにインストールする
	void installChunkDirect(Point coord, HeightMapResult&& hmr);

	/// @brief チャンクを取得する（範囲外なら nullptr）
	const Chunk* getChunk(Point coord) const;
	Chunk*       getChunk(Point coord);

	/// @brief アクティブなチャンクの一覧を返す（キャッシュ済み参照）
	const Array<Chunk*>&       getActiveChunks();
	const Array<const Chunk*>& getActiveChunks() const;

	/// @brief ワールド座標から地形高さをサンプリングする（チャンク未生成時は 0 を返す）
	float sampleHeight(float wx, float wz) const;

	/// @brief チャンクを生成せずに直接 Perlin ノイズで高さを計算する（スレッド安全: const）
	float computeHeight(float wx, float wz) const;

	/// @brief ワールド座標のバイオーム種別を返す（スレッド安全: const）
	BiomeType getBiome(float wx, float wz) const;

	/// @brief チャンク座標に対応する heightMap を生成して返す（スレッド安全: const）
	HeightMapResult buildHeightMap(Point chunkCoord) const;

private:
	static Point worldToChunkCoord(Vec3 worldPos)
	{
		const int cx = static_cast<int>(Math::Floor(worldPos.x / CHUNK_SIZE));
		const int cy = static_cast<int>(Math::Floor(worldPos.z / CHUNK_SIZE));
		return { cx, cy };
	}

	static bool isValidCoord(Point coord)
	{
		return coord.x >= 0 && coord.x < WORLD_CHUNKS
		    && coord.y >= 0 && coord.y < WORLD_CHUNKS;
	}

	static int coordToIndex(Point coord)
	{
		return coord.y * WORLD_CHUNKS + coord.x;
	}

	/// @brief 広域の標高（m）と周囲との高低差（m）を補間して返す。
	void computeBiomeParams(float wx, float wz, float& outBase, float& outAmp) const;
	/// @brief 海岸線から陸側への距離（m）。海では負。
	double inlandDistance(Vec2 point) const;
	double seabedHeight(double inland) const;
	/// @brief 広域地形を一度だけ計算し、海とそれ以外の水面を分ける。
	void buildMacroTerrain();
	TerrainVersion m_terrainVersion = TerrainVersion::MountainStreams;
	Array<Headwater> m_headwaters; ///< 侵食段階の集水域を河川生成に渡す。
	Grid<Float2> m_macroTerrain;
	Grid<float> m_landform; ///< 侵食後の谷底から測った起伏の補正量 [m]。平野では段丘、山地では尾根・支谷。
	void buildLandforms();
	double landformHeight(double x, double z) const;
	Grid<uint8> m_macroOcean; ///< 地図の端につながる水面。
	double m_macroStepX = 64, m_macroStepZ = 64;

	/// @brief 種ごとの海岸法線、湾位置、岬の位相。全チャンクで同じ座標系を使う。
	Vec2 m_landAxis{1, 0};
	double m_bayCenter = 0;
	double m_terrainPhase = 0;

	void rebuildActiveChunkCache();

	std::unique_ptr<SourceWater> m_sourceWater;
	double m_waterBacklog = 0.0, m_lastWaterLog = 0.0;
	RiverNetwork m_rivers;
	TerrainEvolutionStats m_terrainEvolution;
	float computeBaseHeight(float wx,float wz) const;
	/// @brief 川の流路と水面を決める地面の高さ。山地では細部の起伏を除いた広域の谷の高さ。
	double riverGroundHeight(double x,double z) const;
	Array<Chunk>          m_chunks;
	Point                 m_cameraChunk{ 0x7FFFFFFF, 0x7FFFFFFF };
	Array<Chunk*>         m_activeChunks;
	Array<const Chunk*>   m_activeChunksConst;

	static constexpr int ACTIVE_RANGE = 4;

	// ----- 地形生成パラメータ -----
	uint64      m_seed     = 20260316ULL;
	float       m_mapWidth = 4096.0f;
	float       m_mapDepth = 4096.0f;
	PerlinNoise m_perlin   = PerlinNoise{ m_seed };
};
