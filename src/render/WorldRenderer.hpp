#pragma once
#include "ShaderAsset.hpp"
#include "BuildingSignage.hpp"
#include "TunnelGeometry.hpp"
#include "ModelBatch.hpp"
#include "BuildingLod.hpp"
#include "TreeInstances.hpp"
#include "BuildingInstanceBatch.hpp"
#include "RenderDistance.hpp"
#include "SourceWaterGeometry.hpp"
#include "TerrainSurfaceGeometry.hpp"
#include "../railway/RailwaySite.hpp"
#include "../world/World.hpp"
#include "../road/RoadNetwork.hpp"
#include <Siv3D/ViewFrustum.hpp>
#include <unordered_set>
#include <future>

/// @brief 地形メッシュの描画クラス
class WorldRenderer
{
public:
	/// @brief 実行中の描画設定。無効値は拒否し、設定変更は影キャッシュだけを更新する。
	bool setRenderDistance(double meters);
	[[nodiscard]] double renderDistance() const { return m_renderDistance; }
	/// @brief 影描画より前に現在の目位置を渡す。距離の境界が動けば影を更新する。
	void prepareView(Vec3 eye);
	[[nodiscard]] size_t treesSubmitted() const { return m_treeRenderer.nearInstances() + m_treeRenderer.farInstances(); }
	/// @brief 選択だけに使う可視性。建設・撤去用の buildingHitBox は変えない。
	[[nodiscard]] bool buildingWithinRenderDistance(const Chunk& chunk, int col, int row, const OrientedBox& bounds, Vec3 eye) const;
	void setWoodlandEnabled(bool enabled) { m_woodlandEnabled = enabled; }
	/// @brief アクティブチャンクをカリングして描画する
	/// @brief Load building GPU assets during the loading phase, before camera travel.
	void preloadBuildingModels();
	/// @brief Prepare initial road cuts and distant city proxies during loading.
	void prepareWorld(const World& world, const RoadNetwork& roads);
	/// @brief 鉄道施設・軌道と高架道路の植生離隔を、交通網の変更時に更新する。
	void setTransportSites(const TrainNetwork& network,const RoadNetwork& roads,const World& world);
	void render(World& world, const RoadNetwork& network, const BasicCamera3D& camera);
	/// @brief Draw cached opaque city geometry into the sun's depth target.
	void renderShadowCasters(Vec3 focus, double radius) const;
	[[nodiscard]] uint64 geometryRevision() const { return m_geometryRevision; }
	[[nodiscard]] uint64 shadowRevision() const { return m_geometryRevision + m_visibilityRevision; }
	[[nodiscard]] size_t buildingsConsidered() const { return m_buildingsConsidered; }
	[[nodiscard]] size_t buildingsSubmitted() const { return m_buildingsSubmitted; }
	struct ResidentialAccessRecord
	{
		int edgeId=-1;
		int64 parcelKey=-1;
		BuildingType type=BuildingType::None;
		Vec3 assignedRoadBoundary,emittedRoadEnd,emittedEntrance,targetEntrance;
	};
	/// @brief Exact accepted source identity and emitted endpoints for first-person regression views.
	[[nodiscard]] Array<ResidentialAccessRecord> residentialAccessRecords(Vec3 eye,double radius=150) const
	{
		Array<ResidentialAccessRecord> result; const Vec2 point{eye.x,eye.z};
		for (const auto& item : m_residentialAccessEntries)
		{
			for (const auto& record : item.second)
			{
				if (Vec2{record.emittedEntrance.x,record.emittedEntrance.z}.distanceFromSq(point)<=radius*radius) { result << record; }
			}
		}
		return result;
	}
	/// @brief Count accepted entry strips near the camera; used by bounded visual regression evidence.
	[[nodiscard]] size_t residentialAccessNearby(Vec3 eye,double radius=150) const
	{
		size_t count=0; const Vec2 point{eye.x,eye.z};
		for (const auto& [key,entries] : m_residentialAccessEntries) { for (const auto entry : entries) { count+=Vec2{entry.emittedEntrance.x,entry.emittedEntrance.z}.distanceFromSq(point)<=radius*radius; } }
		return count;
	}

	[[nodiscard]] size_t buildingDrawCalls() const { return m_buildingDrawCalls; }
	[[nodiscard]] size_t buildingTriangles() const { return m_buildingTriangles; }
	/// @brief Build terrain booleans from immutable snapshots off the render thread.
	void setAsyncTerrain(bool enabled) { m_asyncTerrain = enabled; }
	[[nodiscard]] size_t pendingTerrainJobs() const { return m_terrainJobs.size() + m_treeJobs.size() + m_buildingJobs.size(); }
	/// @brief 配置生成と地形生成の開始回数。カメラのLOD変更では増加しない。
	[[nodiscard]] uint64 treePlacementBuilds() const { return m_treePlacementBuilds; }
	[[nodiscard]] uint64 terrainBuilds() const { return m_terrainBuilds; }
	[[nodiscard]] size_t treeInstanceCount() const;
	/// @brief The same terrain-following, road-clipped geometry is used for parcel selection.
	MeshData landPatchSurface(const World& world,const RoadNetwork& network,Point coord,const LandPatch& patch);
	void setBuildingShader(const PixelShader& shader) { m_buildingShader = shader; }
	/// @brief 地形の遠景だけで使う土地利用のテクスチャと、通常の高さ地図は同じスロットを使う。
	void setTerrainShader(const PixelShader& shader,const Texture& cover={}) { m_terrainShader=shader; m_coverMap=cover; }
	void setLandscapeShaders(const PixelShader& field,const PixelShader& paddy,const PixelShader& foliage)
	{ m_fieldShader=field;m_paddyShader=paddy;m_foliageShader=foliage; }

	/// @brief 指定エッジ群に関係する地形 subtraction キャッシュを無効化する
	void invalidateTerrainForEdges(const RoadNetwork& network, const Array<int>& edgeIds);

	/// @brief 指定ノード群に関係する地形 subtraction キャッシュを無効化する
	void invalidateTerrainForNodes(const RoadNetwork& network, const Array<int>& nodeIds);

	/// @brief ノード移動時に、交差点と接続エッジ両端を含むチャンクだけを無効化する
	void invalidateTerrainNearDirtyNodes(const RoadNetwork& network, const Array<int>& nodeIds);

	/// @brief ノード移動時に、移動前ノード位置も含めて局所チャンクだけを無効化する
	void invalidateTerrainNearMovedNode(const RoadNetwork& network, int nodeId, Vec3 oldNodePos);

	/// @brief 既に削除されたエッジの旧 subtraction キャッシュだけを無効化する
	void invalidateTerrainForEdge(int edgeId);

	/// @brief 既に削除されたノードの旧 subtraction キャッシュだけを無効化する
	void invalidateTerrainForNode(int nodeId);

	/// @brief 地形 subtraction / 地形メッシュの全キャッシュを無効化する
	void invalidateAllTerrain();
	void setTunnelOpenings(const Array<TunnelGeometry::Opening>& openings) { m_tunnelOpenings=openings; invalidateAllTerrain(); }

	/// @brief 選択アウトライン用: 指定建物 1 棟のシルエットを描画する
	/// @details OBJ 建物はモデル形状、それ以外は Box 形状で描画する。
	///          色は呼び出し側の RT に白塗りされる想定（アルファ 1.0）。
	void drawBuildingSilhouette(const Chunk& chunk, const World& world,
	                            int col, int row, const ColorF& color);

	/// @brief 建物の当たり判定用 OrientedBox を返す（OBJ は外接直方体、それ以外は規定サイズ）
	Optional<OrientedBox> buildingHitBox(const Chunk& chunk, const World& world,
	                                     int col, int row);

private:
	double m_renderDistance = RenderDistance::kDefault;
	uint64 m_visibilityRevision = 0; ///< 影専用。カメラ移動で地形・選択のキャッシュを壊さない。
	bool m_woodlandEnabled = true;
	using Key = int64;
	Array<TunnelGeometry::Opening> m_tunnelOpenings;
	HashTable<Key,Array<s3d::Polygon>> m_transportSites;
	/// @brief 駅ビルの足元と広場の外周。車道を切り抜いた後の地表に舗装を施す。
	HashTable<Key,Array<s3d::Polygon>> m_stationAprons;
	size_t m_railwayNodeCount=0,m_railwayEdgeCount=0,m_railwayDepotCount=0;
	bool m_transportSitesDirty=true;

	/// @brief 建物種別ごとの描画バッチ（色 + マージ済みメッシュ）
	struct BuildingBatch
	{
		int    materialKey = 0;
		ColorF color;
		Mesh   mesh;
	};

	/// @brief OBJ モデルで描画する住宅建物1棟分のインスタンスデータ
	struct BuildingModelInstance
	{
		BuildingType type;     ///< 建物種別（モデル解決に利用）
		uint8  modelVariant;   ///< 種別内バリアント（住宅: 0..9, 商業: 固定 0）
		Float3 pos;       ///< 設置位置（Y は地表高さ）
		float  angle;     ///< Y 軸回転 [rad]
		Float3 scale;     ///< モデル座標の間口・高さ・奥行の倍率
		uint8 frontageVariant = 0;
		bool  narrow = false; ///< 間口の狭い2棟の片方
		Sphere distanceBounds{}; ///< モデルの実外接箱から作った保守的な距離境界。
	};

	struct BuildingModelAsset
	{
		Model model;
		Model distantModel;
		FilePath path;
		ModelTextureCache modelTextures, distantTextures;
		Array<ModelMeshSource> farGeometry;
		float scale = 1.0f;
		BuildingSignage::Mount signage; ///< 看板の取り付け位置
		bool ownEntrance = false; ///< 玄関・店先まで模型にあり、汎用の扉を重ねない
		Optional<float> frontWall; ///< 庇・バルコニーを除いた接道側の壁面 Z [モデル m]
		std::array<Array<BuildingBatch>,6> frontages; ///< ロード時に生成・材質別に結合する入口設備
		std::array<Array<BuildingBatch>,6> narrowFrontages; ///< 間口の狭い棟の入口設備（店・事務所だけ）
	};

	struct TerrainSubtractionQuad
	{
		Array<Vec2> footprint;
		RectF       bounds;
		float       bedBottomY = 0.0f;
		Array<MeshBoolean::HalfSpace> cutPlanes;
		bool designGrade = false; ///< 設計高の道路では路床より下の斜面を削らない。
		bool bridgeApproach = false; ///< 橋の取り付けでは坑道の天端まで地面を掘り抜かない。
		bool greenway = false; ///< 緑道の舗装端に沿って並木を植える。
		std::shared_ptr<const TerrainSurfaceGeometry::ApproachSeat> seat; ///< 取付道路の陸側で共有する路床。
		TerrainSurfaceGeometry::RoadbedGrade grade{}; ///< 設計勾配のある路床。bedBottomY は低い側の高さ。
	};

	/// @brief 開放された切通しだけは設計勾配の路床を残す。坑内は覆工形状で切削する。
	static TerrainSubtractionQuad tunnelCut(const TunnelGeometry::Opening& opening);

	struct TerrainMeshData
	{
		int      materialKey = 0;
		MeshData meshData;
	};

	struct TerrainMeshBatch
	{
		int         materialKey = 0;
		DynamicMesh mesh;
		Texture landUse{}; ///< 道路・田畑の詳細メッシュが届くまで地表に重ねる。
	};

	struct TerrainBooleanSubtractor
	{
		int         edgeId = -1;
		Array<TerrainSubtractionQuad> quads;
		Array<Key> touchedChunkKeys;
	};

	struct TerrainNodeSubtractor
	{
		int         nodeId = -1;
		Array<TerrainSubtractionQuad> quads;
		Array<Key> touchedChunkKeys;
	};

	/// @brief 地形待ちと植生生成の負荷を分離するジョブ単位の計測値。
	struct LandscapeBuildStats
	{
		double masksMilliseconds = 0.0;
		double patchesMilliseconds = 0.0;
		double woodlandMilliseconds = 0.0;
		size_t vertices = 0;
		size_t triangles = 0;
		size_t excludedTrees = 0;
	};

	/// @brief チャンクの景観メッシュデータを生成する。
	static Array<TerrainMeshData> buildLandscapeMeshData(const Chunk& chunk, const Array<TerrainSubtractionQuad>& quads,
		const Array<Chunk>& heightSnapshots, const RiverNetwork& rivers,
		const Array<Polygon>& sites, LandscapeBuildStats& stats, Array<TreeInstance>& trees, bool treesOnly, bool woodland = true, bool sourceWater = false);
	/// @brief 道路の切り抜きが届くまで、河床と同じ高さ格子を共有頂点で描く。
	static Array<TerrainMeshData> buildCoarseTerrainMeshData(const Chunk& chunk, const World& world);
	static Array<TerrainMeshData> buildTerrainMeshData(const Chunk& chunk, const Array<TerrainSubtractionQuad>& quads,
		const Array<s3d::Polygon>& stationAprons);

	/// @brief チャンクを描画する（DynamicMesh キャッシュを利用）
	void drawChunk(Chunk& chunk, const World& world, const RoadNetwork& network);
	/// @brief 地上視点で、読み込み範囲（約 4km）の外の山並みを地域地形で描く。
	void drawBackdropTerrain(const World& world, const Array<Chunk*>& activeChunks);
	/// @brief 完成した地形ジョブを既存の時間枠内でアップロードし、完成した組だけを公開する。
	void uploadCompletedTerrain();
	/// @brief 配置を地形のGPU転送から独立して公開する。
	void publishCompletedTrees();
	void startStreamingJobs(Key key, const Chunk& chunk, const World& world, const RoadNetwork& network, bool terrainDirty);
	void submitCachedTrees(Key key) const;

	/// @brief エッジ単位の subtraction 形状を必要時に構築して返す
	const TerrainBooleanSubtractor* getTerrainSubtractor(const RoadNetwork& network, int edgeId);
	/// @brief エッジの subtraction 形状を求める。キャッシュに触れないので並列に呼べる
	static Optional<TerrainBooleanSubtractor> makeTerrainSubtractor(const RoadNetwork& network, int edgeId);

	/// @brief ノード単位の subtraction 形状を必要時に構築して返す
	const TerrainNodeSubtractor* getTerrainNodeSubtractor(const RoadNetwork& network, int nodeId);
	/// @brief ノードの subtraction 形状を求める。キャッシュに触れないので並列に呼べる
	static Optional<TerrainNodeSubtractor> makeTerrainNodeSubtractor(const RoadNetwork& network, int nodeId);

	/// @brief 指定チャンクへ重なる subtraction 形状を組み立てて返す
	const Array<TerrainSubtractionQuad>& getChunkSubtractionQuads(const RoadNetwork& network, Point chunkCoord);

	/// @brief 指定チャンク群の地形メッシュ / subtraction キャッシュを無効化する
	void invalidateTerrainChunkKeys(const std::unordered_set<Key>& chunkKeys, bool rebuildImmediately = false);

	/// @brief edge/node subtractor から chunk subtractor cache を一括構築する
	void primeAllChunkSubtractorCaches(const RoadNetwork& network);

	struct LandscapeSnapshot;
	/// @brief 建物メッシュキャッシュを再構築する
	void rebuildBuildingMeshes(Key key, const Chunk& chunk, const World& world, const RoadNetwork& roads);
	/// @brief Capture chunk content and neighboring heights before launching CPU-only work.
	void startBuildingJob(Key key, const Chunk& chunk, const World& world, const RoadNetwork& roads);
	/// @brief Publish only current complete building snapshots, uploading at most one timed slice.
	void uploadCompletedBuildings();
	/// @brief Preserve position, rotation and extents with a cheap distant silhouette.
	void rebuildBuildingProxy(Key key, const Chunk& chunk, const World& world);
	/// @brief 遠景用の建物の頂点。ワーカで作り、描画スレッドで転送する。
	struct ProxyGeometry
	{
		HashTable<int, MeshData> solids;
		HashTable<int, ColorF> colors;
		HashTable<uint64, MeshData> landmarkGeometry;
		HashTable<uint64, Material> landmarkMaterials;
		size_t count = 0;
	};
	ProxyGeometry buildProxyGeometry(const Chunk& chunk, const World& world) const;
	void uploadBuildingProxy(Key key, const Chunk& chunk, ProxyGeometry&& source);
	/// @brief Cull material batches conservatively with their actual geometry bounds.
	void drawBuildingProxy(Key key);
	/// @brief Copy the nine-chunk neighborhood needed for height and carport clearance.
	LandscapeSnapshot buildingSnapshot(Key key, const Chunk& chunk, const World& world, const RoadNetwork& roads) const;

	/// @brief キャッシュ済み建物バッチを描画する
	void drawCachedBuildings(Key key);
	[[nodiscard]] bool useFarBuildings(Key key, Vec3 eye) const;
	[[nodiscard]] bool detailWithinRenderDistance(Key key, Vec3 eye) const;

	/// @brief 建物 OBJ（種別+バリアント）を必要時にロードして返す
	BuildingModelAsset& getBuildingModelAsset(BuildingType type, uint8 variant);
	void drawFrontage(const BuildingModelAsset& asset, const BuildingModelInstance& instance, bool shadowPass) const;

	struct TerrainJobResult
	{
		Array<TerrainMeshData> batches;
		Array<TerrainMeshData> landscape;
		double milliseconds = 0.0;
		double terrainMilliseconds = 0.0;
		LandscapeBuildStats landscapeStats;
	};
	struct TerrainJob
	{
		Key key;
		uint64 epoch;
		uint64 revision;
		std::future<TerrainJobResult> future;
		Optional<TerrainJobResult> result;
		Array<TerrainMeshBatch> uploadedTerrain;
		Array<BuildingBatch> uploadedLandscape;
		size_t terrainIndex=0,landscapeIndex=0;
		double uploadTotalMilliseconds=0,maxUploadMilliseconds=0;
		int uploadFrames=0;
	};
	/// @brief 地形と植栽のジョブで共有する不変の配置条件。
	struct LandscapeSnapshot
	{
		Chunk chunk;
		Array<Chunk> heights;
		Array<TerrainSubtractionQuad> quads;
		RiverNetwork rivers;
		Array<s3d::Polygon> sites;
		Array<s3d::Polygon> stationAprons;
		bool woodland = true;
		bool sourceWater = false; ///< Routed-water banks share cached terrain surfaces.
		/// @brief Assigned streets with covered gutters; residential entry ramps query only these copies.
		struct AccessRoads
		{
			HashTable<int, RoadEdge> edges;
			HashTable<int, CubicBezier> curves;
			const RoadEdge* getEdge(int id) const { const auto found = edges.find(id); return found == edges.end() ? nullptr : &found->second; }
			Optional<CubicBezier> getBezier(int id) const { const auto found = curves.find(id); return found == curves.end() ? none : Optional<CubicBezier>{found->second}; }
		} accessRoads;
	};
	struct TreeJobResult
	{
		Array<TreeInstance> instances;
		LandscapeBuildStats stats;
		double milliseconds = 0;
	};
	struct TreeJob
	{
		Key key;
		uint64 epoch, revision;
		std::future<TreeJobResult> future;
	};
	struct TreeChunk
	{
		Array<TreeInstance> instances;
		uint64 revision = 0;
	};
	/// @brief Immutable CPU assets; workers never access graphics resources.
	struct BuildingCpuAsset
	{
		Box bounds;
		float scale = 1;
		Array<ModelMeshSource> farGeometry;
		BuildingLod::Proxy proxy;
		bool ownEntrance = false; ///< The mesh has its own doorway, so no generic step is drawn.
		Optional<float> frontWall; ///< Loaded model's street-facing wall; none when the model is absent.
		BuildingSignage::Mount signage; ///< Where this model can carry signs.
	};
	struct FarBuildingMeshData { MeshData geometry; Material material; };
	struct BuildingJobResult
	{
		Array<TerrainMeshData> batches;
		Array<FarBuildingMeshData> farBatches;
		Array<BuildingModelInstance> instances;
		Array<TreeInstance> trees;
		Array<ResidentialAccessRecord> accessRecords;
		Optional<Box> detailBounds; ///< Render-distance bounds of limited detail materials.
		Optional<Box> farDistanceBounds; ///< Actual geometry bounds of every far-tier mesh.
		Box bounds;
		size_t farCount = 0, excludedTrees = 0;
		double largestDimension = 0;
		double milliseconds = 0;
	};
	struct BuildingJob
	{
		Key key;
		uint64 epoch, revision;
		std::future<BuildingJobResult> future;
		Optional<BuildingJobResult> result;
		Array<BuildingBatch> uploaded;
		Array<StaticModelBatch> uploadedFar;
		size_t index = 0, farIndex = 0;
	};
	static BuildingJobResult buildBuildingMeshData(const LandscapeSnapshot& input,
		const HashTable<uint32, BuildingCpuAsset>& models, bool includeLandscape);
	std::shared_ptr<const HashTable<uint32, BuildingCpuAsset>> m_cpuBuildingAssets;
	Array<BuildingJob> m_buildingJobs;
	/// @brief Low-cost roofs and walls for the full map; rare landmarks retain textured LOD geometry.
	struct BuildingProxyChunk
	{
		Array<BuildingBatch> solids;
		Array<StaticModelBatch> landmarks;
		size_t count = 0, triangles = 0;
	};
	HashTable<Key, BuildingProxyChunk> m_buildingProxyCache;
	bool m_regionalView = false;
	HashTable<Key, uint64> m_proxyRevisions;
	Array<TreeJob> m_treeJobs;
	HashTable<Key, TreeChunk> m_treeCache;
	HashTable<Key, Array<TreeInstance>> m_lotTreeCache;
	mutable TreeInstanceRenderer m_treeRenderer;
	mutable BuildingInstanceBatch m_buildingInstances;
	void drawBuildingInstances();
	uint64 m_treePlacementBuilds = 0, m_terrainBuilds = 0;
	Array<TerrainJob> m_terrainJobs;
	HashTable<Key, uint64> m_terrainRevisions;
	bool m_asyncTerrain = false;
	uint64 m_terrainEpoch = 0;

	Array<TerrainMeshBatch> m_regionalTerrain;
	MeshData m_backdropSource;                 ///< 遠景用の地域地形（世界の再生成時だけ作り直す）
	Array<TerrainMeshBatch> m_backdropTerrain; ///< 地上視点で詳細チャンクの外側に描く山並み
	Array<Point> m_backdropChunks;             ///< m_backdropTerrain が除外している詳細チャンク
	HashTable<Key, Array<TerrainMeshBatch>>       m_meshCache;
	HashTable<Key, Array<TerrainSubtractionQuad>> m_chunkSubtractorCache;
	HashTable<int, TerrainBooleanSubtractor>      m_edgeSubtractorCache;
	HashTable<int, TerrainNodeSubtractor>         m_nodeSubtractorCache;
	std::unordered_set<Key>                       m_pendingTerrainRebuildKeys;
	HashTable<Key, Array<BuildingBatch>>          m_buildingMeshCache;
	HashTable<Key, Array<BuildingBatch>>          m_landscapeMeshCache;
	HashTable<Key, Array<BuildingModelInstance>>  m_buildingModelCache;
	struct FarBuildings
	{
		Array<StaticModelBatch> batches;
		Box bounds;
		size_t count = 0;
		double largestDimension = 0;
		Box distanceBounds; ///< 全遠景メッシュの実ジオメトリ境界。
	};
	HashTable<Key, FarBuildings> m_farBuildings;
	HashTable<Key, Box> m_buildingDetailBounds;
	size_t m_buildingDrawCalls = 0, m_buildingTriangles = 0;
	HashTable<uint32, BuildingModelAsset>         m_buildingModels; ///< 建物 OBJ+TOML（遅延ロード）
	Array<Chunk*> m_lastActiveOrder;
	Array<Chunk*>                        m_sortedChunks;      ///< ソート済みチャンク（カメラ移動時のみ再ソート）
	Point                                m_lastSortChunk{ 0x7FFFFFFF, 0x7FFFFFFF };
	size_t                               m_lastActiveCount = 0;
	bool                                 m_chunkSubtractorPrimed = false;
	int                                  m_terrainRebuildBudget = 0;
	uint64 m_geometryRevision = 0;
	PixelShader m_buildingShader;
	/// @brief Building_PS の個体ごとの塗り分け番号。遠景の統合メッシュでは UV の整数部に同じ番号を焼き込む。
	struct BuildingTint { Float4 variant; };
	ConstantBuffer<BuildingTint> m_buildingTint;
	Texture m_coverMap;
	PixelShader m_terrainShader,m_fieldShader,m_paddyShader,m_foliageShader;
	/// @brief Water meshes are cached per active chunk; only two uploads are allowed per frame.
	void renderSourceWater(const World& world, bool regional);
	struct SourceWaterMesh
	{
		Mesh sea;
		DynamicMesh mesh;
		uint64 revision = 0, terrainRevision = 0, topology = 0;
		size_t vertices = 0;
		double updated = -1.0;
		bool dynamic = false;
		SourceWaterGeometry::LatticeCache lattice;
	};
	HashTable<Key,SourceWaterMesh> m_sourceWaterMeshes;
	Mesh m_sourceSeaRegional;
	SourceWaterMesh m_sourceLandRegional;
	struct SourceWaterVisual { Float4 parameters; };
	ConstantBuffer<SourceWaterVisual> m_sourceWaterVisual;
	PixelShader m_sourceWaterShader;
	const SourceWater* m_sourceWaterIdentity = nullptr;
	size_t m_sourceWaterCursor = 0;
	PixelShader m_waterShader{ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl", U"River_PS")};
	bool drawLandscapeBatch(int materialKey,Key key) const;
	Optional<ViewFrustum> m_buildingFrustum;
	HashSet<Key> m_distantDetailChunks;
	HashTable<Key, Vec2> m_treeHeightRanges;
	Vec3 m_lastSortEye{Math::Inf,0,0};
	Vec3 m_buildingEye{ 0, 0, 0 };
	size_t m_buildingsConsidered = 0, m_buildingsSubmitted = 0;
	HashTable<Key,Array<ResidentialAccessRecord>> m_residentialAccessEntries;
};
