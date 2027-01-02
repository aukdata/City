#pragma once
#include "../road/RoadNetwork.hpp"
#include "../road/BridgeLayout.hpp"
#include "../road/RoadConstruction.hpp"
#include "../road/GuideSign.hpp"
#include "../road/ArrowMarkingRegistry.hpp"
#include "../road/RoadPartRegistry.hpp"
#include "../sim/SimGraph.hpp"
#include "../traffic/SignalRegistry.hpp"
#include "../traffic/TrafficLight.hpp"
#include "../world/World.hpp"
#include <Siv3D/ViewFrustum.hpp>
#include "../world/HeightSnapshot.hpp"
#include "../road/LocationSigns.hpp"
#include "MountainRoadGeometry.hpp"
#include "../road/RoadSign.hpp"
#include "../gen/PowerLines.hpp"
#include <future>
#include <memory>

/// @brief 通常 / LOD の2段メッシュペア
struct LodMeshPair { Mesh detail; Mesh lod; };

/// @brief 部品メッシュ + 描画情報
struct PartMeshEntry
{
	LodMeshPair    meshPair;
	ColorF         color{ 0.35 };
	const Texture* texture = nullptr;  ///< null なら単色
	RoadPartType materialType = RoadPartType::Shoulder;
	bool asphalt = true; ///< 形状の種別ではなく路盤材質で舗装シェーダを選ぶ。
	std::shared_ptr<const MeshData> source; ///< 近景の頂点。区画ごとにまとめて描く時の材料
};

/// @brief 同マテリアルの LOD パーツを結合した描画バッチ（遠距離用）
struct PartLodBatch
{
	Mesh           mesh;
	ColorF         color{ 0.35 };
	const Texture* texture = nullptr;  ///< null なら単色
};

/// @brief 道路メッシュ・車線区画線の描画クラス
class RoadRenderer
{
public:
	static constexpr double kLodDist   = 1200.0;
	static constexpr double kPrepareDist = 1700.0;
	static constexpr double kLodDistSq = kLodDist * kLodDist;
	static constexpr double kDrawMaxDist   = 8000.0;
	static constexpr double kDrawMaxDistSq = kDrawMaxDist * kDrawMaxDist;

	/// @brief CPU cache construction performed in the latest render call.
	struct CacheBuildStats
	{
		int edges = 0, nodes = 0, markings = 0, furniture = 0, deferred = 0;
		size_t candidateEdges=0,candidateNodes=0;
		double partsMs = 0, nodesMs = 0, markingsMs = 0, furnitureMs = 0, fallbackMs = 0;
		[[nodiscard]] double buildMilliseconds() const { return partsMs + nodesMs + markingsMs + furnitureMs; }
	};
	[[nodiscard]] const CacheBuildStats& cacheBuildStats() const { return m_cacheBuildStats; }

	/// @brief Full-scan reference path for conservative index readback tests.
	void setSpatialQueryEnabled(bool enabled) { m_spatialQuery = enabled; }
	/// @brief Controlled reference path for overview rendering verification.
	void setOverviewEnabled(bool enabled) { m_overviewEnabled = enabled; }
	[[nodiscard]] size_t overviewDrawCalls() const { return m_overviewDrawCalls; }
	/// @brief Limit new detailed caches per render call; infinity is the synchronous reference.
	/// @details Existing geometry always draws. A single build cannot be interrupted.
	void setCacheBuildBudget(double milliseconds) { m_cacheBuildBudgetMs = Max(0.01, milliseconds); }

	/// @brief 道路部品アセットをロードする
	bool loadAssets();
	/// @brief 読み込み中に地域全体の簡略路面を準備し、視点移動時の一斉生成を避ける。
	/// @param view 指定すると、注視点の周りでも最初の画面に入る道路だけ GPU メッシュを作り、残りは表示の合間に少しずつ作る。
	void preloadFallbacks(const RoadNetwork& network,const World& world,Optional<Vec3> focus=none,const ViewFrustum* view=nullptr);
	/// @brief Prepare the initial nearby equipment before play; later visits use frame-bounded streaming.
	/// @param view 指定すると、最初の画面に入る道路だけを用意する。残りは通常の先読みに任せる。
	void preloadDetails(const RoadNetwork& network, const World& world, Vec3 eye, const ViewFrustum* view = nullptr);
	/// @brief Construction uses the paused/resumed game clock, never wall time.
	void setConstructionTime(GameTime now) { m_constructionNow = now; }

	void render(const RoadNetwork& network, const World& world,
	            const ViewFrustum& frustum, Vec3 cameraPos);

	/// @brief 送電線を差し替える。鉄塔と架空線のメッシュは次の render で 2km 区画ごとに作る。
	void setPowerLines(Array<PowerLines::Line> lines) { m_powerLines = std::move(lines); m_powerLineTiles.clear(); m_powerLinesDirty = true; }
	[[nodiscard]] const Array<PowerLines::Line>& powerLines() const { return m_powerLines; }

	/// @brief Reuse cached road structure, poles and signs in the static sun-depth pass.
	void renderShadowCasters(Vec3 focus, double radius);
	/// @brief Observe terrain edits before WorldRenderer consumes the dirty flags.
	void synchronizeTerrainChanges(const World& world, const RoadNetwork& network);
	/// @brief 駅と街路で同じ舗石の寸法、質感を使う。
	[[nodiscard]] const PixelShader& pavementShader() const { return m_pavementPS; }
	/// @brief 電柱の防犯灯と道路照明の位置を近景キャッシュから取り出す。
	void appendLamps(Array<Float4>& lamps) const;
	/// @brief 出庫の障害物判定にも描画と同じ沿道部品の間隔を渡す。
	[[nodiscard]] const RoadPartRegistry& roadParts() const { return m_partRegistry; }
	[[nodiscard]] uint64 geometryRevision() const { return m_geometryRevision; }

	/// @brief 信号機を描画する
	/// @param simGraph 旋回分類用に precomputed なエッジ接線角を取得する
	void drawSignals(const RoadNetwork& network, const SimGraph& simGraph,
	                 const World& world,
	                 const HashTable<int, TrafficLight>& trafficLights,
	                 GameTime gameNow, Vec3 cameraPos);

	/// @brief 表示要求のある小型標識テクスチャを合成する（3D シーン描画前・2D パイプライン有効時に呼ぶこと）
	void prepareSignTextures();

	/// @brief 路線番号・道路名標識（3D ポール＋テクスチャ板）を描画する
	void drawRouteSigns(const RoadNetwork& network, const World& world, Vec3 cameraPos);

	/// @brief 案内標識テクスチャを事前合成する（3D 描画前・2D 有効時に呼ぶこと）
	/// @details plan/21_guide_sign_spec.md §4 参照
	void prepareGuideSignTextures(const RoadNetwork& network);

	/// @brief 案内標識のキャッシュ済みテクスチャを取得する（パネルプレビュー用）
	/// @return 見つからなければ nullptr
	const Texture* getGuideSignCachedTexture(const GuideSignPlacement& g) const;

	/// @brief 信号レジストリへのアクセス
	const SignalRegistry& signalRegistry() const { return m_signalRegistry; }

	/// @brief 直近の render() で可視と判定されたエッジ ID の集合
	const HashSet<int>& visibleEdges() const { return m_visibleEdges; }

	/// @brief 選択アウトライン用: 指定エッジのシルエットを描画する（キャッシュ済みメッシュを単色で再利用）
	void drawEdgeSilhouette(int edgeId, const RoadNetwork& network, const World& world,
	                         const ColorF& color);

	/// @brief 選択アウトライン用: 指定ノードキャップのシルエットを描画する
	void drawNodeSilhouette(int nodeId, const RoadNetwork& network, const World& world,
	                         const ColorF& color);

	/// @brief 選択アウトライン用: 指定ノードの信号機のシルエットを描画する
	void drawSignalSilhouette(int nodeId, const RoadNetwork& network, const World& world,
	                           const ColorF& color);

	/// @brief 選択アウトライン用: 指定 ID の案内標識のシルエットを描画する
	void drawGuideSignSilhouette(int signId, const RoadNetwork& network, const World& world,
	                              const ColorF& color);

	/// @brief Visible signal mesh depth for resolving an overlapping building pick.
	[[nodiscard]] Optional<double> signalHitDistance(int nodeId, const RoadNetwork& network,
		const World& world, const Ray& ray, Vec3 eye);
	/// @brief Visible guide sign mesh depth, using the rendering transforms and geometry.
	[[nodiscard]] Optional<double> guideSignHitDistance(int signId, const RoadNetwork& network,
		const World& world, const Ray& ray) const;

	void invalidateEdgeCache(int edgeId, int nodeA = -1, int nodeB = -1);
	void invalidateAllCaches();
	void invalidateRouteSigns(int routeId) { m_routeSignCache.erase(routeId); }
	void invalidateCachesAroundNode(int nodeId, const RoadNetwork& network);

	/// @brief Planned / UnderConstruction エッジをワイヤーフレームで描画する
	void drawEdgeWireframe(const RoadEdge& edge, const RoadNetwork& network,
	                       const World& world, ColorF color);

	/// @brief 交差点ノードのワイヤーフレーム（B パス）を描画する
	void drawNodeCapWireframe(const RoadNetwork& network, int nodeId, const World& world);

	/// @brief Planned / UnderConstruction エッジを含む全交差点のワイヤーフレームを描画する
	void renderWireframes(const RoadNetwork& network, const World& world,
	                      const ViewFrustum& frustum, Vec3 cameraPos);

	struct LaneLineBatch
	{
		LaneLineBatch() = default;
		LaneLineBatch(const ColorF& batchColor, const MeshData& data, bool isCable = false, Array<Float4> lights = {})
			: color{ batchColor }, mesh{ data }, cable{ isCable }, lamps{ std::move(lights) }, source{ isCable ? nullptr : std::make_shared<const MeshData>(data) } {}
		ColorF color; Mesh mesh; bool cable = false;
		Array<Float4> lamps;
		std::shared_ptr<const MeshData> source; ///< 区画ごとにまとめて描く時の材料。電線は別のシェーダなので持たない
	};
	/// @brief エッジ単位の道路標示を統合生成する
	Array<LaneLineBatch> buildEdgeRoadMarkingBatches(const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& bezier,
	                                                    const World& world, float marginA, float marginB) const;

	/// @brief ノード単位の道路標示を統合生成する
	Array<LaneLineBatch> buildNodeRoadMarkingBatches(const RoadNetwork& network, int nodeId, const World& world, bool isClose) const;

	/// @brief CPU-only equipment geometry, safe to construct on workers.
	struct LaneLineMeshData { ColorF color; MeshData mesh; bool cable=false; Array<Float4> lamps; };
	void setAsyncDetails(bool enabled) { m_asyncDetails=enabled; }
	[[nodiscard]] size_t pendingDetailJobs() const { return m_detailJobs.size(); }
	/// @brief Whether a complete, current equipment snapshot has been published.
	[[nodiscard]] bool hasPublishedDetails(int edgeId) const
	{
		return m_streetFurnitureCache.contains(edgeId) && m_signCache.contains(edgeId) && m_guideSignCache.contains(edgeId);
	}

	/// @brief 市町村名の参照元を変更し、境界標識の位置を再生成する。
	void setMunicipalityLookup(std::function<String(Vec2)> lookup)
	{
		++m_detailEpoch;
		m_municipalityLookup = std::move(lookup);
		m_signCache.clear();
		clearClusters();
	}

private:
	/// @brief ポール＋看板 1基分の描画情報
	/// @details 種別ごとに OBJ メッシュ + テクスチャで描画。テクスチャは type + auxNumber から
	///   描画時に引き当てる（TextureAsset / m_signTextures）。
	struct SignDraw
	{
		Mat4x4       poleMat;                 ///< ポールに適用（Scale(1,h,1) * Translate(groundPos)）
		Mat4x4       boardMat;                ///< 看板に適用（RotateY(yaw) * Translate(boardCenter)）
		Vec3         poleTop;                 ///< ポール頂上のワールド座標（デバッグ目印用）
		RoadSignType type      = RoadSignType::None;
		int          auxNumber = 0;
		String       label;
	};

	/// @brief 案内標識 1基分の描画情報
	struct GuideSignDraw
	{
		Mat4x4 poleMat;
		Mat4x4 boardMat;
		Vec3   poleTop;
		Mesh   boardMesh,backMesh;    ///< 板寸法ごとに生成される平面メッシュ
		uint64 texKey = 0;   ///< m_guideSignTexCache のキー
		bool   overhead = false;      ///< 門型（片持ちの柱を描かない）
		Mesh   gantryMesh;            ///< 門型の柱と梁（ワールド座標）。隣の板の門型に掛ける板は空
	};

	/// @brief Captured metadata and CPU geometry only; no graphics assets enter workers.
	struct GuideSignMeshData { Mat4x4 poleMat,boardMat; Vec3 poleTop; MeshData board,back; uint64 texKey=0; bool overhead=false; MeshData gantry; };
	/// @brief 隣接道路の情報がある間に位置を確定し、非同期の描画処理には座標と標識の内容だけを渡す。
	struct SignSite
	{
		RoadSignType type;
		float arc,lateral;
		bool facesTangent;
		int number;
		String label;
	};
	Array<SignSite> signSites(const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& curve) const;
	template<class Heights>
	static Array<SignDraw> drawSignsAt(const RoadEdge& edge, const CubicBezier& curve, const Heights& heights,
		const RoadSign::PoleMetadata& meta, const Array<SignSite>& sites);

	/// @brief 交差点越しに結ぶ両側の電柱中心と腕金の方向。
	struct PoleAnchor { Vec3 center; Vec2 right; };
	struct PoleLink { PoleAnchor from,to; bool draw; };
	Array<PoleLink> junctionWires(const RoadNetwork& network,const RoadEdge& edge,const CubicBezier& curve,const World& world) const;
	/// @brief 周囲の高架と取付部を考慮した防護柵・法面計画。
	MountainRoadGeometry::GuardRail roadsidePlan(const RoadNetwork& network, const World& world, const RoadEdge& edge) const;

	/// @brief 両側の壁が連続する端だけ、隣の辺と同一の接合点を共有する。
	using BarrierEnds=std::array<Optional<Vec3>,2>;
	static BarrierEnds barrierEnds(const RoadNetwork& network,const RoadEdge& edge,const CubicBezier& curve,const World& world);

	struct DetailInput
	{
		RoadEdge edge; CubicBezier curve; HeightSnapshot heights;
		Array<SignSite> signSites;
		Array<GuideSignPlacement> guides;
		RoadSign::PoleMetadata signMeta; GuideSign::PoleMetadata guideMeta;
		float marginA,marginB;
		MountainRoadGeometry::GuardRail guardRail;
		Array<PoleLink> wires;
		BarrierEnds barrier;
		Array<Vec2> loweredWalks; ///< 排水桝の設置から除く切下げ範囲（弧長の始点と終点）。
	};
	struct DetailResult { Array<LaneLineMeshData> furniture; Array<SignDraw> signs; Array<GuideSignMeshData> guides; double milliseconds=0; };
	struct DetailJob
	{
		int edge; uint64 epoch,revision; std::future<DetailResult> future;
		Optional<DetailResult> result; Array<LaneLineBatch> uploaded; Array<GuideSignDraw> uploadedGuides;
		size_t furnitureIndex=0,guideIndex=0;
	};
	Array<DetailJob> m_detailJobs;
	HashTable<int,uint64> m_detailRevisions;
	uint64 m_detailEpoch=0;
	bool m_asyncDetails=false;
	void startDetailJob(const RoadEdge& edge,const RoadNetwork& network,const World& world,float marginA,float marginB);
	/// @brief 描画スレッドで、計算に要る値だけを写し取る。曲線のない道路では none。
	Optional<DetailInput> makeDetailInput(const RoadEdge& edge,const RoadNetwork& network,const World& world,float marginA,float marginB) const;
	static DetailResult buildDetails(const DetailInput& input);
	static GuideSignDraw uploadGuideSign(const GuideSignMeshData& data);
	void uploadCompletedDetails();
	static Array<LaneLineMeshData> buildFurnitureMeshData(const RoadEdge& edge,const CubicBezier& curve,const HeightSnapshot& heights,const MountainRoadGeometry::GuardRail& guardRail,float marginA,float marginB,const Array<PoleLink>& wires,
		const BarrierEnds& barrier,const Array<Vec2>& loweredWalks);
	static Array<SignDraw> buildSnapshotSigns(const DetailInput& input);
	static Array<GuideSignMeshData> buildSnapshotGuides(const DetailInput& input);

	/// @brief Every cell touched by an edge bound is indexed, including long cross-cell roads.
	HashTable<int64,HashSet<int>> m_spatialEdges,m_spatialNodes;
	HashTable<int,Array<int64>> m_edgeCells,m_nodeCells;
	HashTable<int64,Vec2> m_spatialHeights;
	HashSet<int> m_dirtySpatialEdges,m_dirtySpatialNodes;
	const RoadNetwork* m_spatialNetwork=nullptr;
	size_t m_indexedEdges=0,m_indexedNodes=0;
	bool m_spatialQuery=true;
	mutable Array<uint32> m_queryStamps; ///< querySpatial が最後に選んだ回。複数の区画にまたがる道を1度だけ返す。
	mutable uint32 m_queryStamp=0;
	bool m_plannedNearby=false; ///< 直近の render() で、描く範囲に計画中の道路があったか。
	void synchronizeSpatialIndex(const RoadNetwork& network, const World* world = nullptr);
	Array<int> querySpatial(Vec3 eye,const ViewFrustum& frustum,bool nodes) const;
	Array<int> queryNearbyNodes(const RoadNetwork& network, Vec3 eye, double radius);
	/// @brief Source strips stay indexed by owner so edits invalidate only their batch.
	/// @brief メッシュを持たない見た目だけの情報。既定の Mesh も確保と参照数の更新を伴うので、大量に複製する所では持たせない。
	struct SurfaceVisual
	{
		ColorF color{ 0.35 }; const Texture* texture = nullptr; RoadPartType materialType = RoadPartType::Shoulder; bool asphalt = true;
		SurfaceVisual() = default;
		SurfaceVisual(const PartMeshEntry& entry) : color{entry.color}, texture{entry.texture}, materialType{entry.materialType}, asphalt{entry.asphalt} {}
		[[nodiscard]] PartMeshEntry entry(const Mesh& mesh) const { return PartMeshEntry{{mesh, mesh}, color, texture, materialType, asphalt}; }
	};
	struct OverviewPart { std::shared_ptr<const MeshData> data; SurfaceVisual visual; };
	struct OverviewSource { int64 chunk; Array<OverviewPart> parts; int nodeA = -1, nodeB = -1; int64 cell = 0; };
	IdTable<OverviewSource, int64> m_overviewSources;
	HashTable<int64,HashSet<int64>> m_overviewOwners;
	HashTable<int64, Array<PartMeshEntry>> m_overviewBatches;
	HashSet<int64> m_overviewDrawn;
	HashSet<int64> m_overviewDirty;
	bool m_overviewEnabled = true;
	size_t m_overviewDrawCalls = 0;
	void rebuildOverview(int64 chunk);
	/// @brief 区画内の道路を材質ごとに1つの頂点列へまとめる。GPU には触れない。
	struct OverviewGroup { MeshData data; SurfaceVisual visual; };
	Array<OverviewGroup> mergeOverview(int64 chunk) const;
	void uploadOverview(int64 chunk, const Array<OverviewGroup>& groups);
	void invalidateOverview(int64 owner);
	void drawOverview(const ViewFrustum& frustum, Vec3 cameraPos);
	// ---- 近くの道路の束（RoadRenderer_Clusters.cpp） ----
	struct ClusterBatch { PartMeshEntry visual; bool castsShadow = false; };
	struct ClusterPiece { std::shared_ptr<const MeshData> data; PartMeshEntry visual; bool castsShadow = false; };
	struct ClusterResult { Array<ClusterBatch> batches; Array<MeshData> meshes; };
	struct RoadCluster
	{
		Array<ClusterBatch> batches;
		HashSet<int64> owners;          ///< 近景の形がそろった道路（id*2）と節点（id*2+1）
		bool dirty = false;
		double dirtySince = 0, changedAt = 0;
		uint64 revision = 0, drawnFrame = 0;
	};
	struct ClusterSlot { int64 cell = 0; bool merged = false; };
	struct ClusterJob
	{
		int64 cell = 0; uint64 revision = 0; Array<int64> owners;
		std::future<ClusterResult> future; Optional<ClusterResult> result; size_t uploaded = 0;
	};
	HashTable<int64, RoadCluster> m_clusters;
	IdTable<ClusterSlot, int64> m_clusterSlots;
	Array<ClusterJob> m_clusterJobs;
	Stopwatch m_clusterClock{ StartImmediately::Yes };
	uint64 m_clusterFrame = 0;
	size_t m_clusterDrawCalls = 0;
	static int64 clusterKey(Vec3 position);
	static ClusterResult mergeCluster(const Array<ClusterPiece>& pieces);
	/// @brief 近景の形がそろった道路・節点を、区画の束へ加える候補にする。
	void markClusterReady(int64 owner, Vec3 position);
	void touchCluster(RoadCluster& cluster);
	void releaseFromCluster(int64 owner);
	void clearClusters();
	void startClusterJob(int64 cell, RoadCluster& cluster);
	void updateClusters();
	void drawClusters(const ViewFrustum& frustum);
	/// @brief このフレームで区画の束として描き終えたか。
	[[nodiscard]] bool drawnByCluster(int64 owner) const;
	void renderClusterShadows(Vec3 focus, double radius) const;
	/// @brief 詳細を描く距離より遠く、1km四方の遠景バッチには近すぎる道路を、同じ区画ごとにまとめたもの。形は遠景バッチと同じ。
	struct FarCell { Array<PartMeshEntry> batches; uint64 revision = 0, frame = 0; bool ready = false, drawn = false; };
	struct FarCellJob { int64 cell; uint64 revision; std::future<Array<OverviewGroup>> future; };
	HashTable<int64, FarCell> m_farCells;
	Array<FarCellJob> m_farCellJobs;
	uint64 m_farFrame = 0, m_farRevision = 0;
	size_t m_farDrawCalls = 0;
	static Array<OverviewGroup> mergeParts(const Array<OverviewPart>& parts);
	void startFarCellJob(int64 cell, FarCell& state);
	void updateFarCells();
	/// @brief この道路の区画をまとめて描けたら true。まだ束がなければ用意を始めて false を返す。
	bool drawFarCell(int64 cell, const ViewFrustum& frustum, Vec3 cameraPos);
	/// @brief 交差点の形を用意する。今回の予算を使い切っていれば false。
	bool prepareNodeCap(const RoadNetwork& network, int nodeId, const World& world);
	CacheBuildStats m_cacheBuildStats;
	double m_cacheBuildBudgetMs = Math::Inf;
	struct VisibleRoad
	{
		int id;
		float distanceSquared;
		bool node, close;
		bool prepare = false;
	};
	Array<VisibleRoad> m_visibleRoads;
	IdTable<Array<PartMeshEntry>> m_fallbackEdges;
	HashSet<int> m_drawnFallbackEdges;
	IdTable<PartMeshEntry> m_fallbackNodes;
	void prepareFallbackEdge(const RoadEdge& edge,const RoadNetwork& network,const World& world);
	void prepareFallbackNode(int nodeId,const RoadNetwork& network,const World& world);
	/// @brief GPU に依存しない遠景用メッシュの頂点計算。読み取り専用で、複数スレッドから同時に呼べる。
	struct FallbackPartData { MeshData data; ColorF color; const Texture* texture = nullptr; RoadPartType type = RoadPartType::Roadbed; bool asphalt = true; };
	struct FallbackEdgeData { int64 chunk = 0, cell = 0; int nodeA = -1, nodeB = -1; Array<FallbackPartData> parts; };
	struct FallbackNodeData { bool valid = false; int64 chunk = 0, cell = 0; MeshData data; StringView roadbed = U"roadbed_asphalt"; ColorF asphaltColor{ 0.29, 0.30, 0.32 }; };
	[[nodiscard]] FallbackEdgeData buildFallbackEdgeData(const RoadEdge& edge,const RoadNetwork& network,const World& world) const;
	[[nodiscard]] FallbackNodeData buildFallbackNodeData(int nodeId,const RoadNetwork& network,const World& world) const;
	/// @brief 登録できる形にした値。GPU メッシュはまだ空で、複数スレッドから同時に作れる。
	struct FallbackEdgeEntries { Array<PartMeshEntry> entries; OverviewSource overview{}; };
	struct FallbackNodeEntry { std::shared_ptr<const MeshData> data; PartMeshEntry entry; int64 chunk = 0, cell = 0; bool valid = false; };
	FallbackEdgeEntries makeFallbackEdgeEntries(FallbackEdgeData&& data) const;
	FallbackNodeEntry makeFallbackNodeEntry(FallbackNodeData&& data) const;
	/// @param createMeshes false のとき GPU メッシュは初めて描く時まで作らず、遠景バッチ用の頂点だけを登録する。
	void commitFallbackEdge(int edgeId, FallbackEdgeEntries&& data, bool createMeshes = true);
	void commitFallbackNode(int nodeId, FallbackNodeEntry&& data, bool createMeshes = true);
	/// @brief 読み込み時に作らなかった遠景用メッシュを、描く直前に作る。
	void materializeFallbackEdge(int edgeId);
	/// @brief 開始時に画面の外だった近くの道路のメッシュを、毎フレームの短い時間で作り進める。
	void advanceDeferredMeshes();
	Array<int> m_deferredMeshes;
	void materializeFallbackNode(int nodeId);
	HashTable<int,Array<std::shared_ptr<const MeshData>>> m_pendingFallbackEdges;
	HashTable<int,std::shared_ptr<const MeshData>> m_pendingFallbackNodes;
	HashTable<int64,uint64> m_preloadedHeights;
	[[nodiscard]] bool canBuildCache();
	void drawFallbackEdge(const RoadEdge& edge, const RoadNetwork& network, const World& world);
	void drawFallbackNode(int nodeId, const RoadNetwork& network, const World& world);
	struct EdgeMargins { float atNodeA = 0.0f; float atNodeB = 0.0f; };
	struct EdgeBounds { Float3 center; float radiusSq; Array<Vec3> samples; };
	[[nodiscard]] EdgeBounds edgeBounds(const RoadNetwork& network, int edgeId) const;

	// ---- 描画 ----

	void drawEdge(const RoadEdge& edge, const RoadNetwork& network,
	              float marginA, float marginB, const World& world, bool isClose, bool prepareDetail = false, bool clustered = false);
	void drawNodeCap(const RoadNetwork& network, int nodeId, const World& world, bool isClose);

	// ---- メッシュ生成 ----

	/// @brief 1部品分の帯メッシュを生成する（共通関数）
	/// @param offsetL  道路中心からの左端 [m]
	/// @param offsetR  道路中心からの右端 [m]
	/// @param heightOffset  路面基準からの高低差 [m]
	MeshData buildStripMesh(const CubicBezier& bezier, const World& world,
	                        float offsetL, float offsetR, float heightOffset,
	                        float sStart, float sEnd, float lodFactor,
	                        bool useElevation = false) const;

	/// @brief テーパー対応ストリップメッシュ生成（A/B 端で左右オフセットが異なる場合）
	/// @param offsetA_L  A 端（s=0）の左端 [m]
	/// @param offsetA_R  A 端（s=0）の右端 [m]
	/// @param offsetB_L  B 端（s=totalLength）の左端 [m]
	/// @param offsetB_R  B 端（s=totalLength）の右端 [m]
	MeshData buildStripMeshTapered(const CubicBezier& bezier, const World& world,
	                               float offsetA_L, float offsetA_R,
	                               float offsetB_L, float offsetB_R,
	                               float heightOffset,
	                               float sStart, float sEnd, float lodFactor,
	                               float sideSkirtDrop = 0.0f,
	                               bool useElevation = false, int trafficLanes = 0) const;

	/// @brief 全部品のメッシュ配列を生成する
	Array<PartMeshEntry> buildPartMeshes(const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& bezier,
	                                     const World& world,
	                                     float marginA, float marginB);

	/// @brief 生活感を出す道路沿い設備（車・電柱・側溝・小看板）メッシュを生成する
	Array<LaneLineBatch> buildStreetFurnitureBatches(const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& bezier,
	                                                const World& world,
	                                                float marginA, float marginB) const;

	/// @brief 料金所・分岐点滅灯などエッジ所有の高速道路施設。点滅灯は描画時に色を切り替える。
	struct FacilityMesh
	{
		Mesh mesh;
		ColorF color{1};
		int blinkPhase=-1;
		bool asphalt=false; ///< 休憩施設の舗装には接続する道路の路盤材とシェーダを使う。
	};
	Array<FacilityMesh> buildFacilityMeshes(const RoadNetwork& network, const RoadEdge& edge, const World& world) const;
	void drawFacilities(const RoadNetwork& network, const RoadEdge& edge, const World& world);

	Array<LaneLineBatch> buildLaneStripeBatches(const RoadEdge& edge, const CubicBezier& bezier,
	                                          const World& world,
	                                          float marginA, float marginB,const Array<RoadMarkingPlacement>& markings) const;

	/// @brief エッジ単位の道路標示を canonical 配置へ正規化する
	Array<RoadMarkingPlacement> collectEdgeRoadMarkings(const RoadNetwork& network, const RoadEdge& edge) const;

	/// @brief ノード単位の道路標示を canonical 配置へ正規化する
	Array<RoadMarkingPlacement> collectNodeRoadMarkings(const RoadNetwork& network, int nodeId, bool isClose) const;

	/// @brief canonical 配置配列からエッジ道路標示を描画バッチへ変換する
	Array<LaneLineBatch> buildEdgeRoadMarkingsFromPlacements(const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& bezier,
	                                                         const World& world, float marginA, float marginB,
	                                                         const Array<RoadMarkingPlacement>& placements) const;

	/// @brief canonical 配置配列からノード道路標示を描画バッチへ変換する
	Array<LaneLineBatch> buildNodeRoadMarkingsFromPlacements(const RoadNetwork& network, int nodeId, const World& world,
	                                                         const Array<RoadMarkingPlacement>& placements) const;

	/// @brief ノードキャップの輪郭線分を生成する（全エッジ対象、ワイヤーフレーム B パス用）
	/// @return 線分の始点・終点ペア配列（Y は cap 面より 0.015 上げて Z ファイト回避）
	Array<std::pair<Vec3, Vec3>> buildNodeCapWireLines(const RoadNetwork& network, int nodeId,
	                                                   const World& world) const;

	/// @brief ノードキャップの全部品メッシュ配列を生成する
	/// @param onlyOpenEdges true なら Open/Existing のエッジのみを使う（A パス用）
	Array<PartMeshEntry> buildNodeCapParts(const RoadNetwork& network, int nodeId,
	                                       const World& world, int div,
	                                       bool onlyOpenEdges = true);

	/// @brief ノードキャップ上の車線区画線を生成する
	Array<LaneLineBatch> buildNodeCapLaneLines(const RoadNetwork& network, int nodeId, const World& world,
		const Array<RoadMarkingPlacement>& placements) const;

	/// @brief Joint (Blend) ノードの車線区画線を生成する
	Array<LaneLineBatch> buildJointBlendLaneLines(const RoadNetwork& network, int nodeId,
	                                              const RoadNode& node, const World& world) const;

	/// @brief 1エッジ分の道路標識変換情報を生成する
	/// @details plan/07_road_lane_spec.md §11 参照。RoadEdge.signs の各エントリに
	///   ポール・看板それぞれの Mat4x4 変換を生成する。メッシュはキャッシュ済み OBJ を利用。
	Array<SignDraw> buildEdgeSignMeshes(const RoadNetwork& network, int edgeId,
	                                    const World& world) const;

	/// @brief 1路線分の路線番号・道路名標識の描画情報を生成する
	/// @details 路線のアンカーを両方向に配置し、テクスチャは実際の描画時に要求する。
	Array<SignDraw> buildRouteSignDraws(const RoadRoute& route, const RoadNetwork& network,
	                                    const World& world) const;

	/// @brief ポール+看板の Mat4x4 変換を計算する共通ヘルパー
	/// @details ポール OBJ は実寸で設計されている前提（スケールしない）。
	///   看板位置は (offsetX, offsetY, offsetZ) のポール基底からの相対 3D オフセット。
	/// @param arcLen        Bezier 上の弧長位置
	/// @param lateralOffset 道路中心からの横方向オフセット [m]（A→B 右向きが正）
	/// @param boardFacesTan true なら看板正面が +tangent 方向、false なら -tangent 方向
	/// @param boardOffsetX/Y/Z  ポール基底からの看板中心オフセット [m]（local X=横, Y=上, Z=長手方向）
	static bool computeSignTransforms(const CubicBezier& bezier, const World& world,
	                                  float arcLen, float lateralOffset,
	                                  bool boardFacesTan,
	                                  float boardOffsetX, float boardOffsetY, float boardOffsetZ,
	                                  const RoadEdge& edge,
	                                  Mat4x4& outPole, Mat4x4& outBoard,
	                                  Vec3& outPoleTop);

	/// @brief 看板メッシュを取得（未ロードなら遅延生成）
	const Mesh* getSignBoardMesh(RoadSignType type);

	/// @brief SignDraw 配列を統一的に描画する（ポール + 看板）
	void drawSigns(const Array<SignDraw>& draws);

	/// @brief 通常描画と選択表示で共用する案内標識1基の位置・形状。
	Optional<GuideSignDraw> buildGuideSignDraw(const GuideSignPlacement& sign,
		const RoadNetwork& network, const World& world) const;
	bool ensureGuidePoleMesh();

	/// @brief 案内標識の描画情報を 1 エッジ分構築する
	Array<GuideSignDraw> buildEdgeGuideSignDraws(const RoadNetwork& network, int edgeId,
	                                             const World& world) const;

	/// @brief 案内標識を描画する（ポール + 板）
	void drawGuideSigns(const Array<GuideSignDraw>& draws);

	// ---- ヘルパー ----

	/// @brief 部品の描画属性（色・高さオフセット・テクスチャ）
	struct PartVisual { ColorF color; float heightOff; const Texture* tex; };

	/// @brief RoadPart から描画属性を解決する（defId があればレジストリ参照、なければフォールバック）
	PartVisual getPartVisual(const RoadPart& part) const;

	static float edgeMargin(const RoadEdge& edge, int nodeId);

	/// @brief エッジのキャッシュ4種を一括消去する
	void eraseEdgeCaches(int edgeId);

	/// @brief ノードのキャップキャッシュ2種を一括消去する
	void eraseNodeCaches(int nodeId);

	// ---- 信号アタッチメントジオメトリキャッシュ ----

	/// @brief 信号アタッチメントの静的ジオメトリ（変換行列）キャッシュ
	struct SignalAttachGeomCache
	{
		Mat4x4 baseMat = Mat4x4::Identity();
		bool   valid   = false;  ///< false なら描画スキップ（edge/bez が無効）
	};
	/// @brief ノード ID → アタッチメント順の変換行列キャッシュ（道路変更時に無効化）
	HashTable<int, Array<SignalAttachGeomCache>> m_signalAttachGeomCache;

	/// @brief 1 交差点の信号アタッチメント変換行列キャッシュを構築する
	/// @details attachment 数と一致していれば何もしない。道路変更で無効化されると再構築される。
	void ensureSignalAttachGeomCache(const RoadNode& node, const RoadNetwork& network,
	                                 const World& world, bool elevated,
	                                 Array<SignalAttachGeomCache>& cacheArr) const;

	// ---- 信号描画ヘルパー ----

	/// @brief 1交差点分の進入エッジ別・旋回別信号状態サマリー
	struct EdgeSignalSummary
	{
		bool hasStraight = false, straightGreen = false;
		bool hasLeft     = false, leftGreen     = false;
		bool hasRight    = false, rightGreen    = false;
	};

	/// @brief 交差点の LaneConnection を進入エッジ別 × 旋回別に集計する
	/// @param node          対象ノード
	/// @param simGraph      旋回分類用 SimGraph
	/// @param tl            交通信号（nullptr なら全方向青扱い）
	/// @return edgeId → EdgeSignalSummary のテーブル
	static HashTable<int, EdgeSignalSummary> buildEdgeSignalSummaries(
		const RoadNode& node,
		const SimGraph& simGraph,
		const TrafficLight* tl);

	/// @brief 交差点ごとの EdgeSignalSummary キャッシュ（フェーズ変化時のみ再構築）
	struct SignalSummaryCache
	{
		HashTable<int, EdgeSignalSummary> summaries;
		int lastPhaseIdx = -2;  ///< -2 = 未初期化（強制再構築）
	};

	/// @brief 信号メッシュキャッシュ（メッシュ名 → Mesh）
	struct SignalMeshCache
	{
		HashTable<String, Mesh> meshes;
	};

	/// @brief ノード ID → 信号サマリーキャッシュ
	HashTable<int, SignalSummaryCache> m_signalSummaryCache;

	/// @brief 信号定義 ID → メッシュキャッシュ
	HashTable<String, SignalMeshCache> m_signalMeshCache;

	/// @brief 信号定義のメッシュを取得（キャッシュ付き）
	const Mesh* getSignalMesh(const String& defId, const String& meshName, int lod = 0);

	// ---- Construction meshes are rebuilt only at 5% stage boundaries. ----
	struct ConstructionCache
	{
		int key = -1;
		Array<PartMeshEntry> surfaces;
		Array<LaneLineBatch> details;
		Array<std::pair<int,Mat4x4>> machines;
	};
	GameTime m_constructionNow = 0;
	HashTable<int, ConstructionCache> m_constructionCache;
	PixelShader m_constructionEarthPS, m_constructionAggregatePS;
	PixelShader m_asphaltPS, m_pavementPS, m_paintPS;
	Texture m_asphaltNormal;
	void drawSurface(const PartMeshEntry& entry, const Mesh& mesh) const;
	/// @brief 近景と結合後の路面標示を同じ塗膜で描く。
	void drawMarking(const Mesh& mesh, const ColorF& color) const;
	Texture m_constructionSoilNormal, m_constructionGravelNormal;
	Texture m_constructionSoil, m_constructionGravel, m_constructionConcrete;
	std::array<Model,4> m_constructionModels;
	std::array<Model,4> m_constructionLodModels;
	void drawConstruction(const RoadEdge& edge, const RoadNetwork& network, const World& world, bool close);

	// ---- メンバ ----

	ArrowMarkingRegistry                      m_arrowMarkingRegistry;
	SignalRegistry                            m_signalRegistry;
	RoadPartRegistry                          m_partRegistry;
	IdTable<Array<PartMeshEntry>>      m_partMeshCache;      ///< エッジ ID → 部品メッシュ配列（詳細 + LOD）
	IdTable<Array<PartLodBatch>>       m_partLodBatchCache;  ///< エッジ ID → 遠距離用 combined LOD バッチ
	IdTable<Array<LaneLineBatch>, int64>    m_markingCacheByNode; ///< (node ID, LOD) → 統合道路標示
	IdTable<Array<LaneLineBatch>>      m_markingCacheByEdge; ///< エッジ ID → 統合道路標示
	IdTable<Array<LaneLineBatch>>      m_streetFurnitureCache;
	uint64 m_geometryRevision = 0;
	HashTable<int64,uint64> m_dirtyTerrainObserved;
	VertexShader m_cableVS;
	PixelShader m_cablePS;
	struct CableView { Float4 viewport{ 1, 1, 1, 1 }; };
	ConstantBuffer<CableView> m_cableView;
	/// @brief 送電線の描画単位。遠い区画は描かない。
	struct PowerLineTile { Vec2 center; Mesh steel, insulator, concrete, cable; };
	Array<PowerLines::Line> m_powerLines;
	Array<PowerLineTile> m_powerLineTiles;
	bool m_powerLinesDirty = false;
	void buildPowerLineTiles();
	void drawPowerLines(Vec3 cameraPos);
	IdTable<EdgeMargins>               m_marginCache;
	IdTable<Array<PartMeshEntry>>              m_nodeCapCache;        ///< ノード ID → 部品メッシュ配列（Open/Existing エッジのみ）
	HashTable<int, Array<std::pair<Vec3, Vec3>>>      m_nodeCapWireCache;    ///< ノード ID → ワイヤーフレーム輪郭線分配列（B パス用）
	IdTable<EdgeBounds>                m_boundsCache;
	IdTable<Array<PartLodBatch>>       m_pierMeshCache;   ///< エッジ ID → 橋の材料別メッシュ
	BridgeLayout::Index m_bridgeLayout;
	size_t m_bridgeObjectCount = 0;
	int m_bridgeNextEdge = 0;
	void synchronizeBridgeLayout(const RoadNetwork& network, const World& world);
	IdTable<Array<FacilityMesh>>      m_facilityMeshCache; ///< エッジ ID → 料金所・点滅灯メッシュ
	IdTable<Array<SignDraw>>           m_signCache;          ///< エッジ ID → 道路標識変換情報
	HashSet<int>                              m_visibleEdges;     ///< 直近 render() の可視エッジ集合
	std::function<String(Vec2)> m_municipalityLookup;
	HashTable<String, RenderTexture> m_signTextures;
	struct SignTextureContent
	{
		RoadSignType type;
		int auxNumber;
		String label;
	};
	HashTable<String, SignTextureContent> m_pendingSignTextures;
	HashTable<int, Array<SignDraw>>           m_routeSignCache;    ///< route ID → 路線番号・道路名標識描画情報
	HashTable<uint64, RenderTexture>          m_guideSignTexCache;    ///< パネル内容ハッシュ → 合成テクスチャ（ランタイムのみ、セッション毎に再生成）
	bool                                      m_guideSignTexAllReady = false; ///< 全案内標識テクスチャ準備済みフラグ（true なら毎フレームのループをスキップ）
	IdTable<Array<GuideSignDraw>>      m_guideSignCache;    ///< エッジ ID → 案内標識描画情報
	std::array<Optional<Mesh>, 2> m_signPoleLods, m_guidePoleLods;
	Optional<Mesh>                            m_signPoleMesh;       ///< RoadSign 共通ポール（OBJ ロード、実寸）
	Optional<Mesh>                            m_guidePoleMesh;     ///< 案内標識用ポール（2 本柱フレーム、OBJ ロード）
	HashTable<String, Mesh>                   m_signBoardBacks;
	HashTable<String, Mesh>                   m_signBoardMeshes;   ///< 看板メッシュ（形状 OBJ パス別・遅延生成、カテゴリ内の同形状は共有）
};

namespace RoadRenderDetail
{
	/// @brief 路盤への投影・隣接路との重複除去を済ませた描画直前の標示。GPU に渡す前に形状を検証できる。
	using PaintMeshes = Array<RoadRenderer::LaneLineMeshData>;
	[[nodiscard]] PaintMeshes laneLineMeshes(const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& bezier,
		const World& world, float marginA, float marginB, const Array<RoadMarkingPlacement>& placements);
	[[nodiscard]] PaintMeshes crosswalkMeshes(const RoadNetwork& network, const Array<RoadMarkingPlacement>& placements, const World& world);
	[[nodiscard]] PaintMeshes stopLineMeshes(const RoadNetwork& network, const Array<RoadMarkingPlacement>& placements, const World& world);
	[[nodiscard]] PaintMeshes arrowMeshes(const RoadNetwork& network, const Array<RoadMarkingPlacement>& placements,
		const World& world, const ArrowMarkingRegistry& registry);
}
