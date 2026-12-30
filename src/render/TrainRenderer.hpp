#pragma once
#include "../railway/TrainManager.hpp"
#include "RailFacilities.hpp"
#include "ModelLod.hpp"
#include "MeshLod.hpp"
#include "../railway/TrainNetwork.hpp"
#include "../world/World.hpp"
#include "../gen/ParcelRoadIndex.hpp"

/// @brief 鉄道（線路・列車）の描画クラス
class TrainRenderer
{
public:
	// 線路の静的描画と列車の動的描画を分け、線路側だけ個別キャッシュできる構成にする。
	/// @brief 線路を描画する
	/// @brief Prepare both track tiers, facilities and rolling-stock assets during loading.
	void preloadGeometry(const TrainNetwork& network,const World& world);
	/// @brief 車両の模型とその画像を読み込む。街の内容に依存しない。
	void preloadModels();
	void renderTracks(const TrainNetwork& network,const World& world,Vec3 eye,const RoadNetwork& roads);

	/// @brief 駅前広場・改札・ホームの灯具を照明用に集める。
	void appendLamps(Array<Float4>& lamps) const;
	/// @brief 駅の舗装と樹木の材質。
	void setStationShaders(const PixelShader& foliage,const PixelShader& pavement)
	{
		m_foliageShader=foliage;
		m_pavementShader=pavement;
	}
	/// @brief 高架の床版・駅舎・上屋と植栽を街区と同じ影地図に描く。
	void renderShadowCasters(const TrainNetwork& network,const World& world,Vec3 focus,double radius);
	[[nodiscard]] uint64 geometryRevision() const { return m_geometryRevision; }

	/// @brief 列車を描画する
	void renderTrains(const Array<Train>& trains, const TrainNetwork& network, Optional<Vec3> eye = none,
		const std::function<bool(Vec3)>& visible = {});
	/// @brief 前フレームで見えた駅名・車庫名を3D描画前に合成する。
	void prepareFacilityTextures();
	/// @brief 選択中の編成を通常描画と同じ姿勢・LODでマスクへ描く。
	void drawTrainSilhouette(const Train& train, const TrainNetwork& network, Vec3 eye, const ColorF& color,
		const std::function<bool(Vec3)>& visible = {});

	/// @brief 通常表示と地下断面が同じレール形状を使う。
	static MeshData trackGeometry(const TrackEdge& edge, const CubicBezier& curve, bool distant = false);

	/// @brief エッジの線路メッシュキャッシュを無効化する（線路変更時に呼ぶ）
	void invalidateTrackCache(int edgeId);

	/// @brief 道路形状の変更時に橋脚の干渉判定と床版キャッシュを更新する。
	void invalidateRoadClearance() { clearTrackCache(); }
	/// @brief 共通道路網の断面・形状編集で軌道と施設を再構築する。
	void clearTrackCache()
	{
		++m_geometryRevision;
		m_trackMeshCache.clear(); m_distantTracks.clear(); m_catenaries.clear(); m_stations.clear(); m_depots.clear();
		m_facilityEdgeCount = std::numeric_limits<size_t>::max();
	}

private:
	/// @brief エッジの線路メッシュを構築する
	static Mesh buildTrackMesh(const TrainNetwork& network,const TrackEdge& edge, const CubicBezier& bez, bool distant = false);

	struct FacilityDraw
	{
		std::array<Mesh,RailFacilities::Count> parts, distant;
		Array<std::pair<Mesh,String>> signs;
		Array<TreeInstance> trees;
		Array<Float4> lamps;
	};
	FacilityDraw buildFacility(const RailFacilities::Geometry& geometry);
	void drawFacility(const FacilityDraw& draw,Vec3 eye,double distanceSq,bool shadow);
	void drawInfrastructure(const TrainNetwork& network,const World& world,Vec3 eye,double shadowRadius);
	uint64 m_geometryRevision = 0;
	PixelShader m_foliageShader,m_pavementShader,m_stationAsphalt,m_trackSurface,m_illuminated,m_interior,m_showcase;
	TreeInstanceRenderer m_stationTrees;
	size_t m_facilityEdgeCount = 0;
	HashTable<int,FacilityDraw> m_stations;
	HashTable<int,FacilityDraw> m_depots;
	HashTable<String,RenderTexture> m_facilityTextures;
	HashSet<String> m_pendingFacilityNames;
	Model& ensureModel(const String& stem, int level);
	HashTable<String, ModelLod> m_models;
	Array<Train> m_parkedTrains;
	HashTable<int, Mesh> m_distantTracks;
	HashTable<int, Mesh> m_catenaries; ///< 電化線を近くで見るときだけ組み立てる架線と支持柱。
	HashTable<int, Mesh> m_trackMeshCache;  ///< エッジ ID → 線路メッシュ
};
