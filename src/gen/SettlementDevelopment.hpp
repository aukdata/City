#pragma once
#include "MapGenerator.hpp"
#include "AgriculturalLayout.hpp"
#include "GenerationOptions.hpp"
#include "StreetBlocks.hpp"
#include "ParcelRoadIndex.hpp"

/// @brief 集落の土地利用・建物・敷地を生成する。画面や描画資産を所有しない。
class SettlementDevelopment
{
public:
	struct Validation
	{
		bool passed;
		String summary;
		JSON unfilledBlocks{}; ///< Geometry and candidate failures for unresolved developable street faces.
		JSON landscapedPockets{}; ///< Explicit small public ground, separate from housing occupancy.
	};

	SettlementDevelopment(World& world, RoadNetwork& network, const TrainNetwork& trains,
		const Array<MapGenerator::Settlement>& districts, uint64 seed, GenerationOptions options = {})
		: m_world{world}, m_network{network}, m_trainNetwork{trains}, m_districts{districts}, m_seed{seed},
		  m_options{options}
	{
	}

	void applyZonesGlobal();
	/// @brief 建物、敷地、接道方向の順に生成し、街の制約を検証する。
	Validation placeInitialBuildings(bool preserveLandPatches = false);
	void generateLandPatches(bool preserveExisting = false);
	void refreshBuildingAnglesFromEdges();
	Validation validateGeneratedCityConstraints() const;

private:
	/// @brief 中心街の街区の奥に残った広い空き地を、平面駐車場にする。
	/// @param occupied 道路・線路・駅前広場の範囲
	/// @return 置いた組の数
	int placeOpenParking(const Array<StreetBlocks::Block>& blocks, const ParcelRoadIndex& occupied);
	Array<AgriculturalLayout::Frame> agriculturalFrames() const;
	World& m_world;
	RoadNetwork& m_network;
	const TrainNetwork& m_trainNetwork;
	const Array<MapGenerator::Settlement>& m_districts;
	uint64 m_seed;
	GenerationOptions m_options;
};
