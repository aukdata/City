#pragma once
#include "MapGenerator.hpp"
#include "AgriculturalLayout.hpp"
#include "GenerationOptions.hpp"
#include "StreetBlocks.hpp"
#include "ParcelRoadIndex.hpp"

class StationAccess;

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
	/// @brief 道路から直接進入できる商業地に平面駐車場を配置し、駐車場数を返す。
	/// @param occupied 交通施設・建物・通路の空間索引。配置した駐車場も登録する。
	int placeOpenParking(ParcelRoadIndex& occupied, const StationAccess& access);
	Array<AgriculturalLayout::Frame> agriculturalFrames() const;
	World& m_world;
	RoadNetwork& m_network;
	const TrainNetwork& m_trainNetwork;
	const Array<MapGenerator::Settlement>& m_districts;
	uint64 m_seed;
	GenerationOptions m_options;
};
