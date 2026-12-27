#pragma once
#include <Siv3D.hpp>
#include "../zone/Building.hpp"
#include "StreetProfile.hpp"

namespace UrbanMorphology
{
	struct Plan;
	struct Site;
	struct LandUse;
} // namespace UrbanMorphology

/// @brief 成立起源と分離した現代の都市骨格。同じ計画を街路・用途・駅で共有する。
namespace UrbanStructure
{
	enum class Type : uint8
	{
		None,
		Metropolitan,
		HistoricGrid,
		TransitCorridor,
		CoastalHubs,
		PlannedGrid,
		ConstrainedLinear,
		RegionalHub
	};
	enum class CenterRole : uint8
	{
		Business,
		Shopping,
		Waterfront
	};
	struct Center
	{
		Vec2 position;
		double radius = 0;
		CenterRole role = CenterRole::Business;
		bool rail = false;
		double strength = 1; ///< 1が市の中心。小さい核は駅前商店街や生活拠点で、高層化も再開発もしない。
	};
	/// @brief 市の中心（駅前・中心商店街）として扱う核か。
	inline bool isPrimary(const Center& center) { return center.strength >= .75; }
	struct Profile
	{
		String name;
#define URBAN_FIELD(type, name, minimum, maximum) type name{};
#include "UrbanStructureFields.def"
#undef URBAN_FIELD
		Array<Center> centers; ///< 設定では半幅を1とする座標、Plan内では地区座標[m]。
		Array<RectF> greenAreas;
	};
	Array<Profile> load(FilePathView path);
	const Profile& profile(Type type);
	StringView id(Type type);
	Type fromId(StringView value);
	Type choose(const UrbanMorphology::Site& site, uint64 salt);
	void apply(UrbanMorphology::Plan& plan, Type type);
	/// @brief 地形による縮小後も、駅を道路交差点の直上へ戻さない。
	void alignCenters(UrbanMorphology::Plan& plan);
	/// @brief 核を動かさず、街路計画と同じ集散道路から商業軸を再構成する。
	void rebuildCommercialStreets(UrbanMorphology::Plan& plan);
	double intensity(const UrbanMorphology::Plan& plan, Vec2 point);
	UrbanMorphology::LandUse sample(const UrbanMorphology::Plan& plan, Vec2 point);
	Array<float> streetCoordinates(const UrbanMorphology::Plan& plan, bool crossAxis);
	GeneratedStreet::Role streetRole(const UrbanMorphology::Plan& plan, const Array<float>& x, const Array<float>& z,
		int colA, int rowA, int colB, int rowB);
	bool allowStreet(const UrbanMorphology::Plan& plan, const Array<float>& x, const Array<float>& z, int colA,
		int rowA, int colB, int rowB);
	/// @brief 街路の交差点を格子からずらす量[m]。旧市街は細かく曲がり、駅前と幹線は真っすぐ、郊外の住宅地は大きく緩く曲がる。
	Vec2 streetBend(const UrbanMorphology::Plan& plan, Vec2 local);
	void adaptBuilding(Building& building, const UrbanMorphology::Plan& plan, Vec2 local, uint32 roll);
	Array<Vec2> stationPositions(const UrbanMorphology::Plan& plan);
	/// @brief 保存時は生成結果を保持し、再読込時に乱数や最新設定で配置を変えない。
	JSON saveLayout(const UrbanMorphology::Plan& plan);
	void restoreLayout(UrbanMorphology::Plan& plan, const JSON& state);
} // namespace UrbanStructure
