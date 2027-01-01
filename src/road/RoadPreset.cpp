#include "RoadPreset.hpp"
#include "RoadNetwork.hpp"
#include "TransportCrossSection.hpp"

// =============================================================================
// JSON シリアライズ ヘルパー（内部使用）
// =============================================================================

namespace RoadSectionJson
{
	// プリセット保存では parts / lanes を JSON へ個別展開し、道路テンプレートを丸ごと復元可能にする。
	JSON partToJson(const RoadPart& part)
	{
		JSON j;
		j[U"defId"] = part.defId;
		j[U"offsetA_L"] = part.offsetA_L;
		j[U"offsetA_R"] = part.offsetA_R;
		j[U"offsetB_L"] = part.offsetB_L;
		j[U"offsetB_R"] = part.offsetB_R;
		j[U"build"] = static_cast<uint8>(part.build);
		j[U"type"] = static_cast<uint8>(part.type);
		j[U"placement"] = static_cast<uint8>(part.placement);
		j[U"envelopeRole"] = static_cast<uint8>(part.envelopeRole);
		j[U"repeatSpacing"] = part.repeatSpacing;
		j[U"repeatJitter"] = part.repeatJitter;
		j[U"useDefinitionRepeatSpacing"] = part.useDefinitionRepeatSpacing;
		j[U"useDefinitionRepeatJitter"] = part.useDefinitionRepeatJitter;
		return j;
	}

	RoadPart partFromJson(const JSON& j)
	{
		RoadPart part;
		part.defId = j[U"defId"].getString();
		part.offsetA_L = j[U"offsetA_L"].get<float>();
		part.offsetA_R = j[U"offsetA_R"].get<float>();
		part.offsetB_L = j[U"offsetB_L"].get<float>();
		part.offsetB_R = j[U"offsetB_R"].get<float>();
		part.build = static_cast<BuildState>(j[U"build"].get<uint8>());
		part.type = static_cast<RoadPartType>(j[U"type"].get<uint8>());
		if (j.hasElement(U"placement"))
		{
			part.placement = static_cast<RoadPartPlacement>(j[U"placement"].get<uint8>());
		}
		if (j.hasElement(U"envelopeRole"))
		{
			part.envelopeRole = static_cast<RoadPartEnvelopeRole>(j[U"envelopeRole"].get<uint8>());
		}
		if (j.hasElement(U"repeatSpacing"))
		{
			part.repeatSpacing = j[U"repeatSpacing"].get<float>();
			part.useDefinitionRepeatSpacing = false;
		}
		if (j.hasElement(U"repeatJitter"))
		{
			part.repeatJitter = j[U"repeatJitter"].get<float>();
			part.useDefinitionRepeatJitter = false;
		}
		if (j.hasElement(U"useDefinitionRepeatSpacing"))
		{
			part.useDefinitionRepeatSpacing = j[U"useDefinitionRepeatSpacing"].get<bool>();
		}
		if (j.hasElement(U"useDefinitionRepeatJitter"))
		{
			part.useDefinitionRepeatJitter = j[U"useDefinitionRepeatJitter"].get<bool>();
		}
		return part;
	}
	JSON laneToJson(const Lane& lane)
	{
		JSON j;
		j[U"offsetA_L"]          = lane.offsetA_L;
		j[U"offsetA_R"]          = lane.offsetA_R;
		j[U"offsetB_L"]          = lane.offsetB_L;
		j[U"offsetB_R"]          = lane.offsetB_R;
		j[U"dir"]                = static_cast<uint8>(lane.dir);
		j[U"op"]                 = static_cast<uint8>(lane.op);
		j[U"canChangeLaneLeft"]  = lane.canChangeLaneLeft;
		j[U"canChangeLaneRight"] = lane.canChangeLaneRight;
		j[U"lineLeft"]           = static_cast<uint8>(lane.lineLeft);
		j[U"lineRight"]          = static_cast<uint8>(lane.lineRight);
		j[U"nominalWidth"]       = lane.nominalWidth;
		j[U"type"]               = static_cast<uint8>(lane.type);
		j[U"bidirectional"] = lane.bidirectional;
		if (lane.type == LaneType::Rail)
		{
			j[U"sleeper"] = static_cast<uint8>(lane.sleeper);
			j[U"railCondition"] = static_cast<uint8>(lane.railCondition);
		}
		return j;
	}

	Lane laneFromJson(const JSON& j)
	{
		Lane lane;
		lane.offsetA_L          = j[U"offsetA_L"].get<float>();
		lane.offsetA_R          = j[U"offsetA_R"].get<float>();
		lane.offsetB_L          = j[U"offsetB_L"].get<float>();
		lane.offsetB_R          = j[U"offsetB_R"].get<float>();
		lane.dir                = static_cast<LaneDir>(j[U"dir"].get<uint8>());
		lane.op                 = static_cast<OpState>(j[U"op"].get<uint8>());
		lane.canChangeLaneLeft  = j[U"canChangeLaneLeft"].get<bool>();
		lane.canChangeLaneRight = j[U"canChangeLaneRight"].get<bool>();
		lane.lineLeft           = static_cast<LineType>(j[U"lineLeft"].get<uint8>());
		lane.lineRight          = static_cast<LineType>(j[U"lineRight"].get<uint8>());
		lane.nominalWidth       = j[U"nominalWidth"].get<float>();
		lane.type               = static_cast<LaneType>(j[U"type"].get<uint8>());
		lane.bidirectional = j.contains(U"bidirectional") && j[U"bidirectional"].getOr<bool>(false);
		if (lane.type == LaneType::Rail)
		{
			if (j.contains(U"sleeper") && j[U"sleeper"].getOr<int>(0) == static_cast<int>(SleeperMaterial::Timber))
			{
				lane.sleeper = SleeperMaterial::Timber;
			}
			const int condition = j.contains(U"railCondition") ? j[U"railCondition"].getOr<int>(0) : 0;
			if (InRange(condition, 0, static_cast<int>(RailCondition::Weathered)))
			{
				lane.railCondition = static_cast<RailCondition>(condition);
			}
		}
		return lane;
	}

	static StringView roadTypeName(RoadType rt)
	{
		switch (rt)
		{
		case RoadType::LocalRoad:  return U"市道";
		case RoadType::Arterial:   return U"幹線";
		case RoadType::Expressway: return U"高速";
		case RoadType::Highway:    return U"有料";
		}
		return U"道路";
	}
}

using namespace RoadSectionJson;

// =============================================================================
// RoadTemplatePreset
// =============================================================================

RoadTemplatePreset RoadTemplatePreset::fromEdge(const RoadEdge& edge, const String& name)
{
	// 現在のエッジ断面を、そのまま再利用できる描画プリセットへ写し取る。
	RoadTemplatePreset preset;
	preset.name       = name;
	preset.roadType   = edge.roadType;
	preset.speedLimit = edge.speedLimit;
	preset.parts      = edge.parts;
	preset.lanes      = edge.lanes;
	for (auto& lane : preset.lanes) { lane.reservedBy = -1; }
	return preset;
}

void RoadTemplatePreset::applyTo(RoadEdge& dst) const
{
	// id / ノード / 制御点 / 弧長 / planId / cutoff は変更しない
	dst.roadType   = roadType;
	dst.speedLimit = speedLimit;
	dst.parts      = parts;
	dst.lanes      = lanes;
}

String RoadTemplatePreset::autoName(const RoadEdge& edge)
{
	return U"{} {}車線 {}km/h"_fmt(
		roadTypeName(edge.roadType),
		edge.lanes.size(),
		static_cast<int>(edge.speedLimit));
}

// =============================================================================
// RoadPresetStore
// =============================================================================

void RoadPresetStore::load()
{
	// ユーザ保存済みプリセットを JSON から復元し、parts / lanes も含めてお気に入り一覧へ戻す。
	constexpr StringView kPath = U"user_data/draw_presets.json";
	if (!FileSystem::Exists(kPath))
	{
		return;
	}

	const JSON json = JSON::Load(kPath);
	if (!json)
	{
		Logger.writeln(U"[RoadPreset] JSON::Load failed: {}"_fmt(kPath));
		return;
	}

	m_favorites.clear();
	if (json.hasElement(U"favorites"))
	{
		for (const auto& [idx, entry] : json[U"favorites"])
		{
			(void)idx;
			RoadTemplatePreset preset;
			preset.name       = entry[U"name"].getString();
			preset.roadType   = static_cast<RoadType>(entry[U"roadType"].get<uint8>());
			preset.speedLimit = entry[U"speedLimit"].get<float>();

			if (entry.hasElement(U"parts"))
			{
				for (const auto& [pi, pj] : entry[U"parts"])
				{
					(void)pi;
					preset.parts << partFromJson(pj);
				}
			}
			if (entry.hasElement(U"lanes"))
			{
				for (const auto& [li, lj] : entry[U"lanes"])
				{
					(void)li;
					preset.lanes << laneFromJson(lj);
				}
			}
			m_favorites << preset;
		}
	}
}

bool RoadPresetStore::save() const
{
	// お気に入りプリセット全体を 1 ファイルへシリアライズし、敷設 UI から次回再利用できるようにする。
	constexpr StringView kPath = U"user_data/draw_presets.json";
	FileSystem::CreateDirectories(U"user_data/");

	JSON json;
	json[U"version"] = 1;

	JSON favArray;
	for (const auto& preset : m_favorites)
	{
		JSON entry;
		entry[U"name"]       = preset.name;
		entry[U"roadType"]   = static_cast<uint8>(preset.roadType);
		entry[U"speedLimit"] = preset.speedLimit;

		JSON partsArray;
		for (const auto& part : preset.parts)
		{
			partsArray.push_back(partToJson(part));
		}
		entry[U"parts"] = partsArray;

		JSON lanesArray;
		for (const auto& lane : preset.lanes)
		{
			lanesArray.push_back(laneToJson(lane));
		}
		entry[U"lanes"] = lanesArray;
		favArray.push_back(entry);
	}
	json[U"favorites"] = favArray;

	if (!json.save(kPath))
	{
		Logger.writeln(U"[RoadPreset] Failed to save: {}"_fmt(kPath));
		return false;
	}
	return true;
}

void RoadPresetStore::addFavorite(RoadTemplatePreset preset)
{
	// 名前重複時に "(2)", "(3)" ... を付加する
	const String baseName = preset.name;
	int suffix = 2;
	while (true)
	{
		const bool duplicate = m_favorites.any([&](const RoadTemplatePreset& p) {
			return p.name == preset.name;
		});
		if (!duplicate) { break; }
		preset.name = U"{} ({})"_fmt(baseName, suffix);
		++suffix;
	}
	m_favorites << preset;
}

void RoadPresetStore::removeFavoriteAt(size_t index)
{
	if (index < m_favorites.size())
	{
		m_favorites.erase(m_favorites.begin() + index);
	}
}

Array<RoadTemplatePreset> RoadPresetStore::buildDefaults()
{
	// デフォルトプリセットは RoadNetwork の既定断面生成を流用し、ハードコードを最小限に保つ。
	// ラムダで一時 RoadEdge を構築し fromEdge で変換する
	const auto makePreset = [](RoadType rt, int numLanes, float speed)
	{
		RoadEdge edge;
		edge.roadType   = rt;
		edge.speedLimit = speed;
		edge.lanes      = RoadNetwork::buildDefaultLanes(numLanes, rt);
		RoadNetwork::buildDefaultParts(edge);
		return RoadTemplatePreset::fromEdge(edge, RoadTemplatePreset::autoName(edge));
	};

	Array<RoadTemplatePreset> result{
		makePreset(RoadType::LocalRoad,  2, 60.0f),
		makePreset(RoadType::LocalRoad,  4, 60.0f),
		makePreset(RoadType::Arterial,   4, 80.0f),
		makePreset(RoadType::Expressway, 4, 100.0f),
	};
	for (int variant=0;variant<3;++variant)
	{
		RoadEdge edge; TransportCrossSection::railway(edge,true,variant==1,variant==2);
		edge.speedLimit = variant==2 ? 40.0f : 80.0f;
		const String name = variant==0 ? U"複線・バラスト" : variant==1 ? U"複線・スラブ" : U"軌道併設道路";
		result << RoadTemplatePreset::fromEdge(edge,name);
	}
	return result;
}
