#include "GenerationSettings.hpp"
#include "SettlementDevelopment.hpp"
#include "SiteEntrance.hpp"
#include <atomic>
#include <shared_mutex>
#include <map>
#include "AgriculturalLayout.hpp"
#include "UrbanFacilities.hpp"
#include "StreetBlocks.hpp"
#include "UrbanPocketGreen.hpp"
#include "ParcelGeometry.hpp"
#include "FrontSetback.hpp"
#include "StationAccess.hpp"
#include "UrbanParcel.hpp"
#include "ParcelRoadIndex.hpp"
#include "../road/RoadGeometry.hpp"
#include "../road/RoadPlanDraft.hpp"
#include "../world/ZoneGrid.hpp"
#include "../world/ParkingLayout.hpp"
#include "../sim/ParallelJobs.hpp"
#include "../debug/DebugLog.hpp"

using ZoneGrid::zoneCellKey;
using ZoneGrid::worldToZoneCell;
using ZoneGrid::cellCenterXZ;

namespace
{
	uint32 settlementCellHash(uint64 seed, int settlementIndex, int gx, int gz)
	{
		uint64 value = seed ^ (static_cast<uint64>(settlementIndex) * 0x9E3779B97F4A7C15ULL);
		value ^= static_cast<uint64>(gx) * 0xBF58476D1CE4E5B9ULL;
		value ^= static_cast<uint64>(gz) * 0x94D049BB133111EBULL;
		value ^= value >> 30;
		value *= 0xBF58476D1CE4E5B9ULL;
		value ^= value >> 27;
		value *= 0x94D049BB133111EBULL;
		value ^= value >> 31;
		return static_cast<uint32>(value);
	}

	float hash01(uint64 seed, int settlementIndex, int gx, int gz)
	{
		return static_cast<float>(settlementCellHash(seed, settlementIndex, gx, gz) & 0xFFFFu) / 65535.0f;
	}

	Vec2 landUseAxisX(const MapGenerator::Settlement& settlement, uint64 seed, int settlementIndex)
	{
		if (settlement.gridAxisX.lengthSq() > 1e-6f)
		{
			Vec2 axis = settlement.gridAxisX;
			axis.normalize();
			return axis;
		}
		const float angle = static_cast<float>((seed + settlementIndex * 97) % 6283) * 0.001f;
		return Vec2{ Math::Cos(angle), Math::Sin(angle) };
	}

	float localSlope(const Chunk& chunk, Point chunkCoord, float wx, float wz)
	{
		const float sample = GenerationSettings::get().development_slopeSampleRadius;
		const float hx0 = sampleHeightMap(chunk.heightMap, chunkCoord, wx - sample, wz);
		const float hx1 = sampleHeightMap(chunk.heightMap, chunkCoord, wx + sample, wz);
		const float hz0 = sampleHeightMap(chunk.heightMap, chunkCoord, wx, wz - sample);
		const float hz1 = sampleHeightMap(chunk.heightMap, chunkCoord, wx, wz + sample);
		const float dx = (hx1 - hx0) / (sample * 2.0f);
		const float dz = (hz1 - hz0) / (sample * 2.0f);
		return Math::Sqrt(dx * dx + dz * dz);
	}

	Vec2 planLocal(const MapGenerator::Settlement& settlement, const Vec2& position)
	{
		const Vec2 delta=position-settlement.center;
		return {delta.dot(settlement.gridAxisX),delta.dot(settlement.gridAxisZ)};
	}

	ZoneType pickInitialZone([[maybe_unused]] uint64 seed, [[maybe_unused]] int settlementIndex,
		const MapGenerator::Settlement& settlement, const Chunk& chunk, Point chunkCoord,
		[[maybe_unused]] int globalGX, [[maybe_unused]] int globalGZ, float wx, float wz)
	{
		const float height=sampleHeightMap(chunk.heightMap,chunkCoord,wx,wz);
		const float slope=localSlope(chunk,chunkCoord,wx,wz);
		if (height<GenerationSettings::get().development_minimumZonedHeight || slope>GenerationSettings::get().development_maximumZonedSlope) { return ZoneType::Unzoned; }
		const Vec2 local=planLocal(settlement,{wx,wz});
		const auto use=UrbanMorphology::sample(settlement.plan,local);
		switch (use.district)
		{
		case UrbanMorphology::District::Civic: return ZoneType::UrbanControl;
		case UrbanMorphology::District::Industry: return ZoneType::Industrial;
		case UrbanMorphology::District::OldTown:
		case UrbanMorphology::District::Station: return ZoneType::Commercial;
		case UrbanMorphology::District::PlannedHousing: return ZoneType::Residential;
		case UrbanMorphology::District::Housing:
			return settlement.plan.scale==2 || !UrbanMorphology::inCore(settlement.plan,local,22)
				? ZoneType::LowResidential : ZoneType::Residential;
		default:
			return slope<GenerationSettings::get().development_maximumFarmSlope && UrbanMorphology::contains(settlement.plan,local,GenerationSettings::get().development_agriculturalBeltWidth)
				? ZoneType::Agriculture : ZoneType::Unzoned;
		}
	}

	int zonePriority(ZoneType zone)
	{
		switch (zone)
		{
		case ZoneType::Commercial: return 5;
		case ZoneType::Residential: return 4;
		case ZoneType::LowResidential: return 3;
		case ZoneType::Industrial: return 2;
		// 隣町の農業帯が重なっても、緑道や公園、学校の予定地は菜園に変えない。
		case ZoneType::UrbanControl: return 1;
		case ZoneType::Agriculture: return 0;
		default: return -1;
		}
	}
	int nearestSettlementIndex(const Array<MapGenerator::Settlement>& settlements, float wx, float wz)
	{
		int bestIndex = -1;
		float bestScore = 1e30f;
		for (int i = 0; i < static_cast<int>(settlements.size()); ++i)
		{
			const auto& s = settlements[i];
			const float dx = wx - static_cast<float>(s.center.x);
			const float dz = wz - static_cast<float>(s.center.y);
			const float radius = static_cast<float>(Max(1.0,UrbanMorphology::coverageRadius(s.plan)));
			const float score = (dx * dx + dz * dz) / (radius * radius);
			if (score < bestScore)
			{
				bestScore = score;
				bestIndex = i;
			}
		}
		return bestIndex;
	}

	Array<Vec2> makeCellPatchPolygon(Point chunk, int minX, int minY, int width, int height, uint64 salt)
	{
		constexpr float cellSize = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;
		const float x0 = static_cast<float>(chunk.x * ZONE_CELLS + minX) * cellSize;
		const float z0 = static_cast<float>(chunk.y * ZONE_CELLS + minY) * cellSize;
		const float x1 = static_cast<float>(chunk.x * ZONE_CELLS + minX + width) * cellSize;
		const float z1 = static_cast<float>(chunk.y * ZONE_CELLS + minY + height) * cellSize;
		const float w = x1 - x0;
		const float h = z1 - z0;
		const float cornerInset = Min(w, h) * 0.11f;
		const float edgeInset = Min(w, h) * 0.05f;
		auto noise = [&](int shift, float scale)
		{
			return (static_cast<float>((salt >> shift) & 255u) / 255.0f - 0.5f) * scale;
		};
		return Array<Vec2>{
			Vec2{ x0 + cornerInset + noise(0, edgeInset), z0 + noise(8, edgeInset) },
			Vec2{ x0 + w * (0.48f + noise(16, 0.05f)), z0 + edgeInset + noise(24, edgeInset) },
			Vec2{ x1 - cornerInset + noise(32, edgeInset), z0 + noise(40, edgeInset) },
			Vec2{ x1 - edgeInset + noise(6, edgeInset), z0 + h * (0.48f + noise(14, 0.05f)) },
			Vec2{ x1 - cornerInset + noise(22, edgeInset), z1 + noise(30, edgeInset) },
			Vec2{ x0 + w * (0.52f + noise(38, 0.05f)), z1 - edgeInset + noise(46, edgeInset) },
			Vec2{ x0 + cornerInset + noise(4, edgeInset), z1 + noise(12, edgeInset) },
			Vec2{ x0 + edgeInset + noise(20, edgeInset), z0 + h * (0.52f + noise(28, 0.05f)) }
		};
	}
	Array<Vec2> makeOrientedPatchPolygon(Vec2 center, float width, float depth, float angle, uint64 salt)
	{
		const float hx = width * 0.5f;
		const float hz = depth * 0.5f;
		const float cosA = Math::Cos(angle);
		const float sinA = Math::Sin(angle);
		auto noise = [&](int shift, float scale)
		{
			return (static_cast<float>((salt >> shift) & 255u) / 255.0f - 0.5f) * scale;
		};
		auto transform = [&](float x, float z)
		{
			return Vec2{ center.x + x * cosA - z * sinA, center.y + x * sinA + z * cosA };
		};
		return Array<Vec2>{
			transform(-hx * 0.86f + noise(0, hx * 0.10f), -hz * 0.98f + noise(8, hz * 0.08f)),
			transform(noise(16, hx * 0.12f), -hz * 0.90f + noise(24, hz * 0.06f)),
			transform(hx * 0.92f + noise(32, hx * 0.08f), -hz * 0.72f + noise(40, hz * 0.10f)),
			transform(hx * 0.98f + noise(6, hx * 0.06f), noise(14, hz * 0.12f)),
			transform(hx * 0.76f + noise(22, hx * 0.12f), hz * 0.94f + noise(30, hz * 0.08f)),
			transform(noise(38, hx * 0.14f), hz * 0.86f + noise(46, hz * 0.08f)),
			transform(-hx * 0.94f + noise(4, hx * 0.08f), hz * 0.68f + noise(12, hz * 0.12f)),
			transform(-hx * 0.98f + noise(20, hx * 0.06f), noise(28, hz * 0.10f))
		};
	}
	Array<Vec2> makeCoastalBandPolygon(Point chunk, int minX, int shoreY, int width, int depth, int landwardSign, uint64 salt)
	{
		const int clampedDepth = Max(1, depth);
		const int minY = (landwardSign >= 0) ? shoreY : Max(0, shoreY - clampedDepth + 1);
		const int maxY = (landwardSign >= 0) ? Min(ZONE_CELLS, shoreY + clampedDepth) : Min(ZONE_CELLS, shoreY + 1);
		const Array<Vec2> base = makeCellPatchPolygon(chunk, minX, minY, width, Max(1, maxY - minY), salt);
		if (base.size() < 8) return base;
		const float cellSize = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;
		const float wave = cellSize * (0.20f + static_cast<float>((salt >> 11) & 7u) * 0.018f);
		auto jitter = [&](int shift)
		{
			return (static_cast<float>((salt >> shift) & 255u) / 255.0f - 0.5f) * wave;
		};
		Array<Vec2> result = base;
		const float shoreZ = static_cast<float>(chunk.y * ZONE_CELLS + shoreY + ((landwardSign >= 0) ? 0 : 1)) * cellSize;
		result[0].y = shoreZ + jitter(3);
		result[1].y = shoreZ + jitter(17);
		result[2].y = shoreZ + jitter(29);
		return result;
	}
	bool hasWaterNeighbor(const Chunk& chunk, int x, int y)
	{
		for (int dy = -1; dy <= 1; ++dy)
		{
			for (int dx = -1; dx <= 1; ++dx)
			{
				if (dx == 0 && dy == 0) continue;
				const int nx = x + dx;
				const int ny = y + dy;
				if (nx < 0 || ny < 0 || nx >= ZONE_CELLS || ny >= ZONE_CELLS) continue;
				if (chunk.heightMap[ny][nx] < -0.35f) return true;
			}
		}
		return false;
	}
	float infillDensity(MapGenerator::SettlementKind kind, ZoneType zone)
	{
		if (kind == MapGenerator::SettlementKind::RegionalCity)
		{
			if (zone == ZoneType::Commercial) return GenerationSettings::get().development_infill_city_Commercial;
			if (zone == ZoneType::Residential) return GenerationSettings::get().development_infill_city_Residential;
			if (zone == ZoneType::LowResidential) return GenerationSettings::get().development_infill_city_LowResidential;
			if (zone == ZoneType::Industrial) return GenerationSettings::get().development_infill_city_Industrial;
		}
		if (kind == MapGenerator::SettlementKind::LocalTown)
		{
			if (zone == ZoneType::Commercial) return GenerationSettings::get().development_infill_town_Commercial;
			if (zone == ZoneType::Residential) return GenerationSettings::get().development_infill_town_Residential;
			if (zone == ZoneType::LowResidential) return GenerationSettings::get().development_infill_town_LowResidential;
			if (zone == ZoneType::Industrial) return GenerationSettings::get().development_infill_town_Industrial;
		}
		if (zone == ZoneType::Residential) return GenerationSettings::get().development_infill_village_Residential;
		if (zone == ZoneType::LowResidential) return GenerationSettings::get().development_infill_village_LowResidential;
		return 0.0f;
	}
}
// =============================================================================
// ゾーン一括割り当て
// =============================================================================

void SettlementDevelopment::applyZonesGlobal()
{
	const Stopwatch sw{ StartImmediately::Yes };
	constexpr float cellSize = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;

	for (int si = 0; si < static_cast<int>(m_districts.size()); ++si)
	{
		const auto& settlement = m_districts[si];
		const float outerDist=static_cast<float>(UrbanMorphology::coverageRadius(settlement.plan)+GenerationSettings::get().development_zoneCoverageMargin);

		const float scx = static_cast<float>(settlement.center.x);
		const float scz = static_cast<float>(settlement.center.y);
		const int chunkRadius = static_cast<int>(Ceil(outerDist / CHUNK_SIZE)) + 1;
		const int ccx = static_cast<int>(Math::Floor(scx / CHUNK_SIZE));
		const int ccz = static_cast<int>(Math::Floor(scz / CHUNK_SIZE));

		// チャンクごとに自分の用途だけを書き換えるので、チャンク単位で並列に進める。
		const int span = chunkRadius * 2 + 1;
		ParallelJobs::run(span * span, [&](int index)
		{
			const Point cc{ ccx - chunkRadius + index % span, ccz - chunkRadius + index / span };
			Chunk* chunk = m_world.getChunk(cc);
			if (!chunk) { return; }

			const float chunkOriginX = static_cast<float>(cc.x * CHUNK_SIZE);
			const float chunkOriginZ = static_cast<float>(cc.y * CHUNK_SIZE);
			const int gxMin = Max(0, static_cast<int>((scx - outerDist - chunkOriginX) / cellSize));
			const int gxMax = Min(ZONE_CELLS - 1, static_cast<int>((scx + outerDist - chunkOriginX) / cellSize));
			const int gzMin = Max(0, static_cast<int>((scz - outerDist - chunkOriginZ) / cellSize));
			const int gzMax = Min(ZONE_CELLS - 1, static_cast<int>((scz + outerDist - chunkOriginZ) / cellSize));
			if (gxMin > gxMax || gzMin > gzMax) { return; }

			for (int gz = gzMin; gz <= gzMax; ++gz)
			{
				for (int gx = gxMin; gx <= gxMax; ++gx)
				{
					const float wx = chunkOriginX + (gx + 0.5f) * cellSize;
					const float wz = chunkOriginZ + (gz + 0.5f) * cellSize;
					const int globalGX = cc.x * ZONE_CELLS + gx;
					const int globalGZ = cc.y * ZONE_CELLS + gz;
					const ZoneType candidate = pickInitialZone(m_seed, si, settlement,
						*chunk, cc, globalGX, globalGZ, wx, wz);
					if (candidate == ZoneType::Unzoned ||
						(candidate == ZoneType::Agriculture &&
							!m_options.enabled(GenerationOptions::Element::Farms)))
					{
						continue;
					}

					ZoneType& current = chunk->zoneMap[{ gx, gz }];
					if (zonePriority(candidate) >= zonePriority(current))
					{
						current = candidate;
					}
				}
			}
		});
	}

	DebugLog::print(U"[applyZonesGlobal] realistic land-use {:.0f}ms"_fmt(sw.msF()));
}
// =============================================================================
// 初期建物配置
// =============================================================================

namespace
{
	namespace InitialBuilding
	{
		float density(MapGenerator::SettlementKind kind, ZoneType zone)
		{
			if (kind == MapGenerator::SettlementKind::RegionalCity)
			{
				if (zone == ZoneType::Commercial) return GenerationSettings::get().development_initial_city_Commercial;
				if (zone == ZoneType::Residential) return GenerationSettings::get().development_initial_city_Residential;
				if (zone == ZoneType::LowResidential) return GenerationSettings::get().development_initial_city_LowResidential;
				if (zone == ZoneType::Industrial) return GenerationSettings::get().development_initial_city_Industrial;
				if (zone == ZoneType::Agriculture) return GenerationSettings::get().development_initial_city_Agriculture;
			}
			else if (kind == MapGenerator::SettlementKind::LocalTown)
			{
				if (zone == ZoneType::Commercial) return GenerationSettings::get().development_initial_town_Commercial;
				if (zone == ZoneType::Residential) return GenerationSettings::get().development_initial_town_Residential;
				if (zone == ZoneType::LowResidential) return GenerationSettings::get().development_initial_town_LowResidential;
				if (zone == ZoneType::Industrial) return GenerationSettings::get().development_initial_town_Industrial;
				if (zone == ZoneType::Agriculture) return GenerationSettings::get().development_initial_town_Agriculture;
			}
			else
			{
				if (zone == ZoneType::Residential) return GenerationSettings::get().development_initial_village_Residential;
				if (zone == ZoneType::LowResidential) return GenerationSettings::get().development_initial_village_LowResidential;
				if (zone == ZoneType::Agriculture) return GenerationSettings::get().development_initial_village_Agriculture;
			}
			return 0.0f;
		}

		Building spawn(ZoneType zone, MapGenerator::SettlementKind kind, GameTime gameNow, uint32 hash)
		{
			Building building;
			building.builtAt = gameNow;
			const uint32 roll = hash % 100u;
			switch (zone)
			{
			case ZoneType::LowResidential:
				if (roll < GenerationSettings::get().development_choice_LowResidential_5) building.type = BuildingType::ParkBuilding;
				else if (roll < GenerationSettings::get().development_choice_LowResidential_9) building.type = BuildingType::Parking;
				else building.type = (roll < (kind == MapGenerator::SettlementKind::RuralSettlement ? GenerationSettings::get().development_choice_LowResidential_94 : GenerationSettings::get().development_choice_LowResidential_82))
					? BuildingType::Detached : BuildingType::LowApartment;
				break;
			case ZoneType::Residential:
				if (roll < GenerationSettings::get().development_choice_Residential_5) building.type = BuildingType::ParkBuilding;
				else if (roll < GenerationSettings::get().development_choice_Residential_10) building.type = BuildingType::PublicFacility;
				else if (roll < GenerationSettings::get().development_choice_Residential_11) building.type = BuildingType::MidApartment;
				else building.type = (roll < GenerationSettings::get().development_choice_Residential_84) ? BuildingType::Detached : BuildingType::LowApartment;
				break;
			case ZoneType::Commercial:
				if (roll < GenerationSettings::get().development_choice_Commercial_8) building.type = BuildingType::Parking;
				else if (roll < GenerationSettings::get().development_choice_Commercial_13) building.type = BuildingType::PublicFacility;
				else building.type = (roll < GenerationSettings::get().development_choice_Commercial_86) ? BuildingType::Shop : BuildingType::Office;
				break;
			case ZoneType::Industrial:
				if (roll < GenerationSettings::get().development_choice_Industrial_12) building.type = BuildingType::Parking;
				else if (roll < GenerationSettings::get().development_choice_Industrial_18) building.type = BuildingType::PublicFacility;
				else building.type = BuildingType::Factory;
				break;
			case ZoneType::Agriculture:
				building.type = BuildingType::Farmland;
				break;
			default:
				building.type = BuildingType::None;
				break;
			}
			return building;
		}
		double mixedIndustryShare(const UrbanMorphology::Plan& plan, Vec2 local);
		void applySettlementContext(Building& building, const MapGenerator::Settlement& settlement,
			const Vec2& position, uint32 hash)
		{
			const auto use=UrbanMorphology::sample(settlement.plan,planLocal(settlement,position));
			const uint32 roll=(hash/17u)%100u;
			const Vec2 local=planLocal(settlement,position);
			const auto nearStation=[&](Vec2 station)
			{
				return Abs(local.x-station.x)<GenerationSettings::get().development_stationKeepoutX
					&& Abs(local.y-station.y)<GenerationSettings::get().development_stationKeepoutZ;
			};
			const bool reservedStation=settlement.plan.structure==UrbanStructure::Type::None
				? (settlement.plan.station && nearStation(*settlement.plan.station))
				: settlement.plan.centers.any([&](const UrbanStructure::Center& center) { return center.rail && nearStation(center.position); });
			if (reservedStation)
			{
				building.type=BuildingType::None; return;
			}
			switch (use.district)
			{
			case UrbanMorphology::District::Civic: building.type=BuildingType::None; break;
			case UrbanMorphology::District::Industry:
			{
				const bool inEstate=settlement.plan.industrialEstates.any([&](const RectF& estate) { return estate.contains(local); });
				building.type=(settlement.plan.origin==UrbanMorphology::Origin::Industrial && roll<70)
					|| (inEstate && roll<GenerationSettings::get().development_estateWarehousePercent)
					? BuildingType::IndustrialWarehouse
					: (roll<GenerationSettings::get().development_context_Industry_92 ? BuildingType::FactoryHall : BuildingType::Parking); break;
			}
			case UrbanMorphology::District::Station:
				building.type=roll<GenerationSettings::get().development_context_Station_38 ? BuildingType::Office : (roll<GenerationSettings::get().development_context_Station_66 ? BuildingType::MidApartment
					: (roll<GenerationSettings::get().development_context_Station_78 && settlement.plan.scale==0 ? BuildingType::HighApartment : BuildingType::Shop)); break;
			case UrbanMorphology::District::OldTown:
				building.type=roll<GenerationSettings::get().development_context_OldTown_78 ? BuildingType::Shop : (roll<GenerationSettings::get().development_context_OldTown_91 ? BuildingType::MidApartment : BuildingType::LowApartment); break;
			case UrbanMorphology::District::PlannedHousing:
				building.type=roll<GenerationSettings::get().development_context_PlannedHousing_62 ? BuildingType::MidApartment : (roll<GenerationSettings::get().development_context_PlannedHousing_82 ? BuildingType::LowApartment
					: (roll<GenerationSettings::get().development_context_PlannedHousing_96 ? BuildingType::Detached : BuildingType::PublicFacility)); break;
			case UrbanMorphology::District::Housing:
				if (!UrbanMorphology::inCore(settlement.plan,local,22))
				{
					building.type=roll<GenerationSettings::get().development_context_Housing_92 ? BuildingType::Detached : BuildingType::LowApartment;
				}
				else
				{
					building.type=roll<(settlement.plan.scale==2 ? GenerationSettings::get().development_context_Housing_94 : (settlement.plan.scale==1 ? GenerationSettings::get().development_context_Housing_82 : GenerationSettings::get().development_context_Housing_58)) ? BuildingType::Detached
						: (roll<GenerationSettings::get().development_context_Housing_84 ? BuildingType::LowApartment : BuildingType::MidApartment);
				}
				break;
			default: building.type=BuildingType::None; break;
			}
			if (use.district==UrbanMorphology::District::Housing)
			{
				const double dense=UrbanMorphology::downtownIntensity(settlement.plan,local);
				if (dense>0)
				{
					const double detached= Math::Lerp(GenerationSettings::get().development_context_Housing_58,
						GenerationSettings::get().urbanFabric_downtownDetachedPercent,dense);
					const double lowApartment=Math::Lerp(GenerationSettings::get().development_context_Housing_84,
						GenerationSettings::get().urbanFabric_downtownLowApartmentPercent,dense);
					building.type=roll<detached ? BuildingType::Detached : (roll<lowApartment ? BuildingType::LowApartment : BuildingType::MidApartment);
					if (building.type==BuildingType::LowApartment
						&& (hash/97u)%100u < static_cast<uint32>(GenerationSettings::get().urbanFabric_downtownRowHousePercent*dense))
					{
						building.type=BuildingType::UrbanHousePair;
					}
				}
			}
			if (settlement.plan.origin==UrbanMorphology::Origin::Planned)
			{
				// 生活中心には公共施設も混ぜ、住宅と商店だけの団地にしない。
				if (use.district==UrbanMorphology::District::OldTown && roll<GenerationSettings::get().development_choice_Commercial_13) { building.type=BuildingType::PublicFacility; }
				// 住棟の高さを住区内で揃え、外周の戸建てと中心側の集合住宅を混ぜ散らさない。
				if (use.district==UrbanMorphology::District::PlannedHousing) { building.type=roll<GenerationSettings::get().urbanFabric_newTownMidrisePercent ? BuildingType::MidApartment : BuildingType::LowApartment; }
				if (use.district==UrbanMorphology::District::Housing) { building.type=roll<GenerationSettings::get().urbanFabric_newTownDetachedPercent ? BuildingType::Detached : BuildingType::LowApartment; }
			}
			UrbanStructure::adaptBuilding(building,settlement.plan,local,roll);
			// ニュータウンは駅前の事務所・中層住宅から団地、外周の戸建てへ移る。小集落向けの低層化を重ねない。
			const bool plannedDistrict = settlement.plan.origin == UrbanMorphology::Origin::Planned
				&& (use.district == UrbanMorphology::District::PlannedHousing || use.district == UrbanMorphology::District::Housing
					|| use.district == UrbanMorphology::District::Station);
			if (settlement.plan.scale == 1 && !plannedDistrict)
			{
				const bool stationLandmark=use.district==UrbanMorphology::District::Station && (hash&7u)==0;
				if (building.type==BuildingType::MidApartment && !stationLandmark) { building.type=BuildingType::LowApartment; }
				if (building.type==BuildingType::LowApartment && !stationLandmark && (hash/29u)%5u!=0u)
				{
					building.type=use.district==UrbanMorphology::District::OldTown ? BuildingType::Shop : BuildingType::Detached;
				}
				if (building.type==BuildingType::HighApartment || building.type==BuildingType::OfficeTower) { building.type=BuildingType::LowApartment; }
				if (building.type==BuildingType::Office && !stationLandmark) { building.type=BuildingType::Shop; }
				// 小さな町の商店は中心部と短い沿道に集め、田畑に面する外側までビルの列を延ばさない。
				if (building.type == BuildingType::Shop && !stationLandmark)
				{
					const double radius = UrbanMorphology::radialRatio(settlement.plan,local);
					const double block = UrbanMorphology::patchValue(settlement.plan,local,72.,0x544F574EULL);
					const double core = Clamp(1. - radius * 1.4, 0., 1.);
					const double station = use.district == UrbanMorphology::District::Station ? .28 : 0.;
					const double shopShare = Min(1., .10 + .40 * core + .24 * block + station);
					if ((hash / 313u) % 1000u >= 1000 * shopShare) { building.type = BuildingType::Detached; }
				}
			}
			// 農村集落に中高層の建物は建たない。集合住宅はあっても2階建てまで。
			if (settlement.plan.scale==2 && (building.type==BuildingType::MidApartment || building.type==BuildingType::HighApartment
				|| building.type==BuildingType::OfficeTower || building.type==BuildingType::Office))
			{
				building.type=(hash/31u)%4u==0u ? BuildingType::LowApartment : BuildingType::Detached;
			}
			if (building.type==BuildingType::Detached && settlement.plan.origin==UrbanMorphology::Origin::Rural
				&& settlement.plan.ruralForm!=UrbanMorphology::RuralForm::Dispersed
				&& UrbanMorphology::inCore(settlement.plan,local))
			{
				building.type=BuildingType::VillageHouse;
			}
			if (building.type == BuildingType::Detached
				&& (settlement.plan.scale == 2 || !UrbanMorphology::inCore(settlement.plan, local,GenerationSettings::get().development_ruralHouseCoreMargin))
				&& (hash / 101u) % 100u < GenerationSettings::get().development_context_Housing_70)
			{
				building.type = BuildingType::RuralHouse;
			}
			// A dense city lot holds two narrow dwellings within one simulation cell.
			if (building.type==BuildingType::Detached && settlement.plan.scale==0
				&& settlement.plan.origin!=UrbanMorphology::Origin::Planned
				&& use.district==UrbanMorphology::District::Housing)
			{
				const double dense=UrbanMorphology::downtownIntensity(settlement.plan,local);
				if ((hash/67u)%100u < static_cast<uint32>(dense*90.0)) { building.type=BuildingType::UrbanHousePair; }
			}
			if (settlement.plan.scale<=1 && UrbanMorphology::inCore(settlement.plan,local)
				&& (use.district==UrbanMorphology::District::Housing || use.district==UrbanMorphology::District::PlannedHousing))
			{
				// Everyday shops, small parking lots and pocket parks punctuate residential streets.
				const uint32 mix=(hash/151u)%1000u;
				const uint32 shop=settlement.plan.scale==0 ? 25u : 18u;
				const uint32 baseParking=settlement.plan.scale==0 ? 55u : 42u;
				const uint32 basePark=settlement.plan.scale==0 ? 75u : 55u;
				const double remainingOpenLots=1.0-UrbanMorphology::downtownIntensity(settlement.plan,local);
				const uint32 parking=shop+static_cast<uint32>((baseParking-shop)*remainingOpenLots);
				const uint32 park=parking+static_cast<uint32>((basePark-baseParking)*remainingOpenLots);
				if (mix<shop) { building.type=BuildingType::Shop; }
				else if (mix<parking) { building.type=BuildingType::Parking; }
				else if (mix<park) { building.type=BuildingType::ParkBuilding; }
				// 中心街を囲む帯では、町工場と住宅が同じ街区に混ざる。
				if (UrbanMorphology::patchValue(settlement.plan,local,GenerationSettings::get().development_mixedIndustryPatchSize,0x3A11ULL)<mixedIndustryShare(settlement.plan,local)
					&& (hash/211u)%100u<GenerationSettings::get().development_mixedIndustryPercent)
				{
					building.type=BuildingType::Factory;
				}
			}
		}

		/// @brief 準工業地域にあたる区域の割合。中心街のすぐ外で最も多く、郊外へ向けて減る。
		double mixedIndustryShare(const UrbanMorphology::Plan& plan, Vec2 local)
		{
			const auto& settings=GenerationSettings::get();
			const double ratio=UrbanMorphology::radialRatio(plan,local);
			if (ratio<settings.development_mixedIndustryStart) { return 0; }
			return ratio<settings.development_mixedIndustryEnd ? settings.development_mixedIndustryInnerShare : settings.development_mixedIndustryOuterShare;
		}

		/// @brief 郊外の幹線沿いは、駐車場付きの店と短い商店の並びを住宅に混ぜる。
		/// @return 商店の並びに含まれる敷地なら true。用途地域も商業へ揃える。
		bool applyRoadsideTrade(Building& building, const MapGenerator::Settlement& settlement, const Vec2& position, const RoadEdge& road, uint32 hash)
		{
			const auto& settings=GenerationSettings::get();
			const auto& plan=settlement.plan;
			if (plan.scale>1 || plan.origin==UrbanMorphology::Origin::Planned || plan.origin==UrbanMorphology::Origin::Rural
				|| road.roadType!=RoadType::Arterial || building.type==BuildingType::None) { return false; }
			const Vec2 local=planLocal(settlement,position);
			const auto use=UrbanMorphology::sample(plan,local);
			if ((use.district!=UrbanMorphology::District::Housing && use.district!=UrbanMorphology::District::PlannedHousing)
				|| UrbanMorphology::radialRatio(plan,local)<settings.development_roadsideTradeStart) { return false; }
			const uint32 roll=(hash/307u)%100u;
			if (UrbanMorphology::patchValue(plan,local,settings.development_shopRowPatchSize,0x5709ULL)<settings.development_shopRowShare)
			{
				if (roll>=settings.development_shopRowPercent) { return false; }
				building.type=BuildingType::Shop;
				return true;
			}
			if (roll<settings.development_roadsideShopPercent) { building.type=BuildingType::Shop; }
			else if (roll<settings.development_roadsideShopPercent+settings.development_roadsideParkingPercent) { building.type=BuildingType::Parking; }
			return false;
		}

		BuildingType ruralFringeBuildingType(MapGenerator::SettlementKind kind, float distFromCenter, float settlementRadius, uint32 hash)
		{
			const float fringeStart = settlementRadius * (kind == MapGenerator::SettlementKind::RuralSettlement ? GenerationSettings::get().development_villageFringeStart : GenerationSettings::get().development_townFringeStart);
			const float fringeEnd = settlementRadius * (kind == MapGenerator::SettlementKind::RuralSettlement ? GenerationSettings::get().development_villageFringeEnd : GenerationSettings::get().development_townFringeEnd);
			if (distFromCenter < fringeStart || distFromCenter > fringeEnd)
			{
				return BuildingType::Farmland;
			}

			const uint32 roll = (hash / 37u) % 100u;
			if (roll < GenerationSettings::get().development_ruralFringe_detached) return BuildingType::Detached;
			if (roll < GenerationSettings::get().development_ruralFringe_factory) return BuildingType::Factory;
			if (roll < GenerationSettings::get().development_ruralFringe_parking) return BuildingType::Parking;
			if (roll < GenerationSettings::get().development_ruralFringe_park) return BuildingType::ParkBuilding;
			return BuildingType::Farmland;
		}
	}


	String buildingTomlPathFromStem(const String& stem)
	{
		if (stem.starts_with(U"residential_") || stem.starts_with(U"rural_house_") || stem.starts_with(U"urban_house_"))
			return U"assets/buildings/residential/{}.toml"_fmt(stem);
		return U"assets/buildings/commercial/{}.toml"_fmt(stem);
	}

	float loadSetbackFromToml(const String& stem)
	{
		const String tomlPath = buildingTomlPathFromStem(stem);
		const TOMLReader toml{ tomlPath };
		if (!toml)
		{
			DebugLog::print(Format(U"[BuildingSetback] TOML not found/invalid: ", tomlPath, U" (fallback=", GenerationSettings::get().development_defaultBuildingSetbackM, U"m)"));
			return GenerationSettings::get().development_defaultBuildingSetbackM;
		}

		const double setback = toml[U"setback_from_road_m"].getOr<double>(
			toml[U"setback_m"].getOr<double>(GenerationSettings::get().development_defaultBuildingSetbackM));
		return static_cast<float>(Max(0.0, setback));
	}

	float setbackFromRoadByModel(BuildingType type, int gx, int gz)
	{
		String stem;
		if (!tryGetBuildingModelStem(type, gx, gz, stem))
			return GenerationSettings::get().development_defaultBuildingSetbackM;

		// セーブの読込直後は複数の行の接道検査が、同時に未登録の建物を参照する。
		static HashTable<String, float> s_cache;
		static std::shared_mutex mutex;
		{
			const std::shared_lock read(mutex);
			if (const auto it=s_cache.find(stem);it!=s_cache.end()) { return it->second; }
		}
		const std::unique_lock write(mutex);
		if (const auto it=s_cache.find(stem);it!=s_cache.end()) { return it->second; }
		return s_cache.emplace(stem,loadSetbackFromToml(stem)).first->second;
	}


	Vec2 interiorBuildingOffset(uint32 hash, float maxOffset)
	{
		const float ox = (static_cast<float>(hash & 0xFFu) / 255.0f - 0.5f) * maxOffset * 2.0f;
		const float oz = (static_cast<float>((hash >> 8) & 0xFFu) / 255.0f - 0.5f) * maxOffset * 2.0f;
		return Vec2{ ox, oz };
	}
	struct EdgeProjection
	{
		float edgeT = 0.0f;
		Vec2  position{ 0.0f, 0.0f };
		Vec2  tangent{ 1.0f, 0.0f };
		Vec2  right{ 0.0f, -1.0f };
		float angle = 0.0f;
		float distance = 0.0f;
	};

	bool projectPointToCurveXZ(const CubicBezier& bez, const Vec2& point, EdgeProjection& out)
	{
		if (bez.totalLength <= 1e-3f) return false;

		const int sampleCount = Max(32, static_cast<int>(Ceil(bez.totalLength / 8.0f)));
		float bestArc = 0.0f;
		double bestDistSq = Math::Inf;
		int bestIndex = 0;

		for (int i = 0; i <= sampleCount; ++i)
		{
			const float arc = bez.totalLength * (static_cast<float>(i) / sampleCount);
			const Vec3 pos = bez.positionAt(arc);
			const double dx = pos.x - point.x;
			const double dz = pos.z - point.y;
			const double distSq = dx * dx + dz * dz;
			if (distSq < bestDistSq)
			{
				bestDistSq = distSq;
				bestArc = arc;
				bestIndex = i;
			}
		}

		float lo = bez.totalLength * (Max(bestIndex - 1, 0) / static_cast<float>(sampleCount));
		float hi = bez.totalLength * (Min(bestIndex + 1, sampleCount) / static_cast<float>(sampleCount));
		for (int iter = 0; iter < 24; ++iter)
		{
			const float m1 = lo + (hi - lo) / 3.0f;
			const float m2 = hi - (hi - lo) / 3.0f;
			const Vec3 p1 = bez.positionAt(m1);
			const Vec3 p2 = bez.positionAt(m2);
			const double d1 = (p1.x - point.x) * (p1.x - point.x) + (p1.z - point.y) * (p1.z - point.y);
			const double d2 = (p2.x - point.x) * (p2.x - point.x) + (p2.z - point.y) * (p2.z - point.y);
			if (d1 < d2) hi = m2;
			else lo = m1;
		}

		bestArc = (lo + hi) * 0.5f;
		const Vec3 pos = bez.positionAt(bestArc);
		const Vec3 tan = bez.tangentAt(bestArc);
		Vec2 tangent{ static_cast<float>(tan.x), static_cast<float>(tan.z) };
		if (tangent.lengthSq() <= 1e-8f) return false;
		tangent.normalize();

		out.edgeT = Clamp(bestArc / bez.totalLength, 0.0f, 1.0f);
		out.position = Vec2{ static_cast<float>(pos.x), static_cast<float>(pos.z) };
		out.tangent = tangent;
		out.right = Vec2{ tangent.y, -tangent.x };
		out.angle = static_cast<float>(std::atan2(tangent.y, tangent.x));
		out.distance = static_cast<float>(Math::Sqrt(
			(out.position.x - point.x) * (out.position.x - point.x)
			+ (out.position.y - point.y) * (out.position.y - point.y)));
		return true;
	}

	bool projectPointToEdgeXZ(const RoadNetwork& network, int edgeId, const Vec2& point, EdgeProjection& out)
	{
		const auto bez = network.getBezier(edgeId);
		return bez && projectPointToCurveXZ(*bez, point, out);
	}

	/// @brief 広場の接道位置、地下駅の入口、地上駅の順で駅の代表点を決め、路上の位置に投影する。
	StationAccess stationAccess(const RoadNetwork& roads, const TrainNetwork& trains)
	{
		Array<StationAccess::Entrance> entrances;
		for (const auto& station : trains.nodes())
		{
			if (!station.isValid() || !station.isPassengerStation()) { continue; }
			const Vec3 entrance = station.forecourt ? station.forecourt->streetAccess : station.entrance.value_or(station.position);
			const Vec2 at{ entrance.x, entrance.z };
			StationAccess::Entrance best{ -1, 0, 90 };
			for (const auto& edge : roads.edges())
			{
				if (!StationAccess::isStreet(edge) || edge.useElevation || edge.tunnel) { continue; }
				if (!roads.getControlBounds(edge).stretched(best.distance).contains(at)) { continue; }
				const auto curve = roads.getBezier(edge.id);
				EdgeProjection projection;
				if (!curve || !projectPointToCurveXZ(*curve, at, projection) || projection.distance >= best.distance) { continue; }
				best = { edge.id, edge.length * projection.edgeT, projection.distance };
			}
			if (best.edgeId >= 0) { entrances << best; }
		}
		DBG_LOG(U"[StationAccess] entrances={}"_fmt(entrances.size()));
		return StationAccess{ roads, entrances };
	}

	/// @brief 実際に接する通りごとの土地利用。駅前から商店街、集合住宅、低層の路地へ移る。
	enum class StreetUse { Shopping, Avenue, Lane, Default };

	/// @brief 周囲の拠点の強さを残しながら、駅までの道のりと街路の幅で表通りと裏通りを分ける。
	StreetUse streetUse(const UrbanMorphology::Plan& plan, Vec2 local, const RoadEdge& edge, double metres)
	{
		using namespace UrbanMorphology;
		if (plan.structure == UrbanStructure::Type::None)
		{
			// 計画住宅地では駅から歩いて行ける駅前地区の街路だけに店舗を連ねる。緑道や団地の棟間は残す。
			return plan.origin == Origin::Planned && metres < 320. && sample(plan, local).district == District::Station
				? StreetUse::Shopping : StreetUse::Default;
		}
		if (!inCore(plan, local)) { return StreetUse::Default; }
		const auto district = sample(plan, local).district;
		const bool downtown = district == District::Station || district == District::OldTown;
		if (!downtown && district != District::Housing) { return StreetUse::Default; }
		const double width = edge.totalWidth();
		const double strength = downtownIntensity(plan, local);
		const bool main = width >= 14;
		const bool collector = edge.roadType == RoadType::Arterial || width >= 9;
		if (collector && (downtown || metres < 220 + 300 * strength || (main && strength > .32)))
		{
			return StreetUse::Shopping;
		}
		if (collector && (main || metres < 800 || strength > .24)) { return StreetUse::Avenue; }
		if (downtown && metres < 240) { return StreetUse::Shopping; }
		return StreetUse::Lane;
	}

	/// @brief 同じ通りでは数軒を一つのまとまりにし、駅前の大通りに高い建物を寄せる。
	bool applyStreetUse(Building& building, const MapGenerator::Settlement& settlement, Vec2 position,
		const RoadEdge& road, StreetUse street, uint32 hash)
	{
		const auto& plan = settlement.plan;
		if (street == StreetUse::Shopping && plan.origin == UrbanMorphology::Origin::Planned)
		{
			return building.type == BuildingType::Shop || building.type == BuildingType::Office;
		}
		if (street == StreetUse::Default || plan.structure == UrbanStructure::Type::None)
		{
			return InitialBuilding::applyRoadsideTrade(building, settlement, position, road, hash);
		}
		// 駅・公共施設の用地、工業地や緑地は通りの用途で上書きしない。
		switch (building.type)
		{
		case BuildingType::Detached:
		case BuildingType::UrbanHousePair:
		case BuildingType::LowApartment:
		case BuildingType::MidApartment:
		case BuildingType::HighApartment:
		case BuildingType::Shop:
		case BuildingType::Office: break;
		default: return false;
		}
		const Vec2 local = planLocal(settlement, position);
		const auto& profile = UrbanStructure::profile(plan.structure);
		const double density = UrbanStructure::intensity(plan, local);
		const double block = UrbanMorphology::patchValue(plan, local, profile.corePatchSize, 0x4D41434849ULL);
		const double choice = (hash % 1000u) < profile.mixedPlotShare * 1000 ? (hash / 1000u) % 1000u / 1000.0 : block;
		const double width = road.totalWidth();
		if (street == StreetUse::Shopping)
		{
			// 高層住宅は中心性が強く、十分な幅の道に面した敷地へ集める。
			const double focus = Clamp((density - .54) / .4, 0., 1.);
			const double high = profile.coreHighShare * density * (1 + 1.7 * focus) * Clamp((width - 8) / 6, 0.0, 1.0);
			const double office = high + profile.coreOfficeShare * density * (width >= 14 ? 1.35 : .75);
			building.type = choice < high ? BuildingType::HighApartment : choice < office ? BuildingType::Office
				: choice < office + profile.coreMidShare * density ? BuildingType::MidApartment : BuildingType::Shop;
		}
		else if (street == StreetUse::Avenue)
		{
			// 外側の幹線は、沿道店舗や共同住宅の並びが途切れると元の住宅地に戻る。
			if (choice < profile.housingMidShare * .75 + .18 * density) { building.type = BuildingType::MidApartment; }
			else if (choice < .30) { building.type = BuildingType::LowApartment; }
			else if (choice < .60 + .30 * density && (width >= 14 || density > .25)) { building.type = BuildingType::Shop; }
		}
		else if (building.type == BuildingType::MidApartment || building.type == BuildingType::Office || building.type == BuildingType::HighApartment)
		{
			if (density <= .6 && choice > density * .55)
			{
				building.type = choice < .65 ? BuildingType::UrbanHousePair : BuildingType::LowApartment;
			}
		}
		return building.type == BuildingType::Shop || building.type == BuildingType::Office;
	}

	/// @brief 16mの格納セルが先に埋まった場合だけ、同じ街区側の近隣セルを探す。建物の位置は動かさない。
	bool storeFrontage(World& world, Point coord, int col, int row, Vec2 position, Building building, bool commercial)
	{
		Chunk* chunk = world.getChunk(coord);
		if (!chunk) { return false; }
		Point storage{ col, row };
		if (chunk->buildingGrid[storage].type != BuildingType::None)
		{
			const Vec2 inward{ -Sin(building.angle), Cos(building.angle) };
			double nearest = Math::Inf;
			for (int y = Max(0, row - 1); y <= Min(ZONE_CELLS - 1, row + 1); ++y)
			{
				for (int x = Max(0, col - 1); x <= Min(ZONE_CELLS - 1, col + 1); ++x)
				{
					const ZoneType zone = chunk->zoneMap[{ x, y }];
					if (zone != ZoneType::Residential && zone != ZoneType::LowResidential && zone != ZoneType::Commercial) { continue; }
					if (chunk->buildingGrid[{ x, y }].type != BuildingType::None) { continue; }
					const Vec2 offset = cellCenterXZ(coord, x, y) - position;
					if (offset.dot(inward) < -6 || offset.lengthSq() >= nearest) { continue; }
					nearest = offset.lengthSq();
					storage = { x, y };
				}
			}
			if (nearest == Math::Inf) { return false; }
		}
		const Vec2 offset = position - cellCenterXZ(coord, storage.x, storage.y);
		building.offsetX = static_cast<float>(offset.x);
		building.offsetZ = static_cast<float>(offset.y);
		chunk->buildingGrid[storage] = building;
		if (commercial) { chunk->zoneMap[storage] = ZoneType::Commercial; }
		chunk->markMeshDirty();
		return true;
	}

	struct EdgeFacingSlot
	{
		Point chunkCoord;
		int   col = 0;
		int   row = 0;
		int   edgeId = -1;
		float edgeT = 0.0f;
		float angle = 0.0f;
		float halfWidth = 0.0f;
		float roadDist = 0.0f;
		float frontageScore = 0.0f; ///< 道路端までの距離。近接する幹線を優先。
		Vec2  roadToCellDir{ 1.0f, 0.0f };
		float centerDistSq = 0.0f;
		Vec2 roadPosition{ 0, 0 };
		StreetUse street = StreetUse::Default;
		double urbanIntensity=0; ///< 敷地の後退距離に適用する中心街の密度。
	};
	/// @brief 建物の前面から道路までの距離。中心街は揃え、外へ行くほど実際の街と同じ幅でばらつかせる。
	double roadsideSetback(BuildingType type, int gx, int gz, double urbanIntensity)
	{
		const double modelSetback = Max(1.2f, setbackFromRoadByModel(type, gx, gz));
		if (isCompleteSiteBuilding(type)) { return modelSetback; }
		const double local = FrontSetback::sample(settlementCellHash(0x5E7BAC4ULL, 0, gx, gz));
		return Math::Lerp(local, GenerationSettings::get().urbanFabric_downtownSetback, urbanIntensity);
	}

	Vec2 roadsideBuildingOffset(const EdgeFacingSlot& slot, BuildingType type, int gx, int gz)
	{
		constexpr float kCellSize = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;
		const Vec2 cellCenter{
			slot.chunkCoord.x * CHUNK_SIZE + (slot.col + 0.5f) * kCellSize,
			slot.chunkCoord.y * CHUNK_SIZE + (slot.row + 0.5f) * kCellSize };
		const float targetDistance = slot.halfWidth + buildingFootprintXZ(type) * 0.5f
			+ static_cast<float>(roadsideSetback(type, gx, gz, slot.urbanIntensity));
		return slot.roadPosition + slot.roadToCellDir * targetDistance - cellCenter;
	}


	bool hasRoadClearance(
		const RoadNetwork& network,
		int edgeId,
		const Vec2& position,
		float halfBuilding,
		float minimumSetback)
	{
		EdgeProjection projection;
		if (!projectPointToEdgeXZ(network, edgeId, position, projection))
		{
			return false;
		}
		const RoadEdge* edge = network.getEdge(edgeId);
		if (!edge || !edge->isRoadbedBuilt())
		{
			return false;
		}
		const RoadGeometry::LateralRange range = RoadGeometry::structuralRangeAt(*edge, projection.edgeT);
		if (!range.valid)
		{
			return false;
		}
		const Vec2 toPosition = position - projection.position;
		const float signedLateral = static_cast<float>(toPosition.dot(projection.right));
		const float roadOuter = (signedLateral >= 0.0f) ? Max(0.0f, range.right) : Max(0.0f, -range.left);
		return Math::Abs(signedLateral) >= roadOuter + halfBuilding + minimumSetback;
	}
	bool overlapsExistingBuilding(
		const World& world,
		Point cc,
		int gx,
		int gz,
		double wx,
		double wz,
		float halfBuilding,
		float angle,
		float clearancePadding = ParcelGeometry::kPlacementNeighborClearance,
		bool ignoreSelf = false, float halfDepth = 0)
	{
		if (halfDepth <= 0) { halfDepth = halfBuilding; }
		constexpr float cellSize = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;
		const int checkRange =
			static_cast<int>(Ceil((Max(halfBuilding,halfDepth) + maximumBuildingFootprint() * .5f + 16.0f) / cellSize)) + 2;
		for (int oy = -checkRange; oy <= checkRange; ++oy)
		{
			for (int ox = -checkRange; ox <= checkRange; ++ox)
			{
				int nx = gx + ox;
				int nz = gz + oy;
				Point ncc = cc;
				if (nx < 0) { nx += ZONE_CELLS; --ncc.x; }
				else if (nx >= ZONE_CELLS) { nx -= ZONE_CELLS; ++ncc.x; }
				if (nz < 0) { nz += ZONE_CELLS; --ncc.y; }
				else if (nz >= ZONE_CELLS) { nz -= ZONE_CELLS; ++ncc.y; }

				const Chunk* nchunk = world.getChunk(ncc);
				if (!nchunk) continue;
				const Building& nb = nchunk->buildingGrid[{ nx, nz }];
				if (nb.type == BuildingType::None) continue;
				if (ignoreSelf && ((ncc == cc && nx == gx && nz == gz) || nb.type == BuildingType::Farmland)) { continue; }

				const Vec2 ncenter = cellCenterXZ(ncc, nx, nz) + Vec2{ nb.offsetX, nb.offsetZ };
				const float nHalf = Max(nb.frontage(),nb.depth()) * 0.5f + clearancePadding;
				// 外接円が離れていれば重ならない。大半の相手はここで除ける。
				if (ncenter.distanceFromSq(Vec2{ wx, wz }) > Math::Square((Max(halfBuilding,halfDepth) + clearancePadding + nHalf) * 1.4143)) { continue; }
				if (ParcelGeometry::overlaps(ParcelGeometry::rectangle(Vec2{ wx, wz }, halfBuilding + clearancePadding, halfDepth + clearancePadding, angle),
					ParcelGeometry::rectangle(ncenter, nb.frontage()*.5 + clearancePadding, nb.depth()*.5 + clearancePadding, nb.angle)))
				{
					return true;
				}
			}
		}
		return false;
	}

	/// @brief 敷地の中心がある側の、道路構造の外縁までの距離 [m]。
	float roadOuterAt(const RoadEdge& edge, const EdgeProjection& projection, Vec2 center)
	{
		const RoadGeometry::LateralRange range = RoadGeometry::structuralRangeAt(edge, projection.edgeT);
		if (!range.valid) { return edge.totalWidth() * 0.5f; }
		const float signedLateral = static_cast<float>((center - projection.position).dot(projection.right));
		return signedLateral >= 0.0f ? Max(0.0f, range.right) : Max(0.0f, -range.left);
	}

	/// @brief 接道とみなす、道路中心線から建物の中心までの最大距離 [m]。
	float maximumFrontageDistance(const Building& building, float roadOuter, Point coord, int col, int row)
	{
		return roadOuter + building.depth() * 0.5f
			+ setbackFromRoadByModel(building.type, coord.x * ZONE_CELLS + col, coord.y * ZONE_CELLS + row)
			+ GenerationSettings::get().development_validationFrontageMargin;
	}

	/// @brief 建物正面を地上の街路に投影する。奥の住宅には最長26mの直通路、駐車場には車幅を確保する。
	Optional<SiteEntrance> siteEntrance(const RoadEdge& edge, const EdgeProjection& projection, Vec2 center,
		const Building& building, float maximum)
	{
		if (edge.tunnel || edge.useElevation || !edge.hasRoadLanes() || !edge.isRoadbedBuilt()
			|| (!StationAccess::isStreet(edge) && !edge.farmAccess)) { return none; }
		const Vec2 inward = (center - projection.position).dot(projection.right) >= 0 ? projection.right : -projection.right;
		const double roadOuter = roadOuterAt(edge, projection, center);
		const double half = building.depth() * .5;
		const double setback = (center - projection.position).dot(inward) - roadOuter - half;
		if (setback <= .05 || (projection.distance > maximum && (!isResidentialBuildingType(building.type) || setback > 26.))) { return none; }
		// 延長線上の敷地を、接道先のない道路端の一点に結び付けない。
		if (Abs((center - projection.position).dot(projection.tangent)) > .25) { return none; }
		const SiteEntrance entrance{ center, inward, half + setback, building };
		const double arcToEnd = edge.length * Min(projection.edgeT, 1.f - projection.edgeT);
		if (arcToEnd < entrance.halfWidth.length()) { return none; }
		return entrance;
	}

	/// @brief 分筆で玄関と道路の間が隣地に入った場合、通路を自分の敷地へ割り戻す。
	bool reserveEntrance(World& world, Point coord, LandPatch& lot, const SiteEntrance& entrance)
	{
		const auto strip = entrance.strip(GenerationSettings::get().development_parcelRoadGap, .25);
		const Polygon own{ lot.polygon };
		if (!own) { return false; }
		if (entrance.containedIn(lot.polygon)) { return true; }
		const Polygon path{ Array<Vec2>(strip.begin(), strip.end()) };
		const auto united = Geometry2D::Or(own, path);
		if (united.size() != 1 || united.front().num_holes() != 0) { return false; }
		Array<std::pair<LandPatch*, Array<Vec2>>> changes;
		const RectF bounds = path.boundingRect();
		for (const Point offset : step(Point{ -1, -1 }, Size{ 3, 3 }))
		{
			auto* chunk = world.getChunk(coord + offset);
			if (!chunk) { continue; }
			for (auto& other : chunk->landPatches)
			{
				if (&other == &lot || other.polygon.size() < 3 || !Geometry2D::BoundingRect(other.polygon).intersects(bounds)) { continue; }
				const Polygon neighbor{ other.polygon };
				if (!neighbor || !neighbor.intersects(path)) { continue; }
				const auto parts = Geometry2D::Subtract(neighbor, path);
				if (parts.size() != 1 || parts.front().num_holes() != 0) { return false; }
				changes.emplace_back(&other, parts.front().outer());
			}
		}
		for (auto& [neighbor, outline] : changes) { neighbor->polygon = std::move(outline); }
		lot.polygon = united.front().outer();
		return true;
	}

	/// @brief 直交する交差点では、交差道路の幅と隅切りから間口の始端を決める。
	/// @details 車線描画の打ち切り位置は最も太い道に合わせてあり、細い横道が続く大通りで過大になる。
	float frontageStart(const RoadNetwork& network, const RoadEdge& road, int nodeId, double width)
	{
		const bool atA = road.nodeA == nodeId;
		const float cutoff = atA ? road.cutoffA : road.cutoffB;
		const float half = static_cast<float>(width * .5);
		const auto* node = network.getNode(nodeId);
		if (!node || node->attachments.size() < 3) { return cutoff + half; }
		const auto direction = [&](const RoadEdge& edge)
		{
			const Vec3 delta = (edge.nodeA == nodeId ? edge.ctrlA : edge.ctrlB) - node->position;
			const Vec2 axis{ delta.x, delta.z };
			return axis.lengthSq() > 1e-8 ? axis.normalized() : Vec2{ 0, 0 };
		};
		const Vec2 along = direction(road);
		if (along.isZero()) { return cutoff + half; }
		float crossWidth = 0;
		for (const auto& link : node->attachments)
		{
			const auto* other = network.getEdge(link.edgeId);
			if (!other || other->id == road.id) { continue; }
			const Vec2 across = direction(*other);
			if (across.isZero()) { return cutoff + half; }
			const double cosine = along.dot(across);
			if (cosine < -Cos(10_deg)) { continue; }
			if (Abs(cosine) > Sin(10_deg)) { return cutoff + half; }
			crossWidth = Max(crossWidth, RoadGeometry::structuralWidth(*other));
		}
		constexpr float kCornerClearance = 3;
		return half + Min(cutoff, crossWidth * .5f + kCornerClearance);
	}

	Array<EdgeFacingSlot> collectEdgeFacingSlots(
		const MapGenerator::Settlement& settlement,
		const World& world,
		const RoadNetwork& network,
		const StationAccess& access)
	{
		const float halfBuilding = buildingFootprintXZ() * 0.5f;
		const float offsetFromEdge = halfBuilding + GenerationSettings::get().development_defaultBuildingSetbackM;
		const Vec2 center{ settlement.center.x, settlement.center.y };

		const double reach = UrbanMorphology::containmentRadius(settlement.plan, GenerationSettings::get().development_frontageCoverageMargin) + 1;

		HashTable<int64, EdgeFacingSlot> bestByCell;
		Array<EdgeFacingSlot> rows;

		for (const auto& edge : network.edges())
		{
			if (edge.id < 0 || !edge.hasRoadLanes() || !edge.isRoadbedBuilt() || edge.tunnel || edge.useElevation) continue;
			if (edge.roadType != RoadType::LocalRoad && edge.roadType != RoadType::Arterial) continue;
			// 地区ごとに全道路を回るので、地区に届かない道は曲線を作る前に除く。
			if (const RectF bounds = network.getControlBounds(edge);
				center.distanceFrom(Vec2{Clamp(center.x, bounds.x, bounds.x + bounds.w), Clamp(center.y, bounds.y, bounds.y + bounds.h)}) > reach) { continue; }

			const auto bez = network.getBezier(edge.id);
			if (!bez || bez->totalLength <= 1.0f) continue;
			const float edgeHalfWidth = edge.totalWidth() * 0.5f;
			const Vec3 middle=bez->positionAt(bez->totalLength*0.5f);
			const Vec2 localMiddle=planLocal(settlement,{middle.x,middle.z});
			const auto use=UrbanMorphology::sample(settlement.plan,localMiddle);
			const double downtown=UrbanMorphology::downtownIntensity(settlement.plan,localMiddle);
			const auto& settings=GenerationSettings::get();
			const float baseFrontage=Min(settlement.plan.scale<2 ? settings.development_urbanFrontagePitch : settings.development_ruralFrontagePitch,static_cast<float>(use.frontage));
			const float frontagePitch=settlement.plan.origin==UrbanMorphology::Origin::Planned ? static_cast<float>(use.frontage)
				: static_cast<float>(Math::Lerp(baseFrontage,settlement.plan.structure==UrbanStructure::Type::None
					? settings.urbanFabric_downtownFrontagePitch : settings.urbanFabric_structuredCityFrontagePitch,downtown));
			// Compact corners are still checked against every road polygon before placement.
			const float cornerSetback=static_cast<float>(Math::Lerp(static_cast<double>(settings.development_cornerSetback),settings.urbanFabric_downtownCornerSetback,downtown));
			// 交差点から次の交差点までをひとまとまりとし、両端に半間口を確保する。
			const auto frontage = streetUse(settlement.plan, localMiddle, edge, access.metres(edge, edge.length * .5));
			const bool row = frontage != StreetUse::Default && !edge.tunnel && !edge.useElevation && StationAccess::isStreet(edge);
			const bool shopping = frontage == StreetUse::Shopping;
			const double width = buildingFootprintXZ(shopping || frontage == StreetUse::Avenue
				? BuildingType::Office : downtown > .35 ? BuildingType::UrbanHousePair : BuildingType::Detached);
			const float startArc = row ? frontageStart(network, edge, edge.nodeA, width) : edge.cutoffA + cornerSetback;
			const float endArc = bez->totalLength - (row ? frontageStart(network, edge, edge.nodeB, width) : edge.cutoffB + cornerSetback);
			if (endArc < startArc) { continue; }
			const double pitch = row ? width + (shopping ? .85 : 1.5) : frontagePitch;
			const int sampleCount = Max(1, static_cast<int>(Floor((endArc - startArc) / pitch)) + 1);

			for (int i = 0; i < sampleCount; ++i)
			{
				const float t = sampleCount == 1 ? 0.5f : static_cast<float>(i) / (sampleCount - 1);
				const float arc = Math::Lerp(startArc, endArc, t);
				const Vec3 pos = bez->positionAt(arc);
				const Vec3 tan = bez->tangentAt(arc);
				Vec2 tangent{ static_cast<float>(tan.x), static_cast<float>(tan.z) };
				if (tangent.lengthSq() <= 1e-8f) continue;
				tangent.normalize();
				const Vec2 right{ tangent.y, -tangent.x };


				if (!UrbanMorphology::contains(settlement.plan,planLocal(settlement,{pos.x,pos.z}),GenerationSettings::get().development_frontageCoverageMargin)) { continue; }

				for (const float side : { -1.0f, 1.0f })
				{
					const Vec2 slotPos = Vec2{ static_cast<float>(pos.x), static_cast<float>(pos.z) }
						+ right * side * (edgeHalfWidth + offsetFromEdge);

					Point cc;
					int gx = 0, gz = 0;
					worldToZoneCell(static_cast<float>(slotPos.x), static_cast<float>(slotPos.y), cc, gx, gz);

					const Chunk* chunk = world.getChunk(cc);
					if (!chunk) continue;
					const ZoneType zone = chunk->zoneMap[{ gx, gz }];
					if (zone == ZoneType::Unzoned) continue;

					const Vec2 cellCenter = cellCenterXZ(cc, gx, gz);
					EdgeProjection projection;
					if (!projectPointToCurveXZ(*bez, slotPos, projection)) continue;

					const Vec2 toCell = slotPos - projection.position;
					if (toCell.lengthSq() <= 1e-6f) continue;
					if ((toCell.dot(projection.right) * side) <= 1e-4f) continue;
					const Vec2 roadToCellDir = toCell.normalized();

					const float centerDx = static_cast<float>(cellCenter.x) - static_cast<float>(center.x);
					const float centerDz = static_cast<float>(cellCenter.y) - static_cast<float>(center.y);

					EdgeFacingSlot slot;
					slot.chunkCoord = cc;
					slot.col = gx;
					slot.row = gz;
					slot.edgeId = edge.id;
					slot.edgeT = projection.edgeT;
					slot.angle = static_cast<float>(std::atan2(-roadToCellDir.x, roadToCellDir.y));
					slot.halfWidth = edgeHalfWidth;
					slot.roadDist = static_cast<float>(cellCenter.distanceFrom(projection.position));
					slot.frontageScore = Max(0.0f,slot.roadDist-edgeHalfWidth)
						- (edge.roadType==RoadType::Arterial || edge.totalWidth()>=18.0f ? 4.0f : 0.0f);
					slot.roadToCellDir = roadToCellDir;
					slot.centerDistSq = centerDx * centerDx + centerDz * centerDz;
					slot.roadPosition = projection.position;
					slot.urbanIntensity=UrbanMorphology::downtownIntensity(settlement.plan,planLocal(settlement,slotPos));

					if (row && (zone == ZoneType::Residential || zone == ZoneType::LowResidential || zone == ZoneType::Commercial))
					{
						slot.street = streetUse(settlement.plan, planLocal(settlement, slotPos), edge, access.metres(edge, arc));
						if (slot.street != StreetUse::Default)
						{
							if (slot.street == StreetUse::Shopping) { slot.urbanIntensity = 1; }
							rows << slot;
							continue;
						}
					}
					const int64 key = zoneCellKey(cc, gx, gz);
					const auto it = bestByCell.find(key);
					if (it == bestByCell.end()
					 || slot.frontageScore < it->second.frontageScore
					 || (Math::Abs(slot.frontageScore - it->second.frontageScore) < 1e-4f && slot.centerDistSq < it->second.centerDistSq))
					{
						bestByCell[key] = slot;
					}
				}
			}
		}

		Array<EdgeFacingSlot> slots = std::move(rows);
		slots.reserve(slots.size() + bestByCell.size());
		for (const auto& [_, slot] : bestByCell) slots << slot;
		slots.sort_by([](const EdgeFacingSlot& a, const EdgeFacingSlot& b)
		{
			// 角地では裏道から先に埋めてしまわず、表通りの並びを通す。
			if (a.street != b.street) { return a.street < b.street; }
			if (a.street != StreetUse::Default)
			{
				if (a.halfWidth != b.halfWidth) { return a.halfWidth > b.halfWidth; }
				if (a.edgeId != b.edgeId) { return a.edgeId < b.edgeId; }
				if (a.edgeT != b.edgeT) { return a.edgeT < b.edgeT; }
			}
			if (a.centerDistSq != b.centerDistSq) return a.centerDistSq < b.centerDistSq;
			if (a.chunkCoord.x != b.chunkCoord.x) return a.chunkCoord.x < b.chunkCoord.x;
			if (a.chunkCoord.y != b.chunkCoord.y) return a.chunkCoord.y < b.chunkCoord.y;
			if (a.row != b.row) return a.row < b.row;
			return a.col < b.col;
		});
		return slots;
	}
}

SettlementDevelopment::Validation SettlementDevelopment::placeInitialBuildings(bool preserveLandPatches)
{
	if (!m_options.enabled(GenerationOptions::Element::Buildings))
	{
		return {true, U"建物の初期生成なし"};
	}
	if (!preserveLandPatches && m_options.enabled(GenerationOptions::Element::Farms))
	{
		const auto farms=AgriculturalLayout::prepare(m_world,m_network,m_seed,agriculturalFrames(),&m_trainNetwork);
		DebugLog::print(U"[AgriculturalAccess] roads={} homes={}"_fmt(farms.tracks,farms.homes));
	}
	const Stopwatch sw{ StartImmediately::Yes };

	int placed = UrbanFacilities::generate(m_world, m_network, m_trainNetwork, m_districts, m_seed).placed;
	int rejectedRoad = 0;
	int rejectedGreen = 0;
	int rejectedSlope = 0;
	int rejectedDensity = 0, rejectedClearance = 0, rejectedNeighbor = 0, candidateSlots = 0;
	ParcelRoadIndex roadIndex{m_network,m_trainNetwork,m_world};
	auto isBuildableFootprint = [&](const Building& building, Vec2 center, float maximumRelief=GenerationSettings::get().development_maximumBuildingRelief)
	{
		const auto margin = GenerationSettings::get().development_footprintMargin;
		const auto footprint = ParcelGeometry::rectangle(center, building.frontage() * .5 + margin, building.depth() * .5 + margin, building.angle);
		if (roadIndex.overlaps(footprint))
		{
			++rejectedRoad;
			return false;
		}
		// セル中心から接道位置へ移した後の建物全体で確認し、緑道沿いの角地へのはみ出しを防ぐ。
		for (const auto& district:m_districts)
		{
			if (district.plan.origin!=UrbanMorphology::Origin::Planned && district.plan.neighborhoodParks.isEmpty()) { continue; }
			for (const Vec2 corner:footprint)
			{
				if (UrbanMorphology::isReservedGreen(district.plan,planLocal(district,corner))) { ++rejectedGreen; return false; }
			}
		}
		float minHeight = Math::Inf, maxHeight = -Math::Inf;
		for (const Vec2& corner : footprint)
		{
			const float height = m_world.sampleHeight(static_cast<float>(corner.x), static_cast<float>(corner.y));
			if (std::isfinite(m_world.rivers().leveeRoadFloor(corner))
				|| height<m_world.waterPlanningHeight(corner.x,corner.y)+GenerationSettings::get().development_buildingFreeboard) { ++rejectedSlope; return false; }
			minHeight = Min(minHeight, height);
			maxHeight = Max(maxHeight, height);
		}

		if (minHeight < GenerationSettings::get().development_coastalBuildHeight || maxHeight - minHeight > maximumRelief)
		{
			++rejectedSlope;
			return false;
		}
		return true;
	};
	const auto access = stationAccess(m_network, m_trainNetwork);
	HashTable<int64, EdgeFacingSlot> edgeFacingSlotsByCell;

	// 道路沿いスロットを地区ごとに収集し、ゾーン・道路距離・重なり判定を満たす場所へ初期建物を置く。
	for (int si = 0; si < static_cast<int>(m_districts.size()); ++si)
	{
		const auto& s = m_districts[si];


		const float radiusSq=static_cast<float>(Square(UrbanMorphology::coverageRadius(s.plan)+GenerationSettings::get().development_serviceCoverageMargin));
		const Array<EdgeFacingSlot> slots = collectEdgeFacingSlots(s, m_world, m_network, access);
		candidateSlots += static_cast<int>(slots.size());
		// Large service plots are reserved before homes fill the roadside slots.
		Array<Vec2> convenienceSites, fuelSites;
		for (const auto& slot : slots)
		{
			const RoadEdge* road = m_network.getEdge(slot.edgeId);
			Chunk* chunk = m_world.getChunk(slot.chunkCoord);
			if (!road || !chunk || road->roadType == RoadType::Expressway || road->useElevation) { continue; }
			if (chunk->buildingGrid[{slot.col, slot.row}].type != BuildingType::None) { continue; }
			const Vec2 center = cellCenterXZ(slot.chunkCoord, slot.col, slot.row);
			const Vec2 local = planLocal(s, center);
			const auto use = UrbanMorphology::sample(s.plan, local);
			if (use.district == UrbanMorphology::District::Civic || use.district == UrbanMorphology::District::Station
				|| use.district == UrbanMorphology::District::Countryside) { continue; }
			const int gx = slot.chunkCoord.x * ZONE_CELLS + slot.col, gz = slot.chunkCoord.y * ZONE_CELLS + slot.row;
			const uint32 hash = settlementCellHash(m_seed, si, gx, gz);
			if (hash % 19u != 0u) { continue; }
			const bool rural = s.plan.scale == 2 || !UrbanMorphology::inCore(s.plan, local, -100);
			const bool fuel = (hash / 19u) % 3u == 0u;
			if (fuel && road->roadType == RoadType::LocalRoad) { continue; }
			if (rural && road->totalWidth() < GenerationSettings::get().development_minimumServiceRoadWidth) { continue; }
			auto& sites = fuel ? fuelSites : convenienceSites;
			if (sites.size() >= (fuel ? 3u : 6u)) { continue; }
			if (sites.any([&](Vec2 site) { return site.distanceFrom(center) < (fuel ? GenerationSettings::get().development_fuelStationSpacing : GenerationSettings::get().development_convenienceStoreSpacing); })) { continue; }
			Building building;
			building.type = fuel ? (rural ? BuildingType::RoadsideFuelStation : BuildingType::UrbanFuelStation)
				: (rural ? BuildingType::RoadsideConvenience : BuildingType::UrbanConvenience);
			building.angle = slot.angle;
			building.edgeId = slot.edgeId;
			building.edgeT = slot.edgeT;
			const Vec2 offset = roadsideBuildingOffset(slot, building.type, gx, gz);
			building.offsetX = static_cast<float>(offset.x);
			building.offsetZ = static_cast<float>(offset.y);
			const Vec2 position = center + offset;
			if (!isBuildableFootprint(building, position, GenerationSettings::get().development_maximumServiceRelief)
				|| !hasRoadClearance(m_network, slot.edgeId, position, buildingFootprintXZ(building.type) * .5f, GenerationSettings::get().development_minimumRoadSetback)
				|| overlapsExistingBuilding(m_world, slot.chunkCoord, slot.col, slot.row,
					static_cast<float>(position.x), static_cast<float>(position.y), buildingFootprintXZ(building.type) * .5f, building.angle)) { continue; }
			chunk->buildingGrid[{slot.col, slot.row}] = building;
			chunk->zoneMap[{slot.col, slot.row}] = ZoneType::Commercial;
			chunk->markMeshDirty();
			sites << position;
			++placed;
		}
		DBG_LOG(U"[RoadsideServices] district={} convenience={} fuel={}"_fmt(si, convenienceSites.size(), fuelSites.size()));
		for (const auto& slot : slots)
		{
			Chunk* chunk = m_world.getChunk(slot.chunkCoord);
			if (!chunk) continue;
			if (slot.street == StreetUse::Default && chunk->buildingGrid[{ slot.col, slot.row }].type != BuildingType::None) continue;

			const ZoneType zone = chunk->zoneMap[{ slot.col, slot.row }];
			if (zone == ZoneType::Unzoned) continue;

			const int64 slotKey = zoneCellKey(slot.chunkCoord, slot.col, slot.row);
			const auto slotIt = edgeFacingSlotsByCell.find(slotKey);
			if (slotIt == edgeFacingSlotsByCell.end() || slot.frontageScore < slotIt->second.frontageScore)
			{
				edgeFacingSlotsByCell[slotKey] = slot;
			}

			const Vec2 centerPos = cellCenterXZ(slot.chunkCoord, slot.col, slot.row);
			const float dx = static_cast<float>(centerPos.x - s.center.x);
			const float dz = static_cast<float>(centerPos.y - s.center.y);
			const float distFromCenterSq = dx * dx + dz * dz;
			if (distFromCenterSq > radiusSq) continue;

			const float h = sampleHeightMap(
				chunk->heightMap, slot.chunkCoord,
				static_cast<float>(centerPos.x), static_cast<float>(centerPos.y));
			if (h < GenerationSettings::get().development_minimumBuildingHeight) continue;

			const int globalGX = slot.chunkCoord.x * ZONE_CELLS + slot.col;
			const int globalGZ = slot.chunkCoord.y * ZONE_CELLS + slot.row;
			const uint32 cellHash = settlementCellHash(m_seed, si, globalGX, globalGZ);
			Building b = InitialBuilding::spawn(zone, s.kind, 0.0, cellHash);
			InitialBuilding::applySettlementContext(b,s,centerPos,cellHash);
			const RoadEdge* frontRoad=m_network.getEdge(slot.edgeId);
			const bool shopRow = frontRoad && applyStreetUse(b, s, centerPos, *frontRoad, slot.street, cellHash);

			if (b.type == BuildingType::None) continue;

			float roadScore;
			if      (slot.roadDist < GenerationSettings::get().development_nearDist) roadScore = 1.0f;
			else if (slot.roadDist < GenerationSettings::get().development_farDist)  roadScore = 1.0f - (slot.roadDist - GenerationSettings::get().development_nearDist) / (GenerationSettings::get().development_farDist - GenerationSettings::get().development_nearDist);
			else                                roadScore = 0.0f;

			const auto landUse=UrbanMorphology::sample(s.plan,planLocal(s,centerPos));
			const float densityFactor=static_cast<float>(landUse.occupancy);
			const bool continuousFrontage=landUse.district==UrbanMorphology::District::Housing
				|| landUse.district==UrbanMorphology::District::OldTown
				|| landUse.district==UrbanMorphology::District::Station;
			const double frontageDensity=continuousFrontage
				? Math::Sqrt(slot.urbanIntensity) : 0.0;
			const float score=static_cast<float>(Math::Lerp(static_cast<double>(roadScore*densityFactor),1.0,frontageDensity));
			if (score < GenerationSettings::get().development_minimumBuildingScore) continue;

			const float roll = (cellHash % 1000) / 1000.0f;
			if (roll > score) { ++rejectedDensity; continue; }

			const Vec2 roadOffset = roadsideBuildingOffset(slot, b.type, globalGX, globalGZ);
			b.offsetX = static_cast<float>(roadOffset.x);
			b.offsetZ = static_cast<float>(roadOffset.y);
			b.angle = slot.angle;
			b.edgeId = slot.edgeId;
			b.edgeT = slot.edgeT;

			const Vec2 finalPos = centerPos + roadOffset;
			if (b.type != BuildingType::Farmland)
			{
				if (!isBuildableFootprint(b, finalPos))
				{
					continue;
				}
				const float minimumSetback = Max(GenerationSettings::get().development_minimumRoadSetback, setbackFromRoadByModel(b.type, globalGX, globalGZ) * GenerationSettings::get().development_modelSetbackFraction);
				if (!hasRoadClearance(m_network, slot.edgeId, finalPos, buildingFootprintXZ(b.type) * 0.5f, minimumSetback)) { ++rejectedClearance; continue; }
				if (overlapsExistingBuilding(
					m_world, slot.chunkCoord, slot.col, slot.row,
					static_cast<float>(finalPos.x), static_cast<float>(finalPos.y), buildingFootprintXZ(b.type) * 0.5f, b.angle)) { ++rejectedNeighbor; continue; }
			}

			if (storeFrontage(m_world, slot.chunkCoord, slot.col, slot.row, finalPos, b, shopRow)) { ++placed; }
		}
	}

	int midrise = 0, towers = 0, offices = 0, detached = 0, shops = 0, factories = 0, warehouses = 0;
	for (int z = 0; z < WORLD_CHUNKS; ++z)
	{
		for (int x = 0; x < WORLD_CHUNKS; ++x)
		{
			if (const Chunk* chunk = m_world.getChunk(Point{x,z}))
			{
				for (const auto& building : chunk->buildingGrid)
				{
					midrise += building.type == BuildingType::MidApartment;
					towers += building.type == BuildingType::HighApartment;
					offices += building.type == BuildingType::Office;
					detached += building.type == BuildingType::Detached;
					shops += building.type == BuildingType::Shop;
					factories += building.type == BuildingType::Factory || building.type == BuildingType::FactoryHall;
					warehouses += building.type == BuildingType::IndustrialWarehouse;
				}
			}
		}
	}
	DBG_LOG(U"[NewTownGreenClearance] rejected={}"_fmt(rejectedGreen));
	DebugLog::print(U"[UrbanMix] midrise={} towers={} offices={} detached={} shops={} factories={} warehouses={}"_fmt(midrise,towers,offices,detached,shops,factories,warehouses));
	DebugLog::print(U"[PlacementReview] slots={} placed={} density={} clearance={} neighbor={}"_fmt(candidateSlots, placed, rejectedDensity, rejectedClearance, rejectedNeighbor));
	int infillPlaced = 0;
	for (int chunkY = 0; chunkY < WORLD_CHUNKS; ++chunkY)
	{
		for (int chunkX = 0; chunkX < WORLD_CHUNKS; ++chunkX)
		{
			Chunk* chunk = m_world.getChunk(Point{ chunkX, chunkY });
			if (!chunk) continue;
			bool changed = false;
			for (int row = 0; row < ZONE_CELLS; ++row)
			{
				for (int col = 0; col < ZONE_CELLS; ++col)
				{
					Building& building = chunk->buildingGrid[{ col, row }];
					if (building.type != BuildingType::None) continue;

					const ZoneType zone = chunk->zoneMap[{ col, row }];
					if (zone != ZoneType::Commercial && zone != ZoneType::Residential
						&& zone != ZoneType::LowResidential && zone != ZoneType::Industrial) continue;

					const Vec2 centerPos = cellCenterXZ(Point{ chunkX, chunkY }, col, row);
					const int si = nearestSettlementIndex(m_districts,
						static_cast<float>(centerPos.x), static_cast<float>(centerPos.y));
					if (si < 0) continue;

					const auto& settlement = m_districts[si];
					const int globalGX = chunkX * ZONE_CELLS + col;
					const int globalGZ = chunkY * ZONE_CELLS + row;
					const uint32 cellHash = settlementCellHash(m_seed ^ 0xE35A11B5ULL, si, globalGX, globalGZ);
					const float density = infillDensity(settlement.kind, zone)
						* static_cast<float>(UrbanMorphology::sample(settlement.plan,planLocal(settlement,centerPos)).occupancy);
					if ((cellHash % 1000u) >= static_cast<uint32>(density * 1000.0f)) continue;

					const float centerHeight = sampleHeightMap(chunk->heightMap, Point{ chunkX, chunkY }, static_cast<float>(centerPos.x), static_cast<float>(centerPos.y));
					if (centerHeight < GenerationSettings::get().development_minimumBuildingHeight) continue;
					Building b = InitialBuilding::spawn(zone, settlement.kind, 0.0, cellHash);
					InitialBuilding::applySettlementContext(b,settlement,centerPos,cellHash);
					bool shopRow=false;
					if (b.type == BuildingType::None || b.type == BuildingType::Farmland) continue;

					const int64 roadSlotKey = zoneCellKey(Point{ chunkX, chunkY }, col, row);
					if (const auto roadSlot = edgeFacingSlotsByCell.find(roadSlotKey); roadSlot != edgeFacingSlotsByCell.end())
					{
						const EdgeFacingSlot& slot = roadSlot->second;
						if (const auto* frontRoad = m_network.getEdge(slot.edgeId))
						{
							shopRow = applyStreetUse(b, settlement, centerPos, *frontRoad, slot.street, cellHash);
						}
						const float setbackM = setbackFromRoadByModel(b.type, globalGX, globalGZ);
						const Vec2 roadOffset = roadsideBuildingOffset(slot, b.type, globalGX, globalGZ);
						b.offsetX = static_cast<float>(roadOffset.x);
						b.offsetZ = static_cast<float>(roadOffset.y);
						b.angle = slot.angle;
						b.edgeId = slot.edgeId;
						b.edgeT = slot.edgeT;

						const Vec2 finalPos = centerPos + roadOffset;
						if (!isBuildableFootprint(b, finalPos))
						{
							continue;
						}
						const float minimumSetback = Max(GenerationSettings::get().development_minimumRoadSetback, setbackM * GenerationSettings::get().development_modelSetbackFraction);
						if (!hasRoadClearance(m_network, slot.edgeId, finalPos, buildingFootprintXZ(b.type) * 0.5f, minimumSetback)) { ++rejectedClearance; continue; }
						if (overlapsExistingBuilding(
							m_world, Point{ chunkX, chunkY }, col, row,
							static_cast<float>(finalPos.x), static_cast<float>(finalPos.y), buildingFootprintXZ(b.type) * 0.5f, b.angle)) { ++rejectedNeighbor; continue; }
					}
					else
					{
						continue;
					}
					building = b;
					if (shopRow) { chunk->zoneMap[{ col, row }] = ZoneType::Commercial; }
					++infillPlaced;
					changed = true;
				}
			}
			if (changed) chunk->markMeshDirty();
		}
	}

	// ニュータウンの集合住宅住区は、日照を揃えるため同じ向きの中層住棟を平行に並べた団地にする。
	// 2〜3棟を短い間隔で連ねて板状の住棟に見せ、列の間には日照と植栽のための広い隣棟間隔を空ける。
	int estateBlocks = 0, estateBuildings = 0, estatePrevious = 0;
	{
		constexpr double kUnitGap = 0.4;
		constexpr double kBlockInset = 2.0;
		constexpr int kUnitsPerSlab = 4;
		constexpr double kSlabGap = 10.0;
		constexpr double kMaximumRowSearch = 8.0;
		constexpr BuildingType kEstateUnit = BuildingType::MidApartment;
		const double unit = buildingFootprintXZ(kEstateUnit);
		for (const auto& block : StreetBlocks::collect(m_network))
		{
			const MapGenerator::Settlement* town = nullptr;
			for (const auto& candidate : m_districts)
			{
				if (candidate.plan.origin != UrbanMorphology::Origin::Planned) { continue; }
				const Vec2 local = planLocal(candidate, block.center);
				if (Abs(local.x) <= candidate.plan.halfExtent.x && Abs(local.y) <= candidate.plan.halfExtent.y) { town = &candidate; break; }
			}
			if (!town) { continue; }
			const Vec2 localCenter = planLocal(*town, block.center);
			if (UrbanMorphology::sample(town->plan, localCenter).district != UrbanMorphology::District::PlannedHousing
				|| UrbanMorphology::isReservedGreen(town->plan, localCenter)) { continue; }
			const Vec2 axisX = town->gridAxisX, axisZ = town->gridAxisZ;
			// 住棟の正面は南（軸の正方向）へ向け、背面を北の隣棟へ向ける。
			const float angle = static_cast<float>(std::atan2(axisZ.x, -axisZ.y));
			const auto inBlock = [&](Vec2 center)
			{
				for (const Vec2 corner : ParcelGeometry::footprint(center, unit * .5 + kBlockInset, angle)) { if (!block.contains(corner)) { return false; } }
				return true;
			};
			// 既存の沿道配置を外し、街区全体を団地として配置し直す。
			Point lowChunk, highChunk; int lowX, lowZ, highX, highZ;
			worldToZoneCell(static_cast<float>(block.bounds.x), static_cast<float>(block.bounds.y), lowChunk, lowX, lowZ);
			worldToZoneCell(static_cast<float>(block.bounds.x + block.bounds.w), static_cast<float>(block.bounds.y + block.bounds.h), highChunk, highX, highZ);
			HashTable<int64, Building> previous;
			for (int globalZ = lowChunk.y * ZONE_CELLS + lowZ; globalZ <= highChunk.y * ZONE_CELLS + highZ; ++globalZ)
			{
				for (int globalX = lowChunk.x * ZONE_CELLS + lowX; globalX <= highChunk.x * ZONE_CELLS + highX; ++globalX)
				{
					const Point coord{ globalX / ZONE_CELLS, globalZ / ZONE_CELLS }; const int col = globalX % ZONE_CELLS, row = globalZ % ZONE_CELLS;
					Chunk* chunk = m_world.getChunk(coord); if (!chunk) { continue; }
					Building& building = chunk->buildingGrid[{ col, row }];
					if ((building.type == BuildingType::MidApartment || building.type == BuildingType::LowApartment)
						&& block.contains(cellCenterXZ(coord, col, row) + Vec2{ building.offsetX, building.offsetZ }))
					{
						previous[zoneCellKey(coord, col, row)] = building; building = Building{}; chunk->markMeshDirty();
					}
				}
			}
			Array<std::pair<Point, Point>> placedCells;
			// 街区の南北の街路に沿って住棟の列を置き、中央を住棟間の広場として空ける。
			double uMin = Math::Inf, uMax = -Math::Inf, vMin = Math::Inf, vMax = -Math::Inf;
			for (const Vec2 point : block.outline)
			{
				const Vec2 delta = point - block.center;
				uMin = Min(uMin, delta.dot(axisX)); uMax = Max(uMax, delta.dot(axisX)); vMin = Min(vMin, delta.dot(axisZ)); vMax = Max(vMax, delta.dot(axisZ));
			}
			const double slabLength = unit * kUnitsPerSlab + kUnitGap * (kUnitsPerSlab - 1);
			// 街区の外形は道路中心線なので、最も広い接道道路の半幅と後退距離から列の探索を始める。
			double roadHalf = 0;
			for (const int edgeId : block.edges) { if (const auto* edge = m_network.getEdge(edgeId)) { roadHalf = Max(roadHalf, static_cast<double>(edge->totalWidth()) * .5); } }
			const double firstOffset = unit * .5 + roadHalf + GenerationSettings::get().development_suburbanSetback;
			for (const int side : { -1, 1 })
			{
				const double edgeV = side < 0 ? vMin : vMax;
				for (double offset = firstOffset; offset <= firstOffset + kMaximumRowSearch; offset += 1.5)
				{
					const double v = edgeV - side * offset;
					if ((v - vMin) < unit * .5 || (vMax - v) < unit * .5) { break; }
					int rowPlaced = 0;
					for (double u = uMin + unit * .5; u <= uMax - unit * .5; u += slabLength + kSlabGap)
					{
						for (int index = 0; index < kUnitsPerSlab; ++index)
						{
							const Vec2 position = block.center + axisX * (u + index * (unit + kUnitGap)) + axisZ * v;
							if (!inBlock(position)) { continue; }
							Point coord; int col = 0, row = 0; worldToZoneCell(static_cast<float>(position.x), static_cast<float>(position.y), coord, col, row);
							Chunk* chunk = m_world.getChunk(coord);
							if (!chunk || chunk->buildingGrid[{ col, row }].type != BuildingType::None) { continue; }
							Building building; building.type = kEstateUnit; building.angle = angle;
							double nearest = Math::Inf;
							for (const int edgeId : block.edges)
							{
								EdgeProjection projection;
								if (projectPointToEdgeXZ(m_network, edgeId, position, projection) && projection.distance < nearest)
								{
									nearest = projection.distance; building.edgeId = edgeId; building.edgeT = projection.edgeT;
								}
							}
							// 住棟は接道検査の範囲内に収める。
							const auto* edge = m_network.getEdge(building.edgeId);
							if (!edge || nearest > edge->totalWidth() * .5 + unit * .5 + GenerationSettings::get().development_defaultBuildingSetbackM
								+ GenerationSettings::get().development_validationFrontageMargin - 1.0) { continue; }
							const Vec2 cell = cellCenterXZ(coord, col, row);
							building.offsetX = static_cast<float>(position.x - cell.x); building.offsetZ = static_cast<float>(position.y - cell.y);
							if (!isBuildableFootprint(building, position, GenerationSettings::get().development_maximumSuburbanRelief)) { continue; }
							if (overlapsExistingBuilding(m_world, coord, col, row, static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(unit * .5 - .3), angle)) { continue; }
							chunk->buildingGrid[{ col, row }] = building; chunk->zoneMap[{ col, row }] = ZoneType::Residential; chunk->markMeshDirty();
							placedCells << std::pair{ coord, Point{ col, row } }; ++rowPlaced;
						}
					}
					constexpr int kMinimumRowUnits = 2;
					if (rowPlaced >= kMinimumRowUnits) { break; }
				}
			}
			// 団地として1棟も建てられない街区は、元の沿道配置へ戻す。
			if (placedCells.isEmpty())
			{
				for (const auto& [key, building] : previous)
				{
					const int64 cellKey = key;
					for (int globalZ = lowChunk.y * ZONE_CELLS + lowZ; globalZ <= highChunk.y * ZONE_CELLS + highZ; ++globalZ)
					{
						for (int globalX = lowChunk.x * ZONE_CELLS + lowX; globalX <= highChunk.x * ZONE_CELLS + highX; ++globalX)
						{
							const Point coord{ globalX / ZONE_CELLS, globalZ / ZONE_CELLS }; const int col = globalX % ZONE_CELLS, row = globalZ % ZONE_CELLS;
							if (zoneCellKey(coord, col, row) != cellKey) { continue; }
							if (Chunk* chunk = m_world.getChunk(coord)) { chunk->buildingGrid[{ col, row }] = building; chunk->markMeshDirty(); }
						}
					}
				}
				continue;
			}
			++estateBlocks; estateBuildings += static_cast<int>(placedCells.size()); estatePrevious += static_cast<int>(previous.size());
		}
	}
	DebugLog::print(U"[HousingEstates] blocks={} buildings={} previous={}"_fmt(estateBlocks, estateBuildings, estatePrevious));

	// 道路沿いの建物の間にもう1軒分の間口が残っていれば、戸建てか店舗を足して軒を連ねる。
	// 16m格子1区画に1棟の制約で生じる間延びを補い、格納先は位置の区画か隣の空き区画にする。
	int gapPlaced = 0, gapOtherUse = 0, gapNarrow = 0, gapStorage = 0, gapGround = 0, gapRoad = 0, gapNeighbor = 0;
	{
		constexpr double kSideGap = 1.0, kShopSideGap = .6;
		constexpr uint32 kGapFillPerMille = 850;
		struct Front { double along; double lateral; Vec2 position; Building building; Point coord, cell; };
		HashTable<int64, Array<Front>> sides;
		for (int chunkY = 0; chunkY < WORLD_CHUNKS; ++chunkY)
		{
			for (int chunkX = 0; chunkX < WORLD_CHUNKS; ++chunkX)
			{
				const Chunk* chunk = m_world.getChunk(Point{ chunkX, chunkY });
				if (!chunk) continue;
				for (int row = 0; row < ZONE_CELLS; ++row)
				{
					for (int col = 0; col < ZONE_CELLS; ++col)
					{
						const Building& building = chunk->buildingGrid[{ col, row }];
						if (building.type == BuildingType::None || building.type == BuildingType::Farmland || building.edgeId < 0) continue;
						const Vec2 position = cellCenterXZ(Point{ chunkX, chunkY }, col, row) + Vec2{ building.offsetX, building.offsetZ };
						EdgeProjection projection;
						if (!projectPointToEdgeXZ(m_network, building.edgeId, position, projection)) continue;
						const auto curve = m_network.getBezier(building.edgeId);
						if (!curve) continue;
						const double lateral = (position - projection.position).dot(projection.right);
						const double along = projection.edgeT * curve->totalLength;
						sides[static_cast<int64>(building.edgeId) * 2 + (lateral >= 0 ? 1 : 0)] << Front{ along, lateral, position, building, { chunkX, chunkY }, { col, row } };
					}
				}
			}
		}
		for (auto& [key, fronts] : sides)
		{
			const int edgeId = static_cast<int>(key / 2);
			const auto* edge = m_network.getEdge(edgeId);
			const auto curve = m_network.getBezier(edgeId);
			if (!edge || !curve || !edge->hasRoadLanes() || edge->useElevation || edge->tunnel || edge->roadType == RoadType::Expressway) continue;
			fronts.sort_by([](const Front& a, const Front& b) { return a.along < b.along; });
			// 町なかの住宅・店舗・事務所・集合住宅の並びだけを詰める。駐車場・公園・工場・大型施設の脇は空けておく。
			const auto streetFront = [](BuildingType type)
			{
				return (isResidentialBuildingType(type) && type != BuildingType::RuralHouse && type != BuildingType::VillageHouse)
					|| type == BuildingType::Shop || type == BuildingType::Office;
			};
			const auto zoneAt = [&](Vec2 point) -> Optional<ZoneType>
			{
				Point coord; int col = 0, row = 0;
				worldToZoneCell(static_cast<float>(point.x), static_cast<float>(point.y), coord, col, row);
				const Chunk* chunk = m_world.getChunk(coord);
				return chunk ? Optional<ZoneType>{ chunk->zoneMap[{ col, row }] } : none;
			};
			const auto pointAt = [&](double along, double lateral)
			{
				const float t = curve->tFromArcLength(static_cast<float>(Clamp(along, 0.0, static_cast<double>(curve->totalLength))));
				const Vec3 point = curve->evaluate(t);
				const Vec3 right = tangentToRight(curve->tangent(t));
				return std::pair{ Vec2{ point.x, point.z } + Vec2{ right.x, right.z } * lateral, t };
			};
			// 駅前は実際の棟幅を積み上げ、均等割りの端数を小間口の店が入る幅にまとめる。
			const bool stationRow = access.metres(*edge, edge->length * .5) < 400.;
			const auto urbanFront = [](BuildingType type)
			{
				return type == BuildingType::Shop || type == BuildingType::Office || type == BuildingType::NarrowShop
					|| type == BuildingType::MidApartment || type == BuildingType::HighApartment;
			};
			constexpr double kJoint = .14;
			const double shopWidth = buildingFootprintXZ(BuildingType::NarrowShop);
			for (size_t i = 1; stationRow && i < fronts.size(); ++i)
			{
				const Front& previous = fronts[i - 1];
				auto& current = fronts[i];
				if (!urbanFront(previous.building.type) || !urbanFront(current.building.type)) { continue; }
				const double half = buildingFootprintXZ(current.building.type) * .5;
				const double start = previous.along + buildingFootprintXZ(previous.building.type) * .5;
				const double gap = current.along - half - start;
				// 既存の路地やまとまった空き地を横切らない。小さな隙間だけを前の棟に寄せる。
				if (gap <= kJoint || gap > buildingFootprintXZ(BuildingType::Shop) || Abs(current.lateral - previous.lateral) > 3.5) { continue; }
				const double narrowSpan = shopWidth + kJoint * 2 + .02;
				const bool keepShop = gap >= narrowSpan && zoneAt((current.position + previous.position) * .5) == ZoneType::Commercial;
				if (!keepShop && gap >= narrowSpan) { continue; }
				const double arc = start + (keepShop ? narrowSpan : kJoint) + half;
				const auto [position, t] = pointAt(arc, current.lateral);
				const Vec2 offset = position - cellCenterXZ(current.coord, current.cell.x, current.cell.y);
				if (Max(Abs(offset.x), Abs(offset.y)) > 24.) { continue; }
				Building moved = current.building;
				const Vec3 right = tangentToRight(curve->tangent(t));
				moved.angle = static_cast<float>(Atan2(-right.x * current.lateral, right.z * current.lateral));
				moved.offsetX = static_cast<float>(offset.x); moved.offsetZ = static_cast<float>(offset.y);
				moved.edgeT = static_cast<float>(arc / curve->totalLength);
				if (!isBuildableFootprint(moved, position)
					|| overlapsExistingBuilding(m_world, current.coord, current.cell.x, current.cell.y,
						position.x, position.y, static_cast<float>(half), moved.angle, .04f, true)) { continue; }
				current.along = arc; current.position = position; current.building = moved;
				auto* chunk = m_world.getChunk(current.coord);
				chunk->buildingGrid[current.cell] = moved;
				chunk->markMeshDirty();
			}
			// 区間 [from, to] の間口に、同じ種類の建物を等間隔で入るだけ並べる。
			const auto fillSpan = [&](double from, double to, double lateral, float angle)
			{
				const auto middleZone = zoneAt(pointAt((from + to) * .5, lateral).first);
				if (!middleZone) { return; }
				const bool commercial = *middleZone == ZoneType::Commercial;
				const bool narrow = stationRow && commercial && to - from < buildingFootprintXZ(BuildingType::Shop) + 2 * kShopSideGap;
				const BuildingType gapType = narrow ? BuildingType::NarrowShop : commercial ? BuildingType::Shop : BuildingType::Detached;
				const double sideGap = narrow ? kJoint : commercial ? kShopSideGap : kSideGap;
				if (narrow)
				{
					// 奥行きの浅い棟も、店先は隣と同じ歩道際まで出す。
					const auto range = RoadGeometry::structuralRangeAt(*edge, static_cast<float>((from + to) * .5 / curve->totalLength));
					if (!range.valid) { return; }
					const double offset = shopWidth * .5 + GenerationSettings::get().urbanFabric_downtownSetback;
					lateral = lateral < 0 ? range.left - offset : range.right + offset;
				}
				const double width = buildingFootprintXZ(gapType);
				const int count = static_cast<int>(Floor((to - from - sideGap) / (width + sideGap)));
				if (count <= 0) { ++gapNarrow; return; }
				const double pitch = (to - from) / count;
				for (int index = 0; index < count; ++index)
				{
					const auto [position, t] = pointAt(from + pitch * (index + .5), lateral);
					const int si = nearestSettlementIndex(m_districts, static_cast<float>(position.x), static_cast<float>(position.y));
					if (si < 0) continue;
					const auto& settlement = m_districts[si];
					if (settlement.plan.scale > 1 || settlement.plan.origin == UrbanMorphology::Origin::Rural) continue;
					const uint32 hash = settlementCellHash(m_seed ^ 0x6A7F01C3ULL, si, static_cast<int>(Floor(position.x / 4.0)), static_cast<int>(Floor(position.y / 4.0)));
					if (!narrow && (hash % 1000u) >= kGapFillPerMille) continue;
					Building house;
					house.type = gapType;
					house.angle = angle;
					house.edgeId = edgeId;
					house.edgeT = t;
					// 位置の区画が埋まっていれば、隣接する空き区画へ格納する。
					Point coord; int col = 0, row = 0;
					worldToZoneCell(static_cast<float>(position.x), static_cast<float>(position.y), coord, col, row);
					Chunk* chunk = m_world.getChunk(coord);
					if (!chunk) continue;
					const ZoneType zone = chunk->zoneMap[{ col, row }];
					if (zone != ZoneType::Residential && zone != ZoneType::LowResidential && zone != ZoneType::Commercial) continue;
					Optional<Point> storage;
					double nearest = Math::Inf;
					for (int dz = -1; dz <= 1; ++dz) for (int dx = -1; dx <= 1; ++dx)
					{
						const int nx = col + dx, nz = row + dz;
						if (!InRange(nx, 0, ZONE_CELLS - 1) || !InRange(nz, 0, ZONE_CELLS - 1) || chunk->buildingGrid[{ nx, nz }].type != BuildingType::None) continue;
						// 敷地は格納先の区画の用途地域から作るため、格納先も市街地の区画に限る。
						const ZoneType storageZone = chunk->zoneMap[{ nx, nz }];
						if (storageZone != ZoneType::Residential && storageZone != ZoneType::LowResidential && storageZone != ZoneType::Commercial) continue;
						const double distance = cellCenterXZ(coord, nx, nz).distanceFrom(position);
						if (distance < nearest) { nearest = distance; storage = Point{ nx, nz }; }
					}
					if (!storage) { ++gapStorage; continue; }
					const Vec2 cellCenter = cellCenterXZ(coord, storage->x, storage->y);
					house.offsetX = static_cast<float>(position.x - cellCenter.x);
					house.offsetZ = static_cast<float>(position.y - cellCenter.y);
					if (!isBuildableFootprint(house, position)) { ++gapGround; continue; }
					const float minimumSetback = Max(GenerationSettings::get().development_minimumRoadSetback, setbackFromRoadByModel(house.type, coord.x * ZONE_CELLS + col, coord.y * ZONE_CELLS + row) * GenerationSettings::get().development_modelSetbackFraction);
					if (!hasRoadClearance(m_network, edgeId, position, static_cast<float>(width * .5), minimumSetback)) { ++rejectedClearance; ++gapRoad; continue; }
					if (overlapsExistingBuilding(m_world, coord, storage->x, storage->y, static_cast<float>(position.x), static_cast<float>(position.y), static_cast<float>(width * .5), house.angle, narrow ? .04f : ParcelGeometry::kPlacementNeighborClearance)) { ++rejectedNeighbor; ++gapNeighbor; continue; }
					chunk->buildingGrid[{ storage->x, storage->y }] = house;
					chunk->markMeshDirty();
					++gapPlaced;
				}
			};
			for (size_t i = 0; i + 1 < fronts.size(); ++i)
			{
				const Front& first = fronts[i];
				const Front& second = fronts[i + 1];
				if (!streetFront(first.building.type) || !streetFront(second.building.type)) { ++gapOtherUse; continue; }
				fillSpan(first.along + buildingFootprintXZ(first.building.type) * .5, second.along - buildingFootprintXZ(second.building.type) * .5,
					(first.lateral + second.lateral) * .5, first.building.angle);
			}
			// 並びの両端から交差点の手前までも、角地の離隔を残して詰める。
			if (!fronts.isEmpty())
			{
				const double corner = GenerationSettings::get().development_cornerSetback;
				const Front& head = fronts.front();
				const Front& tail = fronts.back();
				if (streetFront(head.building.type))
				{
					fillSpan(edge->cutoffA + corner, head.along - buildingFootprintXZ(head.building.type) * .5, head.lateral, head.building.angle);
				}
				if (streetFront(tail.building.type))
				{
					fillSpan(tail.along + buildingFootprintXZ(tail.building.type) * .5, curve->totalLength - edge->cutoffB - corner, tail.lateral, tail.building.angle);
				}
			}
		}
	}
	DebugLog::print(U"[FrontageGaps] placed={} otherUse={} narrow={} noStorage={} ground={} road={} neighbor={}"_fmt(gapPlaced, gapOtherUse, gapNarrow, gapStorage, gapGround, gapRoad, gapNeighbor));

	int blockCount=0,emptyBefore=0,blockInfill=0,emptyAfter=0,greenTrafficIslands=0,unbuildablePockets=0,transportCoveredFaces=0,fineFrontageCandidates=0,fineFrontageInfill=0,refinedPocketInfill=0,parkingOccupiedFaces=0;
	JSON unfilledBlocks; Array<StreetBlocks::Block> unresolvedFaces;
	const auto blocks=StreetBlocks::collect(m_network);
	for (const auto& block : blocks)
	{
		const MapGenerator::Settlement* town=nullptr;
		for (const auto& candidate : m_districts)
		{
			if (!candidate.plan.ready || candidate.plan.frontageRoads) { continue; }
			bool within=true;
			for (const Vec2 point : block.outline)
			{
				const Vec2 local=planLocal(candidate,point);
				if (Abs(local.x)>candidate.plan.halfExtent.x+1 || Abs(local.y)>candidate.plan.halfExtent.y+1) { within=false; break; }
			}
			if (within) { town=&candidate; break; }
		}
		if (!town || UrbanMorphology::isReservedGreen(town->plan,planLocal(*town,block.center))
			|| !UrbanMorphology::inCore(town->plan,planLocal(*town,block.center))) { continue; }
		++blockCount; bool occupied=false,parkingOccupied=false;
		Point lowChunk,highChunk; int lowX,lowZ,highX,highZ;
		worldToZoneCell(static_cast<float>(block.bounds.x),static_cast<float>(block.bounds.y),lowChunk,lowX,lowZ);
		worldToZoneCell(static_cast<float>(block.bounds.x+block.bounds.w),static_cast<float>(block.bounds.y+block.bounds.h),highChunk,highX,highZ);
		for (int globalZ=lowChunk.y*ZONE_CELLS+lowZ;globalZ<=highChunk.y*ZONE_CELLS+highZ && !occupied;++globalZ)
		{
			for (int globalX=lowChunk.x*ZONE_CELLS+lowX;globalX<=highChunk.x*ZONE_CELLS+highX;++globalX)
			{
				const Point coord{globalX/ZONE_CELLS,globalZ/ZONE_CELLS}; const int col=globalX%ZONE_CELLS,row=globalZ%ZONE_CELLS;
				const Chunk* chunk=m_world.getChunk(coord); if (!chunk) { continue; }
				const auto& building=chunk->buildingGrid[{col,row}];
				if (building.type!=BuildingType::None && building.type!=BuildingType::Farmland
					&& block.contains(cellCenterXZ(coord,col,row)+Vec2{building.offsetX,building.offsetZ}))
				{
					if (building.type==BuildingType::Parking) { parkingOccupied=true; }
					else { occupied=true; break; }
				}
			}
		}
		if (occupied) { continue; }
		// Parking is developed land, counted separately from roof/building coverage.
		// The final site validator still checks its road access, parcel and clearances.
		if (parkingOccupied) { ++parkingOccupiedFaces; continue; }
		++emptyBefore; int tried=0,terrainFailures=0,neighborOverlaps=0,sampledPositions=0,outsideFace=0,storageBusy=0,shortEdges=0; const int roadBefore=rejectedRoad,slopeBefore=rejectedSlope;
		// Retry only unresolved faces; continuous fitted pieces share their frontage.
		for (int detailPass=0;detailPass<StreetBlocks::kFrontagePassCount && !occupied;++detailPass)
		{
			for (const int edgeId : block.edges)
			{
				if (occupied) { break; }
				const auto* edge=m_network.getEdge(edgeId); const auto curve=m_network.getBezier(edgeId);
				shortEdges+=detailPass==0 && curve->totalLength<=edge->cutoffA+edge->cutoffB+18;
				const auto sampling=StreetBlocks::frontageSampling(m_network,edgeId,detailPass);
				for (float arc=static_cast<float>(sampling.span.x);arc<sampling.span.y && !occupied;arc+=sampling.arcStep)
				{
					const float fraction=arc/curve->totalLength;
					const auto range=RoadGeometry::structuralRangeAt(*edge,fraction);
					const Vec3 point=curve->positionAt(arc),right=tangentToRight(curve->tangentAt(arc));
					for (const int side : {-1,1})
					for (double setback=sampling.firstSetback;setback<=sampling.lastSetback && !occupied;setback+=StreetBlocks::FrontageSampling::kSetbackStep)
					{
						const Vec2 direction{right.x*side,right.z*side};
						const double outer=side<0 ? -range.left : range.right;
						const bool civic=town->plan.civic && town->plan.civic->contains(planLocal(*town,block.center));
						Building building=InitialBuilding::spawn(ZoneType::LowResidential,town->kind,0,static_cast<uint32>(edgeId));
						building.type=civic ? BuildingType::PublicFacility : BuildingType::Detached;
						const float half=buildingFootprintXZ(building.type)*.5f;
						const Vec2 position=Vec2{point.x,point.z}+direction*(outer+half+setback);
						++sampledPositions; fineFrontageCandidates+=detailPass>0;
						if (!block.contains(position)) { ++outsideFace; continue; }
						Point coord; int col,row; worldToZoneCell(static_cast<float>(position.x),static_cast<float>(position.y),coord,col,row);
						Chunk* chunk=m_world.getChunk(coord); if (!chunk || chunk->buildingGrid[{col,row}].type!=BuildingType::None) { ++storageBusy; continue; }
						const Vec2 cell=cellCenterXZ(coord,col,row);
						building.angle=static_cast<float>(std::atan2(-direction.x,direction.y)); building.edgeId=edgeId; building.edgeT=curve->tFromArcLength(arc);
						building.offsetX=static_cast<float>(position.x-cell.x); building.offsetZ=static_cast<float>(position.y-cell.y); ++tried;
						if (!isBuildableFootprint(building,position,GenerationSettings::get().development_maximumSuburbanRelief)) { ++terrainFailures; continue; }
						if (overlapsExistingBuilding(m_world,coord,col,row,static_cast<float>(position.x),static_cast<float>(position.y),half,building.angle)) { ++neighborOverlaps; continue; }
						chunk->buildingGrid[{col,row}]=building; chunk->zoneMap[{col,row}]=civic ? ZoneType::Residential : ZoneType::LowResidential; chunk->markMeshDirty();
						++blockInfill; fineFrontageInfill+=detailPass>0; refinedPocketInfill+=detailPass==2; occupied=true; break;
					}
				}
			}
		}
		// 道路沿いの標本は0.5m刻みでも、角地に挟まれた数m²の建築可能域をすり抜けることがある。
		// 住宅の敷地（正方形）の向きごとに、中心が置ける厳密な領域を道路帯とのミンコフスキー和で求めて置く。
		// どの向きでも領域が空なら、この街区に住宅が建たないことの証明になる。
		int regionPlacements=0; bool squareImpossible=false;
		if (!occupied && rejectedSlope==slopeBefore && !(town->plan.civic && town->plan.civic->contains(planLocal(*town,block.center))))
		{
			const double half=buildingFootprintXZ(BuildingType::Detached)*.5+GenerationSettings::get().development_footprintMargin;
			// 正方形は90度で一周する。2度刻みの区間から始め、厳密に置けず否定もできない区間だけを二分する。
			struct Interval { double start, width; int depth; };
			constexpr int kAngleSteps=45, kMaximumDepth=6;
			Array<Interval> pending;
			for (int step=0;step<kAngleSteps;++step) { pending << Interval{step*Math::HalfPi/kAngleSteps,Math::HalfPi/kAngleSteps,0}; }
			bool unresolved=false,unknown=false;
			// 領域の計算は向きごとに独立しているので、次に調べる区間の分もまとめて並列に求めておく。
			struct Regions { Optional<Array<s3d::Polygon>> bound, exact; };
			std::map<std::pair<double,double>,Regions> regions;
			const auto computeAhead=[&]
			{
				constexpr size_t kLookahead=24;
				Array<std::pair<Interval,Regions>> jobs;
				for (size_t i=pending.size();i>0 && jobs.size()<kLookahead;--i)
				{
					const Interval& next=pending[i-1];
					if (!regions.contains({next.start,next.width})) { jobs.emplace_back(next,Regions{}); }
				}
				ParallelJobs::run(static_cast<int>(jobs.size()),[&](int job)
				{
					auto& [next,result]=jobs[job];
					const double angle=next.start+next.width*.5;
					const double shrink=1.0/(Math::Cos(next.width*.5)+Math::Sin(next.width*.5));
					result.bound=StreetBlocks::freeCenterRegions(m_network,block,half*shrink,&roadIndex,angle);
					if (result.bound && !result.bound->isEmpty()) { result.exact=StreetBlocks::freeCenterRegions(m_network,block,half,&roadIndex,angle); }
				});
				for (auto& [next,result] : jobs) { regions.emplace(std::pair{next.start,next.width},std::move(result)); }
			};
			while (!pending.isEmpty() && !occupied && !unknown)
			{
				if (!regions.contains({pending.back().start,pending.back().width})) { computeAhead(); }
				const Interval interval=pending.back(); pending.pop_back();
				const double angle=interval.start+interval.width*.5;
				// 区間内のどの向きの正方形も、区間中央の向きで半辺を縮めた正方形を含む。bound はその縮めた正方形の領域。
				const auto& [bound,exact]=regions.at({interval.start,interval.width});
				if (!bound) { unknown=true; break; }
				if (bound->isEmpty()) { continue; }
				if (!exact) { unknown=true; break; }
				if (exact->isEmpty())
				{
					if (interval.depth<kMaximumDepth)
					{
						pending << Interval{interval.start,interval.width*.5,interval.depth+1} << Interval{interval.start+interval.width*.5,interval.width*.5,interval.depth+1};
					}
					else { unresolved=true; }
					continue;
				}
				for (const auto& region : *exact)
				{
					if (occupied || region.area()<=0) { continue; }
					Array<Vec2> points{region.centroid()};
					for (const Vec2 vertex : region.outer()) { points << region.centroid().lerp(vertex,.5); }
					for (const Vec2 position : points)
					{
						if (occupied || !block.contains(position) || !region.contains(position)) { continue; }
						// 最も近い街区の辺の道路へ接道させ、正方形の4つの向きのうち道路を向くものを選ぶ。
						int edgeId=-1; float edgeT=0; double nearest=Math::Inf; Vec2 roadPoint{0,0};
						for (const int id : block.edges)
						{
							const auto curve=m_network.getBezier(id); if (!curve) { continue; }
							constexpr int kSamples=48;
							for (int i=0;i<=kSamples;++i)
							{
								const float t=static_cast<float>(i)/kSamples; const Vec3 p=curve->evaluate(t);
								const double distance=Vec2{p.x,p.z}.distanceFrom(position);
								if (distance<nearest) { nearest=distance; edgeId=id; edgeT=t; roadPoint={p.x,p.z}; }
							}
						}
						if (edgeId<0) { continue; }
						Point coord; int col,row; worldToZoneCell(static_cast<float>(position.x),static_cast<float>(position.y),coord,col,row);
						Chunk* chunk=m_world.getChunk(coord); if (!chunk || chunk->buildingGrid[{col,row}].type!=BuildingType::None) { continue; }
						const Vec2 direction=(position-roadPoint).normalized();
						const double facing=std::atan2(-direction.x,direction.y);
						// ParcelGeometry の向きは building.angle と同じ定義。facing に最も近い angle+k·90度 を使う。
						double bestAngle=angle,bestTurn=Math::Inf;
						for (int quarter=0;quarter<4;++quarter)
						{
							const double candidate=angle+quarter*Math::HalfPi;
							const double turn=Abs(std::remainder(candidate-facing,Math::TwoPi));
							if (turn<bestTurn) { bestTurn=turn; bestAngle=candidate; }
						}
						Building building=InitialBuilding::spawn(ZoneType::LowResidential,town->kind,0,static_cast<uint32>(edgeId));
						building.type=BuildingType::Detached; building.angle=static_cast<float>(bestAngle);
						const Vec2 cell=cellCenterXZ(coord,col,row);
						building.edgeId=edgeId; building.edgeT=edgeT;
						building.offsetX=static_cast<float>(position.x-cell.x); building.offsetZ=static_cast<float>(position.y-cell.y);
						if (!isBuildableFootprint(building,position,GenerationSettings::get().development_maximumSuburbanRelief)) { continue; }
						if (overlapsExistingBuilding(m_world,coord,col,row,static_cast<float>(position.x),static_cast<float>(position.y),buildingFootprintXZ(building.type)*.5f,building.angle)) { continue; }
						chunk->buildingGrid[{col,row}]=building; chunk->zoneMap[{col,row}]=ZoneType::LowResidential; chunk->markMeshDirty();
						++blockInfill; ++regionPlacements; occupied=true;
					}
				}
				// 幾何的には置けるのに、地形・緑地・隣家の条件で置けなかった。建たない証明にはならない。
				unresolved|=!occupied;
			}
			squareImpossible=!occupied && !unknown && !unresolved;
		}
		if (regionPlacements>0) { DBG_LOG(U"[RegionInfill] center=({}, {}) placements={}"_fmt(block.center.x,block.center.y,regionPlacements)); }
		if (occupied) { continue; }
		// 隣の敷地の建物が街区へ張り出して全候補を塞いでいる場合は、既に建て込んだ街区とみなす。
		if (!occupied && tried>0 && neighborOverlaps==tried) { continue; }
		if (!occupied)
		{
			// Older/modern street seams can enclose courts narrower than the smallest home.
			// Prove the lack of any footprint center geometrically; a missed cell or failed
			// sampled placement alone must not exempt genuinely developable empty land.
			const double requiredCenterRadius=buildingFootprintXZ(BuildingType::Detached)*.5
				+GenerationSettings::get().development_footprintMargin;
			const auto centerArea=StreetBlocks::freeCenterArea(m_network,block,requiredCenterRadius,&roadIndex);
			if (((centerArea && *centerArea==0.0) || squareImpossible) && rejectedSlope==slopeBefore)
			{
				const auto openArea=StreetBlocks::freeCenterArea(m_network,block,0,&roadIndex);
				if (openArea)
				{
					for (int globalZ=lowChunk.y*ZONE_CELLS+lowZ;globalZ<=highChunk.y*ZONE_CELLS+highZ;++globalZ)
					for (int globalX=lowChunk.x*ZONE_CELLS+lowX;globalX<=highChunk.x*ZONE_CELLS+highX;++globalX)
					{
						const Point coord{globalX/ZONE_CELLS,globalZ/ZONE_CELLS};
						const int col=globalX%ZONE_CELLS,row=globalZ%ZONE_CELLS;
						Chunk* chunk=m_world.getChunk(coord);
						if (!chunk || !block.contains(cellCenterXZ(coord,col,row)) || chunk->buildingGrid[{col,row}].type!=BuildingType::None) { continue; }
						chunk->zoneMap[{col,row}]=ZoneType::Unzoned; chunk->markMeshDirty();
					}
					if (*openArea>0.0) { ++unbuildablePockets; } else { ++transportCoveredFaces; }
					DBG_LOG(U"[UnbuildableStreetFace] center=({}, {}) area={} openArea={} centerArea={} squareProof={}"_fmt(block.center.x,block.center.y,block.area,*openArea,centerArea.value_or(-1),squareImpossible));
					continue;
				}
			}
			JSON unfilled; unfilled[U"area"]=block.area; unfilled[U"center"]=Array<double>{block.center.x,block.center.y};
			unfilled[U"tried"]=tried; unfilled[U"sampledPositions"]=sampledPositions; unfilled[U"outsideFace"]=outsideFace;
			unfilled[U"storageBusy"]=storageBusy; unfilled[U"shortEdges"]=shortEdges; unfilled[U"neighborOverlaps"]=neighborOverlaps;
			unfilled[U"terrainFailures"]=terrainFailures; unfilled[U"roadFailures"]=rejectedRoad-roadBefore; unfilled[U"slopeFailures"]=rejectedSlope-slopeBefore;
			unfilled[U"requiredCenterRadius"]=requiredCenterRadius;
			unfilled[U"centerAreaKnown"]=centerArea.has_value(); if (centerArea) { unfilled[U"centerArea"]=*centerArea; }
			for (const Vec2 point : block.outline) { unfilled[U"outline"].push_back(Array<double>{point.x,point.y}); }
			for (const int id : block.edges)
			{
				const auto* edge=m_network.getEdge(id); const auto curve=m_network.getBezier(id);
				JSON boundary; boundary[U"id"]=id; boundary[U"length"]=curve->totalLength; boundary[U"cutoffA"]=edge->cutoffA; boundary[U"cutoffB"]=edge->cutoffB;
				boundary[U"width"]=RoadGeometry::structuralWidth(*edge); boundary[U"degreeA"]=m_network.getNode(edge->nodeA)->attachments.size(); boundary[U"degreeB"]=m_network.getNode(edge->nodeB)->attachments.size();
				unfilled[U"boundaries"].push_back(boundary);
			}
			int offsetOccupants=0;
			const int padding=static_cast<int>(Ceil(maximumBuildingFootprint()/16.0))+2;
			for (int z=lowChunk.y*ZONE_CELLS+lowZ-padding;z<=highChunk.y*ZONE_CELLS+highZ+padding;++z)
			for (int x=lowChunk.x*ZONE_CELLS+lowX-padding;x<=highChunk.x*ZONE_CELLS+highX+padding;++x)
			{
				if (x<0 || z<0) { continue; }
				const Point coord{x/ZONE_CELLS,z/ZONE_CELLS}; const int col=x%ZONE_CELLS,row=z%ZONE_CELLS;
				const auto* chunk=m_world.getChunk(coord); if (!chunk) { continue; }
				const auto& building=chunk->buildingGrid[{col,row}];
				if (building.type==BuildingType::None || building.type==BuildingType::Farmland || building.type==BuildingType::Parking) { continue; }
				const Vec2 actual=cellCenterXZ(coord,col,row)+Vec2{building.offsetX,building.offsetZ};
				if (block.contains(actual))
				{
					++offsetOccupants;
					unfilled[U"offsetOccupants"].push_back(Array<double>{actual.x,actual.y,static_cast<double>(x),static_cast<double>(z)});
				}
			}
			unfilled[U"offsetOccupantCount"]=offsetOccupants;
			unfilledBlocks.push_back(unfilled); unresolvedFaces << block;
			++emptyAfter;
			DBG_LOG(U"[EmptyBlock] center=({}, {}) area={} tried={} footprintRejected={} road={} slope={}"_fmt(block.center.x,block.center.y,block.area,tried,terrainFailures,rejectedRoad-roadBefore,rejectedSlope-slopeBefore));
		}
	}
	DBG_LOG(U"[BlockCoverage] blocks={} emptyBefore={} infill={} greenIslands={} emptyAfter={}"_fmt(blockCount,emptyBefore,blockInfill,greenTrafficIslands,emptyAfter));
	int downtownInfill = 0, downtownParking = 0, narrowShops = 0;
	const Stopwatch downtownTimer{ StartImmediately::Yes };
	{
		// 16mセルの代表点だけでは、斜めの街路に面した間口が空き地のまま残る。中心街は街路に沿って細かく探し、建物か時間貸し駐車場で埋める。
		constexpr double kMinimumIntensity = .35;
		constexpr float kArcStep = 2.0f;
		constexpr double kSetback = 1.3;
		constexpr double kCornerSetback = 3.2;
		constexpr uint32 kParkingPercent = 20;
		for (const auto& block : blocks)
		{
			const MapGenerator::Settlement* town = nullptr;
			for (const auto& candidate : m_districts)
			{
				const bool plannedStation = candidate.plan.origin == UrbanMorphology::Origin::Planned && candidate.plan.station;
				if (!candidate.plan.ready || (candidate.plan.scale != 0 && !plannedStation)) { continue; }
				const Vec2 local = planLocal(candidate, block.center);
				if (Abs(local.x) <= candidate.plan.halfExtent.x && Abs(local.y) <= candidate.plan.halfExtent.y) { town = &candidate; break; }
			}
			if (!town) { continue; }
			const bool planned = town->plan.origin == UrbanMorphology::Origin::Planned;
			const bool downtown = !planned && UrbanMorphology::downtownIntensity(town->plan, planLocal(*town, block.center)) >= kMinimumIntensity;
			for (const int edgeId : block.edges)
			{
				const auto* edge = m_network.getEdge(edgeId); const auto curve = m_network.getBezier(edgeId);
				if (!edge || !curve || !StationAccess::isStreet(*edge) || edge->useElevation || edge->tunnel) { continue; }
				// 中心街以外でも、駅から徒歩圏内の通りは小さな間口を活用する。
				if (!downtown && ((!planned && town->plan.structure == UrbanStructure::Type::None)
					|| access.metres(*edge, edge->length * .5) >= 400)) { continue; }
				const Vec2 span = StreetBlocks::frontageSpan(m_network, edgeId);
				// 交差点の際まで間口として使う。角地の建物は、隅切りの歩道にかからないよう両方の道から離す。
				for (float arc = kArcStep; arc < curve->totalLength; arc += kArcStep)
				{
					const bool corner = arc < span.x || arc >= span.y;
					const Vec3 point = curve->positionAt(arc), right = tangentToRight(curve->tangentAt(arc));
					const auto range = RoadGeometry::structuralRangeAt(*edge, arc / curve->totalLength); if (!range.valid) { continue; }
					for (const int side : { -1, 1 })
					{
						const Vec2 direction{ right.x * side, right.z * side };
						const double outer = side < 0 ? -range.left : range.right;
						const uint32 hash = settlementCellHash(m_seed ^ 0x51D7A3C9ULL, edgeId, static_cast<int>(arc / kArcStep), side);
						Building building = InitialBuilding::spawn(ZoneType::Commercial, town->kind, 0, hash);
						const Vec2 site = Vec2{ point.x, point.z } + direction * (outer + 8);
						const Vec2 local = planLocal(*town, site);
						const StreetUse street = streetUse(town->plan, local, *edge, access.metres(*edge, arc));
						if (!downtown && street == StreetUse::Default) { continue; }
						InitialBuilding::applySettlementContext(building, *town, site, hash);
						if (street != StreetUse::Default) { applyStreetUse(building, *town, site, *edge, street, hash); }
						if (building.type == BuildingType::None || building.type == BuildingType::Farmland) { continue; }
						const bool mainStreet = street == StreetUse::Shopping;
						const bool nearStation = town->plan.scale == 0 && access.metres(*edge,arc) < 320.;
						const bool shopFront = mainStreet || (nearStation && downtown);
						if (shopFront && isResidentialBuildingType(building.type))
						{
							building.type = (hash & 3u) ? BuildingType::Shop : BuildingType::Office;
						}
						if ((hash >> 11) % 100u < (mainStreet ? 4u : kParkingPercent)) { building.type = BuildingType::Parking; }
						// 間口が足りない区画には、一回り小さい建物を順に試す。
						const bool housing = street != StreetUse::Shopping && UrbanMorphology::sample(town->plan, local).district == UrbanMorphology::District::Housing;
						const bool narrow = !shopFront && housing && street == StreetUse::Lane;
						for (const BuildingType type : { building.type, narrow ? BuildingType::UrbanHousePair : BuildingType::Shop,
							shopFront || (!housing && downtown) ? BuildingType::NarrowShop :
								narrow ? BuildingType::Detached : BuildingType::UrbanHousePair })
						{
							// 駅前や商店街の間口には、戸建てを建てない。
							if (!housing && (type == BuildingType::UrbanHousePair || type == BuildingType::Detached)) { continue; }
							building.type = type;
							const float half = buildingFootprintXZ(type) * .5f;
							const double setback = corner ? kCornerSetback : (shopFront ? GenerationSettings::get().urbanFabric_downtownSetback : kSetback);
							const Vec2 position = Vec2{ point.x, point.z } + direction * (outer + half + setback);
							if (!block.contains(position)) { continue; }
							// 1マスに1棟しか記録できないので、真下のマスが埋まっていれば隣の空いたマスに記録し、建物は間口どおりに詰めて建てる。
							Point coord{ 0, 0 }; int col = -1, row = -1; Chunk* chunk = nullptr; double nearest = Math::Inf;
							for (const Point offset : step(Point{ -1, -1 }, Size{ 3, 3 }))
							{
								constexpr double kCell = static_cast<double>(CHUNK_SIZE) / ZONE_CELLS;
								Point cellCoord; int cellCol, cellRow;
								worldToZoneCell(static_cast<float>(position.x + offset.x * kCell), static_cast<float>(position.y + offset.y * kCell), cellCoord, cellCol, cellRow);
								Chunk* candidate = m_world.getChunk(cellCoord);
								if (!candidate || candidate->buildingGrid[{ cellCol, cellRow }].type != BuildingType::None) { continue; }
								const ZoneType zone = candidate->zoneMap[{ cellCol, cellRow }];
								if (zone != ZoneType::Commercial && zone != ZoneType::Residential && zone != ZoneType::LowResidential) { continue; }
								const double distance = cellCenterXZ(cellCoord, cellCol, cellRow).distanceFromSq(position);
								if (distance < nearest) { nearest = distance; coord = cellCoord; col = cellCol; row = cellRow; chunk = candidate; }
							}
							if (!chunk) { continue; }
							const Vec2 cell = cellCenterXZ(coord, col, row);
							building.angle = static_cast<float>(std::atan2(-direction.x, direction.y)); building.edgeId = edgeId; building.edgeT = curve->tFromArcLength(arc);
							building.offsetX = static_cast<float>(position.x - cell.x); building.offsetZ = static_cast<float>(position.y - cell.y);
							if (overlapsExistingBuilding(m_world, coord, col, row, position.x, position.y, half, building.angle)) { continue; }
							if (!isBuildableFootprint(building, position)
								|| (corner && roadIndex.overlaps(ParcelGeometry::footprint(position, half + kCornerSetback - .2, building.angle)))) { continue; }
							if (!hasRoadClearance(m_network, edgeId, position, half, GenerationSettings::get().development_minimumRoadSetback)) { continue; }
							chunk->buildingGrid[{ col, row }] = building;
							if (type == BuildingType::NarrowShop) { ++narrowShops; }
							if (type == BuildingType::NarrowShop || type == BuildingType::Shop || type == BuildingType::Office || type == BuildingType::Parking) { chunk->zoneMap[{ col, row }] = ZoneType::Commercial; }
							chunk->markMeshDirty(); ++downtownInfill; downtownParking += type == BuildingType::Parking;
							break;
						}
					}
				}
			}
		}
	}
	DebugLog::print(U"[DowntownInfill] placed={} parking={} narrowShops={} elapsedMs={:.0f}"_fmt(downtownInfill, downtownParking, narrowShops, downtownTimer.msF()));
	// 中心街の残間口を実測する。小さな余りは隣棟に振り分け、1軒以上入る間口は細い店舗に分ける。
	{
		struct Front
		{
			Point coord, cell;
			double arc, half, setback;
			BuildingType type;
		};
		HashTable<int64, Array<Front>> rows;
		for (const Point coord : step(Size{WORLD_CHUNKS,WORLD_CHUNKS}))
		{
			const auto* chunk=m_world.getChunk(coord);
			if (!chunk) { continue; }
			for (const Point cell : step(Size{ZONE_CELLS,ZONE_CELLS}))
			{
				const auto& b=chunk->buildingGrid[cell];
				if (b.type==BuildingType::None || b.type==BuildingType::Farmland) { continue; }
				const auto* edge=m_network.getEdge(b.edgeId);
				if (!edge || !StationAccess::isStreet(*edge) || edge->useElevation || edge->tunnel) { continue; }
				const Vec2 center=cellCenterXZ(coord,cell.x,cell.y)+Vec2{b.offsetX,b.offsetZ};
				if (access.metres(*edge,edge->length*b.edgeT)>500.)
				{
					const int town=nearestSettlementIndex(m_districts,static_cast<float>(center.x),static_cast<float>(center.y));
					if (town<0 || UrbanMorphology::downtownIntensity(m_districts[town].plan,planLocal(m_districts[town],center))<.45) { continue; }
				}
				EdgeProjection projection;
				if (!projectPointToEdgeXZ(m_network,b.edgeId,center,projection)) { continue; }
				const bool right=(center-projection.position).dot(projection.right)>=0;
				const double setback=projection.distance-roadOuterAt(*edge,projection,center)-b.depth()*.5;
				rows[static_cast<int64>(b.edgeId)*2+right] << Front{coord,cell,projection.edgeT*edge->length,b.frontage()*.5,setback,b.type};
			}
		}
		const auto shop = [](BuildingType type)
		{
			return type==BuildingType::Shop || type==BuildingType::Office || type==BuildingType::NarrowShop;
		};
		int infill=0, widened=0, deepened=0;
		constexpr double kJoint=.16, kMinimum=3.8;
		Array<int64> keys;
		for (const auto& [key,row] : rows) { if (row.any([&](const Front& f) { return shop(f.type); })) { keys << key; } }
		keys.sort();
		for (const int64 key : keys)
		{
			auto& row=rows.at(key);
			row.sort_by([](const Front& a,const Front& b) { return a.arc<b.arc; });
			const auto* edge=m_network.getEdge(static_cast<int>(key/2));
			const auto curve=m_network.getBezier(edge->id);
			const int side=(key&1) ? 1 : -1;
			const double start=frontageStart(m_network,*edge,edge->nodeA,0)+.7;
			const double end=curve->totalLength-frontageStart(m_network,*edge,edge->nodeB,0)-.7;
			const auto fit = [&](double arc, double width, double depth, double setback, const Front* existing)
			{
				const float distance=static_cast<float>(arc);
				const float t=distance/curve->totalLength;
				const auto range=RoadGeometry::structuralRangeAt(*edge,t);
				if (!range.valid) { return false; }
				const Vec2 dir=tangentToRight(curve->tangentAt(distance)).xz().normalized()*side;
				const Vec2 position=curve->positionAt(distance).xz()+dir*((side>0 ? range.right : -range.left)+setback+depth*.5);
				Point coord; int col,cellRow;
				worldToZoneCell(static_cast<float>(position.x),static_cast<float>(position.y),coord,col,cellRow);
				auto* chunk=m_world.getChunk(coord);
				if (!chunk) { return false; }
				Building b;
				if (existing)
				{
					coord=existing->coord; col=existing->cell.x; cellRow=existing->cell.y;
					chunk=m_world.getChunk(coord);
					b=chunk->buildingGrid[existing->cell];
				}
				else
				{
					if (chunk->zoneMap[{col,cellRow}]!=ZoneType::Commercial) { return false; }
					b.type=BuildingType::NarrowShop;
				}
				b.widthDm=static_cast<uint8>(Floor(width*10+.001));
				b.depthDm=static_cast<uint8>(Floor(depth*10+.001));
				b.angle=static_cast<float>(Atan2(-dir.x,dir.y));
				b.edgeId=edge->id; b.edgeT=t;
				if (!isBuildableFootprint(b,position) || overlapsExistingBuilding(m_world,coord,col,cellRow,
					position.x,position.y,b.frontage()*.5f,b.angle,.04f,existing!=nullptr,b.depth()*.5f)) { return false; }
				if (!existing) { return storeFrontage(m_world,coord,col,cellRow,position,b,true); }
				const Vec2 offset=position-cellCenterXZ(coord,col,cellRow);
				b.offsetX=static_cast<float>(offset.x); b.offsetZ=static_cast<float>(offset.y);
				chunk->buildingGrid[existing->cell]=b;
				chunk->markMeshDirty();
				return true;
			};
			for (size_t i=0; i<row.size(); ++i)
			{
				const auto& f=row[i];
				if (!shop(f.type) || f.setback>4.) { continue; }
				const double left=f.arc-f.half-(i ? row[i-1].arc+row[i-1].half : start);
				const double right=(i+1<row.size() ? row[i+1].arc-row[i+1].half : end)-f.arc-f.half;
				const auto extra = [&](double gap, bool corner)
				{
					if (gap>=kMinimum+2*kJoint) { return 0.; }
					return Clamp((gap-kJoint)*(corner ? 1. : .5),0.,f.half*.3);
				};
				const double a=i && !shop(row[i-1].type) ? 0 : extra(left,i==0);
				const double b=i+1<row.size() && !shop(row[i+1].type) ? 0 : extra(right,i+1==row.size());
				const bool narrow=f.type==BuildingType::NarrowShop;
				if (a+b<.1 && !narrow) { continue; }
				const double original=buildingFootprintXZ(f.type);
				for (const double depth : {narrow ? 11.8 : original,9.2,7.6,original})
				{
					if (!narrow && depth!=original) { break; }
					if (!fit(f.arc+(b-a)*.5,f.half*2+a+b,depth,f.setback,&f)) { continue; }
					widened+=a+b>=.1; deepened+=depth>original;
					break;
				}
			}
			for (size_t i=0; i<=row.size(); ++i)
			{
				if ((i && !shop(row[i-1].type)) || (i<row.size() && !shop(row[i].type))) { continue; }
				const double from=i ? row[i-1].arc+row[i-1].half : start;
				const double to=i<row.size() ? row[i].arc-row[i].half : end;
				const double gap=to-from;
				if (gap<kMinimum+2*kJoint || gap>18.) { continue; }
				const int count=static_cast<int>(Ceil(gap/8.6));
				const double pitch=(gap-kJoint)/count;
				for (int unit=0;unit<count;++unit)
				{
					const double arc=from+kJoint+pitch*(unit+.5);
					for (const double depth : {12.,10.,8.,6.4})
					{
						if (!fit(arc,pitch-kJoint,depth,GenerationSettings::get().urbanFabric_downtownSetback,nullptr)) { continue; }
						++infill;
						break;
					}
				}
			}
		}
		DBG_LOG(U"[ShopFronts] infill={} widened={} deepened={}"_fmt(infill,widened,deepened));
	}
	int fieldCells = 0;
	for (int chunkY = 0; chunkY < WORLD_CHUNKS; ++chunkY)
	{
		for (int chunkX = 0; chunkX < WORLD_CHUNKS; ++chunkX)
		{
			Chunk* chunk = m_world.getChunk(Point{ chunkX, chunkY });
			if (!chunk) continue;
			bool changed = false;
			for (int row = 0; row < ZONE_CELLS; ++row)
			{
				for (int col = 0; col < ZONE_CELLS; ++col)
				{
					if (chunk->zoneMap[{ col, row }] != ZoneType::Agriculture) continue;
					Building& building = chunk->buildingGrid[{ col, row }];
					if (building.type != BuildingType::None) continue;
					const int globalGX = chunkX * ZONE_CELLS + col;
					const int globalGZ = chunkY * ZONE_CELLS + row;
					const uint32 hash = settlementCellHash(m_seed, 0, globalGX / 2, globalGZ / 2);
					if ((hash % 100u) >= GenerationSettings::get().development_farmOccupancyPercent) continue;
					++fieldCells;
				}
			}
			if (changed) chunk->markMeshDirty();
		}
	}
	refreshBuildingAnglesFromEdges();
	// 街区の奥は旗竿地の住宅で埋める。前面の住宅と同じ道路へ路地状敷地で接道する。
	int rearPlaced = 0;
	{
		constexpr double kRearGap = 1.2;
		struct FrontSite { Vec2 position; Building building; };
		Array<FrontSite> fronts;
		for (int chunkY = 0; chunkY < WORLD_CHUNKS; ++chunkY)
		{
			for (int chunkX = 0; chunkX < WORLD_CHUNKS; ++chunkX)
			{
				const Chunk* chunk = m_world.getChunk(Point{ chunkX, chunkY });
				if (!chunk) continue;
				for (int row = 0; row < ZONE_CELLS; ++row)
				{
					for (int col = 0; col < ZONE_CELLS; ++col)
					{
						const Building& building = chunk->buildingGrid[{ col, row }];
						if (building.type == BuildingType::None || building.type == BuildingType::Farmland) { continue; }
						const Vec2 center = cellCenterXZ({ chunkX, chunkY }, col, row) + Vec2{ building.offsetX, building.offsetZ };
						roadIndex.add(ParcelGeometry::rectangle(center, building.frontage()*.5, building.depth()*.5, building.angle));
						// 駅前の店舗・事務所の裏にも、小さな集合住宅や住宅が建て込む。
						const bool streetFront = isResidentialBuildingType(building.type) || building.type == BuildingType::Shop || building.type == BuildingType::Office;
						if (building.edgeId < 0 || !streetFront
							|| building.type == BuildingType::RuralHouse || building.type == BuildingType::VillageHouse) continue;
						fronts << FrontSite{ center, building };
					}
				}
			}
		}
		for (const auto& front : fronts)
		{
			const int si = nearestSettlementIndex(m_districts, static_cast<float>(front.position.x), static_cast<float>(front.position.y));
			if (si < 0) continue;
			const auto& settlement = m_districts[si];
			const bool planned = settlement.plan.origin == UrbanMorphology::Origin::Planned;
			if (settlement.plan.scale > 1 || settlement.plan.origin == UrbanMorphology::Origin::Rural) continue;
			const auto use = UrbanMorphology::sample(settlement.plan, planLocal(settlement, front.position));
			// ニュータウンの戸建て住区も、街路の両側に背中合わせの宅地が並ぶ。
			const bool commercialFront = front.building.type == BuildingType::Shop || front.building.type == BuildingType::Office;
			if (commercialFront ? (planned || use.district != UrbanMorphology::District::Station)
				: (use.district != UrbanMorphology::District::Housing && (planned || use.district != UrbanMorphology::District::OldTown))) continue;
			if (planned && front.building.type != BuildingType::Detached) continue;
			const Vec2 inward{ -Math::Sin(front.building.angle), Math::Cos(front.building.angle) };
			const Vec2 frontCell = front.position + inward * static_cast<double>(front.building.depth());
			const uint32 hash = settlementCellHash(m_seed ^ 0x5EA4F1A7ULL, si,
				static_cast<int>(Floor(frontCell.x / 16.0)), static_cast<int>(Floor(frontCell.y / 16.0)));
			// 郊外の庭先まで最低密度で埋め直さない。宅地化の浅い住区は道路に面した1列を優先する。
			const bool suburb = settlement.plan.structure != UrbanStructure::Type::None
				&& use.district == UrbanMorphology::District::Housing && use.occupancy < .78;
			const double intensity = suburb ? Square(static_cast<double>(use.occupancy))
				: Max({ UrbanMorphology::downtownIntensity(settlement.plan, planLocal(settlement, front.position)),
					static_cast<double>(use.occupancy), .85 });
			if ((hash % 1000u) >= static_cast<uint32>(Clamp(intensity, 0.0, 0.95) * 1000.0)) continue;
			Building rear;
			rear.type = planned ? BuildingType::Detached : (hash / 1000u) % 3u == 0u ? BuildingType::LowApartment
				: (front.building.type == BuildingType::UrbanHousePair ? BuildingType::UrbanHousePair : BuildingType::Detached);
			const auto* edge = m_network.getEdge(front.building.edgeId);
			if (!edge || !StationAccess::isStreet(*edge)) { continue; }
			// 手前の建物の左右で通路を探し、奥の家の玄関をその延長に向ける。
			const Vec2 along{ inward.y, -inward.x };
			const double frontHalf = front.building.depth() * .5, rearHalf = buildingFootprintXZ(rear.type) * .5;
			const double first = (hash & 1u) ? 1. : -1.;
			for (const double side : { first, -first })
			{
				const Vec2 position = front.position + inward * (frontHalf + kRearGap + rearHalf) + along * (side * (front.building.frontage() * .5 + 1.5));
				Point coord; int col = 0, row = 0;
				worldToZoneCell(static_cast<float>(position.x), static_cast<float>(position.y), coord, col, row);
				Chunk* chunk = m_world.getChunk(coord);
				if (!chunk || chunk->buildingGrid[{ col, row }].type != BuildingType::None) { continue; }
				const ZoneType zone = chunk->zoneMap[{ col, row }];
				if (zone != ZoneType::Residential && zone != ZoneType::LowResidential && zone != ZoneType::Commercial) { continue; }
				EdgeProjection projection;
				if (!projectPointToEdgeXZ(m_network, edge->id, position, projection)) { continue; }
				const Vec2 dir = (position - projection.position).dot(projection.right) >= 0 ? projection.right : -projection.right;
				rear.angle = static_cast<float>(Atan2(-dir.x, dir.y));
				rear.edgeId = edge->id;
				rear.edgeT = projection.edgeT;
				const Vec2 cellCenter = cellCenterXZ(coord, col, row);
				rear.offsetX = static_cast<float>(position.x - cellCenter.x);
				rear.offsetZ = static_cast<float>(position.y - cellCenter.y);
				const auto entrance = siteEntrance(*edge, projection, position, rear, 0);
				if (!entrance || !entrance->clear(roadIndex) || !isBuildableFootprint(rear, position)) { continue; }
				if (overlapsExistingBuilding(m_world, coord, col, row, position.x, position.y, static_cast<float>(rearHalf), rear.angle)) { continue; }
				chunk->buildingGrid[{ col, row }] = rear;
				chunk->markMeshDirty();
				roadIndex.add(ParcelGeometry::footprint(position, rearHalf, rear.angle));
				roadIndex.add(entrance->strip(0, 0));
				++rearPlaced;
				break;
			}
		}
	}
	DebugLog::print(U"[RearLots] placed={}"_fmt(rearPlaced));
	generateLandPatches(preserveLandPatches);
	JSON remainingBlocks,landscapedPockets; int landscapedPocketCount=0;
	for (size_t index=0;index<unresolvedFaces.size();++index)
	{
		const auto patches=UrbanPocketGreen::create(m_world,m_network,m_trainNetwork,unresolvedFaces[index]);
		if (!patches) { remainingBlocks.push_back(unfilledBlocks[index]); continue; }
		JSON report=unfilledBlocks[index]; report[U"landscapedPocket"]=true;
		for (auto patch : *patches)
		{
			const RectF bounds=Polygon{patch.polygon}.boundingRect();
			const Point coord{static_cast<int>(Floor(bounds.center().x/CHUNK_SIZE)),static_cast<int>(Floor(bounds.center().y/CHUNK_SIZE))};
			auto* chunk=m_world.getChunk(coord); patch.id=0;
			for (const auto& existing : chunk->landPatches) { patch.id=Max(patch.id,existing.id+1); }
			JSON outline; for (const Vec2 point : patch.polygon) { outline.push_back(Array<double>{point.x,point.y}); }
			report[U"publicGround"].push_back(outline);
			chunk->landPatches << std::move(patch); chunk->markMeshDirty();
		}
		landscapedPockets.push_back(report); ++landscapedPocketCount; --emptyAfter;
	}
	unfilledBlocks=std::move(remainingBlocks);
	DebugLog::print(U"[placeInitialBuildings] {} 棟配置, インフィル{}棟, 農地{}セル ({:.0f}ms)"_fmt(placed, infillPlaced, fieldCells, sw.msF()));
	DebugLog::print(U"[placeInitialBuildings] placed={} infill={} fields={} rejectedRoad={} rejectedSlope={} elapsedMs={:.1f}"_fmt(placed, infillPlaced, fieldCells, rejectedRoad, rejectedSlope, sw.msF()));
	{
		// 農道と畦道は建物の後に敷く。経路の探索は粗い標本で建物を避けるため、まれに敷地の角を通る。その建物は取り除く。
		ParcelRoadIndex builtRoads{m_network,m_trainNetwork,m_world};
		int removed=0;
		for (int z=0;z<WORLD_CHUNKS;++z) { for (int x=0;x<WORLD_CHUNKS;++x)
		{
			auto* chunk=m_world.getChunk({x,z}); if (!chunk) { continue; }
			for (int row=0;row<ZONE_CELLS;++row) { for (int col=0;col<ZONE_CELLS;++col)
			{
				auto& building=chunk->buildingGrid[{col,row}];
				if (building.type==BuildingType::None || building.type==BuildingType::Farmland) { continue; }
				const Vec2 center=cellCenterXZ({x,z},col,row)+Vec2{building.offsetX,building.offsetZ};
				if (!builtRoads.overlaps(ParcelGeometry::rectangle(center,building.frontage()*.5,building.depth()*.5,building.angle))) { continue; }
				building=Building{}; chunk->markMeshDirty(); ++removed;
			} }
		} }
		// 全棟の位置が決まってから、敷地ごとに道路境界までの専用通路を確保する。
		Array<Chunk*> chunks;
		for (const Point coord : step(Size{ WORLD_CHUNKS, WORLD_CHUNKS }))
		{
			if (auto* chunk = m_world.getChunk(coord); chunk && !chunk->landPatches.isEmpty()) { chunks << chunk; }
		}
		for (const auto* chunk : chunks)
		{
			for (const Point cell : step(Size{ ZONE_CELLS, ZONE_CELLS }))
			{
				const auto& building = chunk->buildingGrid[cell];
				if (building.type == BuildingType::None || building.type == BuildingType::Farmland) { continue; }
				const Vec2 center = cellCenterXZ(chunk->coord, cell.x, cell.y) + Vec2{ building.offsetX, building.offsetZ };
				builtRoads.add(ParcelGeometry::rectangle(center, building.frontage()*.5, building.depth()*.5, building.angle));
			}
		}
		int blocked = 0, stems = 0;
		for (auto* chunk : chunks)
		{
			for (auto& lot : chunk->landPatches)
			{
				if (lot.sourceParcelKey < 0) { continue; }
				const Point cell{ static_cast<int>(lot.sourceParcelKey & 255), static_cast<int>((lot.sourceParcelKey >> 8) & 255) };
				auto& building = chunk->buildingGrid[cell];
				if (building.type == BuildingType::None || building.type == BuildingType::Farmland) { continue; }
				const Vec2 center = cellCenterXZ(chunk->coord, cell.x, cell.y) + Vec2{ building.offsetX, building.offsetZ };
				// 道路と平行でない住棟では、玄関通路の端が自棟の壁にかかる。
				// 接道の検査中だけ自棟を外し、隣棟・道路・他の通路は全幅で避ける。
				const auto own = ParcelGeometry::rectangle(center,building.frontage()*.5,building.depth()*.5,building.angle);
				builtRoads.remove(own);
				const auto* edge = m_network.getEdge(building.edgeId);
				EdgeProjection projection;
				if (edge && projectPointToEdgeXZ(m_network, building.edgeId, center, projection))
				{
					const float maximum = maximumFrontageDistance(building, roadOuterAt(*edge, projection, center), chunk->coord, cell.x, cell.y);
					const auto entrance = siteEntrance(*edge, projection, center, building, maximum);
					if (entrance && entrance->clear(builtRoads) && reserveEntrance(m_world, chunk->coord, lot, *entrance))
					{
						building.edgeT = projection.edgeT;
						builtRoads.add(own);
						builtRoads.add(entrance->strip(0, 0));
						stems += projection.distance > maximum;
						continue;
					}
				}
				building = Building{};
				chunk->markMeshDirty();
				++blocked;
			}
			chunk->landPatches.remove_if([&](const LandPatch& lot)
			{
				return lot.sourceParcelKey >= 0 && chunk->buildingGrid[{ static_cast<int>(lot.sourceParcelKey & 255),
					static_cast<int>((lot.sourceParcelKey >> 8) & 255) }].type == BuildingType::None;
			});
		}
		DBG_LOG(U"[SiteEntrances] blocked={} stems={} onFarmRoads={}"_fmt(blocked, stems, removed));
		placeOpenParking(builtRoads, access);
	}
	Validation result = validateGeneratedCityConstraints();
	result.unfilledBlocks=std::move(unfilledBlocks); result.landscapedPockets=std::move(landscapedPockets);
	result.passed = result.passed && emptyAfter == 0;
	result.summary+=U" greenTrafficIslands={} unbuildablePockets={} transportCoveredFaces={} fineFrontageCandidates={} fineFrontageInfill={} refinedPocketInfill={} parkingOccupiedFaces={} landscapedPockets={} emptyDevelopableBlocks={} generationPassed={}"_fmt(greenTrafficIslands,unbuildablePockets,transportCoveredFaces,fineFrontageCandidates,fineFrontageInfill,refinedPocketInfill,parkingOccupiedFaces,landscapedPocketCount,emptyAfter,result.passed);
	return result;
}

namespace
{
	/// @brief 住宅の裏に取り残された農地に、庭から直接手入れできる小さな畑を切る。
	template<class DryLot>
	int plantBackyardFields(Chunk& chunk,ParcelRoadIndex& occupied,const DryLot& dryLot)
	{
		Array<LandPatch> fields;
		int nextId=0;
		for (const auto& patch : chunk.landPatches)
		{
			nextId=Max(nextId,patch.id+1);
			if (patch.sourceParcelKey<0) { continue; }
			const Point cell{static_cast<int>(patch.sourceParcelKey&255),static_cast<int>((patch.sourceParcelKey>>8)&255)};
			const auto& house=chunk.buildingGrid[cell];
			if (house.type!=BuildingType::Detached) { continue; }
			const Vec2 center=cellCenterXZ(chunk.coord,cell.x,cell.y)+Vec2{house.offsetX,house.offsetZ};
			const Vec2 inward{-Sin(house.angle),Cos(house.angle)};
			const auto farmland=[&](Vec2 p)
			{
				Point coord; int x,z;
				worldToZoneCell(static_cast<float>(p.x),static_cast<float>(p.y),coord,x,z);
				return coord==chunk.coord && chunk.zoneMap[{x,z}]==ZoneType::Agriculture;
			};
			const auto& p=patch.polygon;
			for (size_t i=0;i<p.size();++i)
			{
				const Vec2 a=p[i],b=p[(i+1)%p.size()],mid=(a+b)*.5;
				if (a.distanceFromSq(b)<Square(6.) || (mid-center).dot(inward)<house.depth()*.5+.5) { continue; }
				const Vec2 axis=(a-b).normalized(),out{-axis.y,axis.x};
				if (out.dot(inward)<.94 || !farmland(mid+out*4.)) { continue; }
				// 畦と裏木戸の間は狭い作業路。入口から奥の畝まで他の用地をまたがない。
				const Vec2 half=axis*Min(5.8,a.distanceFrom(b)*.5-.65);
				double reach=0;
				for (double depth=6.;depth<=26.;depth+=2.)
				{
					const Vec2 end=mid+out*depth;
					if (!farmland(end) || occupied.overlaps({mid-half+out*.01,mid+half+out*.01,end+half,end-half})
						|| !dryLot({mid-half,mid+half,end+half,end-half},.72)) { break; }
					reach=depth;
				}
				if (!reach) { continue; }
				const Vec2 front=mid+out*.85,end=mid+out*reach;
				LandPatch field;
				field.type=LandPatchType::FarmField;
				field.polygon={front-half,front+half,end+half,end-half};
				field.materialVariant=patch.materialVariant & 0x7fffffffu;
				field.elevationOffset=GenerationSettings::get().development_fieldSurfaceLift;
				fields << std::move(field);
				occupied.add({mid-half,mid+half,end+half,end-half});
				break;
			}
		}
		for (auto& field : fields)
		{
			field.id=nextId++;
			chunk.landPatches << std::move(field);
		}
		if (!fields.isEmpty()) { chunk.markMeshDirty(); }
		return static_cast<int>(fields.size());
	}

	/// @brief 車路と駐車場の確定後、道路から入れない隙間を接する家の裏庭に取り込む。
	template<class DryLot>
	void extendBackyards(World& world,ParcelRoadIndex& occupied,const DryLot& dryLot)
	{
		const Stopwatch timer{StartImmediately::Yes};
		Array<Chunk*> chunks;
		for (const Point coord : step(Size{WORLD_CHUNKS,WORLD_CHUNKS}))
		{
			auto* chunk=world.getChunk(coord);
			if (chunk && !chunk->landPatches.isEmpty()) { chunks << chunk; }
		}
		// 建物の間の空間にも他の家の庭や畑がある。多角形を扇状に覆い、凹部は安全側に残す。
		for (const auto* chunk : chunks)
		for (const auto& patch : chunk->landPatches)
		{
			const auto& p=patch.polygon;
			if (patch.type==LandPatchType::OpenParking || patch.type==LandPatchType::ServiceCourt
				|| patch.type==LandPatchType::CycleParking) { continue; } // 車路を含め登録済み
			for (size_t i=1;i+1<p.size();++i) { occupied.add({p.front(),p[i],p[i+1],p.front()}); }
		}
		int count=0;
		double area=0;
		for (auto* chunk : chunks)
		for (auto& patch : chunk->landPatches)
		{
			if (patch.sourceParcelKey<0 || patch.polygon.size()<3) { continue; }
			const Point cell{static_cast<int>(patch.sourceParcelKey&255),static_cast<int>((patch.sourceParcelKey>>8)&255)};
			const auto& house=chunk->buildingGrid[cell];
			if (house.type!=BuildingType::Detached) { continue; }
			const Vec2 inward{-Sin(house.angle),Cos(house.angle)};
			const Vec2 wall=cellCenterXZ(chunk->coord,cell.x,cell.y)+Vec2{house.offsetX,house.offsetZ}+inward*(house.depth()*.5);
			const auto& p=patch.polygon;
			// 旗竿地の路地や駐車場の切り欠きには触れず、家の背後の長辺から延ばす。
			size_t side=p.size();
			double width=4.2;
			for (size_t i=0;i<p.size();++i)
			{
				const Vec2 a=p[i],b=p[(i+1)%p.size()],edge=b-a;
				if (edge.lengthSq()<=width*width || Vec2{edge.y,-edge.x}.dot(inward)<.94*edge.length()) { continue; }
				if (Min((a-wall).dot(inward),(b-wall).dot(inward))<.1) { continue; }
				width=edge.length();
				side=i;
			}
			if (side==p.size()) { continue; }
			const Vec2 a=p[side],b=p[(side+1)%p.size()],axis=(b-a)/width;
			const double limit=Min(11.,21.-Max((a-wall).dot(inward),(b-wall).dot(inward)));
			if (limit<1.6) { continue; }
			Optional<ParcelGeometry::Quad> best;
			double bestArea=0;
			// 斜めの隣地で片隅が塞がる場合は、使える部分だけ段状に伸ばす。
			for (const Vec2 inset : {Vec2{0,0},Vec2{1.8,0},Vec2{0,1.8},Vec2{1.8,1.8}})
			{
				const double span=width-inset.x-inset.y;
				if (span<4. || span*limit<=bestArea) { continue; }
				const Vec2 left=a+axis*inset.x,right=b-axis*inset.y;
				const auto available=[&](double depth)
				{
					// 共有する境界だけは離隔判定から除外する。
					const Vec2 l=left+axis*.005,r=right-axis*.005;
					const ParcelGeometry::Quad q{l+inward*.005,r+inward*.005,r+inward*depth,l+inward*depth};
					return !occupied.overlaps(q) && dryLot(q,.85);
				};
				if (!available(1.6)) { continue; }
				double low=1.6,high=limit;
				if (available(high)) { low=high; }
				while (high-low>.16)
				{
					const double value=(low+high)*.5;
					if (available(value)) { low=value; } else { high=value; }
				}
				if (span*low<=bestArea) { continue; }
				bestArea=span*low;
				best=ParcelGeometry::Quad{left,right,right+inward*low,left+inward*low};
			}
			if (!best) { continue; }
			Array<Vec2> outline;
			for (size_t i=0;i<p.size();++i)
			{
				outline << p[i];
				if (i==side) { outline << (*best)[0] << (*best)[3] << (*best)[2] << (*best)[1]; }
			}
			UrbanParcel::normalize(outline);
			if (Polygon::Validate(outline)!=PolygonFailureType::OK) { continue; }
			patch.polygon=std::move(outline);
			occupied.add(*best);
			chunk->markMeshDirty();
			area+=bestArea;
			++count;
		}
		int smallFields=0;
		for (auto* chunk : chunks) { smallFields+=plantBackyardFields(*chunk,occupied,dryLot); }
		DBG_LOG(U"[Backyards] homes={} areaM2={:.0f} fields={} elapsedMs={:.0f}"_fmt(count,area,smallFields,timer.msF()));
	}
}

int SettlementDevelopment::placeOpenParking(ParcelRoadIndex& occupied, const StationAccess& access)
{
	// 街路に垂直な車路を先に決め、その両脇へ奥行5mの車室を並べる。
	constexpr double kPitch = 2.6, kShoulder = .65;
	constexpr int kMinStalls = 3, kMaxStalls = 24;
	const Stopwatch timer{ StartImmediately::Yes };
	int lots = 0, stalls = 0;
	// 線路・道路・建物・専用通路は occupied、庭や農地は分筆後の多角形で判定する。
	const auto outlineOf = [](const ParcelGeometry::Quad& q, const ParcelGeometry::Quad* stem)
	{
		if (!stem) { return Array<Vec2>(q.begin(),q.end()); }
		const auto& s=*stem;
		// 脇から入る駐車場は車路の外側と敷地境界が一直線。重なる頂点を除くと6頂点のL字になる。
		if (s[1].distanceFromSq(q[0])<1e-8) { return Array<Vec2>{s[0],q[1],q[2],q[3],s[2],s[3]}; }
		if (s[2].distanceFromSq(q[3])<1e-8) { return Array<Vec2>{s[0],s[1],q[0],q[1],q[2],s[3]}; }
		return Array<Vec2>{s[0],s[1],q[0],q[1],q[2],q[3],s[2],s[3]};
	};
	const auto dryLot = [&](const ParcelGeometry::Quad& quad, double limit, const ParcelGeometry::Quad* stem=nullptr)
	{
		double low=Math::Inf, high=-Math::Inf;
		for (const auto& p : outlineOf(quad,stem))
		{
			const double h=m_world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y));
			low=Min(low,h); high=Max(high,h);
			if (std::isfinite(m_world.rivers().leveeRoadFloor(p)) || h<m_world.waterPlanningHeight(p.x,p.y)
				+GenerationSettings::get().development_buildingFreeboard || high-low>limit) { return false; }
		}
		return true;
	};
	const auto storeLot = [&](const ParcelGeometry::Quad& quad, int edgeId, float arc, int side, const ParcelGeometry::Quad* stem=nullptr)
	{
		const Vec2 center = (quad[0] + quad[2]) * .5;
		auto* chunk = m_world.getChunk({ static_cast<int>(Floor(center.x / CHUNK_SIZE)), static_cast<int>(Floor(center.y / CHUNK_SIZE)) });
		if (!chunk) { return false; }
		LandPatch patch;
		patch.id = 0;
		patch.type = LandPatchType::OpenParking;
		patch.elevationOffset = .03f;
		patch.polygon=outlineOf(quad,stem);
		patch.materialVariant = settlementCellHash(m_seed ^ 0x7C15B9ULL, edgeId, static_cast<int>(arc), side);
		for (const auto& existing : chunk->landPatches) { patch.id = Max(patch.id, existing.id + 1); }
		chunk->landPatches << std::move(patch);
		chunk->markMeshDirty();
		occupied.add(quad);
		if (stem) { occupied.add(*stem); }
		++lots;
		return true;
	};
	const auto available = [&](const ParcelGeometry::Quad& quad, bool split=false, const ParcelGeometry::Quad* stem=nullptr,
		int64 onlyParcel=-1)
	{
		if (!split && occupied.overlaps(quad)) { return false; }
		const Polygon shape{ outlineOf(quad,stem) };
		const auto bounds = shape.boundingRect();
		Array<std::pair<LandPatch*,Array<Vec2>>> changes;
		const Point owner{ static_cast<int>(Floor(bounds.center().x / CHUNK_SIZE)), static_cast<int>(Floor(bounds.center().y / CHUNK_SIZE)) };
		for (const Point offset : step(Point{ -1, -1 }, Size{ 3, 3 }))
		{
			auto* chunk = m_world.getChunk(owner + offset);
			if (!chunk) { continue; }
			for (auto& patch : chunk->landPatches)
			{
				if (patch.polygon.size()<3 || !Geometry2D::BoundingRect(patch.polygon).intersects(bounds)) { continue; }
				const Polygon neighbor{patch.polygon};
				if (!neighbor.intersects(shape)) { continue; }
				if (!split || patch.sourceParcelKey<0 || (onlyParcel>=0 && patch.sourceParcelKey!=onlyParcel)) { return false; }
				const Point cell{ static_cast<int>(patch.sourceParcelKey&255),static_cast<int>((patch.sourceParcelKey>>8)&255) };
				const auto type=chunk->buildingGrid[cell].type;
				if (type!=BuildingType::Shop && type!=BuildingType::NarrowShop && type!=BuildingType::Office
					&& type!=BuildingType::LowApartment && type!=BuildingType::MidApartment && type!=BuildingType::HighApartment
					&& type!=BuildingType::OfficeTower && type!=BuildingType::Detached) { return false; }
				const auto parts=Geometry2D::Subtract(neighbor,shape);
				const auto& ownerBuilding=chunk->buildingGrid[cell];
				const Vec2 point=cellCenterXZ(chunk->coord,cell.x,cell.y)+Vec2{ownerBuilding.offsetX,ownerBuilding.offsetZ};
				const auto piece=std::find_if(parts.begin(),parts.end(),[&](const Polygon& polygon){return polygon.contains(point);});
				if (piece==parts.end() || piece->num_holes()!=0 || Polygon::Validate(piece->outer())!=PolygonFailureType::OK) { return false; }
				changes.emplace_back(&patch,piece->outer());
			}
		}
		if (onlyParcel>=0 && changes.isEmpty()) { return false; }
		for (auto& [patch,outline] : changes) { patch->polygon=std::move(outline); }
		return true;
	};
	// 大きな高層棟の敷地は建物同士の離隔のため一括で確保している。
	// 側道に接する裏庭は実際の模型の背面から測り、出入口を持つ独立した区画に切り分ける。
	int cornerLots=0;
	{
		struct RearSite { Point coord,cell; int64 parcel; };
		Array<RearSite> sites;
		for (const Point coord : step(Size{WORLD_CHUNKS,WORLD_CHUNKS}))
		{
			const auto* chunk=m_world.getChunk(coord);
			if (!chunk) { continue; }
			for (const auto& patch : chunk->landPatches)
			{
				if (patch.sourceParcelKey<0) { continue; }
				const Point cell{static_cast<int>(patch.sourceParcelKey&255),static_cast<int>((patch.sourceParcelKey>>8)&255)};
				const auto& building=chunk->buildingGrid[cell];
				if (building.type!=BuildingType::OfficeTower || ParkingLayout::from(*chunk,patch)) { continue; }
				const auto& model=kOfficeTowerShapes[building.towerVariant(coord.x*ZONE_CELLS+cell.x,coord.y*ZONE_CELLS+cell.y)];
				if (building.depth()*.5-model.rearEdge>=11.8) { sites << RearSite{coord,cell,patch.sourceParcelKey}; }
			}
		}
		RoadPlanSnapIndex streets;
		if (!sites.isEmpty())
		{
			for (const auto& edge : m_network.edges())
			{
				if (StationAccess::isStreet(edge) && !edge.tunnel && !edge.useElevation) { streets.appendEdge(m_network,edge.id); }
			}
		}
		for (const auto& site : sites)
		{
			const auto& building=m_world.getChunk(site.coord)->buildingGrid[site.cell];
			const Vec2 center=cellCenterXZ(site.coord,site.cell.x,site.cell.y)+Vec2{building.offsetX,building.offsetZ};
			const auto& model=kOfficeTowerShapes[building.towerVariant(site.coord.x*ZONE_CELLS+site.cell.x,site.coord.y*ZONE_CELLS+site.cell.y)];
			const double half=building.frontage()*.5,back=building.depth()*.5;
			const Vec2 lateral{Cos(building.angle),Sin(building.angle)},inward{-lateral.y,lateral.x};
			const auto own=ParcelGeometry::rectangle(center,half,back,building.angle);
			const Vec2 mid=center+inward*((model.rearEdge+back)*.5);
			const double span=Min(11.6,back-model.rearEdge-1.2);
			for (const int side : {-1,1})
			{
				const Vec2 along=lateral*(-side),across{-along.y,along.x};
				const Vec2 target=mid-along*half-across*2.65;
				const auto hit=streets.find(m_network,{target.x,0,target.y},23.,Math::Inf,false);
				if (!hit.edgeId || *hit.edgeId==building.edgeId) { continue; }
				const auto* edge=m_network.getEdge(*hit.edgeId);
				const auto curve=m_network.getBezier(*hit.edgeId);
				EdgeProjection projection;
				if (!edge || !curve || !projectPointToCurveXZ(*curve,target,projection)
					|| Abs(projection.right.dot(along))<.998) { continue; }
				const float arc=curve->totalLength*projection.edgeT;
				if (arc<edge->cutoffA+2. || arc>curve->totalLength-edge->cutoffB-2.) { continue; }
				const double setback=(target-projection.position).dot(along)-roadOuterAt(*edge,projection,target);
				if (setback<.45 || setback>6.) { continue; }
				const Vec2 mouth=mid-along*(half+Max(.01,setback-.85));
				const Vec2 end=mid+along*(half-.65),v=across*(span*.5);
				const ParcelGeometry::Quad quad{mouth-v,end-v,end+v,mouth+v};
				if (!dryLot(quad,1.2)) { continue; }
				bool blocked=false;
				occupied.forEachNearby(Geometry2D::BoundingRect(outlineOf(quad,nullptr)),[&](const ParcelGeometry::Quad& other)
				{
					if (other!=own && ParcelGeometry::overlaps(quad,other)) { blocked=true; }
				});
				if (blocked || !available(quad,true,nullptr,site.parcel) || !storeLot(quad,edge->id,arc,side)) { continue; }
				const int bays=ParkingLayout{mouth,along,mouth.distanceFrom(end),span}.count;
				++cornerLots;
				stalls+=bays;
				DBG_LOG(U"[TowerParking] tower={} sideStreet={} gate={} stalls={}"_fmt(site.parcel,edge->id,mouth-across*2.65,bays));
				break;
			}
		}
	}
	for (const auto& edge : m_network.edges())
	{
		if (!StationAccess::isStreet(edge) || edge.tunnel || edge.useElevation) { continue; }
		const auto curve = m_network.getBezier(edge.id);
		if (!curve) { continue; }
		// 駅前は最初に入る位置で決めず、入口をずらした候補を収容台数の多い順に試す。
		struct Candidate
		{
			float arc;
			int side,count,rows;
			Vec2 curb,along,across;
			int capacity() const { return count*rows; }
		};
		Array<Candidate> candidates;
		const bool nearStation=access.metres(edge,curve->totalLength*.5)<350.+curve->totalLength*.5;
		// 通路の両側に車室が入らない間口では片側だけを使う。
		for (const double halfWidth : { 8.8, 5.8 })
		{
			// 丁字路の向かい側では車室の端が道路区間をまたいでも、入口が車線上にあり
			// 交差道路や他の敷地と重ならなければ使える。片側配置は車路の偏りも考慮する。
			const float margin = nearStation ? 2.f : static_cast<float>(halfWidth);
			const float start = Max(edge.cutoffA,margin);
			const float end = curve->totalLength-Max(edge.cutoffB,margin);
			for (const int side : { -1, 1 })
			{
				for (float arc = start; arc <= end; arc += nearStation ? .5f : 2.f)
				{
					const auto range = RoadGeometry::structuralRangeAt(edge, arc / curve->totalLength);
					if (!range.valid) { continue; }
					const Vec3 point = curve->positionAt(arc), right = tangentToRight(curve->tangentAt(arc));
					const Vec2 along = Vec2{ right.x * side, right.z * side }.normalized();
					const Vec2 across{ -along.y, along.x };
					if (halfWidth<6.)
					{
						const double gate = arc - 2.65*across.dot(curve->tangentAt(arc).xz());
						if (gate<=edge.cutoffA || gate>=curve->totalLength-edge.cutoffB) { continue; }
					}
					const Vec2 curb = Vec2{ point.x, point.z } + along * (side > 0 ? range.right : -range.left);
					const auto rectangle = [&](double from, double to)
					{
						const Vec2 a = curb + along * from, b = curb + along * to, v = across * halfWidth;
						return ParcelGeometry::Quad{ a - v, b - v, b + v, a + v };
					};
					double lowest = Math::Inf, highest = -Math::Inf;
					int count = 0;
					for (int n = kMinStalls; n <= kMaxStalls; ++n)
					{
						const double from = n == kMinStalls ? kShoulder : (n - 1) * kPitch;
						const Vec2 sample = curb + along * ((from + n * kPitch) * .5);
						Point coord; int col, row;
						worldToZoneCell(static_cast<float>(sample.x), static_cast<float>(sample.y), coord, col, row);
						const auto* chunk = m_world.getChunk(coord);
						if (!chunk || chunk->zoneMap[{ col, row }] != ZoneType::Commercial) { break; }
						const auto quad = rectangle(from, n * kPitch);
						if (nearStation ? occupied.overlaps(quad) : !available(quad)) { break; }
						bool dry = true;
						for (const Vec2 corner : quad)
						{
							const double h = m_world.sampleHeight(static_cast<float>(corner.x), static_cast<float>(corner.y));
							lowest = Min(lowest, h); highest = Max(highest, h);
							if (std::isfinite(m_world.rivers().leveeRoadFloor(corner)) || h < m_world.waterPlanningHeight(corner.x, corner.y)
								+ GenerationSettings::get().development_buildingFreeboard) { dry = false; break; }
						}
						if (!dry || highest - lowest > 1.5) { break; }
						count = n;
					}
					if (count == 0) { continue; }
					if (nearStation)
					{
						candidates << Candidate{arc,side,count,halfWidth>6. ? 2 : 1,curb,along,across*halfWidth};
						continue;
					}
					const auto quad = rectangle(.03, count * kPitch);
					if (!storeLot(quad,edge.id,arc,side)) { continue; }
					stalls += count * (halfWidth > 6. ? 2 : 1);
					arc += static_cast<float>(2 * halfWidth - 1.75);
				}
			}
		}
		candidates.sort_by([](const Candidate& a,const Candidate& b)
		{
			if (a.capacity()!=b.capacity()) { return a.capacity()>b.capacity(); }
			if (a.rows!=b.rows) { return a.rows>b.rows; }
			return a.arc!=b.arc ? a.arc<b.arc : a.side<b.side;
		});
		for (const auto& c : candidates)
		{
			const Vec2 a=c.curb+c.along*.03, start=c.curb+c.along*kShoulder;
			const Vec2 v=c.across;
			if (occupied.overlaps({start-v,start+c.along*2.-v,start+c.along*2.+v,start+v})) { continue; }
			for (int n=c.count; n>=kMinStalls; --n)
			{
				const Vec2 b=c.curb+c.along*(n*kPitch);
				if (occupied.overlaps({start-v,b-v,b+v,start+v})) { continue; }
				const ParcelGeometry::Quad quad{a-v,b-v,b+v,a+v};
				if (!available(quad,true) || !storeLot(quad,edge.id,c.arc,c.side)) { continue; }
				stalls+=n*c.rows;
				break;
			}
		}
	}
	// 大きな車路付き駐車場を先に確保し、その残りを道路に直接面する1～3台の区画にする。
	// 交差点・建物・全店舗の出入口は occupied に登録済み。分筆できるのは敷地の余白だけ。
	int one=0, two=0, three=0, rear=0, sideLots=0, sideStalls=0;
	// 先に街区の全方向から奥への通路を探し、最後に残った道路際を1台ずつ埋める。
	// 入口を共用できる各案のうち、車路の両側に駐められる奥の広い部分を優先する。
	struct RearAccess
	{
		Point owner;
		size_t index;
		int edge,side;
		float arc;
		double first;
		int capacity;
	};
	Array<RearAccess> entrances;
	const auto fitRear=[&](const RoadEdge& edge,const CubicBezier& curve,int side,float arc,double first,int minimum,
		LandPatch* existing=nullptr)
	{
		const auto range = RoadGeometry::structuralRangeAt(edge,arc/curve.totalLength);
		if (!range.valid) { return 0; }
		const Vec2 normal = tangentToRight(curve.tangentAt(arc)).xz().normalized()*side;
		const Vec2 across{-normal.y,normal.x};
		const Vec2 gate = curve.positionAt(arc).xz()+normal*((side>0 ? range.right : -range.left)+.03);
		const auto strip = [&](double from, double to, double half, double shift)
		{
			const Vec2 a = gate + normal*from + across*shift, b = gate + normal*to + across*shift;
			const Vec2 v = across*half;
			return ParcelGeometry::Quad{a-v,b-v,b+v,a+v};
		};
		if (occupied.overlaps(strip(kShoulder,3.,1.7,0))) { return 0; }
		const auto commercial = [&](Vec2 point)
		{
			Point coord; int col,row;
			worldToZoneCell(static_cast<float>(point.x),static_cast<float>(point.y),coord,col,row);
			const auto* chunk=m_world.getChunk(coord);
			return chunk && (chunk->zoneMap[{col,row}]==ZoneType::Commercial || UrbanParcel::commercialGap(*chunk,{col,row})
				|| (chunk->zoneMap[{col,row}]==ZoneType::Residential && access.metres(edge,arc)<300.));
		};
		if (!commercial(gate+normal*3.)) { return 0; }
		struct Yard
		{
			double neck,shift;
			int count;
			int turn=0;
			int capacity() const { return count*(!turn && shift==0. ? 2 : 1); }
		};
		const auto court=[&](const Yard& yard)
		{
			if (!yard.turn)
			{
				return strip(yard.neck,yard.neck+yard.count*kPitch,yard.shift==0. ? 8.8 : 5.8,yard.shift);
			}
			const double half=(ParkingLayout::kGateHalf+ParkingLayout::kTurnClearance+yard.count*ParkingLayout::kBayWidth)*.5;
			return strip(yard.neck,yard.neck+ParkingLayout::kSideCourtDepth,half,yard.turn*(half-ParkingLayout::kGateHalf));
		};
		Array<Yard> yards;
		for (double neck=first;neck<=24.;neck+=2.)
		{
			if (occupied.overlaps(strip(kShoulder,neck,1.7,0))) { break; }
			if (!existing)
			{
				for (const double shift : {0.,2.65,-2.65})
				{
					const double half=shift==0. ? 8.8 : 5.8;
					int count=0;
					for (int n=1;n<=kMaxStalls;++n)
					{
						const auto slice=strip(neck+(n-1)*kPitch,neck+n*kPitch,half,shift);
						if (occupied.overlaps(slice) || !commercial((slice[0]+slice[2])*.5)) { break; }
						count=n;
					}
					const Yard yard{neck,shift,count};
					if (count>=2 && yard.capacity()>=minimum) { yards << yard; }
				}
				continue;
			}
			// 店の裏や丁字路に面する側は奥行よりも横幅が余る。入口をずらしたまま、
			// 敷地内の曲がり角から街路と平行に車路を伸ばし、奥側に一列だけ車室を取る。
			if (neck>16. || occupied.overlaps(strip(neck,neck+ParkingLayout::kSideCourtDepth,ParkingLayout::kGateHalf,0))) { continue; }
			for (const int turn : {-1,1})
			{
				Yard yard{neck,0.,0,turn};
				double from=ParkingLayout::kGateHalf;
				for (int n=1;n<=12;++n)
				{
					const double to=ParkingLayout::kTurnClearance+n*ParkingLayout::kBayWidth;
					const auto slice=strip(neck,neck+ParkingLayout::kSideCourtDepth,(to-from)*.5,turn*(from+to)*.5);
					if (occupied.overlaps(slice) || !commercial((slice[0]+slice[2])*.5)) { break; }
					yard.count=n;
					from=to;
				}
				if (yard.count>=Max(minimum,2)) { yards << yard; }
			}
		}
		yards.sort_by([](const Yard& a,const Yard& b)
		{
			if (a.capacity()!=b.capacity()) { return a.capacity()>b.capacity(); }
			if (a.neck!=b.neck) { return a.neck<b.neck; }
			if (a.turn!=b.turn) { return a.turn<b.turn; }
			return a.shift<b.shift;
		});
		for (auto yard : yards)
		{
			const auto stem=strip(0.,yard.neck,1.7,0);
			for (;yard.count>=2 && yard.capacity()>=minimum;--yard.count)
			{
				const auto quad=court(yard);
				if (!dryLot(quad,1.4,&stem) || !available(quad,true,&stem)) { continue; }
				if (existing)
				{
					existing->polygon=outlineOf(quad,&stem);
					occupied.add(quad);
					occupied.add(stem);
					++sideLots;
					sideStalls+=yard.count;
					return yard.count;
				}
				if (!storeLot(quad,edge.id,arc,side,&stem)) { return 0; }
				if (yard.capacity()<12 && first<=16.)
				{
					const Vec2 center=(quad[0]+quad[2])*.5;
					const Point owner{static_cast<int>(Floor(center.x/CHUNK_SIZE)),static_cast<int>(Floor(center.y/CHUNK_SIZE))};
					entrances << RearAccess{owner,m_world.getChunk(owner)->landPatches.size()-1,edge.id,side,arc,first,yard.capacity()};
				}
				stalls+=yard.capacity();
				++rear;
				return yard.capacity();
			}
		}
		return 0;
	};
	for (const bool rearPass : {true,false})
	for (const auto& edge : m_network.edges())
	{
		if (!StationAccess::isStreet(edge) || edge.useElevation || edge.tunnel || edge.farmAccess) { continue; }
		const auto curve = m_network.getBezier(edge.id);
		if (!curve) { continue; }
		const double length = curve->totalLength;
		const bool station = access.metres(edge, length*.5) < 500. + length*.5;
		if (!station)
		{
			const Vec2 mid = curve->positionAt(curve->totalLength*.5f).xz();
			const int town = nearestSettlementIndex(m_districts,static_cast<float>(mid.x),static_cast<float>(mid.y));
			if (town<0 || UrbanMorphology::downtownIntensity(m_districts[town].plan,planLocal(m_districts[town],mid))<.25)
			{
				// 地方の商店街や駅のない集落でも、店舗が面する街路の小さな間口を拾う。
				bool commercial=false;
				for (double d=0.;d<length && !commercial;d+=14.)
				{
					const float arc=static_cast<float>(Min(d+7.,length));
					const Vec2 at=curve->positionAt(arc).xz(),across=tangentToRight(curve->tangentAt(arc)).xz();
					for (const double sign : {-1.,1.})
					{
						const Vec2 p=at+across*(sign*(edge.totalWidth()*.5+3.));
						Point coord; int col,row;
						worldToZoneCell(static_cast<float>(p.x),static_cast<float>(p.y),coord,col,row);
						const auto* block=m_world.getChunk(coord);
						if (block && block->zoneMap[{col,row}]==ZoneType::Commercial) { commercial=true; break; }
					}
				}
				if (!commercial) { continue; }
			}
		}
		const double start = edge.cutoffA + .6, end = length - edge.cutoffB - .6;
		constexpr double pitch = ParkingLayout::kBayWidth, depth = ParkingLayout::kBayDepth;
		for (const int side : {-1,1})
		{
			// 道路側の隙間が狭くても、奥にまとまった空き地があれば一台ずつ通行する通路を通す。
			for (double at=start+1.7; rearPass && at+1.7<=end; at+=.55)
			{
				if (fitRear(edge,*curve,side,static_cast<float>(at),3.,2)) { at+=3.2; }
			}
			if (rearPass) { continue; }
			// 左端を少しずつ動かし、余りを最小にする。車路のない区画は歩道側を全幅開ける。
			for (double from=start; from+pitch<=end; from+=.25)
			{
				for (int bays=3; bays>=1; --bays)
				{
					const double width = pitch*bays;
					if (from+width>end) { continue; }
					const float arc = static_cast<float>(from+width*.5);
					const auto range = RoadGeometry::structuralRangeAt(edge,arc/curve->totalLength);
					if (!range.valid) { continue; }
					const Vec2 normal = tangentToRight(curve->tangentAt(arc)).xz().normalized()*side;
					const Vec2 curb = curve->positionAt(arc).xz()+normal*(side>0 ? range.right : -range.left);
					const Vec2 center = curb+normal*(depth*.5);
					Point coord; int col,row;
					worldToZoneCell(static_cast<float>(center.x),static_cast<float>(center.y),coord,col,row);
					const auto* chunk = m_world.getChunk(coord);
					if (!chunk) { continue; }
					const auto zone = chunk->zoneMap[{col,row}];
					if (zone!=ZoneType::Commercial && !(zone==ZoneType::Residential && access.metres(edge,arc)<300.)
						&& !UrbanParcel::commercialGap(*chunk,{col,row})) { continue; }
					const Vec2 across = Vec2{-normal.y,normal.x}*(width*.5);
					const Vec2 front = curb+normal*.03, back = front+normal*depth;
					const ParcelGeometry::Quad quad{front-across,back-across,back+across,front+across};
					const Vec2 inset = normal*kShoulder;
					if (occupied.overlaps({quad[0]+inset,quad[1],quad[2],quad[3]+inset})) { continue; }
					if (!dryLot(quad,.55) || !available(quad,true)) { continue; }
					if (!storeLot(quad,edge.id,arc,side)) { continue; }
					stalls+=bays;
					if (bays==1) { ++one; } else if (bays==2) { ++two; } else { ++three; }
					from += width-.18;
					break;
				}
			}
		}
	}
	// 店が連続して道路側が閉じた街区では、奥にまとまった車室が入る場合だけ
	// 一棟の片側を詰める。正面の歩行者用入口も同時にずらし、失敗時は元へ戻す。
	int driveways=0,behindShops=0;
	for (const Point coord : step(Size{WORLD_CHUNKS,WORLD_CHUNKS}))
	{
		auto* chunk=m_world.getChunk(coord);
		if (!chunk) { continue; }
		// 成功時に同じチャンクへ新しい敷地が追加され、配列の参照は無効になりうる。
		const size_t originalSize=chunk->landPatches.size();
		for (size_t i=0;i<originalSize;++i)
		{
			const int64 key=chunk->landPatches[i].sourceParcelKey;
			if (key<0) { continue; }
			const Point cell{static_cast<int>(key&255),static_cast<int>((key>>8)&255)};
			auto& shop=chunk->buildingGrid[cell];
			if (shop.type!=BuildingType::Shop && shop.type!=BuildingType::Office && shop.type!=BuildingType::NarrowShop) { continue; }
			const auto* edge=m_network.getEdge(shop.edgeId);
			if (!edge || !StationAccess::isStreet(*edge) || edge->farmAccess || access.metres(*edge,shop.edgeT*edge->length)>500.) { continue; }
			const double keep=Max(4.2,buildingFootprintXZ(shop.type)*.64);
			if (shop.frontage()<keep+1.2) { continue; }
			const auto curve=m_network.getBezier(edge->id);
			const Vec2 base=cellCenterXZ(coord,cell.x,cell.y);
			const Vec2 center=base+Vec2{shop.offsetX,shop.offsetZ};
			const Vec2 lateral{Cos(shop.angle),Sin(shop.angle)},inward{-lateral.y,lateral.x};
			const auto entranceAt=[&](Vec2 point,EdgeProjection& projection)->Optional<SiteEntrance>
			{
				if (!projectPointToCurveXZ(*curve,point,projection)) { return none; }
				const float limit=maximumFrontageDistance(shop,roadOuterAt(*edge,projection,point),coord,cell.x,cell.y);
				return siteEntrance(*edge,projection,point,shop,limit);
			};
			if (!curve) { continue; }
			EdgeProjection original;
			const auto door=entranceAt(center,original);
			if (!door || Abs(original.right.dot(inward))<.9995) { continue; }
			const int side=original.right.dot(inward)>0 ? 1 : -1;
			const double neck=door->curb.distanceFrom(door->facade)+shop.depth()+.24;
			const auto footprint=ParcelGeometry::rectangle(center,shop.frontage()*.5,shop.depth()*.5,shop.angle);
			const Building before=shop;
			occupied.remove(footprint);
			occupied.remove(door->strip(0,0));
			bool opened=false;
			for (const double cut : {1.2,2.5,3.8})
			{
				if (before.frontage()-cut+.001<keep) { break; }
				for (const int sign : {-1,1})
				{
					// 固定した側の壁は動かさず、反対側の壁から1.9mに幅3.4mの車路の軸を通す。
					shop.widthDm=static_cast<uint8>(Floor((before.frontage()-cut)*10+.001));
					const double taken=before.frontage()-shop.frontage();
					const Vec2 offset=center-base-lateral*(sign*taken*.5);
					shop.offsetX=static_cast<float>(offset.x); shop.offsetZ=static_cast<float>(offset.y);
					const Vec2 point=base+Vec2{shop.offsetX,shop.offsetZ};
					EdgeProjection entry,drive;
					const Vec2 target=center+lateral*(sign*(before.frontage()*.5-taken+1.9));
					if (!projectPointToCurveXZ(*curve,target,drive)) { continue; }
					const float arc=drive.edgeT*curve->totalLength;
					if (arc<edge->cutoffA+2.3 || arc>curve->totalLength-edge->cutoffB-2.3) { continue; }
					const auto next=entranceAt(point,entry);
					if (!next || !next->clear(occupied) || !next->containedIn(chunk->landPatches[i].polygon)) { continue; }
					const auto body=ParcelGeometry::rectangle(point,shop.frontage()*.5,shop.depth()*.5,shop.angle);
					if (occupied.overlaps(body)) { continue; }
					occupied.add(body);
					occupied.add(next->strip(0,0));
					const int bays=fitRear(*edge,*curve,side,arc,neck,8);
					if (bays>0)
					{
						shop.edgeT=entry.edgeT;
						chunk->markMeshDirty();
						++driveways;
						behindShops+=bays;
						opened=true;
						DBG_LOG(U"[ShopDriveway] parcel={} edge={} gate={} frontage={:.1f} stalls={}"_fmt(
							key,edge->id,drive.position+inward*roadOuterAt(*edge,drive,target),shop.frontage(),bays));
						break;
					}
					occupied.remove(body);
					occupied.remove(next->strip(0,0));
				}
				if (opened) { break; }
			}
			if (!opened)
			{
				shop=before;
				occupied.add(footprint);
				occupied.add(door->strip(0,0));
			}
		}
	}
	DBG_LOG(U"[ShopDriveways] lots={} stalls={}"_fmt(driveways,behindShops));
	// 両側の通りから取れる車室を先に確保する。既設の入口ごとにその敷地だけを一時的に外し、
	// 隣の駐車場や建物の出入口を塞がずに台数が増える場合だけ、奥の車路を横へ曲げる。
	int gained=0;
	for (const auto& accessPoint : entrances)
	{
		auto* chunk=m_world.getChunk(accessPoint.owner);
		const auto* edge=m_network.getEdge(accessPoint.edge);
		const auto curve=m_network.getBezier(accessPoint.edge);
		if (!edge || !curve || !chunk || accessPoint.index>=chunk->landPatches.size()) { continue; }
		auto& patch=chunk->landPatches[accessPoint.index];
		if (patch.type!=LandPatchType::OpenParking || patch.polygon.size()!=8) { continue; }
		Array<Vec2> saved;
		saved.swap(patch.polygon);
		const ParcelGeometry::Quad stem{saved[0],saved[1],saved[6],saved[7]};
		const ParcelGeometry::Quad body{saved[2],saved[3],saved[4],saved[5]};
		occupied.remove(stem);
		occupied.remove(body);
		const int bays=fitRear(*edge,*curve,accessPoint.side,accessPoint.arc,accessPoint.first,accessPoint.capacity+1,&patch);
		if (bays==0)
		{
			patch.polygon.swap(saved);
			occupied.add(stem);
			occupied.add(body);
			continue;
		}
		gained+=bays-accessPoint.capacity;
		chunk->markMeshDirty();
	}
	stalls+=gained;
	const auto storeCycles=[&](const ParcelGeometry::Quad& quad,int origin)
	{
		if (!available(quad) || !dryLot(quad,origin<0 ? 1.35 : .65)) { return false; }
		const Vec2 center=(quad[0]+quad[2])*.5;
		Point coord; int col,row;
		worldToZoneCell(static_cast<float>(center.x),static_cast<float>(center.y),coord,col,row);
		auto* target=m_world.getChunk(coord);
		if (!target) { return false; }
		LandPatch patch;
		patch.type=LandPatchType::CycleParking;
		patch.polygon.assign(quad.begin(),quad.end());
		patch.elevationOffset=.04f;
		patch.materialVariant=settlementCellHash(m_seed,origin,col,row);
		for (const auto& existing : target->landPatches) { patch.id=Max(patch.id,existing.id); }
		++patch.id;
		target->landPatches << std::move(patch);
		target->markMeshDirty();
		occupied.add(quad);
		DBG_LOG(U"[CycleParking] origin={} position={} width={:.1f} depth={:.1f}"_fmt(origin,center,quad[0].distanceFrom(quad[1]),quad[0].distanceFrom(quad[3])));
		return true;
	};
	// 自動車の出入口を確保できなかった駅脇の残地は、広場から直接押し歩いて入る駐輪場にする。
	// 広場に接する辺を必ず先頭にする。駅舎・ホーム・線路・堤防や既存の車路は侵さない。
	for (const auto& station : m_trainNetwork.nodes())
	{
		if (!station.isPassengerStation() || !station.forecourt) { continue; }
		const auto frame=RailwaySite::stationFrame(m_trainNetwork,station.id);
		if (!frame) { continue; }
		const auto& plaza=*station.forecourt;
		const RailwaySite::Frame base{plaza.origin,frame->along,frame->right};
		for (const double sign : {-1.,1.})
		{
			const double start=sign>0 ? plaza.size.y+.15 : -.15;
			int count=0;
			for (const double width : {7.6,4.8})
			{
				// 高架下駐車場に沿う細い帯では片側だけにラックを置く。
				// 列の外端が広場の角を越えても、通路の幅は必ず広場の中に収める。
				for (double right=2.; count<3; right-=.5)
				{
					const double lane=right-width*.5-(width<7.5 ? sign*1.2 : 0.);
					if (lane<4.-plaza.size.x+1.25) { break; }
					for (double depth : {30.,24.,18.,12.,8.})
					{
						const auto flat=[&](double x,double d){return base.point(x,0,start+sign*d).xz();};
						const double left=right-width;
						const ParcelGeometry::Quad quad{flat(sign>0 ? left : right,0),flat(sign>0 ? right : left,0),
							flat(sign>0 ? right : left,depth),flat(sign>0 ? left : right,depth)};
						if (!storeCycles(quad,station.id)) { continue; }
						++count;
						right-=width;
						break;
					}
				}
			}
		}
		// 駅裏で交差点の切り下げ禁止区間などに残った帯。駅ビルの歩道から横入りする片側ラック。
		if (!station.concourse) { continue; }
		const auto& hall=*station.concourse;
		if (hall.spans.isEmpty()) { continue; }
		const double inner=hall.right+2.65;
		for (double from=hall.spans.front().x+.2;from+7.2<hall.spans.back().y;from+=1.)
		{
			for (const double length : {16.,12.,9.,7.2})
			{
				// テナントの切れ目をまたぐときも、内側の通路が少なくとも一方の店先につながること。
				const double end=from+length;
				if (end>hall.spans.back().y || !hall.spans.any([&](Vec2 span)
					{ return Min(end,span.y)-Max(from,span.x)>=1.5; })) { continue; }
				const auto quad=RailwaySite::rectangle(*frame,inner,inner+4.6,from,end);
				if (!storeCycles(quad,station.id)) { continue; }
				from=end;
				break;
			}
		}
	}
	// 向かい合う丁字路の正面には自動車の出入口を置けない。両側の歩道へ抜けられる帯は駐輪通路にする。
	struct End
	{
		Vec2 center,away;
		double inset;
		int node;
	};
	Array<End> ends,shopEnds;
	for (const auto& node : m_network.nodes())
	{
		if (node.id<0 || node.attachments.size()!=3) { continue; }
		Vec2 sum{};
		double width=0;
		bool near=false;
		int branches=0;
		for (const auto& attachment : node.attachments)
		{
			const auto* edge=m_network.getEdge(attachment.edgeId);
			if (!edge || !StationAccess::isStreet(*edge) || edge->useElevation || edge->tunnel) { break; }
			const float arc=edge->nodeA==node.id ? 0.f : edge->length;
			near|=access.metres(*edge,arc)<460.;
			const auto curve=m_network.getBezier(edge->id);
			if (!curve) { break; }
			const Vec2 axis=curve->tangentAt(arc).xz();
			if (axis.lengthSq()<.01) { break; }
			sum+=axis.normalized()*(edge->nodeA==node.id ? 1. : -1.);
			width=Max(width,edge->totalWidth()*.5);
			++branches;
		}
		if (branches!=3 || sum.lengthSq()<=.52) { continue; }
		const End end{node.position.xz(),-sum.normalized(),width+1.65,node.id};
		if (near) { ends << end; }
		// 店が連なる丁字路の正面だけ。駅の徒歩圏なら商店街と住宅地の境目も調べる。
		const Vec2 at=end.center+end.away*(end.inset+4.);
		Point coord; int x,z;
		worldToZoneCell(static_cast<float>(at.x),static_cast<float>(at.y),coord,x,z);
		const auto* block=m_world.getChunk(coord);
		if (!block || sum.lengthSq()>1.8) { continue; }
		const auto zone=block->zoneMap[{x,z}];
		if (zone!=ZoneType::Commercial && zone!=ZoneType::Residential) { continue; }
		int shops=0;
		for (const Point cell : step(Point{x-1,z-1},Size{3,3}))
		{
			if (!InRange(cell.x,0,ZONE_CELLS-1) || !InRange(cell.y,0,ZONE_CELLS-1)) { continue; }
			const auto type=block->buildingGrid[cell].type;
			shops+=(type==BuildingType::Shop || type==BuildingType::NarrowShop || type==BuildingType::Office);
		}
		// 細い店舗は隣のマスに記録される。用途の境目では実際の店先と接道先で同じ側の並びを拾う。
		if (shops<3 || (zone==ZoneType::Residential && !near))
		{
			shops=0;
			for (const Point cell : step(Point{x-3,z-3},Size{7,7}))
			{
				if (!InRange(cell.x,0,ZONE_CELLS-1) || !InRange(cell.y,0,ZONE_CELLS-1)) { continue; }
				const auto& b=block->buildingGrid[cell];
				if (b.type!=BuildingType::Shop && b.type!=BuildingType::NarrowShop && b.type!=BuildingType::Office) { continue; }
				if (node.attachments.none([&](const auto& link){ return link.edgeId==b.edgeId; })) { continue; }
				const Vec2 delta=cellCenterXZ(coord,cell.x,cell.y)+Vec2{b.offsetX,b.offsetZ}-end.center;
				if (delta.dot(end.away)>width && delta.lengthSq()<Square(35.)) { ++shops; }
			}
		}
		if (shops>=3) { shopEnds << end; }
	}
	int passages=0;
	for (size_t i=0;i<ends.size();++i)
	for (size_t j=i+1;j<ends.size();++j)
	{
		const auto& a=ends[i]; const auto& b=ends[j];
		const Vec2 delta=b.center-a.center;
		if (delta.lengthSq()>Square(78.) || delta.lengthSq()<Square(32.+a.inset+b.inset)) { continue; }
		const Vec2 axis=delta.normalized(),side{axis.y,-axis.x};
		if (axis.dot(a.away)<.93 || axis.dot(b.away)>-.93) { continue; }
		const Vec2 front=a.center+axis*a.inset,back=b.center-axis*b.inset;
		bool placed=false;
		for (const double width : {7.6,5.2})
		{
			for (const double offset : {0.,-.8,.8,-1.6,1.6,-2.4,2.4})
			{
				const Vec2 l=side*(offset-width*.5),r=side*(offset+width*.5);
				if (!storeCycles({front+l,front+r,back+r,back+l},-a.node-1)) { continue; }
				++passages;
				placed=true;
				break;
			}
			if (placed) { break; }
		}
	}
	// 駐車場にも通り抜け通路にもできない丁字路正面の残地。交差点から屋根を引き、
	// 歩道に面した間口から自転車を押して店脇に入れるようにする。
	int racks=0;
	for (const auto& end : shopEnds)
	{
		const Vec2 side{end.away.y,-end.away.x};
		bool placed=false;
		for (const double offset : {0.,-1.,1.,-2.,2.,-3.,3.,-4.,4.})
		{
			// 歩道まで舗装を延ばす。斜めに交わる道で隅切りに当たる場合は奥へ引く。
			for (const double extension : {1.18,0.})
			{
				const Vec2 front=end.center+end.away*(end.inset-extension)+side*offset;
				for (const double width : {7.6,4.8})
				{
					const Vec2 half=side*(width*.5);
					for (const double length : {18.,13.,10.,7.2})
					{
						const Vec2 back=front+end.away*length;
						if (!storeCycles({front-half,front+half,back+half,back-half},-end.node-1)) { continue; }
						++racks;
						placed=true;
						break;
					}
					if (placed) { break; }
				}
				if (placed) { break; }
			}
			if (placed) { break; }
		}
	}
	DBG_LOG(U"[CyclePassage] junctions={} paths={} shoppingStreets={} racks={}"_fmt(ends.size(),passages,shopEnds.size(),racks));
	// 車が到達できない商業街区の内側には中庭を設ける。既存の車路・入口・敷地を横切らない。
	int courts=0;
	for (const Point coord : step(Size{WORLD_CHUNKS,WORLD_CHUNKS}))
	{
		const auto* chunk=m_world.getChunk(coord);
		if (!chunk || chunk->landPatches.isEmpty()) { continue; }
		for (const Point cell : step(Size{ZONE_CELLS,ZONE_CELLS}))
		{
			const auto& b=chunk->buildingGrid[cell];
			if (b.type!=BuildingType::NarrowShop && b.type!=BuildingType::Shop && b.type!=BuildingType::Office) { continue; }
			const auto* edge=m_network.getEdge(b.edgeId);
			if (!edge || (chunk->zoneMap[cell]!=ZoneType::Commercial && access.metres(*edge,b.edgeT*edge->length)>500.)) { continue; }
			const Vec2 inward{-Sin(b.angle),Cos(b.angle)};
			const Vec2 rearWall=cellCenterXZ(coord,cell.x,cell.y)+Vec2{b.offsetX,b.offsetZ}+inward*(b.depth()*.5);
			const Vec2 along{inward.y,-inward.x};
			// 店の正面に車室が入っても、斜面の途中で駐車列が途切れた場所に段差が残る。
			// 裏口の正面に加え、両側の角の裏も調べる。
			for (const Vec2 offset : {Vec2{0.,8.},Vec2{0.,13.},Vec2{0.,18.},Vec2{0.,4.5},
				Vec2{-6.,3.},Vec2{6.,3.},Vec2{-9.,0.},Vec2{9.,0.}})
			{
				const Vec2 center=rearWall+inward*offset.y+along*offset.x;
				Point owner; int col,row;
				worldToZoneCell(static_cast<float>(center.x),static_cast<float>(center.y),owner,col,row);
				auto* target=m_world.getChunk(owner);
				if (!target) { continue; }
				const bool hillside=UrbanParcel::commercialGap(*target,{col,row});
				if (!hillside && (offset.x!=0 || target->zoneMap[{col,row}]!=ZoneType::Commercial)) { continue; }
				const double relief=hillside ? 3.2 : 1.;
				bool planted=false;
				for (const Vec2 half : {Vec2{5.,4.},Vec2{3.,3.},Vec2{2.2,2.8}})
				{
					auto quad=ParcelGeometry::rectangle(center,half.x,half.y,b.angle);
					if (!available(quad) || !dryLot(quad,relief)) { continue; }
					// 店の裏口寄りから敷地境界へ広げる。通路と隣地を残し、各辺を独立に伸ばす。
					for (const int side : {0,2,1,3})
					{
						const Vec2 outward=side==0 ? -inward : side==2 ? inward : side==1 ? along : -along;
						for (const double stepM : {3.6,1.8,.9,.45})
						{
							auto next=quad;
							next[side]+=outward*stepM;
							next[(side+1)%4]+=outward*stepM;
							if (available(next) && dryLot(next,relief)) { quad=next; }
						}
					}
					LandPatch patch;
					patch.type=LandPatchType::ServiceCourt;
					patch.polygon.assign(quad.begin(),quad.end());
					patch.materialVariant=settlementCellHash(m_seed,edge->id,static_cast<int>(Floor(rearWall.x)),static_cast<int>(Floor(rearWall.y)));
					for (const auto& existing : target->landPatches) { patch.id=Max(patch.id,existing.id); }
					++patch.id;
					target->landPatches << std::move(patch);
					target->markMeshDirty();
					occupied.add(quad);
					++courts;
					planted=true;
					break;
				}
				if (planted) { break; }
			}
		}
	}
	extendBackyards(m_world,occupied,dryLot);
	DBG_LOG(U"[OpenParking] lots={} stalls={} one={} two={} three={} rear={} sideLots={} sideStalls={} gained={} courtyards={} towerLots={} elapsedMs={:.0f}"_fmt(lots,stalls,one,two,three,rear,sideLots,sideStalls,gained,courts,cornerLots,timer.msF()));
	return lots;
}

void SettlementDevelopment::generateLandPatches(bool preserveExisting)
{
	auto isUrbanLandZone = [](ZoneType zone)
	{
		return zone == ZoneType::LowResidential || zone == ZoneType::Residential
			|| zone == ZoneType::Commercial || zone == ZoneType::Industrial;
	};

	auto parcelTypeFor = [](ZoneType zone, BuildingType buildingType, uint32 salt)
	{
		if (zone == ZoneType::Agriculture)
		{
			return ((salt >> 3) & 1u) ? LandPatchType::PaddyField : LandPatchType::FarmField;
		}
		if (buildingType == BuildingType::IndustrialWarehouse || buildingType == BuildingType::FactoryHall ||
			(buildingType >= BuildingType::OfficeTower && buildingType <= BuildingType::School))
		{
			return LandPatchType::ParcelAsphalt;
		}
		if (buildingType == BuildingType::Office || buildingType == BuildingType::MidApartment || buildingType == BuildingType::HighApartment) { return LandPatchType::ParcelAsphalt; }
		if (buildingType == BuildingType::Parking) { return LandPatchType::ParcelAsphalt; }
		if (buildingType == BuildingType::NarrowShop || buildingType == BuildingType::Shop || (zone == ZoneType::Commercial && !isResidentialBuildingType(buildingType)))
		{
			return ((salt >> 5) % 5u)==0u ? LandPatchType::ParcelGravel : LandPatchType::ParcelAsphalt;
		}
		if (zone == ZoneType::Industrial)
		{
			return ((salt >> 5) & 1u) ? LandPatchType::ParcelAsphalt : LandPatchType::ParcelGravel;
		}
		// 市街地の住宅敷地は駐車場・土間が大半を占め、芝生の庭は戸建ての一部だけに残す。
		if (buildingType == BuildingType::UrbanHousePair || buildingType == BuildingType::LowApartment) { return LandPatchType::ParcelAsphalt; }
		if (buildingType == BuildingType::Detached && ((salt >> 7) % 4u) != 0u) { return LandPatchType::ParcelGravel; }
		return LandPatchType::GardenSoil;
	};

	// 市役所・学校の中心セル以外も施設用地。空き公共緑地を上に敷き詰めない。
	HashSet<int64> facilityCells;
	for (int z = 0; z < WORLD_CHUNKS; ++z)
	{
		for (int x = 0; x < WORLD_CHUNKS; ++x)
		{
			const auto* chunk = m_world.getChunk({x, z});
			if (!chunk)
			{
				continue;
			}
			for (int row = 0; row < ZONE_CELLS; ++row)
			{
				for (int col = 0; col < ZONE_CELLS; ++col)
				{
					const auto& building = chunk->buildingGrid[{col, row}];
					if (building.type < BuildingType::OfficeTower || building.type > BuildingType::School)
					{
						continue;
					}
					const Vec2 center = cellCenterXZ({x, z}, col, row) + Vec2{building.offsetX, building.offsetZ};
					const auto footprint =
						ParcelGeometry::footprint(center, buildingFootprintXZ(building.type) * .5 + 2, building.angle);
					const double reach = buildingFootprintXZ(building.type) * .72 + 16;
					for (double wz = center.y - reach; wz <= center.y + reach; wz += 16)
					{
						for (double wx = center.x - reach; wx <= center.x + reach; wx += 16)
						{
							Point coord;
							int cx = 0, cz = 0;
							worldToZoneCell(static_cast<float>(wx), static_cast<float>(wz), coord, cx, cz);
							if (ParcelGeometry::overlaps(
									footprint, ParcelGeometry::footprint(cellCenterXZ(coord, cx, cz), 8, 0)))
							{
								facilityCells.insert(zoneCellKey(coord, cx, cz));
							}
						}
					}
				}
			}
		}
	}
	/// 建物1棟の敷地。隣の建物との境で切り分けるので、周りの建物の配置で決まる。
	const auto layOutLot = [&](const Chunk& chunk, int col, int row) -> Optional<LandPatch>
	{
		const Point coord = chunk.coord;
		const ZoneType zone = chunk.zoneMap[{ col, row }];
		const Building& building = chunk.buildingGrid[{ col, row }];
		if (building.type == BuildingType::None || building.type == BuildingType::Farmland) { return none; }
		const int64 cellKey = zoneCellKey(coord, col, row);
		const uint32 salt = settlementCellHash(m_seed ^ 0xA24BAED5u, 211,
			coord.x * ZONE_CELLS + col, coord.y * ZONE_CELLS + row);
		const Vec2 sampleCenter = cellCenterXZ(coord, col, row) + Vec2{ building.offsetX, building.offsetZ };
		EdgeProjection projection;
		if (!projectPointToEdgeXZ(m_network, building.edgeId, sampleCenter, projection)) { return none; }
		const RoadEdge* edge = m_network.getEdge(building.edgeId);
		if (!edge || !edge->isRoadbedBuilt()) { return none; }
		const RoadGeometry::LateralRange range = RoadGeometry::structuralRangeAt(*edge, projection.edgeT);
		if (!range.valid) { return none; }
		const bool rightSide = (sampleCenter - projection.position).dot(projection.right) >= 0.0;
		const Vec2 frontageDir = rightSide ? projection.right : -projection.right;
		const float structuralOuter = rightSide ? Max(0.0f, range.right) : Max(0.0f, -range.left);
		constexpr float kCellSize = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;
		const float buildingHalf = building.depth() * .5f;
		const float halfWidth = building.frontage() * .5f;
		const int districtIndex=nearestSettlementIndex(m_districts,static_cast<float>(sampleCenter.x),static_cast<float>(sampleCenter.y));
		const auto use=districtIndex>=0 ? UrbanMorphology::sample(m_districts[districtIndex].plan,planLocal(m_districts[districtIndex],sampleCenter)) : UrbanMorphology::LandUse{};
		const float plotDepth=use.district==UrbanMorphology::District::Industry ? GenerationSettings::get().development_industrialPlotDepth
			: (use.district==UrbanMorphology::District::OldTown ? GenerationSettings::get().development_merchantPlotDepth : GenerationSettings::get().development_residentialPlotDepth);
		const double density=districtIndex>=0 && !isCompleteSiteBuilding(building.type)
			? UrbanMorphology::downtownIntensity(m_districts[districtIndex].plan,planLocal(m_districts[districtIndex],sampleCenter)) : 0;
		const auto& settings=GenerationSettings::get();
		// 高密度の街区でも前庭は道路境界まで敷地に含める。
		const double frontOffset=structuralOuter+settings.development_parcelRoadGap;
		const double rawDepth=Math::Lerp(static_cast<double>(plotDepth),settings.urbanFabric_downtownPlotDepth,density);
		const double depth=districtIndex>=0 && m_districts[districtIndex].plan.scale==1 && zone==ZoneType::Commercial
			? Min(rawDepth,30.0) : rawDepth;
		const double backMargin=Math::Lerp(static_cast<double>(settings.development_parcelBackMargin),settings.urbanFabric_downtownBackMargin,density);
		const bool completeSite=isCompleteSiteBuilding(building.type);
		const double backOffset=completeSite
			? Max(frontOffset+2.0,projection.distance+buildingHalf+1.0)
			: Max(structuralOuter+depth,projection.distance+buildingHalf+backMargin);
		const double normalHalf=Max(halfWidth+settings.development_parcelSideMargin,Max(kCellSize*settings.development_parcelCellHalfRatio,static_cast<float>(use.frontage)*settings.development_parcelFrontageHalfRatio));
		const double halfAlong=completeSite ? halfWidth+1.0 : Math::Lerp(normalHalf,halfWidth+settings.urbanFabric_downtownSideMargin,density);
		const Vec2 along = projection.tangent;
		LandPatch patch;
		patch.sourceParcelKey = cellKey;
		patch.type = completeSite && building.type!=BuildingType::RuralHouse
			? LandPatchType::ParcelAsphalt : parcelTypeFor(zone, building.type, salt);
		patch.elevationOffset = GenerationSettings::get().development_parcelSurfaceLift;
		patch.materialVariant = salt;
		patch.polygon = {
			projection.position - along * halfAlong + frontageDir * frontOffset,
			projection.position + along * halfAlong + frontageDir * frontOffset,
			projection.position + along * halfAlong + frontageDir * backOffset,
			projection.position - along * halfAlong + frontageDir * backOffset
		};
		patch.polygon = UrbanParcel::partition(m_world, coord, col, row, sampleCenter, std::move(patch.polygon), true, true);
		return patch;
	};
	Array<HashTable<int, LandPatch>> lots(WORLD_CHUNKS * WORLD_CHUNKS);
	ParallelJobs::run(WORLD_CHUNKS * WORLD_CHUNKS, [&](int index)
	{
		const Chunk* chunk = m_world.getChunk(Point{ index % WORLD_CHUNKS, index / WORLD_CHUNKS });
		if (!chunk || (preserveExisting && !chunk->landPatches.isEmpty())) { return; }
		for (int row = 0; row < ZONE_CELLS; ++row)
		{
			for (int col = 0; col < ZONE_CELLS; ++col)
			{
				const ZoneType zone = chunk->zoneMap[{ col, row }];
				if (chunk->buildingGrid[{ col, row }].type == BuildingType::None || (!isUrbanLandZone(zone) && zone != ZoneType::UrbanControl)) { continue; }
				if (auto lot = layOutLot(*chunk, col, row)) { lots[index].emplace(row * ZONE_CELLS + col, std::move(*lot)); }
			}
		}
	});
	Array<Point> removedCells;
	const auto lotOutdated = [&](Point coord, int col, int row)
	{
		const Point cell{ coord.x * ZONE_CELLS + col, coord.y * ZONE_CELLS + row };
		return removedCells.any([&](Point removed)
		{
			// 敷地の割り付けで見る範囲より広めに取る。
			constexpr int kReach = 64;
			return Max(Abs(removed.x - cell.x), Abs(removed.y - cell.y)) <= kReach;
		});
	};
	for (int chunkY = 0; chunkY < WORLD_CHUNKS; ++chunkY)
	{
		for (int chunkX = 0; chunkX < WORLD_CHUNKS; ++chunkX)
		{
			Chunk* chunkPtr = m_world.getChunk(Point{ chunkX, chunkY });
			if (!chunkPtr) continue;
			Chunk& chunk = *chunkPtr;
			if (preserveExisting && !chunk.landPatches.isEmpty())
			{
				for (LandPatch& patch : chunk.landPatches) { UrbanParcel::normalize(patch.polygon); }
				continue;
			}
			chunk.landPatches.clear();
			const Point coord{ chunkX, chunkY };
			uint32 patchIndex = 0;
			Grid<bool> agriculturePatchCovered(ZONE_CELLS, ZONE_CELLS, false);
			// 公共緑地（公園・緑道沿い・緑地帯）は町の街路格子の向きに沿った区画で敷く。
			// 世界軸の16mセルのまま並べると、傾いた町では公園が街区に対して斜めの階段状に見える。
			{
				constexpr double kTile = 8.0;
				constexpr int kSpanX = 12, kSpanZ = 8;
				HashTable<int, Array<Point>> civicByTown;
				for (int row = 0; row < ZONE_CELLS; ++row)
				{
					for (int col = 0; col < ZONE_CELLS; ++col)
					{
						if (chunk.zoneMap[{ col, row }] != ZoneType::UrbanControl || chunk.buildingGrid[{ col, row }].type != BuildingType::None
							|| facilityCells.contains(zoneCellKey(coord, col, row))) { continue; }
						const Vec2 center = cellCenterXZ(coord, col, row);
						const int si = nearestSettlementIndex(m_districts, static_cast<float>(center.x), static_cast<float>(center.y));
						if (si < 0 || m_districts[si].gridAxisX.lengthSq() < 1e-6 || m_districts[si].gridAxisZ.lengthSq() < 1e-6) { continue; }
						civicByTown[si] << Point{ col, row };
					}
				}
				for (const auto& [si, cells] : civicByTown)
				{
					const auto& town = m_districts[si];
					const Vec2 axisX = town.gridAxisX.normalized(), axisZ = town.gridAxisZ.normalized();
					RectF localBounds{ Math::Inf, Math::Inf, 0, 0 };
					double right = -Math::Inf, bottom = -Math::Inf;
					constexpr float kCellSize = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;
					for (const Point cell : cells) { agriculturePatchCovered[cell] = true; }
					const Vec2 chunkCorner{ chunkX * CHUNK_SIZE, chunkY * CHUNK_SIZE };
					for (const Vec2 point : { chunkCorner, chunkCorner + Vec2{ CHUNK_SIZE, 0 }, chunkCorner + Vec2{ 0, CHUNK_SIZE }, chunkCorner + Vec2{ CHUNK_SIZE, CHUNK_SIZE } })
					{
						const Vec2 local = planLocal(town, point);
						localBounds.x = Min(localBounds.x, local.x); localBounds.y = Min(localBounds.y, local.y);
						right = Max(right, local.x); bottom = Max(bottom, local.y);
					}
					// 範囲は町の計画の緑地形状で決める。用途地域の16mセルで決めると、境界が世界軸の階段になる。
					localBounds.x = Max(localBounds.x, -town.plan.halfExtent.x); localBounds.y = Max(localBounds.y, -town.plan.halfExtent.y);
					right = Min(right, town.plan.halfExtent.x); bottom = Min(bottom, town.plan.halfExtent.y);
					const int ix0 = static_cast<int>(Floor(localBounds.x / kTile)), iz0 = static_cast<int>(Floor(localBounds.y / kTile));
					const int width = static_cast<int>(Ceil(right / kTile)) - ix0, height = static_cast<int>(Ceil(bottom / kTile)) - iz0;
					if (width <= 0 || height <= 0) { continue; }
					const auto toWorld = [&](double lx, double lz) { return town.center + axisX * lx + axisZ * lz; };
					// 区画の中心が属するセルで所有チャンクを決め、隣のチャンクと二重に敷かない。
					const auto usableAt = [&](Vec2 center)
					{
						const int col = static_cast<int>(Floor(center.x / kCellSize)) - chunkX * ZONE_CELLS;
						const int row = static_cast<int>(Floor(center.y / kCellSize)) - chunkY * ZONE_CELLS;
						if (!InRange(col, 0, ZONE_CELLS - 1) || !InRange(row, 0, ZONE_CELLS - 1)) { return false; }
						const ZoneType cellZone = chunk.zoneMap[{ col, row }];
						const float cx = static_cast<float>(center.x), cz = static_cast<float>(center.y);
						// 急斜面で用途地域から外れたセルも、区画の位置で平坦なら緑地に含め、外周を16mセルの階段にしない。
						bool usable = cellZone == ZoneType::UrbanControl || isUrbanLandZone(cellZone);
						if (!usable && cellZone == ZoneType::Unzoned)
						{
							const double slope = Max(Abs(m_world.sampleHeight(cx + 8, cz) - m_world.sampleHeight(cx - 8, cz)), Abs(m_world.sampleHeight(cx, cz + 8) - m_world.sampleHeight(cx, cz - 8))) / 16;
							usable = slope <= GenerationSettings::get().development_maximumZonedSlope
								&& m_world.sampleHeight(cx, cz) >= GenerationSettings::get().development_minimumZonedHeight;
						}
						if (!usable || chunk.buildingGrid[{ col, row }].type != BuildingType::None
							|| facilityCells.contains(zoneCellKey(coord, col, row))) { return false; }
						if (nearestSettlementIndex(m_districts, cx, cz) != si
							|| UrbanMorphology::sample(town.plan, planLocal(town, center)).district != UrbanMorphology::District::Civic) { return false; }
						return m_world.sampleHeight(cx, cz) > m_world.waterPlanningHeight(center.x, center.y) + 1;
					};
					const auto emit = [&](double lx0, double lz0, double lx1, double lz1, uint32 variant)
					{
						LandPatch green;
						green.id = static_cast<int>(patchIndex++);
						green.sourceParcelKey = -1;
						green.type = LandPatchType::GardenSoil;
						green.elevationOffset = GenerationSettings::get().development_fieldSurfaceLift;
						green.materialVariant = variant;
						green.polygon = { toWorld(lx0, lz0), toWorld(lx1, lz0), toWorld(lx1, lz1), toWorld(lx0, lz1) };
						UrbanParcel::normalize(green.polygon);
						chunk.landPatches << green;
					};
					Grid<bool> take(width, height, false);
					for (int z = 0; z < height; ++z)
					{
						for (int x = 0; x < width; ++x) { take[{ x, z }] = usableAt(toWorld((ix0 + x + .5) * kTile, (iz0 + z + .5) * kTile)); }
					}
					// 緑地の縁にかかる区画は2m角に細分し、曲がった緑地帯の外形を粗い鋸歯にしない。
					constexpr int kDetail = 4;
					const double detail = kTile / kDetail;
					Grid<bool> edge(width, height, false);
					for (int z = 0; z < height; ++z)
					{
						for (int x = 0; x < width; ++x)
						{
							for (const Point offset : { Point{ 1, 0 }, Point{ -1, 0 }, Point{ 0, 1 }, Point{ 0, -1 } })
							{
								const int nx = x + offset.x, nz = z + offset.y;
								if (InRange(nx, 0, width - 1) && InRange(nz, 0, height - 1) && take[{ nx, nz }] != take[{ x, z }]) { edge[{ x, z }] = true; }
							}
						}
					}
					for (int z = 0; z < height; ++z)
					{
						for (int x = 0; x < width; ++x)
						{
							if (!edge[{ x, z }]) { continue; }
							take[{ x, z }] = false;
							const double baseX = (ix0 + x) * kTile, baseZ = (iz0 + z) * kTile;
							for (int sz = 0; sz < kDetail; ++sz)
							{
								for (int sx = 0; sx < kDetail;)
								{
									if (!usableAt(toWorld(baseX + (sx + .5) * detail, baseZ + (sz + .5) * detail))) { ++sx; continue; }
									int run = 1;
									while (sx + run < kDetail && usableAt(toWorld(baseX + (sx + run + .5) * detail, baseZ + (sz + .5) * detail))) { ++run; }
									emit(baseX + sx * detail, baseZ + sz * detail, baseX + (sx + run) * detail, baseZ + (sz + 1) * detail,
										settlementCellHash(m_seed, 211, ix0 + x, iz0 + z));
									sx += run;
								}
							}
						}
					}
					for (int z = 0; z < height; ++z)
					{
						for (int x = 0; x < width; ++x)
						{
							if (!take[{ x, z }]) { continue; }
							int spanX = 0;
							while (spanX < kSpanX && x + spanX < width && take[{ x + spanX, z }]) { ++spanX; }
							int spanZ = 1;
							for (; spanZ < kSpanZ && z + spanZ < height; ++spanZ)
							{
								bool available = true;
								for (int dx = 0; dx < spanX; ++dx) { available &= take[{ x + dx, z + spanZ }]; }
								if (!available) { break; }
							}
							for (int dz = 0; dz < spanZ; ++dz) { for (int dx = 0; dx < spanX; ++dx) { take[{ x + dx, z + dz }] = false; } }
							const double lx0 = (ix0 + x) * kTile, lz0 = (iz0 + z) * kTile;
							emit(lx0, lz0, lx0 + spanX * kTile, lz0 + spanZ * kTile, settlementCellHash(m_seed, 211, ix0 + x, iz0 + z));
						}
					}
				}
			}
			for (int row = 0; row < ZONE_CELLS; ++row)
			{
				for (int col = 0; col < ZONE_CELLS; ++col)
				{
					const ZoneType zone = chunk.zoneMap[{ col, row }];
					const bool civicZone=(zone==ZoneType::UrbanControl);
					const bool agricultureZone = civicZone && chunk.buildingGrid[{col, row}].type == BuildingType::None;
					if (!isUrbanLandZone(zone) && !civicZone)
					{
						continue;
					}
					if (agricultureZone && facilityCells.contains(zoneCellKey(coord, col, row)))
					{
						continue;
					}
					if (agricultureZone && agriculturePatchCovered[{ col, row }]) continue;

					if (agricultureZone)
					{
						const int kFieldColumns = GenerationSettings::get().development_fieldColumns, kFieldRows = GenerationSettings::get().development_fieldRows;
						int width = 0;
						while (width < kFieldColumns && col + width < ZONE_CELLS &&
							   chunk.zoneMap[{col + width, row}] == zone &&
							   !facilityCells.contains(zoneCellKey(coord, col + width, row)) &&
							   chunk.buildingGrid[{col + width, row}].type == BuildingType::None &&
							   !agriculturePatchCovered[{col + width, row}])
						{
							++width;
						}
						int height = 1;
						for (; height < kFieldRows && row + height < ZONE_CELLS; ++height)
						{
							bool available = true;
							for (int x = 0; x < width; ++x)
							{
								available &= chunk.zoneMap[{col + x, row + height}] == zone &&
											 !facilityCells.contains(zoneCellKey(coord, col + x, row + height)) &&
											 chunk.buildingGrid[{col + x, row + height}].type == BuildingType::None &&
											 !agriculturePatchCovered[{col + x, row + height}];
							}
							if (!available) { break; }
						}
						constexpr float kCellSize = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;
						const Vec2 corner{ (chunkX * ZONE_CELLS + col) * kCellSize + GenerationSettings::get().development_fieldCellInset,
							(chunkY * ZONE_CELLS + row) * kCellSize + GenerationSettings::get().development_fieldCellInset };
						const double sizeX = width * kCellSize - GenerationSettings::get().development_fieldCellCombinedInset, sizeZ = height * kCellSize - GenerationSettings::get().development_fieldCellCombinedInset;
						LandPatch field;
						field.id = static_cast<int>(patchIndex++);
						field.sourceParcelKey = -1;
						field.type = civicZone ? LandPatchType::GardenSoil : LandPatchType::FarmField;
						field.elevationOffset = GenerationSettings::get().development_fieldSurfaceLift;
						field.materialVariant = settlementCellHash(m_seed, 211, chunkX * ZONE_CELLS + col, chunkY * ZONE_CELLS + row);
						const float cornerHeight = m_world.sampleHeight(static_cast<float>(corner.x),static_cast<float>(corner.y));
						const float diagonalHeight = m_world.sampleHeight(static_cast<float>(corner.x+sizeX),static_cast<float>(corner.y+sizeZ));
						if (!civicZone && Abs(cornerHeight-diagonalHeight) < GenerationSettings::get().development_paddyMaximumRelief && field.materialVariant%4u != 0u) { field.type = LandPatchType::PaddyField; }

						bool dry=true;
						for (double dz=0;dz<=sizeZ;dz+=8) for (double dx=0;dx<=sizeX;dx+=8)
						{
							const Vec2 point=corner+Vec2{dx,dz};
							dry &= m_world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y))>m_world.waterPlanningHeight(point.x,point.y)+1;
						}
						if (!dry) { continue; }
						field.polygon = { corner, corner + Vec2{ sizeX, 0 }, corner + Vec2{ sizeX, sizeZ }, corner + Vec2{ 0, sizeZ } };
						chunk.landPatches << field;
						for (int y = 0; y < height; ++y)
						{
							for (int x = 0; x < width; ++x) { agriculturePatchCovered[{ col + x, row + y }] = true; }
						}
						continue;
					}
					// 敷地は先に並列で割り付けてある。周りの建物が取り除かれて隣との境が変わる時だけ割り付け直す。
					Optional<LandPatch> lot;
					if (lotOutdated(coord, col, row)) { lot = layOutLot(chunk, col, row); }
					else if (const auto found = lots[chunkY * WORLD_CHUNKS + chunkX].find(row * ZONE_CELLS + col); found != lots[chunkY * WORLD_CHUNKS + chunkX].end()) { lot = std::move(found->second); }
					if (!lot) { continue; }
					LandPatch patch = std::move(*lot);
					patch.id = static_cast<int>(patchIndex++);
					if (patch.polygon.size() >= 3) { chunk.landPatches << patch; }
					else
					{
						// Neighboring lots left no frontage for this house; a building is never kept without its own parcel.
						DBG_LOG(U"[LandPatches] removed lotless building chunk=({}, {}) cell=({}, {}) type={}"_fmt(chunkX, chunkY, col, row, static_cast<int>(chunk.buildingGrid[{ col, row }].type)));
						chunk.buildingGrid[{ col, row }] = Building{};
						removedCells << Point{ chunkX * ZONE_CELLS + col, chunkY * ZONE_CELLS + row };
						chunk.markMeshDirty();
					}
				}
			}

			for (int y = 0; y < ZONE_CELLS; ++y)
			{
				int x = 0;
				while (x < ZONE_CELLS)
				{
					float averageHeight = 0.0f;
					int runLength = 0;
					while (x + runLength < ZONE_CELLS && hasWaterNeighbor(chunk, x + runLength, y))
					{
						averageHeight += chunk.heightMap[y][x + runLength];
						++runLength;
					}
					if (runLength <= 0)
					{
						++x;
						continue;
					}
					averageHeight /= static_cast<float>(runLength);
					const int stripWidth = Min(18, Max(6, runLength));
					int waterAbove = 0;
					int waterBelow = 0;
					for (int sx = x; sx < Min(ZONE_CELLS, x + stripWidth); ++sx)
					{
						if (y > 0 && chunk.heightMap[y - 1][sx] < GenerationSettings::get().development_coastalWaterThreshold) ++waterAbove;
						if (y + 1 < ZONE_CELLS && chunk.heightMap[y + 1][sx] < GenerationSettings::get().development_coastalWaterThreshold) ++waterBelow;
					}
					const int landwardSign = (waterAbove >= waterBelow) ? 1 : -1;
					const uint32 salt = settlementCellHash(m_seed, 97, coord.x * ZONE_CELLS + x, coord.y * ZONE_CELLS + y);
					if (averageHeight >= GenerationSettings::get().development_beachMinimumHeight && averageHeight < GenerationSettings::get().development_beachMaximumHeight)
					{
						LandPatch patch;
						patch.id = static_cast<int>(patchIndex++);
						patch.type = LandPatchType::Beach;
						const int beachDepth = 3 + static_cast<int>((salt >> 6) & 3u);
						patch.polygon = makeCoastalBandPolygon(coord, x, y, stripWidth, beachDepth, landwardSign, salt);
						patch.elevationOffset = Max(0.010f, 0.035f - averageHeight * 0.24f);
						patch.materialVariant = salt;
						chunk.landPatches << patch;
					}
					else if (averageHeight >= GenerationSettings::get().development_beachMaximumHeight && averageHeight < GenerationSettings::get().development_coastalGrassMaximumHeight)
					{
						LandPatch patch;
						patch.id = static_cast<int>(patchIndex++);
						patch.type = LandPatchType::Seawall;
						const int seawallDepth = 2 + static_cast<int>((salt >> 9) & 1u);
						patch.polygon = makeCoastalBandPolygon(coord, x, y, stripWidth, seawallDepth, landwardSign, salt ^ 0x9E3779B9u);
						patch.elevationOffset = 0.035f;
						patch.materialVariant = salt;
						chunk.landPatches << patch;
					}
					x += stripWidth;
				}
			}

		}
	}
	if (!preserveExisting && m_options.enabled(GenerationOptions::Element::Farms))
	{
		const auto farmFrames=agriculturalFrames();
		const auto fields=AgriculturalLayout::generate(m_world,m_network,m_seed,farmFrames,false,&m_trainNetwork);
		DebugLog::print(U"[AgriculturalLayout] candidates={} fields={} paddies={} tracks={} drains={} disconnected={}"_fmt(
			fields.candidates,fields.fields,fields.paddies,fields.tracks,fields.drains,fields.disconnected));
		JSON report; report[U"seed"]=m_seed; report[U"fields"]=fields.fields; report[U"tracks"]=fields.tracks;
		Array<Vec2> farmHomes;Array<const LandPatch*> farmPlots;
		for (int z=0;z<WORLD_CHUNKS;++z) { for (int x=0;x<WORLD_CHUNKS;++x)
		{
			const auto* chunk=m_world.getChunk({x,z});if (!chunk) { continue; }
			for (int row=0;row<ZONE_CELLS;++row) { for (int col=0;col<ZONE_CELLS;++col)
			{
				const auto& home=chunk->buildingGrid[{col,row}];if (home.type==BuildingType::RuralHouse || home.type==BuildingType::VillageHouse || home.type==BuildingType::Detached) { farmHomes << cellCenterXZ({x,z},col,row)+Vec2{home.offsetX,home.offsetZ}; }
			} }
			for (const auto& patch:chunk->landPatches) { if (patch.type==LandPatchType::FarmField || patch.type==LandPatchType::PaddyField) { farmPlots << &patch; } }
		} }
		constexpr double kHomeBucket=256;
		constexpr int kHomeReach=4;
		HashTable<Point,Array<Vec2>> homeBuckets;
		for (const Vec2 home:farmHomes) { homeBuckets[Point{static_cast<int>(Floor(home.x/kHomeBucket)),static_cast<int>(Floor(home.y/kHomeBucket))}] << home; }
		double maximumHomeDistance=0;int isolatedFields=0,irregularFields=0;
		Array<double> homeDistances(farmPlots.size());
		ParallelJobs::run(static_cast<int>(farmPlots.size()),[&](int index)
		{
			const auto& patch=*farmPlots[index];double nearest=Math::Inf;
			// 家は数万軒あるため格子で近傍だけを調べる。探索範囲外は孤立した田畑として範囲の値を記録する。
			const Point bucket{static_cast<int>(Floor(patch.polygon.front().x/kHomeBucket)),static_cast<int>(Floor(patch.polygon.front().y/kHomeBucket))};
			for (int dz=-kHomeReach;dz<=kHomeReach;++dz) { for (int dx=-kHomeReach;dx<=kHomeReach;++dx)
			{
				const auto found=homeBuckets.find(bucket+Point{dx,dz});if (found==homeBuckets.end()) { continue; }
				for (const Vec2 home:found->second) { double farthest=0;for (const Vec2 point:patch.polygon) { farthest=Max(farthest,home.distanceFrom(point)); }nearest=Min(nearest,farthest); }
			} }
			homeDistances[index]=Min(nearest,kHomeBucket*kHomeReach);
		});
		for (size_t index=0;index<farmPlots.size();++index)
		{
			const auto& patch=*farmPlots[index];const double nearest=homeDistances[index];
			maximumHomeDistance=Max(maximumHomeDistance,nearest);isolatedFields+=nearest>500;irregularFields+=patch.polygon.size()>4;
			if (index<64) { const Vec2 center=Polygon{patch.polygon}.centroid();report[U"fieldExamples"][index]=Array<double>{center.x,center.y,nearest}; }
		}
		report[U"ruralHomes"]=farmHomes.size();report[U"maximumHomeDistance"]=maximumHomeDistance;report[U"isolatedFields"]=isolatedFields;report[U"irregularFields"]=irregularFields;
		for (size_t index=0;index<farmFrames.size();++index)
		{
			const auto& frame=farmFrames[index];
			report[U"farmFrames"][index][U"center"]=Array<double>{frame.center.x,frame.center.y};
			report[U"farmFrames"][index][U"axis"]=Array<double>{frame.axisX.x,frame.axisX.y};
			report[U"farmFrames"][index][U"plotSize"]=Array<double>{frame.plotSize.x,frame.plotSize.y};
		}
		int town=0;
		for (const auto& settlement : m_districts)
		{
			if (settlement.kind!=MapGenerator::SettlementKind::RegionalCity) { continue; }
			const auto& plan=settlement.plan;
			const double radius=UrbanMorphology::coverageRadius(plan)+64;
			Array<int> buildings(4,0),lowRise(4,0);
			const int minX=Max(0,static_cast<int>((settlement.center.x-radius)/CHUNK_SIZE));
			const int minY=Max(0,static_cast<int>((settlement.center.y-radius)/CHUNK_SIZE));
			const int maxX=Min(WORLD_CHUNKS-1,static_cast<int>((settlement.center.x+radius)/CHUNK_SIZE));
			const int maxY=Min(WORLD_CHUNKS-1,static_cast<int>((settlement.center.y+radius)/CHUNK_SIZE));
			for (int y=minY;y<=maxY;++y) { for (int x=minX;x<=maxX;++x)
			{
				const auto* chunk=m_world.getChunk(Point{x,y}); if (!chunk) { continue; }
				for (int row=0;row<ZONE_CELLS;++row) { for (int col=0;col<ZONE_CELLS;++col)
				{
					const auto& building=chunk->buildingGrid[{col,row}];
					if (building.type==BuildingType::None || building.type==BuildingType::Farmland) { continue; }
					const Vec2 point=cellCenterXZ({x,y},col,row)+Vec2{building.offsetX,building.offsetZ};
					const Vec2 local=planLocal(settlement,point);
					if (!UrbanMorphology::contains(plan,local,22)) { continue; }
					const double depth=UrbanMorphology::outsideDepth(plan,local);
					const int belt=depth<=22 ? 0 : (depth<=250 ? 1 : (depth<=500 ? 2 : 3));
					++buildings[belt];
					lowRise[belt]+=building.type==BuildingType::Detached || building.type==BuildingType::RuralHouse || building.type==BuildingType::VillageHouse || building.type==BuildingType::LowApartment;
				} }
			} }
			double maximumDepth=0;
			for (const auto& line : plan.fringeStreets) { for (const Vec2 point : {line.begin,line.end}) { maximumDepth=Max(maximumDepth,Max(Abs(point.x)-plan.halfExtent.x,Abs(point.y)-plan.halfExtent.y)); } }
			JSON item; item[U"center"]=Array<double>{settlement.center.x,settlement.center.y};
			item[U"frontageSegments"]=static_cast<int>(plan.fringeStreets.size()); item[U"maximumDepth"]=maximumDepth;
			item[U"buildingsByDepth"]=buildings; item[U"lowRiseByDepth"]=lowRise;
			report[U"towns"][town++]=item;
			DBG_LOG(U"[SuburbanDevelopment] center=({}, {}) streets={} depth={:.1f} buildings={}"_fmt(settlement.center.x,settlement.center.y,plan.fringeStreets.size(),maximumDepth,buildings));
		}
		report.save(U"landscape_audit.json");
	}
}
SettlementDevelopment::Validation SettlementDevelopment::validateGeneratedCityConstraints() const
{
	ParcelRoadIndex roadIndex{m_network,m_trainNetwork,m_world};
	HashTable<int64, const LandPatch*> generatedParcels;
	HashTable<int, int> parcelFailures;
	// 検査は読み取りだけなので、チャンクの行ごとに並列に行い、件数だけを合わせる。
	struct ParcelRow { Array<const LandPatch*> parcels; HashTable<int, int> failures; };
	Array<ParcelRow> parcelRows(WORLD_CHUNKS);
	ParallelJobs::run(WORLD_CHUNKS, [&](int chunkY)
	{
		auto& result = parcelRows[chunkY];
		for (int chunkX = 0; chunkX < WORLD_CHUNKS; ++chunkX)
		{
			const Chunk* chunk = m_world.getChunk(Point{ chunkX, chunkY });
			if (!chunk) continue;
			for (const LandPatch& patch : chunk->landPatches)
			{
				if ((patch.type == LandPatchType::ParcelAsphalt || patch.type == LandPatchType::ParcelGravel || patch.type == LandPatchType::GardenSoil)
					&& patch.sourceParcelKey >= 0)
				{
					result.parcels << &patch;
					++result.failures[static_cast<int>(Polygon::Validate(patch.polygon))];
				}
			}
		}
	});
	for (const auto& row : parcelRows)
	{
		for (const auto* patch : row.parcels) { generatedParcels.emplace(patch->sourceParcelKey, patch); }
		for (const auto& [failure, count] : row.failures) { parcelFailures[failure] += count; }
	}

	for (const auto& [failure, count] : parcelFailures)
	{
		DebugLog::print(U"[ParcelValidation] failure={} count={}"_fmt(failure, count));
	}
	std::atomic<int> buildingCount = 0;
	std::atomic<int> noFrontageCount = 0;
	std::atomic<int> missingEdgeCount = 0;
	std::atomic<int> roadOverlapCount = 0;
	std::atomic<int> buildingOverlapCount = 0;
	std::atomic<int> frontageDistanceCount = 0;
	std::atomic<int> coastalBuildingCount = 0;
	std::atomic<int> floodedBuildingCount = 0;
	std::atomic<int> missingParcelCount = 0;
	ParallelJobs::run(WORLD_CHUNKS, [&](int chunkY)
	{
		for (int chunkX = 0; chunkX < WORLD_CHUNKS; ++chunkX)
		{
			const Point chunkCoord{ chunkX, chunkY };
			const Chunk* chunk = m_world.getChunk(chunkCoord);
			if (!chunk) continue;
			for (int row = 0; row < ZONE_CELLS; ++row)
			{
				for (int col = 0; col < ZONE_CELLS; ++col)
				{
					const Building& building = chunk->buildingGrid[{ col, row }];
					if (building.type == BuildingType::None || building.type == BuildingType::Farmland) continue;
					++buildingCount;

					const int64 cellKey = zoneCellKey(chunkCoord, col, row);
					const auto lot = generatedParcels.find(cellKey);
					if (lot == generatedParcels.end())
					{
						++missingParcelCount;
					}
					if (building.edgeId < 0)
					{
						++noFrontageCount;
					}

					const Vec2 center = cellCenterXZ(chunkCoord, col, row) + Vec2{ building.offsetX, building.offsetZ };
					// Count intersecting occupied sites, not touching party walls or internal paired homes.
					constexpr float kContactTolerance = 0.001f;
					if (overlapsExistingBuilding(m_world, chunkCoord, col, row, center.x,
						center.y, building.frontage() * .5f,
						building.angle, -kContactTolerance, true, building.depth() * .5f))
					{
						++buildingOverlapCount;
					}
					if (roadIndex.overlaps(ParcelGeometry::rectangle(center, building.frontage()*.5, building.depth()*.5, building.angle)))
					{
						++roadOverlapCount; DBG_LOG(U"[BuildingOverlap] coord=({}, {}) cell=({}, {}) type={} edge={} center=({}, {}) line={}"_fmt(chunkX,chunkY,col,row,static_cast<int>(building.type),building.edgeId,center.x,center.y,__LINE__));
					}
					const float h = sampleHeightMap(chunk->heightMap, chunkCoord, static_cast<float>(center.x), static_cast<float>(center.y));
					if (h < GenerationSettings::get().development_validationMinimumHeight)
					{
						++coastalBuildingCount; DBG_LOG(U"[BuildingTooLow] type={} center=({}, {}) ground={:.2f}"_fmt(static_cast<int>(building.type),center.x,center.y,h));
					}
					// 初期通水後の実際の水面が、敷地の地盤より上に来ていないかを確かめる。
					constexpr double kFloodTolerance = 0.05;
					if (m_world.waterSurfaceHeight(center.x, center.y) > h + kFloodTolerance)
					{
						++floodedBuildingCount; DBG_LOG(U"[BuildingFlooded] coord=({}, {}) cell=({}, {}) type={} center=({}, {}) ground={:.2f} water={:.2f}"_fmt(chunkX,chunkY,col,row,static_cast<int>(building.type),center.x,center.y,h,m_world.waterSurfaceHeight(center.x, center.y)));
					}

					const RoadEdge* edge = m_network.getEdge(building.edgeId);
					if (!edge || !edge->isRoadbedBuilt())
					{
						DBG_LOG(U"[BuildingMissingEdge] reason={} edge={} type={} center=({}, {}) cell=({}, {}, {}, {})"_fmt(
							edge ? U"unbuilt" : U"deleted", building.edgeId, static_cast<int>(building.type), center.x, center.y, chunkX, chunkY, col, row));
						++missingEdgeCount;
						continue;
					}

					EdgeProjection projection;
					if (!projectPointToEdgeXZ(m_network, building.edgeId, center, projection))
					{
						DBG_LOG(U"[BuildingMissingEdge] reason=projection edge={} type={} center=({}, {}) length={}"_fmt(
							building.edgeId, static_cast<int>(building.type), center.x, center.y, edge->length));
						++missingEdgeCount;
						continue;
					}

					const float roadOuter = roadOuterAt(*edge, projection, center);
					const float buildingHalf = building.depth() * .5f;
					const float halfWidth = building.frontage() * .5f;
					const float minimumClearance = roadOuter + buildingHalf * GenerationSettings::get().development_validationClearanceFraction;
					const float maximumDistance = maximumFrontageDistance(building, roadOuter, chunkCoord, col, row);
					if (projection.distance < minimumClearance)
					{
						++roadOverlapCount; DBG_LOG(U"[BuildingOverlap] coord=({}, {}) cell=({}, {}) type={} edge={} center=({}, {}) line={}"_fmt(chunkX,chunkY,col,row,static_cast<int>(building.type),building.edgeId,center.x,center.y,__LINE__));
					}
					const float cosA = Math::Cos(building.angle);
					const float sinA = Math::Sin(building.angle);
					int footprintInsideRoadCorners = 0;
					for (const Vec2 localCorner : { Vec2{ -halfWidth, -buildingHalf }, Vec2{ halfWidth, -buildingHalf }, Vec2{ halfWidth, buildingHalf }, Vec2{ -halfWidth, buildingHalf } })
					{
						const Vec2 corner{ center.x + localCorner.x * cosA - localCorner.y * sinA, center.y + localCorner.x * sinA + localCorner.y * cosA };
						EdgeProjection cornerProjection;
						if (projectPointToEdgeXZ(m_network, building.edgeId, corner, cornerProjection)
							&& cornerProjection.distance < roadOuter + GenerationSettings::get().development_validationCornerMargin)
						{
							++footprintInsideRoadCorners;
						}
					}
					if (footprintInsideRoadCorners >= 2)
					{
						++roadOverlapCount; DBG_LOG(U"[BuildingOverlap] coord=({}, {}) cell=({}, {}) type={} edge={} center=({}, {}) line={}"_fmt(chunkX,chunkY,col,row,static_cast<int>(building.type),building.edgeId,center.x,center.y,__LINE__));
					}
					const auto entrance = siteEntrance(*edge, projection, center, building, maximumDistance);
					if (!entrance || (lot != generatedParcels.end() && !entrance->containedIn(lot->second->polygon)))
					{
						++frontageDistanceCount; DBG_LOG(U"[InvalidFrontage] type={} center=({:.0f}, {:.0f}) distance={:.1f} maximum={:.1f} farmRoad={}"_fmt(static_cast<int>(building.type),center.x,center.y,projection.distance,maximumDistance,edge->farmAccess));
					}
				}
			}
		}
	});
	const bool parcelsValid = parcelFailures.size() == 1 && parcelFailures.contains(static_cast<int>(PolygonFailureType::OK));
	const bool passed = (parcelsValid && noFrontageCount == 0 && missingEdgeCount == 0 && missingParcelCount == 0 && roadOverlapCount == 0
		&& frontageDistanceCount == 0 && coastalBuildingCount == 0 && buildingOverlapCount == 0 && floodedBuildingCount == 0);
	const String summary = U"buildings={} noFrontage={} missingEdge={} missingParcel={} roadOverlap={} buildingOverlap={} frontageDistance={} coastal={} flooded={} passed={}"_fmt(
		buildingCount.load(), noFrontageCount.load(), missingEdgeCount.load(), missingParcelCount.load(), roadOverlapCount.load(), buildingOverlapCount.load(), frontageDistanceCount.load(), coastalBuildingCount.load(), floodedBuildingCount.load(), passed);
	DebugLog::print(U"[CityConstraintValidation] " + summary);
	return Validation{ passed, summary };
}
void SettlementDevelopment::refreshBuildingAnglesFromEdges()
{
	int updated = 0;
	for (Chunk* chunk : m_world.getActiveChunks())
	{
		if (!chunk) continue;
		bool chunkChanged = false;
		for (int row = 0; row < ZONE_CELLS; ++row)
		{
			for (int col = 0; col < ZONE_CELLS; ++col)
			{
				Building& b = chunk->buildingGrid[{ col, row }];
				if (b.type == BuildingType::None) continue;
				if (b.edgeId < 0) continue;

				const Vec2 center = cellCenterXZ(chunk->coord, col, row) + Vec2{ b.offsetX, b.offsetZ };
				EdgeProjection projection;
				if (!projectPointToEdgeXZ(m_network, b.edgeId, center, projection))
				{
					continue;
				}
				const Vec2 inward = ((center - projection.position).dot(projection.right) >= 0.0)
					? projection.right : -projection.right;
				const float newAngle = static_cast<float>(Atan2(-inward.x, inward.y));
				if (Math::Abs(newAngle - b.angle) <= 1e-4f) continue;
				b.angle = newAngle;
				chunkChanged = true;
				++updated;
			}
		}
		if (chunkChanged) chunk->markMeshDirty();
	}

	if (updated > 0)
	{
		DebugLog::print(U"[refreshBuildingAnglesFromEdges] {} buildings"_fmt(updated));
	}
}

// =============================================================================
// 提出用スクリーンショット
// =============================================================================


Array<AgriculturalLayout::Frame> SettlementDevelopment::agriculturalFrames() const
{
	Array<AgriculturalLayout::Frame> farmFrames;
		for (const auto& settlement : m_districts)
		{
			const auto& plan=settlement.plan;
			AgriculturalLayout::Frame frame;
			frame.center=settlement.center; frame.axisX=settlement.gridAxisX; frame.axisZ=settlement.gridAxisZ;
			frame.origin=settlement.center-frame.axisX*plan.halfExtent.x-frame.axisZ*plan.halfExtent.y;
			const auto columns=UrbanMorphology::streetCoordinates(plan,false),rows=UrbanMorphology::streetCoordinates(plan,true);
			frame.plotSize={columns[1]-columns[0],(rows[1]-rows[0])/4.0};
			if (plan.origin==UrbanMorphology::Origin::Planned) { frame.plannedHalfExtent=plan.halfExtent; }
			if (plan.origin!=UrbanMorphology::Origin::Rural) { frame.townHalfExtent=plan.halfExtent; frame.townFootprint=plan.footprint; }
			farmFrames << frame;
		}
	return farmFrames;
}
