#include "UrbanFacilities.hpp"
#include "ParcelRoadIndex.hpp"
#include "../world/ZoneGrid.hpp"
#include "../debug/DebugLog.hpp"
#include "../railway/RailTimetable.hpp"
#include "RoadAlignment.hpp"

namespace UrbanFacilities
{
	namespace
	{
		struct Site
		{
			Vec2 center;
			double angle;
			double radius;
			ParcelGeometry::Quad footprint;
		};
		struct Candidate
		{
			Building building;
			Vec2 center;
			double score;
			double intensity = 0;
			uint8 preferredTower = 0;
		};
		Vec2 local(const MapGenerator::Settlement& town, Vec2 point)
		{
			const Vec2 delta = point - town.center;
			return {delta.dot(town.gridAxisX), delta.dot(town.gridAxisZ)};
		}
		Vec2 position(const MapGenerator::Settlement& town, Vec2 point)
		{
			return town.center + town.gridAxisX * point.x + town.gridAxisZ * point.y;
		}
		bool reserved(const MapGenerator::Settlement& town, const ParcelGeometry::Quad& footprint)
		{
			Array<Vec2> points;
			for (const auto corner : footprint)
			{
				const Vec2 point = local(town, corner);
				if (UrbanMorphology::isReservedGreen(town.plan, point))
				{
					return true;
				}
				points << point;
			}
			const Polygon polygon{points};
			for (const auto& park : town.plan.neighborhoodParks)
			{
				if (polygon.intersects(park))
				{
					return true;
				}
			}
			return false;
		}
		/// @brief 高層ビル1棟の採算。床の賃料から、高いほど1床あたりが急に高くなる工事費を引く。
		/// 高さや棟数の上限は決めず、街の人口と場所の便利さに見合う高さのビルだけが黒字になる。
		/// @param population 街の人口
		/// @param supplied すでに建てた高層ビルの延べ床面積 [m²]。供給が増えるほど賃料が下がる
		double towerProfit(const OfficeTowerShape& shape, double intensity, double population, double supplied)
		{
			const auto& settings = GenerationSettings::get();
			const double rent = settings.landmarks_towerRent * Square(intensity)
				* std::pow(population / settings.landmarks_towerRentPopulation, settings.landmarks_towerRentPopulationPower)
				* (1 - (supplied + shape.floorArea * .5) / (population * settings.landmarks_towerFloorPerPerson));
			const double cost = 1 + Square(shape.height / settings.landmarks_towerCostHeight);
			return shape.floorArea * (rent - cost);
		}
		double townPopulation(const MapGenerator::Settlement& town)
		{
			return town.plan.halfExtent.x * town.plan.halfExtent.y * 4 / 1'000'000 * GenerationSettings::get().landmarks_townPopulationDensity;
		}
	} // namespace
	Result generate(World& world, const RoadNetwork& roads, const TrainNetwork& trains,
		const Array<MapGenerator::Settlement>& districts, uint64 seed)
	{
		Result result;
		const auto& settings = GenerationSettings::get();
		ParcelRoadIndex roadSpace{roads, true};
		roadSpace.addRailway(trains,&world);
		Array<Site> occupied;
		// 中心セルが遠い大規模敷地も、物理的な外周で除外する。
		for (int z = 0; z < WORLD_CHUNKS; ++z)
		{
			for (int x = 0; x < WORLD_CHUNKS; ++x)
			{
				const auto* chunk = world.getChunk({x, z});
				if (!chunk)
				{
					continue;
				}
				for (int row = 0; row < ZONE_CELLS; ++row)
				{
					for (int col = 0; col < ZONE_CELLS; ++col)
					{
						const auto& building = chunk->buildingGrid[{col, row}];
						if (building.type == BuildingType::None || building.type == BuildingType::Farmland)
						{
							continue;
						}
						const Vec2 center =
							ZoneGrid::cellCenterXZ({x, z}, col, row) + Vec2{building.offsetX, building.offsetZ};
						const double half = buildingFootprintXZ(building.type) * .5 + .5;
						occupied << Site{center, building.angle, half * 1.415,
							ParcelGeometry::footprint(center, half, building.angle)};
					}
				}
			}
		}
		for (const auto& town : districts)
		{
			const bool satelliteTown=town.plan.origin==UrbanMorphology::Origin::Planned && town.plan.scale==1;
			if ((town.plan.scale != 0 && !satelliteTown) || !town.plan.ready)
			{
				continue;
			}
			const bool urban = town.plan.structure != UrbanStructure::Type::None;
			// 既定の校数を基準に、市街地の面積に応じて通学圏を分ける。0 は配置無効。
			const double builtArea = 4 * town.plan.halfExtent.x * town.plan.halfExtent.y * town.plan.footprint.builtShare();
			const int schools = urban && settings.landmarks_schoolCount > 0
				? Max(settings.landmarks_schoolCount, static_cast<int>(std::round(builtArea / 650'000)))
				: settings.landmarks_schoolCount;
			const Vec2 civic = town.plan.civic ? town.plan.civic->center() : town.plan.oldCore;
			constexpr int kMaximumTowers = 200; // 棟数は採算で決まる。これは繰り返しの歯止め
			const std::array<std::pair<BuildingType, int>, 5> requests{
				{{BuildingType::CityHall, satelliteTown ? 0 : settings.landmarks_cityHallCount},
					{BuildingType::ShoppingMall, satelliteTown ? 0 : settings.landmarks_mallCount},
					{BuildingType::Hospital, satelliteTown ? 0 : settings.landmarks_hospitalCount},
					{BuildingType::School, satelliteTown ? 1 : schools},
					{BuildingType::OfficeTower, satelliteTown ? 0 : kMaximumTowers}}};
			for (const auto [type, wanted] : requests)
			{
				if (wanted <= 0)
				{
					continue;
				}
				Array<Candidate> candidates;
				Array<Vec2> selected;
				const double half = buildingFootprintXZ(type) * .5;
				for (const auto& edge : roads.edges())
				{
					if (edge.id < 0 || !edge.isRoadbedBuilt() || !edge.hasRoadLanes() || edge.useElevation ||
						edge.tunnel || (edge.roadType != RoadType::LocalRoad && edge.roadType != RoadType::Arterial))
					{
						continue;
					}
					if (type == BuildingType::ShoppingMall &&
						(edge.roadType != RoadType::Arterial ||
							edge.totalWidth() < settings.landmarks_mallMinimumRoadWidth))
					{
						continue;
					}
					const auto curve = roads.getBezier(edge.id);
					if (!curve)
					{
						continue;
					}
					// 丁字路の向かいや直線の分割点では、接道する1辺より広い敷地を取れる。
					// 間口が短い場合も道路の中央を候補にし、交差道路・線路との重なりは敷地全体で調べる。
					// ニュータウンの校地では、緑道や丁字路で分割された通りにも校門を取れる。
					// 交差点の手前には門の幅だけ残し、隣の区間にまたがる校舎は敷地全体で道路との干渉を判定する。
					const bool schoolGate = satelliteTown && type == BuildingType::School;
					const double inset = schoolGate ? 3.0 : half + settings.landmarks_setback;
					const double spacing = schoolGate ? Min(8., settings.landmarks_siteSampleSpacing) : settings.landmarks_siteSampleSpacing;
					double start = edge.cutoffA + inset;
					double end = edge.length - edge.cutoffB - inset;
					if (urban && start > end && edge.length > edge.cutoffA + edge.cutoffB)
					{
						start = end = (edge.length + edge.cutoffA - edge.cutoffB) * .5;
					}
					for (double arc = start; arc <= end; arc += spacing)
					{
						const Vec3 point = curve->positionAt(static_cast<float>(arc));
						const Vec3 right3 = tangentToRight(curve->tangentAt(static_cast<float>(arc)));
						const Vec2 right{right3.x, right3.z};
						for (const int sign : {-1, 1})
						{
							const Vec2 normal = right * sign;
							const Vec2 center = Vec2{point.x, point.z} +
												normal * (edge.totalWidth() * .5 + half + settings.landmarks_setback);
							const Vec2 p = local(town, center);
							const double radius =
								Max(Abs(p.x) / town.plan.halfExtent.x, Abs(p.y) / town.plan.halfExtent.y);
							if (radius > settings.landmarks_mallMaximumRadius && type == BuildingType::ShoppingMall) { continue; }
							if (type != BuildingType::ShoppingMall && (radius > .94 || (urban && !UrbanMorphology::inCore(town.plan, p)))) { continue; }
							const auto use = UrbanMorphology::sample(town.plan, p);
							const double intensity = UrbanMorphology::downtownIntensity(town.plan, p);
							if (type == BuildingType::ShoppingMall)
							{
								if (radius < settings.landmarks_mallMinimumRadius)
								{
									continue;
								}
							}
							else if (use.district == UrbanMorphology::District::Industry)
							{
								continue;
							}
							if (type == BuildingType::OfficeTower &&
								(intensity < settings.landmarks_towerMinimumIntensity ||
									use.district == UrbanMorphology::District::Civic))
							{
								continue;
							}
							if (type == BuildingType::School && (intensity > .72 || radius < .32))
							{
								continue;
							}
							double score = (type == BuildingType::CityHall || (satelliteTown && type == BuildingType::School))
											   ? p.distanceFrom(civic)
											   : p.distanceFrom(Vec2{0, town.plan.halfExtent.y * .60});
							if (type == BuildingType::ShoppingMall)
							{
								score = Abs(radius - 1.18) * 1000;
							}
							else if (urban && type == BuildingType::School)
							{
								score = Abs(radius - .58) * 500 - Min(220., town.plan.footprint.builtDistance(p));
							}
							score += static_cast<double>(UrbanMorphology::mix(seed + static_cast<uint64>(edge.id) * 31 +
																			  static_cast<uint64>(arc)) %
														 100) *
									 .01;
							Building building;
							building.type = type;
							building.edgeId = edge.id;
							building.edgeT = curve->tFromArcLength(static_cast<float>(arc));
							building.angle = static_cast<float>(Atan2(-normal.x, normal.y));
							uint8 preferredTower = 0;
							if (type == BuildingType::OfficeTower)
							{
								Point coord;
								int col = 0, row = 0;
								ZoneGrid::worldToZoneCell(static_cast<float>(center.x), static_cast<float>(center.y), coord, col, row);
								preferredTower = buildingModelVariant(type, coord.x * ZONE_CELLS + col, coord.y * ZONE_CELLS + row);
							}
							// 主要駅の表通りには商業床の需要が集まる。副駅や裏通りは従来の採算のまま。
							double demand = intensity;
							if (urban && type == BuildingType::OfficeTower && edge.roadType == RoadType::Arterial)
							{
								for (const auto& hub : town.plan.centers)
								{
									if (!hub.rail || !UrbanStructure::isPrimary(hub)) { continue; }
									const double nearStation = Clamp(1 - p.distanceFrom(hub.position) / 350., 0., 1.);
									demand = Max(demand, intensity * (1 + .52 * nearStation * hub.strength));
								}
							}
							candidates << Candidate{building, center, score, demand, preferredTower};
						}
					}
				}
				const auto place = [&](Candidate candidate)
				{
					const auto footprint =
						ParcelGeometry::footprint(candidate.center, half + .5, candidate.building.angle);
					const double separation = type == BuildingType::School ? settings.landmarks_schoolSeparation
																		   : settings.landmarks_siteSeparation;
					if (selected.any([&](Vec2 point) { return point.distanceFrom(candidate.center) < separation; }))
					{
						return false;
					}
					if (roadSpace.overlaps(footprint) ||
						districts.any([&](const auto& other) { return reserved(other, footprint); }) ||
						occupied.any([&](const Site& site)
					{
						return site.center.distanceFrom(candidate.center) < site.radius + half * 1.415 &&
							   ParcelGeometry::overlaps(site.footprint, footprint);
					}))
					{
						++result.rejected;
						return false;
					}
					// 四隅だけでは見落とす池や小さな丘も、敷地内部を走査して避ける。
					bool dry = true;
					double low = Math::Inf, high = -Math::Inf;
					const int count =
						Max(1, static_cast<int>(Ceil(half * 2 / settings.landmarks_terrainSampleSpacing)));
					for (int row = 0; row <= count; ++row)
					{
						for (int col = 0; col <= count; ++col)
						{
							const Vec2 point = footprint[0] +
											   (footprint[1] - footprint[0]) * (static_cast<double>(col) / count) +
											   (footprint[3] - footprint[0]) * (static_cast<double>(row) / count);
							const auto* chunk = world.getChunk(
								{static_cast<int>(point.x) / CHUNK_SIZE, static_cast<int>(point.y) / CHUNK_SIZE});
							if (!chunk)
							{
								dry = false;
								continue;
							}
							const double height =
								world.sampleHeight(static_cast<float>(point.x), static_cast<float>(point.y));
							dry &= !std::isfinite(world.rivers().leveeRoadFloor(point)) && height >
								   world.waterPlanningHeight(point.x, point.y) + settings.development_buildingFreeboard;
							low = Min(low, height);
							high = Max(high, height);
						}
					}
					if (!dry || high - low > settings.landmarks_maximumRelief)
					{
						++result.rejected;
						return false;
					}
					Point coord;
					int col = 0, row = 0;
					ZoneGrid::worldToZoneCell(static_cast<float>(candidate.center.x),
						static_cast<float>(candidate.center.y), coord, col, row);
					auto* chunk = world.getChunk(coord);
					if (!chunk || chunk->buildingGrid[{col, row}].type != BuildingType::None)
					{
						return false;
					}
					const Vec2 offset = candidate.center - ZoneGrid::cellCenterXZ(coord, col, row);
					candidate.building.offsetX = static_cast<float>(offset.x);
					candidate.building.offsetZ = static_cast<float>(offset.y);
					chunk->buildingGrid[{col, row}] = candidate.building;
					chunk->zoneMap[{col, row}] =
						(type == BuildingType::OfficeTower || type == BuildingType::ShoppingMall)
							? ZoneType::Commercial
							: ZoneType::UrbanControl;
					chunk->markMeshDirty();
					selected << candidate.center;
					occupied << Site{candidate.center, candidate.building.angle, (half + .5) * 1.415, footprint};
					++result.placed;
					return true;
				};
				if (type == BuildingType::OfficeTower)
				{
					const double population = townPopulation(town);
					double supplied = 0;
					Array<double> heights;
					Array<uint8> plans;
					while (static_cast<int>(selected.size()) < wanted)
					{
						// 1棟建つと賃料が下がるので、残りの敷地の採算を計算し直す。
						for (auto& candidate : candidates)
						{
							// 隣接する敷地で同じ設計が続くときだけ、同じ36m区画に収まる別案も査定する。
							// 既に供給した床面積と同規模ビルとの競合をどの案にも反映する。
							const auto repeated = [&](uint8 plan)
							{
								for (size_t i=0; i<selected.size(); ++i)
								{
									if (plans[i]==plan && selected[i].distanceFromSq(candidate.center)<Square(300.)) { return true; }
								}
								return false;
							};
							const auto profit = [&](uint8 plan)
							{
								const auto& shape=kOfficeTowerShapes[plan];
								double competition=0;
								for (size_t i=0; i<selected.size(); ++i)
								{
									const double nearby=Clamp(1.-selected[i].distanceFrom(candidate.center)/420.,0.,1.);
									competition+=nearby*Clamp(1.-Abs(heights[i]-shape.height)/14.,0.,1.);
								}
								return towerProfit(shape,candidate.intensity/(1.+.28*competition),population,supplied);
							};
							uint8 chosen=candidate.preferredTower;
							double best=profit(chosen);
							if (repeated(chosen))
							{
								double alternative=0;
								for (uint8 plan=0; plan<kOfficeTowerShapes.size(); ++plan)
								{
									if (repeated(plan)) { continue; }
									const double value=profit(plan);
									if (value>alternative) { chosen=plan; alternative=value; }
								}
								if (alternative>0) { best=alternative; }
							}
							candidate.building.towerModel=static_cast<uint8>(chosen+1);
							candidate.score=-best;
						}
						candidates.remove_if([](const Candidate& candidate) { return candidate.score >= 0; });
						candidates.stable_sort_by([](const Candidate& a, const Candidate& b) { return a.score < b.score; });
						size_t tried = 0;
						while (tried < candidates.size() && !place(candidates[tried])) { ++tried; }
						if (tried == candidates.size()) { break; }
						const uint8 chosen=static_cast<uint8>(candidates[tried].building.towerModel-1);
						plans << chosen;
						supplied += kOfficeTowerShapes[chosen].floorArea;
						heights << kOfficeTowerShapes[chosen].height;
						// 建てられなかった敷地は、次の回も建てられない。
						candidates.erase(candidates.begin(), candidates.begin() + tried + 1);
					}
					DBG_LOG(U"[OfficeTowers] town={} population={:.0f} heights={}"_fmt(town.name, population, heights));
				}
				else
				{
					candidates.stable_sort_by([](const Candidate& a, const Candidate& b) { return a.score < b.score; });
					for (const auto& candidate : candidates)
					{
						if (static_cast<int>(selected.size()) >= wanted) { break; }
						place(candidate);
					}
				}
				DBG_LOG(U"[UrbanFacility] town={} type={} requested={} placed={} candidates={}"_fmt(
					town.name, static_cast<int>(type), wanted, selected.size(), candidates.size()));
			}
		}
		return result;
	}
	void generateSubways(World& world, TrainNetwork& trains, const Array<MapGenerator::Settlement>& districts)
	{
		const auto& settings = GenerationSettings::get();
		for (const auto& town : districts)
		{
			if (town.plan.scale != 0 || (town.plan.structure != UrbanStructure::Type::Metropolitan &&
											town.plan.structure != UrbanStructure::Type::CoastalHubs))
			{
				continue;
			}
			const auto hubs = UrbanStructure::stationPositions(town.plan);
			const double z = hubs.isEmpty() ? 0 : hubs.front().y;
			double start = -Min(settings.landmarks_subwayHalfLength, town.plan.halfExtent.x * .72), end = -start;
			for (const Vec2 hub : hubs)
			{
				start = Min(start, hub.x);
				end = Max(end, hub.x);
			}
			const Vec2 a = position(town, {start, z + settings.landmarks_subwayOffset}),
					   b = position(town, {end, z + settings.landmarks_subwayOffset});
			if (a.distanceFrom(b) < settings.landmarks_subwayMinimumLength)
			{
				continue;
			}
			double low = Math::Inf, high = -Math::Inf;
			bool valid = true;
			const int samples =
				Max(1, static_cast<int>(Ceil(a.distanceFrom(b) / settings.landmarks_terrainSampleSpacing)));
			for (int i = 0; i <= samples; ++i)
			{
				for (const double side : {-9.0, 0.0, 9.0})
				{
					const Vec2 point = a.lerp(b, static_cast<double>(i) / samples) + town.gridAxisZ * side;
					if (!world.getChunk(
							{static_cast<int>(point.x) / CHUNK_SIZE, static_cast<int>(point.y) / CHUNK_SIZE}))
					{
						valid = false;
						continue;
					}
					const double h = world.sampleHeight(static_cast<float>(point.x), static_cast<float>(point.y));
					low = Min(low, h);
					high = Max(high, h);
				}
			}
			// 都心下の短い地下線は、全断面で土被りを満たす最高の水平縦断を選ぶ。
			const double elevation = low - settings.landmarks_subwayDepth;
			if (!valid || high - elevation > settings.landmarks_subwayMaximumDepth)
			{
				continue;
			}
			const int stops = a.distanceFrom(b) >= settings.landmarks_subwayMinimumLength * 2 ? 3 : 2;
			Array<Vec3> points, entrances;
			ParcelRoadIndex streetSpace{trains.infrastructure(), true};
			streetSpace.addRailway(trains,&world);
			for (int i = 0; i < stops; ++i)
			{
				const Vec2 center = a.lerp(b, static_cast<double>(i) / (stops - 1));
				points << Vec3{center.x, elevation, center.y};
				Optional<Vec3> entrance;
				double nearest = Math::Inf;
				for (const auto& road : trains.infrastructure().edges())
				{
					if (road.id < 0 || !road.hasRoadLanes() || !road.isRoadbedBuilt() || road.useElevation ||
						road.tunnel || road.roadType == RoadType::Expressway)
					{
						continue;
					}
					const auto curve = trains.infrastructure().getBezier(road.id);
					if (!curve)
					{
						continue;
					}
					const Vec3 middle = curve->positionAt(curve->totalLength * .5f);
					if (Vec2{middle.x, middle.z}.distanceFrom(center) > curve->totalLength * .5 + 100)
					{
						continue;
					}
					for (float arc = road.cutoffA + 12; arc < road.length - road.cutoffB - 12; arc += 12)
					{
						const Vec3 point = curve->positionAt(arc), right = tangentToRight(curve->tangentAt(arc));
						for (const int sign : {-1, 1})
						{
							Vec3 candidate = point + right * sign * (road.totalWidth() * .5 + 7);
							const Vec2 flat{candidate.x, candidate.z};
							const double distance = flat.distanceFrom(center);
							if (distance > 100 || distance >= nearest ||
								streetSpace.overlaps(
									ParcelGeometry::footprint(flat, 5, Atan2(town.gridAxisX.y, town.gridAxisX.x))))
							{
								continue;
							}
							candidate.y =
								world.sampleHeight(static_cast<float>(flat.x), static_cast<float>(flat.y)) + .04;
							if (candidate.y < world.waterPlanningHeight(flat.x, flat.y) + 1 ||
								UrbanMorphology::isReservedGreen(town.plan, local(town, flat)))
							{
								continue;
							}
							nearest = distance;
							entrance = candidate;
						}
					}
				}
				if (!entrance)
				{
					valid = false;
					break;
				}
				entrances << *entrance;
			}
			if (!valid)
			{
				DBG_LOG(U"[SubwayOmitted] town={} reason=no-surface-access"_fmt(town.name));
				continue;
			}
			Array<int> ids;
			for (int i = 0; i < stops; ++i)
			{
				const int id = trains.addStation(points[i], U"{}地下{}"_fmt(town.name, i + 1));
				auto* node = trains.getNode(id);
				node->stationKind = StationKind::Underground;
				node->entrance = entrances[i];
				ids << id;
			}
			for (int i = 1; i < stops; ++i)
			{
				const Vec3 delta = points[i] - points[i - 1];
				const int id = trains.addEdge(
					ids[i - 1], ids[i], points[i - 1] + delta / 3, points[i - 1] + delta * 2 / 3, 70, true);
				auto* edge = trains.getEdge(id);
				TransportCrossSection::railway(*edge, true, true);
				edge->tunnel = true;
				edge->useElevation = true;
			}
			auto schedule = RailTimetable::makeDefault(trains, ids.front(), ids.back());
			schedule.name = town.name + U"地下線";
			schedule.headwaySec = static_cast<float>(settings.landmarks_subwayHeadwayMinutes * 60);
			schedule.stops.clear();
			for (const int id : ids)
			{
				schedule.stops << StopEntry{id, 30};
			}
			trains.addSchedule(schedule);
			DBG_LOG(U"[Subway] town={} stations={} length={:.0f} depth={:.1f}"_fmt(
				town.name, ids.size(), a.distanceFrom(b), high - elevation));
		}
	}
} // namespace UrbanFacilities
