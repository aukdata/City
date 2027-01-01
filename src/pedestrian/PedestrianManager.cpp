#include "PedestrianManager.hpp"
#include "../gen/GenerationSettings.hpp"
#include "../railway/RailTimetable.hpp"
#include "../railway/TrainConsist.hpp"
#include "../time/GameClock.hpp"
#include "../traffic/TrafficSpawn.hpp"
#include "../debug/DebugLog.hpp"

uint64 PedestrianManager::pairKey(int first, int second)
{
	return (static_cast<uint64>(first) << 32) | static_cast<uint32>(second);
}
uint32 PedestrianManager::random()
{
	m_random ^= m_random << 13;
	m_random ^= m_random >> 17;
	m_random ^= m_random << 5;
	return m_random;
}
void PedestrianManager::rebuild(
	const World& world, const RoadNetwork& roads, const BuildingAccessIndex& access, const TrainNetwork& trains)
{
	m_walk.rebuild(world, roads, access, trains);
	m_restDirty=true;
	m_reservedPlaces.clear();
	m_busDirty=true;
	m_garagesDirty=true;
	m_components.clear();
	m_stationSites.clear();
	m_accessRevision = access.revision();
	refreshServices(trains);
	m_nearStation.assign(m_walk.sites().size(), -1);
	m_nearParking.assign(m_walk.sites().size(), -1);
	Array<size_t> parkingSites;
	for (size_t i = 0; i < m_walk.sites().size(); ++i)
	{
		const auto& site = m_walk.sites()[i];
		m_components[m_walk.nodes()[site.node].component] << i;
		if (site.parking)
		{
			parkingSites << i;
			if (!m_parking.contains(site.key))
			{
				m_parking[site.key].available = GenerationSettings::get().pedestrians_initialParkedCars;
			}
		}
	}
	// 施設への接続は道路・敷地の変更時にだけ調べ、1万人が毎フレーム全施設を走査しない。
	HashTable<Point, Array<size_t>> parkingCells;
	constexpr double kFacilityCell = 300;
	for (const size_t index : parkingSites)
	{
		const Vec3 p = m_walk.sites()[index].entrance;
		parkingCells[{static_cast<int>(p.x / kFacilityCell), static_cast<int>(p.z / kFacilityCell)}] << index;
	}
	for (size_t i = 0; i < m_walk.sites().size(); ++i)
	{
		const auto& site = m_walk.sites()[i];
		const int component = m_walk.nodes()[site.node].component;
		double stationDistance = Square(800.0), parkingDistance = Square(500.0);
		for (size_t station = 0; station < m_walk.stations().size(); ++station)
		{
			const auto& candidate = m_walk.stations()[station];
			const double distance = site.entrance.distanceFromSq(candidate.platform);
			if (m_walk.nodes()[candidate.node].component == component && distance < stationDistance)
			{
				stationDistance = distance;
				m_nearStation[i] = static_cast<int>(station);
			}
		}
		if (m_nearStation[i] >= 0 && !site.parking)
		{
			m_stationSites[m_nearStation[i]] << i;
		}
		const Point cell{
			static_cast<int>(site.entrance.x / kFacilityCell), static_cast<int>(site.entrance.z / kFacilityCell)};
		for (int z = -2; z <= 2; ++z)
		{
			for (int x = -2; x <= 2; ++x)
			{
				const auto found = parkingCells.find(cell + Point{x, z});
				if (found == parkingCells.end())
				{
					continue;
				}
				for (const size_t candidate : found->second)
				{
					const auto& parking = m_walk.sites()[candidate];
					const double distance = site.entrance.distanceFromSq(parking.entrance);
					if (m_walk.nodes()[parking.node].component == component && distance < parkingDistance)
					{
						parkingDistance = distance;
						m_nearParking[i] = static_cast<int>(candidate);
					}
				}
			}
		}
	}
	indexStationParking();
	indexStreetParking();
	size_t stationSpaces=0;
	for (const auto& [station,keys] : m_stationSpaces) { stationSpaces+=keys.size(); }
	DBG_LOG(U"[ParkRideNetwork] spaces={} stations={} origins={} services={}"_fmt(stationSpaces,m_stationSpaces.size(),
		m_driveStation.count_if([](int i) { return i>=0; }),m_railDestinations.size()));
	m_stationQueues.clear();
	m_trainArrivals.clear();
	for (auto& person : m_people)
	{
		// 改築で店や座席の位置が変わった場合は、改めて現在地から出発地へ帰る。
		if (person.visit.node>=0)
		{
			person.visit={};
			person.finalWalk=true;
			person.state=PedestrianState::Planning;
			person.readyAt=m_now;
		}
		if (person.space>=0 && !m_walk.spaces().contains(person.space))
		{
			releaseSpace(person);
			if (person.state==PedestrianState::Parking || person.state==PedestrianState::LeavingParking) { person.finalWalk=true; }
		}
		if (person.state == PedestrianState::RidingBus || person.state == PedestrianState::WaitingBus
			|| person.state == PedestrianState::RidingCar || person.state == PedestrianState::RidingTrain
			|| ((person.state==PedestrianState::Parking || person.state==PedestrianState::LeavingParking) && person.space>=0))
		{
			continue;
		}
		person.route = {};
		person.step = 0;
		person.distance = 0;
		if (person.state == PedestrianState::Inside)
		{
			const auto home = m_walk.siteIndex(person.origin);
			if (home)
			{
				person.node = m_walk.sites()[*home].node;
				person.position = m_walk.sites()[*home].entrance;
			}
			continue;
		}
		// 駅や駐車場自体が残る編集では、待機列と乗換計画を保つ。
		if (person.state == PedestrianState::WaitingTrain)
		{
			const auto station = m_walk.stationIndex(person.fromStation);
			if (station)
			{
				// グラフの再構築で番号が変わっても、反対側の乗降面へ移さない。
				const auto service = m_servedStations.find(pairKey(person.fromStation,person.toStation));
				if (service != m_servedStations.end())
				{
					const auto& nodes = service->second;
					const auto distance = [&](int n) { return person.position.distanceFromSq(m_walk.nodes()[n].position); };
					const int nearest = *std::min_element(nodes.begin(),nodes.end(),[&](int a,int b){ return distance(a)<distance(b); });
					if (distance(nearest) <= Square(2.))
					{
						person.node = nearest;
						person.position = m_walk.nodes()[nearest].position;
						joinTrainQueue(person);
						continue;
					}
				}
			}
		}
		if (person.state == PedestrianState::WaitingCar)
		{
			const auto parking = m_walk.siteIndex(person.fromParking);
			if (parking)
			{
				const auto* garage=homeSpace(person.garageKey(person.fromParking));
				person.node = garage ? garage->node : m_walk.sites()[*parking].node;
				person.position = m_walk.nodes()[person.node].position;
				continue;
			}
		}
		const auto node = m_walk.nearestNode(person.position, 1000);
		if (node)
		{
			person.node = *node;
			person.position = m_walk.nodes()[*node].position;
			person.state = PedestrianState::Planning;
		}
		else
		{
			person.state = PedestrianState::Inside;
			person.readyAt = m_now + 2;
		}
	}
	m_dirty = false;
	m_refresh = GenerationSettings::get().pedestrians_refreshSeconds;
}
void PedestrianManager::initialize(const World& world, const RoadNetwork& roads, const BuildingAccessIndex& access,
	const TrainNetwork& trains, int population)
{
	m_people.clear();
	m_restStops.clear(); m_visitors.clear(); m_firstRestUpdate=true;
	m_parking.clear();
	m_spaceOwners.clear();
	m_trainPassengers.clear();
	m_busLines.clear();
	m_busSigns.clear();
	m_homeCars.clear();
	m_leasedSpaces.clear();
	m_departures.clear(); m_nextDispatch.clear(); m_departingLots.clear(); m_outboundCount=0;
	m_movingLots.clear();
	m_stats = {};
	m_now = 0;
	m_planCursor = 0;
	m_random = 42;
	m_targetPopulation = population < 0 ? GenerationSettings::get().pedestrians_targetPopulation : Max(0, population);
	rebuild(world, roads, access, trains);
	populate();
}
void PedestrianManager::populate()
{
	if (m_walk.sites().size() < 2)
	{
		return;
	}
	// 住民の最初の出発地は住宅から選ぶ。開発前の地図では他の出入口も使えるようにする。
	// 人口統計と同じ住宅収容人数で入居先を重み付けする。
	Array<std::pair<uint32,size_t>> homes;
	uint32 capacity=0;
	for (size_t i=0;i<m_walk.sites().size();++i)
	{
		const int occupants=buildingCapacity(m_walk.sites()[i].vehicle.type);
		if (occupants<=0) { continue; }
		capacity+=occupants;
		homes.emplace_back(capacity,i);
	}
	const int count = m_targetPopulation;
	m_people.reserve(count);
	for (int id = 0; id < count; ++id)
	{
		const auto ticket=random()%(capacity ? capacity : m_walk.sites().size());
		const auto site=std::upper_bound(homes.begin(),homes.end(),ticket,
			[](size_t value,const auto& entry){ return value<entry.first; });
		const auto& home=m_walk.sites()[site==homes.end() ? ticket : site->second];
		Pedestrian person;
		person.id = id;
		person.residence=person.origin=home.key;
		const auto type=home.vehicle.type;
		const bool apartment=type==BuildingType::HighApartment || type==BuildingType::MidApartment || type==BuildingType::LowApartment;
		person.household=apartment ? (int64{1}<<56)+id : home.key;
		person.node = home.node;
		person.position = home.entrance;
		person.speed =
			static_cast<float>(GenerationSettings::get().pedestrians_walkSpeed * (.82 + (random() % 360) * .001));
		person.readyAt = m_now + (random() % 600) * .01;
		m_people << std::move(person);
	}
	m_stats.population = count;
}
void PedestrianManager::refreshServices(const TrainNetwork& trains)
{
	m_servedStations.clear();
	for (const auto& schedule : trains.schedules())
	{
		if (!schedule.enabled || !RailTimetable::validate(trains, schedule).isEmpty())
		{
			continue;
		}
		// 途中駅の編成は手前の区間に停まる。駅と目的地の直線方位では折れ曲がる路線を判定できない。
		for (const bool reverse : {false,true})
		{
			const auto route = RailTimetable::route(trains,schedule,reverse);
			auto stops = schedule.stops;
			if (reverse) { stops.reverse(); }
			Array<Array<int>> nodes(stops.size());
			for (size_t i = 0; i < stops.size(); ++i)
			{
				const auto station = m_walk.stationIndex(stops[i].stationNodeId);
				if (!station) { continue; }
				nodes[i] = m_walk.stations()[*station].trainNodes(trains,route,i==0,TrainConsist::length(schedule.type));
			}
			for (size_t i = 0; i < stops.size(); ++i)
			{
				if (nodes[i].isEmpty()) { continue; }
				for (size_t j = i+1; j < stops.size(); ++j)
				{
					if (nodes[j].isEmpty()) { continue; }
					m_servedStations.emplace(pairKey(stops[i].stationNodeId,stops[j].stationNodeId),nodes[i]);
				}
			}
		}
	}
}
/// @brief 接道のある車室を集め、運行中の路線で別の駅に到達できる乗車駅を駐車場ごとに求める。
void PedestrianManager::indexStationParking()
{
	m_stationSpaces.clear();
	m_railDestinations.clear();
	for (const auto& [key,space] : m_walk.spaces())
	{
		if (space.station < 0) { continue; }
		const auto station=m_walk.stationIndex(space.station);
		if (!station || m_walk.nodes()[space.node].component!=m_walk.nodes()[m_walk.stations()[*station].node].component) { continue; }
		m_stationSpaces[static_cast<int>(*station)] << key;
	}
	for (auto& [index,keys] : m_stationSpaces) { keys.sort(); }
	// 徒歩で乗る人は駐車場のない駅からも、同じ列車で行ける駅を選ぶ。
	for (int index=0; index<static_cast<int>(m_walk.stations().size()); ++index)
	{
		for (size_t dest=0;dest<m_walk.stations().size();++dest)
		{
			if (m_stationSites.contains(static_cast<int>(dest)) && m_servedStations.contains(
				pairKey(m_walk.stations()[index].stationId,m_walk.stations()[dest].stationId)))
			{
				m_railDestinations[index] << static_cast<int>(dest);
			}
		}
	}
	m_driveStation.assign(m_walk.sites().size(),-1);
	for (size_t i=0;i<m_walk.sites().size();++i)
	{
		const auto& site=m_walk.sites()[i];
		const bool home=isResidentialBuildingType(site.vehicle.type);
		if (!site.parking && !home) { continue; }
		// 駅まで歩ける家は徒歩で乗車する。自家用車を他の住民の発着場にしない。
		if (home && m_nearStation[i]>=0) { continue; }
		double nearest=Square(3500.);
		for (const auto& [station,destinations] : m_railDestinations)
		{
			if (!m_stationSpaces.contains(station)) { continue; }
			const auto& target=m_walk.stations()[station];
			const double distance=site.entrance.distanceFromSq(target.platform);
			if (destinations.isEmpty() || distance<Square(310.) || distance>=nearest ||
				m_walk.nodes()[site.node].component!=m_walk.nodes()[target.node].component) { continue; }
			nearest=distance;
			m_driveStation[i]=station;
		}
		if (home && m_driveStation[i]>=0 && !m_parking.contains(site.key))
		{
			m_parking[site.key].available=1;
		}
	}
}

int PedestrianManager::parkRideOrigin(size_t source) const
{
	if (m_driveStation[source]>=0) { return static_cast<int>(source); }
	if (isResidentialBuildingType(m_walk.sites()[source].vehicle.type)) { return -1; }
	return m_nearParking[source];
}

/// @brief 同じ歩行圏の駐車場を抽出する。選択時には混んでいる駐車場の次の候補も試す。
void PedestrianManager::indexStreetParking()
{
	m_lotSpaces.clear();
	for (auto& keys : m_origins) { keys.clear(); }
	m_shoppingSites.clear();
	m_stationShops.clear();
	m_nearLots.clear();
	m_nearLots.resize(m_walk.sites().size());
	HashTable<Point,Array<int64>> cells;
	const auto bucket = [](Vec3 p) { return Point{static_cast<int>(p.x/200),static_cast<int>(p.z/200)}; };
	int count = 0, shared = 0;
	// 駅の車室キーは下位16ビットだけが場内の番号。同じ出入口ごとにまとめる。
	// 5台に2台と未契約の月極区画は買物客も使える。乗り継ぎとは同じ車室キーで排他する。
	for (const auto& [station,keys] : m_stationSpaces)
	{
		for (const int64 key : keys)
		{
			const int64 bay=key&0xffff;
			if (bay%5!=1 && bay%5!=4 && !m_walk.spaces().at(key).leaseable) { continue; }
			m_lotSpaces[key-bay] << key;
			++shared;
		}
	}
	for (const auto& [key,space] : m_walk.spaces())
	{
		if (space.lot < 0) { continue; }
		if (space.exitPath.size()>=2 && space.walkGate>=0)
		{
			m_origins[space.loadingLength>13 ? 2 : (space.loadingLength>0 ? 1 : 0)] << key;
		}
		if (space.loadingLength>0) { continue; }
		m_lotSpaces[space.lot] << key;
		++count;
	}
	DBG_LOG(U"[LotOrigins] cars={} delivery={} large={}"_fmt(m_origins[0].size(),m_origins[1].size(),m_origins[2].size()));
	for (auto& [lot,keys] : m_lotSpaces)
	{
		keys.sort();
		const int gate=m_walk.spaces().at(keys.front()).walkGate;
		cells[bucket(m_walk.nodes()[gate].position)] << lot;
	}
	int served = 0;
	for (size_t i=0; i<m_walk.sites().size(); ++i)
	{
		const auto& site=m_walk.sites()[i];
		if (site.parking) { continue; }
		const int component=m_walk.nodes()[site.node].component;
		const auto type=site.vehicle.type;
		const bool shop=type==BuildingType::Shop || type==BuildingType::NarrowShop || type==BuildingType::Office
			|| type==BuildingType::OfficeTower || type==BuildingType::UrbanConvenience;
		Array<std::pair<double,int64>> candidates;
		Array<NearbyLot> stationLots;
		const Point cell=bucket(site.entrance);
		for (const Point offset : step(Point{-1,-1},Size{3,3}))
		{
			const auto it=cells.find(cell+offset);
			if (it==cells.end()) { continue; }
			for (const auto lot : it->second)
			{
				const auto& space=m_walk.spaces().at(m_lotSpaces.at(lot).front());
				if (m_walk.nodes()[space.node].component!=component) { continue; }
				const double distance=site.entrance.distanceFromSq(m_walk.nodes()[space.walkGate].position);
				if (space.station>=0)
				{
					if ((!shop && !isResidentialBuildingType(type)) || distance>Square(195.)) { continue; }
					// 同じ駅でも道路で分かれた各駐車場は別の門を持つ。車室までの残りは利用時に加える。
					const auto route=m_walk.route(site.node,space.walkGate,768);
					if (route && route->length<=245.) { stationLots << NearbyLot{lot,route->length}; }
				}
				else if (distance<Square(190.)) { candidates.emplace_back(distance,lot); }
			}
		}
		candidates.sort();
		// 数台の小区画で候補が埋まっても、歩ける範囲の大きな駐車場を候補に残す。
		for (const auto& [distance,lot] : candidates)
		{
			if (m_nearLots[i].size()>=12) { break; }
			if (m_nearLots[i].size()<8 || m_lotSpaces.at(lot).size()>=10)
			{
				m_nearLots[i] << NearbyLot{lot};
			}
		}
		m_nearLots[i].append(stationLots);
		if (shop && !stationLots.isEmpty()) { m_stationShops[component] << i; }
		if (shop && !m_nearLots[i].isEmpty())
		{
			m_shoppingSites[component] << i;
			++served;
		}
	}
	DBG_LOG(U"[StreetParking] lots={} spaces={} destinations={} sharedStationSpaces={}"_fmt(
		m_lotSpaces.size(),count+shared,served,shared));
}

/// @brief 駐車場の各車室と同じ建物の各世帯で歩道経路を共有する。道路再構築時に候補ごと破棄する。
double PedestrianManager::walkToLot(size_t site, NearbyLot& entry)
{
	if (entry.walk<0.)
	{
		const auto& gate=m_walk.spaces().at(m_lotSpaces.at(entry.lot).front());
		const auto route=m_walk.route(m_walk.sites()[site].node,gate.walkGate,1024);
		entry.walk=route ? route->length : Math::Inf;
	}
	return entry.walk;
}

/// @brief 買い物・通勤の目的地を先に選ぶ。帰りに同じ場所から出発できる距離の範囲に限る。
bool PedestrianManager::chooseShoppingTrip(Pedestrian& person, int component)
{
	const auto it=m_shoppingSites.find(component);
	if (it==m_shoppingSites.end()) { return false; }
	// 駅前商店街は近郊からも人を集める。近くにない場合は通常の目的地を選ぶ。
	const auto central=m_stationShops.find(component);
	const bool downtown=central!=m_stationShops.end() && random()%4==0;
	for (int attempt=0; attempt<32; ++attempt)
	{
		const auto& destinations=(downtown && attempt<8) ? central->second : it->second;
		const auto& site=m_walk.sites()[destinations[random()%destinations.size()]];
		const double distance=person.position.distanceFromSq(site.entrance);
		if (distance<Square(180.) || distance>Square(1200.)) { continue; }
		return beginTrip(person.id,site.key,PedestrianTripMode::Car);
	}
	return false;
}

bool PedestrianManager::chooseRailTrip(Pedestrian& person,size_t source,bool drive)
{
	int station=m_nearStation[source];
	if (drive)
	{
		const int parking=parkRideOrigin(source);
		if (parking<0 || m_driveStation[parking]<0) { return false; }
		station=m_driveStation[parking];
		if (m_parking[m_walk.sites()[parking].key].available<=0 || m_stationSpaces.at(station).none(
			[&](int64 key) { return !m_spaceOwners.contains(key) && !m_leasedSpaces.contains(key); })) { return false; }
	}
	const auto service=m_railDestinations.find(station);
	if (service==m_railDestinations.end()) { return false; }
	const auto& lines=service->second;
	// 近距離の駅を優先しつつ、直通列車で通う住民も残す。
	int stop=lines[random()%lines.size()];
	const auto distance=[&](int dest)
	{
		return m_walk.stations()[dest].platform.distanceFromSq(m_walk.stations()[station].platform);
	};
	for (int i=0;i<2;++i)
	{
		const int other=lines[random()%lines.size()];
		if (distance(other)<distance(stop)) { stop=other; }
	}
	const auto& candidates=m_stationSites.at(stop);
	const auto& destination=m_walk.sites()[candidates[random()%candidates.size()]];
	return beginTrip(person.id,destination.key,drive ? PedestrianTripMode::ParkAndRide : PedestrianTripMode::Train);
}

/// @brief 近隣の住民が散歩や食事に出る。広場の席と駅ビルの店内は一人ずつ予約する。
bool PedestrianManager::visitPlaza(Pedestrian& person,size_t source)
{
	const int station=m_nearStation[source];
	if (station<0 || person.bus>=0 || person.space>=0) { return false; }
	const auto& place=m_walk.stations()[station];
	const double distance=person.position.distanceFromSq(place.platform);
	if (distance>Square(510.) || (place.benches.isEmpty() && place.shops.isEmpty())) { return false; }
	const uint32 choice=random()%100;
	const bool rest=choice<14 && !place.benches.isEmpty();
	if (!rest && (place.shops.isEmpty() || choice>=(distance<Square(255.) ? 48u : 30u))) { return false; }
	const auto& stops=rest ? place.benches : place.shops;
	const size_t first=random()%stops.size();
	for (size_t i=0;i<stops.size();++i)
	{
		const auto& stop=stops[(first+i)%stops.size()];
		if (!m_reservedPlaces.insert(stop.node).second) { continue; }
		person.destination=person.origin;
		person.mode=PedestrianTripMode::Walk;
		person.visit=stop;
		resumeWalk(person,person.node,false);
		return true;
	}
	return false;
}

void PedestrianManager::chooseTrip(Pedestrian& person)
{
	auto source = m_walk.siteIndex(person.origin);
	if (!source)
	{
		if (m_walk.sites().isEmpty())
		{
			person.readyAt = m_now + 10;
			return;
		}
		source = random() % m_walk.sites().size();
		person.origin = m_walk.sites()[*source].key;
	}
	person.node = m_walk.sites()[*source].node;
	person.position = m_walk.sites()[*source].entrance;
	// 用事を終えた運転者は、同じ駅まで列車で戻って自分の車を引き取る。
	if (person.space>=0)
	{
		if (person.mode == PedestrianTripMode::DriveAndWalk && m_walk.siteIndex(person.home))
		{
			person.returning = true;
			person.destination = person.home;
			startFinalWalk(person, person.node);
			return;
		}
		if (m_walk.siteIndex(person.home) && m_walk.stationIndex(person.toStation) && m_walk.stationIndex(person.fromStation))
		{
			if (!person.returning) { std::swap(person.fromStation,person.toStation); }
			person.returning=true;
			person.mode=PedestrianTripMode::Train;
			person.destination=person.home;
			resumeWalk(person,person.node,false);
			return;
		}
		releaseSpace(person);
	}
	if (person.workplace>=0 && person.origin==person.residence)
	{
		const auto job=m_walk.siteIndex(person.workplace);
		const auto* garage=homeSpace(person.household);
		if (job && garage && m_carsEnabled && !m_nearLots[*job].isEmpty() &&
			m_walk.nodes()[person.node].component==m_walk.nodes()[m_walk.sites()[*job].node].component)
		{
			if (m_homeCars.at(person.household).state!=GarageState::Parked)
			{
				person.readyAt=m_now+15;
				return;
			}
			if (beginTrip(person.id,person.workplace,PedestrianTripMode::Car))
			{
				person.nextShift=m_now+GameClock::kSecondsPerGameDay;
				return;
			}
		}
		person.workplace=-1;
	}
	// 駐車できず徒歩で出勤したときにも自宅へ戻る。
	if (person.origin==person.workplace && beginTrip(person.id,person.residence,PedestrianTripMode::Walk)) { return; }
	if (visitPlaza(person,*source)) { return; }
	if (!m_busLines.empty() && chooseBusTrip(person)) { return; }
	const int component = m_walk.nodes()[person.node].component;
	const auto& local = m_components.at(component);
	if (local.size() < 2)
	{
		person.readyAt = m_now + 30;
		return;
	}
	PedestrianTripMode mode = PedestrianTripMode::Walk;
	size_t destination = local[random() % local.size()];
	const uint32 preference = random() % 100;
	const auto car=m_homeCars.find(person.garageKey(person.origin));
	const bool canDrive=m_carsEnabled && car!=m_homeCars.end() &&
		person.residence==person.origin && car->second.state==GarageState::Parked;
	if (canDrive && preference<18 && chooseRailTrip(person,*source,true)) { return; }
	if (canDrive && preference>=28 && preference<55 && chooseShoppingTrip(person,component)) { return; }
	if (preference<28 && chooseRailTrip(person,*source,false)) { return; }
	{
		// 徒歩は近い目的地を優先。車を使う住民は別の駐車場がある敷地を探す。
		double best = Math::Inf;
		for (int attempt = 0; attempt < 16; ++attempt)
		{
			const size_t candidate = local[random() % local.size()];
			if (candidate == *source)
			{
				continue;
			}
			const double distance = person.position.distanceFromSq(m_walk.sites()[candidate].entrance);
			if (canDrive && preference < 55 && !m_nearLots[candidate].isEmpty() && m_nearParking[*source] >= 0 && m_nearParking[candidate] >= 0 &&
				m_nearParking[*source] != m_nearParking[candidate] && distance > Square(300.0))
			{
				destination = candidate;
				mode = PedestrianTripMode::Car;
				break;
			}
			const double score = Abs(distance - Square(350.0));
			if (score < best)
			{
				best = score;
				destination = candidate;
			}
		}
	}
	if (!beginTrip(person.id, m_walk.sites()[destination].key, mode))
	{
		person.readyAt = m_now + 3;
	}
}
void PedestrianManager::update(double dt, Vec3 camera, const World& world, const RoadNetwork& roads,
	const SimGraph& graph, VehicleManager& vehicles, TrainNetwork& network, TrainManager& trains, const BusSystem* buses)
{
	if (dt <= 0)
	{
		return;
	}
	Stopwatch timer{StartImmediately::Yes};
	m_now += dt;
	m_refresh -= dt;
	m_stepDt = dt;
	m_stats.planned = m_stats.nearUpdates = m_stats.farUpdates = m_stats.expansions = 0;
	if (m_dirty || (m_refresh <= 0 && vehicles.buildingAccess().revision() != m_accessRevision))
	{
		rebuild(world, roads, vehicles.buildingAccess(), network);
	}
	else if (m_refresh <= 0)
	{
		refreshServices(network);
		indexStationParking();
		m_refresh = GenerationSettings::get().pedestrians_refreshSeconds;
	}
	if (m_people.isEmpty() && m_targetPopulation > 0 && m_walk.sites().size() >= 2)
	{
		populate();
	}
	if (buses) { updateBuses(*buses,roads,vehicles); }
	if (m_carsEnabled) { updateGarages(vehicles); }
	transfers(vehicles, graph, roads, network, trains);
	updateParking(vehicles,graph,roads);
	if (m_carsEnabled) { moveDepartures(vehicles,graph); updateRestStops(vehicles,graph,roads,world); }
	m_busyCrossings.clear();
	m_busyJunctions.clear();
	for (const auto& vehicle : vehicles.vehicles())
	{
		if (vehicle.location == VehicleLocation::OnConnection)
		{
			// 交差点内では車が通る二つの横断歩道を保護し、平行する横断は妨げない。
			const auto* light = vehicles.getTrafficLight(vehicle.connectionNodeId);
			if (light && light->crossings().separated())
			{
				m_busyJunctions.insert(vehicle.connectionNodeId);
				continue;
			}
			const auto* joint=roads.getNode(vehicle.connectionNodeId);
			bool resolved=false;
			if (joint) for (const auto& turn : joint->laneConnections)
			{
				if (turn.id!=vehicle.connectionId) { continue; }
				m_busyCrossings.insert(pairKey(joint->id,turn.fromEdgeId));
				m_busyCrossings.insert(pairKey(joint->id,turn.toEdgeId));
				resolved=true;
				break;
			}
			if (!resolved) { m_busyJunctions.insert(vehicle.connectionNodeId); }
			continue;
		}
		const auto found = m_walk.crossingArcs().find(vehicle.currentEdge);
		if (found == m_walk.crossingArcs().end()) { continue; }
		const auto* edge = roads.getEdge(vehicle.currentEdge);
		if (!edge) { continue; }
		// 渋滞や右左折待ちで横断位置に車体が残っている間も、次の歩行者は歩道で待つ。
		const float clearance = vehicle.speed < .3f
			? static_cast<float>(TrafficSpawn::vehicleLength(vehicle.type)) * .5f + .4f : 18 + vehicle.speed * 2;
		if (Abs(vehicle.arcPos - found->second[0]) < clearance)
		{
			m_busyCrossings.insert(pairKey(edge->nodeA, edge->id));
		}
		if (Abs(vehicle.arcPos - found->second[1]) < clearance)
		{
			m_busyCrossings.insert(pairKey(edge->nodeB, edge->id));
		}
	}
	const double nearSq = Square(GenerationSettings::get().pedestrians_nearDistance);
	HashSet<int> crossingPedestrians;
	HashSet<uint64> crossingSections;
	for (auto& person : m_people)
	{
		if (person.state==PedestrianState::Resting && person.readyAt<=m_now)
		{
			m_reservedPlaces.erase(person.visit.node);
			if (person.visit.shop && person.id<2000)
			{
				DBG_LOG(U"[StationShop] leave person={} node={} returnTo={} time={:.1f}"_fmt(
					person.id,person.visit.node,person.destination,m_now));
			}
			person.visit={};
			startFinalWalk(person,person.node);
		}
		if (person.state == PedestrianState::Inside && person.readyAt <= m_now)
		{
			chooseTrip(person);
		}
		if (person.state == PedestrianState::WaitingTrain &&
			m_now - person.waitingSince > GenerationSettings::get().pedestrians_maximumTrainWait &&
			(person.space<0 || !m_servedStations.contains(pairKey(person.fromStation,person.toStation))))
		{
			startFinalWalk(person, person.node);
		}
		if (person.state != PedestrianState::Walking)
		{
			continue;
		}
		const bool near = person.position.distanceFromSq(camera) < nearSq;
		const bool crossing = person.step < person.route.steps.size() &&
							  m_walk.links()[Abs(person.route.steps[person.step]) - 1].crossingNode >= 0;
		const double interval = (near || crossing) ? 0 : GenerationSettings::get().pedestrians_farUpdateSeconds;
		if (m_now - person.sampledAt >= interval)
		{
			advance(person, m_now - person.sampledAt, roads, vehicles);
			person.sampledAt = m_now;
			if (near)
			{
				++m_stats.nearUpdates;
			}
			else
			{
				++m_stats.farUpdates;
			}
		}
		if (person.state == PedestrianState::Walking && person.step < person.route.steps.size())
		{
			const auto& link = m_walk.links()[Abs(person.route.steps[person.step]) - 1];
			if (link.crossingNode >= 0 && person.distance > 0.f)
			{
				crossingPedestrians.insert(link.crossingNode);
				crossingSections.insert(VehicleManager::crossingKey(link.crossingNode,link.crossingEdge));
			}
		}
	}
	for (auto& [station, queue] : m_stationQueues)
	{
		queue.remove_if([&](int id)
		{ return m_people[id].state != PedestrianState::WaitingTrain || m_people[id].fromStation != station; });
	}
	vehicles.setPedestrianCrossings(std::move(crossingPedestrians),std::move(crossingSections));
	const int budget = GenerationSettings::get().pedestrians_routesPerUpdate;
	for (size_t scanned = 0; scanned < m_people.size() && m_stats.planned < budget; ++scanned)
	{
		m_planCursor = (m_planCursor + 1) % m_people.size();
		auto& person = m_people[m_planCursor];
		if (person.state == PedestrianState::Planning && person.readyAt <= m_now)
		{
			plan(person);
		}
	}
	m_stats.population = static_cast<int>(m_people.size());
	m_stats.waitingBus=m_stats.ridingBus=0;
	m_stats.walking = m_stats.waitingTrain = m_stats.ridingTrain = m_stats.waitingCar = m_stats.ridingCar = 0;
	for (const auto& person : m_people)
	{
		m_stats.walking += person.state == PedestrianState::Walking;
		m_stats.waitingBus += person.state==PedestrianState::WaitingBus;
		m_stats.ridingBus += person.state==PedestrianState::RidingBus;
		m_stats.waitingTrain += person.state == PedestrianState::WaitingTrain;
		m_stats.ridingTrain += person.state == PedestrianState::RidingTrain;
		m_stats.waitingCar += person.state == PedestrianState::WaitingCar || person.state == PedestrianState::LeavingParking;
		m_stats.ridingCar += person.state == PedestrianState::RidingCar;
	}
	// 自動補充が空きをすべて埋める前に、駐車場で待つ住民の分を確保する。
	vehicles.setPassengerDemand(m_stats.waitingCar);
	m_stats.updateMs = timer.msF();
}
