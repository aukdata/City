#include "../traffic/TrafficSpawn.hpp"
#include "PedestrianManager.hpp"
#include "../gen/GenerationSettings.hpp"
#include "../railway/TrainConsist.hpp"
#include "../traffic/BusSystem.hpp"
#include "../debug/DebugLog.hpp"

/// @brief 停留所と同じ側の歩道、ロータリーの乗り場、それぞれの徒歩圏の建物を結ぶ。
void PedestrianManager::indexBuses(const BusSystem& buses,const RoadNetwork& roads)
{
	m_busDirty=false;
	m_busLines.clear();
	m_busSigns.clear();
	for (const auto& shuttle : buses.shuttles())
	{
		const auto& door=shuttle.trip.stop;
		const auto station=m_walk.stationIndex(shuttle.station), site=m_walk.siteIndex(door.buildingKey);
		if (shuttle.suspended || !station || !site) { continue; }
		const auto& plaza=m_walk.stations()[*station];
		const auto& curb=m_walk.sites()[*site];
		const auto curve=roads.getBezier(door.edgeId);
		if (plaza.busNode<0 || curb.sidewalk<0 || !curve || curb.vehicle.edgeId!=door.edgeId
			|| curb.vehicle.lane!=door.lane || Abs(curb.vehicle.arc-door.arc)>1.5f) { continue; }
		const Vec3 onWalk=m_walk.nodes()[curb.sidewalk].position;
		const Vec3 lateral=onWalk-curve->positionAt(door.arc);
		Vec3 along=curve->tangentAt(door.arc);
		along.y=0;
		if (along.lengthSq()<.01) { continue; }
		along.normalize();
		const double side=Vec3{along.z,0,-along.x}.dot(lateral);
		if (Abs(side)<.5) { continue; }
		auto& line=m_busLines[shuttle.id];
		line.stops[0].node=plaza.busNode;
		line.stops[0].back=plaza.queueDirection;
		line.stops[1].node=curb.sidewalk;
		line.stops[1].back=side>0 ? along : -along;
		const Vec3 back=line.stops[1].back;
		const Vec3 towardLane{-back.z,0,back.x};
		const Vec3 post=onWalk-back*3.55+towardLane*.29;
		m_busSigns << BusSign{post,back};
		for (auto& stop : line.stops)
		{
			const auto& node=m_walk.nodes()[stop.node];
			const auto buildings=m_components.find(node.component);
			if (buildings==m_components.end()) { continue; }
			for (const auto index : buildings->second)
			{
				const auto& target=m_walk.sites()[index];
				if (target.parking || target.entrance.distanceFromSq(node.position)>Square(148.)) { continue; }
				const auto kind=target.vehicle.type;
				if (kind==BuildingType::Shop || kind==BuildingType::NarrowShop || kind==BuildingType::Office
					|| kind==BuildingType::OfficeTower || kind==BuildingType::UrbanConvenience) { stop.sites << index; }
			}
		}
	}
	// 道路の編集後は同じ便と乗客を引き継ぎ、停留所がなくなれば近くの歩道から徒歩に切り替える。
	for (auto& person : m_people)
	{
		if (person.bus<0) { continue; }
		const auto found=m_busLines.find(person.bus);
		if (found==m_busLines.end())
		{
			person.bus=-1;
			person.home=-1;
			person.mode=PedestrianTripMode::Walk;
			if (person.state==PedestrianState::WaitingBus || person.state==PedestrianState::RidingBus)
			{
				if (const auto node=m_walk.nearestNode(person.position)) { startFinalWalk(person,*node); }
				else { person.state=PedestrianState::Inside; person.carrier=-1; }
			}
			continue;
		}
		auto& line=found->second;
		if (person.state==PedestrianState::RidingBus) { line.passengers << person.id; }
		if (person.state==PedestrianState::WaitingBus)
		{
			person.node=line.stops[person.fromStop].node;
			line.stops[person.fromStop].queue << person.id;
		}
	}
	for (auto& [id,line] : m_busLines)
	{
		for (auto& stop : line.stops)
		{
			stop.queue.sort_by([&](int a,int b){ return m_people[a].waitingSince<m_people[b].waitingSince; });
			arrangeBusQueue(stop,stop.node==line.stops[0].node);
		}
	}
}

/// @brief 駅周辺と沿線の商店・勤務先への移動。用事の後は反対側から乗って出発地へ戻る。
bool PedestrianManager::chooseBusTrip(Pedestrian& person)
{
	if (person.bus>=0 && m_busLines.contains(person.bus) && m_walk.siteIndex(person.home))
	{
		person.fromStop=1-person.fromStop;
		person.destination=person.home;
		resumeWalk(person,person.node,false);
		return true;
	}
	for (const auto& [id,line] : m_busLines)
	{
		for (int i=0;i<2;++i)
		{
			const auto& start=line.stops[i];
			const auto& end=line.stops[1-i];
			const auto& boarding=m_walk.nodes()[start.node];
			if (start.queue.size()>=10 || end.sites.isEmpty() || m_walk.nodes()[person.node].component!=boarding.component) { continue; }
			const double access=person.position.distanceFrom(boarding.position);
			if (access>175. || random()%100>=48) { continue; }
			for (int trial=0;trial<6;++trial)
			{
				const auto& dest=m_walk.sites()[end.sites[random()%end.sites.size()]];
				const double walk=access+dest.entrance.distanceFrom(m_walk.nodes()[end.node].position);
				if (walk+105.>dest.entrance.distanceFrom(person.position)) { continue; }
				if (!beginTrip(person.id,dest.key,PedestrianTripMode::Bus)) { continue; }
				person.home=person.origin;
				person.bus=id;
				person.fromStop=i;
				return true;
			}
		}
	}
	return false;
}

/// @brief 広場は上屋内で二列、歩道は縁石に沿って一列に並ぶ。前扉付近は降車用に空ける。
void PedestrianManager::arrangeBusQueue(const BusEnd& stop,bool station)
{
	const Vec3 face{-stop.back.z,0,stop.back.x};
	for (size_t i=0;i<stop.queue.size();++i)
	{
		auto& person=m_people[stop.queue[i]];
		const double distance=station ? 1.05+.78*(i/2) : .74*i-2.55;
		const double side=(station ? -.72*(i%2) : 0.)+(person.id%7-3)*.049;
		person.position=m_walk.nodes()[stop.node].position+stop.back*(distance+.026*(person.id%5-2))+face*side;
		const Vec3 view=face*(.36+(person.id%9)*.17)-stop.back*(i>0 ? .92 : -.34);
		person.heading=static_cast<float>(Math::Atan2(view.x,view.z)+(person.id%11-5)*.087);
	}
}

void PedestrianManager::joinBusQueue(Pedestrian& person)
{
	const auto it=m_busLines.find(person.bus);
	if (it==m_busLines.end() || it->second.stops[person.fromStop].queue.size()>=12)
	{
		person.bus=-1;
		person.home=-1;
		startFinalWalk(person,person.node);
		return;
	}
	auto& stop=it->second.stops[person.fromStop];
	person.state=PedestrianState::WaitingBus;
	stop.queue << person.id;
	arrangeBusQueue(stop,person.fromStop==0);
}

/// @brief 住宅地では車両の停車中、駅ではロータリーに戻り停車してから乗降する。
void PedestrianManager::updateBuses(const BusSystem& buses,const RoadNetwork& roads,const VehicleManager& vehicles)
{
	if (m_busDirty || buses.shuttles().any([&](const auto& bus){return bus.suspended && m_busLines.contains(bus.id);}))
	{
		indexBuses(buses,roads);
	}
	for (const auto& bus : buses.shuttles())
	{
		auto it=m_busLines.find(bus.id);
		if (it==m_busLines.end()) { continue; }
		auto& line=it->second;
		for (int i=0;i<2;++i)
		{
			auto& stop=line.stops[i];
			auto& queue=stop.queue;
			const bool here=i==0 ? !bus.onRoad && bus.wait>0 && bus.arc>=bus.bay : vehicles.atBusStop(bus.id);
			if (!here)
			{
				if (queue.isEmpty() || m_now-m_people[queue.front()].waitingSince<540.) { continue; }
				auto& walker=m_people[queue.front()];
				walker.bus=-1;
				walker.home=-1;
				startFinalWalk(walker,stop.node);
				queue.pop_front();
				arrangeBusQueue(stop,i==0);
				continue;
			}
			if (m_now<line.nextDoor) { continue; }
			// 前後の扉は独立。到着前から乗っていた人だけを降ろす。
			auto& riders=line.passengers;
			if (!riders.isEmpty() && m_people[riders.front()].fromStop!=i)
			{
				auto& rider=m_people[riders.front()];
				riders.pop_front();
				startFinalWalk(rider,stop.node);
				line.nextDoor=m_now+.47;
				if (++m_stats.alightedBuses<=36)
				{
					DBG_LOG(U"[BusRide] alight person={} bus={} station={} end={} position={} time={:.1f}"_fmt(
						rider.id,bus.id,bus.station,i,rider.position,m_now));
				}
			}
			if (queue.isEmpty() || riders.size()>=55) { continue; }
			auto& rider=m_people[queue.front()];
			queue.pop_front();
			arrangeBusQueue(stop,i==0);
			rider.state=PedestrianState::RidingBus;
			rider.carrier=bus.id;
			riders << rider.id;
			line.nextDoor=m_now+.47;
			if (++m_stats.boardedBuses<=36)
			{
				DBG_LOG(U"[BusRide] board person={} bus={} station={} end={} position={} time={:.1f}"_fmt(
					rider.id,bus.id,bus.station,i,rider.position,m_now));
			}
		}
	}
}

void PedestrianManager::boardTrain(const TrainNetwork& network, const Train& train, int station)
{
	const auto found = m_stationQueues.find(station);
	const auto index = m_walk.stationIndex(station);
	if (!index || found == m_stationQueues.end() || found->second.isEmpty())
	{
		return;
	}
	const auto origin = std::find_if(train.serviceStops.begin(), train.serviceStops.end(),
		[&](const StopEntry& stop) { return stop.stationNodeId == station; });
	if (origin == train.serviceStops.end())
	{
		return;
	}
	const auto nodes = m_walk.stations()[*index].trainNodes(network,train.routeEdges,
		origin == train.serviceStops.begin(),TrainConsist::length(train.type),train.id);
	if (nodes.isEmpty()) { return; }
	auto& passengers = m_trainPassengers[train.id];
	const int capacity =
		TrainConsist::profile(train.type).cars * GenerationSettings::get().pedestrians_passengersPerCarriage;
	for (const int id : found->second)
	{
		auto& person = m_people[id];
		if (person.state != PedestrianState::WaitingTrain || person.fromStation != station)
		{
			continue;
		}
		if (static_cast<int>(passengers.size()) >= capacity)
		{
			break;
		}
		if (std::none_of(origin + 1, train.serviceStops.end(),
				[&](const StopEntry& stop) { return stop.stationNodeId == person.toStation; }))
		{
			continue;
		}
		if (!nodes.contains(person.node))
		{
			// 別の便や番線変更で待機位置が合わなければ、連絡通路を歩いてから乗車できる。
			if (m_stats.planned >= GenerationSettings::get().pedestrians_routesPerUpdate) { continue; }
			const auto route = m_walk.route(person.node,boardingNode(id,nodes),GenerationSettings::get().pedestrians_routeExpansionLimit);
			m_stats.expansions += m_walk.lastExpansions();
			++m_stats.planned;
			if (!route || route->steps.isEmpty()) { ++m_stats.failedRoutes; continue; }
			person.route = *route;
			person.step = 0;
			person.distance = 0;
			person.sampledAt = m_now;
			person.state = PedestrianState::Walking;
			continue;
		}
		person.state = PedestrianState::RidingTrain;
		person.carrier = train.id;
		passengers << id;
		++m_stats.boardedTrains;
		if (person.space>=0 && !person.returning)
		{
			++m_stats.transfersToRail;
			if (m_stats.transfersToRail<=20)
			{
				DBG_LOG(U"[ParkRide] boarded person={} car={} station={} space={} train={} destination={} time={:.1f}"_fmt(
					person.id,person.parkedVehicle,station,person.space,train.id,person.toStation,m_now));
			}
		}
	}
	found->second.remove_if([&](int id) { return m_people[id].state != PedestrianState::WaitingTrain; });
}
/// @brief 到着時は進入側の予約線で降車し、始発の生成時と停車中だけ同じ線の待機列を扱う。
void PedestrianManager::transferTrains(const TrainNetwork& network, TrainManager& trains)
{
	const auto arrivalNodes = [&](const Train& train, int station)
	{
		const auto index = m_walk.stationIndex(station);
		if (!index) { return Array<int>{}; }
		return m_walk.stations()[*index].trainNodes(network,train.routeEdges,false,TrainConsist::length(train.type),train.id);
	};
	for (const auto& event : trains.drainStopEvents())
	{
		const auto train = std::find_if(trains.trains().begin(),trains.trains().end(),
			[&](const Train& t){ return t.id == event.trainId; });
		const auto found = m_trainPassengers.find(event.trainId);
		if (found != m_trainPassengers.end())
		{
			Array<int> exits;
			if (!event.ended)
			{
				if (train != trains.trains().end()) { exits = arrivalNodes(*train,event.stationId); }
				const auto saved = m_trainArrivals.find(event.trainId);
				if (exits.isEmpty() && (event.edgeId < 0 || event.lane < 0)
					&& saved != m_trainArrivals.end() && saved->second.station == event.stationId)
				{
					exits = saved->second.nodes;
				}
				if (exits.isEmpty())
				{
					const auto station = m_walk.stationIndex(event.stationId);
					if (station)
					{
						const auto node = m_walk.stations()[*station].arrivalNode(network,event.position,event.edgeId,event.lane);
						if (node) { exits << *node; }
					}
				}
			}
			for (const int id : found->second)
			{
				auto& person = m_people[id];
				if (!event.ended && (person.toStation != event.stationId || exits.isEmpty())) { continue; }
				// 運行打切りで駅を特定できない場合だけ、最後の位置から最寄りの徒歩経路を探す。
				const auto node = event.ended ? m_walk.nearestNode(event.position,2000)
					: Optional<int>{boardingNode(id,exits)};
				if (node) { startFinalWalk(person,*node); }
				else
				{
					person.state = PedestrianState::Inside;
					person.readyAt = m_now + 10;
				}
			}
			found->second.remove_if([&](int id){ return m_people[id].state != PedestrianState::RidingTrain; });
			if (event.ended) { m_trainPassengers.erase(found); }
		}
		m_trainArrivals.erase(event.trainId);
		if (!event.ended && train != trains.trains().end() && train->nextStopIdx == 1 &&
			!train->serviceStops.isEmpty() && train->serviceStops.front().stationNodeId == event.stationId)
		{
			boardTrain(network,*train,event.stationId);
		}
	}
	for (const auto& train : trains.trains())
	{
		if (InRange(train.nextStopIdx,0,static_cast<int>(train.serviceStops.size())-1))
		{
			const int station = train.serviceStops[train.nextStopIdx].stationNodeId;
			if (train.state == TrainState::WaitingStation)
			{
				boardTrain(network,train,station);
			}
			else if (!m_trainArrivals.contains(train.id) && m_trainPassengers.contains(train.id))
			{
				const auto* edge = network.getEdge(train.currentEdge);
				if (edge && (train.forward ? edge->nodeB : edge->nodeA) == station)
				{
					auto nodes = arrivalNodes(train,station);
					if (!nodes.isEmpty()) { m_trainArrivals.emplace(train.id,Arrival{station,std::move(nodes)}); }
				}
			}
		}
		const auto found = m_trainPassengers.find(train.id);
		trains.setPassengerCount(train.id,found == m_trainPassengers.end() ? 0 : static_cast<int>(found->second.size()));
	}
}

/// @brief 道路編集で経路が再構築されるため、駐車位置は毎回キーから引き直す。
const ParkingSpace* PedestrianManager::homeSpace(int64 home) const
{
	const auto car=m_homeCars.find(home);
	if (car==m_homeCars.end()) { return nullptr; }
	const int64 lease=car->second.lease;
	const auto& spaces=lease<0 ? m_walk.garages() : m_walk.spaces();
	const auto spot=spaces.find(lease<0 ? car->second.residence : lease);
	return spot==spaces.end() ? nullptr : &spot->second;
}

/// @brief 自宅の車庫がない世帯は歩いて通える駐車場を借りる。遠回りになる対岸や線路の裏は除く。
const ParkingSpace* PedestrianManager::nearbyLease(size_t site,int resident)
{
	const auto& house=m_walk.sites()[site];
	if (!isResidentialBuildingType(house.vehicle.type)) { return nullptr; }
	const ParkingSpace* selected=nullptr;
	double best=Math::Inf;
	for (auto& entry : m_nearLots[site])
	{
		const auto& bays=m_lotSpaces.at(entry.lot);
		const ParkingSpace* candidate=nullptr;
		double nearest=Math::Inf;
		int taken=0;
		for (const int64 key : bays)
		{
			const auto& spot=m_walk.spaces().at(key);
			if (!spot.leaseable) { continue; }
			if (m_leasedSpaces.contains(key)) { ++taken; continue; }
			if (m_spaceOwners.contains(key) || m_departures.contains(key)) { continue; }
			const double distance=walkToLot(site,entry)+spot.walkToGate;
			if (distance>225.) { continue; }
			// 高架下の雨をしのげる車室なら、少し遠くても選ぶ世帯がある。
			const uint32 preference=buildingLayoutHash(resident,static_cast<int>(key&0x7fffffff));
			const double score=distance+(preference%420)*.1-(spot.station>=0 ? 35.+resident%70 : 0.);
			if (score<nearest) { candidate=&spot; nearest=score; }
		}
		const double score=nearest+56.*taken/bays.size();
		if (candidate && score<best) { selected=candidate; best=score; }
	}
	return selected;
}

/// @brief 入居時に一世帯一台を割り当てる。車路の末端で公道に空きができるのを待つ。
void PedestrianManager::updateGarages(VehicleManager& vehicles)
{
	const auto& garages=m_walk.garages();
	if (m_garagesDirty)
	{
		m_garagesDirty=false;
		Array<int64> removed;
		for (const auto& [key,car] : m_homeCars)
		{
			const auto* spot=homeSpace(key);
			const auto site=m_walk.siteIndex(car.residence);
			if (spot && site && (car.lease<0 || (spot->leaseable &&
				m_walk.nodes()[spot->node].component==m_walk.nodes()[m_walk.sites()[*site].node].component))) { continue; }
			if (car.lease>=0) { m_leasedSpaces.erase(car.lease); }
			removed << key;
			if (car.state==GarageState::Returning)
			{
				auto& passenger=m_people[car.driver];
				if (site) { startFinalWalk(passenger,m_walk.sites()[*site].node); }
				else { passenger.state=PedestrianState::Inside; passenger.carrier=-1; }
			}
		}
		for (const int64 key : removed) { m_homeCars.erase(key); }
		// 新たに車を持った世帯の一部は、駅前の同じ勤務先へ繰り返し通う。
		HashTable<int64,int> staff;
		for (const auto& person : m_people)
		{
			if (person.workplace>=0) { ++staff[person.workplace]; }
		}
		for (auto& resident : m_people)
		{
			if (m_homeCars.contains(resident.household)) { continue; }
			const auto site=m_walk.siteIndex(resident.residence);
			if (!site) { continue; }
			const auto garage=garages.find(resident.residence);
			const auto* spot=garage!=garages.end() ? &garage->second : nearbyLease(*site,resident.id);
			if (!spot) { continue; }
			auto& car=m_homeCars[resident.household];
			car.residence=resident.residence;
			if (spot->leaseable)
			{
				car.lease=spot->key;
				m_leasedSpaces.insert(car.lease);
			}
			car.id=vehicles.reserveVehicleId();
			car.type=resident.id%5<2 ? VehicleType::KeiCar : VehicleType::PassengerCar;
			car.distance=spot->length;
			const auto& home=m_walk.sites()[*site];
			const auto shops=m_stationShops.find(m_walk.nodes()[home.node].component);
			const uint32 choice=buildingLayoutHash(resident.id,static_cast<int>(home.key));
			if (shops==m_stationShops.end() || choice%100>=35 || resident.workplace>=0 ||
				resident.origin!=resident.residence || resident.state!=PedestrianState::Inside) { continue; }
			// 徒歩で済むごく近所は除外。小さい店に運転者が集中しないよう建物ごとに人数を限る。
			const auto& jobs=shops->second;
			for (int i=0;i<16;++i)
			{
				const auto& job=m_walk.sites()[jobs[buildingLayoutHash(resident.id,i)%jobs.size()]];
				const auto type=job.vehicle.type;
				const int limit=type==BuildingType::OfficeTower ? 8 : type==BuildingType::Office ? 3 : 1;
				if (!InRange(job.entrance.distanceFromSq(home.entrance),Square(320.),Square(1450.))
					|| staff[job.key]>=limit) { continue; }
				resident.workplace=job.key;
				resident.readyAt=m_now+(choice/100)%95;
				++staff[job.key];
				break;
			}
		}
		size_t stationLeases=0;
		for (const int64 key : m_leasedSpaces) { if (m_walk.spaces().at(key).station>=0) { ++stationLeases; } }
		DBG_LOG(U"[HomeGarage] connected={} households={} monthly={} stationLeases={} workplaces={} time={:.1f}"_fmt(
			garages.size(),m_homeCars.size(),m_leasedSpaces.size(),stationLeases,staff.size(),m_now));
	}
	for (auto& [key,car] : m_homeCars)
	{
		if (car.state==GarageState::Parked) { continue; }
		auto& rider=m_people[car.driver];
		if (car.state==GarageState::Away)
		{
			// 駅や店舗側の道路が取り壊された場合は、失敗した経路の車を元の車庫へ戻す。
			if (rider.space<0 && rider.state!=PedestrianState::RidingCar)
			{
				car.state=GarageState::Parked;
				car.driver=-1;
				car.distance=homeSpace(key)->length;
			}
			continue;
		}
		const auto& spot=*homeSpace(key);
		if (car.state==GarageState::Leaving && rider.state==PedestrianState::WaitingCar)
		{
			car.distance=Max(Min(spot.length,2.55),car.distance-m_stepDt*1.65);
			continue;
		}
		car.distance=Min(spot.length,car.distance+m_stepDt*1.65);
		if (car.distance<spot.length) { continue; }
		if (car.state==GarageState::Returning)
		{
			startFinalWalk(rider,spot.node);
			if (car.driver<1000 || spot.station>=0)
			{
				DBG_LOG(U"[HomeGarage] parked person={} car={} home={} lease={} position={} time={:.1f}"_fmt(
					car.driver,car.id,car.residence,car.lease,spot.path.back(),m_now));
			}
		}
		car.state=GarageState::Parked;
		car.driver=-1;
	}
}

Optional<int> PedestrianManager::departHome(Pedestrian& person,const BuildingAccessPoint& from,const BuildingAccessPoint& to,
	VehicleType type,VehicleManager& vehicles,const SimGraph& graph,const RoadNetwork& roads)
{
	const auto found=m_homeCars.find(person.garageKey(from.buildingKey));
	if (found==m_homeCars.end())
	{
		person.parkedType=type;
		return vehicles.boardPassenger(person.id,from,to,graph,roads,-1,type);
	}
	// 訪問先の住民の車は使えない。
	if (person.residence!=from.buildingKey) { return none; }
	auto& car=found->second;
	const auto& spot=*homeSpace(person.household);
	const bool aisle=spot.lot>=0 && !spot.exitPath.isEmpty();
	if (car.state==GarageState::Parked)
	{
		if (aisle && !m_movingLots.insert(spot.lot).second) { return none; }
		car.distance=aisle ? spot.exitLength : spot.length;
		car.driver=person.id;
		car.state=GarageState::Leaving;
		return none;
	}
	if (car.state!=GarageState::Leaving || car.driver!=person.id || car.distance>2.55) { return none; }
	const auto id=vehicles.boardPassenger(person.id,aisle ? spot.exit : spot.road,to,graph,roads,car.id,car.type);
	if (id)
	{
		car.state=GarageState::Away;
		person.parkedType=car.type;
		if (person.id<1000 || spot.station>=0)
		{
			DBG_LOG(U"[HomeGarage] depart person={} car={} home={} lease={} position={} destination={} time={:.1f}"_fmt(
				person.id,*id,from.buildingKey,car.lease,spot.path.back(),to.buildingKey,m_now));
		}
	}
	return id;
}

void PedestrianManager::transfers(
	VehicleManager& vehicles, const SimGraph& graph, const RoadNetwork& roads,
	const TrainNetwork& network, TrainManager& trains)
{
	for (const auto& arrival : vehicles.drainPassengerArrivals())
	{
		if (!InRange(arrival.passengerId, 0, static_cast<int>(m_people.size()) - 1))
		{
			restArrival(arrival);
			continue;
		}
		auto& person = m_people[arrival.passengerId];
		if (person.state != PedestrianState::RidingCar)
		{
			continue;
		}
		// 同じ更新中に月極利用者が出庫を始める前に、到着した車が使う車路を確保する。
		if (arrival.arrived)
		{
			const auto space=m_walk.spaces().find(arrival.parkingKey);
			if (space!=m_walk.spaces().end() && space->second.lot>=0)
			{
				m_movingLots.insert(space->second.lot);
			}
		}
		// 駐車場から自宅への復路。公道にいた車を同じIDのまま土間に引き継ぐ。
		if (arrival.arrived && person.space<0 && m_homeCars.contains(person.household))
		{
			auto& car=m_homeCars.at(person.household);
			if (car.state==GarageState::Away && car.id==person.carrier && car.driver==person.id
				&& arrival.parkingKey==(car.lease>=0 ? car.lease : car.residence))
			{
				if (person.mode==PedestrianTripMode::Car)
				{
					auto& source=m_parking[person.toParking];
					source.reserved=Max(0,source.reserved-1);
					++source.available;
				}
				car.state=GarageState::Returning;
				car.distance=0;
				continue;
			}
		}
		if (person.mode==PedestrianTripMode::DriveAndWalk)
		{
			if (person.space>=0 && arrival.arrived && arrival.parkingKey==person.space)
			{
				person.state=PedestrianState::Parking;
				person.parkingDistance=0;
				continue;
			}
			// 復路の道路到着、または経路の消失。駅の車両在庫には加算しない。
			if (person.space>=0) { releaseSpace(person); }
			const auto home=m_walk.siteIndex(person.fromParking);
			if (home) { startFinalWalk(person,m_walk.sites()[*home].node); }
			else { person.state=PedestrianState::Inside; person.readyAt=m_now+5; }
			continue;
		}
		if (person.mode==PedestrianTripMode::ParkAndRide)
		{
			if (arrival.arrived && person.space>=0 && arrival.parkingKey==person.space)
			{
				person.state=PedestrianState::Parking;
				person.parkingDistance=0;
				continue;
			}
			releaseSpace(person);
			person.mode=PedestrianTripMode::Train;
			const auto origin=m_walk.siteIndex(person.fromParking);
			if (origin) { resumeWalk(person,m_walk.sites()[*origin].node,false); }
			else { person.state=PedestrianState::Inside; person.readyAt=m_now+5; }
			continue;
		}
		auto& parking = m_parking[person.toParking];
		parking.reserved = Max(0, parking.reserved - 1);
		if (arrival.arrived)
		{
			++parking.available;
			const auto site = m_walk.siteIndex(person.toParking);
			if (site)
			{
				startFinalWalk(person, m_walk.sites()[*site].node);
				continue;
			}
		}
		else if (m_walk.siteIndex(person.fromParking))
		{
			++m_parking[person.fromParking].available;
		}
		else
		{
			// 復路で街路が消えた場合は車を元の駐車場に戻す。
			++parking.available;
		}
		const auto node = m_walk.nearestNode(arrival.position, 2000);
		if (node)
		{
			startFinalWalk(person, *node);
		}
		else
		{
			person.state = PedestrianState::Inside;
			person.readyAt = m_now + 10;
		}
	}
	transferTrains(network,trains);
	for (auto& person : m_people)
	{
		if (person.state != PedestrianState::WaitingCar || person.readyAt > m_now)
		{
			continue;
		}
		person.readyAt = m_now + 1 + (person.id % 7) * .1;
		if (person.mode==PedestrianTripMode::DriveAndWalk)
		{
			if (m_now-person.waitingSince>GenerationSettings::get().pedestrians_maximumParkingWait)
			{
				startFinalWalk(person,person.node);
			}
			else { driveToLot(person,vehicles,graph,roads); }
			continue;
		}
		if (person.mode==PedestrianTripMode::ParkAndRide)
		{
			const auto origin=m_walk.siteIndex(person.fromParking);
			const auto station=m_walk.stationIndex(person.fromStation);
			if (!origin || !station || !m_stationSpaces.contains(static_cast<int>(*station))
				|| m_now-person.waitingSince>GenerationSettings::get().pedestrians_maximumParkingWait)
			{
				person.mode=PedestrianTripMode::Train;
				resumeWalk(person,person.node,false);
				continue;
			}
			auto& source=m_parking[person.fromParking];
			if (source.available<=0) { continue; }
			const auto& keys=m_stationSpaces.at(static_cast<int>(*station));
			const size_t start=random()%keys.size();
			for (size_t i=0;i<keys.size();++i)
			{
				const int64 key=keys[(start+i)%keys.size()];
				if (occupied(key)) { continue; }
				const auto& spot=m_walk.spaces().at(key);
				const auto car=departHome(person,m_walk.sites()[*origin].vehicle,spot.road,VehicleType::PassengerCar,vehicles,graph,roads);
				if (!car) { break; }
				--source.available;
				++source.reserved; // 帰路の車室を他の車で埋めない。
				m_spaceOwners[key]=person.id;
				person.space=key;
				person.home=person.origin;
				person.carrier=person.parkedVehicle=*car;
				person.state=PedestrianState::RidingCar;
				++m_stats.boardedCars;
				if (m_spaceOwners.size()<=20)
				{
					DBG_LOG(U"[ParkRide] driving person={} car={} station={} space={} edge={} time={:.1f}"_fmt(
						person.id,*car,spot.station,key,spot.road.edgeId,m_now));
				}
				break;
			}
			continue;
		}
		const auto from = m_walk.siteIndex(person.fromParking), to = m_walk.siteIndex(person.toParking);
		if (!from || !to || m_now - person.waitingSince > GenerationSettings::get().pedestrians_maximumParkingWait)
		{
			startFinalWalk(person, person.node);
			continue;
		}
		auto& source = m_parking[person.fromParking];
		auto& target = m_parking[person.toParking];
		if (source.available <= 0 ||
			target.available + target.reserved >= GenerationSettings::get().pedestrians_parkingSpaces)
		{
			continue;
		}
		const auto vehicle = vehicles.boardPassenger(
			person.id, m_walk.sites()[*from].vehicle, m_walk.sites()[*to].vehicle, graph, roads);
		if (vehicle)
		{
			--source.available;
			++target.reserved;
			person.carrier = *vehicle;
			person.state = PedestrianState::RidingCar;
			++m_stats.boardedCars;
		}
	}
}

/// @brief 出発前に車室を1つ確保する。満車の場合は徒歩圏の次の駐車場を試す。
bool PedestrianManager::driveToLot(Pedestrian& person, VehicleManager& vehicles, const SimGraph& graph, const RoadNetwork& roads)
{
	const auto origin=m_walk.siteIndex(person.origin), destination=m_walk.siteIndex(person.destination);
	if (!origin || !destination) { return false; }
	const auto& from=m_walk.sites()[*origin].vehicle;
	// 同じ徒歩圏なら空きが多い駐車場に分散させる。走行中の予約も満車判定に含める。
	Array<std::tuple<double,int64,double>> candidates;
	for (auto& entry : m_nearLots[*destination])
	{
		const double walk=walkToLot(*destination,entry);
		if (walk>275.) { continue; }
		const int64 lot=entry.lot;
		const auto& keys=m_lotSpaces.at(lot);
		int available=0;
		for (const int64 key : keys)
		{
			if (occupied(key)) { continue; }
			if (walk+m_walk.spaces().at(key).walkToGate<=275.) { ++available; }
		}
		if (!available) { continue; }
		// 勤務先が駅前なら、長時間置ける高架下の共用枠を優先する。満車時には近所の空きも探す。
		const bool commute=person.destination==person.workplace && m_walk.spaces().at(keys.front()).station>=0;
		candidates.emplace_back((walk+40.)*(commute ? .45 : 1.)/std::sqrt(available),lot,walk);
	}
	candidates.sort();
	for (const auto& [score,lot,walk] : candidates)
	{
		const auto& keys=m_lotSpaces.at(lot);
		const size_t first=random()%keys.size();
		for (size_t i=0; i<keys.size(); ++i)
		{
			const int64 key=keys[(first+i)%keys.size()];
			if (occupied(key)) { continue; }
			const auto& space=m_walk.spaces().at(key);
			if (walk+space.walkToGate>275.) { continue; }
			const auto type=person.id%4==0 ? VehicleType::KeiCar : VehicleType::PassengerCar;
			const auto car=departHome(person,from,space.road,type,vehicles,graph,roads);
			if (!car) { break; }
			m_spaceOwners[key]=person.id;
			person.home=person.origin;
			person.space=key;
			person.carrier=person.parkedVehicle=*car;
			person.state=PedestrianState::RidingCar;
			++m_stats.boardedCars;
			if (person.destination==person.workplace && person.id<500)
			{
				DBG_LOG(U"[StationCommute] depart person={} car={} home={} work={} station={} space={} time={:.1f}"_fmt(
					person.id,*car,person.residence,person.workplace,space.station,key,m_now));
			}
			if (m_stats.boardedCars<=25)
			{
				DBG_LOG(U"[StreetParking] drive person={} car={} edge={} gate={} space={} time={:.1f}"_fmt(
					person.id,*car,from.edgeId,space.road.edgeId,key,m_now));
			}
			return true;
		}
	}
	return false;
}

/// @brief 構内での走行は道路の経路探索から分離する。車室と運転者の対応は乗車中も保持する。
void PedestrianManager::releaseSpace(Pedestrian& person)
{
	// 出庫成功時は帰路の到着イベントで予約を消費。それ以外は取り消して元の駐車場へ戻す。
	if (person.space>=0 && person.fromParking!=person.space && person.mode!=PedestrianTripMode::DriveAndWalk)
	{
		auto& source=m_parking[person.fromParking];
		source.reserved=Max(0,source.reserved-1);
		++source.available;
	}
	m_spaceOwners.erase(person.space);
	person.space=-1;
	person.home=-1;
	person.returning=false;
	person.parkedVehicle=-1;
	person.parkingDistance=0;
}

void PedestrianManager::updateParking(VehicleManager& vehicles,const SimGraph& graph,const RoadNetwork& roads)
{
	m_stats.parked=0;
	m_stats.lotParked=0;
	m_movingLots.clear();
	for (const auto& [home,car] : m_homeCars)
	{
		if (car.lease<0 || car.state==GarageState::Away) { continue; }
		const auto* space=homeSpace(home);
		if (!space) { continue; }
		if (car.state==GarageState::Parked)
		{
			if (space->station>=0) { ++m_stats.parked; }
			else { ++m_stats.lotParked; }
			continue;
		}
		if (space->lot>=0) { m_movingLots.insert(space->lot); }
	}
	// 場内のすれ違いができない車路では、進行中の車が出入りし終わるまで次の出庫を待つ。
	vehicles.clearBusyParking();
	auto& moving=m_movingLots;
	for (const auto lot : m_departingLots) { if (m_lotSpaces.contains(lot)) { moving.insert(lot); } }
	for (const auto& [key,owner] : m_spaceOwners)
	{
		const auto& person=m_people[owner];
		if (person.state!=PedestrianState::Parking && person.state!=PedestrianState::LeavingParking) { continue; }
		const auto& space=m_walk.spaces().at(key);
		if (space.lot>=0 && (person.state==PedestrianState::Parking || person.parkingDistance<space.exitLength))
		{
			moving.insert(space.lot);
		}
	}
	for (auto& person : m_people)
	{
		if (person.space<0 || person.state==PedestrianState::RidingCar) { continue; }
		const auto& space=m_walk.spaces().at(person.space);
		if (person.state==PedestrianState::Parking)
		{
			person.parkingDistance=Min(space.length,person.parkingDistance+m_stepDt*2.6);
			if (person.parkingDistance<space.length) { continue; }
			if (person.mode==PedestrianTripMode::DriveAndWalk)
			{
				startFinalWalk(person,space.node);
				if (space.station>=0)
				{
					if (++m_stats.stationVisits<=40)
					{
						DBG_LOG(U"[StationVisitor] parked person={} car={} station={} space={} position={} destination={} time={:.1f}"_fmt(
							person.id,person.parkedVehicle,space.station,space.key,space.path.back(),person.destination,m_now));
					}
				}
				else if (++m_stats.lotArrivals<=20)
				{
					DBG_LOG(U"[StreetParking] parked person={} car={} space={} position={} destination={} time={:.1f}"_fmt(
						person.id,person.parkedVehicle,space.key,space.path.back(),person.destination,m_now));
				}
				continue;
			}
			++m_stats.parkingArrivals;
			person.mode=PedestrianTripMode::Train;
			resumeWalk(person,space.node,false);
			if (m_stats.parkingArrivals<=20)
			{
				DBG_LOG(U"[ParkRide] parked person={} car={} station={} space={} position={} time={:.1f}"_fmt(
					person.id,person.parkedVehicle,space.station,space.key,space.path.back(),m_now));
			}
		}
		else if (person.state==PedestrianState::LeavingParking)
		{
			if (space.lot>=0 && person.parkingDistance>=space.exitLength)
			{
				if (moving.contains(space.lot)) { person.waitingSince=m_now; ++m_stats.lotParked; continue; }
				moving.insert(space.lot);
			}
			person.parkingDistance=Max(0.,person.parkingDistance-m_stepDt*2.);
			if (person.parkingDistance>0 || person.readyAt>m_now) { continue; }
			person.readyAt=m_now+1;
			const auto target=m_walk.siteIndex(person.fromParking);
			if (!target || m_now-person.waitingSince>GenerationSettings::get().pedestrians_maximumParkingWait)
			{
				const int node=space.node;
				releaseSpace(person);
				startFinalWalk(person,node);
				continue;
			}
			const auto& home=m_walk.sites()[*target];
			const auto* garage=homeSpace(person.garageKey(home.key));
			auto arrival=garage ? garage->road : home.vehicle;
			// 月極車も来客車と同じ車室キーで車路が空くのを待つ。
			arrival.buildingKey=garage ? garage->key : home.key;
			const auto vehicle=vehicles.boardPassenger(person.id,space.lot>=0 ? space.exit : space.road,
				arrival,graph,roads,person.parkedVehicle,person.parkedType);
			if (!vehicle) { continue; }
			if (person.mode==PedestrianTripMode::DriveAndWalk)
			{
				person.carrier=*vehicle;
				person.state=PedestrianState::RidingCar;
				if (space.station>=0)
				{
					if (++m_stats.stationDepartures<=20)
					{
						DBG_LOG(U"[StationVisitor] departed person={} car={} station={} space={} edge={} time={:.1f}"_fmt(
							person.id,*vehicle,space.station,space.key,space.road.edgeId,m_now));
					}
				}
				else if (++m_stats.lotDepartures<=20)
				{
					DBG_LOG(U"[StreetParking] departed person={} car={} space={} edge={} time={:.1f}"_fmt(
						person.id,*vehicle,space.key,space.exit.edgeId,m_now));
				}
				++m_stats.boardedCars;
				releaseSpace(person);
				continue;
			}
			person.toParking=person.fromParking;
			person.fromParking=space.key;
			person.carrier=*vehicle;
			person.state=PedestrianState::RidingCar;
			person.mode=PedestrianTripMode::Car;
			if (++m_stats.retrieved<=20)
			{
				DBG_LOG(U"[ParkRide] retrieved person={} car={} station={} space={} roadVehicle={} time={:.1f}"_fmt(
					person.id,person.parkedVehicle,space.station,space.key,*vehicle,m_now));
			}
			++m_stats.boardedCars;
			releaseSpace(person);
			continue;
		}
		if (space.lot>=0) { ++m_stats.lotParked; }
		else { ++m_stats.parked; }
	}
	for (const int64 lot : moving)
	{
		for (const int64 key : m_lotSpaces.at(lot)) { vehicles.blockParking(key); }
	}
}

void PedestrianManager::appendParkingCars(Array<Vehicle>& visible) const
{
	// 月極・時間貸しのどちらでも、同じ車室からは同じ軌跡・向きで出庫する。
	const auto append=[&](const ParkingSpace& space,int id,VehicleType type,double traveled,float speed,bool leaving,bool noseOut)
	{
		const bool exitLane=leaving && space.lot>=0 && !space.exitPath.isEmpty();
		const auto& path=exitLane ? space.exitPath : space.path;
		if (path.size()<2) { return; }
		const bool parked=speed==0;
		double distance=traveled;
		for (size_t i=parked ? path.size()-1 : 1;i<path.size();++i)
		{
			const Vec3 a=path[i-1],b=path[i];
			const double length=a.distanceFrom(b);
			if (distance>length && i+1<path.size()) { distance-=length; continue; }
			Vehicle car;
			car.id=id;
			car.type=type;
			if (parked) { car.state=VehicleState::Parking; }
			else { car.speed=speed; }
			car.position=parked ? b : a.lerp(b,Clamp(distance/Max(.001,length),0.,1.));
			Vec3 tangent=noseOut ? a-b : b-a;
			if (exitLane && space.reverseEnd)
			{
				if (i<=space.reverseEnd) { tangent=-tangent; }
			}
			else if (leaving && !space.direct && !noseOut)
			{
				// 車室からは後退し、構内通路では前向きに出庫する。
				const Vec3 nose=path.back()-path[path.size()-2];
				const double turn=Clamp(((exitLane ? space.exitLength : space.length)-traveled-2.6)/3.8,0.,1.);
				tangent=nose.normalized().lerp(-tangent.normalized(),turn);
			}
			car.heading=static_cast<float>(Atan2(tangent.x,tangent.z));
			car.pitch=static_cast<float>(Atan2(tangent.y,tangent.xz().length()));
			visible << std::move(car);
			break;
		}
	};
	for (const auto& [key,trip] : m_departures)
	{
		const auto found=m_walk.spaces().find(key);
		if (found==m_walk.spaces().end()) { continue; }
		const auto& space=found->second;
		append(space,trip.car.id,trip.car.type,trip.remaining,trip.remaining>=space.exitLength ? 0.f : (space.loadingLength>0 ? 1.35f : 1.8f),true,space.direct);
	}
	for (const auto& [id,stop] : m_restStops)
	{
		for (const auto& bay : stop.bays)
		{
			if (bay.driver<0) { continue; }
			const auto& driver=m_visitors[bay.driver];
			if (driver.state==PedestrianState::RidingCar) { continue; }
			const bool leaving=driver.state==PedestrianState::LeavingParking;
			append(bay.space,driver.parkedVehicle,driver.parkedType,driver.parkingDistance,
				leaving || driver.state==PedestrianState::Parking ? 2.f : 0.f,leaving,false);
		}
	}
	for (const auto& [key,home] : m_homeCars)
	{
		if (home.state==GarageState::Away) { continue; }
		const auto* spot=homeSpace(key);
		if (!spot) { continue; }
		append(*spot,home.id,home.type,home.distance,home.state==GarageState::Parked ? 0.f : 1.65f,
			home.state==GarageState::Leaving,(spot->lot<0 && spot->station<0) || spot->direct);
	}
	for (const auto& [key,owner] : m_spaceOwners)
	{
		const auto& person=m_people[owner];
		if (person.state==PedestrianState::RidingCar) { continue; }
		const bool leaving=person.state==PedestrianState::LeavingParking;
		append(m_walk.spaces().at(key),person.parkedVehicle,person.parkedType,person.parkingDistance,
			leaving || person.state==PedestrianState::Parking ? 2.f : 0.f,leaving,m_walk.spaces().at(key).direct);
	}
}

/// @brief 乗用車と配送車の起点を分け、来客・月極・入出庫中の車室を除く。
const ParkingSpace* PedestrianManager::departureBay(VehicleType type,const HashSet<int>* nearby)
{
	if (m_dirty) { return nullptr; }
	const int group=type==VehicleType::LargeTruck ? 2 : type==VehicleType::SmallTruck ? 1 : 0;
	const auto& list=m_origins[group];
	if (list.isEmpty()) { return nullptr; }
	for (int attempt=0;attempt<24;++attempt)
	{
		const auto key=list[random()%list.size()];
		if (occupied(key)) { continue; }
		const auto recent=m_nextDispatch.find(key);
		if (recent!=m_nextDispatch.end() && recent->second>m_now) { continue; }
		const auto& b=m_walk.spaces().at(key);
		if (nearby && !nearby->contains(b.exit.edgeId)) { continue; }
		if (m_movingLots.contains(b.lot) || m_departingLots.contains(b.lot)) { continue; }
		return &b;
	}
	return nullptr;
}

void PedestrianManager::queueDeparture(Vehicle car,int64 key)
{
	const auto& space=m_walk.spaces().at(key);
	car.position=space.exitPath.back();
	if (car.outsideTrip) { ++m_outboundCount; }
	m_departingLots.insert(space.lot);
	if (car.id<=20 || car.id%200==0 || (space.loadingLength>0 && m_now<5))
	{
		DBG_LOG(U"[LotDeparture] start car={} type={} space={} length={} origin={} gate={} edge={} lane={} time={:.2f}"_fmt(
			car.id,static_cast<int>(car.type),key,space.loadingLength,car.position,space.exitPath.front(),car.currentEdge,car.currentLane,m_now));
	}
	m_departures.emplace(key,Departure{std::move(car),space.exitLength,m_now+1.+random()%4});
}

/// @brief 後続車が通過するまで門内で待ち、前向きに走行車線へ引き継ぐ。
void PedestrianManager::moveDepartures(VehicleManager& vehicles,const SimGraph& graph)
{
	m_departingLots.clear();
	for (auto it=m_departures.begin();it!=m_departures.end();)
	{
		auto& d=it->second;
		const auto found=m_walk.spaces().find(it->first);
		const auto* edge=graph.getEdge(d.car.currentEdge);
		const bool valid=found!=m_walk.spaces().end() && edge && TrafficSpawn::laneOpen(*edge,d.car.currentLane)
			&& found->second.exit.edgeId==d.car.currentEdge && found->second.exit.lane==d.car.currentLane
			&& Abs(found->second.exit.arc-d.car.arcPos)<.25f && graph.getEdge(d.car.goalEdgeId);
		const bool outside=d.car.outsideTrip!=0;
		if (valid)
		{
			const auto& b=found->second;
			if (m_now>=d.ready)
			{
				const double speed=b.loadingLength>0 ? 1.35 : 1.8;
				// 場内通路は先に進めるが、直出庫は発進前に門から合流点までの空きを確かめる。
				const double hold=b.direct ? b.exitLength : Min(b.exitLength,TrafficSpawn::vehicleLength(d.car.type)*.5+6.);
				const double next=Max(0.,d.remaining-m_stepDt*speed);
				if (next>=hold || vehicles.reserveExit(d.car,graph,b.gateArc)) { d.remaining=next; }
			}
			const int id=d.car.id;
			if (d.remaining>0 || !vehicles.joinFromLot(d.car,graph))
			{
				m_departingLots.insert(b.lot);
				++it;
				continue;
			}
			m_nextDispatch[it->first]=m_now+(b.loadingLength>0 ? 90. : 45.);
			if (id<=20 || id%200==0 || (b.loadingLength>0 && d.ready<9))
			{
				DBG_LOG(U"[LotDeparture] joined car={} space={} gate={} time={:.2f}"_fmt(id,it->first,b.exitPath.front(),m_now));
			}
		}
		if (!valid) { vehicles.releaseExit(d.car.id); }
		if (outside) { --m_outboundCount; }
		it=m_departures.erase(it);
	}
}
