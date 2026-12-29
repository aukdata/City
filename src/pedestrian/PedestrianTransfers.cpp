#include "PedestrianManager.hpp"
#include "../gen/GenerationSettings.hpp"
#include "../railway/TrainConsist.hpp"
#include "../debug/DebugLog.hpp"

void PedestrianManager::boardTrain(const Train& train, int station)
{
	const auto found = m_stationQueues.find(station);
	if (found == m_stationQueues.end())
	{
		return;
	}
	const auto origin = std::find_if(train.serviceStops.begin(), train.serviceStops.end(),
		[&](const StopEntry& stop) { return stop.stationNodeId == station; });
	if (origin == train.serviceStops.end())
	{
		return;
	}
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
void PedestrianManager::transfers(
	VehicleManager& vehicles, const SimGraph& graph, const RoadNetwork& roads, TrainManager& trains)
{
	for (const auto& arrival : vehicles.drainPassengerArrivals())
	{
		if (!InRange(arrival.passengerId, 0, static_cast<int>(m_people.size()) - 1))
		{
			continue;
		}
		auto& person = m_people[arrival.passengerId];
		if (person.state != PedestrianState::RidingCar)
		{
			continue;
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
	for (const auto& event : trains.drainStopEvents())
	{
		const auto found = m_trainPassengers.find(event.trainId);
		if (found != m_trainPassengers.end())
		{
			for (const int id : found->second)
			{
				auto& person = m_people[id];
				if (!event.ended && person.toStation != event.stationId)
				{
					continue;
				}
				const auto station = m_walk.stationIndex(event.stationId);
				const auto node = station ? Optional<int>{m_walk.stations()[*station].node}
										  : m_walk.nearestNode(event.position, 2000);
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
			found->second.remove_if([&](int id) { return m_people[id].state != PedestrianState::RidingTrain; });
			if (event.ended)
			{
				m_trainPassengers.erase(found);
			}
		}
		// 始発は生成イベント、途中駅は停車中の便だけを乗車対象にする。
		if (!event.ended)
		{
			for (const auto& train : trains.trains())
			{
				if (train.id == event.trainId)
				{
					if ((train.state == TrainState::WaitingStation &&
							train.serviceStops[train.nextStopIdx].stationNodeId == event.stationId) ||
						(train.nextStopIdx == 1 && train.serviceStops.front().stationNodeId == event.stationId))
					{
						boardTrain(train, event.stationId);
					}
					break;
				}
			}
		}
	}
	for (const auto& train : trains.trains())
	{
		if (train.state == TrainState::WaitingStation &&
			InRange(train.nextStopIdx, 0, static_cast<int>(train.serviceStops.size()) - 1))
		{
			boardTrain(train, train.serviceStops[train.nextStopIdx].stationNodeId);
		}
		const auto found = m_trainPassengers.find(train.id);
		trains.setPassengerCount(
			train.id, found == m_trainPassengers.end() ? 0 : static_cast<int>(found->second.size()));
	}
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
				if (m_spaceOwners.contains(key)) { continue; }
				const auto& spot=m_walk.spaces().at(key);
				const auto car=vehicles.boardPassenger(person.id,m_walk.sites()[*origin].vehicle,spot.road,graph,roads);
				if (!car) { break; }
				--source.available;
				++source.reserved; // 帰路の車室を他の車で埋めない。
				m_spaceOwners[key]=person.id;
				person.space=key;
				person.home=person.origin;
				person.parkedType=VehicleType::PassengerCar;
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
	Array<std::pair<double,int64>> candidates;
	for (const auto lot : m_nearLots[*destination])
	{
		const auto& keys=m_lotSpaces.at(lot);
		int available=0;
		for (const int64 key : keys) { if (!m_spaceOwners.contains(key)) { ++available; } }
		if (!available) { continue; }
		const auto& gate=m_walk.spaces().at(keys.front()).path.front();
		const double walk=gate.distanceFrom(m_walk.sites()[*destination].entrance);
		candidates.emplace_back((walk+40.)/std::sqrt(available),lot);
	}
	candidates.sort();
	for (const auto& [score,lot] : candidates)
	{
		const auto& keys=m_lotSpaces.at(lot);
		const size_t first=random()%keys.size();
		for (size_t i=0; i<keys.size(); ++i)
		{
			const int64 key=keys[(first+i)%keys.size()];
			if (m_spaceOwners.contains(key)) { continue; }
			const auto& space=m_walk.spaces().at(key);
			const auto type=person.id%4==0 ? VehicleType::KeiCar : VehicleType::PassengerCar;
			const auto car=vehicles.boardPassenger(person.id,from,space.road,graph,roads,-1,type);
			if (!car) { break; }
			m_spaceOwners[key]=person.id;
			person.home=person.origin;
			person.space=key;
			person.parkedType=type;
			person.carrier=person.parkedVehicle=*car;
			person.state=PedestrianState::RidingCar;
			++m_stats.boardedCars;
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
	// 場内のすれ違いができない車路では、進行中の車が出入りし終わるまで次の出庫を待つ。
	vehicles.clearBusyParking();
	HashSet<int64> moving;
	for (const auto& [key,owner] : m_spaceOwners)
	{
		const auto& person=m_people[owner];
		if (person.state!=PedestrianState::Parking && person.state!=PedestrianState::LeavingParking) { continue; }
		const auto& space=m_walk.spaces().at(key);
		if (space.lot>=0 && !space.direct && (person.state==PedestrianState::Parking || person.parkingDistance<space.exitLength))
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
			if (space.lot>=0)
			{
				startFinalWalk(person,space.node);
				if (++m_stats.lotArrivals<=20)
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
			if (space.lot>=0 && !space.direct && person.parkingDistance>=space.exitLength)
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
			const auto vehicle=vehicles.boardPassenger(person.id,space.lot>=0 ? space.exit : space.road,
				m_walk.sites()[*target].vehicle,graph,roads,person.parkedVehicle,person.parkedType);
			if (!vehicle) { continue; }
			if (space.lot>=0)
			{
				person.carrier=*vehicle;
				person.state=PedestrianState::RidingCar;
				if (++m_stats.lotDepartures<=20)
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
	for (const auto& [key,owner] : m_spaceOwners)
	{
		const auto& person=m_people[owner];
		if (person.state==PedestrianState::RidingCar) { continue; }
		const auto& space=m_walk.spaces().at(key);
		const bool exiting=person.state==PedestrianState::LeavingParking && space.lot>=0;
		const auto& path=exiting && !space.direct ? space.exitPath : space.path;
		double distance=person.parkingDistance;
		for (size_t i=1;i<path.size();++i)
		{
			const Vec3 a=path[i-1],b=path[i];
			const double length=a.distanceFrom(b);
			if (distance>length && i+1<path.size()) { distance-=length; continue; }
			Vehicle car;
			car.id=person.parkedVehicle;
			car.type=person.parkedType;
			if (person.state==PedestrianState::Parking || person.state==PedestrianState::LeavingParking) { car.speed=2.f; }
			else { car.state=VehicleState::Parking; }
			car.position=a.lerp(b,Clamp(distance/Max(.001,length),0.,1.));
			Vec3 tangent=b-a;
			// 車室からは後退し、構内通路では前向きに出庫する。
			if (person.state==PedestrianState::LeavingParking && !space.direct)
			{
				const Vec3 nose=path.back()-path[path.size()-2];
				const double turn=Clamp(((exiting ? space.exitLength : space.length)-person.parkingDistance-2.6)/3.8,0.,1.);
				tangent=nose.normalized().lerp(-tangent.normalized(),turn);
			}
			car.heading=static_cast<float>(Atan2(tangent.x,tangent.z));
			car.pitch=static_cast<float>(Atan2(tangent.y,tangent.xz().length()));
			visible << std::move(car);
			break;
		}
	}
}
