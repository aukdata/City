#include "PedestrianManager.hpp"
#include "SeparatedCrossings.hpp"
#include "../gen/GenerationSettings.hpp"
#include "../debug/DebugLog.hpp"

bool PedestrianManager::beginTrip(int id, int64 destination, PedestrianTripMode mode)
{
	if (!InRange(id, 0, static_cast<int>(m_people.size()) - 1))
	{
		return false;
	}
	auto& person = m_people[id];
	const auto from = m_walk.siteIndex(person.origin), to = m_walk.siteIndex(destination);
	if (!from || !to || person.origin == destination || person.state == PedestrianState::RidingCar ||
		person.state == PedestrianState::RidingTrain || person.state == PedestrianState::RidingBus ||
		person.state == PedestrianState::WaitingBus || person.space>=0 || person.visit.node>=0)
	{
		return false;
	}
	// 車の自動生成を無効にした街では、指定された自動車移動も徒歩へ揃える。
	if (!m_carsEnabled && (mode == PedestrianTripMode::Car || mode==PedestrianTripMode::ParkAndRide))
	{
		mode = PedestrianTripMode::Walk;
	}
	if (person.bus>=0) { person.bus=-1; person.home=-1; }
	person.destination = destination;
	person.mode = mode;
	person.finalWalk = false;
	person.fromStation = person.toStation = -1;
	person.fromParking = person.toParking = -1;
	if (mode==PedestrianTripMode::ParkAndRide)
	{
		const int a=parkRideOrigin(*from),b=m_nearStation[*to];
		const int station=a<0 ? -1 : m_driveStation[a];
		if (station<0 || b<0 || !m_railDestinations.at(station).contains(b)) { person.mode=PedestrianTripMode::Walk; }
		else
		{
			person.fromStation=m_walk.stations()[station].stationId;
			person.toStation=m_walk.stations()[b].stationId;
			person.fromParking=m_walk.sites()[a].key;
		}
	}
	if (mode == PedestrianTripMode::Train)
	{
		const int a = m_nearStation[*from], b = m_nearStation[*to];
		if (a < 0 || b < 0 || a == b ||
			!m_servedStations.contains(pairKey(m_walk.stations()[a].stationId, m_walk.stations()[b].stationId)))
		{
			person.mode = PedestrianTripMode::Walk;
		}
		else
		{
			person.fromStation = m_walk.stations()[a].stationId;
			person.toStation = m_walk.stations()[b].stationId;
		}
	}
	if (m_carsEnabled && mode == PedestrianTripMode::Car && !m_nearLots[*to].isEmpty())
	{
		person.mode = PedestrianTripMode::DriveAndWalk;
		person.fromParking = person.origin;
	}
	else if (m_carsEnabled && mode == PedestrianTripMode::Car)
	{
		const int a = m_nearParking[*from], b = m_nearParking[*to];
		if (a < 0 || b < 0 || a == b)
		{
			person.mode = PedestrianTripMode::Walk;
		}
		else
		{
			person.fromParking = m_walk.sites()[a].key;
			person.toParking = m_walk.sites()[b].key;
		}
	}
	person.state = PedestrianState::Planning;
	person.readyAt = m_now;
	person.route = {};
	person.step = 0;
	person.distance = 0;
	return true;
}
/// @brief 行先の方角に列車が走る側で、同じ駅の利用者が複数の乗車口へ分かれて歩く。
int PedestrianManager::boardingNode(const Pedestrian& person,const PedestrianStation& station) const
{
	const auto dest=m_walk.stationIndex(person.toStation);
	if (!dest || station.boarding.isEmpty()) { return station.node; }
	const Vec3 target=m_walk.stations()[*dest].platform-station.platform;
	if (target.lengthSq()<.01) { return station.node; }
	const Vec3 direction=target.normalized();
	double best=-Math::Inf;
	int node=station.node;
	for (const auto& bay : station.boarding)
	{
		// 抽選結果は住民と乗車口に固定し、再探索や画面移動で場所を変えない。
		uint32 value=static_cast<uint32>(bay.node)*0x9E3779B9u ^ static_cast<uint32>(person.id)*0x7FEB352Du;
		value^=value>>16; value*=0x846CA68Bu; value^=value>>16;
		const double score=2.*direction.dot(bay.along)+static_cast<double>(value%1024)/1024.;
		if (score>best) { best=score; node=bay.node; }
	}
	return node;
}

/// @brief 到着した人を乗車口ごとの列に並べ、改札に戻るまで同じ位置を保つ。
void PedestrianManager::joinTrainQueue(Pedestrian& person)
{
	auto& queue=m_stationQueues[person.fromStation];
	const auto index=m_walk.stationIndex(person.fromStation);
	if (index)
	{
		for (const auto& bay : m_walk.stations()[*index].boarding)
		{
			if (bay.node!=person.node) { continue; }
			const Vec3 at=m_walk.nodes()[bay.node].position;
			const Vec3 right{bay.along.z,0,-bay.along.x};
			constexpr std::array<double,5> offsets{0.,-.68,.68,-1.36,1.36};
			bool placed=false;
			for (const double row : {.67,.0,-.67})
			{
				for (const double offset : offsets)
				{
					const Vec3 position=at+right*row+bay.along*offset;
					if (queue.any([&](int id){return m_people[id].position.distanceFromSq(position)<.34;})) { continue; }
					person.position=position;
					placed=true;
					break;
				}
				if (placed) { break; }
			}
			person.heading=static_cast<float>(Math::Atan2(right.x,right.z)+(person.id%9-4)*.044);
			break;
		}
	}
	queue << person.id;
}
bool PedestrianManager::plan(Pedestrian& person)
{
	const auto destination = m_walk.siteIndex(person.destination);
	if (!destination)
	{
		finish(person);
		return false;
	}
	int target = person.visit.node>=0 ? person.visit.node : m_walk.sites()[*destination].node;
	if (!person.finalWalk && person.mode==PedestrianTripMode::Bus)
	{
		const auto line=m_busLines.find(person.bus);
		if (line==m_busLines.end()) { person.finalWalk=true; }
		else { target=line->second.stops[person.fromStop].node; }
	}
	if (!person.finalWalk && person.mode == PedestrianTripMode::Train)
	{
		const auto station = m_walk.stationIndex(person.fromStation);
		if (station)
		{
			target = boardingNode(person,m_walk.stations()[*station]);
		}
		else
		{
			person.finalWalk = true;
		}
	}
	if (!person.finalWalk && (person.mode == PedestrianTripMode::Car || person.mode==PedestrianTripMode::ParkAndRide
		|| person.mode==PedestrianTripMode::DriveAndWalk))
	{
		const auto parking = m_walk.siteIndex(person.fromParking);
		if (parking)
		{
			const auto* garage=homeSpace(person.garageKey(person.fromParking));
			target = garage ? garage->node : m_walk.sites()[*parking].node;
		}
		else
		{
			person.finalWalk = true;
		}
	}
	if (person.returning && person.finalWalk && person.space>=0)
	{
		target=m_walk.spaces().at(person.space).node;
	}
	const auto route = m_walk.route(person.node, target, GenerationSettings::get().pedestrians_routeExpansionLimit);
	m_stats.expansions += m_walk.lastExpansions();
	++m_stats.planned;
	if (!route)
	{
		++m_stats.failedRoutes;
		if (person.visit.node>=0) { m_reservedPlaces.erase(person.visit.node); person.visit={}; }
		if (person.bus>=0) { person.bus=-1; person.home=-1; }
		// 駅の改築などで車室まで歩けなくなったときは往復の予約も解く。
		if (person.space>=0) { releaseSpace(person); }
		person.state = PedestrianState::Inside;
		person.readyAt = m_now + 15 + (random() % 20);
		return false;
	}
	person.route = *route;
	person.step = 0;
	person.distance = 0;
	person.sampledAt = m_now;
	person.state = PedestrianState::Walking;
	if (person.id<8 && m_walk.siteIndex(person.origin))
	{
		const auto& site=m_walk.sites()[*m_walk.siteIndex(person.origin)];
		if (person.node==site.node && site.sidewalk>=0)
		{
			DBG_LOG(U"[FootDeparture] person={} building={} entrance={} sidewalk={} time={:.1f}"_fmt(
				person.id,site.key,site.entrance,m_walk.nodes()[site.sidewalk].position,m_now));
		}
	}
	if (person.route.steps.isEmpty())
	{
		arriveOnFoot(person);
	}
	return true;
}
void PedestrianManager::finish(Pedestrian& person)
{
	const auto destination = m_walk.siteIndex(person.destination);
	if (destination)
	{
		person.origin = person.destination;
		person.node = m_walk.sites()[*destination].node;
		person.position = m_walk.sites()[*destination].entrance;
		++m_stats.completed;
	}
	if (person.bus>=0 && (person.origin==person.home || !destination))
	{
		person.bus=-1;
		person.home=-1;
	}
	person.destination = -1;
	person.carrier = -1;
	person.route = {};
	person.state = PedestrianState::Inside;
	// 勤務中は車室を保持し、帰宅後は次の出勤まで自宅で過ごす。
	if (person.workplace>=0 && person.origin==person.workplace)
	{
		person.readyAt=m_now+300.+random()%210;
		return;
	}
	if (person.workplace>=0 && person.origin==person.residence)
	{
		person.readyAt=Max(m_now+150.,person.nextShift);
		return;
	}
	// 買い物中は車を置いたまま滞在し、帰りに同じ車を取りに戻る。
	const bool shopping = person.mode == PedestrianTripMode::DriveAndWalk && person.space >= 0;
	person.readyAt = m_now + (person.bus>=0 ? 90. + random()%180 : shopping ? 240. + random() % 660
		: GenerationSettings::get().pedestrians_destinationRestSeconds * (.5 + (random() % 100) * .01));
}
void PedestrianManager::arriveOnFoot(Pedestrian& person)
{
	person.route = {};
	person.step = 0;
	person.distance = 0;
	person.waitingSince = m_now;
	person.sampledAt = m_now;
	if (person.visit.node>=0)
	{
		person.node=person.visit.node;
		person.position=m_walk.nodes()[person.node].position;
		person.heading=person.visit.heading;
		person.state=PedestrianState::Resting;
		const bool eating=person.visit.shop && person.visit.seatHeight>0;
		person.readyAt=m_now+(eating ? 170+random()%230 : person.visit.shop ? 45+random()%90 : 70+random()%185);
		if (person.visit.shop && person.id<2000)
		{
			DBG_LOG(U"[StationShop] enter person={} origin={} node={} seated={} position={} time={:.1f} until={:.1f}"_fmt(
				person.id,person.origin,person.node,eating,person.position,m_now,person.readyAt));
		}
		else if (!person.visit.shop && person.id<1500)
		{
			DBG_LOG(U"[StationPlaza] rest person={} origin={} node={} position={} time={:.1f} until={:.1f}"_fmt(
				person.id,person.origin,person.node,person.position,m_now,person.readyAt));
		}
		return;
	}
	if (person.returning && person.finalWalk && person.space>=0)
	{
		const auto& space=m_walk.spaces().at(person.space);
		if (space.lot>=0) { person.parkingDistance=space.exitLength; }
		person.state=PedestrianState::LeavingParking;
		person.carrier=person.parkedVehicle;
		return;
	}
	if (person.finalWalk || person.mode == PedestrianTripMode::Walk)
	{
		finish(person);
	}
	else if (person.mode==PedestrianTripMode::Bus)
	{
		joinBusQueue(person);
	}
	else if (person.mode == PedestrianTripMode::Train)
	{
		person.state = PedestrianState::WaitingTrain;
		joinTrainQueue(person);
	}
	else
	{
		person.state = PedestrianState::WaitingCar;
		person.readyAt = m_now;
	}
}
void PedestrianManager::startFinalWalk(Pedestrian& person, int node)
{
	resumeWalk(person,node,true);
}
void PedestrianManager::resumeWalk(Pedestrian& person,int node,bool finalWalk)
{
	person.finalWalk=finalWalk;
	person.node = node;
	person.position = m_walk.nodes()[node].position;
	person.carrier = -1;
	person.state = PedestrianState::Planning;
	person.readyAt = m_now;
	person.route = {};
}
void PedestrianManager::advance(
	Pedestrian& person, double elapsed, const RoadNetwork& roads, const VehicleManager& vehicles)
{
	float travel = person.speed * static_cast<float>(elapsed);
	while (person.step < person.route.steps.size())
	{
		const int step = person.route.steps[person.step];
		const auto& link = m_walk.links()[Abs(step) - 1];
		if (link.crossingNode >= 0)
		{
			if (!JunctionCrossings::mayWalk(person.distance, link.crossingEdge, vehicles.getTrafficLight(link.crossingNode),
				roads.getNode(link.crossingNode), m_busyCrossings.contains(pairKey(link.crossingNode, link.crossingEdge)),
				m_busyJunctions.contains(link.crossingNode))) { break; }
			travel = Min(travel, person.speed * static_cast<float>(m_stepDt));
		}
		const float amount = Min(travel, link.length - person.distance);
		person.distance += amount;
		travel -= amount;
		const Vec3 before = person.position;
		person.position = m_walk.position(step, person.distance);
		const Vec3 direction = person.position - before;
		if (direction.lengthSq() > .00001)
		{
			person.heading = static_cast<float>(Math::Atan2(direction.x, direction.z));
		}
		if (person.distance + .001f < link.length)
		{
			break;
		}
		person.node = step > 0 ? link.b : link.a;
		if (person.id<8 && !person.step && m_walk.siteIndex(person.origin)
			&& person.node==m_walk.sites()[*m_walk.siteIndex(person.origin)].sidewalk)
		{
			DBG_LOG(U"[FootDeparture] sidewalk person={} position={} time={:.1f}"_fmt(person.id,person.position,m_now));
		}
		++person.step;
		person.distance = 0;
		if (person.step == person.route.steps.size())
		{
			arriveOnFoot(person);
			break;
		}
		if (travel <= 0)
		{
			break;
		}
	}
}
