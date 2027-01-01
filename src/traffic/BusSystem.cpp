#include "BusSystem.hpp"
#include "../debug/DebugLog.hpp"
#include "../railway/RailwaySite.hpp"
#include "../gen/StationAccess.hpp"
#include <map>
#include <queue>

int BusSystem::addStop(Vec3 position, String name, const RoadNetwork& network,
	float maximumSnapDistance)
{
	int bestEdgeId = -1;
	float bestArcPos = 0.0f;
	double bestDistance = maximumSnapDistance;
	Vec3 bestPosition = position;

	for (const auto& edge : network.edges())
	{
		if (edge.id < 0 || !edge.isRoadbedBuilt()) continue;
		const auto bezier = network.getBezier(edge.id);
		if (!bezier || bezier->totalLength <= 0.0f) continue;
		const int samples = Max(4, static_cast<int>(Ceil(bezier->totalLength / 20.0f)));
		for (int i = 0; i <= samples; ++i)
		{
			const float arcPos = bezier->totalLength * static_cast<float>(i) / samples;
			const Vec3 candidate = bezier->positionAt(arcPos);
			const double distance = Vec2{ candidate.x, candidate.z }
				.distanceFrom(Vec2{ position.x, position.z });
			if (distance >= bestDistance) continue;
			bestDistance = distance;
			bestEdgeId = edge.id;
			bestArcPos = arcPos;
			bestPosition = candidate;
		}
	}

	if (bestEdgeId < 0) return -1;
	BusStop stop;
	stop.id = m_nextStopId++;
	stop.position = bestPosition;
	stop.edgeId = bestEdgeId;
	stop.arcPos = bestArcPos;
	stop.name = name.isEmpty() ? U"バス停 {}"_fmt(stop.id + 1) : std::move(name);
	m_stops << std::move(stop);
	return m_stops.back().id;
}

int BusSystem::addRoute(const Array<int>& stopIds, float headwaySec)
{
	if (stopIds.size() < 2) return -1;
	for (const int stopId : stopIds)
	{
		if (!getStop(stopId)) return -1;
	}
	BusRoute route;
	route.id = m_nextRouteId++;
	route.stopIds = stopIds;
	route.headwaySec = Max(1.0f, headwaySec);
	route.lastSpawnAt = -route.headwaySec;
	m_routes << std::move(route);
	return m_routes.back().id;
}

void BusSystem::update(GameTime gameNow, const SimGraph& simGraph, VehicleManager& vehicles)
{
	for (auto& route : m_routes)
	{
		if (route.stopIds.size() < 2) continue;
		if ((gameNow - route.lastSpawnAt) < route.headwaySec) continue;
		Array<int> stopEdgeIds;
		stopEdgeIds.reserve(route.stopIds.size());
		for (const int stopId : route.stopIds)
		{
			const BusStop* stop = getStop(stopId);
			if (!stop || stop->edgeId < 0)
			{
				stopEdgeIds.clear();
				break;
			}
			stopEdgeIds << stop->edgeId;
		}
		if (stopEdgeIds.size() < 2) continue;
		if (vehicles.spawnBus(stopEdgeIds, route.id, simGraph) >= 0)
		{
			route.lastSpawnAt = gameNow;
		}
	}
}

const BusStop* BusSystem::getStop(int id) const
{
	for (const auto& stop : m_stops)
	{
		if (stop.id == id) return &stop;
	}
	return nullptr;
}

namespace
{
	/// @brief 広場正面の丁字路では向かいの道路を使う。通りの途中なら広場側の車線で左折出入する。
	struct Gate
	{
		BuildingAccessPoint in{},out{};
		Vec2 approach,departure;
	};

	/// @brief 広場前のごく短い取付道路を挟む場合に限り、両方向で直進できる本線へ接続する。
	bool connectsApproach(const Gate& candidate,int junction,Vec2 gate,Vec2 outward,
		const RoadNetwork& roads,const SimGraph& graph)
	{
		const auto* node=graph.getNode(junction);
		const auto* end=roads.getNode(junction);
		if (!node || !end) { return false; }
		for (const int id : node->edgeIds)
		{
			const auto* link=roads.getEdge(id);
			const auto* lanes=graph.getEdge(id);
			if (!link || !lanes || link->id==candidate.in.edgeId || link->length>18. || !StationAccess::isStreet(*link)
				|| link->tunnel || link->useElevation || link->leveeRoad) { continue; }
			const auto* start=roads.getNode(link->nodeA==junction ? link->nodeB : link->nodeA);
			if (!start || start->position.xz().distanceFrom(gate)>6.
				|| (end->position-start->position).xz().dot(outward)<link->length*.96) { continue; }
			bool inbound=false,outbound=false;
			for (const auto& move : node->laneConnections)
			{
				if (move.fromEdgeId==candidate.in.edgeId && move.fromLaneIndex==candidate.in.lane
					&& move.toEdgeId==id && TrafficSpawn::laneOpen(*lanes,move.toLaneIndex)) { inbound=true; }
				if (move.toEdgeId==candidate.out.edgeId && move.toLaneIndex==candidate.out.lane
					&& move.fromEdgeId==id && TrafficSpawn::laneOpen(*lanes,move.fromLaneIndex)) { outbound=true; }
			}
			if (inbound && outbound) { return true; }
		}
		return false;
	}

	Optional<Gate> streetGate(const RailwaySite::Frame& frame,const StationForecourt& site,
		const RoadNetwork& roads,const SimGraph& graph)
	{
		Optional<Gate> result;
		double best=32;
		const Vec2 gate=site.streetAccess.xz();
		for (const auto& road : roads.edges())
		{
			if (!StationAccess::isStreet(road) || road.useElevation || road.tunnel || road.length<23.) { continue; }
			const auto* node=roads.getNode(road.nodeA);
			if (!node || node->position.xz().distanceFromSq(gate)>Square(road.length+23.)) { continue; }
			const auto curve=roads.getBezier(road.id);
			const auto* edge=graph.getEdge(road.id);
			if (!curve || !edge || !edge->isRoadbedBuilt()) { continue; }
			float arc=curve->totalLength*.5f;
			for (int n=0;n<4;++n)
			{
				const auto delta=gate-curve->positionAt(arc).xz();
				arc=Clamp(arc+static_cast<float>(delta.dot(curve->tangentAt(arc).xz())),0.f,curve->totalLength);
			}
			const Vec2 axis=curve->tangentAt(arc).xz().normalized();
			const Vec2 outward=-frame.right.xz();
			const Vec2 delta=curve->positionAt(arc).xz()-gate;
			const bool straight=Abs(axis.dot(outward))>.93;
			const bool extension=delta.length()>12.;
			if (delta.length()>22. || (extension && !straight) || delta.dot(outward)<.5 || (straight && Abs(delta.dot(frame.along.xz()))>5.5)) { continue; }
			if (!straight && Abs(axis.dot(frame.along.xz()))<.93) { continue; }
			const float low=road.cutoffA+6.2f, high=road.length-road.cutoffB-6.2f;
			if (low>=high) { continue; }
			Gate candidate;
			bool valid=true;
			double score=delta.length()+(straight ? 0. : 6.);
			for (const bool entering : {true,false})
			{
				const Vec2 wanted=straight ? outward*(entering ? -1. : 1.) : -frame.along.xz();
				const bool forward=axis.dot(wanted)>0;
				const float sign=forward ? 1.f : -1.f;
				const float at=Clamp(arc+(entering ? -1.f : 1.f)*sign*8.6f,low,high);
				if ((at-arc)*sign*(entering ? -1.f : 1.f)<2.f) { valid=false; break; }
				int lane=-1;
				float outer=1e6f;
				for (int i=0;i<static_cast<int>(edge->lanes.size());++i)
				{
					if (!TrafficSpawn::laneOpen(*edge,i) || TrafficCommon::isForwardLane(*edge,i)!=forward) { continue; }
					const float side=edge->lanes[i].centerAt(at/road.length)*sign;
					if (side<outer) { outer=side; lane=i; }
				}
				if (lane<0) { valid=false; break; }
				const auto tangent=curve->tangentAt(at);
				const Vec3 point=curve->positionAt(at)+tangentToRight(tangent)*edge->lanes[lane].centerAt(at/road.length);
				(entering ? candidate.in : candidate.out)=BuildingAccessPoint{-1,road.id,lane,at,point.xz(),BuildingType::None};
				(entering ? candidate.approach : candidate.departure)=tangent.xz().normalized()*sign;
				score+=point.xz().distanceFrom(gate)*.12;
			}
			if (extension && valid)
			{
				const int junction=arc<road.length*.5f ? road.nodeA : road.nodeB;
				valid=connectsApproach(candidate,junction,gate,outward,roads,graph);
			}
			if (valid && score<best) { result=candidate; best=score; }
		}
		return result;
	}

	/// @brief 進行方向を保ったまま、出庫側からの到達範囲と入庫側へ戻れる範囲を別々に求める。
	using LaneKey=std::pair<int,int>;
	struct Visit
	{
		double cost;
		LaneKey previous;
	};
	using Stops=std::map<LaneKey,Visit>;

	/// @brief 往復とも大通りを優先し、対向車とすれ違いにくい生活道路への近道を避ける。
	Stops reach(const SimGraph& graph,const RoadNetwork& roads,const BuildingAccessPoint& start,bool reverse)
	{
		using Item=std::tuple<double,LaneKey,LaneKey>;
		std::priority_queue<Item,std::vector<Item>,std::greater<Item>> queue;
		Stops visits;
		queue.emplace(0.,LaneKey{start.edgeId,start.lane},LaneKey{-1,-1});
		while (!queue.empty())
		{
			const auto [cost,key,previous]=queue.top();
			queue.pop();
			if (visits.contains(key)) { continue; }
			const auto* edge=graph.getEdge(key.first);
			const auto* street=roads.getEdge(key.first);
			if (!street || !StationAccess::isStreet(*street) || !edge || !TrafficSpawn::laneOpen(*edge,key.second)) { continue; }
			visits.emplace(key,Visit{cost,previous});
			const bool forward=TrafficCommon::isForwardLane(*edge,key.second)!=reverse;
			const auto* node=graph.getNode(forward ? edge->nodeB : edge->nodeA);
			const double width=street->totalWidth();
			const double next=cost+edge->length+(width<6. ? 510. : width<8. ? 135. : 0.);
			if (!node || next>1450.) { continue; }
			for (const auto& link : node->laneConnections)
			{
				const LaneKey from{link.fromEdgeId,link.fromLaneIndex},to{link.toEdgeId,link.toLaneIndex};
				if ((reverse ? to : from)!=key) { continue; }
				const auto goal=reverse ? from : to;
				if (!visits.contains(goal)) { queue.emplace(next,goal,key); }
			}
		}
		return visits;
	}

	/// @brief 選定時の接続車線をそのまま走行経路にする。出発車線は車両の現在位置なので除く。
	Array<RouteWaypoint> streetPath(const SimGraph& graph,const Stops& visits,LaneKey key,bool reverse)
	{
		Array<RouteWaypoint> path;
		while (visits.at(key).previous.first>=0)
		{
			const auto previous=visits.at(key).previous;
			const auto [id,lane]=reverse ? previous : key;
			const auto& edge=*graph.getEdge(id);
			const float arc=TrafficCommon::isForwardLane(edge,lane) ? 0.f : edge.length;
			path << RouteWaypoint{id,lane,arc,edge.length,edge.length/Max(1.f,edge.speedLimit/3.6f)};
			key=previous;
		}
		if (!reverse) { path.reverse(); }
		return path;
	}

	Optional<VehicleManager::StationTrip> neighborhoodStop(const Gate& gate,const RoadNetwork& roads,const SimGraph& graph,
		const BuildingAccessIndex& buildings)
	{
		const auto outward=reach(graph,roads,gate.out,false),inward=reach(graph,roads,gate.in,true);
		double best=Math::Inf;
		Optional<BuildingAccessPoint> result;
		for (const auto& [key,visit] : outward)
		{
			const auto home=inward.find(key);
			const auto* road=roads.getEdge(key.first);
			if (home==inward.end() || !road || road->totalWidth()<6. || road->useElevation || road->tunnel) { continue; }
			for (const auto& door : buildings.onEdge(key.first))
			{
				const double radius=door.position.distanceFrom(gate.out.position);
				if (door.lane!=key.second || radius<195. || radius>860.
					|| door.arc<road->cutoffA+10. || door.arc>road->length-road->cutoffB-10.) { continue; }
				const double score=Abs(radius-445.)+.23*(visit.cost+home->second.cost)+(road->totalWidth()<10. ? 135. : 0.)
					+(isResidentialBuildingType(door.type) ? 0. : 66.);
				if (score<best) { result=door; best=score; }
			}
		}
		if (!result) { return none; }
		const LaneKey target{result->edgeId,result->lane};
		return VehicleManager::StationTrip{gate.out,*result,gate.in,streetPath(graph,outward,target,false),streetPath(graph,inward,target,true)};
	}
}

void BusSystem::prepareStations(const TrainNetwork& rail,const World& world,const RoadNetwork& roads,
	const SimGraph& graph,VehicleManager& vehicles)
{
	m_shuttles.clear();
	for (const auto& node : rail.nodes())
	{
		if (!node.isPassengerStation() || !node.forecourt || !RailwaySite::hasTransitCircle(*node.forecourt)) { continue; }
		const auto base=RailwaySite::stationFrame(rail,node.id);
		if (!base) { continue; }
		const auto& site=*node.forecourt;
		const RailwaySite::Frame frame{site.origin,base->along,base->right};
		const auto layout=RailwaySite::transitCircle(frame,site);
		const auto& road=layout.pavement;
		// 両端で前後の張り出しを含む旋回余裕を取り、中央に出入口と停車用の直線を残す。
		constexpr double turnInset=12.8;
		if (layout.street.x>=road.x || road.h<2.*turnInset+2.*RailwaySite::kTransitApproachWidth) { continue; }
		const auto gate=streetGate(frame,site,roads,graph);
		const auto stop=gate ? neighborhoodStop(*gate,roads,graph,vehicles.buildingAccess()) : none;
		if (!stop)
		{
			DBG_LOG(U"[StationBus] station={} access={} skipped={}"_fmt(node.id,site.streetAccess,gate ? U"roundTrip" : U"curb"));
			continue;
		}
		Shuttle line;
		line.station=node.id;
		line.trip=*stop;
		const auto local=[&](Vec2 position)
		{
			const Vec2 delta=position-frame.origin.xz();
			return Vec2{delta.dot(frame.right.xz()),delta.dot(frame.along.xz())};
		};
		const auto add=[&](Vec2 q)
		{
			Vec3 p=frame.point(q.x,0,q.y);
			p.y=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z))+(q.x<road.x ? .21 : .08);
			const double d=line.path.isEmpty() ? 0. : p.distanceFrom(line.path.back());
			if (!line.path.isEmpty() && d<.01) { return; }
			line.distances << (line.path.isEmpty() ? 0. : line.distances.back()+d);
			line.path << p;
		};
		// 白線内に収まるよう島の両端で大きく回り、駅側の直線部で停車する。
		const double cx=road.center().x+1.15,radius=9.35,west=cx-radius,east=cx+radius;
		const double farZ=road.y+road.h-turnInset,nearZ=road.y+turnInset;
		const double gateZ=Clamp(layout.gateZ,nearZ+2.5,farZ-2.5);
		const auto approach=[&](bool inbound)
		{
			const auto& end=inbound ? line.trip.entry : line.trip.exit;
			const Vec2 aim=inbound ? gate->approach : -gate->departure;
			const Vec2 a=local(end.position),d{west,Clamp(gateZ+(inbound ? 6. : -6.),nearZ,farZ)};
			const Vec2 b=local(end.position+aim*Min(8.,a.distanceFrom(d)*.48));
			const Vec2 c{west,gateZ+(inbound ? 1.45 : -1.45)};
			for (int i=0;i<=24;++i)
			{
				const double t=(inbound ? i : 24-i)/24.,u=1.-t;
				add(a*(u*u*u)+b*(3.*t*u*u)+c*(3.*t*t*u)+d*(t*t*t));
			}
		};
		approach(true);
		const auto turn=[&](double z,double sign)
		{
			for (int k=0;k<=32;++k)
			{
				const double angle=Math::Pi*k/32.;
				add({cx-sign*radius*Cos(angle),z+sign*radius*Sin(angle)});
			}
		};
		turn(farZ,1.);
		const int bay=layout.stops/2;
		add({east,layout.bayZ(bay)});
		line.bay=line.arc=line.distances.back();
		line.wait=38.+node.id%23;
		turn(nearZ,-1.);
		// 車体先端が歩道へ出る前の直線で合流を待つ。
		line.hold=line.distances.back();
		approach(false);
		line.id=vehicles.reserveVehicleId();
		DBG_LOG(U"[StationBus] station={} bus={} bay={} gate={} edge={} entry={:.1f} exit={:.1f} stop={} pos={} length={:.1f}"_fmt(
			node.id,line.id,bay+1,site.streetAccess,line.trip.entry.edgeId,line.trip.entry.arc,line.trip.exit.arc,line.trip.stop.edgeId,line.trip.stop.position,line.distances.back()));
		m_shuttles << std::move(line);
	}
}

void BusSystem::updateStations(double dt,GameTime now,double hour,const TrainNetwork& rail,const RoadNetwork& roads,
	const SimGraph& graph,VehicleManager& vehicles)
{
	for (const auto& arrival : vehicles.drainBusArrivals())
	{
		for (auto& line : m_shuttles)
		{
			if (line.id!=arrival.id) { continue; }
			line.onRoad=false;
			line.suspended=!arrival.arrived;
			line.arc=0;
			DBG_LOG(U"[StationBus] return station={} bus={} success={} time={:.1f}"_fmt(line.station,line.id,arrival.arrived,now));
		}
	}
	if (dt<=0) { return; }
	for (auto& line : m_shuttles)
	{
		if (line.suspended || line.onRoad) { continue; }
		const auto* node=rail.getNode(line.station);
		if (!node || !node->forecourt || !roads.getEdge(line.trip.entry.edgeId) || !roads.getEdge(line.trip.stop.edgeId))
		{
			vehicles.cancelBusMerge(line.id);
			line.suspended=true;
			continue;
		}
		if (line.arc<line.bay)
		{
			line.arc=Min(line.bay,line.arc+dt*Min(3.8,Math::Sqrt(2.4*(line.bay-line.arc)+.45)));
			if (line.arc>=line.bay)
			{
				line.wait=36.;
				DBG_LOG(U"[StationBus] bay station={} bus={} time={:.1f}"_fmt(line.station,line.id,now));
			}
			continue;
		}
		if (line.wait>0)
		{
			if (hour>=5 && hour<23) { line.wait=Max(0.,line.wait-dt); }
			continue;
		}
		const double length=line.distances.back();
		if (!line.merging && line.arc>=line.hold)
		{
			line.merging=vehicles.reserveBusMerge(line.id,line.trip.exit,graph);
			if (!line.merging) { continue; }
		}
		const double limit=line.merging ? length : line.hold;
		line.arc=Min(limit,line.arc+dt*Min(3.8,Math::Sqrt(2.4*(line.arc-line.bay)+.45)));
		if (line.arc>=length)
		{
			line.onRoad=vehicles.dispatchStationBus(line.id,line.station,line.trip,graph,roads);
			if (line.onRoad)
			{
				line.merging=false;
				DBG_LOG(U"[StationBus] depart station={} bus={} edge={} stop={} time={:.1f}"_fmt(
					line.station,line.id,line.trip.exit.edgeId,line.trip.stop.edgeId,now));
			}
		}
	}
}

void BusSystem::appendStationBuses(Array<Vehicle>& visible) const
{
	for (const auto& line : m_shuttles)
	{
		if (line.onRoad || line.suspended) { continue; }
		const auto sample=[&](double arc)
		{
			const auto& distances=line.distances;
			if (arc<=0) { return line.path.front(); }
			if (arc>=distances.back()) { return line.path.back(); }
			const auto j=static_cast<size_t>(std::upper_bound(distances.begin(),distances.end(),arc)-distances.begin());
			return line.path[j-1].lerp(line.path[j],(arc-distances[j-1])/(distances[j]-distances[j-1]));
		};
		Vehicle bus;
		bus.id=line.id;
		bus.busRouteId=line.station;
		bus.type=VehicleType::Bus;
		bus.position=sample(line.arc);
		const Vec3 forward=sample(line.arc+2.6)-sample(line.arc-2.6);
		bus.heading=static_cast<float>(Atan2(forward.x,forward.z));
		bus.pitch=static_cast<float>(Atan2(forward.y,forward.xz().length()));
		if (line.wait>0) { bus.state=VehicleState::WaitingBusStop; }
		else if (line.arc>=line.hold && !line.merging) { bus.speed=0; }
		else { bus.speed=3.8f; }
		visible << std::move(bus);
	}
}
