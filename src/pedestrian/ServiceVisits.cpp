#include "PedestrianManager.hpp"
#include "../world/ServiceArea.hpp"

#include "../debug/DebugLog.hpp"
#include "../traffic/TrafficSpawn.hpp"

namespace
{
	constexpr int kVisitorBase=100000000;
	/// @brief 片側ずつ、車線接続がある高速道路だけをたどる。別の休憩施設を経由しない。
	Array<RouteWaypoint> highway(const SimGraph& graph,int middle,bool inbound,const Array<OutsideConnections::Connection>& outside)
	{
		struct Link { int next, lane, otherLane; };
		HashTable<int,Link> links;
		links[middle]={-1,0,0};
		Array<int> queue{middle};
		for (size_t i=0;i<queue.size();++i)
		{
			const auto* edge=graph.getEdge(queue[i]);
			const int endpoint=inbound ? edge->nodeA : edge->nodeB;
			const auto* node=graph.getNode(endpoint);
			if (!node) { continue; }
			if (i>=2 && outside.any([&](const auto& c){ return c.nodeId==endpoint && c.edgeId==edge->id; }))
			{
				Array<RouteWaypoint> path;
				int lane=links.at(edge->id).lane;
				for (int id=edge->id;id>=0;)
				{
					const auto& link=links.at(id);
					const auto* e=graph.getEdge(id);
					path << RouteWaypoint{id,lane,0,e->length,e->length/Max(1.f,e->speedLimit/3.6f)};
					id=link.next;
					if (id>=0) { lane=inbound ? link.otherLane : links.at(id).lane; }
				}
				if (!inbound) { std::reverse(path.begin(),path.end()); }
				return path;
			}
			for (const auto& conn : node->laneConnections)
			{
				if ((inbound ? conn.toEdgeId : conn.fromEdgeId)!=edge->id) { continue; }
				const int id=inbound ? conn.fromEdgeId : conn.toEdgeId;
				if (links.contains(id) || (i>0 && graph.restEntrances.contains(id))) { continue; }
				const auto* other=graph.getEdge(id);
				const int lane=inbound ? conn.fromLaneIndex : conn.toLaneIndex;
				const int here=inbound ? conn.toLaneIndex : conn.fromLaneIndex;
				if (!other || other->roadType!=RoadType::Expressway || !other->isRoadbedBuilt()
					|| !TrafficSpawn::laneOpen(*edge,here) || !TrafficSpawn::laneOpen(*other,lane)
					|| other->lanes[lane].dir!=LaneDir::Forward || edge->lanes[here].dir!=LaneDir::Forward) { continue; }
				const int needed=links.at(edge->id).lane;
				bool connected=true;
				for (int l=Min(needed,here);l<=Max(needed,here);++l)
				{
					if (!TrafficSpawn::laneOpen(*edge,l) || edge->lanes[l].dir!=LaneDir::Forward) { connected=false; break; }
				}
				if (!connected) { continue; }
				links[id]={edge->id,lane,here};
				queue << id;
			}
		}
		return {};
	}

	/// @brief 乗用車は店舗前で後退出庫。大型車は手前の通路から斜めに入り、前進して反対側の通路に抜ける。
	ParkingSpace stall(const ServiceArea& a,int edge,int index)
	{
		ParkingSpace space;
		space.key=(int64{1}<<58)+(static_cast<int64>(edge)<<8)+index;
		space.lot=edge;
		const double x=a.bay(index);
		const auto path=[&](double sign,BuildingAccessPoint& gate,Array<Vec3>& points,double& distance)
		{
			const auto point=a.at(sign*a.gate(),0);
			gate={space.key,edge,0,static_cast<float>(a.arc+sign*a.gate()),point.xz(),BuildingType::Shop};
			const auto add=[&](double u,double z)
			{
				const Vec3 p=a.at(u,z);
				if (!points.isEmpty()) { distance+=points.back().distanceFrom(p); }
				points << p;
			};
			const bool truck=a.heavy(index);
			const double lane=truck ? (sign<0 ? a.truckAisle : 2*a.truckRow-a.truckAisle) : a.aisle;
			for (int j=0;j<=32;++j)
			{
				const double t=j/32.;
				add(sign*(a.gate()-a.taper*t),lane*a.blend(t));
			}
			if (truck)
			{
				// 3:4 の斜め車室。中央から直線 7.25 m の先を半径 11 m で通路に接続。
				space.loadingLength=2.*a.truckHalf;
				for (int j=0;j<=16;++j)
				{
					const double angle=Atan2(a.truckAxis.y,a.truckAxis.x)*j/16.;
					add(x+sign*(a.truckHalf*a.truckAxis.x+a.turnRadius*(a.truckAxis.y-Sin(angle))),
						lane-sign*a.turnRadius*(1-Cos(angle)));
				}
				add(x,a.truckRow);
				if (sign>0) { space.reverseEnd=points.size()-1; }
				return;
			}
			const double r=4.6;
			// 出庫は車室から一度進行方向の手前へ下がってから、前進に切り替える。
			if (sign>0) { add(x-r-1.5,a.aisle); space.reverseEnd=points.size()-1; }
			for (int j=0;j<=12;++j)
			{
				const double angle=j*Math::HalfPi/12.;
				add(x-r+r*Sin(angle),a.aisle+r*(1-Cos(angle)));
			}
			add(x,a.row);
		};
		path(-1.,space.road,space.path,space.length);
		path(1.,space.exit,space.exitPath,space.exitLength);
		return space;
	}
}

void PedestrianManager::restArrival(const VehicleManager::PassengerArrival& arrival)
{
	const int i=arrival.passengerId-kVisitorBase;
	if (i<0 || i>=static_cast<int>(m_visitors.size())) { return; }
	auto& p=m_visitors[i];
	if (p.state!=PedestrianState::RidingCar || p.space!=arrival.parkingKey) { return; }
	p.state=arrival.arrived ? PedestrianState::Parking : PedestrianState::Inside;
	p.parkingDistance=0;
	DBG_LOG(U"[RestVisit] gate car={} bay={} arrived={} t={:.1f}"_fmt(p.parkedVehicle,p.space,arrival.arrived,m_now));
}

void PedestrianManager::updateRestStops(VehicleManager& vehicles,const SimGraph& graph,const RoadNetwork& roads,const World& world)
{
	if (m_restDirty)
	{
		m_restDirty=false;
		HashSet<int> live;
		for (const auto& obj : roads.objects())
		{
			if (obj.id<0 || obj.type!=RoadObjectType::ServiceArea) { continue; }
			const int edge=obj.parentEdgeId;
			const auto* road=roads.getEdge(edge);
			const auto curve=roads.getBezier(edge);
			if (!road || !curve || !graph.getEdge(edge)) { continue; }
			const auto a=ServiceArea::layout(*road,*curve,obj,world);
			if (!a) { continue; }
			auto incoming=highway(graph,edge,true,vehicles.outsideConnections());
			auto outgoing=highway(graph,edge,false,vehicles.outsideConnections());
			if (incoming.size()<3 || outgoing.size()<3)
			{
				DBG_LOG(U"[RestVisit] unavailable edge={} in={} out={} position={}"_fmt(edge,incoming.size(),outgoing.size(),a->center));
				continue;
			}
			live.insert(edge);
			auto& stop=m_restStops[edge];
			stop.incoming=std::move(incoming);
			stop.outgoing=std::move(outgoing);
			if (!stop.bays.isEmpty() && stop.bays.size()==static_cast<size_t>(a->count())
				&& stop.bays.front().space.path.back().distanceFrom(a->at(a->bay(0),a->row))<.05) { continue; }
			for (const auto& b : stop.bays) { if (b.driver>=0) { m_visitors[b.driver].state=PedestrianState::Inside; } }
			stop.bays.clear();
			for (int i=0;i<a->count();++i)
			{
				RestBay b;
				b.space=stall(*a,edge,i);
				const double x=a->bay(i);
				if (a->heavy(i))
				{
					// 右側ドアから車室境界に沿って前へ出て、中央横断口に集める。
					b.footpath={a->at(x+3.6,a->truckRow+1.8),a->at(x+7.1,23.),a->at(0,23.),
						a->at(0,37.),a->at(0,a->walk,.11)};
				}
				else
				{
					b.footpath={a->at(x+1.29,a->row),a->at(x+1.29,a->row+2.65),
						a->at(x+1.29,a->walk,.11),a->at(0,a->walk,.11)};
				}
				b.footpath << a->at(0,a->door-.5,.11);
				stop.bays << std::move(b);
			}
			DBG_LOG(U"[RestVisit] edge={} origin={} entry={} exit={} merge={} destination={} cars={} trucks={} garden={} position={} along={} rise={:.2f}"_fmt(
				edge,stop.incoming.front().edgeId,stop.incoming[stop.incoming.size()-2].edgeId,stop.outgoing[1].edgeId,
				stop.outgoing[2].edgeId,stop.outgoing.back().edgeId,a->cars,a->trucks,a->garden,a->center,a->along,a->rise));
		}
		for (auto it=m_restStops.begin();it!=m_restStops.end();)
		{
			if (live.contains(it->first)) { ++it; continue; }
			for (const auto& b : it->second.bays) { if (b.driver>=0) { m_visitors[b.driver].state=PedestrianState::Inside; } }
			it=m_restStops.erase(it);
		}
	}
	for (auto& [edge,stop] : m_restStops)
	{
		// 初期交通には既に休憩中の客と分流直前の車も含む。以後の来客は必ず地図境界から出発。
		if (m_now>=stop.nextArrival)
		{
			const int initial=m_firstRestUpdate ? static_cast<int>(stop.bays.size()/4) : 0;
			stop.nextArrival=m_now+120+random()%70;
			for (int j=0;j<=initial;++j)
			{
				const int n=static_cast<int>(stop.bays.size());
				const bool freight=j>0 ? j%3==1 : random()%3==0;
				// 車種ごとに探索開始位置を選ぶ。大型車を常に列の先頭に集めない。
				const int cars=static_cast<int>(std::count_if(stop.bays.begin(),stop.bays.end(),
					[](const RestBay& bay){ return bay.space.loadingLength==0; }));
				const int capacity=freight ? n-cars : cars;
				if (!capacity) { continue; }
				int idx=(freight ? cars : 0)+static_cast<int>(random()%capacity);
				const auto suitable=[&](const RestBay& bay)
				{
					return bay.driver<0 && (bay.space.loadingLength>0)==freight;
				};
				for (int k=0;k<n && !suitable(stop.bays[idx]);++k) { idx=(idx+1)%n; }
				auto& b=stop.bays[idx];
				if (!suitable(b)) { continue; }
				int i=0;
				while (i<static_cast<int>(m_visitors.size()) && m_visitors[i].state!=PedestrianState::Inside) { ++i; }
				if (i==static_cast<int>(m_visitors.size())) { m_visitors << Pedestrian{}; }
				auto& p=m_visitors[i];
				p=Pedestrian{};
				p.id=kVisitorBase+i;
				p.mode=PedestrianTripMode::DriveAndWalk;
				p.space=b.space.key;
				p.parkedType=freight ? VehicleType::LargeTruck : VehicleType::PassengerCar;
				p.destination=edge;
				p.visit={edge,0.f,0.f,true};
				if (j>0)
				{
					p.parkedVehicle=vehicles.allocateParkedId();
					p.state=PedestrianState::Resting;
					p.readyAt=m_now+60+j*48+random()%25;
					p.position=b.footpath.back();
				}
				else
				{
					auto route=stop.incoming;
					if (m_firstRestUpdate) { route.erase(route.begin(),route.end()-3); }
					const auto& start=route.front();
					const float arc=m_firstRestUpdate ? Max(8.f,start.edgeLength*.38f) : 12.f;
					const BuildingAccessPoint origin{-1,start.edgeId,start.laneIndex,arc,{},BuildingType::Shop};
					const auto car=vehicles.boardPassenger(p.id,origin,b.space.road,graph,roads,-1,p.parkedType,route);
					if (!car) { stop.nextArrival=m_now+5; break; }
					p.parkedVehicle=*car;
					p.state=PedestrianState::RidingCar;
					DBG_LOG(U"[RestVisit] inbound edge={} car={} start={} bay={} truck={} t={:.1f}"_fmt(edge,*car,start.edgeId,p.space,freight,m_now));
				}
				b.driver=i;
			}
		}
		// 列が長いと、車室番号順の出庫では奥の車が取り残される。戻った順に出口を予約。
		int next=-1;
		bool moving=false;
		for (const auto& bay : stop.bays)
		{
			if (bay.driver<0) { continue; }
			const auto& driver=m_visitors[bay.driver];
			moving |= driver.state==PedestrianState::Parking || driver.state==PedestrianState::LeavingParking;
			if (driver.state==PedestrianState::WaitingCar && (next<0 || driver.waitingSince<m_visitors[next].waitingSince))
			{
				next=bay.driver;
			}
		}
		// 通路では約17km/h、車室前では約9km/h。残距離に応じて連続的に減速する。
		const auto advance=[&](double fromBay)
		{
			return m_stepDt*Min(4.8,Sqrt(2.6*2.6+2.*Max(0.,fromBay-9.)));
		};
		for (auto& b : stop.bays)
		{
			if (b.driver<0) { continue; }
			auto& p=m_visitors[b.driver];
			const auto& space=b.space;
			if (p.state==PedestrianState::Inside) { b.driver=-1; continue; }
			if (p.state==PedestrianState::RidingCar) { continue; }
			const auto report=[&](StringView state)
			{
				DBG_LOG(U"[RestVisit] {} edge={} car={} bay={} position={} t={:.1f}"_fmt(state,edge,p.parkedVehicle,p.space,p.position,m_now));
			};
			if (p.state==PedestrianState::Parking)
			{
				p.parkingDistance=Min(space.length,p.parkingDistance+advance(space.length-p.parkingDistance));
				if (p.parkingDistance<space.length) { continue; }
				p.position=b.footpath.front();
				p.step=1;
				p.state=PedestrianState::Walking;
				report(U"parked");
			}
			else if (p.state==PedestrianState::Walking)
			{
				double budget=p.speed*m_stepDt;
				while (budget>0)
				{
					const Vec3 delta=b.footpath[p.step]-p.position;
					const double length=delta.length();
					p.heading=static_cast<float>(Atan2(delta.x,delta.z));
					if (length>budget) { p.position+=delta*(budget/length); break; }
					p.position=b.footpath[p.step];
					budget-=length;
					if (!p.returning && p.step+1==b.footpath.size())
					{
						p.state=PedestrianState::Resting;
						p.readyAt=m_now+35+random()%75;
						report(U"shop");
						break;
					}
					if (p.returning && p.step==0)
					{
						p.waitingSince=m_now;
						p.state=PedestrianState::WaitingCar;
						report(U"returned");
						break;
					}
					if (p.returning) { --p.step; } else { ++p.step; }
				}
			}
			else if (p.state==PedestrianState::Resting && p.readyAt<=m_now)
			{
				p.state=PedestrianState::Walking;
				p.returning=true;
				p.position=b.footpath.back();
				p.step=b.footpath.size()-2;
				report(U"leavingShop");
			}
			else if (b.driver==next && !moving)
			{
				moving=true;
				p.state=PedestrianState::LeavingParking;
				p.parkingDistance=space.exitLength;
			}
			else if (p.state==PedestrianState::LeavingParking)
			{
				p.parkingDistance=Max(0.,p.parkingDistance-advance(space.exitLength-p.parkingDistance));
				if (p.parkingDistance>0.) { continue; }
				const auto& end=stop.outgoing.back();
				const BuildingAccessPoint destination{-1,end.edgeId,end.laneIndex,end.edgeLength-12,{},BuildingType::Shop};
				if (!vehicles.boardPassenger(-1,space.exit,destination,graph,roads,p.parkedVehicle,p.parkedType,stop.outgoing)) { continue; }
				p.position=space.exitPath.front();
				report(U"departed");
				p.state=PedestrianState::Inside;
				b.driver=-1;
			}
		}
		if (moving) { for (const auto& b : stop.bays) { vehicles.blockParking(b.space.key); } }
	}
	m_firstRestUpdate=false;
}
