#pragma once
#include "../world/World.hpp"
#include "../road/RoadNetwork.hpp"
#include "RoadNodeIndex.hpp"
#include "../road/RoadPlanDraft.hpp"
#include "StreetProfile.hpp"
#include "../debug/DebugLog.hpp"

/// @brief Generate occasional connected maintenance roads on broad lowland river levees.
namespace LeveeRoad
{
	/// @brief Quantized water node key for following reaches through tributary joins.
	inline uint64 nodeKey(Vec3 point)
	{
		const int x=static_cast<int>(Round(point.x*10)),z=static_cast<int>(Round(point.z*10));
		return (static_cast<uint64>(static_cast<uint32>(x))<<32)|static_cast<uint32>(z);
	}

	/// @brief 堤防の曲がりや支流で道路が水域を横切らないよう、両端を含めて計画水位と比べる。
	inline bool drySegment(const World& world, Vec3 a, Vec3 b, double distance)
	{
		const int steps = Max(1, static_cast<int>(Ceil(distance / GenerationSettings::get().crossings_waterSampleStep)));
		for (int i = 0; i <= steps; ++i)
		{
			const Vec3 point = a.lerp(b, static_cast<double>(i) / steps);
			const double ground=world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.z));
			if (ground<world.waterPlanningHeight(point.x,point.z)+.2) { return false; }
		}
		return true;
	}

	/// @brief 堤防道路と既存の交差点を結ぶ取付区間の長さ、勾配、水域を確認する。
	inline bool dryConnection(const World& world, Vec3 a, Vec3 b)
	{
		const double distance = a.xz().distanceFrom(b.xz());
		if (distance < 12 || distance > 210 || Abs(a.y - b.y) / distance > .08) { return false; }
		return drySegment(world, a, b, distance);
	}

	/// @brief 既存道との横断は許し、堤防の途中で路肩どうしが接する並走を避ける。
	inline bool clearOfParallelRoad(const RoadNetwork& network,const RoadPlanSnapIndex& existing,
		Vec3 a,Vec3 b,double run,double halfWidth)
	{
		const Vec2 direction=(b-a).xz()/run;
		const int steps=static_cast<int>(Ceil(run/6.0));
		for (int i=0;i<=steps;++i)
		{
			const Vec3 point=a.lerp(b,static_cast<double>(i)/steps);
			const auto hit=existing.find(network,point,24.,4.,false,[](const RoadEdge& edge)
			{
				return edge.hasRoadLanes() && !edge.tunnel;
			});
			if (!hit.edgeId) { continue; }
			const auto* road=network.getEdge(*hit.edgeId);
			const double clearance=halfWidth+road->totalWidth()*.5+3.;
			if (point.xz().distanceFromSq(hit.position.xz())>=Square(clearance)) { continue; }
			const auto curve=network.getBezier(road->id);
			if (curve && Abs(direction.dot(curve->tangent(hit.curveT).xz().normalized()))>Cos(35_deg)) { return false; }
		}
		return true;
	}

	/// @brief Add curves along the river rather than extending a short straight road.
	inline int generate(uint64 seed,const World& world,RoadNetwork& network)
	{
		const auto& reaches=world.rivers().reaches;
		HashTable<uint64,int> downstream;
		downstream.reserve(reaches.size());
		for (size_t index=0;index<reaches.size();++index)
		{
			downstream[nodeKey(reaches[index].start)]=static_cast<int>(index);
		}
		RoadPlanSnapIndex existing;
		existing.rebuild(network);
		RoadEdge profile;
		GeneratedStreet::apply(profile,GeneratedStreet::describe(GeneratedStreet::Role::Village));
		RoadNodeIndex access;
		for (const RoadNode& node:network.nodes())
		{
			if (node.id>=0 && !node.attachments.isEmpty()) { access.insert(node.position,node.id); }
		}
		Array<Vec2> used;
		int generated=0,connected=0,candidates=0,validPaths=0,startAccesses=0,bothAccesses=0;
		for (size_t candidate=0;candidate<reaches.size() && generated<4;candidate+=7)
		{
			const auto& first=reaches[candidate];
			const Vec2 center{first.start.x,first.start.z};
			if (first.halfWidth<46 || first.start.y>145 || first.start.y<1.5
				|| center.x<1400 || center.y<1400 || center.x>WORLD_SIZE-1400 || center.y>WORLD_SIZE-1400
				|| used.any([&](Vec2 site) { return site.distanceFrom(center)<2800; })) { continue; }
			const uint32 hash=static_cast<uint32>(candidate)*747796405u^static_cast<uint32>(seed);
			if (hash%4!=0) { continue; }
			++candidates;
			for (const int side:{-1,1})
			{
				Array<Vec3> points;
				int reachId=static_cast<int>(candidate);
				double length=0,lastPoint=0;
				for (int steps=0;steps<180 && length<620;++steps)
				{
					if (reachId<0 || reachId>=static_cast<int>(reaches.size())) { break; }
					const auto& reach=reaches[reachId];
					const Vec3 delta=reach.end-reach.start;
					const Vec2 flow{delta.x,delta.z};
					const double run=flow.length();
					if (run<.5 || !RiverNetwork::leveed(reach)) { break; }
					const Vec2 normal{flow.y/run,-flow.x/run};
					const Vec3 end=reach.end+Vec3{normal.x*side*(reach.endHalfWidth+RiverNetwork::kLeveeCenter),0,
						normal.y*side*(reach.endHalfWidth+RiverNetwork::kLeveeCenter)};
					if (points.isEmpty())
					{
						const Vec3 begin=reach.start+Vec3{normal.x*side*(reach.halfWidth+RiverNetwork::kLeveeCenter),0,
							normal.y*side*(reach.halfWidth+RiverNetwork::kLeveeCenter)};
						const double ground=world.sampleHeight(static_cast<float>(begin.x),static_cast<float>(begin.z));
						points << Vec3{begin.x,Max(ground,reach.start.y+RiverNetwork::leveeHeightAt(RiverNetwork::kLeveeCenter))+.15,begin.z};
					}
					length+=run;
					if (length-lastPoint>=88 || length>=560)
					{
						const double ground=world.sampleHeight(static_cast<float>(end.x),static_cast<float>(end.z));
						const double water=world.waterPlanningHeight(end.x,end.z);
						if (end.x<300 || end.z<300 || end.x>WORLD_SIZE-300 || end.z>WORLD_SIZE-300
							|| ground<water-.2 || ground>reach.end.y+20) { break; }
						const Vec3 roadPoint{end.x,Max(ground,reach.end.y+RiverNetwork::leveeHeightAt(RiverNetwork::kLeveeCenter))+.15,end.z};
						if (roadPoint.xz().distanceFrom(points.back().xz())<35
							|| roadPoint.xz().distanceFrom(points.back().xz())>175) { break; }
						points << roadPoint;
						lastPoint=length;
					}
					const auto next=downstream.find(nodeKey(reach.end));
					if (next==downstream.end() || next->second==reachId) { break; }
					reachId=next->second;
				}
				if (length<400 || points.size()<4) { continue; }
				++validPaths;
				const auto findAccess=[&](size_t endpoint,int exclude)
				{
					const Vec3 roadPoint=points[endpoint];
					const Vec2 along=(points[endpoint==0 ? 1 : endpoint-1]-roadPoint).xz().normalized();
					return access.findBest(roadPoint,network,210,[&](const RoadNode& node,float distanceSq)->Optional<double>
					{
						if (node.id==exclude || node.attachments.isEmpty()
							|| !dryConnection(world,node.position,roadPoint)) { return none; }
						// 取付道路が天端に折り返したり、既存道の上を引き返したりする接続は避ける。
						const Vec2 approach=(roadPoint-node.position).xz().normalized();
						if ((-approach).dot(along)>Cos(60_deg)) { return none; }
						for (const auto& arm : node.attachments)
						{
							const auto* edge=network.getEdge(arm.edgeId);
							if (!edge || edge->tunnel || edge->useElevation) { return none; }
							const Vec2 heading=((edge->nodeA==node.id ? edge->ctrlA : edge->ctrlB)-node.position).xz();
							if (heading.lengthSq()>1e-6 && approach.dot(heading.normalized())>Cos(40_deg)) { return none; }
						}
						return distanceSq;
					});
				};
				const auto start=findAccess(0,-1);
				if (!start) { continue; }
				++startAccesses;
				auto finish=findAccess(points.size()-1,*start);
				// 下流端で道へ戻れない場合は、手前の取り付け可能な地点まで短くする。行き止まりの堤防道路は作らない。
				for (size_t last=points.size()-1;!finish && last>=4;--last)
				{
					double prefix=0;
					for (size_t index=1;index<last;++index) { prefix+=points[index].xz().distanceFrom(points[index-1].xz()); }
					if (prefix<400) { break; }
					if ((finish=findAccess(last-1,*start))) { points.resize(last); }
				}
				if (!finish) { continue; }
				++bothAccesses;
				bool suitable = true;
				for (size_t index = 1; index < points.size(); ++index)
				{
					const Vec3 a = points[index - 1], b = points[index];
					const double run = a.xz().distanceFrom(b.xz());
					if (run < 30 || Abs(b.y - a.y) / run > .075 || !drySegment(world, a, b, run)
						|| !clearOfParallelRoad(network,existing,a,b,run,profile.totalWidth()*.5))
					{
						suitable = false;
						break;
					}
				}
				if (!suitable) { continue; }
				Array<int> nodes;
				nodes << *start;
				for (const Vec3 point:points) { nodes << network.addNode(point); }
				nodes << *finish;
				bool success=true;
				Array<int> addedEdges;
				for (size_t index=1;index<nodes.size();++index)
				{
					const Vec3 a=network.getNode(nodes[index-1])->position;
					const Vec3 b=network.getNode(nodes[index])->position;
					const auto id=network.addEdge(nodes[index-1],nodes[index],a.lerp(b,1.0/3),a.lerp(b,2.0/3),RoadType::LocalRoad,2);
					if (!id) { success=false;break; }
					addedEdges << *id;
					RoadEdge* edge=network.getEdge(*id);
					edge->designGrade=true;
					edge->leveeRoad=true;
					GeneratedStreet::apply(*edge,GeneratedStreet::describe(GeneratedStreet::Role::Village));
					edge->edgeState=EdgeState::Open;
				}
				if (!success)
				{
					for (const int id:addedEdges) { network.removeEdge(id); }
					for (size_t index=1;index+1<nodes.size();++index) { network.removeNode(nodes[index]); }
					continue;
				}
				DBG_LOG(U"[LeveeRoadRoute] start=({}, {}) end=({}, {}) river=({}, {}) length={:.0f}"_fmt(
					points.front().x,points.front().z,points.back().x,points.back().z,center.x,center.y,length));
				used << center;
				++generated;
				connected+=static_cast<int>(nodes.size())-1;
				break;
			}
		}
		DBG_LOG(U"[LeveeRoad] routes={} connectedSegments={} candidates={} paths={} starts={} both={}"_fmt(
			generated,connected,candidates,validPaths,startAccesses,bothAccesses));
		return generated;
	}
}
