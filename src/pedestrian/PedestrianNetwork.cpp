#include "PedestrianNetwork.hpp"
#include "../road/RoadMarkingGenerator.hpp"
#include "../railway/RailwaySite.hpp"
#include <queue>

namespace
{
constexpr double kSpatialCell = 200;
constexpr size_t kRouteCacheCapacity = 512;
Point spatialCell(Vec3 p)
{
	return {static_cast<int>(Floor(p.x / kSpatialCell)), static_cast<int>(Floor(p.z / kSpatialCell))};
}
bool parkingSite(BuildingType type)
{
	return type == BuildingType::ShoppingMall || type == BuildingType::Hospital || type == BuildingType::CityHall
		|| type == BuildingType::Parking || type == BuildingType::RoadsideConvenience ||
		   type == BuildingType::RoadsideFuelStation;
}
} // namespace
int PedestrianNetwork::addNode(Vec3 point)
{
	const int id = static_cast<int>(m_nodes.size());
	m_nodes << Node{point};
	m_spatial[spatialCell(point)] << id;
	return id;
}
void PedestrianNetwork::addLink(Link link)
{
	if (link.a == link.b)
	{
		return;
	}
	if (link.roadShape < 0)
	{
		link.length = static_cast<float>(m_nodes[link.a].position.distanceFrom(m_nodes[link.b].position));
	}
	link.length = Max(.01f, link.length);
	const int id = static_cast<int>(m_links.size());
	m_links << link;
	m_nodes[link.a].links << id;
	m_nodes[link.b].links << id;
}
Vec3 PedestrianNetwork::onShape(int shape, int side, float arc) const
{
	const auto& data = m_shapes[shape];
	const float t = data.curve.tFromArcLength(arc);
	const double fraction = arc / Max(.01f, data.curve.totalLength);
	return data.curve.evaluate(t) +
		   tangentToRight(data.curve.tangent(t)) * Math::Lerp(data.offsets[side].x, data.offsets[side].y, fraction) +
		   Vec3{0, data.heights[side], 0};
}
Vec3 PedestrianNetwork::position(int step, float distance) const
{
	const auto& link = m_links[Abs(step) - 1];
	const double t = Clamp(static_cast<double>(distance) / link.length, 0.0, 1.0);
	const double forward = step > 0 ? t : 1 - t;
	if (link.roadShape >= 0)
	{
		return onShape(link.roadShape, link.side, static_cast<float>(Math::Lerp(link.arcA, link.arcB, forward)));
	}
	return m_nodes[link.a].position.lerp(m_nodes[link.b].position, forward);
}
Optional<int> PedestrianNetwork::nearestNode(Vec3 point, double maximum) const
{
	Optional<int> best;
	double distance = maximum * maximum;
	const Point cell = spatialCell(point);
	const int radius = static_cast<int>(Ceil(maximum / kSpatialCell));
	for (int z = -radius; z <= radius; ++z)
	{
		for (int x = -radius; x <= radius; ++x)
		{
			const auto found = m_spatial.find(cell + Point{x, z});
			if (found == m_spatial.end())
			{
				continue;
			}
			for (const int id : found->second)
			{
				const double candidate = m_nodes[id].position.distanceFromSq(point);
				if (candidate < distance)
				{
					distance = candidate;
					best = id;
				}
			}
		}
	}
	return best;
}
Optional<size_t> PedestrianNetwork::siteIndex(int64 key) const
{
	const auto found = m_siteIndices.find(key);
	return found == m_siteIndices.end() ? none : Optional<size_t>{found->second};
}
Optional<size_t> PedestrianNetwork::stationIndex(int id) const
{
	const auto found = m_stationIndices.find(id);
	return found == m_stationIndices.end() ? none : Optional<size_t>{found->second};
}
void PedestrianNetwork::rebuild(
	const World& world, const RoadNetwork& roads, const BuildingAccessIndex& access, const TrainNetwork& trains)
{
	++m_revision;
	m_nodes.clear();
	m_links.clear();
	m_shapes.clear();
	m_sites.clear();
	m_stations.clear();
	m_spaces.clear();
	// 敷地の出入口と同じ道路位置で歩道を分割する。反対側の歩道に直接飛び移らない。
	HashTable<int,Array<const StationYard*>> gates;
	HashTable<const StationYard*,std::array<int,2>> yardWalks;
	for (const auto& node : trains.nodes())
	{
		if (!node.concourse) { continue; }
		for (const auto& yard : node.concourse->yards)
		{
			if (yard.edgeId<0) { continue; }
			gates[yard.edgeId] << &yard;
			yardWalks[&yard]={-1,-1};
		}
	}
	m_siteIndices.clear();
	m_stationIndices.clear();
	m_spatial.clear();
	m_cache.clear();
	m_cacheKeys.clear();
	m_cacheCursor = 0;
	struct Port
	{
		int walkNode, edge;
		double angle;
	};
	HashTable<int, Array<Port>> junctions;
	HashSet<int64> crosswalkEnds;
	for (const auto& edge : roads.edges())
	{
		if (edge.id < 0 || !edge.isRoadbedBuilt() ||
			(edge.edgeState != EdgeState::Open && edge.edgeState != EdgeState::Existing) ||
			edge.roadType == RoadType::Expressway || edge.roadType == RoadType::Highway)
		{
			continue;
		}
		const auto curve = roads.getBezier(edge.id);
		if (!curve || curve->totalLength < 3)
		{
			continue;
		}
		Shape shape;
		shape.curve = *curve;
		std::array<bool, 2> available{};
		for (int side = 0; side < 2; ++side)
		{
			const double sign = side == 0 ? -1.0 : 1.0;
			for (const auto& part : edge.parts)
			{
				if (part.build != BuildState::Built || part.type != RoadPartType::Sidewalk || part.width() < .7f ||
					part.offsetL() * sign < 0)
				{
					continue;
				}
				shape.offsets[side] = {(part.offsetA_L + part.offsetA_R) * .5, (part.offsetB_L + part.offsetB_R) * .5};
				shape.heights[side] = .18;
				available[side] = true;
				break;
			}
			// 歩道のない生活道路は路肩を歩く。広い幹線・高速道路へ無理に徒歩経路を作らない。
			if (!available[side] && edge.hasRoadLanes() && edge.roadType == RoadType::LocalRoad)
			{
				double outerA = 0, outerB = 0;
				for (const auto& part : edge.parts)
				{
					if (part.type == RoadPartType::Roadbed || part.type == RoadPartType::Shoulder)
					{
						outerA = Max(outerA, sign * (side == 0 ? part.offsetA_L : part.offsetA_R));
						outerB = Max(outerB, sign * (side == 0 ? part.offsetB_L : part.offsetB_R));
					}
				}
				shape.offsets[side] = {sign * Max(.7, outerA - .35), sign * Max(.7, outerB - .35)};
				shape.heights[side] = .03;
				available[side] = true;
			}
		}
		if (!available[0] && !available[1])
		{
			continue;
		}
		const int shapeId = static_cast<int>(m_shapes.size());
		m_shapes << std::move(shape);
		const float start = Min(Max(1.5f, edge.cutoffA), edge.length * .2f),
					end = Max(start + .1f, edge.length - Min(Max(1.5f, edge.cutoffB), edge.length * .2f));
		// 横断歩道がある端は、両側の歩道をその位置でつなぎ、標示の上を渡らせる。
		std::array<Optional<float>, 2> crosswalkArcs;
		std::array<std::array<int, 2>, 2> crosswalkNodes{{{-1, -1}, {-1, -1}}};
		if (available[0] && available[1])
		{
			for (int endIndex = 0; endIndex < 2; ++endIndex)
			{
				const auto crosswalk =
					RoadMarkingGenerator::approachAt(roads, edge, endIndex == 0 ? edge.nodeA : edge.nodeB).crosswalk;
				if (crosswalk && crosswalk->arcOffset > start && crosswalk->arcOffset < end)
				{
					crosswalkArcs[endIndex] = crosswalk->arcOffset;
				}
			}
		}
		for (int side = 0; side < 2; ++side)
		{
			if (!available[side])
			{
				continue;
			}
			struct Stop
			{
				float arc;
				Optional<BuildingAccessPoint> access;
				int crosswalk = -1;
				const StationYard* yard=nullptr;
			};
			Array<Stop> stops{{start, none}, {end, none}};
			for (int endIndex = 0; endIndex < 2; ++endIndex)
			{
				if (crosswalkArcs[endIndex])
				{
					stops << Stop{*crosswalkArcs[endIndex], none, endIndex};
				}
			}
			// 長い無接道区間も、駅の出入口を近い歩道へ接続できる間隔に区切る。
			constexpr float kAccessInterval = 60;
			for (float arc = start + kAccessInterval; arc < end; arc += kAccessInterval)
			{
				stops << Stop{arc, none};
			}
			for (const auto& point : access.onEdge(edge.id))
			{
				const int laneSide = edge.lanes[point.lane].centerAt(point.arc / edge.length) < 0 ? 0 : 1;
				if (side != (available[laneSide] ? laneSide : 1 - laneSide))
				{
					continue;
				}
				stops << Stop{Clamp(point.arc, start, end), point};
			}
			if (const auto found=gates.find(edge.id);found!=gates.end())
			{
				for (const auto* yard : found->second) { stops << Stop{Clamp(yard->arc,start,end),none,-1,yard}; }
			}
			stops.sort_by([](const Stop& a, const Stop& b) { return a.arc < b.arc; });
			int previous = -1, first = -1;
			float previousArc = start;
			for (const auto& stop : stops)
			{
				const Vec3 position = onShape(shapeId, side, stop.arc);
				const int node = previous >= 0 && Abs(stop.arc - previousArc) < .01 ? previous : addNode(position);
				if (first < 0)
				{
					first = node;
				}
				if (previous >= 0 && node != previous)
				{
					addLink({previous, node, shapeId, -1, -1, previousArc, stop.arc, stop.arc - previousArc, side});
				}
				if (stop.yard) { yardWalks[stop.yard][side]=node; }
				if (stop.access)
				{
					const auto& point = *stop.access;
					const int chunkIndex = static_cast<int>(point.buildingKey / (ZONE_CELLS * ZONE_CELLS));
					const int cell = static_cast<int>(point.buildingKey % (ZONE_CELLS * ZONE_CELLS));
					const auto* chunk = world.getChunk({chunkIndex % WORLD_CHUNKS, chunkIndex / WORLD_CHUNKS});
					if (chunk)
					{
						const auto& building = chunk->buildingGrid[Point{cell % ZONE_CELLS, cell / ZONE_CELLS}];
						constexpr double kCell = static_cast<double>(CHUNK_SIZE) / ZONE_CELLS;
						Vec3 center{chunk->coord.x * CHUNK_SIZE + (cell % ZONE_CELLS + .5) * kCell + building.offsetX,
							position.y,
							chunk->coord.y * CHUNK_SIZE + (cell / ZONE_CELLS + .5) * kCell + building.offsetZ};
						const Vec3 toward = position - center;
						const double distance = toward.length();
						const Vec3 entrance =
							distance > .1
								? center +
									  toward * (Min(distance, buildingFootprintXZ(point.type) * .5 + .2) / distance)
								: center;
						const int siteNode = addNode(entrance);
						addLink({node, siteNode});
						m_siteIndices[point.buildingKey] = m_sites.size();
						m_sites << PedestrianSite{
							point.buildingKey, siteNode, entrance, point, parkingSite(point.type)};
					}
				}
				if (stop.crosswalk >= 0)
				{
					crosswalkNodes[stop.crosswalk][side] = node;
				}
				previous = node;
				previousArc = stop.arc;
			}
			for (const auto endpoint :
				std::array<std::pair<int, int>, 2>{{{edge.nodeA, first}, {edge.nodeB, previous}}})
			{
				const Vec3 direction = m_nodes[endpoint.second].position - roads.getNode(endpoint.first)->position;
				junctions[endpoint.first] << Port{endpoint.second, edge.id, Math::Atan2(direction.z, direction.x)};
			}
		}
		for (int endIndex = 0; endIndex < 2; ++endIndex)
		{
			if (crosswalkArcs[endIndex])
			{
				addLink({crosswalkNodes[endIndex][0], crosswalkNodes[endIndex][1], -1,
					endIndex == 0 ? edge.nodeA : edge.nodeB, edge.id});
				crosswalkEnds.insert(static_cast<int64>(edge.id) * 2 + endIndex);
			}
		}
	}
	for (auto& [node, ports] : junctions)
	{
		ports.sort_by([](const Port& a, const Port& b) { return a.angle < b.angle; });
		for (size_t i = 0; i < ports.size(); ++i)
		{
			if (ports.size() < 2 || (ports.size() == 2 && i == 1))
			{
				break;
			}
			const auto& a = ports[i];
			const auto& b = ports[(i + 1) % ports.size()];
			const bool crossing = a.edge == b.edge && roads.getEdge(a.edge)->hasRoadLanes();
			if (crossing && crosswalkEnds.contains(static_cast<int64>(a.edge) * 2 + (roads.getEdge(a.edge)->nodeA == node ? 0 : 1)))
			{
				continue;
			}
			addLink({a.walkNode, b.walkNode, -1, crossing ? node : -1, crossing ? a.edge : -1});
		}
	}
	for (const auto& station : trains.nodes())
	{
		if (!station.isPassengerStation() || station.edgeIds.isEmpty())
		{
			continue;
		}
		const auto frame = RailwaySite::stationFrame(trains, station.id);
		if (!frame)
		{
			continue;
		}
		const Vec3 platform = frame->point(-5.8, 1.08, 8);
		Vec3 entrance = station.entrance.value_or(frame->point(-12, 0, 8));
		entrance.y = world.sampleHeight(static_cast<float>(entrance.x), static_cast<float>(entrance.z)) + .03;
		const auto street = nearestNode(station.forecourt ? station.forecourt->streetAccess : entrance, 350);
		if (!street)
		{
			continue;
		}
		const int doorway = addNode(entrance), wait = addNode(platform);
		if (station.forecourt)
		{
			const auto& forecourt = *station.forecourt;
			const RailwaySite::Frame surface{forecourt.origin,frame->along,frame->right};
			Vec3 center = surface.point(4 - forecourt.size.x * .5,0,forecourt.size.y * .5);
			center.y = world.sampleHeight(static_cast<float>(center.x),static_cast<float>(center.z)) + .03;
			const int plaza = addNode(center), accessNode = addNode(forecourt.streetAccess + Vec3{0,.03,0});
			addLink({*street,accessNode}); addLink({accessNode,plaza}); addLink({plaza,doorway});
		}
		else { addLink({*street, doorway}); }
		addLink({doorway, wait});
		m_stationIndices[station.id] = m_stations.size();
		m_stations << PedestrianStation{station.id, wait, platform};
		// 車路は道路端から横断通路を経由し、車室の手前で曲がる。歩行者は車室脇から歩道へ戻る。
		if (!station.concourse) { continue; }
		const auto ground=[&](Vec2 local)
		{
			Vec3 p=frame->point(local.x,0,local.y);
			p.y=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z))+.12;
			return p;
		};
		const auto piers=RailwaySite::stationPiers(trains,*frame);
		int lot=0;
		for (const auto& yard : station.concourse->yards)
		{
			++lot;
			if (yard.edgeId<0) { continue; }
			const auto* edge=roads.getEdge(yard.edgeId);
			const auto walk=yardWalks.find(&yard);
			if (!edge || walk==yardWalks.end() || edge->useElevation || edge->tunnel) { continue; }
			const auto curve=roads.getBezier(edge->id);
			if (!curve || yard.arc>curve->totalLength) { continue; }
			const Vec3 center=curve->positionAt(yard.arc),right=tangentToRight(curve->tangentAt(yard.arc));
			const Vec3 curb=ground(yard.curb);
			if (center.xz().distanceFrom(curb.xz())>edge->totalWidth()*.5+3) { continue; }
			const double lateral=(curb-center).dot(right);
			const int sidewalk=walk->second[lateral<0 ? 0 : 1];
			if (sidewalk<0) { continue; }
			int lane=-1;
			double closest=Math::Inf;
			Vec3 approach{};
			for (int i=0;i<static_cast<int>(edge->lanes.size());++i)
			{
				const auto& candidate=edge->lanes[i];
				if (!isPassable(*edge,i) || candidate.type==LaneType::ParkingBay || candidate.type==LaneType::KeepOut
					|| candidate.type==LaneType::TrafficIsland || candidate.type==LaneType::EmergencyStop) { continue; }
				const double offset=candidate.centerAt(yard.arc/curve->totalLength);
				if (Abs(lateral-offset)>=closest) { continue; }
				closest=Abs(lateral-offset); lane=i; approach=center+right*offset;
			}
			if (lane<0) { continue; }
			approach.y=world.sampleHeight(static_cast<float>(approach.x),static_cast<float>(approach.z))+.12;
			const int gate=addNode(ground(yard.gate));
			addLink({gate,sidewalk});
			int bay=0;
			for (const Vec2 spot : yard.spaces(piers))
			{
				StationSpace space;
				space.key=(static_cast<int64>(station.id+1)<<32)+(lot<<16)+bay++;
				space.station=station.id;
				space.road={space.key,edge->id,lane,yard.arc,approach.xz(),BuildingType::Parking};
				const double aisle=yard.aisle(spot.x);
				// 出入口が同じ縦車路上にある区画は、横断車路まで行って折り返さない。
				const bool straight=Abs(yard.gate.x-aisle)<.1;
				const Vec2 turn{aisle,spot.y},cross{aisle,straight ? yard.gate.y : yard.crossLane(piers)};
				const double side=spot.x<aisle ? -1. : 1.;
				Array<Vec3> controls{approach};
				for (Vec2 point : {yard.gate,Vec2{yard.gate.x,cross.y},cross,turn,spot})
				{
					if (controls.back().distanceFrom(ground(point))>.05) { controls << ground(point); }
				}
				// 車路の直角部分は二次ベジェで回り込む。距離積算により速度は曲線の刻み数に依存しない。
				space.path << approach;
				for (size_t k=1;k+1<controls.size();++k)
				{
					const Vec3 p=controls[k],before=controls[k-1]-p,after=controls[k+1]-p;
					const double radius=Min({3.5,before.length()*.48,after.length()*.48});
					const Vec3 a=p+before.normalized()*radius,b=p+after.normalized()*radius;
					for (int sample=0;sample<=5;++sample)
					{
						const double t=sample/5.;
						space.path << a.lerp(p,t).lerp(p.lerp(b,t),t);
					}
				}
				space.path << ground(spot);
				for (size_t j=1;j<space.path.size();++j) { space.length+=space.path[j].distanceFrom(space.path[j-1]); }
				const double walkX=aisle+side*2.25;
				const double walkZ=spot.y+(cross.y<spot.y ? -1.12 : 1.12);
				space.node=addNode(ground({spot.x,walkZ}));
				const int beside=addNode(ground({walkX,walkZ})),junction=addNode(ground({walkX,cross.y}));
				addLink({space.node,beside}); addLink({beside,junction});
				// 入口の対岸からは駐車車両を横切らず、車路脇をコの字にたどる。
				if (Abs(yard.gate.x-walkX)>3. && Abs(yard.gate.y-cross.y)>1.)
				{
					const int corner=addNode(ground({yard.gate.x,cross.y}));
					addLink({junction,corner}); addLink({corner,gate});
				}
				else { addLink({junction,gate}); }
				m_spaces.emplace(space.key,std::move(space));
			}
		}
	}
	components();
	m_costs.resize(m_nodes.size());
	m_parents.resize(m_nodes.size());
	m_marks.assign(m_nodes.size(), 0);
	m_search = 0;
}
void PedestrianNetwork::components()
{
	int component = 0;
	Array<int> pending;
	for (int root = 0; root < static_cast<int>(m_nodes.size()); ++root)
	{
		if (m_nodes[root].component >= 0)
		{
			continue;
		}
		pending.clear();
		pending << root;
		m_nodes[root].component = component;
		for (size_t i = 0; i < pending.size(); ++i)
		{
			for (const int id : m_nodes[pending[i]].links)
			{
				const auto& edge = m_links[id];
				const int next = edge.a == pending[i] ? edge.b : edge.a;
				if (m_nodes[next].component < 0)
				{
					m_nodes[next].component = component;
					pending << next;
				}
			}
		}
		++component;
	}
}
Optional<PedestrianNetwork::Route> PedestrianNetwork::route(int from, int to, int expansionLimit)
{
	m_lastExpansions = 0;
	if (!InRange(from, 0, static_cast<int>(m_nodes.size()) - 1) ||
		!InRange(to, 0, static_cast<int>(m_nodes.size()) - 1) || m_nodes[from].component != m_nodes[to].component)
	{
		return none;
	}
	const uint64 key = (static_cast<uint64>(from) << 32) | static_cast<uint32>(to);
	if (const auto found = m_cache.find(key); found != m_cache.end())
	{
		return found->second;
	}
	if (++m_search == 0)
	{
		m_marks.fill(0);
		++m_search;
	}
	std::priority_queue<std::pair<double, int>, std::vector<std::pair<double, int>>, std::greater<>> pending;
	m_marks[from] = m_search;
	m_costs[from] = 0;
	pending.emplace(0, from);
	bool reached = false;
	while (!pending.empty() && m_lastExpansions < expansionLimit)
	{
		const auto [estimate, node] = pending.top();
		pending.pop();
		if (estimate > m_costs[node] + m_nodes[node].position.distanceFrom(m_nodes[to].position) + .01)
		{
			continue;
		}
		if (node == to)
		{
			reached = true;
			break;
		}
		++m_lastExpansions;
		for (const int id : m_nodes[node].links)
		{
			const auto& link = m_links[id];
			const int next = link.a == node ? link.b : link.a;
			const double cost = m_costs[node] + link.length + (link.crossingNode >= 0 ? 4 : 0);
			if (m_marks[next] != m_search || cost < m_costs[next])
			{
				m_marks[next] = m_search;
				m_costs[next] = cost;
				m_parents[next] = link.a == node ? id + 1 : -id - 1;
				pending.emplace(cost + m_nodes[next].position.distanceFrom(m_nodes[to].position), next);
			}
		}
	}
	if (!reached)
	{
		return none;
	}
	Route result;
	for (int node = to; node != from;)
	{
		const int step = m_parents[node];
		const auto& link = m_links[Abs(step) - 1];
		result.steps << step;
		result.length += link.length;
		node = step > 0 ? link.a : link.b;
	}
	result.steps.reverse();
	if (m_cacheKeys.size() < kRouteCacheCapacity)
	{
		m_cacheKeys << key;
	}
	else
	{
		m_cache.erase(m_cacheKeys[m_cacheCursor]);
		m_cacheKeys[m_cacheCursor] = key;
		m_cacheCursor = (m_cacheCursor + 1) % kRouteCacheCapacity;
	}
	m_cache[key] = result;
	return result;
}
