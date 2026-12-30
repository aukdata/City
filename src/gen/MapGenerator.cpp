#include "GenerationSettings.hpp"
#include "MapGenerator.hpp"
#include "RoadNodeIndex.hpp"
#include "SettlementPlacement.hpp"
#include "RoadAlignment.hpp"
#include "RoadConstructionCost.hpp"
#include "RoadDesignLimits.hpp"
#include "RailwayAlignment.hpp"
#include "StreetProfile.hpp"
#include "../debug/DebugLog.hpp"
#include "PlaceNameGenerator.hpp"
#include "DistrictRoads.hpp"
#include "LeveeRoad.hpp"
#include "../sim/ParallelJobs.hpp"
#include <map>
#include <random>
#include <queue>
#include <limits>

// ─────────────────────────────────────────────────────────────────────────────
// initWorld()
// ─────────────────────────────────────────────────────────────────────────────

MapGenerator::InitResult MapGenerator::initWorld(
	uint64 seed, World& world)
{
	// ワールド生成パラメータと地名供給源だけを先に初期化し、後段フェーズの前提をそろえる。
	world.setGenerationParams(seed,
		WORLD_SIZE,
		WORLD_SIZE);

	PlaceNameGenerator placeGen;
	placeGen.load(U"assets/placenames/placenames.toml");

	InitResult result;
	result.placeNames = placeGen.generate(4096, seed);
	return result;
}

// ─────────────────────────────────────────────────────────────────────────────
// 空間ハッシュ（道路ノード最近傍検索用）
// ─────────────────────────────────────────────────────────────────────────────

namespace
{
	/// @brief 集落の接続先は道路に接続済みのノードから、進入方向も含めた費用で選ぶ。
	Optional<int> findRoadAccess(const RoadNodeIndex& index, Vec3 position, const RoadNetwork& network,
		float radius, int excludeId = -1, const Optional<Vec2>& preferredDirection = none)
	{
		const Vec2 origin{static_cast<float>(position.x), static_cast<float>(position.z)};
		return index.findBest(position, network, radius, [&](const RoadNode& node, float) -> Optional<double>
		{
			if (node.id == excludeId || node.attachments.isEmpty()) { return none; }
			return SettlementPlacement::roadAccessCost(origin, {node.position.x, node.position.z}, preferredDirection);
		});
	}

	/// @brief 指定ノードの前後ノードから接線方向を返す
	Vec2 roadNodeTangent(int nodeId, const RoadNetwork& net)
	{
		const RoadNode* node = net.getNode(nodeId);
		if (!node || node->attachments.isEmpty()) return Vec2{ 1, 0 };

		// 最初の接続エッジの方向を返す
		const RoadEdge* edge = net.getEdge(node->attachments[0].edgeId);
		if (!edge) return Vec2{ 1, 0 };

		const RoadNode* other = net.getNode(
			(edge->nodeA == nodeId) ? edge->nodeB : edge->nodeA);
		if (!other) return Vec2{ 1, 0 };

		Vec2 dir{
			static_cast<float>(other->position.x - node->position.x),
			static_cast<float>(other->position.z - node->position.z)
		};
		const float len = static_cast<float>(dir.length());
		return (len > 0.01f) ? Vec2{ dir.x / len, dir.y / len } : Vec2{ 1, 0 };
	}
}

// ─────────────────────────────────────────────────────────────────────────────
// MST サブセット（Prim's O(n^2)）
// ─────────────────────────────────────────────────────────────────────────────

Array<std::pair<int,int>> MapGenerator::computeMSTSubset(
	const Array<Settlement>& settlements, const Array<int>& indices)
{
	// 地区集合の骨格接続だけを得るため、完全グラフを明示せず Prim 法で最小木を組む。
	const int n = static_cast<int>(indices.size());
	if (n <= 1) return {};

	Array<float> minCost(n, 1e30f);
	Array<int>   minEdge(n, -1);
	Array<bool>  inTree(n, false);
	Array<std::pair<int,int>> mst;

	minCost[0] = 0.0f;

	for (int iter = 0; iter < n; ++iter)
	{
		int u = -1;
		float best = 1e30f;
		for (int i = 0; i < n; ++i)
		{
			if (!inTree[i] && minCost[i] < best)
			{
				best = minCost[i];
				u = i;
			}
		}
		if (u < 0) break;

		inTree[u] = true;
		if (minEdge[u] >= 0)
			mst << std::make_pair(minEdge[u], u);

		for (int v = 0; v < n; ++v)
		{
			if (inTree[v]) continue;
			const float d = static_cast<float>(
				settlements[indices[u]].center.distanceFrom(
					settlements[indices[v]].center));
			if (d < minCost[v])
			{
				minCost[v] = d;
				minEdge[v] = u;
			}
		}
	}

	return mst;
}

// ─────────────────────────────────────────────────────────────────────────────
// 都市間の通過国道
// ─────────────────────────────────────────────────────────────────────────────

namespace
{
	/// @brief 実際に両都市へ届いた幹線。都市番号は中心都市の配列内の位置。
	struct CityLink
	{
		int from, to;
		Array<int> edges;
	};

	/// @brief 建設できた最小木の各経路を比較。主要都市を多く通り、端から端へ進み続ける軸を選ぶ。
	Array<int> throughCities(const Array<CityLink>& links, const Array<Vec2>& centers)
	{
		constexpr double kCityWeight = 12000, kTurnWeight = 10000, kMaxDetour = 1.5;
		Array<Array<int>> neighbors(centers.size());
		for (const auto& link : links)
		{
			neighbors[link.from] << link.to;
			neighbors[link.to] << link.from;
		}
		Array<int> best{ 0 };
		double bestScore = 0;
		for (int start = 0; start < static_cast<int>(centers.size()); ++start)
		{
			Array<Array<int>> pending{ Array<int>{ start } };
			while (!pending.isEmpty())
			{
				auto path = std::move(pending.back());
				pending.pop_back();
				for (const int next : neighbors[path.back()])
				{
					if (path.size() > 1 && next == path[path.size() - 2]) { continue; }
					pending << path;
					pending.back() << next;
				}
				if (path.back() <= start) { continue; }

				const Vec2 span = centers[path.back()] - centers[start];
				double length = 0, turns = 0;
				Vec2 previous{ 0, 0 };
				bool forward = true;
				for (size_t i = 1; i < path.size(); ++i)
				{
					const Vec2 leg = centers[path[i]] - centers[path[i - 1]];
					if (leg.dot(span) <= 0 || leg.dot(previous) < 0) { forward = false; break; }
					length += leg.length();
					if (i > 1) { turns += 1 - previous.dot(leg.normalized()); }
					previous = leg.normalized();
				}
				if (!forward || length > span.length() * kMaxDetour) { continue; }
				// 配置順の先頭は平野の最大都市。距離が同程度ならこの都市を経由する。
				const double score = span.length() + kCityWeight * (path.size() + path.contains(0)) - kTurnWeight * turns;
				if (score > bestScore) { bestScore = score; best = path; }
			}
		}
		return best;
	}

	/// @brief 町からの進行方向と、海・尾根の横断を考慮した地図端の行き先。
	struct BorderExit
	{
		int side;
		Vec3 point;
		double cost;
	};

	Array<BorderExit> borderExits(const World& world, Vec3 city, Vec2 forward, const Optional<int>& excluded)
	{
		constexpr double kStep = 512, kMinRun = 300, kDirectionCost = 22000;
		constexpr double kWaterCost = 4, kSlopeCost = 3, kCornerMargin = 200;
		constexpr int kSamples = 32;
		const auto& settings = GenerationSettings::get();
		const double inset = settings.network_borderInset;
		const double grade = RoadDesignLimits::forType(RoadType::Arterial).maximumGrade;
		const auto height = [&](Vec2 p) { return world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.y)); };
		Array<BorderExit> exits;
		for (int side = 0; side < 4; ++side)
		{
			if (excluded && *excluded == side) { continue; }
			const bool xSide = side < 2;
			const double boundary = side % 2 == 0 ? inset : WORLD_SIZE - inset;
			const double perpendicular = boundary - (xSide ? city.x : city.z);
			const double along = xSide ? city.z : city.x;
			const double normal = xSide ? forward.x : forward.y;
			const auto consider = [&](double coordinate)
			{
				if (coordinate < kCornerMargin || coordinate > WORLD_SIZE - kCornerMargin) { return; }
				const Vec2 point = xSide ? Vec2{ boundary, coordinate } : Vec2{ coordinate, boundary };
				const Vec2 delta = point - city.xz();
				const double run = delta.length();
				if (run < kMinRun) { return; }
				const double alignment = forward.isZero() ? Abs(perpendicular) / run : forward.dot(delta / run);
				if (alignment < 0) { return; }
				const double level = height(point);
				if (level <= world.waterPlanningHeight(point.x, point.y) + settings.crossings_waterBankMargin
					|| Abs(level - city.y) > grade * run) { return; }
				double cost = run + kDirectionCost * (1 - alignment);
				double previous = city.y;
				for (int i = 1; i <= kSamples; ++i)
				{
					const Vec2 p = city.xz() + delta * (static_cast<double>(i) / kSamples);
					const double ground = height(p);
					if (ground <= world.waterPlanningHeight(p.x, p.y)) { cost += kWaterCost * run / kSamples; }
					cost += kSlopeCost * Abs(ground - previous) / grade;
					previous = ground;
				}
				exits << BorderExit{ side, { point.x, level, point.y }, cost };
			};
			consider(along);
			if (normal * perpendicular > 0) { consider(along + perpendicular * (xSide ? forward.y : forward.x) / normal); }
			for (double at = kStep; at < WORLD_SIZE; at += kStep) { consider(at); }
		}
		exits.stable_sort_by([](const BorderExit& a, const BorderExit& b) { return a.cost < b.cost; });
		return exits;
	}

	/// @brief 通過国道に1〜99号、支線に101〜400号を割り当てる。既存の国道番号は予約済み。
	void designateNationalRoad(RoadNetwork& roads, Array<int> edges, uint64 seed, bool through)
	{
		if (edges.isEmpty()) { return; }
		const int first = through ? 1 : 101, count = through ? 99 : 300;
		const int offset = static_cast<int>(UrbanMorphology::mix(seed) % count);
		for (int i = 0; i < count; ++i)
		{
			const int number = first + (offset + i) % count;
			if (roads.routes().any([&](const RoadRoute& route)
				{ return route.id >= 0 && route.kind == RoadRouteKind::NationalRoute && route.number == number; })) { continue; }
			roads.addRoute(RoadRouteKind::NationalRoute, U"国道{}号"_fmt(number), std::move(edges), number);
			return;
		}
	}
}

// ─────────────────────────────────────────────────────────────────────────────
// A* 道路セグメント生成ヘルパー
// ─────────────────────────────────────────────────────────────────────────────

namespace
{
	// グローバル占有セルのキー（ワールド座標を粗いグリッドに量子化）
	/// @brief 旧道を曲げたときに許す建設費の増加。
	constexpr double kMeanderCostLimit = 1.25;
	const float kOccupyCellSize = GenerationSettings::get().network_occupiedCell;
	int64 occupyKey(float wx, float wz)
	{
		const int gx = static_cast<int>(Math::Floor(wx / kOccupyCellSize));
		const int gz = static_cast<int>(Math::Floor(wz / kOccupyCellSize));
		return (static_cast<int64>(gx) << 32) | static_cast<uint32>(gz);
	}

	/// @brief 地形線形の探索結果。結果は端点と道路種別だけで決まるので、次に要りそうな区間を先に並列で解いておく。
	/// @details 予想が外れて使われない結果があっても、できあがる道路網は変わらない。
	class RouteSearches
	{
	public:
		struct Request { Vec3 start, goal; RoadType type; };

		/// @brief まだ解いていない区間をまとめて解く。
		void prepare(const World& world, const Array<Request>& requests)
		{
			Array<std::pair<Request, Optional<RoadAlignment::Result>*>> jobs;
			for (const auto& request : requests)
			{
				const auto [item, inserted] = m_results.try_emplace(keyOf(request));
				if (inserted) { jobs.emplace_back(request, &item->second); }
			}
			ParallelJobs::run(static_cast<int>(jobs.size()), [&](int index) { *jobs[index].second = search(world, jobs[index].first); });
		}

		const Optional<RoadAlignment::Result>& find(const World& world, const Request& request)
		{
			prepare(world, { request });
			return m_results.at(keyOf(request));
		}

	private:
		using Key = std::array<double, 7>;
		static Key keyOf(const Request& request)
		{
			return { request.start.x, request.start.y, request.start.z, request.goal.x, request.goal.y, request.goal.z, static_cast<double>(request.type) };
		}
		static Optional<RoadAlignment::Result> search(const World& world, const Request& request)
		{
			return RoadAlignment::find(world, request.start, request.goal, request.type, GenerationSettings::get().routing_generatedExpansionLimit,
				TransportMode::Road, GenerationSettings::get().roads_maximumGeneratedViaductHeight);
		}

		std::map<Key, Optional<RoadAlignment::Result>> m_results;
	};
	/// 地形が変わると使えないので、広域道路の生成ごとに作り直す。
	thread_local Optional<RouteSearches> routeSearches;

	/// @brief 中継点で折れた道を、前後の道の向きに接する曲線へ置き換える。
	/// @details 中継点ごとに別々に線形を探すので、つなぎ目では向きがそろわない。前後を少しずつ長く切り取り、成立する最短の曲線を採る。
	/// @return 置き換えた、または元から滑らかなら true
	bool smoothRouteJoint(const World& world, RoadNetwork& network, int joint, Array<int>& edges)
	{
		constexpr double kSmoothTurn = 6;           // これ以下の折れは道の幅の中で吸収される [度]
		constexpr double kPieceMinimum = 4;         // これより短い切れ端は残さない [m]
		constexpr std::array<double, 9> kReaches{ 30, 45, 65, 90, 120, 160, 210, 280, 360 };
		const RoadNode* node = network.getNode(joint);
		if (!node || node->attachments.size() != 2) { return true; }
		struct Piece { int edge; int far; CubicBezier curve; }; // curve は中継点から離れる向き
		std::array<Array<Piece>, 2> sides;
		for (int side = 0; side < 2; ++side)
		{
			int at = joint, edgeId = node->attachments[side].edgeId; double length = 0;
			while (length < kReaches.back())
			{
				const auto* edge = network.getEdge(edgeId); const auto curve = network.getBezier(edgeId);
				if (!edge || !curve || !edges.contains(edgeId)) { break; }
				const bool forward = edge->nodeA == at; const int far = forward ? edge->nodeB : edge->nodeA;
				sides[side] << Piece{ edgeId, far, forward ? *curve : CubicBezier{ curve->p3, curve->p2, curve->p1, curve->p0 } };
				length += curve->totalLength;
				const auto* next = network.getNode(far);
				if (!next || next->attachments.size() != 2) { break; }
				edgeId = next->attachments[0].edgeId == edgeId ? next->attachments[1].edgeId : next->attachments[0].edgeId; at = far;
			}
			if (sides[side].isEmpty()) { return true; }
		}
		const auto flat = [](Vec3 v) { return Vec2{ v.x, v.z }.normalized(); };
		const Vec2 entering = -flat(sides[0][0].curve.tangent(0)), leaving = flat(sides[1][0].curve.tangent(0));
		if (entering.dot(leaving) >= std::cos(Math::ToRadians(kSmoothTurn))) { return true; }
		struct Cut { size_t piece = 0; Vec3 point, tangent; Optional<CubicBezier> rest; };
		const auto cutAt = [&](const Array<Piece>& side, double reach)
		{
			Cut cut; double passed = 0;
			for (size_t i = 0; i < side.size(); ++i)
			{
				const auto& curve = side[i].curve; const double left = reach - passed; cut.piece = i;
				if (left < curve.totalLength - kPieceMinimum)
				{
					const auto parts = curve.split(curve.tFromArcLength(static_cast<float>(Max(left, 0.0))));
					cut.rest = parts.second; cut.point = parts.second.p0; cut.tangent = parts.second.tangent(0);
					return cut;
				}
				cut.point = curve.p3; cut.tangent = curve.tangent(1); passed += curve.totalLength;
				if (passed >= reach) { return cut; }
			}
			return cut;
		};
		const RoadEdge sample = *network.getEdge(sides[0][0].edge);
		for (const double reach : kReaches)
		{
			const Cut a = cutAt(sides[0], reach), b = cutAt(sides[1], reach);
			const auto smooth = RoadAlignment::joinSmoothly(world, a.point, -a.tangent, b.point, b.tangent, sample.roadType,
				GenerationSettings::get().roads_maximumGeneratedViaductHeight);
			if (!smooth) { continue; }
			// 切り取る区間を外し、残りと新しい曲線をつなぐ。
			const auto add = [&](int from, int to, const CubicBezier& curve)
			{
				if (const auto id = network.addEdge(from, to, curve.p1, curve.p2, sample.roadType, static_cast<int>(sample.lanes.size())))
				{
					network.getEdge(*id)->designGrade = true; network.updateEdgeElevation(*id, world);
					return *id;
				}
				return -1;
			};
			const auto orderOf = [&](int id) { return static_cast<size_t>(std::distance(edges.begin(), std::find(edges.begin(), edges.end(), id))); };
			const size_t position = orderOf(sides[0][0].edge);
			const bool ascending = orderOf(sides[1][0].edge) > position;
			Array<int> created; std::array<int, 2> ends{};
			for (int side = 0; side < 2; ++side)
			{
				const Cut& cut = side == 0 ? a : b; const Piece& last = sides[side][cut.piece];
				ends[side] = cut.rest ? network.addNode(cut.point) : last.far;
			}
			if (a.rest) { created << add(sides[0][a.piece].far, ends[0], CubicBezier{ a.rest->p3, a.rest->p2, a.rest->p1, a.rest->p0 }); }
			int previous = ends[0];
			for (size_t i = 0; i < smooth->curves.size(); ++i)
			{
				const auto& curve = smooth->curves[i];
				const int next = i + 1 == smooth->curves.size() ? ends[1] : network.addNode(curve.p3);
				created << add(previous, next, curve); previous = next;
			}
			if (b.rest) { created << add(ends[1], sides[1][b.piece].far, *b.rest); }
			if (!ascending) { created.reverse(); }
			size_t insertion = edges.size();
			HashSet<int> removed;
			for (int side = 0; side < 2; ++side)
			{
				const size_t last = (side == 0 ? a : b).piece;
				for (size_t i = 0; i <= last; ++i) { removed.insert(sides[side][i].edge); insertion = Min<size_t>(insertion, orderOf(sides[side][i].edge)); }
			}
			edges.insert(edges.begin() + insertion, created.begin(), created.end());
			edges.remove_if([&](int id) { return removed.contains(id); });
			HashSet<int> loose;
			for (const int id : removed) { const auto* edge = network.getEdge(id); loose.insert(edge->nodeA); loose.insert(edge->nodeB); network.removeEdge(id); }
			for (const int id : loose) { if (const auto* found = network.getNode(id); found && found->attachments.isEmpty()) { network.removeNode(id); } }
			return true;
		}
		return false;
	}
}

void MapGenerator::buildRoadSegment(
	const World& world, RoadNetwork& network,
	int startNodeId, Vec3 startPos, int endNodeId, Vec3 endPos,
	RoadType roadType, int lanes,
	HashSet<int64>& globalOccupied,
	const Array<Vec2>& forbiddenStartDirs,
	const Array<Vec2>& forbiddenGoalDirs,
	Array<int>* outEdgeIds)
{
	const double distance=Vec2{endPos.x-startPos.x,endPos.z-startPos.z}.length();
	const float kMargin = static_cast<float>(Max(static_cast<double>(GenerationSettings::get().network_routingMargin),
		distance*(distance>GenerationSettings::get().network_mediumRouteThreshold ? GenerationSettings::get().routing_longDistanceMarginRatio : GenerationSettings::get().routing_distanceMarginRatio)));
	const float sx = static_cast<float>(startPos.x);
	const float sz = static_cast<float>(startPos.z);
	const float ex = static_cast<float>(endPos.x);
	const float ez = static_cast<float>(endPos.z);

	const float maxX = Max(sx, ex) + kMargin;
	const float maxZ = Max(sz, ez) + kMargin;

	const float dist = std::sqrt((ex - sx) * (ex - sx) + (ez - sz) * (ez - sz));
	const float cellSize = (dist > GenerationSettings::get().network_longRouteThreshold) ? GenerationSettings::get().network_longRoutingCell
	                     : (dist > GenerationSettings::get().network_mediumRouteThreshold) ? GenerationSettings::get().network_mediumRoutingCell
	                     : RoadPathfinder::defaultCellSize();

	const bool trunk = roadType == RoadType::Arterial && lanes >= 4;
	if (trunk)
	{
		// 中継点はすべて新規。既存の両端にも空きがある区間だけ着工し、片側だけの道路を残さない。
		for (const int endpoint : { startNodeId, endNodeId })
		{
			const auto* node = network.getNode(endpoint);
			if (!node || node->attachments.size() >= RoadNetwork::kMaxEdgesPerNode) { return; }
		}
	}
	// 地図端10mの終点が120mセルの中心に丸められて地図外になると、平野でも探索に失敗する。
	// 外端のセルを内側にそろえる。目標点自体は動かさない。
	const auto origin = [&](float lower, float upper)
	{
		if (!trunk) { return lower - kMargin; }
		if (lower < cellSize) { return 0.0f; }
		if (upper > WORLD_SIZE - cellSize) { return WORLD_SIZE - Ceil((WORLD_SIZE - lower + kMargin) / cellSize) * cellSize; }
		return lower - kMargin;
	};
	const float minX = origin(Min(sx, ex), Max(sx, ex));
	const float minZ = origin(Min(sz, ez), Max(sz, ez));
	const int pfW = Max(2, static_cast<int>(Ceil((maxX - minX) / cellSize)));
	const int pfH = Max(2, static_cast<int>(Ceil((maxZ - minZ) / cellSize)));

	RoadPathfinder pf;
	pf.setup(world, Vec2{ minX, minZ }, pfW, pfH, cellSize);

	const Point gs = pf.worldToGrid(sx, sz);
	const Point ge = pf.worldToGrid(ex, ez);

	// グローバル占有セルをローカルグリッドの occupiedCells に変換
	HashSet<int> localOccupied;
	for (const int64 key : globalOccupied)
	{
		const int gx = static_cast<int>(key >> 32);
		const int gz = static_cast<int>(static_cast<uint32>(key));
		const float wx = (gx + 0.5f) * kOccupyCellSize;
		const float wz = (gz + 0.5f) * kOccupyCellSize;
		const Point lp = pf.worldToGrid(wx, wz);
		if (lp.x >= 0 && lp.x < pfW && lp.y >= 0 && lp.y < pfH)
			localOccupied.insert(lp.y * pfW + lp.x);
	}

	const int sampleStep = (cellSize > GenerationSettings::get().network_denseSampleThreshold) ? 2 : 3;

	pf.setRoadType(roadType);
	const Array<Point> path = pf.findPath(gs, ge, forbiddenStartDirs, forbiddenGoalDirs, localOccupied);

	Optional<RoadAlignment::Result> selected;
	if (path.size() >= 2)
	{
		auto points = pf.samplePath(path, sampleStep);
		points.front() = startPos;
		points.back() = endPos;
		selected = RoadAlignment::fitTerrain(world, points, roadType);
	}
	else if (!trunk)
	{
		DBG_LOG(U"[RoadGeneration] no feasible coarse path from={} to={}"_fmt(startNodeId,endNodeId));
		return;
	}
	const double maximumHeight=GenerationSettings::get().roads_maximumGeneratedViaductHeight;
	if (selected && RoadAlignment::maximumClearance(world,selected->curves)>maximumHeight) { selected.reset(); }
	// 距離による検証の省略をしない。成立しない粗い回廊は地形・方位・高さを再探索する。
	if (!selected || selected->cost > distance * (trunk ? 1.0 : RoadConstructionCost::Earthwork()))
	{
		RouteSearches uncached;
		if (const auto& route=(routeSearches ? *routeSearches : uncached).find(world,{startPos,endPos,roadType}); route && (!selected || route->cost<selected->cost)) { selected=route; }
	}
	if (!selected)
	{
		DBG_LOG(U"[RoadGeneration] no legal alignment from={} to={} distance={}"_fmt(startNodeId,endNodeId,distance));
		return;
	}
	if (roadType==RoadType::LocalRoad)
	{
		if (const auto natural=RoadAlignment::meander(world,selected->curves,roadType);
			natural && natural->cost<selected->cost*kMeanderCostLimit && RoadAlignment::maximumClearance(world,natural->curves)<=maximumHeight) { selected=natural; }
	}
	// 平坦地の最安線形が1本の長い直線でも、沿道の町村が途中で取り付ける節点を残す。
	if (trunk && selected->curves.size() == 1 && selected->curves.front().totalLength > cellSize)
	{
		auto curve = selected->curves.front();
		selected->curves.clear();
		for (int parts = static_cast<int>(Ceil(curve.totalLength / cellSize)); parts > 1; --parts)
		{
			auto [piece, rest] = curve.split(1.0f / parts);
			selected->curves << piece;
			curve = rest;
		}
		selected->curves << curve;
	}
	int previous=startNodeId;
	for (size_t i=0; i<selected->curves.size(); ++i)
	{
		const auto& curve=selected->curves[i];
		const int next=i+1==selected->curves.size() ? endNodeId : network.addNode(curve.p3);
		if (const auto id=network.addEdge(previous,next,curve.p1,curve.p2,roadType,lanes))
		{
			network.getEdge(*id)->designGrade=true;
			network.updateEdgeElevation(*id,world);
			if (outEdgeIds) { *outEdgeIds << *id; }
		}
		for (float along=0; along<=curve.totalLength; along+=kOccupyCellSize*.5f)
		{
			const auto point=curve.positionAt(along);
			globalOccupied.insert(occupyKey(static_cast<float>(point.x),static_cast<float>(point.z)));
		}
		previous=next;
	}
}

// ─────────────────────────────────────────────────────────────────────────────
// generateGlobalRoads: 3層分岐構造で道路を一括生成する
// ─────────────────────────────────────────────────────────────────────────────

void MapGenerator::generateGlobalRoads(
	uint64 seed,
	const Array<Settlement>& settlements,
	const World& world,
	RoadNetwork& network,
	ProgressCallback onProgress)
{
	if (settlements.isEmpty()) return;

	const Stopwatch swTotal{ StartImmediately::Yes };
	Stopwatch swStep{ StartImmediately::Yes };
	routeSearches.emplace();
	const struct Release { ~Release() { routeSearches.reset(); } } releaseSearches;

	// 全地区のノードを作成
	Array<int> nodeIds;
	nodeIds.reserve(settlements.size());
	for (const auto& s : settlements)
	{
		const float y = world.sampleHeight(
			static_cast<float>(s.center.x), static_cast<float>(s.center.y));
		nodeIds << network.addNode(Vec3{ s.center.x, y, s.center.y }, NodeType::Intersection);
	}

	// 種別ごとにインデックスを分類
	Array<int> castleTownIdx, postTownIdx, villageIdx;
	for (int i = 0; i < static_cast<int>(settlements.size()); ++i)
	{
		switch (settlements[i].kind)
		{
		case SettlementKind::RegionalCity:   castleTownIdx << i; break;
		case SettlementKind::LocalTown: postTownIdx << i; break;
		case SettlementKind::RuralSettlement:   villageIdx << i; break;
		}
	}

	DebugLog::print(U"[Roads] ノード作成: {} (城下町={}, 宿場町={}, 農村={})"_fmt(
		nodeIds.size(), castleTownIdx.size(), postTownIdx.size(), villageIdx.size()));

	RoadNodeIndex roadHash;
	HashSet<int64> globalOccupied;  // 既存道路が通過するワールドセルの集合

	// =====================================================================
	// Layer 1: 幹線街道（城下町間チェーン）
	// plan/22_road_route_spec.md §1 参照: 生成した幹線街道を RoadRoute::NationalRoute として登録
	// =====================================================================
	swStep.restart();

	// 最小木は市同士の接続候補。探索に失敗した区間を飛び越えて同じ路線にはしない。
	if (!castleTownIdx.isEmpty())
	{
		constexpr int kTrunkLanes = 4, kExitAttempts = 3;
		constexpr double kExitSeparation = 1500;
		const auto tree = computeMSTSubset(settlements, castleTownIdx);
		const auto townNode = [&](int i) { return nodeIds[castleTownIdx[i]]; };
		const auto position = [&](int i) { return network.getNode(townNode(i))->position; };
		Array<Vec2> centers;
		for (const int index : castleTownIdx) { centers << settlements[index].center; }
		Array<RouteSearches::Request> requests;
		for (const auto& [a, b] : tree) { requests << RouteSearches::Request{ position(a), position(b), RoadType::Arterial }; }
		routeSearches->prepare(world, requests);
		Array<CityLink> links;
		for (const auto& [a, b] : tree)
		{
			CityLink link{ a, b, {} };
			buildRoadSegment(world, network, townNode(a), position(a), townNode(b), position(b),
				RoadType::Arterial, kTrunkLanes, globalOccupied, {}, {}, &link.edges);
			if (!link.edges.isEmpty()) { links << std::move(link); }
		}

		const auto path = throughCities(links, centers);
		Array<int> mainRoute;
		for (size_t i = 1; i < path.size(); ++i)
		{
			for (auto& link : links)
			{
				if (link.from == path[i] && link.to == path[i - 1]) { link.edges.reverse(); }
				else if (link.from != path[i - 1] || link.to != path[i]) { continue; }
				mainRoute.append(link.edges);
				link.edges.clear();
				break;
			}
		}

		// 直前の都市間区間の延長上を優先。海側や峠で不成立なら、別の陸地の候補を試す。
		Optional<int> usedSide;
		Vec2 opposite{ 0, 0 };
		int extensions = 0;
		for (const bool front : { true, false })
		{
			const int town = front ? path.front() : path.back();
			const Vec3 from = position(town); // addNode でノードの配列が再確保される前にコピーする。
			const Vec2 forward = path.size() == 1 ? opposite
				: (centers[town] - centers[front ? path[1] : path[path.size() - 2]]).normalized();
			Array<Vec2> tried;
			for (const auto& exit : borderExits(world, from, forward, usedSide))
			{
				if (tried.any([&](Vec2 p) { return p.distanceFrom(exit.point.xz()) < kExitSeparation; })) { continue; }
				if (tried.size() >= kExitAttempts) { break; }
				tried << exit.point.xz();
				const int end = network.addNode(exit.point, NodeType::Endpoint);
				Array<int> extension;
				buildRoadSegment(world, network, townNode(town), from, end, exit.point,
					RoadType::Arterial, kTrunkLanes, globalOccupied, {}, {}, &extension);
				if (extension.isEmpty()) { network.removeNode(end); continue; }
				if (front) { mainRoute.insert(mainRoute.begin(), extension.rbegin(), extension.rend()); }
				else { mainRoute.append(extension); }
				usedSide = exit.side;
				opposite = (from - exit.point).xz().normalized();
				++extensions;
				break;
			}
		}

		// 片側で止まった街道は支線。地図端同士を結ぶ一本だけを高速道路の番号の候補にする。
		designateNationalRoad(network, std::move(mainRoute), seed, extensions == 2);
		int branches = 0;
		for (auto& link : links)
		{
			if (link.edges.isEmpty()) { continue; }
			designateNationalRoad(network, std::move(link.edges), seed + ++branches, false);
		}
		DBG_LOG(U"[Roads] Layer1 cities={} links={}/{} throughCities={} exits={} branches={}"_fmt(
			centers.size(), links.size(), tree.size(), path.size(), extensions, branches));
	}

	generateMountainRoutes(world, network, globalOccupied);

	// Layer 1 の全中間ノードを空間ハッシュに登録
	for (const auto& node : network.nodes())
	{
		if (node.id >= 0)
			roadHash.insert(node.position, node.id);
	}

	DebugLog::print(U"[Roads] Layer1 幹線街道: {:.0f}ms (nodes={}, edges={})"_fmt(
		swStep.msF(), network.nodes().size(), network.edges().size()));
	if (onProgress) onProgress(0.15f);

	// =====================================================================
	// Layer 2: 地方道（宿場町 → 最寄り幹線ノードへの分岐）
	// =====================================================================
	swStep.restart();
	int postTownsConnected = 0;
	Array<int> deferredPostTowns;
	{
		Array<RouteSearches::Request> requests;
		for (const int si : postTownIdx)
		{
			const RoadNode* town = network.getNode(nodeIds[si]);
			if (!town) { continue; }
			const RoadNode* access = network.getNode(findRoadAccess(roadHash, town->position, network, GenerationSettings::get().network_cityJoinRadius, nodeIds[si]).value_or(-1));
			if (access) { requests << RouteSearches::Request{ access->position, town->position, RoadType::Arterial }; }
		}
		routeSearches->prepare(world, requests);
	}

	for (const int si : postTownIdx)
	{
		const RoadNode* sn = network.getNode(nodeIds[si]);
		if (!sn) continue;

		const int nearId = findRoadAccess(roadHash, sn->position, network, GenerationSettings::get().network_cityJoinRadius, nodeIds[si]).value_or(-1);
		if (nearId < 0)
		{
			deferredPostTowns << si;
			continue;
		}

		const RoadNode* nearNode = network.getNode(nearId);
		if (!nearNode) { deferredPostTowns << si; continue; }

		// Y字分岐: 幹線の接線方向を forbiddenGoalDirs に設定
		const Vec2 tangent = roadNodeTangent(nearId, network);
		buildRoadSegment(world, network,
			nearId, nearNode->position, nodeIds[si], sn->position,
			RoadType::Arterial, 2, globalOccupied,
			{}, { tangent });

		++postTownsConnected;
	}

	// deferred: 幹線から5km以上離れた宿場町 → 最寄りの接続済み宿場町へ
	// まず空間ハッシュを最新ノードで一括更新
	{
		const auto& nodes = network.nodes();
		for (int i = 0; i < static_cast<int>(nodes.size()); ++i)
			if (nodes[i].id >= 0)
				roadHash.insert(nodes[i].position, nodes[i].id);
	}

	for (const int si : deferredPostTowns)
	{
		const RoadNode* sn = network.getNode(nodeIds[si]);
		if (!sn) continue;

		const int nearId = findRoadAccess(roadHash, sn->position, network, GenerationSettings::get().network_townJoinRadius, nodeIds[si]).value_or(-1);
		if (nearId < 0) continue;

		const RoadNode* nearNode = network.getNode(nearId);
		if (!nearNode) continue;

		const int prevNodeCount = static_cast<int>(network.nodes().size());
		buildRoadSegment(world, network,
			nearId, nearNode->position, nodeIds[si], sn->position,
			RoadType::LocalRoad, 1, globalOccupied);

		// 新規ノードだけ空間ハッシュに追加
		const auto& nodes = network.nodes();
		for (int i = prevNodeCount; i < static_cast<int>(nodes.size()); ++i)
			if (nodes[i].id >= 0)
				roadHash.insert(nodes[i].position, nodes[i].id);

		++postTownsConnected;
	}

	DebugLog::print(U"[Roads] Layer2 地方道: {:.0f}ms (宿場町接続={}/{})"_fmt(
		swStep.msF(), postTownsConnected, postTownIdx.size()));
	if (onProgress) onProgress(0.40f);

	// =====================================================================
	// Layer 3: 集落道（農村 → 最寄り道路ノードへの直線接続）
	// =====================================================================
	swStep.restart();

	// Layer 2 完了時点の全ノードで空間ハッシュを再構築
	roadHash.clear();
	for (const auto& node : network.nodes())
		if (node.id >= 0)
			roadHash.insert(node.position, node.id);

	villageIdx.sort_by([&](int a, int b)
	{
		return settlements[a].accessCost != settlements[b].accessCost
			? settlements[a].accessCost < settlements[b].accessCost : a < b;
	});
	int villagesConnected = 0, villagesRoadFacing = 0;
	const int totalVillages = static_cast<int>(villageIdx.size());

	for (int ri = 0; ri < totalVillages; ++ri)
	{
		constexpr int kLookahead = 20;
		if (ri % kLookahead == 0)
		{
			// 先の農村の分も、今の道路網での最寄りの取り付け点を予想して並列に解いておく。
			Array<RouteSearches::Request> requests;
			for (int index = ri; index < Min(totalVillages, ri + kLookahead); ++index)
			{
				const auto& village = settlements[villageIdx[index]]; const int nodeId = nodeIds[villageIdx[index]];
				const RoadNode* place = network.getNode(nodeId);
				if (!place) { continue; }
				const RoadNode* access = network.getNode(findRoadAccess(roadHash, place->position, network, GenerationSettings::get().network_villageJoinRadius, nodeId, village.accessDirection).value_or(-1));
				if (access && place->position.distanceFrom(access->position) >= GenerationSettings::get().network_villageDirectJoinDistance)
				{
					requests << RouteSearches::Request{ access->position, place->position, RoadType::LocalRoad };
				}
			}
			routeSearches->prepare(world, requests);
		}
		const int si = villageIdx[ri];
		const RoadNode* sn = network.getNode(nodeIds[si]);
		if (!sn) continue;

		const int nearId = findRoadAccess(roadHash, sn->position, network, GenerationSettings::get().network_villageJoinRadius, nodeIds[si], settlements[si].accessDirection).value_or(-1);
		if (nearId < 0) continue;

		const RoadNode* nearNode = network.getNode(nearId);
		if (!nearNode) continue;

		const float dist = static_cast<float>(sn->position.distanceFrom(nearNode->position));

		if (dist < GenerationSettings::get().network_villageDirectJoinDistance)
		{
			++villagesRoadFacing;
		}
		else
		{
			const Vec2 tangent = roadNodeTangent(nearId, network);
			const int prevNodeCount = static_cast<int>(network.nodes().size());

			buildRoadSegment(world, network,
				nearId, nearNode->position, nodeIds[si], sn->position,
				RoadType::LocalRoad, 1, globalOccupied,
				{}, { tangent });

			// 新規ノードを空間ハッシュに追加（後続の農村が利用）
			const auto& nodes = network.nodes();
			for (int i = prevNodeCount; i < static_cast<int>(nodes.size()); ++i)
				if (nodes[i].id >= 0)
					roadHash.insert(nodes[i].position, nodes[i].id);

			const RoadNode* villageNode = network.getNode(nodeIds[si]);
			if (villageNode && !villageNode->attachments.isEmpty()) { ++villagesConnected; }
		}

		if (onProgress && (ri % 500 == 0))
			onProgress(0.40f + 0.60f * static_cast<float>(ri) / totalVillages);
	}

	DebugLog::print(U"[Roads] Layer3 集落道: {:.0f}ms (接続={}, 街道沿い={}, 計={})"_fmt(
		swStep.msF(), villagesConnected, villagesRoadFacing, totalVillages));
	if (onProgress) onProgress(0.90f);

	// =====================================================================
	// 最終パス: 未接続地区の強制接続
	// =====================================================================
	swStep.restart();

	// BFS で接続済みノードを判定
	HashSet<int> reachable;
	{
		// 最初の城下町ノードから BFS
		int startNode = -1;
		for (const int ui : castleTownIdx)
		{
			const RoadNode* n = network.getNode(nodeIds[ui]);
			if (n && !n->attachments.isEmpty()) { startNode = nodeIds[ui]; break; }
		}
		if (startNode < 0)
		{
			// 城下町がなければエッジを持つ任意のノードから
			for (const auto& n : network.nodes())
				if (n.id >= 0 && !n.attachments.isEmpty()) { startNode = n.id; break; }
		}

		if (startNode >= 0)
		{
			std::queue<int> q;
			q.push(startNode);
			reachable.insert(startNode);
			while (!q.empty())
			{
				const int cur = q.front(); q.pop();
				const RoadNode* node = network.getNode(cur);
				if (!node) continue;
				for (const auto& att : node->attachments)
				{
					const int eid = att.edgeId;
					const RoadEdge* edge = network.getEdge(eid);
					if (!edge) continue;
					const int next = (edge->nodeA == cur) ? edge->nodeB : edge->nodeA;
					if (!reachable.contains(next))
					{
						reachable.insert(next);
						q.push(next);
					}
				}
			}
		}
	}

	// 空間ハッシュを再構築（接続済みノードのみ）
	roadHash.clear();
	for (const auto& node : network.nodes())
		if (node.id >= 0 && reachable.contains(node.id))
			roadHash.insert(node.position, node.id);

	int forceConnected = 0;
	const int nSettlements = static_cast<int>(settlements.size());
	for (int i = 0; i < nSettlements; ++i)
	{
		if (reachable.contains(nodeIds[i])) continue;

		const RoadNode* sn = network.getNode(nodeIds[i]);
		if (!sn) continue;

		const int nearId = findRoadAccess(roadHash, sn->position, network, GenerationSettings::get().network_fallbackJoinRadius, nodeIds[i]).value_or(-1);
		if (nearId < 0) continue;

		const RoadNode* nearNode = network.getNode(nearId);
		if (!nearNode) continue;

		buildRoadSegment(world, network,
			nearId, nearNode->position, nodeIds[i], sn->position,
			RoadType::LocalRoad, 1, globalOccupied);

		// 探索失敗を接続済みと扱わない。上限に達した候補は後続の接続先にも使わない。
		if (network.getNode(nodeIds[i])->attachments.isEmpty()) { continue; }
		// BFS で新たに到達可能になったノードを reachable に追加
		{
			std::queue<int> q;
			q.push(nodeIds[i]);
			reachable.insert(nodeIds[i]);
			while (!q.empty())
			{
				const int cur = q.front(); q.pop();
				const RoadNode* node = network.getNode(cur);
				if (!node) continue;
				for (const auto& att : node->attachments)
				{
					const int eid = att.edgeId;
					const RoadEdge* edge = network.getEdge(eid);
					if (!edge) continue;
					const int next = (edge->nodeA == cur) ? edge->nodeB : edge->nodeA;
					if (!reachable.contains(next))
					{
						reachable.insert(next);
						q.push(next);
						roadHash.insert(network.getNode(next)->position, next);
					}
				}
			}
		}
		++forceConnected;
	}

	DebugLog::print(U"[Roads] 未接続強制接続: {:.0f}ms ({}地区)"_fmt(swStep.msF(), forceConnected));
	if (onProgress) onProgress(1.0f);

	DebugLog::print(U"[Roads] 合計: nodes={}, edges={} ({:.0f}ms)"_fmt(
		network.nodes().size(), network.edges().size(), swTotal.msF()));
}

// ─────────────────────────────────────────────────────────────────────────────
// 地区内道路生成
// ─────────────────────────────────────────────────────────────────────────────

void MapGenerator::generateDistrictRoads(
	uint64 seed,
	Array<Settlement>& settlements,
	const World& world,
	RoadNetwork& network,
	ProgressCallback onProgress)
{
	const Stopwatch swTotal{ StartImmediately::Yes };
	// Regional roads outside the eventual town footprint are two-way roads with shoulders.
	// Expressways retain their own grade-separated cross section.
	for (const auto& source : network.edges())
	{
		if (source.id<0) { continue; }
		if (source.roadType!=RoadType::Arterial && source.roadType!=RoadType::LocalRoad) { continue; }
		if (auto* edge=network.getEdge(source.id))
		{
			auto role=source.roadType==RoadType::Arterial ? GeneratedStreet::Role::Regional : GeneratedStreet::Role::Village;
			if (role==GeneratedStreet::Role::Regional)
			{
				const auto curve=network.getBezier(source.id);
				int slopes=0;
				if (curve) for (const float fraction : {.2f,.5f,.8f})
				{
					const Vec3 center=curve->positionAt(curve->totalLength*fraction),right=tangentToRight(curve->tangentAt(curve->totalLength*fraction));
					const Vec3 left=center-right*GenerationSettings::get().network_mountainRoadSideSample,other=center+right*GenerationSettings::get().network_mountainRoadSideSample;
					slopes+=Abs(world.sampleHeight(static_cast<float>(left.x),static_cast<float>(left.z))
						-world.sampleHeight(static_cast<float>(other.x),static_cast<float>(other.z)))>GenerationSettings::get().network_mountainRoadRelief;
				}
				if (slopes>=2) { role=GeneratedStreet::Role::Mountain; }
				// 急勾配の山道は登坂車線付き 2+1（CSL JP Mountain 12m Climbing）。追加車線は上り方向に置く。
				if (role==GeneratedStreet::Role::Mountain && curve && curve->totalLength>=GenerationSettings::get().streetProfiles_mountainClimbing_minimumLength)
				{
					const double grade=(curve->p3.y-curve->p0.y)/Max(1.0f,curve->totalLength);
					if (Abs(grade)>=GenerationSettings::get().streetProfiles_mountainClimbing_minimumGrade)
					{
						GeneratedStreet::apply(*edge,GeneratedStreet::describe(GeneratedStreet::Role::MountainClimbing),grade<0);
						continue;
					}
				}
			}
			GeneratedStreet::apply(*edge,GeneratedStreet::describe(role));
		}
	}


	for (int si = 0; si < static_cast<int>(settlements.size()); ++si)
	{
		auto& s = settlements[si];
		const float kaidoSearchRadius = Max(GenerationSettings::get().network_minimumKaidoSearchRadius, s.radius * GenerationSettings::get().network_kaidoSearchRadiusScale);
		const DistrictRoads::KaidoSegment kaido = DistrictRoads::extractKaido(
			s, network, kaidoSearchRadius);

		DistrictRoads::generateSettlement(seed, si, s, kaido, world, network);

		if (onProgress)
			onProgress(static_cast<float>(si + 1) / settlements.size());
	}

	LeveeRoad::generate(seed,world,network);

	// 入口の拡幅・街区分割・郊外の減車線を反映した最終断面で、交差点の両方向の接続を作り直す。
	HashSet<int> trunkNodes;
	for (const auto& route : network.routes())
	{
		if (route.id < 0 || route.kind != RoadRouteKind::NationalRoute || route.number < 1 || route.number > 99) { continue; }
		for (const int id : route.edgeIds)
		{
			if (auto* edge = network.getEdge(id))
			{
				edge->laneVehicles.resize(edge->lanes.size());
				trunkNodes.insert(edge->nodeA);
				trunkNodes.insert(edge->nodeB);
			}
		}
	}
	for (const int id : trunkNodes)
	{
		network.updateNodeCutoffs(id);
		network.rebuildLaneConnections(id);
	}

	Array<int> emptyNodes;
	for (const auto& node : network.nodes())
	{
		if (node.id>=0 && node.attachments.isEmpty()) { emptyNodes << node.id; }
	}
	for (const int id : emptyNodes) { network.removeNode(id); }

	DebugLog::print(U"[DistrictRoads] 完了: districts={} ({:.0f}ms)"_fmt(
		settlements.size(), swTotal.msF()));
}

// ─────────────────────────────────────────────────────────────────────────────
// 鉄道初期設定
// ─────────────────────────────────────────────────────────────────────────────

void MapGenerator::setupTrain(TrainNetwork& trainNet, World& world,
                              const Array<Settlement>& districts, RoadNetwork* roads)
{
	RailwayAlignment::generate(trainNet,world,districts,roads);
	if (roads)
	{
		RailwaySite::prepareConcourses(trainNet,world,*roads);
		RailwaySite::reserveForecourts(trainNet,world,*roads);
		RailwaySite::prepareForecourts(trainNet,world,*roads);
	}
}

// ─────────────────────────────────────────────────────────────────────────────
// generateMountainRoutes: 峡谷に沿う山間国道
// ─────────────────────────────────────────────────────────────────────────────

void MapGenerator::generateMountainRoutes(const World& world, RoadNetwork& network, HashSet<int64>& globalOccupied)
{
	const auto& c = GenerationSettings::get();
	const auto& reaches = world.rivers().reaches;
	if (c.network_mountainRouteCount <= 0 || reaches.isEmpty()) { return; }
	const Stopwatch timer{ StartImmediately::Yes };
	const auto keyOf = [](const Vec3& p) { return Point{ static_cast<int>(Math::Round(p.x * 8)), static_cast<int>(Math::Round(p.z * 8)) }; };
	const auto ground = [&](Vec2 p) { return static_cast<double>(world.sampleHeight(static_cast<float>(Clamp(p.x, 0.0, static_cast<double>(WORLD_SIZE) - .01)), static_cast<float>(Clamp(p.y, 0.0, static_cast<double>(WORLD_SIZE) - .01)))); };
	const size_t count = reaches.size();
	HashTable<Point, int> startAt;
	for (size_t i = 0; i < count; ++i) { startAt[keyOf(reaches[i].start)] = static_cast<int>(i); }
	Array<int> next(count, -1);
	Array<bool> gorge(count, false), gorgeAbove(count, false);
	for (size_t i = 0; i < count; ++i)
	{
		const auto& reach = reaches[i];
		if (const auto found = startAt.find(keyOf(reach.end)); found != startAt.end() && found->second != static_cast<int>(i)) { next[i] = found->second; }
		const Vec2 a{ reach.start.x, reach.start.z }, b{ reach.end.x, reach.end.z };
		if (a.distanceFromSq(b) < 1e-6) { continue; }
		const Vec2 across = Vec2{ b.y - a.y, a.x - b.x }.normalized(), middle = (a + b) * .5;
		const double water = (reach.start.y + reach.end.y) * .5;
		const double relief = Min(ground(middle + across * c.network_mountainRouteProbe), ground(middle - across * c.network_mountainRouteProbe)) - water;
		gorge[i] = relief > c.network_mountainRouteRelief && water > 0;
	}
	for (size_t i = 0; i < count; ++i) { if (gorge[i] && next[i] >= 0) { gorgeAbove[next[i]] = true; } }
	// 峡谷の上端から下流へたどり、峡谷でない区間が短く挟まっても一続きとみなす。
	struct Chain { Array<int> reaches; double length = 0; size_t gorgeReaches = 0; int joinNode = -1; bool borderMouth = false; };
	Array<Chain> chains;
	for (size_t i = 0; i < count; ++i)
	{
		if (!gorge[i] || gorgeAbove[i]) { continue; }
		Chain chain; double gap = 0, kept = 0;
		for (int id = static_cast<int>(i); id >= 0 && chain.reaches.size() < count; id = next[id])
		{
			const double run = Vec2{ reaches[id].end.x - reaches[id].start.x, reaches[id].end.z - reaches[id].start.z }.length();
			gap = gorge[id] ? 0 : gap + run;
			if (gap > c.network_mountainRouteGapTolerance) { break; }
			chain.reaches << id; chain.length += run;
			if (gorge[id]) { kept = chain.length; }
		}
		// 末尾の峡谷でない区間（盆地へ出た後）は落とす。
		while (!chain.reaches.isEmpty() && chain.length > kept)
		{
			const auto& last = reaches[chain.reaches.back()];
			chain.length -= Vec2{ last.end.x - last.start.x, last.end.z - last.start.z }.length();
			chain.reaches.pop_back();
		}
		chain.gorgeReaches = chain.reaches.size();
		if (chain.length >= c.network_mountainRouteMinimumLength) { chains << std::move(chain); }
	}
	// 盆地の道路網から峡谷へ入る川を選ぶ。地図端から外へ流れ出る山中の川は、下流端を道路網につなげない。
	constexpr double NodeCell = 512.0;
	HashTable<Point, Array<int>> nodeGrid;
	for (const auto& node : network.nodes())
	{
		if (node.id >= 0) { nodeGrid[Point{ static_cast<int>(node.position.x / NodeCell), static_cast<int>(node.position.z / NodeCell) }] << node.id; }
	}
	const auto nearestNode = [&](Vec2 point, double radius)
	{
		int nearest = -1; double best = radius;
		const int reachCells = static_cast<int>(Math::Ceil(radius / NodeCell));
		const Point cell{ static_cast<int>(point.x / NodeCell), static_cast<int>(point.y / NodeCell) };
		for (int dz = -reachCells; dz <= reachCells; ++dz)
		{
			for (int dx = -reachCells; dx <= reachCells; ++dx)
			{
				const auto found = nodeGrid.find(cell + Point{ dx, dz });
				if (found == nodeGrid.end()) { continue; }
				for (const int id : found->second)
				{
					// 取り消した国道の節点は網から消えているので飛ばす。
					const auto* node = network.getNode(id);
					if (!node) { continue; }
					const double distance = Vec2{ node->position.x, node->position.z }.distanceFrom(point);
					if (distance < best) { best = distance; nearest = id; }
				}
			}
		}
		return nearest;
	};
	// 峡谷を出た後は、盆地の道路網に届くまで川沿いに下る（飛騨川を下って美濃加茂へ出る国道41号のように）。
	// 川が先に地図端へ出るなら、地図の外から峡谷を遡って入ってくる道として地図端を起点にする。
	const double inset = c.network_borderInset, size = WORLD_SIZE;
	const double mouthJoin = c.network_mountainRouteWaypointSpacing * 2;
	// 湾曲する谷で長い弦を結ぶと、水面の上を走り続ける。谷沿いだけ中継点を細かく取る。
	const int subdivisions = Max(1,static_cast<int>(Ceil(c.network_mountainRouteWaypointSpacing / 300.)));
	const double bendSpacing = c.network_mountainRouteWaypointSpacing / subdivisions;
	const auto toBorder = [&](Vec2 p) { return Min({ p.x, p.y, size - p.x, size - p.y }); };
	// 川べりの中継点は、道路の線形検証が求める水面からの余裕まで路面を上げる。
	const auto deck = [&](Vec2 p) { return Max(ground(p), world.waterPlanningHeight(p.x, p.y) + 6.0); };
	const auto borderPoint = [&](Vec2 p)
	{
		const double distance = toBorder(p);
		Vec3 border{ p.x, 0, p.y };
		if (distance == p.x) { border.x = inset; } else if (distance == p.y) { border.z = inset; }
		else if (distance == size - p.x) { border.x = size - inset; } else { border.z = size - inset; }
		border.y = deck(Vec2{ border.x, border.z });
		return border;
	};
	for (auto& chain : chains)
	{
		double extended = 0;
		for (int id = next[chain.reaches.back()]; ; id = next[id])
		{
			const auto& end = reaches[chain.reaches.back()].end;
			const Vec2 mouth{ end.x, end.z };
			if (const int node = nearestNode(mouth, mouthJoin); node >= 0) { chain.joinNode = node; break; }
			if (toBorder(mouth) < inset + mouthJoin) { chain.borderMouth = true; break; }
			if (id < 0 || extended > c.network_mountainRouteBasinReach || chain.reaches.size() >= count) { break; }
			const double run = Vec2{ reaches[id].end.x - reaches[id].start.x, reaches[id].end.z - reaches[id].start.z }.length();
			chain.reaches << id; extended += run;
		}
	}
	chains.remove_if([](const Chain& chain) { return chain.joinNode < 0 && !chain.borderMouth; });
	// 同じ峡谷を共有する支流違いの候補は、最も長いものだけ残す。盆地の道路網へ出る川を地図端へ出る川より先に試す。
	chains.sort_by([](const Chain& a, const Chain& b) { return a.length > b.length; });
	{
		HashSet<int> mouths;
		chains.remove_if([&](const Chain& chain) { return !mouths.insert(chain.reaches[chain.gorgeReaches - 1]).second; });
	}
	chains.stable_sort_by([](const Chain& a, const Chain& b) { return (a.joinNode >= 0) > (b.joinNode >= 0); });
	const auto link = [&](int from, const Vec3& fromPosition, int to, const Vec3& toPosition, Array<int>& edges)
	{
		const size_t before = edges.size();
		buildRoadSegment(world, network, from, fromPosition, to, toPosition, RoadType::Arterial, 2, globalOccupied, {}, {}, &edges);
		return edges.size() > before;
	};
	HashSet<int> used;
	int built = 0, attempts = 0;
	for (const auto& chain : chains)
	{
		if (built >= c.network_mountainRouteCount || attempts >= c.network_mountainRouteCount * 3) { break; }
		// 峡谷部分の半分以上が既存の山間国道と重なる支流は選ばない（下流の盆地区間は共有してよい）。
		const auto gorgePart = chain.reaches.slice(0, chain.gorgeReaches);
		if (gorgePart.count_if([&](int id) { return used.contains(id); }) * 2 > gorgePart.size()) { continue; }
		++attempts;
		// 下流（盆地側）から上流へ、緩い側の岸に中継点を置く。対岸の方が十分低いときだけ橋で渡る。
		// 各中継点には、緩い側の岸を第一候補に、対岸と山側へ離した位置を代わりの候補として持たせる。
		Array<Array<Vec3>> waypoints;
		double along = 0, nextMark = bendSpacing; int side = 0;
		for (auto it = chain.reaches.rbegin(); it != chain.reaches.rend(); ++it)
		{
			const auto& reach = reaches[*it];
			const Vec2 a{ reach.end.x, reach.end.z }, b{ reach.start.x, reach.start.z };
			const double run = a.distanceFrom(b);
			if (run < 1e-3) { continue; }
			while (nextMark <= along + run)
			{
				const double t = (nextMark - along) / run;
				const Vec2 center = a.lerp(b, t), across = Vec2{ b.y - a.y, a.x - b.x } / run;
				const double halfWidth = Math::Lerp(reach.endHalfWidth, reach.halfWidth, t), offset = halfWidth + c.network_mountainRouteBankOffset;
				const double left = ground(center + across * offset), right = ground(center - across * offset);
				if (side == 0) { side = left <= right ? 1 : -1; }
				else if ((side > 0 ? left - right : right - left) > c.network_mountainRouteSideSwitch) { side = -side; }
				Array<Vec3> options;
				// 山側の裾に路床を置く。川側の路肩まで乾いていることと、山側を
				// 少し切り下げられる高さを優先する。支沢を渡る箇所では橋を許す。
				const double water = Math::Lerp(reach.end.y, reach.start.y, t);
				for (const int direction : {side,-side})
				{
					const Vec2 uphill = across * direction;
					double best = Math::Inf;
					Vec3 chosen{};
					for (const double shift : {0., 6., 12., 20., 30., -5.})
					{
						const Vec2 point = (center + uphill * (offset + shift)).clamp(RectF{inset,inset,size-2*inset,size-2*inset});
						const double h = ground(point), outer = ground(point - uphill*6.), inner = ground(point + uphill*6.);
						const auto nearest = world.rivers().nearest(point, 42.);
						const double dry = nearest.reach < 0 ? 42. : nearest.distance - nearest.halfWidth;
						const double score = Abs(h-water-8.) + .18*Abs(shift) + Max(0.,24.-dry)*4.
							+ Max(0., water+2.-outer)*5. + Max(0.,inner-h-6.)*2.;
						if (score >= best) { continue; }
						best = score;
						const double cut = Clamp((inner-outer)*.26,0.,2.5);
						chosen = Vec3{point.x, Max(h-cut, Min(h,water+4.)),point.y};
						if (dry < 14. || h < water + 1.5) { chosen.y = Max(deck(point),water+6.5); }
					}
					options << chosen;
				}
				// 切土案が勾配制限に掛かるときは、両岸の元の地盤高と山側の迂回も試す。
				for (const double lateral : {side*offset,-side*offset,side*offset*2.5})
				{
					const Vec2 point = (center + across*lateral).clamp(RectF{inset,inset,size-2*inset,size-2*inset});
					options << Vec3{point.x,deck(point),point.y};
				}
				waypoints << std::move(options);
				nextMark += bendSpacing;
			}
			along += run;
		}
		if (waypoints.size() < 3) { DBG_LOG(U"[MountainRoute] skipped reason=short waypoints={}"_fmt(waypoints.size())); continue; }
		// 下流端は既存道路か地図端につなぐ。中継点の密度を変えても、迂回を試す距離は維持する。
		Array<int> edges, routeNodes;
		int previous = chain.joinNode;
		if (previous >= 0 && !network.getNode(previous)) { continue; }
		if (previous < 0)
		{
			previous = network.addNode(borderPoint(Vec2{ waypoints.front().front().x, waypoints.front().front().z }), NodeType::Endpoint);
			routeNodes << previous;
		}
		Vec3 previousPosition = network.getNode(previous)->position;
		size_t reached = 0; int skipped = 0, failures = 0;
		if (routeSearches)
		{
			// 多くは第一候補どうしがつながる。その区間と、つながらない時に試す候補を先に並列で解く。
			Array<RouteSearches::Request> requests;
			for (size_t i = 0; i < waypoints.size(); ++i)
			{
				const Vec3 from = i > 0 ? waypoints[i - 1].front() : previousPosition;
				for (const Vec3& option : waypoints[i]) { requests << RouteSearches::Request{ from, option, RoadType::Arterial }; }
			}
			routeSearches->prepare(world, requests);
		}
		for (size_t i = 0; i < waypoints.size(); ++i)
		{
			if (routeSearches)
			{
				Array<RouteSearches::Request> requests;
				for (const Vec3& option : waypoints[i]) { requests << RouteSearches::Request{ previousPosition, option, RoadType::Arterial }; }
				routeSearches->prepare(world, requests);
			}
			bool linked = false;
			for (const Vec3& option : waypoints[i])
			{
				const int node = network.addNode(option);
				if (link(previous, previousPosition, node, option, edges))
				{
					previous = node; previousPosition = option; routeNodes << node; linked = true;
					break;
				}
				network.removeNode(node);
			}
			if (!linked)
			{
				++skipped; ++failures;
				if (skipped > 2*subdivisions || failures > 12*subdivisions) { break; }
				continue;
			}
			skipped = 0; reached = i + 1;
		}
		// 上流端は峠の向こうの道路網か地図端へ延ばす。地図端から入る道は、どこかで道路網につながらなければ採らない。
		const Vec3 head = previousPosition;
		bool connected = chain.joinNode >= 0;
		const size_t minimumReached=5*static_cast<size_t>(subdivisions);
		bool through=false;
		if (reached>=minimumReached)
		{
			// 川と道が離れる峠では沢沿いの最後の候補に届かなくても、到達した地点から接続先を探す。
			const auto* penultimate=routeNodes.size()>=2 ? network.getNode(routeNodes[routeNodes.size()-2]) : nullptr;
			const Vec2 approach=penultimate ? (head-penultimate->position).xz() : Vec2{0,0};
			const auto turn=[&](Vec2 direction)
			{
				return approach.lengthSq()>.01 && direction.lengthSq()>.01 ? approach.normalized().dot(direction.normalized()) : 0.;
			};
			const int target=nearestNode(head.xz(),c.network_mountainRouteJoinRadius);
			if (target>=0 && target!=chain.joinNode)
			{
				const Vec3 destination=network.getNode(target)->position;
				if (turn((destination-head).xz())>-.45 && link(previous,head,target,destination,edges)) { through=true; connected=true; }
			}
			if (!through && connected && toBorder(head.xz())<c.network_mountainRouteBorderReach)
			{
				// 最短方向が尾根なら、標高差の小さい鞍部も候補にする。線形・水面・勾配の検査は国道と共通。
				const Vec3 closest=borderPoint(head.xz());
				const Vec2 axis=Abs(closest.x-head.x)<.01 ? Vec2{1,0} : Vec2{0,1};
				struct Exit { Vec3 point; double cost; };
				Array<Exit> exits;
				for (int slot=-12;slot<=12;++slot)
				{
					const Vec2 p=closest.xz()+axis*(slot*320.);
					const Vec2 direction=p-head.xz();
					const double run=direction.length(),alignment=turn(direction);
					if (run<60 || run>c.network_mountainRouteBorderReach || alignment<-.35
						|| p.x<inset || p.y<inset || p.x>size-inset || p.y>size-inset) { continue; }
					const double h=ground(p);
					if (h<world.waterPlanningHeight(p.x,p.y)+2. || Abs(h-head.y)>.09*run) { continue; }
					double relief=0;
					for (int i=1;i<8;++i)
					{
						const double t=i/8.;
						relief+=Abs(ground(head.xz().lerp(p,t))-Math::Lerp(head.y,h,t));
					}
					exits << Exit{{p.x,h,p.y},run*(1.25-.25*alignment)+Abs(h-head.y)*4+relief};
				}
				exits.sort_by([](const Exit& a,const Exit& b){ return a.cost<b.cost; });
				for (size_t i=0;i<Min<size_t>(exits.size(),4);++i)
				{
					const Vec3 point=exits[i].point;
					const int edgeNode=network.addNode(point,NodeType::Endpoint);
					if (link(previous,head,edgeNode,point,edges))
					{
						routeNodes<<edgeNode;
						through=true;
						break;
					}
					network.removeNode(edgeNode);
				}
			}
		}
		DBG_LOG(U"[MountainRoute] river={:.1f}km waypoints={} reached={} edges={} connected={} through={} mouth=({:.0f},{:.0f}) head=({:.0f},{:.0f})"_fmt(
			chain.length / 1000, waypoints.size(), reached, edges.size(), connected, through, waypoints.front().front().x, waypoints.front().front().z, head.x, head.z));
		// 峡谷へ数 km 入らない短い道は国道にしない（中継点 5 つ未満は取り消す）。
		if (edges.size() >= 2 && connected && reached >= minimumReached)
		{
			for (const int id : gorgePart) { used.insert(id); }
			// 後の区間との交差で分割され、番号が消えた辺は路線に入れない。
			edges.remove_if([&](int id) { return !network.getEdge(id); });
			int bent = 0;
			for (const int node : routeNodes) { bent += !smoothRouteJoint(world, network, node, edges); }
			if (bent > 0) { DBG_LOG(U"[MountainRoute] bentJoints={}"_fmt(bent)); }
			// 峡谷の国道は三桁の番号にする。都市どうしを結ぶ幹線と違い、町から遠い区間は狭くなる。
			int number = Random(101, 400);
			while (network.routes().any([&](const RoadRoute& route) { return route.id >= 0 && route.kind == RoadRouteKind::NationalRoute && route.number == number; })) { number = 101 + (number - 100) % 300; }
			network.addRoute(RoadRouteKind::NationalRoute, U"国道{}号"_fmt(number), std::move(edges), number); ++built;
		}
		else
		{
			// 途中で作った中継点と、つながりを失った節点だけを取り除く。
			HashSet<int> touched{ routeNodes.begin(), routeNodes.end() };
			for (const int edge : edges)
			{
				if (const auto* road = network.getEdge(edge)) { touched.insert(road->nodeA); touched.insert(road->nodeB); }
				network.removeEdge(edge);
			}
			for (const int node : touched)
			{
				if (const auto* found = network.getNode(node); found && found->edgeIds().isEmpty()) { network.removeNode(node); }
			}
		}
	}
	DBG_LOG(U"[MountainRoute] candidates={} built={} ms={:.0f}"_fmt(chains.size(), built, timer.msF()));
}
