#include "ExpresswayNetwork.hpp"
#include "../world/ServiceArea.hpp"
#include "../road/PierLayout.hpp"
#include "../traffic/OutsideConnections.hpp"
#include "../road/RoadEnvironment.hpp"
#include "ExpresswayCrossSection.hpp"
#include "GenerationSettings.hpp"
#include "RailCostProfile.hpp"
#include "RoadAlignment.hpp"
#include "RoadAutoPlace.hpp"
#include "RoadPathfinder.hpp"
#include "RoadTerrainFit.hpp"
#include "RoadSpans.hpp"
#include "StreetProfile.hpp"
#include "TransportClearance.hpp"
#include <array>
#include "../road/GuideSign.hpp"
#include "../debug/DebugLog.hpp"

/// @file
/// @brief 自動車専用道路の生成。平面線形 → 縦断 → 上下線 → IC/JCT → 標識・土工の順に組み立てる。

namespace
{
	using Settlement = MapGenerator::Settlement;
	const GenerationSettings::Values& settings() { return GenerationSettings::get(); }

	/// @brief 日本の高速道路の案内標識の緑（RGB 0,110,74 付近）。
	constexpr ColorF kExpresswayGreen{ 0.0, 110.0 / 255.0, 74.0 / 255.0, 1.0 };

	double groundAt(const World& world, Vec2 point) { return world.sampleHeight(static_cast<float>(point.x), static_cast<float>(point.y)); }
	bool landAt(const World& world, Vec2 point) { return groundAt(world, point) > world.waterPlanningHeight(point.x, point.y) + 2; }
	bool insideWorld(Vec2 point, double inset) { return point.x >= inset && point.y >= inset && point.x <= WORLD_SIZE - inset && point.y <= WORLD_SIZE - inset; }
	Vec2 rightOf(Vec2 tangent) { return Vec2{ tangent.y, -tangent.x }; }
	Vec3 lift(Vec2 point, double height) { return Vec3{ point.x, height, point.y }; }
	Vec2 flat(Vec3 point) { return Vec2{ point.x, point.z }; }

	/// @brief 中心線の標本列。高さは縦断を解いた後に入る。
	struct Line
	{
		Array<Vec2> points;
		Array<double> stations;
		Array<double> heights;
		double structureScale = 1; ///< 最大トンネル土被りの倍率。山地を抜ける計画だけ長大トンネルを許す
		double viaductScale = 1;   ///< 最大高架高さの倍率

		[[nodiscard]] double length() const { return stations.isEmpty() ? 0.0 : stations.back(); }
		[[nodiscard]] size_t segmentAt(double station) const
		{
			const auto it = std::upper_bound(stations.begin(), stations.end(), station);
			const size_t index = static_cast<size_t>(Max<ptrdiff_t>(1, it - stations.begin()));
			return Min(index, stations.size() - 1);
		}
		[[nodiscard]] Vec2 at(double station) const
		{
			const size_t i = segmentAt(station);
			const double span = Max(1e-6, stations[i] - stations[i - 1]);
			const double t = Clamp((station - stations[i - 1]) / span, 0.0, 1.0);
			// 標本の間を弦で結ぶと円弧から矢の高さだけ外れ、分合流の短い区間で曲率が跳ねる。前後の標本から曲線で補間する。
			const auto slope = [&](size_t index)
			{
				const size_t before = index > 0 ? index - 1 : 0, after = Min(index + 1, points.size() - 1);
				return (points[after] - points[before]) / Max(1e-6, stations[after] - stations[before]) * span;
			};
			const double t2 = t * t, t3 = t2 * t;
			return points[i - 1] * (2 * t3 - 3 * t2 + 1) + slope(i - 1) * (t3 - 2 * t2 + t) + points[i] * (3 * t2 - 2 * t3) + slope(i) * (t3 - t2);
		}
		[[nodiscard]] double height(double station) const
		{
			const size_t i = segmentAt(station);
			const double span = Max(1e-6, stations[i] - stations[i - 1]);
			return Math::Lerp(heights[i - 1], heights[i], Clamp((station - stations[i - 1]) / span, 0.0, 1.0));
		}
		[[nodiscard]] Vec2 tangent(double station) const
		{
			const double from = Clamp(station - 30, 0.0, length()), to = Clamp(station + 30, 0.0, length());
			const Vec2 direction = at(to) - at(from);
			return direction.lengthSq() > 1e-9 ? direction.normalized() : Vec2{ 1, 0 };
		}
		/// @brief 最寄りの標本の station と水平距離。
		[[nodiscard]] std::pair<double, double> nearest(Vec2 point) const
		{
			double best = Math::Inf, station = 0;
			for (size_t i = 0; i < points.size(); ++i)
			{
				const double distance = points[i].distanceFromSq(point);
				if (distance < best) { best = distance; station = stations[i]; }
			}
			return { station, std::sqrt(best) };
		}
		/// @brief 近傍標本から線形へ投影し、横断位置での高さを測る。
		[[nodiscard]] double projectedStation(Vec2 point) const
		{
			double station = nearest(point).first;
			for (int i = 0; i < 2; ++i)
			{
				station = Clamp(station + (point - at(station)).dot(tangent(station)), 0.0, length());
			}
			return station;
		}

		void measure()
		{
			stations.resize(points.size());
			double total = 0;
			for (size_t i = 0; i < points.size(); ++i)
			{
				if (i > 0) { total += points[i].distanceFrom(points[i - 1]); }
				stations[i] = total;
			}
		}
	};

	/// @brief 地区と既存道路への近接費用。探索セルごとに地区を総当たりしないよう格子へ焼き込む。
	class AvoidanceGrid
	{
	public:
		AvoidanceGrid(const Array<Settlement>& towns, const RoadNetwork& roads)
		{
			m_cell = settings().expressway_routingCell;
			m_size = static_cast<int>(Ceil(WORLD_SIZE / m_cell)) + 1;
			m_cost.assign(static_cast<size_t>(m_size) * m_size, 1.0f);
			for (const auto& town : towns)
			{
				const double clearance = settings().expressway_settlementClearance;
				const auto& footprint = town.plan.footprint;
				const double radius = footprint.empty() ? town.radius + clearance : town.plan.halfExtent.length() + clearance;
				const int x0 = Max(0, static_cast<int>((town.center.x - radius) / m_cell)), x1 = Min(m_size - 1, static_cast<int>((town.center.x + radius) / m_cell));
				const int z0 = Max(0, static_cast<int>((town.center.y - radius) / m_cell)), z1 = Min(m_size - 1, static_cast<int>((town.center.y + radius) / m_cell));
				for (int z = z0; z <= z1; ++z) for (int x = x0; x <= x1; ++x)
				{
					const Vec2 offset = Vec2{ (x + .5) * m_cell, (z + .5) * m_cell } - town.center;
					if (!footprint.empty())
					{
						// 市街地の中は一様に避け、縁から離れるほど費用を下げる。
						const Vec2 local{ offset.dot(town.gridAxisX), offset.dot(town.gridAxisZ) };
						const Vec2 beyond{ Max(0.0, Abs(local.x) - town.plan.halfExtent.x), Max(0.0, Abs(local.y) - town.plan.halfExtent.y) };
						const double outside = Max(0.0, -footprint.outlineDistance(local)) + beyond.length();
						m_cost[z * m_size + x] += static_cast<float>(settings().expressway_settlementPenalty * Max(0.0, 1 - outside / clearance));
						continue;
					}
					const double distance = offset.length();
					if (distance >= radius) { continue; }
					m_cost[z * m_size + x] += static_cast<float>(settings().expressway_settlementPenalty * (1 - Square(distance / radius)));
				}
			}
			// 一般道に沿う区間は IC 以外で道路を並走させない。横断する 1 セルの費用は小さい。
			for (const auto& edge : roads.edges())
			{
				if (edge.id < 0 || !edge.hasRoadLanes()) { continue; }
				const auto curve = roads.getBezier(edge.id); if (!curve) { continue; }
				for (float arc = 0; arc <= curve->totalLength; arc += static_cast<float>(m_cell * .5))
				{
					const Vec3 p = curve->positionAt(arc);
					const int x = static_cast<int>(p.x / m_cell), z = static_cast<int>(p.z / m_cell);
					if (x < 0 || z < 0 || x >= m_size || z >= m_size) { continue; }
					auto& value = m_cost[z * m_size + x];
					value = Max(value, static_cast<float>(settings().expressway_roadParallelPenalty));
				}
			}
		}
		[[nodiscard]] double at(Vec2 point) const
		{
			const int x = Clamp(static_cast<int>(point.x / m_cell), 0, m_size - 1), z = Clamp(static_cast<int>(point.y / m_cell), 0, m_size - 1);
			return m_cost[z * m_size + x];
		}
	private:
		double m_cell = 100;
		int m_size = 1;
		Array<float> m_cost;
	};

	/// @brief トンネル区間の費用倍率。鉄道（複線）の費用を基準に、片側の車線数が増えるほど掘る断面が広がって高くなる。
	/// @details 断面積は幅のおよそ 1.5 乗で増えるとみなし、片側 2 車線で expressway_tunnelCostScale 倍。
	double tunnelCostScale()
	{
		const auto& c = settings();
		return c.expressway_tunnelCostScale * Pow(Max(1, c.expressway_lanesPerDirection) / 2.0, 1.5);
	}

	/// @brief 高架区間の費用倍率。鉄道（複線）の費用を基準に、片側の車線数に比例して床版・橋脚が広くなって高くなる。
	/// @details 片側 2 車線で expressway_viaductCostScale 倍。
	double viaductCostScale()
	{
		const auto& c = settings();
		return c.expressway_viaductCostScale * Max(1, c.expressway_lanesPerDirection) / 2.0;
	}

	/// @brief これより深い海は、ほかに経路がないときだけ橋で渡る [m]。
	constexpr double kOrdinaryBridgeDepth = 30;

	/// @brief 鉄道と同じ地形回廊探索。地区・既存道路の近接費用を掛ける。
	Array<Vec2> searchCorridor(const World& world, const AvoidanceGrid& avoid, Vec2 from, Vec2 to)
	{
		const double margin = settings().expressway_corridorMargin;
		const float cell = settings().expressway_routingCell;
		const Vec2 lower{ Max(0.0, Min(from.x, to.x) - margin), Max(0.0, Min(from.y, to.y) - margin) };
		const Vec2 upper{ Min(static_cast<double>(WORLD_SIZE), Max(from.x, to.x) + margin), Min(static_cast<double>(WORLD_SIZE), Max(from.y, to.y) + margin) };
		const double fromHeight = groundAt(world, from), toHeight = groundAt(world, to);
		const Vec2 delta = to - from;
		RoadPathfinder finder;
		finder.setRailwayRouting(true);
		finder.setRoadType(RoadType::Expressway);
		finder.setConstructionCost([&](Vec2 point, double ground)
		{
			const double t = Clamp((point - from).dot(delta) / Max(1.0, delta.lengthSq()), 0.0, 1.0);
			// 深い海は、どうしても避けられないときだけ通る。
			constexpr double kDeepSeaPenalty = 50;
			const double sea = -ground > kOrdinaryBridgeDepth ? kDeepSeaPenalty : 1;
			return sea * (1 + RailCostProfile::unitCost(Math::Lerp(fromHeight, toHeight, t) - ground, tunnelCostScale(), viaductCostScale()) * settings().expressway_terrainCostWeight) * avoid.at(point);
		});
		finder.setup(world, lower, Max(2, static_cast<int>((upper.x - lower.x) / cell)), Max(2, static_cast<int>((upper.y - lower.y) / cell)), cell);
		const auto path = finder.findPath(finder.worldToGrid(static_cast<float>(from.x), static_cast<float>(from.y)),
			finder.worldToGrid(static_cast<float>(to.x), static_cast<float>(to.y)));
		Array<Vec2> result;
		for (const auto& point : finder.samplePath(path, 2)) { result << flat(point); }
		if (result.size() < 2) { return {}; }
		result.front() = from; result.back() = to;
		return result;
	}

	/// @brief 粗い回廊を等間隔の標本へ直し、最小半径を満たすまで内側の点だけ均す。
	Optional<Line> shapeLine(Array<Vec2> coarse)
	{
		const auto& c = settings();
		Array<Vec2> unique;
		for (const auto& point : coarse) { if (unique.isEmpty() || unique.back().distanceFrom(point) > 1) { unique << point; } }
		coarse = std::move(unique);
		if (coarse.size() < 2) { return none; }
		for (int pass = 0; pass < c.expressway_smoothingPasses; ++pass)
		{
			auto next = coarse;
			for (size_t i = 1; i + 1 < coarse.size(); ++i) { next[i] = coarse[i] * .5 + (coarse[i - 1] + coarse[i + 1]) * .25; }
			coarse = std::move(next);
		}
		const auto resample = [&](const Array<Vec2>& source)
		{
			Array<Vec3> raised;
			for (const auto& point : source) { raised << lift(point, 0); }
			const auto curves = RoadAlignment::fit(raised);
			Array<Vec2> dense;
			for (const auto& curve : curves)
			{
				const int count = Max(1, static_cast<int>(Ceil(curve.totalLength / c.expressway_profileSampleLength)));
				for (int i = 0; i < count; ++i) { dense << flat(curve.positionAt(curve.totalLength * i / count)); }
			}
			dense << source.back();
			return dense;
		};
		Line line;
		line.points = resample(coarse);
		if (line.points.size() < 3) { return none; }
		// 3 点の外接円で半径を見積もり、最小曲線半径を割る点の前後だけを繰り返し均す。
		// 全体を均すと緩い曲線まで中へ寄るため、急な箇所の周囲（半径の半分の幅）に限る。
		{
			const double target = c.expressway_minimumRadius * 1.15;
			const int window = Max(2, static_cast<int>(Ceil(c.expressway_minimumRadius * .5 / c.expressway_profileSampleLength)));
			// 折れ線を弧長で等間隔（profileSampleLength）に取り直す。端点は保つ。
			const auto uniform = [&](const Array<Vec2>& source)
			{
				double total = 0;
				for (size_t i = 1; i < source.size(); ++i) { total += source[i].distanceFrom(source[i - 1]); }
				const int segments = Max(2, static_cast<int>(Math::Round(total / c.expressway_profileSampleLength)));
				const double step = total / segments;
				Array<Vec2> result{ source.front() };
				double walked = 0, next = step;
				for (size_t i = 1; i < source.size(); ++i)
				{
					const double piece = source[i].distanceFrom(source[i - 1]);
					while (piece > 1e-9 && next <= walked + piece && static_cast<int>(result.size()) < segments)
					{
						result << source[i - 1].lerp(source[i], (next - walked) / piece);
						next += step;
					}
					walked += piece;
				}
				result << source.back();
				return result;
			};
			const auto circumradius = [](Vec2 a, Vec2 b, Vec2 d)
			{
				const double cross = Abs((b - a).x * (d - a).y - (b - a).y * (d - a).x);
				return cross < 1e-9 ? Math::Inf : a.distanceFrom(b) * b.distanceFrom(d) * d.distanceFrom(a) / (2 * cross);
			};
			for (int pass = 0; pass < c.expressway_radiusPasses * 20; ++pass)
			{
				const size_t count = line.points.size();
				Array<bool> marked(count, false);
				bool tight = false;
				for (size_t i = 1; i + 1 < count; ++i)
				{
					// 3 点おきに測り、標本間隔の細かな揺れを曲率と取り違えない。
					const size_t lo = i >= 3 ? i - 3 : 0, hi = Min(count - 1, i + 3);
					if (circumradius(line.points[lo], line.points[i], line.points[hi]) >= target) { continue; }
					tight = true;
					// 均しても残る急曲線（通過点での折り返しなど）は、均す幅を広げて角を大きく丸める。
					const size_t reach = static_cast<size_t>(window) * (1 + static_cast<size_t>(pass) / 30);
					for (size_t j = (i > reach ? i - reach : 1); j <= Min(count - 2, i + reach); ++j) { marked[j] = true; }
				}
				if (!tight) { DBG_LOG(U"[ExpresswayCurve] smoothed passes={}"_fmt(pass)); break; }
				if (pass + 1 == c.expressway_radiusPasses * 20)
				{
					double worst = Math::Inf; Vec2 at; size_t worstIndex = 0;
					for (size_t i = 3; i + 3 < count; ++i) { const double r = circumradius(line.points[i - 3], line.points[i], line.points[i + 3]); if (r < worst) { worst = r; at = line.points[i]; worstIndex = i; } }
					DBG_LOG(U"[ExpresswayCurve] unresolved passes={} radius={:.0f} at={} index={}/{}"_fmt(pass + 1, worst, at, worstIndex, count));
				}
				auto softened = line.points;
				for (size_t i = 1; i + 1 < count; ++i)
				{
					if (!marked[i]) { continue; }
					// 離れた点どうしの中点へ寄せると、曲がりが速く広い範囲へ分散する。
					const size_t k = Min<size_t>({ 1 + static_cast<size_t>(pass) / 40, i, count - 1 - i });
					softened[i] = line.points[i].lerp((line.points[i - k] + line.points[i + k]) * .5, .5);
				}
				line.points = std::move(softened);
				// 均すと曲線の内側へ点が寄って間隔が縮み、同じ点数の幅が短くなる。定期的に等間隔へ戻す。
				if (pass % 8 == 7) { line.points = uniform(line.points); }
			}
		}
		for (int pass = 0; pass < c.expressway_radiusPasses; ++pass)
		{
			Array<Vec3> raised;
			for (const auto& point : line.points) { raised << lift(point, 0); }
			const auto curves = RoadAlignment::fit(raised);
			if (curves.size() + 1 != raised.size()) { return none; }
			bool tight = false;
			for (const auto& curve : curves) { tight |= curve.minimumHorizontalRadius() < c.expressway_minimumRadius * 1.02; }
			if (!tight) { break; }
			auto softened = line.points;
			for (size_t i = 1; i + 1 < line.points.size(); ++i)
			{
				softened[i] = line.points[i].lerp((line.points[i - 1] + line.points[i + 1]) * .5, .45);
			}
			line.points = std::move(softened);
		}
		line.measure();
		return line;
	}

	/// @brief 地図端の端点を置く内側距離。外部接続の判定（RoadNetwork::isBorderNode 相当）に収まる値。
	double borderInset() { return settings().network_borderInset + 20; }

	/// @brief 地図端から内側へ入ってすぐ急斜面・深い谷に当たらないか。当たる端点は縦断（最急勾配＋トンネルの土被り・高架の高さ）が成立しにくい。
	bool gentleBorderApproach(const World& world, Vec2 candidate, Vec2 inward)
	{
		const double edge = groundAt(world, candidate);
		const double cover = settings().expressway_maximumTunnelDepth * .6, viaduct = settings().expressway_maximumViaductHeight;
		for (double distance = 200; distance <= 3000; distance += 200)
		{
			const double rise = groundAt(world, candidate + inward * distance) - edge, allowance = settings().expressway_maximumGrade * distance;
			if (rise > allowance + cover || -rise > allowance + viaduct * 2) { return false; }
		}
		return true;
	}

	/// @brief 地図の外周から、from より direction 側にある低い陸地の端点を探す。延長線の近くに使える端点がないときに使う。
	Optional<Vec2> lowlandBorder(const World& world, Vec2 from, Vec2 direction)
	{
		const double inset = borderInset(), origin = groundAt(world, from);
		Optional<Vec2> best; double bestScore = Math::Inf;
		for (double along = inset; along <= WORLD_SIZE - inset; along += 250)
		{
			for (const auto& [point, inward] : { std::pair{ Vec2{ inset, along }, Vec2{ 1, 0 } }, std::pair{ Vec2{ WORLD_SIZE - inset, along }, Vec2{ -1, 0 } },
				std::pair{ Vec2{ along, inset }, Vec2{ 0, 1 } }, std::pair{ Vec2{ along, WORLD_SIZE - inset }, Vec2{ 0, -1 } } })
			{
				const Vec2 offset = point - from;
				const double distance = offset.length();
				// 進行方向から ±75° 以内の地図端だけを使い、線形が折り返さないようにする。
				if (distance < 2000 || offset.dot(direction) < distance * .26) { continue; }
				if (!landAt(world, point) || !landAt(world, point + inward * 200) || !gentleBorderApproach(world, point, inward)) { continue; }
				const double rise = Abs(groundAt(world, point) - origin);
				const double score = distance + rise * 60;
				if (score < bestScore) { bestScore = score; best = point; }
			}
		}
		return best;
	}

	/// @brief 地図端の陸地を、方向の延長線から近い順に探す。
	/// @param relax 0: 設定どおり。1: 地図端の全長を探し、高低差の上限を 4 倍に緩める。2: 高低差を問わない。
	Optional<Vec2> borderLanding(const World& world, Vec2 from, Vec2 direction, int relax = 0)
	{
		const double inset = borderInset();
		const double searchDistance = relax == 0 ? settings().expressway_borderSearchDistance : static_cast<double>(WORLD_SIZE);
		const double maximumRise = relax == 0 ? settings().expressway_borderMaximumRise : relax == 1 ? settings().expressway_borderMaximumRise * 4 : Math::Inf;
		double reach = Math::Inf;
		for (const auto& [axis, bound] : { std::pair{ direction.x, direction.x > 0 ? WORLD_SIZE - inset - from.x : inset - from.x },
			std::pair{ direction.y, direction.y > 0 ? WORLD_SIZE - inset - from.y : inset - from.y } })
		{
			if (Abs(axis) > 1e-6) { reach = Min(reach, bound / axis); }
		}
		if (!std::isfinite(reach) || reach <= 0) { return none; }
		const Vec2 hit = from + direction * reach;
		// 境界線に沿って左右へ探し、海に落ちる端点を避ける。
		const bool vertical = Abs(hit.x - inset) < 1 || Abs(hit.x - (WORLD_SIZE - inset)) < 1;
		const Vec2 along = vertical ? Vec2{ 0, 1 } : Vec2{ 1, 0 };
		// 山の上で地図端に抜けると縦断が成立しないため、出発地との高低差が小さい陸地を選ぶ。
		const double origin = groundAt(world, from);
		Optional<Vec2> best; double bestScore = Math::Inf;
		const auto gentleApproach = [&](Vec2 candidate) { return relax >= 2 || gentleBorderApproach(world, candidate, -direction); };
		for (double offset = 0; offset <= searchDistance; offset += 250)
		{
			for (const double sign : { 1.0, -1.0 })
			{
				const Vec2 candidate = hit + along * offset * sign;
				if (insideWorld(candidate, inset - 1) && landAt(world, candidate) && (relax >= 2 || landAt(world, candidate - direction * 200)) && gentleApproach(candidate))
				{
					const double rise = Abs(groundAt(world, candidate) - origin);
					const double score = offset + rise * 40;
					if (rise < maximumRise && score < bestScore) { bestScore = score; best = candidate; }
				}
				if (offset == 0) { break; }
			}
		}
		return best;
	}

	/// @brief 本線の端点を必ず地図端に置く。向きを ±30°刻みで振り、それでもなければ条件を段階的に緩める。
	/// @details どの陸地も見つからなければ延長線と地図端の交点（海上なら橋）を返す。
	Vec2 borderEndpoint(const World& world, Vec2 from, Vec2 direction, int firstRelax)
	{
		for (int relax = Clamp(firstRelax, 0, 2); relax <= 2; ++relax)
		{
			// 高低差の小さい地図端を優先する（山の上の地図端に抜けると縦断が成立しにくい）。
			for (const double degrees : { 0.0, 30.0, -30.0, 60.0, -60.0, 90.0, -90.0 })
			{
				const double angle = Math::ToRadians(degrees);
				const Vec2 turned{ direction.x * Cos(angle) - direction.y * Sin(angle), direction.x * Sin(angle) + direction.y * Cos(angle) };
				if (const auto border = borderLanding(world, from, turned.normalized(), relax))
				{
					if (relax > 0 || degrees != 0) { DBG_LOG(U"[ExpresswayBorder] relaxed level={} turnDegrees={:.0f} point=({:.0f},{:.0f})"_fmt(relax, degrees, border->x, border->y)); }
					return *border;
				}
			}
			if (relax == 0)
			{
				if (const auto border = lowlandBorder(world, from, direction))
				{
					DBG_LOG(U"[ExpresswayBorder] lowland point=({:.0f},{:.0f})"_fmt(border->x, border->y));
					return *border;
				}
			}
		}
		const double inset = borderInset();
		double reach = Math::Inf;
		if (Abs(direction.x) > 1e-6) { reach = Min(reach, ((direction.x > 0 ? WORLD_SIZE - inset : inset) - from.x) / direction.x); }
		if (Abs(direction.y) > 1e-6) { reach = Min(reach, ((direction.y > 0 ? WORLD_SIZE - inset : inset) - from.y) / direction.y); }
		const Vec2 hit = from + direction * (std::isfinite(reach) ? Max(0.0, reach) : 0.0);
		DBG_LOG(U"[ExpresswayBorder] fallback=extension point=({:.0f},{:.0f})"_fmt(hit.x, hit.y));
		return Vec2{ Clamp(hit.x, inset, WORLD_SIZE - inset), Clamp(hit.y, inset, WORLD_SIZE - inset) };
	}

	/// @brief 分離した上下線の中心高から片側車道までの高低差。支線の先で同じ高さへ戻す。
	double splitOffset(double station, double separation)
	{
		return separation * .5 * Max(0.0, 1 - station / Max(100.0, settings().expressway_junctionSplitLength));
	}

	/// @brief 本線は分合流位置でも地形と交差道路の制約から縦断を選ぶ。支線の入口だけ上下線の高低差を見込む。
	bool solveProfile(Line& line, const World& world, const TransportClearance& crossings, double start, double end,
		double grade, double separation = 0)
	{
		const auto& c = settings();
		const double margin = ExpresswayCrossSection::carriagewayOffset() + c.expressway_laneWidth * c.expressway_lanesPerDirection * .5 + c.expressway_outerShoulder;
		Array<RailCostProfile::Sample> samples;
		for (size_t i = 0; i < line.points.size(); ++i)
		{
			const Vec2 position = line.points[i];
			const double ground = groundAt(world, position), station = line.stations[i];
			double minimum = Max(c.railway_minimumAltitude, ground - c.expressway_maximumTunnelDepth * line.structureScale), maximum = ground + c.expressway_maximumViaductHeight * line.viaductScale;
			// 海や川の橋は、水底ではなく水面からの高さで制限する。
			const double surface = world.waterPlanningHeight(position.x, position.y);
			if (surface > ground) { maximum = Max(maximum, surface + c.expressway_maximumViaductHeight * line.viaductScale); }
			double roadClearance = -1e9, underpass = 1e9;
			const Vec2 side = rightOf(line.tangent(station));
			for (const double lateral : { -margin, 0.0, margin })
			{
				const Vec2 around = position + side * lateral;
				const double terrain = groundAt(world, around), water = world.waterPlanningHeight(around.x, around.y);
				const auto corridor = crossings.interval(around, c.expressway_roadClearanceMargin + 4);
				roadClearance = Max(roadClearance, corridor.second + c.expressway_roadClearanceMargin);
				underpass = Min(underpass, corridor.first - c.expressway_roadClearanceMargin);
				if (terrain < water + 1) { roadClearance = Max(roadClearance, water + c.expressway_waterClearance); underpass = Min(underpass, terrain - c.expressway_waterTunnelCover); }
			}
			// 標本の間を横切る細い道も拾う。隣の標本との中間まで 10m おきに調べ、近い側の標本の離隔に含める。
			const double before = i > 0 ? (station - line.stations[i - 1]) * .5 : 0, after = i + 1 < line.points.size() ? (line.stations[i + 1] - station) * .5 : 0;
			for (double along = -before; along <= after; along += 10)
			{
				const Vec2 center = line.at(station + along);
				for (const double lateral : { -margin, 0.0, margin })
				{
					const auto corridor = crossings.interval(center + side * lateral, c.expressway_roadClearanceMargin);
					roadClearance = Max(roadClearance, corridor.second + c.expressway_roadClearanceMargin);
					underpass = Min(underpass, corridor.first - c.expressway_roadClearanceMargin);
				}
			}
			const double reserve = Abs(splitOffset(station, separation));
			if (minimum + reserve > maximum - reserve) { return false; }
			samples << RailCostProfile::Sample{ position, ground, minimum + reserve, maximum - reserve,
				roadClearance + reserve, underpass - reserve };
		}
		// 地図端・JCT の端点が既存道路の上下離隔帯に入るときは、道路を跨ぐ高さへ上げる。
		const auto clearEndpoint = [](const RailCostProfile::Sample& sample, double height)
		{
			return height > sample.underpass && height < sample.roadClearance ? std::ceil(sample.roadClearance) + .5 : height;
		};
		if (separation == 0) { start = clearEndpoint(samples.front(), start); }
		end = clearEndpoint(samples.back(), end);
		// 端点のすぐ先で川や道路を跨ぐ必要があり、最急勾配でも間に合わないときは端点を持ち上げる。
		const auto approachEndpoint = [&](bool front, double height)
		{
			const double origin = front ? line.stations.front() : line.stations.back();
			for (size_t k = 0; k < samples.size(); ++k)
			{
				const size_t i = front ? k : samples.size() - 1 - k;
				const double distance = Abs(line.stations[i] - origin);
				if (distance > 600) { break; }
				const auto& sample = samples[i];
				// 谷の深い地図端では、最大土被り・最大橋脚高の範囲へ最急勾配で届く高さまで端点を寄せる。
				height = Clamp(height, sample.minimum - grade * distance, sample.maximum + grade * distance);
				if (sample.roadClearance < -1e8 || sample.underpass >= height - grade * distance) { continue; }
				height = Max(height, std::ceil(sample.roadClearance - grade * distance) + .5);
			}
			return height;
		};
		if (separation == 0) { start = approachEndpoint(true, start); }
		else
		{
			const auto& first = samples.front();
			if (start < first.minimum || start > first.maximum || (start > first.underpass && start < first.roadClearance)) { return false; }
		}
		end = approachEndpoint(false, end);
		auto profile = RailCostProfile::solve(samples, start, end, grade, {}, tunnelCostScale(), viaductCostScale());
		// 終点近くの立体交差を量子化した縦断で越えきれないときは、地図端側の終点を少しずつ上げて解き直す（起点は JCT の高さに固定されることがある）。
		for (const double raise : { 1.0, 2.0, 4.0, 8.0 })
		{
			if (profile.feasible) { break; }
			profile = RailCostProfile::solve(samples, start, Min(end + raise, samples.back().maximum), grade, {}, tunnelCostScale(), viaductCostScale());
		}
		// 最後の計画（土被りの上限なし）では、地図端の端点の高さも固定しない。地図外へは高架・トンネルのまま抜けてよい。
		if (!profile.feasible && line.structureScale >= 100)
		{
			// 元の高さ（地盤）に近い順に試し、地図端で地表に近い高さを優先する。
			const auto heightsOf = [](const RailCostProfile::Sample& sample, double preferred)
			{
				Array<double> heights;
				for (int k = 0; k <= 8; ++k) { heights << Math::Lerp(sample.minimum, sample.maximum, k / 8.0); }
				heights.sort_by([&](double a, double b) { return Abs(a - preferred) < Abs(b - preferred); });
				return heights;
			};
			for (const double height : heightsOf(samples.back(), end))
			{
				if (profile.feasible) { break; }
				profile = RailCostProfile::solve(samples, start, height, grade, {}, tunnelCostScale(), viaductCostScale());
			}
			for (const double height : heightsOf(samples.front(), start))
			{
				if (profile.feasible) { break; }
				profile = RailCostProfile::solve(samples, height, end, grade, {}, tunnelCostScale(), viaductCostScale());
			}
			if (profile.feasible) { DBG_LOG(U"[ExpresswayProfile] solved with a free map-edge height start={:.1f} end={:.1f}"_fmt(profile.heights.front(), profile.heights.back())); }
		}
		if (!profile.feasible)
		{
			// 診断: 離隔帯を無視しても、始点から最急勾配で届く高さが地盤の上下限（トンネル土被り・高架高さ）と交わらなくなる標本。
			double low = Min(start, end), high = Max(start, end);
			for (const auto& sample : samples) { low = Min(low, sample.minimum); high = Max(high, sample.maximum); }
			String limit = U"none";
			double lo = start, hi = start;
			for (size_t i = 1; i < samples.size(); ++i)
			{
				const double run = samples[i].position.distanceFrom(samples[i - 1].position);
				lo = Max(lo - run * grade, samples[i].minimum); hi = Min(hi + run * grade, samples[i].maximum);
				if (lo <= hi) { continue; }
				limit = U"station={:.0f} at=({:.0f},{:.0f}) ground={:.1f} band=({:.1f},{:.1f})"_fmt(
					line.stations[i], samples[i].position.x, samples[i].position.y, samples[i].ground, samples[i].minimum, samples[i].maximum);
				break;
			}
			if (limit == U"none" && (end < lo - 1 || end > hi + 1)) { limit = U"end={:.1f} reachable=({:.1f},{:.1f})"_fmt(end, lo, hi); }
			DBG_LOG(U"[ExpresswayProfile] infeasible start={:.1f} end={:.1f} samples={} heightRange=({:.0f},{:.0f}) gradeLimit={}"_fmt(start, end, samples.size(), low, high, limit));
			return false;
		}
		line.heights = profile.heights;
		return true;
	}

	/// @brief 片側車道。station は中心線上の値で、配列は走行順。
	struct Carriageway
	{
		Array<double> stations;
		Array<int> nodes;
		Array<int> edges;
		Array<double> arcs; ///< 各ノードまでの走行距離
		Array<int> phones;  ///< 非常電話を置くエッジ
		int side = 1;       ///< +1: station 増加方向（中心線の左側）、-1: 逆方向（右側）

		[[nodiscard]] int indexAt(double station) const
		{
			for (size_t i = 0; i < stations.size(); ++i) { if (Abs(stations[i] - station) < .5) { return static_cast<int>(i); } }
			return -1;
		}
		[[nodiscard]] int nodeAt(double station) const { const int i = indexAt(station); return i < 0 ? -1 : nodes[i]; }
	};

	using HeightOffset = std::function<double(double)>;

	Vec3 carriagewayPoint(const Line& line, double station, int side, const HeightOffset& offset)
	{
		const Vec2 center = line.at(station), right = rightOf(line.tangent(station));
		const double lateral = -side * ExpresswayCrossSection::carriagewayOffset();
		return lift(center + right * lateral, line.height(station) + (offset ? offset(station) : 0.0));
	}

	/// @brief ノードを置く station。IC・JCT の分合流点は必ずノードにする。
	/// @param crossings 既定の節点だけでは交差部の計画高を再現できない場合に節点を追加する位置。
	/// @param optional 置けるなら置く節点（変速車線の始終点）。他の節点から kMinimumGap 未満なら省き、短い区間で曲率が跳ねるのを防ぐ。
	Array<double> nodeStations(const Line& line, Array<double> forced, Array<double> optional, const Array<double>& crossings)
	{
		constexpr double kMinimumGap = 40;
		const double spacing = settings().expressway_nodeSpacing, total = line.length();
		forced.remove_if([&](double s) { return s <= 1 || s >= total - 1; });
		Array<double> result{ 0.0, total };
		result.append(forced);
		optional.sort();
		for (const double s : optional)
		{
			if (s <= kMinimumGap || s >= total - kMinimumGap || result.any([&](double f) { return Abs(f - s) < kMinimumGap; })) { continue; }
			result << s;
		}
		forced = result;
		for (double s = spacing; s < total - spacing * .4; s += spacing)
		{
			if (forced.any([&](double f) { return Abs(f - s) < spacing * .3; })) { continue; }
			result << s;
		}
		result.sort();
		Array<double> unique;
		for (const double s : result) { if (unique.isEmpty() || s - unique.back() > 5) { unique << s; } }
		// 交差位置の設計高が既存の節点間の補間で再現できるときは、本線の区間を分けない。
		constexpr double kHeightTolerance = .05;
		for (const double station : crossings)
		{
			const auto after = std::lower_bound(unique.begin(), unique.end(), station);
			if (after == unique.begin() || after == unique.end()) { continue; }
			const double a = *(after - 1), b = *after;
			if (Min(station - a, b - station) < kMinimumGap) { continue; }
			const double height = Math::Lerp(line.height(a), line.height(b), (station - a) / (b - a));
			if (Abs(height - line.height(station)) > kHeightTolerance) { unique.insert(after, station); }
		}
		return unique;
	}

	/// @brief 道路網へ追加したエッジを供用状態の自動車専用道として整える。
	void finishEdge(RoadNetwork& roads, const World& world, int id, const std::function<void(RoadEdge&)>& section)
	{
		auto* edge = roads.getEdge(id);
		edge->designGrade = true;
		edge->edgeState = EdgeState::Open;
		edge->length = roads.getBezier(id)->totalLength;
		roads.updateEdgeElevation(id, world);
		section(*roads.getEdge(id));
		roads.rebuildNodeConnectivity(edge->nodeA, edge->nodeB);
	}

	Optional<Carriageway> buildCarriageway(RoadNetwork& roads, const World& world, const Line& line, const Array<double>& stations,
		int side, const HeightOffset& offset, Array<int>& created, bool startBorder, bool endBorder)
	{
		Carriageway result;
		result.side = side;
		result.stations = stations;
		if (side < 0) { result.stations.reverse(); }
		Array<Vec3> points;
		for (const double s : result.stations) { points << carriagewayPoint(line, s, side, offset); }
		// 外部接続は探索用の陸側余白を抜け、各車道の接線上で地図の縁まで走れるようにする。
		const auto extend = [&](Vec3& p, Vec2 direction)
		{
			double reach = Math::Inf;
			for (const auto& [axis, d] : { std::pair{p.x, direction.x}, std::pair{p.z, direction.y} })
			{
				if (Abs(d) > 1e-6) { reach = Min(reach, ((d > 0 ? WORLD_SIZE - .01 : .01) - axis) / d); }
			}
			if (reach > 0 && reach <= settings().expressway_nodeSpacing*.5)
			{
				p = lift(flat(p) + direction*reach, p.y);
			}
		};
		if (startBorder) { extend(side > 0 ? points.front() : points.back(), -line.tangent(0)); }
		if (endBorder) { extend(side > 0 ? points.back() : points.front(), line.tangent(line.length())); }
		// 接線は隣の節点ではなく中心線の向きから取る。IC の分合流点で節点の間隔が不揃いでも曲率が跳ねない。
		Array<CubicBezier> curves;
		for (size_t i = 0; i + 1 < points.size(); ++i)
		{
			const Vec3 a = points[i], b = points[i + 1];
			const Vec2 span = flat(b - a);
			if (span.lengthSq() < 1e-6) { return none; }
			const Vec2 ta = line.tangent(result.stations[i]) * side, tb = line.tangent(result.stations[i + 1]) * side;
			const double arm = span.length() / 3;
			const auto height = [&](Vec2 p) { return a.y + (b.y - a.y) * (p - flat(a)).dot(span) / span.lengthSq(); };
			const Vec2 first = flat(a) + ta * arm, second = flat(b) - tb * arm;
			curves << CubicBezier{ a, lift(first, height(first)), lift(second, height(second)), b };
		}
		for (const auto& point : points) { result.nodes << roads.addNode(point, NodeType::Joint); }
		double arc = 0;
		result.arcs << 0.0;
		for (size_t i = 0; i < curves.size(); ++i)
		{
			const auto id = roads.addEdge(result.nodes[i], result.nodes[i + 1], curves[i].p1, curves[i].p2, RoadType::Expressway, 2);
			if (!id) { return none; }
			// 走行距離 1km の境界を含む区間に非常電話を置く。
			const double spacing = settings().expressway_emergencyPhoneSpacing;
			const bool phone = Floor((arc + curves[i].totalLength) / spacing) > Floor(arc / spacing);
			finishEdge(roads, world, *id, [phone](RoadEdge& edge) { ExpresswayCrossSection::applyCarriageway(edge, { .emergencyPhone = phone }); });
			if (phone) { result.phones << *id; }
			result.edges << *id; created << *id;
			arc += curves[i].totalLength; result.arcs << arc;
		}
		return result;
	}

	/// @brief 水平方向の接線から制御点を作る 1 本のランプ曲線。高さは制御点ごとに指定する。
	CubicBezier rampCurve(Vec3 from, Vec2 fromDirection, Vec3 to, Vec2 toDirection, double firstControlHeight, double secondControlHeight)
	{
		const double handle = flat(to - from).length() * .38;
		const Vec2 a = flat(from) + fromDirection.normalized() * handle, b = flat(to) - toDirection.normalized() * handle;
		return CubicBezier{ from, lift(a, firstControlHeight), lift(b, secondControlHeight), to };
	}

	double maximumGrade(const CubicBezier& curve)
	{
		double grade = 0;
		for (int i = 0; i <= 32; ++i)
		{
			const Vec3 t = curve.tangent(i / 32.0f);
			grade = Max(grade, Abs(t.y) / Max(1e-6, Vec2{ t.x, t.z }.length()));
		}
		return grade;
	}

	Optional<int> addRamp(RoadNetwork& roads, const World& world, int fromNode, int toNode, const CubicBezier& curve, float speed, Array<int>& created, int lanes = 1)
	{
		const auto id = roads.addEdge(fromNode, toNode, curve.p1, curve.p2, RoadType::Expressway, lanes);
		if (!id) { return none; }
		finishEdge(roads, world, *id, [speed, lanes](RoadEdge& edge) { ExpresswayCrossSection::applyRamp(edge, speed, lanes); });
		created << *id;
		return id;
	}

	/// @brief 文字だけの板（車間距離確認・道路情報板）。rows は文字と、板の高さに対する文字の高さ。
	int addTextPlate(RoadNetwork& roads, int edgeId, double arc, const Array<std::pair<String, double>>& rows, const ColorF& background, double width, double height)
	{
		const auto* edge = roads.getEdge(edgeId); if (!edge || rows.isEmpty()) { return -1; }
		const auto& c = settings();
		GuideSignPlacement sign;
		sign.parentEdgeId = edgeId;
		sign.nodeEndId = edge->nodeA;
		sign.arcOffset = static_cast<float>(arc);
		sign.lateralOffset = -(c.expressway_lanesPerDirection * c.expressway_laneWidth * .5f + c.expressway_outerShoulder + c.expressway_guardrailWidth + c.expressway_signLateralMargin);
		sign.autoGenerated = false;
		sign.bgColor = background;
		sign.showReading = false;
		sign.widthOverride = static_cast<float>(width);
		sign.heightOverride = static_cast<float>(height);
		double total = 0;
		for (const auto& row : rows) { total += row.second * 1.25; }
		double y = (1 - total) * .5;
		for (const auto& [text, size] : rows)
		{
			SignElement element;
			element.kind = SignElementKind::Text;
			element.text = text;
			element.posY = static_cast<float>(y + size * .625);
			element.scale = static_cast<float>(size / GuideSignLayout::DirectionArrow::UpTextH);
			sign.elements << element;
			y += size * 1.25;
		}
		return roads.addGuideSign(sign);
	}

	/// @brief 料金所の屋根の車線表示板（各レーンの進入側の幕板）。ETC 専用は紫、一般は緑、ETC/一般は左右に塗り分ける。
	/// @return 置いた板の数
	int addTollLaneSigns(RoadNetwork& roads, int boothsEdgeId)
	{
		const auto* edge = roads.getEdge(boothsEdgeId);
		if (!edge) { return 0; }
		using Toll = ExpresswayCrossSection::TollPlazaLayout;
		const ColorF purple{ 0.42, 0.20, 0.55, 1.0 }, green{ 0.0, 110.0 / 255.0, 74.0 / 255.0, 1.0 };
		int count = 0;
		for (const auto& lane : Toll::get().lanes)
		{
			GuideSignPlacement sign;
			sign.parentEdgeId = boothsEdgeId;
			sign.kind = GuideSignKind::DirectionDistance;
			// 進入側の屋根の端から数十 cm 手前（板は幕板の前面に付く）。
			const double face = lane.exit ? Toll::kCanopyAt - Toll::kCanopyLength * .5 : Toll::kSectionLength - Toll::kCanopyAt - Toll::kCanopyLength * .5;
			sign.nodeEndId = lane.exit ? edge->nodeA : edge->nodeB;
			sign.arcOffset = static_cast<float>(Max(0.0, face - .5 - (lane.exit ? edge->cutoffA : edge->cutoffB)));
			sign.lateralOffset = lane.left + lane.width * .5f;
			sign.autoGenerated = false;
			sign.overhead = true;
			sign.showReading = false;
			sign.widthOverride = 3.25f;
			sign.heightOverride = 1.05f;
			sign.bgColor = lane.kind == ExpresswayCrossSection::TollLaneKind::General ? green : purple;
			const auto panel = [&](float x, float width, StringView text, const ColorF& fill)
			{
				SignElement element;
				element.kind = SignElementKind::Panel;
				element.posX = x; element.posY = .5f; element.boxW = width; element.boxH = .92f;
				element.fill = fill; element.text = String{ text }; element.scale = .52f;
				sign.elements << element;
			};
			switch (lane.kind)
			{
			case ExpresswayCrossSection::TollLaneKind::EtcOnly: panel(.5f, .97f, U"ETC専用", purple); break;
			case ExpresswayCrossSection::TollLaneKind::General: panel(.5f, .97f, U"一般", green); break;
			case ExpresswayCrossSection::TollLaneKind::EtcGeneral: panel(.255f, .48f, U"ETC", purple); panel(.745f, .48f, U"一般", green); break;
			}
			count += roads.addGuideSign(sign) >= 0;
		}
		return count;
	}

	/// @brief 走行距離 arc の位置を含むエッジと、その中の距離。
	std::pair<int, double> locate(const Carriageway& road, double arc)
	{
		size_t edge = 0;
		while (edge + 1 < road.edges.size() && road.arcs[edge + 1] < arc) { ++edge; }
		return { road.edges[edge], arc - road.arcs[edge] };
	}

	/// @brief 道路情報板（黒地の文字表示板）。表示文は分岐名と位置から決める。
	int addInformationBoard(RoadNetwork& roads, const Carriageway& road, double arc, const String& name, const String& nextName, uint64 seed)
	{
		if (arc < 20) { return 0; }
		const auto [edge, local] = locate(road, arc);
		const uint64 hash = seed ^ (static_cast<uint64>(arc) * 0x9e3779b97f4a7c15ULL);
		const int kind = static_cast<int>(hash % 4);
		const String head = nextName.isEmpty() ? (name.ends_with(U"IC") ? U"{}出口"_fmt(name) : name) : U"{}－{}"_fmt(name, nextName);
		const String body = kind == 0 ? U"渋滞 {}km {}分"_fmt(2 + hash % 5, 8 + hash % 13)
			: kind == 1 ? U"事故 車線規制" : kind == 2 ? U"工事 車線規制" : U"雨 速度落とせ";
		const ColorF black{ .06, .06, .06, 1.0 };
		return addTextPlate(roads, edge, local, { { head, .26 }, { body, .26 } }, black, 4.6, 2.2) >= 0;
	}

	// ===== 高速道路の案内標識（NEXCO の様式） =====
	// 地は緑、文字・矢印・縁は白。出口番号と路線名は白地に緑文字の枠、路線番号（E○○）は緑地に白縁・白文字。
	// 並べ方は NEXCO 東日本「高速道路の案内標識と表示内容」（https://www.mlit.go.jp/road/ir/ir-council/numbering/pdf02/4.pdf）に合わせる。
	//   IC    : 2km（109: 番号・IC 名・距離）→ 1km・500m（110: 上段に行き先、下段に白地の番号と「出口 EXIT」・距離）
	//           → 減速車線の始まり（112: 下段に左上への矢印）→ 分岐点（113: 矢印と「出口 EXIT」、下に番号と IC 名）。
	//           どれも路側の 1 枚だけで、本線（直進）の方面は出さない。
	//   PA/SA : 3km（施設のマーク・名称・距離と、その次の休憩施設）→ 1km（116の2）→ 入口（116の3: 矢印）→ 分岐点（117-B: P と矢印）。
	//   JCT   : 2km（番号・名称・距離）→ 1km・500m・減速車線の始まり・分岐部。2km 以外は門型で、分岐先（左上の矢印）と本線（上の矢印）を並べる。
	// 寸法は漢字 60cm・ローマ字はその半分。

	constexpr ColorF kSignWhite{ 1, 1, 1, 1 };
	constexpr ColorF kSignGreen = kExpresswayGreen;  ///< 板面の緑

	/// @brief 地名と読み。
	struct SignPlace { String name; String reading; };

	/// @brief 路線（路線番号と路線名）。
	struct SignRoute { String number; String name; String reading; };

	/// @brief 板面をメートルで組み立て、最後に盤面に対する比へ直す。
	class BoardBuilder
	{
	public:
		explicit BoardBuilder(double height) : m_height(height) {}

		/// @brief 文字列の幅の見積り [m]（漢字は字高と同じ、英数字はその 6 割）。
		static double textWidth(StringView text, double h)
		{
			double width = 0;
			for (const char32 ch : text) { width += ch < 0x80 ? h * (ch == U' ' ? .3 : .6) : h; }
			return width;
		}

		/// @param align 0: x が左端、0.5: 中央、1: 右端。reading は地名の下に添える。
		/// @param ratio reading の字の大きさ（地名に対する比）。地名より長い読みは字幅を詰める。
		void text(double x, double y, double h, const String& text, const String& reading = U"", float align = 0, const ColorF& ink = kSignWhite, double ratio = kReadingRatio)
		{
			SignElement element;
			element.kind = SignElementKind::Text; element.text = text; element.reading = reading; element.ink = ink;
			element.posY = static_cast<float>(y / m_height);
			element.scale = static_cast<float>(h / (GuideSignLayout::DirectionArrow::UpTextH * m_height));
			element.align = align; element.boxH = static_cast<float>(ratio);
			m_items << Item{ element, x, reading.isEmpty() ? 0.0 : nameWidth(text, reading, h, ratio) };
		}

		static constexpr double kReadingRatio = .72; ///< ローマ字の字の大きさ（漢字に対する比。大文字の高さは漢字の約 6 割）

		/// @brief 地名とローマ字の欄の幅。長いローマ字は地名の 1.15 倍まで広げ、残りは字幅を詰める。
		static double nameWidth(StringView name, StringView reading, double h, double ratio = kReadingRatio)
		{
			constexpr double kSpread = 1.15, kNarrowest = .7;
			const double text = textWidth(name, h), below = textWidth(reading, h * ratio);
			return Max({ text, Min(below, text * kSpread), below * kNarrowest });
		}

		/// @brief 板。fill の alpha が 0 なら塗らない。round は角の丸み（短辺に対する比）。
		void panel(double cx, double cy, double w, double h, const String& text, const String& reading, double textHeight, const ColorF& fill, const ColorF& ink, double round = 0)
		{
			SignElement element;
			element.kind = SignElementKind::Panel; element.text = text; element.reading = reading;
			element.posY = static_cast<float>(cy / m_height); element.boxH = static_cast<float>(h / m_height);
			element.scale = static_cast<float>(textHeight / m_height); element.fill = fill; element.ink = ink; element.value = static_cast<float>(round);
			m_items << Item{ element, cx, w };
		}

		/// @brief 区分線（白の細い帯）。
		void rule(double x0, double x1, double y) { panel((x0 + x1) * .5, y, x1 - x0, .04, U"", U"", 0, kSignWhite, kSignWhite); }

		/// @brief 出口番号の枠（角のある白地に緑文字）。h は枠の高さ。幅を返す。
		double number(double x, double cy, const String& text, double h = .74)
		{
			const double w = numberWidth(text, h);
			panel(x + w * .5, cy, w, h, text, U"", h * .84, kSignWhite, kSignGreen);
			return w;
		}
		static double numberWidth(const String& text, double h = .74) { return Max(h * 1.55, textWidth(text, h * .84) + h * .35); }

		/// @brief 路線番号と路線名: 1 枚の白地に、緑の枠の番号と、緑文字の路線名・英字。幅を返す。
		double route(double x, double cy, const SignRoute& route, double h = .74)
		{
			const double badge = badgeWidth(route, h), name = routeNameWidth(route, h), margin = h * .1;
			panel(x + routeWidth(route, h) * .5, cy, routeWidth(route, h), h, U"", U"", 0, kSignWhite, kSignWhite);
			panel(x + margin + badge * .5, cy, badge, h * .76, route.number, U"", h * .64, kSignGreen, kSignWhite, .16);
			text(x + margin * 2 + badge + name * .5, cy - h * .16, h * .52, route.name, route.reading, .5f, kSignGreen, kRouteReadingRatio);
			return routeWidth(route, h);
		}
		static constexpr double kRouteReadingRatio = .5;
		static double badgeWidth(const SignRoute& route, double h) { return textWidth(route.number, h * .64) + h * .22; }
		static double routeNameWidth(const SignRoute& route, double h) { return nameWidth(route.name, route.reading, h * .52, kRouteReadingRatio); }
		static double routeWidth(const SignRoute& route, double h = .74) { return badgeWidth(route, h) + routeNameWidth(route, h) + h * .35; }

		/// @brief 距離（数字と、その 3/4 ほどの単位。下端をそろえる）。x は右端、h は数字の字の大きさ。幅を返す。
		double distance(double right, double cy, double metres, double h = .68)
		{
			constexpr double kUnit = .78, kCapital = .36; // 単位の比と、字の大きさに対する大文字の高さの半分
			const bool kilometres = metres >= 1000;
			const String value = kilometres ? Format(static_cast<int>(Math::Round(metres / 1000))) : Format(static_cast<int>(metres));
			const String unit = kilometres ? U"km" : U"m";
			const double unitWidth = textWidth(unit, h * kUnit) * (kilometres ? 1.15 : 1.3);
			text(right, cy + h * (1 - kUnit) * kCapital, h * kUnit, unit, U"", 1);
			text(right - unitWidth - h * .08, cy, h, value, U"", 1);
			return distanceWidth(value.size(), kilometres, h);
		}
		static double distanceWidth(size_t digits, bool kilometres, double h = .68) { return h * (digits * .6 + .08 + .78 * (kilometres ? 1.38 : .78)); }

		/// @param angle 0 = 上、正で時計回り [度]。x, y は矢の根元。
		void arrow(double x, double y, double length, double angle, double width = 1.7, const ColorF& ink = kSignWhite)
		{
			SignElement element;
			element.kind = SignElementKind::Arrow; element.ink = ink;
			element.posY = static_cast<float>(y / m_height);
			element.arrowLength = static_cast<float>(length * GuideSign::kTexturePxPerM);
			element.arrowAngle = static_cast<float>(angle); element.scale = static_cast<float>(width);
			element.value = static_cast<float>(length * .15); // 軸は細く、矢頭は大きい
			m_items << Item{ element, x, 0 };
		}

		/// @brief 休憩施設のマーク（SignElementKind::Icon の名前）。x は中心、h は高さ。
		void icon(double x, double cy, double h, const String& name)
		{
			SignElement element;
			element.kind = SignElementKind::Icon; element.text = name;
			element.posY = static_cast<float>(cy / m_height); element.scale = static_cast<float>(h / m_height);
			element.fill = kSignGreen;
			m_items << Item{ element, x, 0 };
		}

		/// @brief 接続する国道の番号（おにぎり型）。x は中心。
		void nationalRoute(double x, double cy, double h, int number)
		{
			SignElement element;
			element.kind = SignElementKind::RouteNumber; element.value = static_cast<float>(number);
			element.posY = static_cast<float>(cy / m_height); element.scale = static_cast<float>(h / m_height);
			m_items << Item{ element, x, 0 };
		}

		/// @brief 地名を横に並べる（各地名の下に読み）。幅を返す。
		double places(double x, double cy, const Array<SignPlace>& places, double h = .66)
		{
			double cursor = x;
			for (const auto& place : places)
			{
				const double w = nameWidth(place.name, place.reading, h);
				text(cursor + w * .5, cy, h, place.name, place.reading, .5f);
				cursor += w + h * kPlaceGap;
			}
			return places.isEmpty() ? 0.0 : cursor - x - h * kPlaceGap;
		}

		static constexpr double kPlaceGap = .7; ///< 並べた地名の間隔（字高に対する比）
		static double placesWidth(const Array<SignPlace>& places, double h = .66)
		{
			double width = 0;
			for (const auto& place : places) { width += nameWidth(place.name, place.reading, h) + h * kPlaceGap; }
			return Max(0.0, width - h * kPlaceGap);
		}

		[[nodiscard]] double height() const { return m_height; }

		[[nodiscard]] Array<SignElement> finish(double width) const
		{
			Array<SignElement> elements;
			for (const auto& item : m_items)
			{
				SignElement element = item.element;
				element.posX = static_cast<float>(item.x / width);
				element.boxW = static_cast<float>(item.w / width);
				elements << element;
			}
			return elements;
		}

	private:
		struct Item { SignElement element; double x = 0, w = 0; };
		double m_height;
		Array<Item> m_items;
	};

	/// @brief 組み上がった板面（幅・高さ [m] と要素）。
	struct SignFace { double width = 0, height = 0; Array<SignElement> elements; };

	constexpr double kSignMargin = .28;

	/// @brief 標識に書く施設名。IC・PA・SA は種別を書かず、JCT は「JCT」を残して読みからは外す。
	SignPlace signPlace(const String& name, const String& reading)
	{
		SignPlace place{ name, PlaceNameFormat::capitalizeReading(reading) };
		for (const StringView suffix : { U"IC", U"PA", U"SA" }) { if (place.name.ends_with(suffix)) { place.name.resize(place.name.size() - suffix.size()); } }
		if (const size_t space = place.reading.lastIndexOf(U' '); space != String::npos) { place.reading.resize(space); }
		return place;
	}

	double placeWidth(const SignPlace& place, double height) { return BoardBuilder::nameWidth(place.name, place.reading, height); }

	/// @brief 2km 予告（109 出口の予告）: [番号] 名称 ・・・ 距離。番号・地名・距離を上にそろえ、ローマ字を下に添える。
	SignFace exitNotice(const String& number, const SignPlace& exit, double metres)
	{
		BoardBuilder board{ 1.5 };
		double x = .2;
		if (!number.isEmpty()) { x += board.number(x, .54, number) + .22; }
		board.text(x, .54, .68, exit.name, exit.reading);
		const double width = x + placeWidth(exit, .68) + .45 + BoardBuilder::distanceWidth(Format(static_cast<int>(metres / 1000)).size(), true) + .2;
		board.distance(width - .2, .54, metres);
		return { width, board.height(), board.finish(width) };
	}

	/// @brief 門型に掛ける JCT の名称の小板: 白地の番号と、緑地の名称（予告では距離も）。
	/// @param metres 0 なら距離を出さない。
	SignFace junctionName(const String& number, const SignPlace& junction, double metres)
	{
		constexpr double kEdge = .05, kName = .42, kHeight = .95;
		BoardBuilder board{ kHeight };
		const double field = BoardBuilder::textWidth(number, .56) + .55, x = kEdge + field + .18;
		double width = x + placeWidth(junction, kName) + .2;
		if (metres > 0) { width += .35 + BoardBuilder::distanceWidth(metres >= 1000 ? 1 : 3, metres >= 1000, .52); }
		board.panel(width * .5, kHeight * .5, width, kHeight, U"", U"", 0, kSignWhite, kSignWhite);
		board.panel((kEdge + field + width - kEdge) * .5, kHeight * .5, width - kEdge * 2 - field, kHeight - kEdge * 2, U"", U"", 0, kSignGreen, kSignWhite);
		board.panel(kEdge + field * .5, kHeight * .5, field, kHeight - kEdge * 2, number, U"", .56, kSignWhite, kSignGreen);
		board.text(x, .32, kName, junction.name, junction.reading);
		if (metres > 0) { board.distance(width - .2, .44, metres, .52); }
		return { width, board.height(), board.finish(width) };
	}

	/// @brief 車線の形の小板（2km 予告の柱の左）: この先で減速車線が増えることと、そこまでの距離。
	SignFace auxiliaryPlate(double metres)
	{
		constexpr double kWidth = .95;
		BoardBuilder board{ 1.4 };
		board.icon(kWidth * .5, .62, 1.0, U"auxiliary");
		board.text(kWidth * .5, 1.25, .23, U"{:.1f}km先"_fmt(metres / 1000), U"", .5f);
		return { kWidth, board.height(), board.finish(kWidth) };
	}

	/// @brief 出口番号の欄: 板の左下いっぱいの白地に緑の番号。
	void numberField(BoardBuilder& board, double top, double width, const String& number, double textHeight)
	{
		board.panel(width * .5, (top + board.height()) * .5, width, board.height() - top, number, U"", textHeight, kSignWhite, kSignGreen);
	}

	constexpr double kExitReading = .9; ///< 「出口」に添える EXIT は漢字とほぼ同じ大きさ

	/// @brief IC の分岐点（分流の鼻）の標識（113-A）: 上段に矢印と「出口 EXIT」、下段に番号と IC 名。
	SignFace noseExit(const String& number, const SignPlace& exit)
	{
		constexpr double nameHeight = .44, kNumberWidth = 1.05, kLabelWidth = 1.35;
		BoardBuilder board{ 2.35 };
		const double width = Max(kSignMargin * 2 + 1.35 + kLabelWidth, kNumberWidth + .2 + placeWidth(exit, nameHeight) + kSignMargin);
		board.arrow(kSignMargin + 1.0, 1.28, 1.35, -45, 1.7);
		board.text(width - kSignMargin - kLabelWidth * .5, .45, .62, U"出口", U"EXIT", .5f, kSignWhite, kExitReading);
		board.rule(0, width, 1.5);
		numberField(board, 1.5, kNumberWidth, number, .62);
		board.text((kNumberWidth + width) * .5, 1.78, nameHeight, exit.name, exit.reading, .5f);
		return { width, board.height(), board.finish(width) };
	}

	/// @brief 方面及び出口の予告（110-A）と方面及び出口（112-A）: 上段に接続する国道と行き先、下段に番号・「出口 EXIT」・距離か矢印。
	/// @param metres 0 なら距離を出さず、出口の矢印（左上）を添える。@param nationalRoute 出口の先でつながる国道の番号（なければ 0）。
	SignFace exitDirection(const String& number, const Array<SignPlace>& places, double metres, int nationalRoute)
	{
		constexpr double kNumberWidth = 1.35, kLabelWidth = .95, kValue = .74;
		const double head = nationalRoute > 0 ? .62 : 0.0, top = 1.5 + head, left = kNumberWidth + .25;
		BoardBuilder board{ top + 1.0 };
		const double placesWidth = BoardBuilder::placesWidth(places);
		const double tail = metres > 0 ? BoardBuilder::distanceWidth(3, false, kValue) : 1.0;
		const double width = Max(placesWidth + kSignMargin * 2, left + kLabelWidth + .2 + tail + kSignMargin);
		const double placesStart = (width - placesWidth) * .5;
		if (nationalRoute > 0) { board.nationalRoute(placesStart + .36, .42, .64, nationalRoute); }
		board.places(placesStart, .52 + head, places);
		board.rule(0, width, top);
		numberField(board, top, kNumberWidth, number, .78);
		if (metres > 0)
		{
			board.text(left, top + .31, .44, U"出口", U"EXIT", 0, kSignWhite, kExitReading);
			board.distance(width - kSignMargin, top + .5, metres, kValue);
		}
		else
		{
			board.arrow(left + .8, top + .88, 1.0, -45, 1.4);
			board.text(width - kSignMargin, top + .31, .44, U"出口", U"EXIT", 1, kSignWhite, kExitReading);
		}
		return { width, board.height(), board.finish(width) };
	}

	/// @brief 休憩施設のマーク。SA は給油所・食事・案内所、PA は軽食。
	Array<String> restIcons(bool serviceArea) { return serviceArea ? Array<String>{ U"fuel", U"meal", U"info" } : Array<String>{ U"cup" }; }
	double iconWidth(const String& name, double h) { return h * (name == U"cup" ? 1.5 : .8); }

	/// @brief 休憩施設の予告（3km 手前）の 1 行: マーク・名称・距離。
	struct RestRow { SignPlace place; bool serviceArea = false; double metres = 0; };

	SignFace restNotice(const Array<RestRow>& rows)
	{
		constexpr double kRow = 1.3, kIcon = .8, kGap = .12, kName = .58;
		BoardBuilder board{ kRow * rows.size() + .2 };
		double names = 0, icons = 0;
		for (const auto& row : rows)
		{
			names = Max(names, placeWidth(row.place, kName));
			double w = 0; for (const auto& icon : restIcons(row.serviceArea)) { w += iconWidth(icon, kIcon) + kGap; }
			icons = Max(icons, w);
		}
		const double width = kSignMargin * 2 + icons + .25 + names + .5 + BoardBuilder::distanceWidth(2, true);
		for (size_t i = 0; i < rows.size(); ++i)
		{
			const double cy = .1 + kRow * (i + .5);
			double x = kSignMargin;
			for (const auto& icon : restIcons(rows[i].serviceArea)) { const double w = iconWidth(icon, kIcon); board.icon(x + w * .5, cy, kIcon, icon); x += w + kGap; }
			board.text(kSignMargin + icons + .25, cy - .2, kName, rows[i].place.name, rows[i].place.reading);
			board.distance(width - kSignMargin, cy - .14, Max(1000.0, rows[i].metres));
			if (i > 0) { board.rule(0, width, .1 + kRow * i); }
		}
		return { width, board.height(), board.finish(width) };
	}

	/// @brief サービス・エリアの予告（116の2-A）と入口（116の3-A）: 上段に P とマーク、下段に距離か矢印と、白地に緑の名称。
	SignFace restBoard(const RestRow& rest)
	{
		constexpr double kIcon = 1.0, kGap = .3, kTop = 1.35, kLeft = 1.55;
		BoardBuilder board{ 2.4 };
		const auto icons = restIcons(rest.serviceArea);
		double iconsWidth = .75;
		for (const auto& icon : icons) { iconsWidth += kGap + iconWidth(icon, kIcon); }
		const double nameWidth = placeWidth(rest.place, .56);
		const double width = Max(iconsWidth + kSignMargin * 2, kLeft + nameWidth + .4);
		double x = (width - iconsWidth) * .5;
		board.icon(x + .375, .72, kIcon, U"parking");
		x += .75;
		for (const auto& icon : icons) { const double w = iconWidth(icon, kIcon); board.icon(x + kGap + w * .5, .72, kIcon, icon); x += kGap + w; }
		board.rule(0, width, kTop);
		board.panel((kLeft + width) * .5, (kTop + board.height()) * .5, width - kLeft, board.height() - kTop, U"", U"", 0, kSignWhite, kSignWhite);
		board.text((kLeft + width) * .5, kTop + .34, .56, rest.place.name, rest.place.reading, .5f, kSignGreen);
		if (rest.metres > 0) { board.distance(kLeft - .1, kTop + .52, rest.metres, .62); }
		else { board.arrow(kLeft - .4, 2.22, 1.05, -45, 1.4); }
		return { width, board.height(), board.finish(width) };
	}

	/// @brief 休憩施設の分岐点の標識（117-B 駐車場）: 緑地の P の下に、白地に緑の矢印。
	SignFace restNose()
	{
		constexpr double width = 1.0;
		BoardBuilder board{ 1.95 };
		board.icon(width * .5, .72, .95, U"parking");
		board.panel(width * .5, 1.6, width, .7, U"", U"", 0, kSignWhite, kSignWhite);
		board.arrow(width * .5 + .24, 1.84, .7, -45, 1.0, kSignGreen);
		return { width, board.height(), board.finish(width) };
	}

	/// @brief JCT の案内板（方面及び方向）: 上段に白地の路線番号・路線名、下段に行き先。端に細い矢印。
	/// @param arrowAngle 0 = 直進、-45 = 左、45 = 右。@param arrowLeft 矢印を板の左端に置く（隣の板との間に向ける）。
	SignFace routeDirection(const SignRoute& route, const Array<SignPlace>& destinations, double arrowAngle, bool arrowLeft = false)
	{
		BoardBuilder board{ 2.35 };
		const bool slanted = Abs(arrowAngle) > 1;
		const double routeWidth = BoardBuilder::routeWidth(route), placesWidth = BoardBuilder::placesWidth(destinations);
		const double arrowSpace = slanted ? 1.25 : .95;
		const double body = Max(routeWidth, placesWidth), width = body + arrowSpace + kSignMargin * 2;
		const double bodyStart = kSignMargin + (arrowLeft ? arrowSpace : 0.0);
		board.route(bodyStart + (body - routeWidth) * .5, .57, route);
		board.places(bodyStart + (body - placesWidth) * .5, 1.37, destinations);
		// 斜めの矢印は 35 度ほど。矢先と根元の中央を、板の端の欄の中央に合わせる。
		constexpr double kLength = 1.5;
		const double angle = slanted ? Math::Sign(arrowAngle) * 35.0 : 0.0, radian = Math::ToRadians(angle);
		const double centre = arrowLeft ? kSignMargin + arrowSpace * .5 - .1 : width - kSignMargin - arrowSpace * .5 + .1;
		board.arrow(centre - Sin(radian) * kLength * .5, 1.2 + Cos(radian) * kLength * .5, kLength, angle, 1.75);
		return { width, board.height(), board.finish(width) };
	}

	/// @brief 方面及び距離の 1 行: IC は番号、JCT の先の町は分岐先の路線を白地に書く。
	struct DistanceRow { String number; SignPlace place; double metres = 0; Optional<SignRoute> branch; };

	/// @brief 方面及び距離（106 の高速道路版）: 行ごとに 1 枚の横長の板。同じ幅にそろえて 1 本の柱に縦に並べる。
	Array<SignFace> distanceList(const Array<DistanceRow>& rows)
	{
		constexpr double kHeight = 1.05, kName = .5, kValue = .56, kField = .56, kStart = .14, kLine = .37;
		const auto lead = [&](const DistanceRow& row) { return row.branch ? BoardBuilder::routeWidth(*row.branch, .76) : BoardBuilder::numberWidth(U"10", kField); };
		double width = 5.0;
		for (const auto& row : rows) { width = Max(width, kStart + lead(row) + .15 + placeWidth(row.place, kName) + .4 + BoardBuilder::distanceWidth(3, true, kValue) + .15); }
		Array<SignFace> faces;
		for (const auto& row : rows)
		{
			BoardBuilder board{ kHeight };
			if (row.branch) { board.route(kStart, kHeight * .5, *row.branch, .76); }
			else if (!row.number.isEmpty()) { board.number(kStart, kLine, row.number, kField); }
			board.text(kStart + lead(row) + .15, kLine, kName, row.place.name, row.place.reading);
			board.distance(width - .15, kLine, Max(1000.0, Math::Round(row.metres / 1000) * 1000), kValue);
			faces << SignFace{ width, kHeight, board.finish(width) };
		}
		return faces;
	}

	/// @brief 車間距離確認の板（白縁）。0m は下半分が白地に緑の「確認基点」、50m・100m は緑一色の小さい板。
	SignFace spacingPlate(int metres)
	{
		constexpr double kEdge = .045;
		const bool base = metres == 0;
		const double width = base ? 1.7 : 1.45, height = base ? 1.15 : .7, green = base ? .7 : height - kEdge;
		BoardBuilder board{ height };
		board.panel(width * .5, height * .5, width, height, U"", U"", 0, kSignWhite, kSignWhite);
		board.panel(width * .5, (kEdge + green) * .5, width - kEdge * 2, green - kEdge, U"", U"", 0, kSignGreen, kSignWhite, .06);
		const double size = base ? .62 : .52, digits = static_cast<double>(Format(metres).size());
		board.distance((width + BoardBuilder::distanceWidth(static_cast<size_t>(digits), false, size)) * .5, (kEdge + green) * .5, metres, size);
		if (base) { board.text(width * .5, (green + height) * .5 - .01, .34, U"確認基点", U"", .5f, kSignGreen); }
		return { width, height, board.finish(width) };
	}

	/// @brief 入口の方向（103-A）: 上段 白地に路線番号・路線名、下段 緑地に IC 番号と IC 名、矢印。
	SignFace entranceDirection(const SignRoute& route, const String& number, const SignPlace& entrance)
	{
		constexpr double kBand = 1.2, kName = .64;
		BoardBuilder board{ 2.9 };
		const double routeWidth = BoardBuilder::routeWidth(route, .9), field = number.isEmpty() ? 0.0 : BoardBuilder::numberWidth(number) + .2;
		const double width = Max(routeWidth + .3, 1.15 + field + placeWidth(entrance, kName) + .1) + kSignMargin;
		board.panel(width * .5, kBand * .5, width, kBand, U"", U"", 0, kSignWhite, kSignWhite);
		board.route((width - routeWidth) * .5, kBand * .5, route, .9);
		board.arrow(kSignMargin + .42, 2.7, 1.25, 0, 1.6);
		const double x = kSignMargin + 1.0;
		if (!number.isEmpty()) { board.number(x, 1.85, number); }
		board.text(x + field, 1.85, kName, entrance.name, entrance.reading);
		return { width, board.height(), board.finish(width) };
	}

	/// @brief 案内標識を置く。overhead なら lateral は板の中心、gantryLeft/Right は門型の柱（両方 0 なら隣の板の門型に掛ける）。
	int placeFace(RoadNetwork& roads, int edgeId, int nodeEnd, double arc, const SignFace& face, float lateral,
		bool overhead = false, float gantryLeft = 0, float gantryRight = 0, float lift = 0, bool bracket = false)
	{
		if (!roads.getEdge(edgeId) || face.elements.isEmpty()) { return -1; }
		GuideSignPlacement sign;
		sign.parentEdgeId = edgeId;
		sign.kind = GuideSignKind::DirectionDistance;
		sign.nodeEndId = nodeEnd;
		sign.arcOffset = static_cast<float>(arc);
		sign.lateralOffset = lateral;
		sign.poleHeight = settings().expressway_signPoleHeight;
		sign.autoGenerated = false;
		sign.bgColor = kSignGreen;
		sign.showReading = true;
		sign.widthOverride = static_cast<float>(face.width);
		sign.heightOverride = static_cast<float>(face.height);
		sign.elements = face.elements;
		sign.overhead = overhead;
		sign.gantryLeft = gantryLeft;
		sign.gantryRight = gantryRight;
		sign.lift = lift;
		sign.bracket = bracket;
		return roads.addGuideSign(sign);
	}

	/// @brief 走行距離 arc の位置へ路側（左）の片持ち標識を置く。faces は上から順に、1 本の柱に縦に並べる。
	/// @param plate 柱の左に添える小板（なければ空）。
	int placeRoadside(RoadNetwork& roads, const Carriageway& road, double arc, const Array<SignFace>& faces, const SignFace& plate = {})
	{
		if (arc < 20 || arc > road.arcs.back() - 20 || faces.isEmpty()) { return 0; }
		constexpr double kRowGap = .13;
		const auto& c = settings();
		const auto [edge, local] = locate(road, arc);
		const int nodeEnd = roads.getEdge(edge)->nodeA;
		const float lateral = -(c.expressway_lanesPerDirection * c.expressway_laneWidth * .5f + c.expressway_outerShoulder + c.expressway_guardrailWidth + c.expressway_signLateralMargin);
		// 柱は最上段の板が持つ。下の板は柱の板と左右をそろえて掛ける。
		double lift = 0;
		for (size_t i = 1; i < faces.size(); ++i) { lift += faces[i].height + kRowGap; }
		const float centre = lateral + static_cast<float>(GuideSign::cantileverCentre(GuideSign::poleMetadata(), faces.front().width));
		int count = placeFace(roads, edge, nodeEnd, local, faces.front(), lateral, false, 0, 0, static_cast<float>(lift)) >= 0;
		if (!plate.elements.isEmpty())
		{
			const double plateLift = lift + (faces.front().height - plate.height) * .5;
			count += placeFace(roads, edge, nodeEnd, local, plate, lateral - static_cast<float>(plate.width) * .2f, false, 0, 0, static_cast<float>(plateLift), true) >= 0;
		}
		for (size_t i = 1; i < faces.size(); ++i)
		{
			lift -= faces[i].height + kRowGap;
			count += placeFace(roads, edge, nodeEnd, local, faces[i], centre, false, 0, 0, static_cast<float>(lift), true) >= 0;
		}
		return count;
	}

	int placeRoadside(RoadNetwork& roads, const Carriageway& road, double arc, const SignFace& face, const SignFace& plate = {})
	{
		return placeRoadside(roads, road, arc, Array<SignFace>{ face }, plate);
	}

	/// @brief 車間距離確認区間: 予告板と、0m（確認基点）・50m・100m の距離板。
	int addSpacingCheck(RoadNetwork& roads, const Carriageway& road, double start)
	{
		const auto [edge, local] = locate(road, start - 200);
		int count = addTextPlate(roads, edge, local, { { U"車間確認", .3 }, { U"200m先", .3 } }, kSignGreen, 2.6, 1.9) >= 0;
		for (const int metres : { 0, 50, 100 }) { count += placeRoadside(roads, road, start + metres, spacingPlate(metres)); }
		return count;
	}

	/// @brief 走行距離 arc の位置へ門型を立て、JCT の分岐先（左）と本線（右）の板を掛ける。auxiliary はその位置の変速車線の幅。
	/// @param nameFace JCT の番号・名称の板。between なら 2 枚の間（分岐部）、そうでなければ 2 枚の上に置く。
	int placeGantry(RoadNetwork& roads, const Carriageway& road, double arc, const SignFace& branchFace, const SignFace& throughFace, const SignFace& nameFace, bool between, float auxiliary)
	{
		if (arc < 20 || arc > road.arcs.back() - 20) { return 0; }
		const auto& c = settings();
		const auto [edge, local] = locate(road, arc);
		const int nodeEnd = roads.getEdge(edge)->nodeA;
		const float half = c.expressway_lanesPerDirection * c.expressway_laneWidth * .5f;
		const float left = -(half + auxiliary + c.expressway_outerShoulder + c.expressway_guardrailWidth + .6f);
		float right = half + c.expressway_innerShoulder + c.expressway_guardrailWidth + .8f;
		const float branchWidth = static_cast<float>(branchFace.width), throughWidth = static_cast<float>(throughFace.width), nameWidth = static_cast<float>(nameFace.width);
		constexpr float kGap = .3f, kPost = .45f;
		// 分岐部の 3 枚が車道の幅に収まらなければ、名称の板は上へ載せる。
		between &= branchWidth + nameWidth + throughWidth + kGap * 2 + kPost * 2 <= right - left;
		const float total = branchWidth + throughWidth + kGap;
		right = Max(right, left + total + kPost * 2);
		// 予告では 2 枚を車線の上に寄せ、分岐部では分岐先を左、本線を右の端に離す。
		const float start = between ? left + kPost : Clamp(-total * .5f - auxiliary * .5f, left + kPost, right - kPost - total);
		const float branchCenter = start + branchWidth * .5f;
		const float throughCenter = between ? right - kPost - throughWidth * .5f : start + branchWidth + kGap + throughWidth * .5f;
		const float nameCenter = ((branchCenter + branchWidth * .5f) + (throughCenter - throughWidth * .5f)) * .5f;
		const float lift = between ? static_cast<float>(branchFace.height - nameFace.height) * .5f : static_cast<float>(Max(branchFace.height, throughFace.height)) + .1f;
		int count = placeFace(roads, edge, nodeEnd, local, branchFace, branchCenter, true, left, right) >= 0;
		count += placeFace(roads, edge, nodeEnd, local, throughFace, throughCenter, true) >= 0;
		count += placeFace(roads, edge, nodeEnd, local, nameFace, nameCenter, true, 0, 0, lift) >= 0;
		return count;
	}

	/// @brief 車道の station を走行距離へ直す（節点の間は線形補間）。
	double arcAtStation(const Carriageway& road, double station)
	{
		for (size_t i = 0; i + 1 < road.stations.size(); ++i)
		{
			const double a = road.stations[i], b = road.stations[i + 1];
			if ((station - a) * (station - b) <= 0 && Abs(b - a) > 1e-6) { return Math::Lerp(road.arcs[i], road.arcs[i + 1], (station - a) / (b - a)); }
		}
		return Abs(station - road.stations.front()) < Abs(station - road.stations.back()) ? road.arcs.front() : road.arcs.back();
	}

	/// @brief 分岐（IC の出口・PA/SA・JCT）の予告に使う情報。
	struct ExitSigns
	{
		enum class Kind { Interchange, Rest, Junction };
		Kind kind = Kind::Interchange;
		size_t carriageway = 0;
		int index = -1;                 ///< 分流点の節点の添字
		String number;                  ///< IC・JCT の番号（PA/SA は空）
		String fullName;                ///< 種別つきの名称（情報板に出す）
		SignPlace place;                ///< 標識に書く名称
		Array<SignPlace> destinations;  ///< 出口・分岐の先の行き先
		int nationalRoute = 0;          ///< 出口の先でつながる国道の番号
		bool serviceArea = false;       ///< 給油所と食堂のある SA
		Optional<SignRoute> branch;     ///< JCT の分岐先の路線
	};

	/// @brief IC・PA/SA・JCT の予告から分岐点までの標識を、それぞれの順序と距離で置く。
	/// @param nextRest PA/SA の次の休憩施設（あれば 3km 予告に並べる）。
	/// @details 別の分岐の減速車線・鼻に重なる位置だけは置かない。
	int addExitSigns(RoadNetwork& roads, const Carriageway& road, const ExitSigns& exit, const HashSet<int>& otherDiverges,
		const SignRoute& route, const Array<SignPlace>& through, const Optional<RestRow>& nextRest)
	{
		const auto& c = settings();
		const double target = road.arcs[exit.index];
		// 手前に別の出口があっても予告は置く（実際の高速道路も先の出口の 2km 予告を手前の出口の前に出す）。
		// 別の分岐の減速車線・鼻（分岐点の手前 250m〜先 150m）に重なる位置だけは避ける。
		const auto clear = [&](double arc)
		{
			return std::none_of(otherDiverges.begin(), otherDiverges.end(), [&](int other) { return other != exit.index && road.arcs[other] > arc - 150 && road.arcs[other] < arc + 250; });
		};
		const auto roadside = [&](double before, const SignFace& face) { return clear(target - before) ? placeRoadside(roads, road, target - before, face) : 0; };
		// 「行動点」は減速車線のすり付けの始まり。ここから車線を移る。
		const double action = Clamp(c.expressway_decelerationLaneLength + c.expressway_auxiliaryTaperLength, 100.0, 300.0);
		int count = 0;
		if (exit.kind == ExitSigns::Kind::Rest)
		{
			RestRow rest{ exit.place, exit.serviceArea, 3000 };
			Array<RestRow> rows{ rest };
			if (nextRest) { rows << RestRow{ nextRest->place, nextRest->serviceArea, nextRest->metres + 3000 }; }
			count += roadside(3000, restNotice(rows));
			rest.metres = 1000; count += roadside(1000, restBoard(rest));
			rest.metres = 0; count += roadside(action, restBoard(rest));
			return count + placeRoadside(roads, road, target + 40, restNose());
		}
		// 2km 予告の柱には、減速車線が増える所の車線の形と距離の小板を添える。
		if (clear(target - 2000)) { count += placeRoadside(roads, road, target - 2000, exitNotice(exit.number, exit.place, 2000), auxiliaryPlate(2000 - action)); }
		if (exit.kind == ExitSigns::Kind::Interchange)
		{
			const Array<SignPlace> places = exit.destinations.isEmpty() ? Array<SignPlace>{ exit.place } : exit.destinations;
			for (const double metres : { 1000.0, 500.0 }) { count += roadside(metres, exitDirection(exit.number, places, metres, exit.nationalRoute)); }
			count += roadside(action, exitDirection(exit.number, places, 0, exit.nationalRoute));
			return count + placeRoadside(roads, road, target + 40, noseExit(exit.number, exit.place));
		}
		const SignFace branch = routeDirection(*exit.branch, exit.destinations, -45), ahead = routeDirection(route, through, 0, true);
		for (const double metres : { 1000.0, 500.0 })
		{
			if (clear(target - metres)) { count += placeGantry(roads, road, target - metres, branch, ahead, junctionName(exit.number, exit.place, metres), false, 0); }
		}
		const SignFace name = junctionName(exit.number, exit.place, 0);
		if (clear(target - action)) { count += placeGantry(roads, road, target - action, branch, ahead, name, false, 0); }
		// 分岐部: 減速車線が全幅のまま続く、鼻のすぐ手前。
		return count + placeGantry(roads, road, target - 15, branch, ahead, name, true, c.expressway_decelerationLaneLength > 0 ? c.expressway_laneWidth : 0.0f);
	}

	/// @brief 分流鼻に置く 2 眼点滅灯。ランプと本線の外縁が離れた位置を探す。
	void addDivergeBlinker(RoadNetwork& roads, int rampEdge, Vec2 mainlineDirection, Vec2 mainlinePoint)
	{
		const auto curve = roads.getBezier(rampEdge); if (!curve) { return; }
		const auto& c = settings();
		const double needed = c.expressway_rampLaneWidth * .5 + c.expressway_rampInnerShoulder + c.expressway_lanesPerDirection * c.expressway_laneWidth * .5 + c.expressway_outerShoulder + 1.2;
		for (float arc = 20; arc < curve->totalLength * .6f; arc += 4)
		{
			const Vec2 point = flat(curve->positionAt(arc));
			const Vec2 offset = point - mainlinePoint;
			const double lateral = Abs(offset.x * mainlineDirection.y - offset.y * mainlineDirection.x);
			if (lateral < needed) { continue; }
			RoadObject blinker;
			blinker.parentEdgeId = rampEdge; blinker.arcPos = arc;
			blinker.lateralOffset = static_cast<float>(c.expressway_rampLaneWidth * .5 + c.expressway_rampInnerShoulder + .9);
			blinker.type = RoadObjectType::DivergeBlinker;
			roads.addObject(blinker);
			return;
		}
	}

	/// @brief 取付道路（JP Bypass 24m）の 1 区間。A→B の向きで 2+1 の追加車線が B 側へ向く。
	Optional<int> addBypass(RoadNetwork& roads, int from, int to, ExpresswayCrossSection::BypassVariant variant, Array<int>& created)
	{
		const Vec3 a = roads.getNode(from)->position, b = roads.getNode(to)->position;
		const auto id = roads.addEdge(from, to, a.lerp(b, 1.0 / 3), a.lerp(b, 2.0 / 3), RoadType::Arterial, 2);
		if (!id) { return none; }
		auto* edge = roads.getEdge(*id);
		edge->edgeState = EdgeState::Open;
		ExpresswayCrossSection::applyBypass(*edge, variant);
		roads.rebuildNodeConnectivity(from, to);
		created << *id;
		return id;
	}

	struct Interchange { double station = 0; int town = -1; String name; String reading; };

	/// @brief トランペット型 IC の寸法（局所座標: x は遠い側の車道の進行方向、y は町から離れる向き）。
	struct TrumpetLayout
	{
		double radius = 60, loopLift = 5, southboundX = 5, stemSouth = 250, bridgeApex = 9.2, stemGrade = .07;
		double onRadius = 110; ///< 遠い側の流入ランプがループの外を回る円弧の半径（ランプの設計速度の最小曲線半径以上）
		double loopLead = -170, farMerge = 430, nearRamp = 380;
		Vec2 loopCenter{ 0, 0 };
		/// @brief 本線の station 方向に IC が占める範囲（中心からの最大距離）。
		[[nodiscard]] double reach() const { return Max({ -loopLead, farMerge, nearRamp }); }
		/// @brief 変速車線（減速・加速車線とすり付け）まで含めた範囲。
		[[nodiscard]] double auxiliaryReach() const
		{
			const auto& c = GenerationSettings::get();
			const double taper = c.expressway_auxiliaryTaperLength, decelerate = c.expressway_decelerationLaneLength, accelerate = c.expressway_accelerationLaneLength;
			return Max({ -loopLead + decelerate + taper, farMerge + accelerate + taper, nearRamp + Max(decelerate, accelerate) + taper });
		}
		static TrumpetLayout make()
		{
			const auto& c = GenerationSettings::get();
			TrumpetLayout layout;
			layout.radius = Max(c.expressway_trumpetLoopRadius, ExpresswayNetwork::minimumCurveRadius(c.expressway_trumpetLoopSpeed));
			layout.onRadius = ExpresswayNetwork::minimumCurveRadius(c.expressway_rampSpeed) * 1.1;
			layout.loopLift = c.expressway_trumpetLoopLift;
			layout.stemSouth = c.expressway_trumpetStemLength; layout.bridgeApex = c.expressway_trumpetBridgeApex;
			layout.stemGrade = c.expressway_rampMaximumGrade * 1.12;
			layout.loopLead = -c.expressway_trumpetLoopLead; layout.farMerge = c.expressway_trumpetFarMerge; layout.nearRamp = c.expressway_trumpetNearRamp;
			layout.loopCenter = Vec2{ layout.southboundX + layout.radius, ExpresswayCrossSection::carriagewayOffset() + 12 + layout.radius };
			return layout;
		}
	};

	struct Junction
	{
		double station = 0;
		int side = 1;     ///< 支線へ分流する近い側の車道（+1 = 中心線左の station 増加方向）
		Vec2 origin, direction;
		int target = -1;
		String name, reading;
	};

	/// @brief 片側一車線の連絡路で外側の防護柵までを含めた余裕。
	double rampHalfWidth()
	{
		const auto& c = settings();
		return c.expressway_rampLaneWidth * .5 + c.expressway_rampOuterShoulder + c.expressway_guardrailWidth;
	}

	/// @brief 本線と連絡路の構造幅が重なる中心線からの距離。
	double crossingBand()
	{
		const auto& c = settings();
		return ExpresswayCrossSection::carriagewayOffset() + c.expressway_lanesPerDirection * c.expressway_laneWidth * .5
			+ c.expressway_outerShoulder + c.expressway_guardrailWidth + rampHalfWidth();
	}

	/// @brief ランプと接続先の地形・水面・既設道路を路肩まで照合する。通過できない縦断は候補にしない。
	Optional<double> rampCost(const CubicBezier& curve, const World& world, const TransportClearance& crossings,
		double halfWidth, bool onGround = false)
	{
		const auto& c = settings();
		const int count = Max(1, static_cast<int>(Ceil(curve.totalLength / RoadEnvironment::kSectionStep)));
		double cost = 0;
		for (int i = 0; i <= count; ++i)
		{
			const float arc = curve.totalLength * i / count;
			const Vec3 center = curve.positionAt(arc);
			const Vec2 right = flat(tangentToRight(curve.tangentAt(arc)));
			const auto [below, above] = crossings.interval(flat(center), halfWidth);
			if (center.y > below - c.expressway_roadClearanceMargin && center.y < above + c.expressway_roadClearanceMargin) { return none; }
			for (const double offset : { -halfWidth, 0.0, halfWidth })
			{
				const Vec2 point = flat(center) + right * offset;
				if (!insideWorld(point, 0)) { return none; }
				const double ground = groundAt(world, point), water = world.waterPlanningHeight(point.x, point.y);
				if (center.y < Max(c.railway_minimumAltitude, ground - c.expressway_maximumTunnelDepth)
					|| center.y > Max(ground, water) + c.expressway_maximumViaductHeight) { return none; }
				if (ground <= water + c.crossings_earthworkWaterMargin && (onGround
					|| (center.y < water + c.expressway_waterClearance && center.y > ground - c.expressway_waterTunnelCover))) { return none; }
				if (onGround && (center.y - ground > c.expressway_rampMaximumFill || ground - center.y > c.roads_maximumCut)) { return none; }
				if (offset == 0) { cost += RailCostProfile::unitCost(center.y - ground, tunnelCostScale(), viaductCostScale()); }
			}
		}
		return cost * curve.totalLength / (count + 1);
	}

	/// @brief 接続点の外で重なるランプどうしの離隔。上下の順序を道路名から決めない。
	bool rampsClear(const CubicBezier& first, const CubicBezier& second, const World& world, double width)
	{
		if (first.p0 == second.p0 || first.p0 == second.p3 || first.p3 == second.p0 || first.p3 == second.p3) { return true; }
		constexpr float kStep = RoadEnvironment::kSectionStep;
		const int count = Max(1, static_cast<int>(Ceil(second.totalLength / kStep)));
		Array<Vec3> samples;
		for (int i = 0; i <= count; ++i) { samples << second.positionAt(second.totalLength * i / count); }
		for (float arc = 0; arc < first.totalLength + kStep; arc += kStep)
		{
			const Vec3 p = first.positionAt(Min(arc, first.totalLength));
			for (const auto& q : samples)
			{
				if (flat(p).distanceFromSq(flat(q)) < Square(width) && !RoadSpans::verticallyClear(p.y, q.y, groundAt(world, flat(p)))) { return false; }
			}
		}
		return true;
	}

	/// @brief 支線の上下線と本線の間の連絡路。separation は本線を横断する側の符号付き高低差。
	struct JunctionRamps
	{
		CubicBezier diverge, merge;
		double divergeStation = 0, mergeStation = 0, crossingStation = 0;
		double separation = 0, cost = 0;
	};

	/// @brief 支線始点の二つの高さを決め、連絡路が本線へ取り付くまでの全区間を検証する。
	Optional<JunctionRamps> junctionOption(const Line& line, const Junction& junction, const Line& branch,
		double separation, const World& world, const TransportClearance& crossings)
	{
		const auto& c = settings();
		const int side = junction.side;
		JunctionRamps ramps;
		ramps.separation = separation;
		ramps.divergeStation = junction.station - side * c.expressway_junctionDivergeLength;
		ramps.mergeStation = junction.station - side * c.expressway_junctionMergeLength;
		const Vec3 diverge = carriagewayPoint(line, ramps.divergeStation, side, {});
		const Vec3 merge = carriagewayPoint(line, ramps.mergeStation, -side, {});
		const Vec2 nearTravel = line.tangent(ramps.divergeStation) * side, farTravel = line.tangent(ramps.mergeStation) * -side;
		const Vec2 heading = branch.tangent(0), offset = rightOf(heading) * ExpresswayCrossSection::carriagewayOffset();
		const double base = line.height(junction.station);
		const Vec3 start = lift(branch.at(0) - offset, base), end = lift(branch.at(0) + offset, base + separation);
		const double angle = c.expressway_rampDivergeAngle;
		// 支線の接線が長すぎると分流後に本線へ戻ってしまう。分流側だけ支線の接線長を抑える。
		constexpr double kBranchHandle = .28;
		const double length = flat(start - diverge).length();
		ramps.diverge = CubicBezier{ diverge, lift(flat(diverge) + (nearTravel - rightOf(nearTravel) * angle).normalized() * (length * .38),
			Math::Lerp(diverge.y, start.y, .2)), lift(flat(start) - heading * (length * kBranchHandle), Math::Lerp(diverge.y, start.y, .8)), start };
		ramps.merge = rampCurve(end, -heading, merge, farTravel + rightOf(farTravel) * angle, end.y, merge.y);
		const double halfWidth = rampHalfWidth();
		for (const auto* curve : { &ramps.diverge, &ramps.merge })
		{
			if (maximumGrade(*curve) > c.expressway_rampMaximumGrade * 1.05
				|| curve->minimumHorizontalRadius() < ExpresswayNetwork::minimumCurveRadius(c.expressway_junctionRampSpeed) * .98) { return none; }
			const auto cost = rampCost(*curve, world, crossings, halfWidth);
			if (!cost) { return none; }
			ramps.cost += *cost;
		}
		if (!rampsClear(ramps.diverge, ramps.merge, world, Max<double>(2 * halfWidth, c.expressway_rampLaneWidth * 2 + 2))) { return none; }

		// 接続端から本線幅を離れるまでだけ縦断の合流を許す。再び横切る部分は平行に近くても離隔が必要。
		const double band = crossingBand();
		double closest = Math::Inf;
		for (const auto* curve : { &ramps.diverge, &ramps.merge })
		{
			const bool merging = curve == &ramps.merge;
			bool departed = false;
			for (float arc = 0; arc < curve->totalLength; arc += RoadEnvironment::kSectionStep)
			{
				const Vec3 point = curve->positionAt(merging ? curve->totalLength - arc : arc);
				const double station = line.projectedStation(flat(point));
				const double lateral = (flat(point) - line.at(station)).dot(rightOf(line.tangent(station))) * side;
				const double outward = merging ? lateral : -lateral;
				if (outward > band) { departed = true; }
				if (!departed && outward >= 0) { continue; }
				if (Abs(lateral) > band) { continue; }
				if (!RoadSpans::verticallyClear(point.y, line.height(station), groundAt(world, flat(point)))) { return none; }
				if (merging && Abs(lateral) < closest)
				{
					closest = Abs(lateral);
					ramps.crossingStation = station;
				}
			}
		}
		if (closest > RoadEnvironment::kSectionStep) { return none; }
		return ramps;
	}

	/// @brief トランペット型 IC の各ランプ曲線と、勾配・交差・本線建築限界の判定結果。
	struct TrumpetGeometry
	{
		struct Piece { CubicBezier curve; String key; };
		TrumpetLayout plan;
		double station = 0, base = 0;
		int townSide = 1;  ///< 町が中心線の右（+1）か左（-1）か
		Vec2 center, ey, farTravel, nearTravel, plazaPoint;
		Vec3 loopEntry, loopRight, loopTop, southboundTop, northboundTop, overLoop, southboundFoot, northboundFoot, plazaStart;
		Array<Piece> pieces;
		bool underpass = false; ///< 連絡路が本線の下をくぐる
		double cost = 0;
		String failure;    ///< 空なら建設できる
	};

	/// @brief 車道上の分合流点（station と車道の向き）を返す。節点がなければ none。
	using WayPoint = std::function<Optional<Vec3>(double station, int side)>;

	/// @brief 接続先の高さを固定し、指定した上下関係の連絡路と料金所へのすり付けを検証する。
	TrumpetGeometry interchangeOption(const Line& line, double s, Vec2 townCenter, const WayPoint& wayPoint,
		const World& world, const TransportClearance& crossings, int direction)
	{
		const auto& c = settings();
		TrumpetGeometry g;
		const auto& plan = g.plan = TrumpetLayout::make();
		g.station = s;
		const Vec2 center = g.center = line.at(s), t = line.tangent(s), right = rightOf(t);
		const int townSide = g.townSide = (townCenter - center).dot(right) >= 0 ? 1 : -1;
		// 局所座標: x は遠い側の車道の進行方向、y は町から離れる向き。遠い側の車道は y=+offset にある。
		const Vec2 ex = t * townSide, ey = g.ey = -right * townSide;
		const double base = g.base = line.height(s);
		const auto local = [&](double x, double y, double h) { return lift(center + ex * x + ey * y, base + h); };
		const auto groundOf = [&](Vec2 point) { return groundAt(world, point); };
		const bool underpass = g.underpass = direction < 0;
		const double apex = direction * plan.bridgeApex, loopLift = direction * plan.loopLift;
		const auto heading = [&](double x, double y) { return ex * x + ey * y; };
		const auto stationOf = [&](double x) { return s + townSide * x; };
		// 遠い側の車道は townSide の向き（+1 = station 増加方向の車道）、近い側はその逆。
		const auto farDiverge = wayPoint(stationOf(plan.loopLead), townSide), farMerge = wayPoint(stationOf(plan.farMerge), townSide);
		const auto nearDiverge = wayPoint(stationOf(plan.nearRamp), -townSide), nearMerge = wayPoint(stationOf(-plan.nearRamp), -townSide);
		if (!farDiverge || !farMerge || !nearDiverge || !nearMerge) { g.failure = U"missing-node"; return g; }
		const auto position = [](const Optional<Vec3>& point) { return *point; };
		const Vec2 farTravel = g.farTravel = line.tangent(stationOf(plan.loopLead)) * townSide, farTravelMerge = line.tangent(stationOf(plan.farMerge)) * townSide;
		const Vec2 nearTravel = g.nearTravel = -line.tangent(stationOf(plan.nearRamp)) * townSide, nearTravelMerge = -line.tangent(stationOf(-plan.nearRamp)) * townSide;
		const double angle = c.expressway_rampDivergeAngle;
		// 各点（局所座標）。
		const Vec3 loopEntry = g.loopEntry = local(plan.loopCenter.x, plan.loopCenter.y - plan.radius, 0);
		const Vec3 loopRight = g.loopRight = local(plan.loopCenter.x + plan.radius, plan.loopCenter.y, loopLift * .33);
		const Vec3 loopTop = g.loopTop = local(plan.loopCenter.x, plan.loopCenter.y + plan.radius, loopLift * .66);
		const Vec3 southboundTop = g.southboundTop = local(plan.southboundX, plan.loopCenter.y, loopLift);
		const Vec3 northboundTop = g.northboundTop = local(-plan.southboundX, plan.loopCenter.y, loopLift);
		// 流入ランプはループの外側を半径 onRadius の 1/4 円で回る。
		const Vec3 overLoop = g.overLoop = local(-plan.southboundX + plan.onRadius, plan.loopCenter.y + plan.onRadius, loopLift);
		const auto handled = [&](Vec3 from, Vec2 a, Vec3 to, Vec2 b, double factor, Optional<double> firstHeight = none, Optional<double> secondHeight = none)
		{
			const double handle = flat(to - from).length() * factor;
			return CubicBezier{ from, lift(flat(from) + a.normalized() * handle, firstHeight.value_or(Math::Lerp(from.y, to.y, 1.0 / 3))),
				lift(flat(to) - b.normalized() * handle, secondHeight.value_or(Math::Lerp(from.y, to.y, 2.0 / 3))), to };
		};
		const auto stemCurve = [&](Vec3 top, Vec3 foot) { return handled(top, heading(0, -1), foot, heading(0, -1), .38, base + apex + direction * 1.5, base + apex - direction); };
		// 料金所の両端の地盤とすり付け長から足元の高さを決め、接続できない案は後段で退ける。
		const Vec2 footPoint = center + ey * -plan.stemSouth;
		g.plazaPoint = center + ey * -(plan.stemSouth + 30);
		const Vec2 end = g.plazaPoint - ey * c.expressway_tollStemLength;
		using Toll = ExpresswayCrossSection::TollPlazaLayout;
		const double taper = (c.expressway_tollStemLength - Toll::kSectionLength) * .5;
		const double reach = taper * 2 * c.expressway_rampMaximumGrade;
		if (reach <= 0) { g.failure = U"plaza-length"; return g; }
		const double plaza = Clamp(groundOf(g.plazaPoint), groundOf(end) - reach, groundOf(end) + reach);
		g.plazaStart = lift(g.plazaPoint, plaza);
		const double foot = Clamp(groundOf(footPoint), plaza - 1.5, plaza + 1.5) - base;
		const Vec3 southboundFoot = g.southboundFoot = local(plan.southboundX, -plan.stemSouth, foot);
		const Vec3 northboundFoot = g.northboundFoot = local(-plan.southboundX, -plan.stemSouth, foot);
		const auto arcCurve = [&](Vec3 from, Vec2 fromDirection, Vec3 to, Vec2 toDirection, double radius = 0)
		{
			const double arcHandle = .5523 * (radius > 0 ? radius : plan.radius);
			return CubicBezier{ from, lift(flat(from) + fromDirection * arcHandle, Math::Lerp(from.y, to.y, 1.0 / 3)), lift(flat(to) - toDirection * arcHandle, Math::Lerp(from.y, to.y, 2.0 / 3)), to };
		};
		auto& pieces = g.pieces;
		pieces = Array<TrumpetGeometry::Piece>{
			{ handled(position(farDiverge), farTravel - rightOf(farTravel) * angle, loopEntry, heading(1, 0), .38), U"farLead" },
			{ arcCurve(loopEntry, heading(1, 0), loopRight, heading(0, 1)), U"loop1" },
			{ arcCurve(loopRight, heading(0, 1), loopTop, heading(-1, 0)), U"loop2" },
			{ arcCurve(loopTop, heading(-1, 0), southboundTop, heading(0, -1)), U"loop3" },
			{ stemCurve(southboundTop, southboundFoot), U"southbound" },
			{ handled(northboundFoot, heading(0, 1), northboundTop, heading(0, 1), .38, base + apex - direction, base + apex + direction * 1.5), U"northbound" },
			{ arcCurve(northboundTop, heading(0, 1), overLoop, heading(1, 0), plan.onRadius), U"farOn1" },
			{ handled(overLoop, heading(1, 0), position(farMerge), farTravelMerge + rightOf(farTravelMerge) * angle, .38), U"farOn2" },
			{ handled(position(nearDiverge), nearTravel - rightOf(nearTravel) * angle, southboundFoot, heading(0, -1), .5), U"nearOff" },
			{ handled(northboundFoot, heading(0, 1), position(nearMerge), nearTravelMerge + rightOf(nearTravelMerge) * angle, .5), U"nearOn" },
		};
		String& failure = g.failure;
		// 曲線半径は各ランプの設計速度の最小値（ループは trumpetLoopSpeed、他は rampSpeed）。ベジェ近似の誤差 2% は許す。
		for (const auto& piece : pieces)
		{
			const double speed = piece.key.starts_with(U"loop") ? c.expressway_trumpetLoopSpeed : c.expressway_rampSpeed;
			if (piece.curve.minimumHorizontalRadius() < ExpresswayNetwork::minimumCurveRadius(speed) * .98) { failure = U"radius:" + piece.key; break; }
		}
		for (const auto& piece : pieces)
		{
			if (!failure.isEmpty()) { break; }
			const bool stem = piece.key == U"southbound" || piece.key == U"northbound";
			if (maximumGrade(piece.curve) > (stem ? plan.stemGrade : c.expressway_rampMaximumGrade * 1.05)) { failure = U"grade:" + piece.key; break; }
		}
		const double halfWidth = rampHalfWidth();
		for (size_t i = 0; failure.isEmpty() && i < pieces.size(); ++i)
		{
			const auto cost = rampCost(pieces[i].curve, world, crossings, halfWidth);
			if (!cost) { failure = U"clearance:" + pieces[i].key; break; }
			g.cost += *cost;
			for (size_t j = i + 1; j < pieces.size(); ++j)
			{
				if (!rampsClear(pieces[i].curve, pieces[j].curve, world, Max<double>(2 * halfWidth, c.expressway_rampLaneWidth + 2)))
				{
					failure = U"crossing:" + pieces[i].key + U"/" + pieces[j].key;
					break;
				}
			}
		}
		for (const auto& piece : pieces)
		{
			if (!failure.isEmpty() || (piece.key != U"southbound" && piece.key != U"northbound")) { continue; }
			for (float a = 0; a <= piece.curve.totalLength; a += 3)
			{
				const Vec3 p = piece.curve.positionAt(a);
				const double station = line.projectedStation(flat(p));
				const double lateral = Abs((flat(p) - line.at(station)).dot(rightOf(line.tangent(station))));
				const double gap = underpass ? line.height(station) - p.y : p.y - line.height(station);
				if (lateral < crossingBand()
					&& (gap <= 0 || !RoadSpans::verticallyClear(p.y, line.height(station), groundOf(flat(p)))))
				{
					failure = U"mainline:" + piece.key;
					break;
				}
			}
		}
		if (!failure.isEmpty()) { return g; }
		// 料金所は水平、両端のすり付けは同じ勾配。既存道の上・下を地形変更で潰す案は採らない。
		const double level = (plaza + groundOf(end)) * .5;
		const double plazaHalf = Max(-Toll::get().left, Toll::get().right) + Toll::kOuterShoulder + c.expressway_guardrailWidth;
		const Array<Vec3> points{ lift(footPoint, base + foot), g.plazaStart, lift(g.plazaPoint - ey * taper, level),
			lift(end + ey * taper, level), lift(end, groundOf(end)) };
		for (size_t i = 1; i < points.size(); ++i)
		{
			const Vec3 a = points[i - 1], b = points[i];
			const CubicBezier span{ a, a.lerp(b, 1.0 / 3), a.lerp(b, 2.0 / 3), b };
			if (!rampCost(span, world, crossings, plazaHalf, true))
			{
				failure = U"plaza-clearance";
				break;
			}
		}
		return g;
	}

	/// @brief 上下の両案を同じ建設条件で比較する。地盤に近い案でも接続できなければ採用しない。
	TrumpetGeometry trumpetGeometry(const Line& line, double s, Vec2 townCenter, const WayPoint& wayPoint,
		const World& world, const TransportClearance& crossings)
	{
		auto over = interchangeOption(line, s, townCenter, wayPoint, world, crossings, 1);
		auto under = interchangeOption(line, s, townCenter, wayPoint, world, crossings, -1);
		if (under.failure.isEmpty() && (!over.failure.isEmpty() || under.cost < over.cost)) { return under; }
		if (!over.failure.isEmpty()) { over.failure += U"/under:" + under.failure; }
		return over;
	}

	/// @brief 縦断を解いた中心線から、車道の計画上の点を返す。
	WayPoint plannedWay(const Line& line)
	{
		return [&line](double station, int side) -> Optional<Vec3> { return carriagewayPoint(line, station, side, {}); };
	}

	/// @brief 終点には本線を跨ぐ理由がない。用地と線形が許すなら上下線を並べたまま料金所へ曲げる。
	struct TerminalPair { CubicBezier exit, entry; };
	Optional<TerminalPair> terminalPair(const Line& line, const TrumpetGeometry& geometry,
		const World& world, const TransportClearance& crossings)
	{
		const auto& c = settings();
		const double station = geometry.station - geometry.plan.nearRamp;
		const Vec2 along = line.tangent(station);
		const Vec3 out = carriagewayPoint(line,station,1,{}), in = carriagewayPoint(line,station,-1,{});
		const auto bend = [](Vec3 a, Vec2 from, Vec3 b, Vec2 to)
		{
			return rampCurve(a,from,b,to,Math::Lerp(a.y,b.y,1./3),Math::Lerp(a.y,b.y,2./3));
		};
		TerminalPair pair{bend(out,along,geometry.southboundFoot,-geometry.ey),
			bend(geometry.northboundFoot,geometry.ey,in,-along)};
		for (const auto* curve : { &pair.exit, &pair.entry })
		{
			if (maximumGrade(*curve) > c.expressway_rampMaximumGrade
				|| curve->minimumHorizontalRadius() < ExpresswayNetwork::minimumCurveRadius(c.expressway_rampSpeed)
				|| !rampCost(*curve,world,crossings,rampHalfWidth())) { return none; }
		}
		if (!rampsClear(pair.exit,pair.entry,world,2*rampHalfWidth())) { return none; }
		return pair;
	}

	/// @brief 1 路線分の生成データ。
	struct Route
	{
		Line line;
		Array<Interchange> interchanges;
		Array<Interchange> services;   ///< PA/SA（station・最寄りの町・名称）
		Optional<Junction> branch;     ///< この路線から分かれる JCT（本線側）
		bool startsAtJunction = false; ///< 支線。始点の上下線は高さを分ける
		Optional<TerminalPair> direct;
		bool inland = false; ///< 海・山で地図端へ抜けられず、最後の IC で一般道に移る支線。
		Carriageway forward, backward;
		String name;
		int number = 0;
		int primaryTown = -1;
	};

	String interchangeName(const Settlement& town, StringView suffix) { return ExpresswayNetwork::routeBaseName(town.name) + String{ suffix }; }
	String interchangeReading(const Settlement& town, StringView suffix) { return town.reading.isEmpty() ? String{} : town.reading + U" " + String{ suffix }; }

	/// @brief IC の候補地で一般道との重なりを避ける前後の余裕 [m]。
	constexpr double kInterchangeLevelMargin = 120;

	/// @param levelClear 一般道に近い候補も後段の縦断・離隔検証に渡す前に、空いた敷地を優先するか。
	/// @brief IC の敷地（町側: 連絡路・料金所・取付道路、反対側: ループ）に一般道が入らないか。
	bool interchangeSiteFree(const World& world, const Line& line, double s, Vec2 townCenter, const TransportClearance& crossings, bool levelClear = true)
	{
		const auto& c = settings();
		const Vec2 right = rightOf(line.tangent(s));
		const double townSide = (townCenter - line.at(s)).dot(right) >= 0 ? 1.0 : -1.0;
		const auto layout = TrumpetLayout::make();
		const double townReach = layout.stemSouth + 30 + c.expressway_tollStemLength + c.expressway_accessLength;
		const double farReach = layout.loopCenter.y + layout.radius + 90;
		// まず交差の少ない位置から選ぶ。実際の可否は上下離隔とランプ縦断で決める。
		const double level = layout.reach() + kInterchangeLevelMargin;
		for (double along = -level; levelClear && along <= level; along += 10)
		{
			if (crossings.interval(line.at(Clamp(s + along, 0.0, line.length())), 12).second > -1e8) { return false; }
		}
		for (double along = -layout.reach(); along <= layout.reach(); along += 40)
		{
			const Vec2 point = line.at(Clamp(s + along, 0.0, line.length()));
			for (double lateral = -farReach; lateral <= townReach; lateral += 35)
			{
				// 町側の連絡路は中心付近だけ、本線沿いは全長を調べる。
				if (lateral > 40 && Abs(along) > 140) { continue; }
				const Vec2 site = point + right * (lateral * townSide);
				if ((levelClear || lateral > layout.stemSouth) && crossings.interval(site, 12).second > -1e8) { return false; }
				// 料金所や取付道路の先が川の中にあると、一般道へつながらない。
				if ((levelClear ? Abs(lateral) > 40 : lateral > layout.stemSouth) && !landAt(world, site)) { return false; }
			}
		}
		return true;
	}

	/// @brief 路線沿いの町へ IC を割り当てる。間隔・端部・JCT からの離隔を守る。
	Array<Interchange> chooseInterchanges(const World& world, const Line& line, const Array<Settlement>& towns, const Array<double>& avoidStations, bool lineEndsAtBorder,
		const TransportClearance& crossings)
	{
		const auto& c = settings();
		struct Candidate { double station; double distance; int town; int priority; };
		Array<Candidate> candidates;
		for (size_t i = 0; i < towns.size(); ++i)
		{
			const auto& town = towns[i];
			if (town.kind == MapGenerator::SettlementKind::RuralSettlement) { continue; }
			const auto [station, distance] = line.nearest(town.center);
			if (distance > c.expressway_interchangeTownDistance + town.radius) { continue; }
			candidates << Candidate{ station, distance, static_cast<int>(i), town.kind == MapGenerator::SettlementKind::RegionalCity ? 0 : 1 };
		}
		candidates.sort_by([](const Candidate& a, const Candidate& b) { return a.priority != b.priority ? a.priority < b.priority : a.distance < b.distance; });
		Array<Interchange> result;
		const double endMargin = c.expressway_interchangeEndMargin + TrumpetLayout::make().auxiliaryReach();
		for (const auto& candidate : candidates)
		{
			// 地図端で終わらない路線は末端 IC を残すため、終点側の余裕を短くしない。
			const double upper = line.length() - (lineEndsAtBorder ? endMargin : TrumpetLayout::make().auxiliaryReach() + 200);
			// 取付道路と本線の跨道部が既存道路と重ならない位置まで、IC を路線方向へずらす。
			// IC の敷地（町側: 連絡路・料金所・取付道路、反対側: ループ）に一般道が入らない位置を探す。
			const auto free = [&](double s, bool levelClear) { return interchangeSiteFree(world, line, s, towns[candidate.town].center, crossings, levelClear); };
			double station = Clamp(candidate.station, endMargin, upper);
			bool placed = false;
			for (const bool levelClear : { true, false })
			{
				for (double shift = 0; shift <= 1200 && !placed; shift += 100)
				{
					for (const double sign : { 1.0, -1.0 })
					{
						const double trial = candidate.station + shift * sign;
						if (trial < endMargin || trial > upper || !free(trial, levelClear)) { continue; }
						station = trial; placed = true; break;
					}
				}
			}
			if (!placed) { continue; }
			if (station <= endMargin - 1 && line.length() < endMargin * 2) { continue; }
			if (result.any([&](const Interchange& other) { return Abs(other.station - station) < c.expressway_interchangeSpacing; })) { continue; }
			if (avoidStations.any([&](double other) { return Abs(other - station) < c.expressway_junctionInterchangeSpacing; })) { continue; }
			result << Interchange{ station, candidate.town, interchangeName(towns[candidate.town], U"IC"), interchangeReading(towns[candidate.town], U"IC") };
		}
		result.sort_by([](const Interchange& a, const Interchange& b) { return a.station < b.station; });
		return result;
	}

	/// @brief IC 間の長い区間の中央付近に PA/SA を置く。縦断が地盤付近で、周囲に一般道がない位置に限る。
	Array<Interchange> chooseServices(const Line& line, const World& world, const TransportClearance& crossings, const Array<Settlement>& towns,
		const Array<double>& occupiedStations)
	{
		const auto& c = settings();
		Array<double> stops = occupiedStations;
		stops << 0.0 << line.length();
		stops.sort();
		Array<Interchange> result;
		for (size_t i = 0; i + 1 < stops.size(); ++i)
		{
			const double gap = stops[i + 1] - stops[i];
			if (gap < c.expressway_serviceMinimumGap) { continue; }
			const double half = c.expressway_serviceLength * .5 + 120;
			const auto suitable = [&](double s)
			{
				if (s - stops[i] < c.expressway_serviceClearance || stops[i + 1] - s < c.expressway_serviceClearance) { return false; }
				for (double along = -half; along <= half; along += 30)
				{
					const double station = Clamp(s + along, 0.0, line.length());
					const Vec2 point = line.at(station), right = rightOf(line.tangent(station));
					if (Abs(line.height(station) - groundAt(world, point)) > 2.5) { return false; }
					for (const double lateral : { -c.expressway_serviceOffset - 40, 0.0, c.expressway_serviceOffset + 40 })
					{
						const Vec2 probe = point + right * lateral;
						if (crossings.interval(probe, 10).second > -1e8 || !landAt(world, probe)) { return false; }
					}
				}
				return true;
			};
			const double middle = (stops[i] + stops[i + 1]) * .5;
			for (double shift = 0; shift <= gap * .3; shift += 150)
			{
				Optional<double> found;
				for (const double sign : { 1.0, -1.0 }) { if (suitable(middle + shift * sign)) { found = middle + shift * sign; break; } }
				if (!found) { continue; }
				const Vec2 point = line.at(*found);
				int nearest = 0; double best = Math::Inf;
				for (size_t t = 0; t < towns.size(); ++t) { const double d = towns[t].center.distanceFromSq(point); if (d < best) { best = d; nearest = static_cast<int>(t); } }
				// 長い区間は休憩施設の大きい SA、それ以外は PA（NEXCO の配置間隔の目安に合わせる）。
				const bool large = gap >= c.expressway_serviceAreaGap;
				result << Interchange{ *found, nearest, interchangeName(towns[nearest], large ? U"SA" : U"PA"), interchangeReading(towns[nearest], large ? U"SA" : U"PA") };
				break;
			}
		}
		return result;
	}

	/// @brief 縦断を解いた後、ランプの勾配・交差・本線の建築限界を満たさない IC を外す。
	void dropUnbuildableInterchanges(const Line& line, const World& world, const TransportClearance& crossings,
		const Array<Settlement>& towns, Array<Interchange>& interchanges)
	{
		interchanges.remove_if([&](const Interchange& ic)
		{
			const auto geometry = trumpetGeometry(line, ic.station, towns[ic.town].center, plannedWay(line), world, crossings);
			if (geometry.failure.isEmpty()) { return false; }
			DBG_LOG(U"[ExpresswayInterchange] dropped name={} station={:.0f} reason={}"_fmt(ic.name, ic.station, geometry.failure));
			return true;
		});
	}

	/// @brief IC が 1 つも残らなかった本線に、建設できる IC を 1 か所探して加える。
	/// @details 現在の縦断のまま、空いた敷地を優先し、次に既存道路を立体交差できる候補も調べる。
	bool addFallbackInterchange(const Line& line, const World& world, const TransportClearance& crossings, const Array<Settlement>& towns,
		const Array<double>& avoidStations, Array<Interchange>& interchanges)
	{
		const auto& c = settings();
		if (towns.isEmpty()) { return false; }
		const double margin = TrumpetLayout::make().reach() + 300;
		if (line.length() < margin * 2) { return false; }
		const auto nearestTown = [&](Vec2 point)
		{
			int nearest = 0; double best = Math::Inf;
			for (size_t i = 0; i < towns.size(); ++i)
			{
				// 農村集落より町を優先して名前と取付先にする。
				const double weight = towns[i].kind == MapGenerator::SettlementKind::RuralSettlement ? 2.0 : 1.0;
				const double d = towns[i].center.distanceFrom(point) * weight;
				if (d < best) { best = d; nearest = static_cast<int>(i); }
			}
			return nearest;
		};
		struct Candidate { double station; int town; };
		Array<Candidate> candidates;
		const auto push = [&](double station, int town)
		{
			if (station < margin || station > line.length() - margin) { return; }
			if (avoidStations.any([&](double other) { return Abs(other - station) < c.expressway_junctionInterchangeSpacing; })) { return; }
			if (candidates.any([&](const Candidate& other) { return Abs(other.station - station) < 60; })) { return; }
			candidates << Candidate{ station, town };
		};
		// 町に近い順（農村集落は後回し）に、最寄りの station から前後へずらした位置。
		Array<int> order;
		for (size_t i = 0; i < towns.size(); ++i) { order << static_cast<int>(i); }
		const auto rank = [&](int i)
		{
			const double distance = Max(0.0, line.nearest(towns[i].center).second - towns[i].radius);
			return distance * (towns[i].kind == MapGenerator::SettlementKind::RuralSettlement ? 3.0 : 1.0);
		};
		order.sort_by([&](int a, int b) { return rank(a) < rank(b); });
		for (const int town : order)
		{
			const double station = line.nearest(towns[town].center).first;
			for (double shift = 0; shift <= 3000; shift += 150)
			{
				push(station + shift, town);
				push(station - shift, town);
			}
		}
		// どの町からも遠い路線でも、本線上を等間隔に調べる。
		for (double station = margin; station <= line.length() - margin; station += 300) { push(station, nearestTown(line.at(station))); }
		for (const bool strict : { true, false })
		{
			for (const auto& candidate : candidates)
			{
				const Vec2 townCenter = towns[candidate.town].center;
				if (interchangeSiteFree(world, line, candidate.station, townCenter, crossings, false) != strict) { continue; }
				if (!trumpetGeometry(line, candidate.station, townCenter, plannedWay(line), world, crossings).failure.isEmpty()) { continue; }
				const auto& town = towns[candidate.town];
				interchanges << Interchange{ candidate.station, candidate.town, interchangeName(town, U"IC"), interchangeReading(town, U"IC") };
				DBG_LOG(U"[ExpresswayInterchange] fallback name={} station={:.0f} strict={}"_fmt(town.name, candidate.station, strict));
				return true;
			}
		}
		DBG_LOG(U"[ExpresswayInterchange] fallback failed candidates={}"_fmt(candidates.size()));
		return false;
	}

	/// @brief 町の外側へ置いた IC 誘導点。市街地の縁の外へ出し、路線軸に寄せる。
	Vec2 interchangeSite(const Settlement& town, Vec2 axisPoint)
	{
		Vec2 outward = axisPoint - town.center;
		if (outward.lengthSq() < 1) { outward = Vec2{ 1, 0 }; }
		outward.normalize();
		// 市街地は地区半径より大きく不規則に広がるので、その向きで最後に市街地と重なる所から測る。
		double edge = town.radius;
		const auto& footprint = town.plan.footprint;
		if (!footprint.empty())
		{
			const Vec2 direction{ outward.dot(town.gridAxisX), outward.dot(town.gridAxisZ) };
			const double reach = town.plan.halfExtent.length();
			for (double distance = edge; distance <= reach; distance += UrbanMorphology::Footprint::kCell)
			{
				if (footprint.outlineDistance(direction * distance) > 0) { edge = distance; }
			}
		}
		return town.center + outward * (edge + settings().expressway_interchangeOffset);
	}

	/// @brief 町の並びから本線の通過点を作る。両端は地図端の陸地、なければ最後の町の先で止める。
	struct Corridor { Array<Vec2> waypoints; bool startBorder = false, endBorder = false; int primaryTown = -1; };

	/// @param attempt 0: 主要都市を順に結ぶ。1: 地図端の着地点を緩めて選び直す。2 以上: 両端の 2 都市だけを通過点にする。
	Optional<Corridor> mainCorridor(const World& world, const Array<Settlement>& towns, uint64 seed, int attempt)
	{
		const auto& c = settings();
		if (towns.isEmpty()) { return none; }
		Array<int> major;
		for (size_t i = 0; i < towns.size(); ++i) { if (towns[i].kind == MapGenerator::SettlementKind::RegionalCity) { major << static_cast<int>(i); } }
		if (major.size() < 2)
		{
			for (size_t i = 0; i < towns.size(); ++i) { if (towns[i].kind == MapGenerator::SettlementKind::LocalTown) { major << static_cast<int>(i); } }
		}
		if (major.size() < 2)
		{
			major.clear();
			for (size_t i = 0; i < towns.size(); ++i) { major << static_cast<int>(i); }
		}
		int first = major[0], second = major[0]; double longest = -1;
		for (const int a : major) for (const int b : major)
		{
			const double distance = towns[a].center.distanceFromSq(towns[b].center);
			if (distance > longest) { longest = distance; first = a; second = b; }
		}
		// 町が 1 つだけなら、地図の中心から町へ向かう軸（中心にあれば種で決めた向き）で地図を横断する。
		Vec2 axis = towns[second].center - towns[first].center;
		if (axis.lengthSq() < 1)
		{
			axis = towns[first].center - Vec2{ WORLD_SIZE * .5, WORLD_SIZE * .5 };
			if (axis.lengthSq() < 1) { axis = (seed >> 9) & 1 ? Vec2{ 1, 0 } : Vec2{ 0, 1 }; }
			axis = Vec2{ -axis.y, axis.x };
		}
		axis = axis.normalized();
		const Vec2 normal{ -axis.y, axis.x };
		struct Stop { double along; Vec2 site; int town; };
		Array<Stop> stops;
		for (const int index : major)
		{
			if (attempt >= 2 && index != first && index != second) { continue; }
			const auto& town = towns[index];
			const Vec2 delta = town.center - towns[first].center;
			const double lateral = delta.dot(normal);
			if (Abs(lateral) > c.expressway_regionalCityAxisDistance) { continue; }
			// 軸上の町は種で決めた側へ外す。
			const Vec2 axisPoint = towns[first].center + axis * delta.dot(axis) + normal * (Abs(lateral) < 1 ? ((seed >> 7) & 1 ? 1.0 : -1.0) : 0.0);
			stops << Stop{ delta.dot(axis), interchangeSite(town, axisPoint), index };
		}
		stops.sort_by([](const Stop& a, const Stop& b) { return a.along < b.along; });
		Corridor corridor;
		int largest = stops.front().town;
		for (const auto& stop : stops) { if (towns[stop.town].radius > towns[largest].radius) { largest = stop.town; } }
		corridor.primaryTown = largest;
		// 本線は必ず地図端から地図端へ抜ける（外部接続）。着地点が見つからなければ条件を緩める。
		const Vec2 head = stops.front().site, tail = stops.back().site;
		const int relax = Min(attempt, 1);
		corridor.waypoints << borderEndpoint(world, head, -axis, relax);
		for (const auto& stop : stops) { corridor.waypoints << stop.site; }
		corridor.waypoints << borderEndpoint(world, tail, axis, relax);
		corridor.startBorder = corridor.endBorder = true;
		const double inset = borderInset();
		for (auto& point : corridor.waypoints) { point = Vec2{ Clamp(point.x, inset, WORLD_SIZE - inset), Clamp(point.y, inset, WORLD_SIZE - inset) }; }
		// 町の誘導点が地図端の着地点より外側（端の近く）にあると線形が折り返すため、近すぎる通過点を外す。
		Array<Vec2> ordered{ corridor.waypoints.front() };
		for (size_t i = 1; i + 1 < corridor.waypoints.size(); ++i)
		{
			if (corridor.waypoints[i].distanceFrom(corridor.waypoints.front()) > 800 && corridor.waypoints[i].distanceFrom(corridor.waypoints.back()) > 800) { ordered << corridor.waypoints[i]; }
		}
		ordered << corridor.waypoints.back();
		corridor.waypoints = std::move(ordered);
		DBG_LOG(U"[ExpresswayCorridorPlan] attempt={} stops={} start=({:.0f},{:.0f}) end=({:.0f},{:.0f})"_fmt(attempt, stops.size(),
			corridor.waypoints.front().x, corridor.waypoints.front().y, corridor.waypoints.back().x, corridor.waypoints.back().y));
		return corridor;
	}

	/// @brief 進行方向から目標へ向くまでの円弧を step ごとに刻む（始点は含まない）。
	Array<Vec2> turnToward(Vec2 from, Vec2 direction, Vec2 target, double radius, double step)
	{
		Array<Vec2> result;
		const double turn = (direction.x * (target - from).y - direction.y * (target - from).x) < 0 ? -1 : 1;
		for (double length = 0; length < radius * Math::Pi; length += step)
		{
			const Vec2 toTarget = target - from;
			const double remaining = turn * std::atan2(direction.x * toTarget.y - direction.y * toTarget.x, direction.dot(toTarget));
			if (toTarget.length() < step * 2 || remaining <= step / radius * .5) { break; }
			from += direction.rotated(turn * step / radius * .5) * step;
			direction.rotate(turn * step / radius);
			result << from;
		}
		return result;
	}

	Optional<Line> routeThrough(const World& world, const AvoidanceGrid& avoid, const Array<Vec2>& waypoints)
	{
		Array<Vec2> coarse{ waypoints.front() };
		for (size_t i = 1; i < waypoints.size(); ++i)
		{
			auto part = searchCorridor(world, avoid, waypoints[i - 1], waypoints[i]);
			if (part.size() < 2) { DBG_LOG(U"[Expressway] corridor failed from={} to={}"_fmt(waypoints[i - 1], waypoints[i])); return none; }
			part.pop_front();
			coarse.append(part);
		}
		auto line = shapeLine(coarse);
		if (line) { DBG_LOG(U"[ExpresswayCorridor] waypoints={} lengthM={:.0f} straightM={:.0f}"_fmt(waypoints.size(), line->length(), waypoints.front().distanceFrom(waypoints.back()))); }
		return line;
	}

	/// @brief JCT から出る枝線。分岐の直線（origin から direction へ lead）の先を、最小曲線半径を守って町への経路へつなぐ。
	/// @details 地形に沿う経路は分岐の向きと無関係に出る。経路を先に整えてから、分岐の直線と少し先の経路点を、
	///   両端の向きに合う 2 つの円弧と直線で結ぶ（均しで合わせると、動かせない分岐側との間に折れが残る）。
	Optional<Line> routeBranch(const World& world, const AvoidanceGrid& avoid, Vec2 origin, Vec2 direction, const Array<Vec2>& stops)
	{
		const auto& c = settings();
		const double step = c.expressway_profileSampleLength;
		const Vec2 lead = origin + direction * c.expressway_junctionBranchLead;
		Array<Vec2> waypoints{ lead }; waypoints.append(stops);
		const auto route = routeThrough(world, avoid, waypoints);
		if (!route) { return none; }
		const auto fits = [&](const Array<Vec2>& points)
		{
			Array<Vec3> raised;
			for (const auto& point : points) { raised << lift(point, 0); }
			const auto curves = RoadAlignment::fit(raised);
			return curves.size() + 1 == raised.size() && curves.all([&](const CubicBezier& curve) { return curve.minimumHorizontalRadius() >= c.expressway_minimumRadius * 1.02; });
		};
		// 円弧と直線の継ぎ目では標本の刻みで半径が小さめに出るので、最小曲線半径の 2 倍で曲げる。
		// 乗る点の候補ごとに線を作り、曲がりきれるもののうち「延長＋曲がる長さ」が最小のものを選ぶ（大回りや U ターンを避ける）。
		const double radius = c.expressway_minimumRadius * 2;
		Optional<Line> best; double bestCost = Math::Inf, bestJoin = 0;
		for (double joinStation = radius * 2; joinStation <= Min(radius * 10, route->length() * .5); joinStation += radius * .5)
		{
			const Vec2 join = route->at(joinStation), back = -route->tangent(joinStation);
			Array<Vec2> out, in;
			for (int pass = 0; pass < 4; ++pass)
			{
				out = turnToward(lead, direction, in.isEmpty() ? join : in.back(), radius, step);
				in = turnToward(join, back, out.isEmpty() ? lead : out.back(), radius, step);
			}
			Line line;
			const auto straight = [&](Vec2 to)
			{
				const Vec2 from = line.points.back();
				const int count = Max(1, static_cast<int>(Math::Round(from.distanceFrom(to) / step)));
				for (int i = 1; i <= count; ++i) { line.points << from.lerp(to, static_cast<double>(i) / count); }
			};
			line.points << origin;
			straight(lead);
			line.points.append(out);
			in.reverse();
			if (in.isEmpty()) { straight(join); }
			else { straight(in.front()); line.points.append(in.slice(1)); line.points << join; }
			for (size_t i = 0; i < route->points.size(); ++i) { if (route->stations[i] > joinStation + step * .7) { line.points << route->points[i]; } }
			line.measure();
			const double cost = line.length() + static_cast<double>(out.size() + in.size()) * step;
			if (cost >= bestCost || !fits(line.points)) { continue; }
			best = std::move(line); bestCost = cost; bestJoin = joinStation;
		}
		if (best) { DBG_LOG(U"[ExpresswayBranch] joinM={:.0f} lengthM={:.0f} bendM={:.0f}"_fmt(bestJoin, best->length(), bestCost - best->length())); }
		return best;
	}

	/// @brief 高速道路の路線番号。並行する一・二桁国道の番号を取る。
	/// @details 高速道路から4km以内で向きがそろう延長が最も長いものを選ぶ。実物の番号は2桁まで（E98 が最大）なので、三桁国道の番号は使わず種から決める。
	int routeNumber(const RoadNetwork& roads, const Line& line, uint64 seed, const HashSet<int>& used)
	{
		constexpr int kLargestNumber = 98;
		constexpr double kReach = 4000;
		int best = 0; double bestScore = 0;
		for (const auto& route : roads.routes())
		{
			if (route.id < 0 || route.kind != RoadRouteKind::NationalRoute || route.number <= 0 || route.number > kLargestNumber || used.contains(route.number)) { continue; }
			double parallel = 0;
			for (const int id : route.edgeIds)
			{
				const auto curve = roads.getBezier(id); if (!curve) { continue; }
				const Vec2 middle = flat(curve->positionAt(curve->totalLength * .5f));
				const auto [station, distance] = line.nearest(middle);
				const Vec3 t = curve->tangentAt(curve->totalLength * .5f);
				if (distance < kReach && Abs(Vec2{ t.x, t.z }.normalized().dot(line.tangent(station))) > .7) { parallel += curve->totalLength; }
			}
			if (parallel >= 1000 && parallel > bestScore) { bestScore = parallel; best = route.number; }
		}
		if (best > 0) { return best; }
		int number = 1 + static_cast<int>(seed % kLargestNumber);
		for (int i = 0; i < kLargestNumber && used.contains(number); ++i) { number = number % kLargestNumber + 1; }
		return number;
	}

	/// @brief 既存道路の近くでは土工で地盤を動かさない（一般道の路面と擁壁の整合を保つ）。
	class OccupiedGround
	{
	public:
		void addCurve(const CubicBezier& curve)
		{
			for (float arc = 0; arc <= curve.totalLength; arc += 12) { const Vec3 p = curve.positionAt(arc); m_cells.insert(key(static_cast<int>(p.x / kCell), static_cast<int>(p.z / kCell))); }
		}
		[[nodiscard]] bool near(Vec2 point, double distance) const
		{
			const int x = static_cast<int>(point.x / kCell), z = static_cast<int>(point.y / kCell), range = static_cast<int>(Ceil(distance / kCell));
			for (int dz = -range; dz <= range; ++dz) for (int dx = -range; dx <= range; ++dx) { if (m_cells.contains(key(x + dx, z + dz))) { return true; } }
			return false;
		}
	private:
		static constexpr double kCell = 32;
		static int64 key(int x, int z) { return (static_cast<int64>(x) << 32) | static_cast<uint32>(z); }
		HashSet<int64> m_cells;
	};
}

namespace ExpresswayNetwork
{
	double minimumCurveRadius(double speed)
	{
		// 道路構造令 第15条: 120→710m, 100→460m, 80→280m, 60→150m, 50→100m, 40→60m, 30→30m。
		constexpr std::array<std::pair<double, double>, 7> table{ { { 30, 30 }, { 40, 60 }, { 50, 100 }, { 60, 150 }, { 80, 280 }, { 100, 460 }, { 120, 710 } } };
		if (speed <= table.front().first) { return table.front().second; }
		for (size_t i = 1; i < table.size(); ++i)
		{
			if (speed <= table[i].first)
			{
				const double t = (speed - table[i - 1].first) / (table[i].first - table[i - 1].first);
				return Math::Lerp(table[i - 1].second, table[i].second, t);
			}
		}
		return table.back().second;
	}

	String displayName(StringView name)
	{
		String result{ name };
		result.replace(U"自動車道", U"道");
		result.replace(U"高速", U"");
		return result.trimmed();
	}

	String routeBaseName(StringView place)
	{
		String result = String{ place }.trimmed();
		for (const StringView suffix : { U"自動車道", U"高速道路", U"高速" }) { if (result.ends_with(suffix)) { result = result.substr(0, result.size() - suffix.size()); } }
		if (result.size() > 1 && result.ends_with(U"市")) { result.pop_back(); }
		return result.isEmpty() ? String{ U"中央" } : result;
	}

	/// @brief 料金所から順に、分割後の交差点で実際に出入りできる国道を探す。立体交差は含めない。
	static int connectedNationalRoute(const RoadNetwork& roads, const Array<int>& ids)
	{
		for (const int id : ids)
		{
			const auto* edge = roads.getEdge(id);
			if (!edge) { continue; }
			const auto& moves = roads.getNode(edge->nodeB)->laneConnections;
			for (const auto& turn : moves)
			{
				if (turn.fromEdgeId != id) { continue; }
				const auto* arm = roads.getEdge(turn.toEdgeId);
				if (!arm) { continue; }
				for (const int routeId : arm->routeIds)
				{
					const auto* route = roads.getRoute(routeId);
					if (!route || route->kind != RoadRouteKind::NationalRoute || route->number <= 0) { continue; }
					if (moves.any([&](const LaneConnection& back)
					{
						const auto* from = roads.getEdge(back.fromEdgeId);
						return back.toEdgeId == id && from && from->routeIds.contains(routeId);
					})) { return route->number; }
				}
			}
		}
		return 0;
	}

	Optional<int> connectAccess(RoadNetwork& roads, const World& world, int outer, Vec2 outward,
		const RoadSpans& motorway, Array<int>& accessEdges, StringView name)
	{
		const auto& c = settings();
		RoadEdge connector;
		connector.roadType = RoadType::Arterial;
		GeneratedStreet::apply(connector, GeneratedStreet::describe(GeneratedStreet::Role::Street16));
		struct Target { int node; double score; };
		const auto* terminal = roads.getNode(outer);
		if (!terminal) { return none; }
		const Vec3 outerPosition = terminal->position;
		// 失敗した接続先のすぐ隣は同じ理由で失敗しやすいので、離れた接続先へ順に替える。
		Array<Vec2> tried;
		HashSet<int> cutsOutside;
		for (const double radius : { c.expressway_accessConnectRadius, c.expressway_accessConnectRadius * 4 })
		{
			Array<Target> targets;
			Array<int> outsideEnds;
			for (const auto& candidate : roads.nodes())
			{
				if (candidate.id < 0 || candidate.id == outer || candidate.attachments.isEmpty() || cutsOutside.contains(candidate.id)) { continue; }
				// 地図端の出入口に直結すると、分岐点になって外部流入が失われる。
				if (candidate.attachments.size() == 1 && OutsideConnections::borderDistance(candidate.position) <= c.traffic_outsideBorderDistance)
				{
					const auto* edge = roads.getEdge(candidate.attachments.front().edgeId);
					if (edge && edge->hasRoadLanes() && edge->length >= OutsideConnections::kMinimumEdgeLength)
					{
						outsideEnds << candidate.id;
						continue;
					}
				}
				const double distance = flat(candidate.position).distanceFrom(flat(outerPosition));
				if (distance > radius || distance < 30) { continue; }
				bool ordinary = false, arterial = false;
				for (const auto& attachment : candidate.attachments)
				{
					const auto* edge = roads.getEdge(attachment.edgeId);
					if (!edge || edge->roadType == RoadType::Expressway || edge->useElevation || !edge->hasRoadLanes() || accessEdges.contains(edge->id)) { ordinary = false; break; }
					ordinary = true; arterial |= edge->roadType == RoadType::Arterial;
				}
				if (!ordinary) { continue; }
				const double toward = (flat(candidate.position) - flat(outerPosition)).normalized().dot(outward);
				targets << Target{ candidate.id, distance * (arterial ? .6 : 1.0) * (toward > -.2 ? 1.0 : 2.5) };
			}
			targets.sort_by([](const Target& a, const Target& b) { return a.score < b.score; });
			constexpr double kTargetSeparation = 300;
			constexpr int kAttemptsPerRadius = 8;
			int attempts = 0;
			for (const Target& target : targets)
			{
				if (attempts >= kAttemptsPerRadius) { break; }
				const Vec3 goal = roads.getNode(target.node)->position;
				if (tried.any([&](Vec2 point) { return point.distanceFrom(flat(goal)) < kTargetSeparation; })) { continue; }
				tried << flat(goal);
				++attempts;
				const auto found = RoadAlignment::find(world, outerPosition, goal, RoadType::Arterial, 30000);
				const bool blocked = found && motorway.blocks(found->curves, connector.totalWidth() * .5, world);
				if (!found || blocked) { DBG_LOG(U"[ExpresswayAccess] name={} target=({:.0f},{:.0f}) reason={}"_fmt(name, goal.x, goal.z, blocked ? U"crosses-mainline" : U"no-route")); continue; }

				// 端部に届き得る線形だけを仮設し、交差分割で残る実弧長を判定する。高架や曲線の近接だけでは棄却しない。
				constexpr float kSnap = .5f;
				const double inset = c.traffic_outsideBorderDistance + OutsideConnections::kMinimumEdgeLength + kSnap;
				Optional<RoadNetwork> trial;
				if (!outsideEnds.isEmpty() && found->curves.any([&](const CubicBezier& curve)
				{
					return !insideWorld(flat(curve.p0), inset) || !insideWorld(flat(curve.p1), inset)
						|| !insideWorld(flat(curve.p2), inset) || !insideWorld(flat(curve.p3), inset);
				})) { trial.emplace(roads); }
				auto& network = trial ? *trial : roads;
				auto ids = RoadAutoPlace::buildAlignment(network, world, found->curves, connector, kSnap);
				if (ids.isEmpty()) { DBG_LOG(U"[ExpresswayAccess] name={} target=({:.0f},{:.0f}) reason=placement"_fmt(name, goal.x, goal.z)); continue; }
				for (const int id : ids) { network.getEdge(id)->edgeState = EdgeState::Open; }
				network.resolveIntersections(*std::min_element(ids.begin(), ids.end()), &ids);
				if (trial && outsideEnds.any([&](int nodeId)
				{
					const auto* node = std::as_const(network).getNode(nodeId);
					if (!node || node->attachments.size() != 1) { return true; }
					const auto* edge = std::as_const(network).getEdge(node->attachments.front().edgeId);
					return !edge || edge->length < OutsideConnections::kMinimumEdgeLength;
				}))
				{
					DBG_LOG(U"[ExpresswayAccess] name={} target=({:.0f},{:.0f}) reason=outside-end"_fmt(name, goal.x, goal.z));
					// 分割位置は少しの向きの違いでも変わるため、同じ接続先だけを再試行から外す。
					cutsOutside.insert(target.node);
					tried.pop_back();
					continue;
				}
				if (trial) { roads = std::move(*trial); }
				for (const int id : ids) { if (auto* edge = roads.getEdge(id)) { edge->edgeState = EdgeState::Open; accessEdges << id; } }
				return connectedNationalRoute(roads, ids);
			}
		}
		return none;
	}

	static Optional<Summary> tryGenerate(uint64 seed, World& world, RoadNetwork& original, const Array<MapGenerator::Settlement>& settlements, bool allowBranch)
	{
		const Stopwatch timer{ StartImmediately::Yes };
		const auto& c = settings();
		Summary summary;
		if (!c.expressway_enabled || c.expressway_maximumLines <= 0 || settlements.isEmpty()) { return summary; }

		// 既存道路の立体交差判定と土工の除外範囲は、高速道路を足す前の道路網で作る。
		const TransportClearance crossings{ &original, world };
		const AvoidanceGrid avoid{ settlements, original };
		OccupiedGround occupied;
		for (const auto& edge : original.edges()) { if (edge.id >= 0 && edge.hasRoadLanes()) { if (const auto curve = original.getBezier(edge.id)) { occupied.addCurve(*curve); } } }

		// 本線は必ず地図端から地図端へ抜け、IC を 1 つ以上持つ。成立しなければ通過点・着地点・勾配を緩めて計画し直す。
		Array<Route> routes;
		Optional<Corridor> corridor;
		constexpr int kPlanAttempts = 4;
		bool planned = false;
		for (int attempt = 0; attempt < kPlanAttempts && !planned; ++attempt)
		{
			const bool lastAttempt = attempt + 1 == kPlanAttempts;
			// 最後の試行だけ最急縦断勾配を 1.5 倍（4% → 6%: 山地部の設計速度相当）まで許す。
			const double mainGrade = Min(.08, c.expressway_maximumGrade * (lastAttempt ? 1.5 : 1.0));
			routes.clear();
			corridor = mainCorridor(world, settlements, seed, attempt);
			if (!corridor) { DBG_LOG(U"[Expressway] skipped reason=no-towns"); return summary; }
			{
				auto line = routeThrough(world, avoid, corridor->waypoints);
				if (!line) { DBG_LOG(U"[Expressway] retry attempt={} reason=no-mainline-corridor"_fmt(attempt)); continue; }
				Route first;
				first.line = std::move(*line);
				// 3 回目は山地を長大トンネル（土被り 4 倍まで）・高橋脚（2 倍まで）で抜ける。
				// 最後の試行は土被りの上限を外し（下限は railway_minimumAltitude）、高架も 3 倍まで許して本線を必ず通す。
				first.line.structureScale = lastAttempt ? 1000.0 : attempt >= 2 ? 4.0 : 1.0;
				first.line.viaductScale = lastAttempt ? 3.0 : attempt >= 2 ? 2.0 : 1.0;
				first.primaryTown = corridor->primaryTown;
				routes << std::move(first);
			}

			// ---- JCT: 本線から離れた町へ支線を出す（Y 型の片方向 JCT） ----
			if (allowBranch && c.expressway_maximumLines >= 2 && !lastAttempt)
			{
				int target = -1; double farthest = c.expressway_junctionTargetDistance;
				for (size_t i = 0; i < settlements.size(); ++i)
				{
					const auto& town = settlements[i];
					if (town.kind == MapGenerator::SettlementKind::RuralSettlement) { continue; }
					const double distance = routes.front().line.nearest(town.center).second - Max<double>(town.radius, town.plan.footprint.empty() ? 0.0 : Min(town.plan.halfExtent.x, town.plan.halfExtent.y));
					const double score = distance * (town.kind == MapGenerator::SettlementKind::RegionalCity ? 1.6 : 1.0);
					if (distance > c.expressway_junctionTargetDistance && score > farthest) { farthest = score; target = static_cast<int>(i); }
				}
				const double guard = c.expressway_junctionMergeLength + 900;
				if (target >= 0 && routes.front().line.length() > guard * 2)
				{
					Junction junction;
					junction.target = target;
					const auto& baseLine = routes.front().line;
					junction.station = Clamp(baseLine.nearest(settlements[target].center).first, guard, baseLine.length() - guard);
					{
						// JCT の位置は、町に近い所からのずれ・一般道との重なり・水面・起伏を費用にして、最も安い所を選ぶ。
						constexpr double kReach = 12000, kStep = 150;       // 探す範囲と刻み（m）
						constexpr double kRoadCost = 20000;                 // 連絡路の区間に一般道が入り、追加の立体交差が必要
						constexpr double kWaterCost = 12000;                // 敷地がすべて水面の場合。割合に比例
						constexpr double kReliefCost = 60;                  // 敷地の高低差 1m あたり
						const double preferred = junction.station;
						double bestCost = Math::Inf;
						for (double shift = -kReach; shift <= kReach; shift += kStep)
						{
							const double trial = preferred + shift;
							if (trial < guard || trial > baseLine.length() - guard || Abs(shift) >= bestCost) { continue; }
							const int side = (settlements[target].center - baseLine.at(trial)).dot(rightOf(baseLine.tangent(trial))) < 0 ? 1 : -1;
							const double reach = c.expressway_junctionMergeLength + 400;
							const double from = Min(trial - side * reach, trial + side * reach), to = Max(trial - side * reach, trial + side * reach);
							int samples = 0, water = 0; bool road = false;
							double low = Math::Inf, high = -Math::Inf;
							for (double station = from; station <= to; station += 30)
							{
								const double s = Clamp(station, 0.0, baseLine.length());
								const Vec2 center = baseLine.at(s), right = rightOf(baseLine.tangent(s));
								for (const double lateral : { -40.0, 0.0, 40.0, c.expressway_junctionBranchOffset * side * -1.0 - 20 * side })
								{
									const Vec2 point = center + right * lateral;
									road |= (station - trial) * side <= 400 && crossings.interval(point, 12).second > -1e8;
									const double ground = groundAt(world, point);
									++samples; water += !landAt(world, point); low = Min(low, ground); high = Max(high, ground);
								}
							}
							const double cost = Abs(shift) + (road ? kRoadCost : 0) + kWaterCost * water / Max(1, samples) + kReliefCost * (high - low);
							if (cost < bestCost) { bestCost = cost; junction.station = trial; }
						}
						DBG_LOG(U"[ExpresswayJunctionSite] station={:.0f} shift={:.0f} cost={:.0f}"_fmt(junction.station, junction.station - preferred, bestCost));
					}
					const Vec2 center = routes.front().line.at(junction.station), t = routes.front().line.tangent(junction.station);
					// 目標が中心線の左なら station 増加側の車道（左側）から分岐する。
					junction.side = (settlements[target].center - center).dot(rightOf(t)) < 0 ? 1 : -1;
					const Vec2 u = t * junction.side, left = -rightOf(u);
					const double angle = Math::ToRadians(c.expressway_junctionBranchAngle);
					junction.direction = (u * Cos(angle) + left * Sin(angle)).normalized();
					junction.origin = center + left * c.expressway_junctionBranchOffset;
					// JCT 名は最寄りの町名（CSL: 地区名を JCT 名に使う）。
					int nearestTown = target; double best = Math::Inf;
					for (size_t i = 0; i < settlements.size(); ++i)
					{
						if (settlements[i].kind == MapGenerator::SettlementKind::RuralSettlement) { continue; }
						const double d = settlements[i].center.distanceFromSq(center);
						if (d < best) { best = d; nearestTown = static_cast<int>(i); }
					}
					junction.name = interchangeName(settlements[nearestTown], U"JCT");
					junction.reading = interchangeReading(settlements[nearestTown], U"JCT");
					const auto& town = settlements[target];
					const Vec2 site = interchangeSite(town, junction.origin);
					Array<Vec2> stops{ site };
					const Vec2 onward = (town.center - center).normalized();
					const auto border = borderLanding(world, site, onward);
					if (border) { stops << *border; }
					else { stops << site + onward * c.expressway_lineEndLead; }
					if (auto line = routeBranch(world, avoid, junction.origin, junction.direction, stops))
					{
						Route branch;
						branch.line = std::move(*line);
						branch.startsAtJunction = true;
						branch.inland = !border;
						branch.primaryTown = target;
						routes.front().branch = junction;
						routes << std::move(branch);
					}
					else { DBG_LOG(U"[Expressway] junction skipped reason=no-branch-corridor target={}"_fmt(town.name)); }
				}
			}
			Route& mainRoute = routes.front();

			// ---- IC と縦断 ----
			Array<double> mainAvoid;
			if (mainRoute.branch) { mainAvoid << mainRoute.branch->station; }
			mainRoute.interchanges = chooseInterchanges(world, mainRoute.line, settlements, mainAvoid, corridor->endBorder, crossings);
			{
				const double start = groundAt(world, mainRoute.line.points.front()) + 1, end = groundAt(world, mainRoute.line.points.back()) + 1;
				if (!solveProfile(mainRoute.line, world, crossings, start, end, mainGrade))
				{
					DBG_LOG(U"[Expressway] retry attempt={} reason=mainline-profile-infeasible lengthM={:.0f}"_fmt(attempt, mainRoute.line.length()));
					continue;
				}
				dropUnbuildableInterchanges(mainRoute.line, world, crossings, settlements, mainRoute.interchanges);
				if (mainRoute.interchanges.isEmpty()
					&& !addFallbackInterchange(mainRoute.line, world, crossings, settlements, mainAvoid, mainRoute.interchanges)
					&& mainRoute.branch)
				{
					DBG_LOG(U"[Expressway] junction dropped reason=interchange-required");
					mainRoute.branch.reset(); routes.resize(1); mainAvoid.clear();
					addFallbackInterchange(mainRoute.line, world, crossings, settlements, mainAvoid, mainRoute.interchanges);
				}
				if (mainRoute.interchanges.isEmpty() && !lastAttempt) { DBG_LOG(U"[Expressway] retry attempt={} reason=no-buildable-interchange"_fmt(attempt)); continue; }
				mainRoute.interchanges.sort_by([](const Interchange& a, const Interchange& b) { return a.station < b.station; });
			}
			DBG_LOG(U"[ExpresswayPlan] attempt={} lengthKm={:.1f} interchanges={} junction={} grade={:.3f}"_fmt(
				attempt, routes.front().line.length() / 1000.0, routes.front().interchanges.size(), routes.front().branch.has_value(), mainGrade));
			planned = true;
		}
		if (!planned) { DBG_LOG(U"[Expressway] skipped reason=no-feasible-mainline attempts={}"_fmt(kPlanAttempts)); return summary; }
		Route& mainRoute = routes.front();
		const double splitLength = Max(100.0, c.expressway_junctionSplitLength);
		Optional<JunctionRamps> junctionRamps;
		if (routes.size() > 1)
		{
			auto& branch = routes[1];
			const auto& junction = *mainRoute.branch;
			const double flyover = c.expressway_junctionFlyoverClearance;
			Array<JunctionRamps> options;
			for (const double separation : { flyover, -flyover })
			{
				if (auto option = junctionOption(mainRoute.line, junction, branch.line, separation, world, crossings))
				{
					options << std::move(*option);
				}
			}
			options.sort_by([](const auto& a, const auto& b) { return a.cost < b.cost; });
			const double grade = c.expressway_maximumGrade - flyover * .5 / splitLength;
			const double end = groundAt(world, branch.line.points.back()) + 1;
			for (const auto& option : options)
			{
				const double start = mainRoute.line.height(junction.station) + option.separation * .5;
				if (grade <= 0 || !solveProfile(branch.line, world, crossings, start, end, grade, option.separation)) { continue; }
				branch.interchanges = chooseInterchanges(world, branch.line, settlements, { 0.0 }, !branch.inland, crossings);
				dropUnbuildableInterchanges(branch.line, world, crossings, settlements, branch.interchanges);
				if (branch.interchanges.isEmpty()
					&& !addFallbackInterchange(branch.line, world, crossings, settlements, { 0.0 }, branch.interchanges)) { continue; }
				if (branch.inland)
				{
					branch.interchanges.sort_by([](const auto& a, const auto& b) { return a.station < b.station; });
					if (branch.interchanges.back().station < splitLength + TrumpetLayout::make().auxiliaryReach()) { continue; }
				}
				junctionRamps = option;
				DBG_LOG(U"[ExpresswayJunction] name={} station={:.0f} separation={:.1f} cost={:.0f} divergeGrade={:.4f} mergeGrade={:.4f}"_fmt(
					junction.name, option.crossingStation, option.separation, option.cost, maximumGrade(option.diverge), maximumGrade(option.merge)));
				break;
			}
			if (!junctionRamps)
			{
				DBG_LOG(U"[Expressway] junction skipped station={:.0f} reason={} options={}"_fmt(junction.station,
					options.isEmpty() ? U"ramp-clearance" : U"branch-profile-or-interchange", options.size()));
				routes.pop_back(); mainRoute.branch.reset();
			}
		}
		const double separation = junctionRamps ? junctionRamps->separation : 0;
		const HeightOffset branchOut = [=](double s) { return -splitOffset(s, separation); };
		const HeightOffset branchIn = [=](double s) { return splitOffset(s, separation); };

		// 分岐・料金所・取付道が揃うまで既存網を変更しない。土工は接続確認後に限る。
		RoadNetwork roads = original;
		const bool requiresAccess = std::any_of(original.edges().begin(), original.edges().end(), [](const RoadEdge& edge)
		{
			return edge.id >= 0 && edge.hasRoadLanes() && edge.roadType != RoadType::Expressway;
		});
		// ---- 上下線の構築 ----
		Array<int> mainlineEdges, rampEdges, accessEdges;
		HashSet<int> plazaEdges;  ///< 料金所広場とその前後（取付道路に接するが、盛土・切土で地上に置く）
		HashSet<int> usedNumbers;
		for (size_t index = 0; index < routes.size(); ++index)
		{
			auto& route = routes[index];
			Array<double> forced, optional, crossingStations;
			for (const auto& ic : route.interchanges)
			{
				crossingStations << ic.station;
				// 町の側で分合流の位置が入れ替わるため、両方の向きの節点を置く。
				const auto layout = TrumpetLayout::make();
				for (const double along : { layout.loopLead, layout.farMerge, layout.nearRamp, -layout.nearRamp, -layout.loopLead, -layout.farMerge }) { forced << ic.station + along; }
				// 変速車線の始終点（すり付けの端）にも節点を置く。
				const double taper = c.expressway_auxiliaryTaperLength, decelerate = c.expressway_decelerationLaneLength, accelerate = c.expressway_accelerationLaneLength;
				for (const double along : { layout.loopLead - decelerate, layout.loopLead - decelerate - taper, layout.farMerge + accelerate, layout.farMerge + accelerate + taper,
					layout.nearRamp + decelerate, layout.nearRamp + decelerate + taper, layout.nearRamp + accelerate, layout.nearRamp + accelerate + taper })
				{
					optional << ic.station + along << ic.station - along;
				}
			}
			if (index == 0 && junctionRamps)
			{
				const int near = mainRoute.branch->side;
				forced << junctionRamps->divergeStation << junctionRamps->mergeStation;
				crossingStations << junctionRamps->crossingStation;
				optional << junctionRamps->divergeStation - near * c.expressway_decelerationLaneLength << junctionRamps->divergeStation - near * (c.expressway_decelerationLaneLength + c.expressway_auxiliaryTaperLength);
				optional << junctionRamps->mergeStation - near * c.expressway_accelerationLaneLength << junctionRamps->mergeStation - near * (c.expressway_accelerationLaneLength + c.expressway_auxiliaryTaperLength);
			}
			{
				Array<double> served;
				for (const auto& ic : route.interchanges) { served << ic.station; }
				if (index == 0 && mainRoute.branch) { served << mainRoute.branch->station; }
				if (route.startsAtJunction) { served << 0.0; }
				route.services = chooseServices(route.line, world, crossings, settlements, served);
				for (const auto& service : route.services)
				{
					const double half = c.expressway_serviceLength * .5, taper = c.expressway_auxiliaryTaperLength;
					forced << service.station - half << service.station + half;
					for (const double along : { half + c.expressway_decelerationLaneLength, half + c.expressway_decelerationLaneLength + taper,
						half + c.expressway_accelerationLaneLength, half + c.expressway_accelerationLaneLength + taper })
					{
						optional << service.station - along << service.station + along;
					}
				}
			}
			if (route.startsAtJunction) { forced << splitLength; }
			const auto stations = nodeStations(route.line, forced, optional, crossingStations);
			auto forwardStations = stations, backwardStations = stations;
			if (route.inland)
			{
				// 最後の IC で出路は流出ランプへ、帰路は流入ランプから直結する。
				// ランプの接点は上下線で異なる。両方を同じ位置で切ると逆側に行き止まりが残る。
				const auto& last = route.interchanges.back();
				const auto geometry = trumpetGeometry(route.line, last.station, settlements[last.town].center, plannedWay(route.line), world, crossings);
				const auto& plan = geometry.plan;
				route.direct = terminalPair(route.line, geometry, world, crossings);
				const double out = last.station + (!route.direct && geometry.townSide > 0 ? plan.loopLead : -plan.nearRamp);
				const double in = last.station - (route.direct || geometry.townSide > 0 ? plan.nearRamp : plan.farMerge);
				forwardStations.remove_if([&](double station) { return station > out + .01; });
				backwardStations.remove_if([&](double station) { return station > in + .01; });
				route.services.remove_if([&](const auto& stop) { return stop.station + c.expressway_serviceLength*.5 >= Min(out,in); });
			}
			const auto forwardOffset = route.startsAtJunction ? branchOut : HeightOffset{};
			const auto backwardOffset = route.startsAtJunction ? branchIn : HeightOffset{};
			auto forward = buildCarriageway(roads, world, route.line, forwardStations, 1, forwardOffset, mainlineEdges, !route.startsAtJunction, !route.inland);
			auto backward = buildCarriageway(roads, world, route.line, backwardStations, -1, backwardOffset, mainlineEdges, !route.startsAtJunction, !route.inland);
			if (!forward || !backward) { DBG_LOG(U"[Expressway] carriageway build failed route={}"_fmt(index)); return none; }
			route.forward = std::move(*forward); route.backward = std::move(*backward);
			const auto& town = settlements[Max(0, route.primaryTown)];
			route.number = routeNumber(roads, route.line, seed + index * 31, usedNumbers);
			usedNumbers.insert(route.number);
			route.name = U"E{} {}自動車道"_fmt(route.number, routeBaseName(town.name));
			Array<int> routeEdges = route.forward.edges;
			routeEdges.append(route.backward.edges);
			roads.addRoute(RoadRouteKind::Expressway, route.name, std::move(routeEdges), route.number);
			summary.lengthKm += (route.forward.arcs.back() + route.backward.arcs.back()) / 2000.0;
			++summary.lines;
			DBG_LOG(U"[ExpresswayLine] name={} lengthKm={:.1f} nodes={} interchanges={} branch={}"_fmt(
				route.name, (route.forward.arcs.back() + route.backward.arcs.back()) / 2000.0, route.forward.nodes.size(), route.interchanges.size(), route.startsAtJunction));
		}

		const auto signRoute = [&](size_t index)
		{
			const auto& route = routes[index];
			const String name = route.name.includes(U' ') ? route.name.substr(route.name.indexOf(U' ') + 1) : route.name;
			const String reading = route.primaryTown >= 0 ? settlements[static_cast<size_t>(route.primaryTown)].reading : String{};
			return SignRoute{ U"E{}"_fmt(route.number), ExpresswayNetwork::displayName(name), reading.uppercased() + U" EXP" };
		};
		// ---- IC（トランペット型: 遠い側の流出はループ、連絡路は本線を跨いで料金所へ） ----
		// ---- 変速車線: 分流点の手前に減速車線、合流点の先に加速車線（平行式、すり付け付き） ----
		// 本線エッジごとに A 端・B 端の変速車線の幅を集め、路側設備を作り直すときに断面へ反映する。
		HashTable<int, std::pair<float, float>> auxiliary;
		HashSet<int> auxiliaryNodes;
		const auto addAuxiliary = [&](const Carriageway& way, int node, bool merge)
		{
			const auto found = std::find(way.nodes.begin(), way.nodes.end(), node);
			if (found == way.nodes.end()) { return; }
			const size_t k = static_cast<size_t>(found - way.nodes.begin());
			const double full = merge ? c.expressway_accelerationLaneLength : c.expressway_decelerationLaneLength, taper = c.expressway_auxiliaryTaperLength;
			const auto widthAt = [&](double distance) { return static_cast<float>(c.expressway_laneWidth * Clamp(1 - (distance - full) / taper, 0.0, 1.0)); };
			for (size_t j = 0; j < way.edges.size(); ++j)
			{
				// 合流は下流側（走行距離が増える側）、分流は上流側の区間。距離は分合流点から測る。
				const double a = merge ? way.arcs[j] - way.arcs[k] : way.arcs[k] - way.arcs[j];
				const double b = merge ? way.arcs[j + 1] - way.arcs[k] : way.arcs[k] - way.arcs[j + 1];
				const double near = Min(a, b);
				if (near < -1e-6 || near >= full + taper) { continue; }
				auto& widths = auxiliary[way.edges[j]];
				widths.first = Max(widths.first, widthAt(a)); widths.second = Max(widths.second, widthAt(b));
				auxiliaryNodes.insert(way.nodes[j]); auxiliaryNodes.insert(way.nodes[j + 1]);
			}
		};
		// ランプの本線側の端を変速車線の中心へ寄せる（ランプの車線中心 → 変速車線の中心）。
		const float auxiliaryShift = -static_cast<float>(c.expressway_lanesPerDirection * c.expressway_laneWidth * .5 + c.expressway_laneWidth * .5);
		const auto shiftRamp = [&](const Optional<int>& id, bool atB)
		{
			if (!id) { return; }
			if (auto* edge = roads.getEdge(*id)) { ExpresswayCrossSection::shiftRampEnd(*edge, atB, auxiliaryShift); auxiliaryNodes.insert(edge->nodeA); auxiliaryNodes.insert(edge->nodeB); }
		};
		RoadSpans motorway;
		for (const int id : mainlineEdges) { motorway.add(roads, id); }
		Array<Array<int>> divergeIndices(routes.size() * 2);
		Array<ExitSigns> pendingSigns;
		Array<std::pair<size_t, int>> pendingMerges;  ///< 合流（加速車線）のある車道と節点の添字。先で方面及び距離を出す
		/// @brief 出来た IC（方面・距離の標識の行き先に使う）。
		struct BuiltExit { double station = 0; String number; SignPlace place, town; }; ///< place は IC 名、town は IC の町
		Array<Array<BuiltExit>> builtExits(routes.size());
		/// @brief 料金所の先の分岐（方面の門型）と取付道路の入口標識に使う情報。
		struct TollSplit
		{
			size_t route = 0; int stem = -1, access = -1; bool farLeft = true;
			size_t farIndex = 0, nearIndex = 0; double farMerge = 0, nearMerge = 0; String number; SignPlace entrance;
		};
		Array<TollSplit> tollSplits;
		const auto placeOf = [&](size_t town) { return SignPlace{ ExpresswayNetwork::routeBaseName(settlements[town].name), PlaceNameFormat::capitalizeReading(settlements[town].reading) }; };
		// IC の出口の行き先: IC の町と、出口に近いもう 1 つの町（12km 以内）。
		const auto exitPlaces = [&](size_t town, Vec2 point)
		{
			Array<SignPlace> places{ placeOf(town) };
			Optional<size_t> second; double nearest = 12000;
			for (size_t i = 0; i < settlements.size(); ++i)
			{
				if (i == town || placeOf(i).name == places.front().name) { continue; }
				const double distance = settlements[i].center.distanceFrom(point);
				if (distance < nearest) { nearest = distance; second = i; }
			}
			if (second) { places << placeOf(*second); }
			return places;
		};
		for (size_t index = 0; index < routes.size(); ++index)
		{
			auto& route = routes[index];
			for (const auto& ic : route.interchanges)
			{
				const bool terminal = route.inland && &ic == &route.interchanges.back();
				auto geometry = trumpetGeometry(route.line, ic.station, settlements[ic.town].center, [&](double station, int side) -> Optional<Vec3>
				{
					if (terminal) { return carriagewayPoint(route.line, station, side, {}); }
					const int node = (side > 0 ? route.forward : route.backward).nodeAt(station);
					return node < 0 ? Optional<Vec3>{} : Optional<Vec3>{ roads.getNode(node)->position };
				}, world, crossings);
				if (!geometry.failure.isEmpty()) { DBG_LOG(U"[ExpresswayInterchange] skipped name={} reason={}"_fmt(ic.name, geometry.failure)); continue; }
				const auto& plan = geometry.plan;
				const auto& pieces = geometry.pieces;
				const double s = ic.station;
				const int townSide = geometry.townSide;
				const Vec2 ey = geometry.ey, farTravel = geometry.farTravel, nearTravel = geometry.nearTravel, plazaPoint = geometry.plazaPoint;
				const Vec3 loopEntry = geometry.loopEntry, loopRight = geometry.loopRight, loopTop = geometry.loopTop, southboundTop = geometry.southboundTop;
				const Vec3 northboundTop = geometry.northboundTop, overLoop = geometry.overLoop, southboundFoot = geometry.southboundFoot, northboundFoot = geometry.northboundFoot;
				const Vec3 plazaStart = geometry.plazaStart;
				const auto stationOf = [&](double x) { return s + townSide * x; };
				const auto& nearWay = townSide > 0 ? route.backward : route.forward;
				const auto& farWay = townSide > 0 ? route.forward : route.backward;
				const int farDiverge = farWay.nodeAt(stationOf(plan.loopLead)), farMerge = farWay.nodeAt(stationOf(plan.farMerge));
				const int nearDiverge = nearWay.nodeAt(stationOf(plan.nearRamp)), nearMerge = nearWay.nodeAt(stationOf(-plan.nearRamp));
				const auto position = [&](int node) { return roads.getNode(node)->position; };
				// 節点を作り、曲線ごとに 1 車線のランプを張る。
				const auto node = [&](Vec3 p) { return roads.addNode(p, NodeType::Joint); };
				const bool direct = terminal && route.direct.has_value();
				const bool loopExit = !terminal || (!direct && townSide > 0), bridgeEntry = !terminal || (!direct && townSide < 0);
				const int entry = loopExit ? node(loopEntry) : -1, loopA = loopExit ? node(loopRight) : -1;
				const int loopB = loopExit ? node(loopTop) : -1, sbTop = loopExit ? node(southboundTop) : -1;
				const int nbTop = bridgeEntry ? node(northboundTop) : -1, above = bridgeEntry ? node(overLoop) : -1;
				const int sbFoot = node(southboundFoot), nbFoot = node(northboundFoot), plaza = node(plazaStart);
				Array<std::pair<int, int>> links{ { farDiverge, entry }, { entry, loopA }, { loopA, loopB }, { loopB, sbTop }, { sbTop, sbFoot }, { nbFoot, nbTop },
					{ nbTop, above }, { above, farMerge }, { nearDiverge, sbFoot }, { nbFoot, nearMerge } };
				const size_t rampStart = rampEdges.size();
				if (direct)
				{
					// 通過型の「町側の出路・入路」と同じ足元と料金所の接続を使う。
					links[8].first = route.forward.nodes.back();
					links[9].second = route.backward.nodes.front();
					geometry.pieces[8].curve = route.direct->exit;
					geometry.pieces[9].curve = route.direct->entry;
				}
				Array<Optional<int>> ramps;
				for (size_t i = 0; i < links.size(); ++i)
				{
					// 反対方向から来る本線のない終点では、未使用のループ・跨道橋を作らない。
					if (links[i].first < 0 || links[i].second < 0) { ramps << none; continue; }
					const bool loop = pieces[i].key.starts_with(U"loop");
					const float speed = loop ? c.expressway_trumpetLoopSpeed : c.expressway_rampSpeed;
					const bool stem = pieces[i].key == U"southbound" || pieces[i].key == U"northbound";
					// 本線と重なる区間を前後のすり付けから分け、土工の可否を個別に判定する。
					Optional<std::pair<float, float>> bridge;
					if (stem)
					{
						const auto& curve = pieces[i].curve;
						const double band = ExpresswayCrossSection::carriagewayOffset() + c.expressway_lanesPerDirection * c.expressway_laneWidth * .5
							+ c.expressway_outerShoulder + c.expressway_guardrailWidth + 8;
						float first = 2, last = -1;
						for (int k = 0; k <= 200; ++k)
						{
							const float t = k / 200.0f; const Vec2 p = flat(curve.evaluate(t));
							const double station = route.line.projectedStation(p);
							if (Abs((p - route.line.at(station)).dot(rightOf(route.line.tangent(station)))) < band) { first = Min(first, t); last = Max(last, t); }
						}
						if (first > .03f && last < .97f && last > first) { bridge = std::pair{ first, last }; }
					}
					if (!bridge) { ramps << addRamp(roads, world, links[i].first, links[i].second, pieces[i].curve, speed, rampEdges); continue; }
					const auto [head, rest] = pieces[i].curve.split(bridge->first);
					const auto [span, tail] = rest.split((bridge->second - bridge->first) / (1 - bridge->first));
					const int abutmentA = roads.addNode(span.p0, NodeType::Joint), abutmentB = roads.addNode(span.p3, NodeType::Joint);
					const auto approach = addRamp(roads, world, links[i].first, abutmentA, head, speed, rampEdges);
					addRamp(roads, world, abutmentA, abutmentB, span, speed, rampEdges);
					const auto leave = addRamp(roads, world, abutmentB, links[i].second, tail, speed, rampEdges);
					// ランプの添字は料金所側（足元）の区間を指す。southbound は B 端、northbound は A 端が足元。
					ramps << (pieces[i].key == U"southbound" ? leave : approach);
				}
				// 連絡路の上下線を料金所前で 1 本の往復路にまとめる。
				const auto joinCurve = [&](int from, int to)
				{
					const Vec3 a = position(from), b = position(to);
					return CubicBezier{ a, a.lerp(b, 1.0 / 3), a.lerp(b, 2.0 / 3), b };
				};
				// 料金所側は往復路の片側（2 車線）をそのまま分けた 2 車線の連絡路。料金所前の端では往復路の左半分へ寄せ、
				// 分離帯側の路肩・防護柵を絞って、2 本が 1 本の路面から分かれる形にする（重なって裂けて見えないように）。
				const auto outbound = addRamp(roads, world, sbFoot, plaza, joinCurve(sbFoot, plaza), c.expressway_rampSpeed, rampEdges, 2);
				const auto inbound = addRamp(roads, world, plaza, nbFoot, joinCurve(plaza, nbFoot), c.expressway_rampSpeed, rampEdges, 2);
				const float stemHalf = -(ExpresswayCrossSection::kTollSeparator * .5f + c.expressway_rampLaneWidth);
				if (outbound) { if (auto* edge = roads.getEdge(*outbound)) { ExpresswayCrossSection::shiftEnd(*edge, true, stemHalf, 1); } }
				if (inbound) { if (auto* edge = roads.getEdge(*inbound)) { ExpresswayCrossSection::shiftEnd(*edge, false, stemHalf, 1); } }
				// 鼻（1 車線のランプ 2 本と 2 車線の連絡路の分合流）: 各ランプの端を連絡路の左右の車線へ寄せ、内側の路側部材を絞る。
				// travel は鼻での連絡路の進行方向。
				const auto splitAtFoot = [&](int foot, Vec2 travel, size_t first, size_t second) -> bool
				{
					if (!ramps[first] || !ramps[second] || travel.lengthSq() < 1e-6) { return true; }
					const Vec3 footPosition = position(foot);
					const Vec2 right = rightOf(travel.normalized());
					const auto lateralOf = [&](int id)
					{
						const auto curve = roads.getBezier(id);
						const auto* edge = roads.getEdge(id);
						const bool atB = edge->nodeB == foot;
						const Vec3 probe = curve->positionAt(atB ? Max(0.0f, curve->totalLength - 30.0f) : Min(curve->totalLength, 30.0f));
						return (flat(probe) - flat(footPosition)).dot(right);
					};
					const int a = *ramps[first], b = *ramps[second];
					const bool aLeft = lateralOf(a) < lateralOf(b);
					const float shift = c.expressway_rampLaneWidth * .5f;
					for (const auto& [id, left] : { std::pair{ a, aLeft }, std::pair{ b, !aLeft } })
					{
						auto* edge = roads.getEdge(id);
						const bool atB = edge->nodeB == foot;
						// 左のランプは右側（相手側）を、右のランプは左側を絞る。
						ExpresswayCrossSection::shiftEnd(*edge, atB, left ? -shift : shift, left ? 1 : -1);
					}
					return aLeft;
				};
				splitAtFoot(sbFoot, flat(position(plaza)) - flat(position(sbFoot)), 4, 8);
				// 料金所から本線へ向かう側: ramps[5] はループを越えて遠い側の車道へ、ramps[9] は近い側の車道へ入る。
				const bool farLeft = splitAtFoot(nbFoot, flat(position(nbFoot)) - flat(position(plaza)), 5, 9);
				Optional<int> stemId;
				const Vec2 plazaEndPoint = plazaPoint - ey * c.expressway_tollStemLength;
				const int stemEnd = roads.addNode(lift(plazaEndPoint, groundAt(world, plazaEndPoint)), NodeType::Joint);
				// 料金所: 往復路（2+2）→ すり付け → 料金所区間（アイランド・ブース・屋根）→ すり付け → 取付道路。
				// 料金所区間は水平にし、本線側の連絡路の高さと地盤の差は前後のすり付け区間の勾配で同じ割合に分ける。
				using Toll = ExpresswayCrossSection::TollPlazaLayout;
				const double section = Toll::kSectionLength, taper = Max(20.0, (c.expressway_tollStemLength - section) * .5);
				const Vec2 sectionStart = plazaPoint - ey * taper, sectionEnd = sectionStart - ey * section;
				const double level = Math::Lerp(plazaStart.y, position(stemEnd).y, .5);
				const int boothsA = roads.addNode(lift(sectionStart, level), NodeType::Joint), boothsB = roads.addNode(lift(sectionEnd, level), NodeType::Joint);
				const auto straight = [&](int from, int to, int lanes) { const Vec3 a = position(from), b = position(to); return roads.addEdge(from, to, a.lerp(b, 1.0 / 3), a.lerp(b, 2.0 / 3), RoadType::Expressway, lanes); };
				const auto approach = straight(plaza, boothsA, 5), booths = straight(boothsA, boothsB, 5), departure = straight(boothsB, stemEnd, 5);
				if (approach && booths && departure)
				{
					finishEdge(roads, world, *approach, [](RoadEdge& edge) { ExpresswayCrossSection::applyTollTaper(edge, true); });
					finishEdge(roads, world, *booths, [](RoadEdge& edge) { ExpresswayCrossSection::applyTollPlaza(edge); });
					finishEdge(roads, world, *departure, [](RoadEdge& edge) { ExpresswayCrossSection::applyTollTaper(edge, false); });
					rampEdges << *approach << *booths << *departure;
					plazaEdges.insert(*approach); plazaEdges.insert(*booths); plazaEdges.insert(*departure);
					if (outbound) { plazaEdges.insert(*outbound); }
					if (inbound) { plazaEdges.insert(*inbound); }
					stemId = approach;
					RoadObject gate;
					gate.parentEdgeId = *booths; gate.arcPos = Toll::kCanopyAt; gate.type = RoadObjectType::TollGate;
					roads.addObject(gate);
					summary.guideSigns += addTollLaneSigns(roads, *booths);
					// 進行方向の左肩、拡幅する前から読める位置。板は車道側へ張り出す。
					BoardBuilder notice{1.55};
					notice.panel(1.95,.48,3.7,.76,U"料金所",U"",.62,kSignGreen,kSignWhite);
					notice.panel(1.95,1.16,3.7,.58,U"ETC 20km/h 以下",U"",.38,ColorF{.32,.15,.52},kSignWhite);
					const SignFace face{3.9,notice.height(),notice.finish(3.9)};
					const auto wide=ExpresswayCrossSection::tollPlazaProfile();
					summary.guideSigns+=placeFace(roads,*approach,plaza,taper*.34,face,wide.roadLeft-wide.shoulder-1.f)>=0;
					summary.guideSigns+=placeFace(roads,*departure,stemEnd,taper*.34,face,wide.roadRight+wide.shoulder+1.f)>=0;
					++summary.tollGates;
				}
				if (!terminal)
				{
					if (ramps[0]) { addDivergeBlinker(roads, *ramps[0], farTravel, flat(position(farDiverge))); }
					if (ramps[8]) { addDivergeBlinker(roads, *ramps[8], nearTravel, flat(position(nearDiverge))); }
					addAuxiliary(farWay, farDiverge, false); addAuxiliary(farWay, farMerge, true);
					addAuxiliary(nearWay, nearDiverge, false); addAuxiliary(nearWay, nearMerge, true);
					shiftRamp(ramps[0], false); shiftRamp(ramps[7], true); shiftRamp(ramps[8], false); shiftRamp(ramps[9], true);
				}
				else
				{
					auxiliaryNodes.insert(route.forward.nodes.back());
					auxiliaryNodes.insert(route.backward.nodes.front());
				}
				for (size_t i = rampStart; i < rampEdges.size(); ++i) { motorway.add(roads, rampEdges[i]); }
				// 町側へ 24m の取付道路（往復 1+1）を延ばし、最寄りの一般道へつなぐ。料金所側だけ片側 2 車線にすると
				// 平地でも登坂車線のように見えるため、全区間を 1+1 にする。
				const int nearTerminal = stemEnd;
				const Vec2 outward = -ey, nearPoint = plazaEndPoint;
				const Vec2 middlePoint = nearPoint + outward * c.expressway_accessAddedLaneLength, outerPoint = nearPoint + outward * c.expressway_accessLength;
				const int middle = roads.addNode(lift(middlePoint, groundAt(world, middlePoint)), NodeType::Joint);
				const int outer = roads.addNode(lift(outerPoint, groundAt(world, outerPoint)), NodeType::Joint);
				const auto accessId = addBypass(roads, middle, nearTerminal, ExpresswayCrossSection::BypassVariant::OneOne, accessEdges);
				addBypass(roads, outer, middle, ExpresswayCrossSection::BypassVariant::OneOne, accessEdges);
				const auto connectedRoute = connectAccess(roads, world, outer, outward, motorway, accessEdges, ic.name);
				if (terminal && requiresAccess && !connectedRoute)
				{
					DBG_LOG(U"[ExpresswayTerminal] skipped name={} reason=no-local-access"_fmt(ic.name));
					return none;
				}
				roads.addNamedDestination(nearTerminal, ic.name, ic.reading, 1);
				++summary.interchanges;
				const size_t farIndex = index * 2 + (townSide > 0 ? 0 : 1), nearIndex = index * 2 + (townSide > 0 ? 1 : 0);
				const int farSignNode = farWay.indexAt(stationOf(plan.loopLead)), nearSignNode = nearWay.indexAt(stationOf(plan.nearRamp));
				// 出口標識には路線ごとの IC 番号（起点側から 1, 2, …）を添える。
				const String number = Format(&ic - route.interchanges.data() + 1);
				const SignPlace exitPlace = signPlace(ic.name, ic.reading);
				if (terminal)
				{
					// 料金所前の往復路を含め、到着・出発の双方で車線接続を辿れる場合だけ採用する。
					const auto reaches = [&](int incoming, int node, int goal)
					{
						Array<std::pair<int,int>> queue{{incoming,node}};
						for (size_t i=0; i<queue.size(); ++i)
						{
							const auto [from,at] = queue[i];
							for (const auto& move : roads.getNode(at)->laneConnections)
							{
								if (move.fromEdgeId != from || move.toEdgeId == from) { continue; }
								if (move.toEdgeId == goal) { return true; }
								const auto& edge = *roads.getEdge(move.toEdgeId);
								if (edge.roadType != RoadType::Expressway || !rampEdges.contains(edge.id)) { continue; }
								const std::pair next{edge.id,edge.nodeA == at ? edge.nodeB : edge.nodeA};
								if (!queue.contains(next)) { queue << next; }
							}
						}
						return false;
					};
					if (!accessId || !reaches(route.forward.edges.back(),route.forward.nodes.back(),*accessId)
						|| !reaches(*accessId,nearTerminal,route.backward.edges.front()))
					{
						DBG_LOG(U"[ExpresswayTerminal] skipped name={} reason=lane-connectivity"_fmt(ic.name));
						return none;
					}
					++summary.terminals;
					const double end = route.forward.arcs.back();
					for (const double lead : { 1000., 500., 150. })
					{
						summary.guideSigns += placeRoadside(roads, route.forward, end-lead, exitNotice(number, exitPlace, lead));
					}
					if (accessId)
					{
						const auto* access = roads.getEdge(*accessId);
						summary.guideSigns += placeFace(roads, *accessId, access->nodeA, 20.,
							entranceDirection(signRoute(index), number, exitPlace), -access->totalWidth()*.45f) >= 0;
					}
					builtExits[index] << BuiltExit{ s, number, exitPlace, placeOf(static_cast<size_t>(ic.town)) };
					DBG_LOG(U"[ExpresswayTerminal] name={} connected={} entry={} exit={} plaza={} direct={}"_fmt(
						ic.name, connectedRoute.has_value(), route.backward.nodes.front(), route.forward.nodes.back(), plazaPoint, direct));
					continue;
				}
				const auto destinations = exitPlaces(static_cast<size_t>(ic.town), plazaPoint);
				for (const auto& [carriageway, signNode] : { std::pair{ farIndex, farSignNode }, std::pair{ nearIndex, nearSignNode } })
				{
					pendingSigns << ExitSigns{ .kind = ExitSigns::Kind::Interchange, .carriageway = carriageway, .index = signNode, .number = number, .fullName = ic.name,
						.place = exitPlace, .destinations = destinations, .nationalRoute = connectedRoute.value_or(0) };
				}
				builtExits[index] << BuiltExit{ s, number, exitPlace, placeOf(static_cast<size_t>(ic.town)) };
				pendingMerges << std::pair{ farIndex, farWay.indexAt(stationOf(plan.farMerge)) } << std::pair{ nearIndex, nearWay.indexAt(stationOf(-plan.nearRamp)) };
				if (stemId) { tollSplits << TollSplit{ index, *stemId, accessId ? *accessId : -1, farLeft, farIndex, nearIndex, stationOf(plan.farMerge), stationOf(-plan.nearRamp), number, exitPlace }; }
				divergeIndices[farIndex] << farSignNode;
				divergeIndices[nearIndex] << nearSignNode;
				DBG_LOG(U"[ExpresswayInterchange] name={} type=trumpet station={:.0f} townSide={} underpass={} connected={} plaza=({:.0f},{:.0f}) loop=({:.0f},{:.0f})"_fmt(
					ic.name, s, townSide, geometry.underpass, connectedRoute.has_value(), plazaPoint.x, plazaPoint.y, flat(loopTop).x, flat(loopTop).y));
			}
		}

		// ---- PA/SA: 両側の車道から左へ分流し、駐車場に沿う通路を通って合流する ----
		for (size_t index = 0; index < routes.size(); ++index)
		{
			auto& route = routes[index];
			for (const auto& service : route.services)
			{
				const double s = service.station, half = c.expressway_serviceLength * .5, angle = c.expressway_rampDivergeAngle;
				for (const int side : { 1, -1 })
				{
					const auto& way = side > 0 ? route.forward : route.backward;
					const double from = s - side * half, to = s + side * half;
					const int diverge = way.nodeAt(from), merge = way.nodeAt(to);
					if (diverge < 0 || merge < 0) { continue; }
					const auto outward = [&](double station) { return -rightOf(route.line.tangent(station) * side); };
					const bool large = service.name.ends_with(U"SA");
					const auto aisle = [&](double station, double offset)
					{
						const Vec3 carriageway = carriagewayPoint(route.line, station, side, {});
						return lift(flat(carriageway) + outward(station) * offset, carriageway.y);
					};
					const Vec2 travelIn = route.line.tangent(from) * side, travelOut = route.line.tangent(to) * side;
					const Vec3 a = roads.getNode(diverge)->position, b = roads.getNode(merge)->position;
					// 本線沿いの候補を地盤高とランプ曲率で比較し、舗装の下に大きな切盛土が出る場所を避ける。
					Vec3 aisleStart{}, aisleEnd{}; CubicBezier lead, back; double bestScore = Math::Inf;
					for (const double offset : { c.expressway_serviceOffset * .4, c.expressway_serviceOffset * .55, c.expressway_serviceOffset * .7 })
					for (const double fraction : { .21, .23, .255, .28 })
					{
						const double inner = c.expressway_serviceLength * fraction;
						const Vec3 p = aisle(s - side * (half - inner),offset), q = aisle(s + side * (half - inner),offset);
						const Vec2 direction = (flat(q) - flat(p)).normalized();
						const auto in = rampCurve(a, travelIn - rightOf(travelIn) * angle, p, direction, Math::Lerp(a.y, p.y, 1.0 / 3), Math::Lerp(a.y, p.y, 2.0 / 3));
						const auto out = rampCurve(q, direction, b, travelOut + rightOf(travelOut) * angle, Math::Lerp(q.y, b.y, 1.0 / 3), Math::Lerp(q.y, b.y, 2.0 / 3));
						const double radius = Min(in.minimumHorizontalRadius(), out.minimumHorizontalRadius());
						const double room = p.xz().distanceFrom(q.xz())*.5;
						const double span=room;
						if (span<ServiceArea::taper+ServiceArea::endClearance+30.
							|| radius<ExpresswayNetwork::minimumCurveRadius(c.expressway_rampSpeed)*.98) { continue; }
						const Vec2 center = (flat(p)+flat(q))*.5;
						const Vec2 left = -rightOf(direction);
						double earthwork = 0.;
						int samples = 0;
						for (double run=-span; run<=span; run+=5.)
						{
							for (double depth : {0.,8.,16.,24.,32.,42.,54.})
							{
								if (depth>42. && Abs(run)>(large ? 30. : 15.)) { continue; }
								if (depth>5.+40.*ServiceArea::blend((span-Abs(run))/ServiceArea::taper) && depth<=42.) { continue; }
								const Vec2 point = center+direction*run+left*depth;
								if (!landAt(world,point) || crossings.interval(point,5.).second>-1e8
									|| (depth==0. && (point-flat(carriagewayPoint(route.line,s+side*run,side,{}))).dot(left)<13.))
								{
									earthwork=Math::Inf;
									break;
								}
								const double level = Math::Lerp(p.y,q.y,Clamp(.5+run/(2*room),0.,1.));
								earthwork += Square(groundAt(world,point)-level);
								++samples;
							}
						}
						const double score = earthwork / Max(1,samples)
							+ Square(offset-c.expressway_serviceOffset*.4)*.003 + Square(Max(0.,(large ? 176. : 145.)-room))*.003;
						if (score >= bestScore) { continue; }
						bestScore = score; aisleStart = p; aisleEnd = q; lead = in; back = out;
					}
					if (!IsFinite(bestScore)) { continue; }
					const int start = roads.addNode(aisleStart, NodeType::Joint), end = roads.addNode(aisleEnd, NodeType::Joint);
					const auto first=addRamp(roads,world,diverge,start,lead,c.expressway_rampSpeed,rampEdges);
					const auto last=addRamp(roads,world,end,merge,back,c.expressway_rampSpeed,rampEdges);
					if (!first || !last) { return none; }
					addAuxiliary(way, diverge, false); addAuxiliary(way, merge, true);
					shiftRamp(first, false); shiftRamp(last, true);

					// 本線側の大型車通路と店舗側の通路。両端の分流・合流にも通常の車線接続を生成する。
					const double span=aisleStart.xz().distanceFrom(aisleEnd.xz());
					const Vec3 axis=(aisleEnd-aisleStart)/span, left=-tangentToRight(axis);
					const double run=ServiceArea::taper;
					double raise=0.;
					for (double x=run;x<=span-run;x+=6.)
					{
						const Vec3 base=aisleStart+axis*x;
						for (double z : {ServiceArea::truckAisle,ServiceArea::truckRow,ServiceArea::aisle,ServiceArea::door})
						{
							raise=Max(raise,groundAt(world,flat(base+left*z))+.08-base.y);
						}
					}
					const auto passage=[&](int fromId,int toId,Vec3 ctrlA,Vec3 ctrlB)
					{
						const auto id=roads.addEdge(fromId,toId,ctrlA,ctrlB,RoadType::Expressway,1);
						if (!id) { return -1; }
						finishEdge(roads,world,*id,[](RoadEdge& edge)
						{
							ExpresswayCrossSection::applyRamp(edge,20);
							edge.parts.remove_if([](const RoadPart& part){ return part.type!=RoadPartType::Roadbed; });
							edge.lanes.front().lineLeft=edge.lanes.front().lineRight=LineType::None;
						});
						rampEdges << *id;
						plazaEdges.insert(*id);
						return *id;
					};
					for (const bool truck : {true,false})
					{
						const Vec3 offset=left*(truck ? ServiceArea::truckAisle : ServiceArea::aisle)+Vec3{0,Min(raise,1.2),0};
						const Vec3 fromPoint=aisleStart+axis*run+offset,toPoint=aisleEnd-axis*run+offset;
						const int u=roads.addNode(fromPoint,NodeType::Joint),v=roads.addNode(toPoint,NodeType::Joint);
						const Vec3 handle=axis*(run/3.);
						const int in=passage(start,u,aisleStart+handle,fromPoint-handle);
						const int straight=passage(u,v,fromPoint.lerp(toPoint,1./3),fromPoint.lerp(toPoint,2./3));
						const int out=passage(v,end,toPoint+handle,aisleEnd-handle);
						if (in<0 || straight<0 || out<0) { return none; }
						if (truck) { continue; }
						RoadObject area;
						area.parentEdgeId=straight;
						area.arcPos=roads.getEdge(straight)->length*.5f;
						area.lateralOffset=static_cast<float>(ServiceArea::aisle);
						area.heightOverride=static_cast<float>(Min(raise,1.2));
						area.type=RoadObjectType::ServiceArea;
						area.scale=large ? 1.6f : 1.f;
						roads.addObject(area);
					}
					if (first) { addDivergeBlinker(roads, *first, travelIn, flat(a)); }
					const size_t carriageway = index * 2 + (side > 0 ? 0 : 1);
					const int signIndex = way.indexAt(from);
					pendingSigns << ExitSigns{ .kind = ExitSigns::Kind::Rest, .carriageway = carriageway, .index = signIndex, .fullName = service.name,
						.place = signPlace(service.name, service.reading), .serviceArea = service.name.ends_with(U"SA") };
					pendingMerges << std::pair{ carriageway, way.indexAt(to) };
					divergeIndices[carriageway] << signIndex;
				}
				++summary.services;
				DBG_LOG(U"[ExpresswayService] name={} station={:.0f} position=({:.0f},{:.0f})"_fmt(service.name, s, route.line.at(s).x, route.line.at(s).y));
			}
		}

		// ---- JCT 連絡路 ----
		if (junctionRamps && routes.size() > 1)
		{
			const auto& junction = *mainRoute.branch;
			auto& nearWay = junction.side > 0 ? mainRoute.forward : mainRoute.backward;
			auto& farWay = junction.side > 0 ? mainRoute.backward : mainRoute.forward;
			const int divergeNode = nearWay.nodeAt(junctionRamps->divergeStation), mergeNode = farWay.nodeAt(junctionRamps->mergeStation);
			const int branchStart = routes[1].forward.nodes.front(), branchEnd = routes[1].backward.nodes.back();
			const auto first = addRamp(roads, world, divergeNode, branchStart, junctionRamps->diverge, c.expressway_junctionRampSpeed, rampEdges);
			const auto second = addRamp(roads, world, branchEnd, mergeNode, junctionRamps->merge, c.expressway_junctionRampSpeed, rampEdges);
			if (first && second)
			{
				++summary.junctions;
				addAuxiliary(nearWay, divergeNode, false); addAuxiliary(farWay, mergeNode, true);
				shiftRamp(first, false); shiftRamp(second, true);
				addDivergeBlinker(roads, *first, mainRoute.line.tangent(junctionRamps->divergeStation) * junction.side, flat(roads.getNode(divergeNode)->position));
				const size_t nearIndex = junction.side > 0 ? 0 : 1;
				const int divergeIndex = nearWay.indexAt(junctionRamps->divergeStation);
				const auto& branchRoute = routes[1];
				const SignRoute branch{ U"E{}"_fmt(branchRoute.number), ExpresswayNetwork::displayName(branchRoute.name.substr(branchRoute.name.indexOf(U' ') + 1)),
					PlaceNameFormat::capitalizeReading(settlements[Max(0, branchRoute.primaryTown)].reading).uppercased() + U" EXP" };
				Array<SignPlace> branchPlaces;
				if (branchRoute.primaryTown >= 0) { branchPlaces << placeOf(static_cast<size_t>(branchRoute.primaryTown)); }
				// JCT の番号は起点側の直前の IC の番号に枝番を付ける（岩舟JCT は佐野藤岡 7 の次の 7-2）。
				const auto before = mainRoute.interchanges.count_if([&](const Interchange& ic) { return ic.station < junctionRamps->divergeStation; });
				pendingSigns << ExitSigns{ .kind = ExitSigns::Kind::Junction, .carriageway = nearIndex, .index = divergeIndex, .number = U"{}-1"_fmt(Max<int>(1, static_cast<int>(before))), .fullName = junction.name,
					.place = signPlace(junction.name, junction.reading), .destinations = branchPlaces, .branch = branch };
				pendingMerges << std::pair{ junction.side > 0 ? size_t{ 1 } : size_t{ 0 }, farWay.indexAt(junctionRamps->mergeStation) };
				divergeIndices[nearIndex] << divergeIndex;
			}
			DBG_LOG(U"[ExpresswayJunction] built name={} diverge={} merge={} branch={} origin=({:.0f},{:.0f})"_fmt(junction.name, first.has_value(), second.has_value(), routes[1].name, junction.origin.x, junction.origin.y));
		}

		// ---- 標識 ----
		// 路線の端の町（地図端に最も近い町）。先に IC がないときの行き先。
		const auto endPlace = [&](size_t index, bool atEnd)
		{
			const auto& line = routes[index].line;
			const Vec2 point = line.at(atEnd ? line.length() : 0.0);
			size_t best = 0; double nearest = Math::Inf;
			for (size_t i = 0; i < settlements.size(); ++i)
			{
				const double distance = settlements[i].center.distanceFrom(point);
				if (distance < nearest) { nearest = distance; best = i; }
			}
			return placeOf(best);
		};
		// 車道の走行距離 arc より先の行き先: 次の IC の町と、路線の先の端の町（同名は 1 つ）。
		const auto throughPlaces = [&](size_t carriageway, double arc)
		{
			const size_t index = carriageway / 2;
			const auto& way = carriageway % 2 == 0 ? routes[index].forward : routes[index].backward;
			Array<std::pair<double, SignPlace>> ahead;
			for (const auto& built : builtExits[index])
			{
				const double at = arcAtStation(way, built.station);
				if (at > arc + 100) { ahead << std::pair{ at, built.town }; }
			}
			ahead.sort_by([](const auto& a, const auto& b) { return a.first < b.first; });
			Array<SignPlace> places;
			if (!ahead.isEmpty()) { places << ahead.front().second; }
			const SignPlace last = endPlace(index, way.side > 0);
			if (places.isEmpty() || places.front().name != last.name) { places << last; }
			return places;
		};
		for (const auto& pending : pendingSigns)
		{
			const auto& route = routes[pending.carriageway / 2];
			const auto& way = pending.carriageway % 2 == 0 ? route.forward : route.backward;
			if (pending.index < 0) { continue; }
			HashSet<int> others(divergeIndices[pending.carriageway].begin(), divergeIndices[pending.carriageway].end());
			Optional<RestRow> nextRest;
			if (pending.kind == ExitSigns::Kind::Rest)
			{
				for (const auto& other : pendingSigns)
				{
					if (other.kind != ExitSigns::Kind::Rest || other.carriageway != pending.carriageway || other.index < 0) { continue; }
					const double ahead = way.arcs[other.index] - way.arcs[pending.index];
					if (ahead > 0 && (!nextRest || ahead < nextRest->metres)) { nextRest = RestRow{ other.place, other.serviceArea, ahead }; }
				}
			}
			summary.guideSigns += addExitSigns(roads, way, pending, others, signRoute(pending.carriageway / 2), throughPlaces(pending.carriageway, way.arcs[pending.index]), nextRest);
			// 道路情報板は予告標識（2km）の手前。手前の別の分岐を越える位置には置かない。
			const double board = way.arcs[pending.index] - c.expressway_informationBoardLead;
			const bool crosses = std::any_of(others.begin(), others.end(), [&](int other) { return other != pending.index && way.arcs[other] > board && way.arcs[other] < way.arcs[pending.index]; });
			if (!crosses) { summary.guideSigns += addInformationBoard(roads, way, board, pending.fullName, U"", seed + pending.carriageway); }
		}
		// 合流の先（加速車線の終わりから 250m）に方面及び距離: この先の IC（番号・町・距離）と路線の先の端の町。
		for (const auto& [carriageway, index] : pendingMerges)
		{
			if (index < 0) { continue; }
			const size_t routeIndex = carriageway / 2;
			const auto& way = carriageway % 2 == 0 ? routes[routeIndex].forward : routes[routeIndex].backward;
			const double arc = way.arcs[static_cast<size_t>(index)] + c.expressway_accelerationLaneLength + c.expressway_auxiliaryTaperLength + 250;
			Array<std::pair<double, BuiltExit>> ahead;
			for (const auto& built : builtExits[routeIndex])
			{
				const double at = arcAtStation(way, built.station);
				if (at > arc + 300) { ahead << std::pair{ at, built }; }
			}
			ahead.sort_by([](const auto& a, const auto& b) { return a.first < b.first; });
			Array<DistanceRow> rows;
			for (const auto& [at, built] : ahead) { if (rows.size() < 2) { rows << DistanceRow{ built.number, built.place, at - arc, none }; } }
			const SignPlace last = endPlace(routeIndex, way.side > 0);
			if (rows.isEmpty() || rows.back().place.name != last.name) { rows << DistanceRow{ String{}, last, way.arcs.back() - arc, none }; }
			// この先の JCT から入る路線の町は、いちばん下の段に路線番号・路線名を添えて出す。
			for (const auto& pending : pendingSigns)
			{
				if (pending.kind != ExitSigns::Kind::Junction || pending.carriageway != carriageway || pending.index < 0 || !pending.branch || pending.destinations.isEmpty()) { continue; }
				const double at = way.arcs[static_cast<size_t>(pending.index)];
				if (at < arc + 300 || routes.size() < 2) { continue; }
				double beyond = routes[1].line.length();
				for (const auto& built : builtExits[1]) { if (built.town.name == pending.destinations.front().name) { beyond = built.station; } }
				rows << DistanceRow{ String{}, pending.destinations.front(), at - arc + beyond, pending.branch };
				break;
			}
			summary.guideSigns += placeRoadside(roads, way, arc, distanceList(rows));
		}
		// 料金所の先の分岐（方面の門型）と、取付道路の入口の方向。
		for (const auto& split : tollSplits)
		{
			const auto* stem = roads.getEdge(split.stem);
			if (!stem) { continue; }
			const SignRoute route = signRoute(split.route);
			const auto& farWay = split.farIndex % 2 == 0 ? routes[split.route].forward : routes[split.route].backward;
			const auto& nearWay = split.nearIndex % 2 == 0 ? routes[split.route].forward : routes[split.route].backward;
			const auto farPlaces = throughPlaces(split.farIndex, arcAtStation(farWay, split.farMerge));
			const auto nearPlaces = throughPlaces(split.nearIndex, arcAtStation(nearWay, split.nearMerge));
			// 料金所から本線へ向かう車線は往復路の B→A 側（A→B の右）。運転者の左の板ほど横位置が大きい。
			const SignFace farFace = routeDirection(route, farPlaces, split.farLeft ? -45.0 : 45.0, !split.farLeft);
			const SignFace nearFace = routeDirection(route, nearPlaces, split.farLeft ? 45.0 : -45.0, split.farLeft);
			const SignFace& leftFace = split.farLeft ? farFace : nearFace;
			const SignFace& rightFace = split.farLeft ? nearFace : farFace;
			// 門型は料金所の手前のすり付け区間（往復路側の端の近く）に立てる。柱は広がりかけた路肩の外。
			const float post = ExpresswayCrossSection::tollStemWidth() * .5f + 2.0f;
			const float leftCenter = post - .4f - static_cast<float>(leftFace.width) * .5f;
			const float rightCenter = leftCenter - static_cast<float>(leftFace.width + rightFace.width) * .5f - .4f;
			const float otherPost = Min(-post-c.expressway_rampLaneWidth, rightCenter - static_cast<float>(rightFace.width) * .5f - .5f);
			const double arc = stem->length * .85;  // 料金所を過ぎたすり付けの終わり近く（往復路の分かれ目の手前）
			summary.guideSigns += placeFace(roads, split.stem, stem->nodeB, arc, leftFace, leftCenter, true, otherPost, post) >= 0;
			summary.guideSigns += placeFace(roads, split.stem, stem->nodeB, arc, rightFace, rightCenter, true) >= 0;
			if (const auto* access = roads.getEdge(split.access))
			{
				const float lateral = -(c.expressway_accessMedian * .5f + c.expressway_accessLaneWidth + c.expressway_accessShoulder + c.expressway_accessSidewalk * .5f);
				summary.guideSigns += placeFace(roads, split.access, access->nodeA, Min(20.0, access->length * .3), entranceDirection(route, split.number, split.entrance), lateral) >= 0;
			}
		}
		// 車間距離確認区間: 各車道の起点から一定距離の、分岐から離れた地上区間に 1 か所。
		for (size_t carriageway = 0; carriageway < routes.size() * 2; ++carriageway)
		{
			const auto& route = routes[carriageway / 2];
			const auto& way = carriageway % 2 == 0 ? route.forward : route.backward;
			if (way.edges.isEmpty()) { continue; }
			for (double start = c.expressway_spacingCheckLead; start + 300 < way.arcs.back(); start += 500)
			{
				const bool nearDiverge = std::any_of(divergeIndices[carriageway].begin(), divergeIndices[carriageway].end(), [&](int index) { return index >= 0 && Abs(way.arcs[index] - start) < 1500; });
				bool ground = true;
				for (double arc = start - 250; ground && arc <= start + 120; arc += 40)
				{
					const auto* edge = roads.getEdge(locate(way, arc).first);
					ground = edge && !edge->tunnel && !edge->useElevation;
				}
				if (nearDiverge || !ground) { continue; }
				summary.guideSigns += addSpacingCheck(roads, way, start);
				break;
			}
		}

		// ---- 土工・橋脚 ----
		HashSet<int> earthwork;
		Array<int> generated = mainlineEdges;
		generated.append(rampEdges);
		// 短い作りかけのランプを外部流入と誤認しない。単独端が許されるのは地図端の本線だけ。
		for (const int id : generated)
		{
			const auto* edge = roads.getEdge(id);
			if (!edge) { return none; }
			for (const int nodeId : { edge->nodeA, edge->nodeB })
			{
				const auto* node = roads.getNode(nodeId);
				if (!node) { return none; }
				if (node->attachments.size() > 1) { continue; }
				if (edge->length >= OutsideConnections::kMinimumEdgeLength && edge->speedLimit >= c.expressway_speed - .5f
					&& OutsideConnections::borderDistance(node->position) <= c.traffic_outsideBorderDistance) { continue; }
				DBG_LOG(U"[Expressway] rejected road={} node={} position={} reason=dead-end"_fmt(id, nodeId, node->position));
				return none;
			}
		}
		OccupiedGround access;
		const HashSet<int> rampSet(rampEdges.begin(), rampEdges.end());
		RoadSpans rampSpans;
		for (const int id : rampEdges) { rampSpans.add(roads, id); }
		const auto separated = rampSpans.separatedSpans(roads, world, generated);
		for (const int id : accessEdges) { if (const auto curve = roads.getBezier(id)) { access.addCurve(*curve); } }
		for (const int id : generated)
		{
			auto* edge = roads.getEdge(id);
			const auto curve = roads.getBezier(id);
			if (!edge || !curve) { continue; }
			if (plazaEdges.contains(id))
			{
				// 平坦部とすり付けの全幅が土工可能な料金所だけが計画を通過している。
				earthwork.insert(id);
				continue;
			}
			// 切土の上限より浅くても覆工と土被りが収まる区間は、坑口を含め設計高を保つ。
			if (edge->tunnel || !RoadEnvironment::outdoorSpan(world, *curve, 0, curve->totalLength, true))
			{
				edge->useElevation = edge->tunnel = true;
				continue;
			}
			// 高い分合流点だけランプの盛土上限を使うと、接続先の高架の下まで埋まる。
			const auto elevatedJoint = [&](int nodeId)
			{
				const auto* node = roads.getNode(nodeId);
				return node && node->attachments.size() >= 3
					&& node->position.y - groundAt(world, flat(node->position)) > c.roads_maximumFill;
			};
			if (separated.contains(id) || elevatedJoint(edge->nodeA) || elevatedJoint(edge->nodeB))
			{
				edge->useElevation = true;
				continue;
			}
			bool clear = true;
			for (float arc = 0; clear && arc <= curve->totalLength; arc += 20)
			{
				const Vec2 point = flat(curve->positionAt(arc));
				// 取付道路は IC の一部で地盤に沿うため、ランプ・料金所の土工は取付道路の近くでも行う。
				clear = !occupied.near(point, c.expressway_earthworkRoadDistance) && (rampSet.contains(id) || !access.near(point, c.expressway_earthworkRoadDistance));
			}
			if (clear) { earthwork.insert(id); }
		}
		const int grounded = earthwork.empty() ? 0 : RoadTerrainFit::apply(roads, world, earthwork, rampSet, c.expressway_rampMaximumFill);
		// 2本の車路の間と外周の三角形は線状の道路土工の外に残る。
		// 舗装に掛かる地形格子だけを下げ、折れ点付近の格子補間が路面を突き抜けないようにする。
		Array<World::GridHeight> grading;
		constexpr double spacing=static_cast<double>(CHUNK_SIZE)/HEIGHT_CELLS;
		for (const auto& object : roads.objects())
		{
			if (object.id<0 || object.type!=RoadObjectType::ServiceArea || !plazaEdges.contains(object.parentEdgeId)) { continue; }
			const auto* road=roads.getEdge(object.parentEdgeId);
			const auto curve=roads.getBezier(object.parentEdgeId);
			if (!road || !curve) { continue; }
			const auto area=ServiceArea::layout(*road,*curve,object,world);
			if (!area) { continue; }
			const int radius=static_cast<int>(Ceil((area->gate()+spacing*2)/spacing));
			const int cx=static_cast<int>(area->center.x/spacing),cz=static_cast<int>(area->center.z/spacing);
			for (int z=Max(0,cz-radius);z<=Min(WORLD_CHUNKS*HEIGHT_CELLS,cz+radius);++z)
			for (int x=Max(0,cx-radius);x<=Min(WORLD_CHUNKS*HEIGHT_CELLS,cx+radius);++x)
			{
				const Vec3 delta=Vec3{x*spacing,0,z*spacing}-area->center;
				const double u=delta.dot(area->along),v=delta.dot(area->left);
				if (Abs(u)>area->gate()+spacing || v < -spacing || v>area->boundary(Max(0.,Abs(u)-spacing))+spacing) { continue; }
				const Vec2 point{x*spacing,z*spacing};
				const double level=area->at(u,v).y-.32;
				if (level<=world.waterPlanningHeight(point.x,point.y)+c.crossings_earthworkWaterMargin
					|| groundAt(world,point)<=level || crossings.interval(point,2.).second>-1e8) { continue; }
				grading << World::GridHeight{x,z,static_cast<float>(level)};
			}
		}
		world.setGridHeights(grading);
		int elevated = 0, tunnels = 0;
		for (const int id : generated)
		{
			const auto* edge = roads.getEdge(id); if (!edge) { continue; }
			elevated += edge->useElevation && !edge->tunnel; tunnels += edge->tunnel;
			if (edge->tunnel && tunnels <= 3) { const Vec3 at = roads.getBezier(id)->positionAt(edge->length * .5f); DBG_LOG(U"[ExpresswayTunnel] edge={} position=({:.0f},{:.1f},{:.0f})"_fmt(id, at.x, at.y, at.z)); }
		}
		const int piers = PierLayout::place(roads, world, Array<int>{generated.begin(), generated.end()}).edges;
		// 分合流部（ランプの本線側の端）の前後は本線も照明区間にする。
		Array<Vec2> rampEnds;
		for (const int id : rampEdges)
		{
			if (const auto* ramp = roads.getEdge(id))
			{
				for (const int node : { ramp->nodeA, ramp->nodeB }) { if (const auto* n = roads.getNode(node)) { rampEnds << flat(n->position); } }
			}
		}
		// 土工で高架・トンネルの区分が変わった区間の路側設備を作り直す。
		for (const auto& route : routes)
		{
			for (const auto* way : { &route.forward, &route.backward })
			{
				for (const int id : way->edges)
				{
					auto* edge = roads.getEdge(id); if (!edge) { continue; }
					// 市街地（地区半径＋遮音壁距離）の中を通る区間に遮音壁を立てる。
					const Vec2 middle = flat(roads.getBezier(id)->positionAt(edge->length * .5f));
					const bool urban = settlements.any([&](const Settlement& town)
					{
						return town.kind != MapGenerator::SettlementKind::RuralSettlement && middle.distanceFrom(town.center) < town.radius + c.expressway_noiseBarrierDistance;
					});
					// 路肩外側の地盤が路面より高い区間を切土とみなす（区間の過半）。
					const auto curve = roads.getBezier(id);
					int above = 0, samples = 0;
					for (float arc = 0; arc <= edge->length; arc += 20, ++samples)
					{
						const Vec3 point = curve->positionAt(arc);
						const Vec3 outer = point - tangentToRight(curve->tangentAt(arc)) * (ExpresswayCrossSection::carriagewayOffset() + c.expressway_outerShoulder + 2);
						above += groundAt(world, flat(outer)) > point.y + 1.0;
					}
					bool lit = false;
					for (float arc = 0; !lit && arc <= edge->length; arc += 40)
					{
						const Vec2 point = flat(curve->positionAt(arc));
						lit = std::any_of(rampEnds.begin(), rampEnds.end(), [&](Vec2 end) { return end.distanceFrom(point) < c.expressway_mainlineLightDistance; });
					}
					const auto widths = auxiliary.find(id);
					const float auxiliaryA = widths == auxiliary.end() ? 0.0f : widths->second.first, auxiliaryB = widths == auxiliary.end() ? 0.0f : widths->second.second;
					ExpresswayCrossSection::applyCarriageway(*edge, { .emergencyPhone = way->phones.contains(id), .noiseBarrier = urban, .cutting = above * 2 > samples, .lighting = lit,
						.auxiliaryA = auxiliaryA, .auxiliaryB = auxiliaryB });
				}
			}
		}
		// 車線数が変わった節点の車線接続と端部の切り欠きを作り直す。変速車線に掛かる案内標識は路肩側へ寄せる。
		for (const int node : auxiliaryNodes) { roads.rebuildNodeConnectivity(node, node); }
		for (const auto& sign : roads.guideSigns())
		{
			const auto widths = auxiliary.find(sign.parentEdgeId);
			// 門型は変速車線の幅を見込んで置いてあるのでずらさない。
			if (sign.id < 0 || widths == auxiliary.end() || sign.lateralOffset >= 0 || sign.overhead) { continue; }
			if (auto* placed = roads.getGuideSign(sign.id))
			{
				const auto* edge = roads.getEdge(sign.parentEdgeId);
				const float t = edge && edge->length > 0 ? Clamp(sign.arcOffset / edge->length, 0.0f, 1.0f) : 0.0f;
				const float fromA = edge && sign.nodeEndId == edge->nodeA ? t : 1 - t;
				placed->lateralOffset -= Math::Lerp(widths->second.first, widths->second.second, fromA);
			}
		}
		summary.auxiliaryLanes = static_cast<int>(auxiliary.size());

		// ---- 監査: 一般道との立体交差・勾配 ----
		int conflicts = 0; double steepest = 0;
		for (const int id : generated)
		{
			const auto curve = roads.getBezier(id); if (!curve) { continue; }
			for (int i = 0; i <= 16; ++i)
			{
				const Vec3 p = curve->evaluate(i / 16.0f), t = curve->tangent(i / 16.0f);
				steepest = Max(steepest, Abs(t.y) / Max(1e-6, Vec2{ t.x, t.z }.length()));
				const auto crossing = crossings.interval(flat(p));
				if (p.y < crossing.second - 1 && p.y > crossing.first + 1)
				{
					if (conflicts < 5) { DBG_LOG(U"[ExpresswayRoadConflict] edge={} position=({:.0f},{:.1f},{:.0f}) band=({:.1f},{:.1f}) elevated={}"_fmt(id, p.x, p.y, p.z, crossing.first, crossing.second, roads.getEdge(id)->useElevation)); }
					++conflicts;
				}
			}
		}
		summary.mainlineEdges = static_cast<int>(mainlineEdges.size());
		summary.rampEdges = static_cast<int>(rampEdges.size());
		summary.accessEdges = static_cast<int>(accessEdges.size());
		DBG_LOG(U"[Expressway] lines={} lengthKm={:.1f} interchanges={} junctions={} services={} mainlineEdges={} rampEdges={} accessEdges={} tollGates={} signs={} earthworkEdges={} grounded={} elevated={} tunnels={} pierEdges={} maxGrade={:.4f} roadConflicts={} ms={:.0f}"_fmt(
			summary.lines, summary.lengthKm, summary.interchanges, summary.junctions, summary.services, summary.mainlineEdges, summary.rampEdges, summary.accessEdges,
			summary.tollGates, summary.guideSigns, earthwork.size(), grounded, elevated, tunnels, piers, steepest, conflicts, timer.msF()));
		original = std::move(roads);
		return summary;
	}

	Summary generate(uint64 seed, World& world, RoadNetwork& roads, const Array<MapGenerator::Settlement>& settlements)
	{
		if (auto result = tryGenerate(seed, world, roads, settlements, true)) { return *result; }
		// 内陸の終点を一般道まで通せない場合は、支線なしの本線を計画し直す。
		return tryGenerate(seed, world, roads, settlements, false).value_or(Summary{});
	}
}
