#pragma once
#include "../road/RoadEnvironment.hpp"
#include "GenerationSettings.hpp"

/// @brief 片側拡幅やランプ端の横移動を含め、車道の位置と構造幅を空間索引に登録する。
class RoadSpans
{
public:
	struct Sample { Vec3 position; double half; int id; };

	/// @brief 路面間の必要高差。地中側の断面には覆工と土被りを確保する。
	[[nodiscard]] static double requiredClearance(double first, double second, double ground)
	{
		const double cover = RoadEnvironment::kRoadTunnelCrown + RoadEnvironment::kMinimumCover;
		const bool buried = ground - Min(first, second) >= RoadEnvironment::kRoadTunnelCrown;
		return Max(GenerationSettings::get().expressway_junctionCrossingClearance, buried ? cover : 0.0);
	}

	[[nodiscard]] static bool verticallyClear(double first, double second, double ground)
	{
		return Abs(first - second) >= requiredClearance(first, second, ground);
	}

	void add(const RoadNetwork& roads, int id)
	{
		visit(roads, id, [&](Sample sample) { insert(sample); });
	}

	/// @brief 新設分に関係する道路の構造幅を連続した四角形として照合する。同じ XZ の二つの路面位置を判定関数へ渡し、true で停止する。
	/// @details 円は索引用の外接範囲にだけ使う。急角度の分合流では同じノードの交差点面に含まれる部分だけを除く。
	template<class Visitor>
	[[nodiscard]] static bool overlappingStrips(const RoadNetwork& roads, const Array<int>& ids, const Visitor& test)
	{
		const HashSet<int> added(ids.begin(), ids.end());
		RoadSpans site;
		Array<Strip> strips;
		for (const int id : ids)
		{
			const auto* edge = roads.getEdge(id);
			if (!edge) { continue; }
			visitStrips(roads, *edge, [&](const Strip& strip, Vec3 center, double radius)
			{
				site.insert({center, radius, static_cast<int>(strips.size())});
				strips << strip;
				return false;
			});
		}
		for (const auto& edge : roads.edges())
		{
			if (edge.id < 0 || !site.nearby(roads, edge)) { continue; }
			const bool newEdge = added.contains(edge.id);
			if (visitStrips(roads, edge, [&](const Strip& a, Vec3 center, double radius)
			{
				return site.overlaps(center, radius, [&](const Sample& bound)
				{
					const auto& b = strips[bound.id];
					if (newEdge && a.edgeId <= b.edgeId) { return false; }
					if (a.mouth >= 0 && a.mouth == b.mouth) { return false; }
					if (!edge.usesDesignHeight() && !roads.getEdge(b.edgeId)->usesDesignHeight()) { return false; }
					for (size_t i = 1; i <= 2; ++i)
					{
						for (size_t j = 1; j <= 2; ++j)
						{
							if (checkOverlap({a.corners[0], a.corners[i], a.corners[i + 1]},
								{b.corners[0], b.corners[j], b.corners[j + 1]}, test)) { return true; }
						}
					}
					return false;
				});
			})) { return true; }
		}
		return false;
	}

	/// @brief 取付道路は立体交差が成立する場合だけ高速道路の上下を通せる。
	[[nodiscard]] bool blocks(const Array<CubicBezier>& curves, double half, const World& world) const
	{
		for (const auto& curve : curves)
		{
			const int count = divisions(curve);
			for (int i = 0; i <= count; ++i)
			{
				const Vec3 point = curve.positionAt(curve.totalLength * i / count);
				if (overlaps(point, half, [&](const Sample& other)
				{
					return !verticallyClear(point.y, other.position.y, height(world, point.xz()));
				})) { return true; }
			}
		}
		return false;
	}

	/// @brief 立体交差で地盤から遠い側を土工対象から除く。地平の側は現況地盤に接続できる。
	[[nodiscard]] HashSet<int> separatedSpans(const RoadNetwork& roads, const World& world, const Array<int>& ids) const
	{
		HashSet<int> separated;
		for (const int id : ids)
		{
			const auto* edge = roads.getEdge(id);
			if (!edge || !nearby(roads, *edge)) { continue; }
			visit(roads, id, [&](Sample a)
			{
				overlaps(a.position, a.half, [&](const Sample& b)
				{
					if (a.id != b.id && Abs(a.position.y - b.position.y) + .001 >= GenerationSettings::get().expressway_junctionCrossingClearance)
					{
						const double ground = height(world, (a.position.xz() + b.position.xz()) * .5);
						separated.insert(Abs(a.position.y - ground) > Abs(b.position.y - ground) ? a.id : b.id);
					}
					return false;
				});
			});
		}
		return separated;
	}

	/// @brief 新設路のうち、既設路や同じ工区の別の階を埋めずに土工できる区間を返す。
	/// @details 橋脚・撤去範囲を算出する前に、土工の上限より浅いトンネルも分類する。
	[[nodiscard]] static HashSet<int> constructionEarthwork(RoadNetwork& roads, const World& world, const Array<int>& ids)
	{
		RoadSpans site;
		for (const int id : ids) { site.add(roads, id); }
		Array<int> others;
		for (const auto& edge : roads.edges()) { if (edge.id >= 0) { others << edge.id; } }
		const auto separated = site.separatedSpans(roads, world, others);
		HashSet<int> earth;
		for (const int id : ids)
		{
			auto* edge = roads.getEdge(id);
			if (!edge || edge->tunnel) { continue; }
			if (!separated.contains(id)) { earth.insert(id); continue; }
			edge->useElevation = true;
			const auto curve = roads.getBezier(id);
			if (curve && !RoadEnvironment::outdoorSpan(world, *curve, 0, curve->totalLength, true)) { edge->tunnel = true; }
		}
		return earth;
	}

private:
	static constexpr double kCell = 32;
	HashTable<Point, Array<Sample>> m_samples;
	double m_maxHalf = 0;
	double m_left = Math::Inf, m_right = -Math::Inf, m_top = Math::Inf, m_bottom = -Math::Inf;

	/// @brief 交差点面の境界をまたがない構造幅の一区間。mouth は交差点内ならそのノード ID。
	struct Strip
	{
		std::array<Vec3, 4> corners;
		int edgeId;
		int mouth;
	};

	void insert(const Sample& sample)
	{
		m_samples[cell(sample.position)] << sample;
		m_maxHalf = Max(m_maxHalf, sample.half);
		m_left = Min(m_left, sample.position.x - sample.half);
		m_right = Max(m_right, sample.position.x + sample.half);
		m_top = Min(m_top, sample.position.z - sample.half);
		m_bottom = Max(m_bottom, sample.position.z + sample.half);
	}

	/// @brief 片方の路面三角形を他方の平面投影で切り取り、重なる面の同一点で両方の高さを比較する。
	/// @details 高差は三角形内で線形。各頂点に加え、土被りが変わりうる内部でも照合する。
	template<class Visitor>
	static bool checkOverlap(const std::array<Vec3, 3>& a, const std::array<Vec3, 3>& b, const Visitor& reject)
	{
		const Vec3 normal = (b[1] - b[0]).cross(b[2] - b[0]);
		if (Abs(normal.y) < 1e-9) { return false; }
		// 数学的には最大6頂点。丸めで内外が交互になる場合も、1回で最大 n + floor(n/2) 頂点（3→4→6→9）。
		std::array<Vec3, 9> polygon{a[0], a[1], a[2]}, clipped;
		size_t count = 3;
		for (size_t i = 0; i < 3; ++i)
		{
			const Vec2 start = b[i].xz(), side = b[(i + 1) % 3].xz() - start;
			const auto distance = [&](Vec3 p)
			{
				const double d = (p.xz() - start).cross(side);
				if (Abs(d) < 1e-9) { return 0.0; }
				return normal.y > 0 ? d : -d;
			};
			size_t used = 0;
			Vec3 prev = polygon[count - 1];
			double before = distance(prev);
			for (size_t j = 0; j < count; ++j)
			{
				const Vec3 p = polygon[j];
				const double after = distance(p);
				if (before * after < 0)
				{
					clipped[used++] = prev + (p - prev) * (before / (before - after));
				}
				if (after >= 0) { clipped[used++] = p; }
				prev = p;
				before = after;
			}
			if (used < 3) { return false; }
			count = used;
			std::copy_n(clipped.begin(), count, polygon.begin());
		}

		double area = 0;
		Vec3 sum{0,0,0};
		const Vec2 origin = polygon[0].xz();
		for (size_t i = 0; i < count; ++i)
		{
			sum += polygon[i];
			area += (polygon[i].xz() - origin).cross(polygon[(i + 1) % count].xz() - origin);
		}
		if (Abs(area) < 1e-8) { return false; } // 縁の接触だけなら重層区間ではない。
		const auto check = [&](Vec3 p)
		{
			Vec3 q = p;
			q.y -= normal.dot(p - b[0]) / normal.y;
			return reject(p, q);
		};
		for (size_t i = 0; i < count; ++i)
		{
			if (check(polygon[i])) { return true; }
		}
		return check(sum / static_cast<double>(count));
	}

	/// @brief 片側拡幅・横移動込みの構造中心と半幅、右方向を共通の弧長位置で求める。
	static std::pair<Sample, Vec3> section(const RoadEdge& edge, const CubicBezier& curve, float t)
	{
		const float arc = curve.totalLength * t;
		const auto [left, right] = edge.structuralSpanAt(t);
		const Vec3 side = tangentToRight(curve.tangentAt(arc));
		const Vec3 center = curve.positionAt(arc) + side * ((left + right) * .5);
		return {{center, (right - left) * .5, edge.id}, side};
	}

	template<class Visitor>
	static bool visitStrips(const RoadNetwork& roads, const RoadEdge& edge, const Visitor& body)
	{
		const auto curve = roads.getBezier(edge.id);
		if (!curve || curve->totalLength <= 0) { return false; }
		const float length = curve->totalLength;
		const float start = edge.cutoffA / length, end = 1 - edge.cutoffB / length;
		const auto ends = [&](float t)
		{
			const auto [sample, side] = section(edge, *curve, t);
			return std::pair{sample.position - side * sample.half, sample.position + side * sample.half};
		};
		const auto range = [&](float from, float to, int mouth)
		{
			if (to <= from) { return false; }
			const int count = Max(1, static_cast<int>(Ceil((to - from) * length / RoadEnvironment::kSectionStep)));
			auto a = ends(from);
			for (int i = 1; i <= count; ++i)
			{
				const auto b = ends(Math::Lerp(from, to, static_cast<float>(i) / count));
				const Strip strip{{a.first, a.second, b.second, b.first}, edge.id, mouth};
				const Vec3 center = (a.first + a.second + b.first + b.second) * .25;
				double radiusSq = 0;
				for (const auto& corner : strip.corners) { radiusSq = Max(radiusSq, center.xz().distanceFromSq(corner.xz())); }
				if (body(strip, center, Sqrt(radiusSq))) { return true; }
				a = b;
			}
			return false;
		};
		return range(0, start, edge.nodeA) || range(start, end, -1) || range(end, 1, edge.nodeB);
	}

	static double height(const World& world, Vec2 p)
	{
		return world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.y));
	}

	/// @brief 制御点の凸包と両端での最大張出しで、遠方の道路を弧長表の構築前に除外する。
	[[nodiscard]] bool nearby(const RoadNetwork& roads, const RoadEdge& edge) const
	{
		const auto* a = roads.getNode(edge.nodeA);
		const auto* b = roads.getNode(edge.nodeB);
		if (!a || !b) { return false; }
		const auto [al, ar] = edge.structuralSpanAt(0);
		const auto [bl, br] = edge.structuralSpanAt(1);
		const double width = Max(Max(Abs(al), Abs(ar)), Max(Abs(bl), Abs(br)));
		return Max(Max(a->position.x, b->position.x), Max(edge.ctrlA.x, edge.ctrlB.x)) + width >= m_left
			&& Min(Min(a->position.x, b->position.x), Min(edge.ctrlA.x, edge.ctrlB.x)) - width <= m_right
			&& Max(Max(a->position.z, b->position.z), Max(edge.ctrlA.z, edge.ctrlB.z)) + width >= m_top
			&& Min(Min(a->position.z, b->position.z), Min(edge.ctrlA.z, edge.ctrlB.z)) - width <= m_bottom;
	}

	static Point cell(Vec3 p) { return { static_cast<int>(p.x / kCell), static_cast<int>(p.z / kCell) }; }
	static int divisions(const CubicBezier& curve) { return Max(1, static_cast<int>(Ceil(curve.totalLength / RoadEnvironment::kSectionStep))); }

	template<class Visitor>
	static void visit(const RoadNetwork& roads, int id, const Visitor& body)
	{
		const auto* edge = roads.getEdge(id);
		const auto curve = roads.getBezier(id);
		if (!edge || !curve) { return; }
		const int count = divisions(*curve);
		for (int i = 0; i <= count; ++i)
		{
			body(section(*edge, *curve, static_cast<float>(i) / count).first);
		}
	}

	template<class Visitor>
	bool overlaps(Vec3 point, double half, const Visitor& body) const
	{
		const Point origin = cell(point);
		const int range = static_cast<int>(Ceil((half + m_maxHalf) / kCell));
		for (int z = -range; z <= range; ++z)
		{
			for (int x = -range; x <= range; ++x)
			{
				const auto found = m_samples.find(origin + Point{ x, z });
				if (found == m_samples.end()) { continue; }
				for (const auto& sample : found->second)
				{
					if (point.xz().distanceFromSq(sample.position.xz()) <= Square(half + sample.half) && body(sample)) { return true; }
				}
			}
		}
		return false;
	}
};
