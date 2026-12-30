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
		visit(roads, id, [&](Sample sample)
		{
			m_samples[cell(sample.position)] << sample;
			m_maxHalf = Max(m_maxHalf, sample.half);
			m_left = Min(m_left, sample.position.x - sample.half);
			m_right = Max(m_right, sample.position.x + sample.half);
			m_top = Min(m_top, sample.position.z - sample.half);
			m_bottom = Max(m_bottom, sample.position.z + sample.half);
		});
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
			const float t = static_cast<float>(i) / count, arc = curve->totalLength * t;
			const auto [left, right] = edge->structuralSpanAt(t);
			const Vec3 center = curve->positionAt(arc) + tangentToRight(curve->tangentAt(arc)) * ((left + right) * .5);
			body(Sample{ center, (right - left) * .5, id });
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
