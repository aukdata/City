#include "PierLayout.hpp"
#include "BezierUtil.hpp"
#include "RoadGeometry.hpp"
#include "../debug/DebugLog.hpp"
#include "../gen/GenerationSettings.hpp"
#include "../sim/ParallelJobs.hpp"
#include "../world/World.hpp"

namespace PierLayout
{
	namespace
	{
		constexpr double kSingleFooting = 2.4;    ///< 単柱の基礎の半幅 [m]（BridgeStructure::pier と同じ）
		constexpr double kPortalFooting = 1.1;    ///< 門型の柱 1 本の根元の半幅 [m]（BridgeStructure::portal と同じ）
		constexpr double kColumnHalf = 1.25;      ///< 単柱の躯体の半幅 [m]
		constexpr double kDeckSeparation = 3.0;   ///< これより低い路面を「下を通る道」とみなす高低差 [m]
		constexpr double kCell = 32.0;

		// 費用の単位は「普通の単柱 1 本 = 10」。
		constexpr double kPierCost = 10;
		constexpr double kEccentricCost = 4;      ///< 単柱を床版の中心からずらす費用 [/m]
		constexpr double kPortalCost = 30;
		constexpr double kBeamCost = .5;          ///< 門型の梁 [/m]
		constexpr double kLongSpanCost = .08;     ///< 標準より長い支間の費用 [/m^2]
		constexpr double kSidewalkCost = 4;       ///< 歩道に立てる柱 1 本
		constexpr double kNarrowSidewalkCost = 10; ///< 歩道に残る幅が足りない分 [/m]
		constexpr double kSidewalkPassage = 2;    ///< 歩道に残したい幅 [m]（道路構造令の歩道の最小幅員）
		constexpr double kPrivateLandCost = 8;    ///< 高架の外の敷地に立てる柱 1 本
		constexpr double kCarriagewayCost = 300;  ///< 車道・線路に立てる柱 1 本
		constexpr double kCarriagewayDepthCost = 100; ///< 車道の端から食い込む深さ [/m]
		constexpr int kPortalReach = 20;          ///< 門型の柱を探す範囲 [m]
		constexpr double kLongestSpan = 90;

		[[nodiscard]] int64 cellKey(int x, int z) { return static_cast<int64>(x) * 0x100000000LL + static_cast<uint32>(z); }
		[[nodiscard]] int cellOf(double value) { return static_cast<int>(std::floor(value / kCell)); }

		/// @brief 道路・線路を数 m ごとに区切った帯。
		struct Strip
		{
			Vec2 start;
			Vec2 along;      ///< 単位ベクトル
			Vec2 right;      ///< 単位ベクトル
			double length;
			double blockedLeft, blockedRight;     ///< 柱を置けない範囲（車道・線路。高架なら床版全体）
			double structureLeft, structureRight; ///< 歩道なども含む範囲
			double height;
			int edgeId;
		};

		/// @brief ある地点に柱を立てたときに、下の道とどう重なるか。
		struct Contact
		{
			double depth = 0;      ///< 車道・線路への食い込み [m]（0 なら立てられる）
			bool sidewalk = false;
			double passage = Math::Inf; ///< 歩道に立てたとき、柱の脇に残る幅 [m]
		};

		/// @brief 対象の高架の近くにある道路と線路だけの空間索引。
		class Surfaces
		{
		public:
			Surfaces(const RoadNetwork& network, const World& world, const Array<int>& targets)
			{
				HashSet<int64> wanted;
				for (const int id : targets)
				{
					const auto curve = network.getBezier(id);
					if (!curve) { continue; }
					const int count = Max(1, static_cast<int>(std::ceil(curve->totalLength / 16)));
					for (int i = 0; i <= count; ++i)
					{
						const Vec3 point = curve->positionAt(curve->totalLength * i / count);
						for (const Point offset : step(Point{-1, -1}, Size{3, 3})) { wanted.insert(cellKey(cellOf(point.x) + offset.x, cellOf(point.z) + offset.y)); }
					}
				}
				if (wanted.empty()) { return; }
				for (const auto& edge : network.edges())
				{
					if (edge.id < 0 || edge.tunnel) { continue; }
					const auto* a = network.getNode(edge.nodeA);
					const auto* b = network.getNode(edge.nodeB);
					if (!a || !b) { continue; }
					constexpr double kMargin = 24;
					const double left = Min({a->position.x, b->position.x, edge.ctrlA.x, edge.ctrlB.x}) - kMargin;
					const double right = Max({a->position.x, b->position.x, edge.ctrlA.x, edge.ctrlB.x}) + kMargin;
					const double top = Min({a->position.z, b->position.z, edge.ctrlA.z, edge.ctrlB.z}) - kMargin;
					const double bottom = Max({a->position.z, b->position.z, edge.ctrlA.z, edge.ctrlB.z}) + kMargin;
					bool near = false;
					for (int z = cellOf(top); z <= cellOf(bottom) && !near; ++z)
					{
						for (int x = cellOf(left); x <= cellOf(right) && !near; ++x) { near = wanted.contains(cellKey(x, z)); }
					}
					if (near) { add(network, world, edge, wanted); }
				}
			}

			/// @param deckHeight 高架の路面の高さ。これに近い高さの道は隣の床版なので、柱の邪魔にはならない。
			[[nodiscard]] Contact at(Vec2 point, double radius, double deckHeight, int edgeId) const
			{
				Contact contact;
				const auto found = m_cells.find(cellKey(cellOf(point.x), cellOf(point.y)));
				if (found == m_cells.end()) { return contact; }
				for (const size_t index : found->second)
				{
					const Strip& strip = m_strips[index];
					if (strip.edgeId == edgeId || strip.height > deckHeight - kDeckSeparation) { continue; }
					const Vec2 offset = point - strip.start;
					const double arc = offset.dot(strip.along);
					if (arc < -radius || arc > strip.length + radius) { continue; }
					const double lateral = offset.dot(strip.right);
					contact.depth = Max(contact.depth, Min(lateral - strip.blockedLeft, strip.blockedRight - lateral) + radius);
					if (lateral <= strip.structureLeft - radius || lateral >= strip.structureRight + radius) { continue; }
					contact.sidewalk = true;
					// 柱の車道側と敷地側の広いほうを、歩行者が通る。
					const bool onRight = lateral > (strip.blockedLeft + strip.blockedRight) * .5;
					const double inner = onRight ? lateral - strip.blockedRight : strip.blockedLeft - lateral;
					const double outer = onRight ? strip.structureRight - lateral : lateral - strip.structureLeft;
					contact.passage = Min(contact.passage, Max(inner, outer) - radius);
				}
				return contact;
			}

		private:
			void add(const RoadNetwork& network, const World& world, const RoadEdge& edge, const HashSet<int64>& wanted)
			{
				const auto curve = network.getBezier(edge.id);
				if (!curve || curve->totalLength < .1f) { return; }
				const int count = Max(1, static_cast<int>(std::ceil(curve->totalLength / 6)));
				Vec3 previous = curve->positionAt(0);
				for (int i = 1; i <= count; ++i)
				{
					const Vec3 next = curve->positionAt(curve->totalLength * i / count);
					const Vec2 start{previous.x, previous.z}, end{next.x, next.z};
					const Vec3 middle = (previous + next) * .5;
					previous = next;
					const double length = start.distanceFrom(end);
					if (length < .01) { continue; }
					const float t = (i - .5f) / count;
					const Vec3 right = tangentToRight(curve->tangentAt(curve->totalLength * t));
					const auto [structureLeft, structureRight] = edge.structuralSpanAt(t);
					const auto roadbed = RoadGeometry::roadbedRangeAt(edge, t);
					// 高架の床版は歩道の部分も柱が突き抜けられない。
					const bool whole = edge.useElevation || !edge.hasRoadLanes() || !roadbed.valid;
					Strip strip{start, (end - start) / length, {right.x, right.z}, length,
						whole ? structureLeft : roadbed.left, whole ? structureRight : roadbed.right, structureLeft, structureRight,
						edge.useElevation ? middle.y : world.sampleHeight(static_cast<float>(middle.x), static_cast<float>(middle.z)), edge.id};
					const double reach = Max(Abs(structureLeft), Abs(structureRight)) + kSingleFooting + length;
					const size_t index = m_strips.size();
					bool used = false;
					for (int z = cellOf(middle.z - reach); z <= cellOf(middle.z + reach); ++z)
					{
						for (int x = cellOf(middle.x - reach); x <= cellOf(middle.x + reach); ++x)
						{
							if (!wanted.contains(cellKey(x, z))) { continue; }
							m_cells[cellKey(x, z)] << index;
							used = true;
						}
					}
					if (used) { m_strips << strip; }
				}
			}

			Array<Strip> m_strips;
			HashTable<int64, Array<size_t>> m_cells;
		};

		/// @brief 1 か所の支え方と費用。
		struct Support
		{
			float arc = 0;
			float columnLeft = 0, columnRight = 0;
			double cost = kPierCost;
			bool onRoad = false;
			bool grounded = false; ///< 路面が地面に近く、橋脚がいらない
		};

		struct Plan
		{
			Array<Support> supports;
			int onRoadRegular = 0;
			double longestSpan = 0;
		};

		class Planner
		{
		public:
			Planner(const RoadEdge& edge, const CubicBezier& curve, const World& world, const Surfaces& surfaces)
				: m_edge{edge}, m_curve{curve}, m_world{world}, m_surfaces{surfaces} {}

			[[nodiscard]] Plan solve() const
			{
				const auto& settings = GenerationSettings::get();
				const double length = m_curve.totalLength;
				Plan plan;
				if (length < settings.roads_pierMinimumSpan) { return plan; }

				// まず等間隔に置く。下に何もなければ、これがいちばん安い。
				const int regular = Max(1, static_cast<int>(std::ceil(length / settings.roads_pierInterval)));
				bool clear = true;
				for (int i = 0; i < regular; ++i)
				{
					Support support;
					support.arc = static_cast<float>(length * (i + .5) / regular);
					const Vec3 centre = deckCentre(m_edge, m_curve, support.arc);
					if (isGrounded(centre)) { continue; }
					const Vec2 point{centre.x, centre.z};
					clear &= m_surfaces.at(point, kSingleFooting, centre.y, m_edge.id).depth <= 0;
					support.onRoad = m_surfaces.at(point, kColumnHalf, centre.y, m_edge.id).depth > 0;
					plan.onRoadRegular += support.onRoad;
					plan.supports << support;
				}
				plan.longestSpan = length / regular;
				if (clear) { return plan; }

				// 約 3 m おきの候補から、支間と支え方の費用の合計が最小になる組を選ぶ。
				const int count = Max(1, static_cast<int>(std::ceil(length / 3)));
				const double spacing = length / count;
				Array<Support> candidates(count);
				Array<double> total(count, Math::Inf);
				Array<int> previous(count, -1);
				// 区間の端から先は隣の区間の橋脚が支えるので、端までの長さの倍を支間とみなす。
				double best = spanCost(length + settings.roads_pierInterval);
				int last = -1;
				for (int i = 0; i < count; ++i)
				{
					const double arc = (i + .5) * spacing;
					candidates[i] = supportAt(static_cast<float>(arc));
					total[i] = spanCost(arc * 2) * .5;
					for (int k = i - 1; k >= 0 && (i - k) * spacing <= kLongestSpan; --k)
					{
						const double cost = total[k] + spanCost((i - k) * spacing);
						if (cost < total[i]) { total[i] = cost; previous[i] = k; }
					}
					total[i] += candidates[i].cost;
					if (const double cost = total[i] + spanCost((length - arc) * 2) * .5; cost < best) { best = cost; last = i; }
				}
				plan.supports.clear();
				plan.longestSpan = 0;
				for (int i = last; i >= 0; i = previous[i])
				{
					if (previous[i] >= 0) { plan.longestSpan = Max(plan.longestSpan, (i - previous[i]) * spacing); }
					if (!candidates[i].grounded) { plan.supports << candidates[i]; }
				}
				plan.supports.reverse();
				return plan;
			}

		private:
			[[nodiscard]] bool isGrounded(const Vec3& deck) const
			{
				return deck.y - m_world.sampleHeight(static_cast<float>(deck.x), static_cast<float>(deck.z)) < GenerationSettings::get().roads_pierMinimumClearance;
			}

			[[nodiscard]] static double spanCost(double span)
			{
				return kLongSpanCost * Square(Max(0.0, span - GenerationSettings::get().roads_pierInterval));
			}

			[[nodiscard]] static double contactCost(const Contact& contact)
			{
				if (contact.depth > 0) { return kCarriagewayCost + kCarriagewayDepthCost * contact.depth; }
				return contact.sidewalk ? kSidewalkCost + kNarrowSidewalkCost * Max(0.0, kSidewalkPassage - contact.passage) : 0.0;
			}

			[[nodiscard]] Support supportAt(float arc) const
			{
				Support support;
				support.arc = arc;
				const Vec3 centre = deckCentre(m_edge, m_curve, arc);
				if (isGrounded(centre)) { support.grounded = true; support.cost = 0; return support; }
				const Vec3 right3 = tangentToRight(m_curve.tangentAt(arc));
				const Vec2 point{centre.x, centre.z}, right{right3.x, right3.z};
				support.cost = Math::Inf;
				for (const double offset : {0.0, .5, -.5, 1.0, -1.0, 1.5, -1.5})
				{
					const Contact contact = m_surfaces.at(point + right * offset, kSingleFooting, centre.y, m_edge.id);
					const double cost = kPierCost + kEccentricCost * Abs(offset) + contactCost(contact);
					if (cost < support.cost)
					{
						support.cost = cost;
						support.columnLeft = support.columnRight = static_cast<float>(offset);
						support.onRoad = contact.depth > kSingleFooting - kColumnHalf;
					}
				}
				if (support.cost <= kPortalCost) { return support; }

				const auto [deckLeft, deckRight] = m_edge.structuralSpanAt(arc / m_curve.totalLength);
				const double halfDeck = (deckRight - deckLeft) * .5;
				std::array<std::pair<double, bool>, kPortalReach * 2 + 1> legs;
				for (int i = 0; i < static_cast<int>(legs.size()); ++i)
				{
					const double offset = i - kPortalReach;
					const Contact contact = m_surfaces.at(point + right * offset, kPortalFooting, centre.y, m_edge.id);
					const double land = !contact.sidewalk && Abs(offset) > halfDeck ? kPrivateLandCost : 0.0;
					legs[i] = {contactCost(contact) + land, contact.depth > 0};
				}
				for (int left = 0; left <= kPortalReach - 2; ++left)
				{
					for (int rightLeg = kPortalReach + 2; rightLeg < static_cast<int>(legs.size()); ++rightLeg)
					{
						const double cost = kPortalCost + kBeamCost * (rightLeg - left) + legs[left].first + legs[rightLeg].first;
						if (cost >= support.cost) { continue; }
						support.cost = cost;
						support.columnLeft = static_cast<float>(left - kPortalReach);
						support.columnRight = static_cast<float>(rightLeg - kPortalReach);
						support.onRoad = legs[left].second || legs[rightLeg].second;
					}
				}
				return support;
			}

			const RoadEdge& m_edge;
			const CubicBezier& m_curve;
			const World& m_world;
			const Surfaces& m_surfaces;
		};
	}

	Vec3 deckCentre(const RoadEdge& edge, const CubicBezier& curve, float arc)
	{
		const float clamped = Clamp(arc, 0.0f, curve.totalLength);
		const auto [left, right] = edge.structuralSpanAt(curve.totalLength > 0 ? clamped / curve.totalLength : 0.0f);
		return curve.positionAt(clamped) + tangentToRight(curve.tangentAt(clamped)) * ((left + right) * .5);
	}

	Array<Column> columnsOf(const RoadEdge& edge, const CubicBezier& curve, const RoadObject& pier)
	{
		const Vec3 centre = deckCentre(edge, curve, pier.arcPos);
		const Vec3 right = tangentToRight(curve.tangentAt(Clamp(pier.arcPos, 0.0f, curve.totalLength)));
		if (!isPortal(pier)) { return {{centre + right * pier.columnLeft, kSingleFooting}}; }
		return {{centre + right * pier.columnLeft, kPortalFooting}, {centre + right * pier.columnRight, kPortalFooting}};
	}

	Summary place(RoadNetwork& network, const World& world, const Array<int>& edgeIds)
	{
		Stopwatch timer{StartImmediately::Yes};
		Summary summary;
		Array<int> targets;
		for (const int id : edgeIds)
		{
			if (const auto* edge = network.getEdge(id); edge && edge->useElevation) { targets << id; }
		}
		if (targets.isEmpty()) { return summary; }

		const HashSet<int> replaced{targets.begin(), targets.end()};
		Array<int> removed;
		for (const auto& object : network.objects())
		{
			if (object.id >= 0 && object.type == RoadObjectType::Pier && replaced.contains(object.parentEdgeId)) { removed << object.id; }
		}
		for (const int id : removed) { network.removeObject(id); }
		targets.remove_if([&](int id) { return network.getEdge(id)->tunnel; });

		const Surfaces surfaces{network, world, targets};
		Array<Plan> plans(targets.size());
		constexpr size_t kBatch = 64;
		ParallelJobs::run(static_cast<int>((targets.size() + kBatch - 1) / kBatch), [&](int batch)
		{
			for (size_t i = batch * kBatch; i < Min(targets.size(), (batch + 1) * kBatch); ++i)
			{
				if (const auto curve = network.getBezier(targets[i])) { plans[i] = Planner{*network.getEdge(targets[i]), *curve, world, surfaces}.solve(); }
			}
		});
		for (size_t i = 0; i < targets.size(); ++i)
		{
			const Plan& plan = plans[i];
			summary.edges += !plan.supports.isEmpty();
			summary.onRoadRegular += plan.onRoadRegular;
			summary.longestSpan = Max(summary.longestSpan, plan.longestSpan);
			for (const auto& support : plan.supports)
			{
				RoadObject pier;
				pier.parentEdgeId = targets[i];
				pier.arcPos = support.arc;
				pier.type = RoadObjectType::Pier;
				pier.columnLeft = support.columnLeft;
				pier.columnRight = support.columnRight;
				network.addObject(pier);
				++summary.piers;
				summary.portals += isPortal(pier);
				summary.onRoad += support.onRoad;
			}
		}
		DBG_LOG(U"[PierLayout] edges={} piers={} portals={} onRoadRegular={} onRoad={} longestSpan={:.0f} ms={:.1f}"_fmt(
			summary.edges, summary.piers, summary.portals, summary.onRoadRegular, summary.onRoad, summary.longestSpan, timer.msF()));
		return summary;
	}

	Summary placeAll(RoadNetwork& network, const World& world)
	{
		Array<int> targets;
		for (const auto& edge : network.edges()) { if (edge.id >= 0 && edge.useElevation) { targets << edge.id; } }
		return place(network, world, targets);
	}
}
