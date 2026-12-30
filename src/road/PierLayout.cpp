#include "PierLayout.hpp"
#include "BridgeAssembly.hpp"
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
		constexpr double kPortalFooting = BridgeLayout::kFootingHalf;    ///< 門型の柱 1 本の根元の半幅 [m]（BridgeStructure::portal と同じ）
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
			double highest; ///< 梁下の余裕は帯の両端も含めた路面高で調べる。
			int edgeId;
		};

		/// @brief ある地点に柱を立てたときに、下の道とどう重なるか。
		struct Contact
		{
			double depth = 0;      ///< 車道・線路への食い込み [m]（0 なら立てられる）
			double highest = -Math::Inf;
			bool sidewalk = false;
			double passage = Math::Inf; ///< 歩道に立てたとき、柱の脇に残る幅 [m]
		};

		/// @brief 対象の高架の近くにある道路と線路だけの空間索引。
		class Surfaces
		{
		public:
			Surfaces(const RoadNetwork& network, const World* world, const Array<int>& targets)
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
					contact.highest = Max(contact.highest, strip.highest);
					contact.sidewalk = true;
					// 柱の車道側と敷地側の広いほうを、歩行者が通る。
					const bool onRight = lateral > (strip.blockedLeft + strip.blockedRight) * .5;
					const double inner = onRight ? lateral - strip.blockedRight : strip.blockedLeft - lateral;
					const double outer = onRight ? strip.structureRight - lateral : lateral - strip.structureLeft;
					contact.passage = Min(contact.passage, Max(inner, outer) - radius);
				}
				return contact;
			}

			/// @brief 門型の梁がまたぐ最も高い路面を探す。柱が車道の外でも、梁の下は別の道路が通る。
			void fitBeam(const RoadEdge& edge, const CubicBezier& curve, const World& world, RoadObject& pier) const
			{
				const Vec3 centre = deckCentre(edge, curve, pier.arcPos);
				const Vec3 right = tangentToRight(curve.tangentAt(pier.arcPos));
				const double width = pier.columnRight - pier.columnLeft;
				constexpr double kStep = 1;
				const int count = Max(1, static_cast<int>(Ceil(width / kStep)));
				double highest = -Math::Inf;
				for (int i = 0; i <= count; ++i)
				{
					const Vec3 p = centre + right * (pier.columnLeft + width * i / count);
					highest = Max(highest, at({ p.x, p.z }, kPortalFooting * pier.scale, centre.y, edge.id).highest);
				}
				const double seat = centre.y + kRoadSurfaceLift - BridgeLayout::kBearingDepth;
				const double soffit = Min(seat, highest + kPortalClearance);
				if (soffit > seat - beamDepth(width, pier.scale))
				{
					// 上梁を持ち上げる場合だけ、床版中央直下の地盤から梁下面までの柱高を指定する。
					pier.heightOverride = static_cast<float>(soffit - world.sampleHeight(static_cast<float>(centre.x), static_cast<float>(centre.z)));
				}
			}

		private:
			void add(const RoadNetwork& network, const World* world, const RoadEdge& edge, const HashSet<int64>& wanted)
			{
				const auto curve = network.getBezier(edge.id);
				if (!curve || curve->totalLength < .1f) { return; }
				const int count = Max(1, static_cast<int>(std::ceil(curve->totalLength / 6)));
				const auto roadHeight = [&](const Vec3& p) -> double
				{
					return !world || edge.usesDesignHeight() ? p.y : world->sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z));
				};
				Vec3 previous = curve->positionAt(0);
				double previousHeight = roadHeight(previous);
				for (int i = 1; i <= count; ++i)
				{
					const Vec3 next = curve->positionAt(curve->totalLength * i / count);
					const Vec2 start{previous.x, previous.z}, end{next.x, next.z};
					const Vec3 middle = (previous + next) * .5;
					const double height = roadHeight(middle), nextHeight = roadHeight(next);
					const double highest = Max({ previousHeight, height, nextHeight }) + kRoadSurfaceLift;
					previousHeight = nextHeight;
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
						height, highest, edge.id};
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

		/// @brief 床版全幅と交差する最も高い下道から、設計線の下に使える深さを求める。
		[[nodiscard]] double availableDepth(const BridgeLayout::Detail::Alignment& path, const Surfaces& surfaces,
			double station, const RoadObject* pier = nullptr)
		{
			const auto section = path.section(station);
			const int id = path.pieces[path.pieceAt(station)].edge->id;
			double extent = section.halfWidth;
			if (pier && isPortal(*pier))
			{
				extent = Max({ extent, Abs(static_cast<double>(pier->columnLeft)) + pier->scale,
					Abs(static_cast<double>(pier->columnRight)) + pier->scale });
			}
			// 縦横 2.5 m 以下の格子。斜めの交差や横梁端も拾い、縦断勾配と分割誤差の分を残す。
			const int across = Max(1, static_cast<int>(Ceil(2 * extent / 2.5)));
			double highest = -Math::Inf;
			for (int i = 0; i <= across; ++i)
			{
				const Vec3 p = section.centre + section.right * (extent * (2. * i / across - 1));
				highest = Max(highest, surfaces.at({ p.x, p.z }, kSingleFooting, p.y, id).highest);
			}
			return section.centre.y - highest - kPortalClearance - .08;
		}

		/// @brief 実支間を先に測り、桁高・沓座と横桁位置を決めてから各エッジの弧長に戻す。
		void sizeGirders(const RoadNetwork& network, const BridgeLayout::Detail::Alignment& path, const Array<BridgeLayout::Detail::Bearing>& bearings,
			const Surfaces& surfaces, const World* world, BridgeLayout::Index& index)
		{
			using namespace BridgeLayout;
			constexpr double kSeatLimit = kBearingDepth - kRoadSurfaceLift - kPadHeight;
			struct Station
			{
				double arc;
				double limit = Math::Inf;
				double depth = 0;
				double minimumSoffit = -Math::Inf;
				bool supported = false;
				bool reinforced = false;
				bool abutment = false;
			};
			Array<Station> points{ Station{ 0 } };
			for (const auto& bearing : bearings)
			{
				if (bearing.station - points.back().arc > .01) { points << Station{ bearing.station }; }
				auto& point = points.back();
				point.supported = true;
				const auto& pier = *bearing.pier;
				const double cap = isPortal(pier) ? beamDepth(pier.columnRight - pier.columnLeft, pier.scale) : .95;
				const double space = availableDepth(path, surfaces, point.arc, &pier);
				const Vec3 p = path.section(point.arc).centre;
				point.minimumSoffit = Max(point.minimumSoffit, p.y - space);
				point.limit = Min(point.limit, Max(kSeatLimit, space - cap - kPadHeight));
				if (world)
				{
					const double height = p.y - world->sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z));
					point.limit = Min(point.limit, Max(kSeatLimit, height - kPadHeight - .65));
				}
			}
			if (path.length - points.back().arc > .01) { points << Station{ path.length }; }
			else { points.back().arc = path.length; }
			// 一本道の舗装は節点の両側を一つの面で結ぶ。その裏を地上側の切り口まで受ける。
			for (const bool last : { false, true })
			{
				const auto& piece = last ? path.pieces.back() : path.pieces.front();
				const bool atB = last != piece.reverse;
				const auto* road = continuation(network, *piece.edge, atB);
				if (!road) { continue; }
				const auto curve = network.getBezier(road->id);
				if (!curve || curve->totalLength <= .01f) { continue; }
				const bool startsHere = road->nodeA == (atB ? piece.edge->nodeB : piece.edge->nodeA);
				const float cut = Clamp(startsHere ? road->cutoffA : road->cutoffB, 0.f, curve->totalLength);
				if (cut > .01f)
				{
					const float arc = startsHere ? cut : curve->totalLength - cut;
					Vec3 p = curve->positionAt(arc);
					if (world && !road->usesDesignHeight()) { p.y = world->sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z)); }
					const Vec3 lateral = tangentToRight(curve->tangentAt(arc));
					const auto [left, right] = road->structuralSpanAt(arc / curve->totalLength);
					auto& layout = index[piece.edge->id];
					(atB ? layout.approachB : layout.approachA) = Approach{
						p + lateral * (atB == startsHere ? left : right), p + lateral * (atB == startsHere ? right : left) };
				}

				// 既設の端支点を優先する。なければ盛土に掛かる短い沓座を橋内側に設ける。
				constexpr double kInset = .60, kEndReach = 2.5;
				if (path.length < 2 * kInset + .5 || (!bearings.isEmpty()
					&& (last ? path.length - bearings.back().station : bearings.front().station) < kEndReach)) { continue; }
				Station seat{ last ? path.length - kInset : kInset };
				seat.supported = seat.abutment = true;
				const double space = availableDepth(path, surfaces, seat.arc);
				seat.limit = Max(kSeatLimit, space - kPadHeight - kAbutmentDepth);
				seat.minimumSoffit = path.section(seat.arc).centre.y - space;
				points.insert(last ? points.end() - 1 : points.begin() + 1, seat);
			}

			double width = 0;
			for (const auto& piece : path.pieces)
			{
				for (const float t : { 0.f, .5f, 1.f })
				{
					const auto [left, right] = piece.edge->structuralSpanAt(t);
					width = Max<double>(width, right - left);
				}
			}
			const int count = girderCount(width);
			for (const auto& piece : path.pieces)
			{
				auto& layout = index[piece.edge->id];
				layout.count = count;
				layout.terminalA = piece.reverse ? piece.end() == path.length : piece.start == 0;
				layout.terminalB = piece.reverse ? piece.start == 0 : piece.end() == path.length;
			}

			Array<double> depths(points.size() - 1, 0.);
			for (size_t i = 0; i < depths.size(); ++i)
			{
				auto& a = points[i];
				auto& b = points[i + 1];
				const double length = b.arc - a.arc;
				const double middle = (a.arc + b.arc) * .5;
				const auto& piece = path.pieces[path.pieceAt(middle)];
				const double arc = piece.local(middle);
				if (index[piece.edge->id].reinforced.any([&](const auto& range) { return range.first <= arc && arc <= range.second; }))
				{
					a.reinforced = b.reinforced = true;
					a.limit = b.limit = kSeatLimit;
					continue;
				}
				// 茨城県 橋梁計画・設計マニュアル 表2.9 の桁高支間比を参考にした景観用寸法。
				const double nominal = kSlabBottom + length / (count == 2 ? 23. : 20.);
				double limit = 3.1;
				const int steps = Max(1, static_cast<int>(Ceil(length / 2.5)));
				for (int j = 0; j <= steps; ++j)
				{
					limit = Min(limit, availableDepth(path, surfaces, a.arc + length * j / steps));
				}
				// 最低限の既存断面を下回る離隔は、道路の縦断計画側で解決する。
				depths[i] = Max(1.17, Min(nominal, limit));
				for (auto* point : { &a, &b })
				{
					point->limit = Min(point->limit, Max(1.17, limit));
					point->depth = Max(point->depth, depths[i]);
				}
			}
			for (auto& point : points)
			{
				point.depth = Min(point.depth, point.limit);
				if (!point.supported || point.reinforced) { continue; }
				const auto& piece = path.pieces[path.pieceAt(point.arc)];
				const double bottom = path.section(point.arc).centre.y - point.depth;
				const bool pads = point.minimumSoffit + (point.abutment ? kAbutmentDepth : kMinimumBeamDepth) < bottom;
				index[piece.edge->id].frames << Frame{ piece.local(point.arc), true, pads, point.minimumSoffit, point.abutment };
			}
			for (size_t i = 0; i < depths.size(); ++i)
			{
				if (depths[i] <= 0) { continue; }
				auto& a = points[i];
				auto& b = points[i + 1];
				// 支点の外側の短い張出しでは主桁を絞らず、端横桁まで同じ断面を通す。
				if (b.arc - a.arc < 2.5)
				{
					if (!a.supported) { depths[i] = a.depth = b.depth; }
					else if (!b.supported) { depths[i] = b.depth = a.depth; }
				}
				for (size_t j = path.pieceAt(a.arc); j < path.pieces.size() && path.pieces[j].start < b.arc; ++j)
				{
					const auto& piece = path.pieces[j];
					const auto& first = piece.reverse ? b : a;
					const auto& last = piece.reverse ? a : b;
					index[piece.edge->id].spans << GirderSpan{ piece.local(first.arc), piece.local(last.arc),
						depths[i], first.depth, last.depth };
				}
				// 閉断面には支点の横桁だけを置く。開断面は中間を対傾構で結ぶ。
				if (count == 2) { continue; }
				const int bays = static_cast<int>(Ceil((b.arc - a.arc) / 7.5));
				for (int j = 1; j < bays; ++j)
				{
					const double station = a.arc + (b.arc - a.arc) * j / bays;
					const auto& piece = path.pieces[path.pieceAt(station)];
					index[piece.edge->id].frames << Frame{ piece.local(station), false, false };
				}
			}
		}

		/// @brief 1 か所の支え方と費用。
		struct Support
		{
			float arc = 0;
			float columnLeft = 0, columnRight = 0;
			float scale = 1; ///< 柱・基礎の寸法倍率
			bool bearing = false; ///< 長径間用の支点を普通橋脚と二重に置かない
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

		/// @brief 水面・深い谷の連続部分を橋軸上で切り出す。一般の低い市街地高架には通常の支間を使う。
		struct Crossing
		{
			double start, end;
		};

		using namespace BridgeLayout::Detail;

		[[nodiscard]] Array<Crossing> crossings(const Alignment& path, const World& world)
		{
			constexpr double kStep = 8, kValley = 14, kBank = .4, kEndMargin = 12;
			constexpr double kMaxGrade = .065, kMinCosine = .986, kWidthChange = 1.5;
			Array<Crossing> result;
			// 浮動小数の弧長表は分割前後で数 mm 揺れる。測点数や径間境界を変えないよう cm 単位に丸める。
			constexpr double kCm = 100;
			const double usable = Round((path.length - 2 * kEndMargin) * kCm) / kCm;
			if (usable < kDesigns[0].minimum) { return result; }
			const int count = static_cast<int>(Ceil(usable / kStep));
			Optional<double> begin;
			Section first{};
			const auto finish = [&](double end)
			{
				if (begin && end - *begin >= kDesigns[0].minimum) { result << Crossing{ *begin, end }; }
				begin.reset();
			};
			double previous = 0;
			for (int i = 0; i <= count; ++i)
			{
				const double station = kEndMargin + usable * i / count;
				const Section section = path.section(station);
				const Vec3 p = section.centre;
				const double ground = world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z));
				const auto& piece = path.pieces[path.pieceAt(station)];
				const double grade = Abs(piece.curve.tangentAt(static_cast<float>(piece.local(station))).y);
				if ((p.y - ground < kValley && ground > world.waterPlanningHeight(p.x, p.z) + kBank)
					|| p.y - ground < GenerationSettings::get().roads_pierMinimumClearance || grade > kMaxGrade
					|| section.halfWidth * 2 < kMinimumWidth)
				{
					finish(previous);
					continue;
				}
				if (begin && (first.right.dot(section.right) < kMinCosine || Abs(first.halfWidth - section.halfWidth) > kWidthChange))
				{
					finish(previous);
				}
				if (!begin) { begin = station; first = section; }
				previous = station;
			}
			finish(previous);
			return result;
		}

		/// @brief 斜材の水平投影が車道内に入り込む急曲線には、短径間の桁を残す。
		[[nodiscard]] bool fitsChord(const Alignment& path, double a, double b, double tolerance)
		{
			constexpr double kInterval = 6;
			const Section first = path.section(a), last = path.section(b);
			const int count = static_cast<int>(Ceil((b - a) / kInterval));
			for (int i = 1; i < count; ++i)
			{
				const double t = static_cast<double>(i) / count;
				const Section section = path.section(Math::Lerp(a, b, t));
				for (const int side : { 0, 1 })
				{
					const Vec3 chord = first.point(side, 0).lerp(last.point(side, 0), t);
					if (Abs((chord - section.point(side, 0)).dot(section.right)) > tolerance) { return false; }
				}
			}
			return true;
		}

		/// @brief 両柱と基礎が収まる支点を探す。主塔は側径間の比率を保てる範囲で前後へ動かす。
		[[nodiscard]] Optional<Support> bearingAt(const Alignment& path, double& station, double reach, float scale,
			const World& world, const Surfaces& surfaces)
		{
			constexpr double kStep = 2, kClearance = 4;
			const int steps = static_cast<int>(Floor(reach / kStep));
			for (int i = 0; i <= steps * 2; ++i)
			{
				const double trial = station + (i % 2 ? 1 : -1) * ((i + 1) / 2) * kStep;
				const auto& piece = path.pieces[path.pieceAt(trial)];
				const Section section = path.section(trial);
				bool clear = true;
				for (const int side : { 0, 1 })
				{
					const Vec3 p = section.point(side, 0);
					const double ground = world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z));
					const Contact contact = surfaces.at({ p.x, p.z }, kPortalFooting * scale, p.y, piece.edge->id);
					clear &= p.y - ground >= kClearance && contact.depth <= 0;
				}
				if (!clear) { continue; }
				station = trial;
				Support support;
				support.arc = static_cast<float>(piece.local(station));
				support.bearing = true;
				support.scale = scale;
				support.columnLeft = static_cast<float>(piece.reverse ? -section.rightEdge : section.left);
				support.columnRight = static_cast<float>(piece.reverse ? -section.left : section.rightEdge);
				return support;
			}
			return none;
		}

		/// @brief 接続点で向きの変わる複数のエッジでも、支間を通して普通橋脚を外し、両端・主塔位置で受ける。
		void placeCrossing(const Alignment& path, Crossing crossing, const World& world, const Surfaces& surfaces,
			const HashTable<int, size_t>& slots, Array<Plan>& plans, Summary& summary)
		{
			constexpr double kSeparation = 10, kCurveTolerance = .65, kTrussTolerance = 3;
			constexpr double kShiftRatio = .04, kMaxShift = 20;
			const int units = static_cast<int>(Ceil((crossing.end - crossing.start) / kMaximumUnit));
			const double length = (crossing.end - crossing.start) / units;
			for (int unit = 0; unit < units; ++unit)
			{
				const double start = crossing.start + unit * length, end = start + length;
				const Design* design = &kDesigns[0];
				for (const auto& choice : kDesigns)
				{
					if (length >= choice.minimum) { design = &choice; }
				}
				Array<double> stations{ start };
				if (design->side > 0)
				{
					stations << start + length * design->side << end - length * design->side;
				}
				stations << end;
				// 全支点の柱と基礎を置ける場合だけ採用する。
				Array<Support> supports;
				for (size_t i = 0; i < stations.size(); ++i)
				{
					const bool tower = i > 0 && i + 1 < stations.size();
					const double reach = tower ? Min(kMaxShift, length * kShiftRatio) : 0;
					const auto support = bearingAt(path, stations[i], reach, tower ? design->towerScale : design->bearingScale, world, surfaces);
					const double tolerance = design->side > 0 ? kCurveTolerance : kTrussTolerance;
					if (!support || (i > 0 && !fitsChord(path, stations[i - 1], stations[i], tolerance))) { break; }
					supports << *support;
				}
				if (supports.size() != stations.size()) { continue; }
				for (size_t i = path.pieceAt(Max(0., start - kSeparation)); i < path.pieces.size(); ++i)
				{
					const auto& piece = path.pieces[i];
					if (piece.start > end + kSeparation) { break; }
					auto& plan = plans[slots.at(piece.edge->id)];
					plan.supports.remove_if([&](const Support& support)
					{
						const double station = piece.stationOf(support.arc);
						return !support.bearing && station >= start - kSeparation && station <= end + kSeparation;
					});
				}
				for (size_t i = 0; i < stations.size(); ++i)
				{
					const auto& piece = path.pieces[path.pieceAt(stations[i])];
					auto& plan = plans[slots.at(piece.edge->id)];
					if (i > 0) { plan.longestSpan = Max(plan.longestSpan, stations[i] - stations[i - 1]); }
					// 連続するユニットは同じ支点を共用する。
					if (!plan.supports.any([&](const Support& s) { return s.bearing && Abs(s.arc - supports[i].arc) < .01f; }))
					{
						plan.supports << supports[i];
					}
				}
				++summary.longBridges;
			}
		}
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
		const double footing = kPortalFooting * pier.scale;
		return {{centre + right * pier.columnLeft, footing}, {centre + right * pier.columnRight, footing}};
	}

	Summary place(RoadNetwork& network, const World& world, const Array<int>& edgeIds)
	{
		Stopwatch timer{StartImmediately::Yes};
		Summary summary;
		Array<int> targets;
		HashSet<int> selected, visited;
		Array<std::pair<Alignment, Array<Crossing>>> bridges;
		// 走査中は読み取り専用の道路網を使う。部分的な再配置でも、同じ橋の他の径間を分断しない。
		const RoadNetwork& roads = network;
		for (const int id : edgeIds)
		{
			const auto* edge = roads.getEdge(id);
			if (!edge || !edge->useElevation) { continue; }
			if (selected.insert(id).second) { targets << id; }
			if (!eligible(*edge) || visited.contains(id)) { continue; }
			Alignment path{ roads, *edge, visited };
			auto intervals = crossings(path, world);
			if (intervals.isEmpty()) { continue; }
			for (const auto& piece : path.pieces)
			{
				if (selected.insert(piece.edge->id).second) { targets << piece.edge->id; }
			}
			bridges.emplace_back(std::move(path), std::move(intervals));
		}
		if (targets.isEmpty()) { return summary; }

		Array<int> removed;
		for (const auto& object : network.objects())
		{
			if (object.id >= 0 && object.type == RoadObjectType::Pier && selected.contains(object.parentEdgeId)) { removed << object.id; }
		}
		for (const int id : removed) { network.removeObject(id); }
		targets.remove_if([&](int id) { return roads.getEdge(id)->tunnel; });

		const Surfaces surfaces{network, &world, targets};
		Array<Plan> plans(targets.size());
		constexpr size_t kBatch = 64;
		ParallelJobs::run(static_cast<int>((targets.size() + kBatch - 1) / kBatch), [&](int batch)
		{
			for (size_t i = batch * kBatch; i < Min(targets.size(), (batch + 1) * kBatch); ++i)
			{
				if (const auto curve = roads.getBezier(targets[i])) { plans[i] = Planner{*roads.getEdge(targets[i]), *curve, world, surfaces}.solve(); }
			}
		});
		if (!bridges.isEmpty())
		{
			HashTable<int, size_t> slots;
			for (size_t i = 0; i < targets.size(); ++i) { slots.emplace(targets[i], i); }
			for (const auto& [path, intervals] : bridges)
			{
				for (const auto& interval : intervals) { placeCrossing(path, interval, world, surfaces, slots, plans, summary); }
			}
		}
		for (size_t i = 0; i < targets.size(); ++i)
		{
			const Plan& plan = plans[i];
			summary.edges += !plan.supports.isEmpty();
			summary.onRoadRegular += plan.onRoadRegular;
			summary.longestSpan = Max(summary.longestSpan, plan.longestSpan);
			const auto curve = plan.supports.any([](const Support& s) { return s.columnRight > s.columnLeft; })
				? roads.getBezier(targets[i]) : none;
			for (const auto& support : plan.supports)
			{
				RoadObject pier;
				pier.parentEdgeId = targets[i];
				pier.arcPos = support.arc;
				pier.type = RoadObjectType::Pier;
				pier.scale = support.scale;
				pier.columnLeft = support.columnLeft;
				pier.columnRight = support.columnRight;
				if (curve && isPortal(pier)) { surfaces.fitBeam(*roads.getEdge(targets[i]), *curve, world, pier); }
				network.addObject(pier);
				++summary.piers;
				summary.portals += isPortal(pier);
				summary.onRoad += support.onRoad;
			}
		}
		DBG_LOG(U"[PierLayout] edges={} piers={} portals={} longBridges={} onRoadRegular={} onRoad={} longestSpan={:.0f} ms={:.1f}"_fmt(
			summary.edges, summary.piers, summary.portals, summary.longBridges, summary.onRoadRegular, summary.onRoad, summary.longestSpan, timer.msF()));
		return summary;
	}

	Summary placeAll(RoadNetwork& network, const World& world)
	{
		Array<int> targets;
		for (const auto& edge : network.edges()) { if (edge.id >= 0 && edge.useElevation) { targets << edge.id; } }
		return place(network, world, targets);
	}
}

BridgeLayout::Index BridgeLayout::buildIndex(const RoadNetwork& network, const World* world, const Array<int>* targets)
{
	using namespace Detail;
	Index index;
	Array<int> seeds;
	HashSet<int> selected;
	if (targets)
	{
		// 分割点をまたぐ支間には対象外の隣接エッジの橋脚と下道も必要。
		for (const int id : *targets)
		{
			const auto* edge = network.getEdge(id);
			if (!edge || !edge->useElevation || selected.contains(id)) { continue; }
			if (!roadDeck(*edge)) { selected.insert(id); continue; }
			const Alignment path{ network, *edge, selected };
			for (const auto& piece : path.pieces) { seeds << piece.edge->id; }
		}
		if (selected.empty()) { return index; }
	}
	else
	{
		for (const auto& edge : network.edges())
		{
			if (edge.id >= 0 && roadDeck(edge)) { seeds << edge.id; }
		}
	}
	for (const auto& object : network.objects())
	{
		if (object.id < 0 || object.type != RoadObjectType::Pier) { continue; }
		if (!targets || selected.contains(object.parentEdgeId)) { index[object.parentEdgeId].piers << object.id; }
	}
	const PierLayout::Surfaces surfaces{ network, world, seeds };
	HashSet<int> visited;
	for (const int id : seeds)
	{
		const auto* edge = network.getEdge(id);
		if (!edge || visited.contains(id)) { continue; }
		const Alignment path{ network, *edge, visited };
		if (path.pieces.isEmpty()) { continue; }
		Array<Bearing> bearings;
		for (const auto& piece : path.pieces)
		{
			for (const int objectId : at(index, piece.edge->id).piers)
			{
				const auto& pier = *network.getObject(objectId);
				const double station = piece.stationOf(Clamp(pier.arcPos, 0.f, piece.curve.totalLength));
				const auto section = path.section(station);
				const double left = piece.reverse ? -pier.columnRight : pier.columnLeft;
				const double right = piece.reverse ? -pier.columnLeft : pier.columnRight;
				const Vec2 offset{ left - section.left, right - section.rightEdge };
				// 対向する両構面を支える柱が必要。普通の門型は下の道に合わせた位置に立つ。
				constexpr double kBearingAllowance = .60;
				const bool supportsSides = eligible(*edge) && PierLayout::isPortal(pier) && Max(Abs(offset.x), Abs(offset.y)) <= kBearingAllowance;
				bearings << Bearing{ station, offset, supportsSides, &pier };
			}
		}
		bearings.sort_by([](const Bearing& a, const Bearing& b) { return a.station < b.station; });
		// 長い中央径間と二つの側径間を先に照合し、側径間だけを独立した橋と誤認しない。
		for (size_t first = 0; first + 1 < bearings.size(); ++first)
		{
			if (!bearings[first].supportsSides) { continue; }
			double maximum = kMaximumUnit;
			for (auto it = std::rbegin(kDesigns); it != std::rend(kDesigns); ++it)
			{
				const Design& design = *it;
				const size_t last = first + (design.side > 0 ? 3 : 1);
				constexpr double kArcTolerance = .02, kSideTolerance = .045;
				const double upper = maximum;
				maximum = design.minimum;
				if (last >= bearings.size() || !bearings[last].supportsSides) { continue; }
				const double length = bearings[last].station - bearings[first].station;
				if (length < design.minimum - kArcTolerance || length > upper + kArcTolerance) { continue; }
				if (design.side > 0)
				{
					const auto& a = bearings[first + 1];
					const auto& b = bearings[last - 1];
					if (!a.supportsSides || !b.supportsSides
						|| Abs((a.station - bearings[first].station) / length - design.side) > kSideTolerance
						|| Abs((bearings[last].station - b.station) / length - design.side) > kSideTolerance) { continue; }
				}
				const Array<Bearing> unit(bearings.begin() + first, bearings.begin() + last + 1);
				Assembly{ path, index, unit }.build(design);
				first = last - 1;
				break;
			}
		}
		for (const auto& piece : path.pieces)
		{
			auto& layout = index[piece.edge->id];
			layout.progressA = piece.stationOf(0) / path.length;
			layout.progressB = piece.stationOf(piece.curve.totalLength) / path.length;
			layout.reinforced.sort();
		}
		PierLayout::sizeGirders(network, path, bearings, surfaces, world, index);
	}
	return index;
}
