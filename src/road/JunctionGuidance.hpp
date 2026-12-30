#pragma once
#include "JunctionGeometry.hpp"
#include "RightTurn.hpp"
#include "RoadMarkingGenerator.hpp"
#include "JunctionCrossings.hpp"

/// @brief 市街交差点の路面標示。保存される編集用端点とは別に、描画キャッシュ構築時だけ平面形を求める。
namespace JunctionGuidance
{
	/// @brief 一つの凸な導流帯。軸は山形の先端方向。
	struct Island
	{
		Array<Vec2> rim;
		Vec2 base, axis;
		NodeZonePattern pattern;
	};

	/// @brief 右折内小回りの標示111。二つの道路軸方向の半対角線を持つ。
	struct Center
	{
		Vec2 point, a, b;
	};

	/// @brief 一つのノードに採用した標示の平面形。
	struct Plan
	{
		Array<Array<Vec2>> outlines; ///< 隅切りに沿う外側線
		Array<Line> dashes;         ///< 指導線の白い部分
		Array<Line> waits;          ///< 右折待機位置。交通制御の停止線とは別
		Array<Island> islands;
		Optional<Center> center;
	};

	/// @brief 描画と CPU 試験が共用する、実際の路面へ投影した三角形。
	struct Paint
	{
		MeshData outlines, dashes, waits, islands, diamond, arrows;
	};

	[[nodiscard]] Paint meshes(const RoadNetwork& network, const RoadNode& node, const World& world);

	/// @brief 鋭角の交差点で中心まで延ばした舗装も、指導線を投影する路面に加える。
	void appendExtensions(MeshData& surface, const RoadNetwork& network, const RoadNode& node, const World& world);

	namespace Detail
	{
		constexpr double kMargin = .6;       ///< 切り口からの空き [m]
		constexpr double kMinLane = 2.4;     ///< 誘導する車線の最小有効幅 [m]
		constexpr double kMinSpan = 19;      ///< 指導線を入れる交差点の横断距離 [m]
		constexpr double kDash = 1.1, kPitch = 2.35;
		constexpr double kVehicleRadius = 1.3; ///< 走行中心から確保する半幅 [m]
		constexpr double kOutline = .15;
		constexpr double kStraightCos = .70710678; ///< 既存の方向別矢印と同じ 45 度境界

		inline Vec2 right(Vec2 forward) { return { forward.y, -forward.x }; }

		/// @brief 法線の正側にある部分を残す。導流帯の外形と内部の縞に同じ切り抜きを使う。
		inline void clip(Array<Vec2>& points, Vec2 normal, Vec2 origin)
		{
			if (points.isEmpty()) { return; }
			Array<Vec2> kept;
			Vec2 previous = points.back();
			double before = (previous - origin).dot(normal);
			for (const auto& point : points)
			{
				const double after = (point - origin).dot(normal);
				if ((before < 0) != (after < 0)) { kept << previous.lerp(point, before / (before - after)); }
				if (after >= 0) { kept << point; }
				previous = point;
				before = after;
			}
			points = std::move(kept);
		}

		/// @brief 停止線、斜め横断歩道、旋回中の車体が占める向き付き矩形。depth と width は半長と半幅。
		struct Footprint
		{
			Vec2 center, forward;
			double depth, width;

			Vec2 nearest(Vec2 point) const
			{
				const Vec2 side = right(forward), delta = point - center;
				return center + forward * Clamp(delta.dot(forward), -depth, depth)
					+ side * Clamp(delta.dot(side), -width, width);
			}

			bool touches(const Line& line) const
			{
				const auto outside = [&](Vec2 axis, double radius)
				{
					const double a = (line.begin - center).dot(axis), b = (line.end - center).dot(axis);
					return Min(a,b) > radius || Max(a,b) < -radius;
				};
				return !outside(forward, depth) && !outside(right(forward), width);
			}
		};

		/// @brief 接続口の姿勢と実際の標示状態。inward は交差点へ向く。
		struct Arm
		{
			const RoadEdge* edge;
			float fraction;
			Vec2 mouth, inward;
			double cut;
			bool atA;
			bool marked;
			bool signalled;
			Optional<Vec2> leftEnd, rightEnd; ///< ノードから見た外側線の切り口

			double width(int index) const
			{
				const auto& lane = edge->lanes[index];
				return Math::Lerp(lane.offsetA_R - lane.offsetA_L, lane.offsetB_R - lane.offsetB_L, fraction);
			}
		};

		/// @brief 車線接続と、それに沿って保護する大型車の通過範囲。
		struct Movement
		{
			const LaneConnection* link;
			const Arm* from;
			const Arm* to;
			double widthIn, widthOut;
			bool straight, turnsRight;
			Array<Footprint> samples;

			Vec2 at(double t) const { return link->path.evaluate(static_cast<float>(t)).xz(); }
			bool guided() const
			{
				return from->marked && to->marked && Min(widthIn, widthOut) >= kMinLane;
			}
		};

		/// @brief ベジェの標本間も車体の通過範囲を確保。
		inline void sample(Movement& move)
		{
			const auto& curve = move.link->path;
			const Vec2 a = (curve.p1 - curve.p0).xz(), b = (curve.p2 - curve.p1).xz(), c = (curve.p3 - curve.p2).xz();
			const double speed = 3 * Max({ a.length(), b.length(), c.length() });
			constexpr double kStep = .36;
			const int count = Clamp(static_cast<int>(Ceil(speed / kStep)), 8, 512);
			move.samples.reserve(count+1);
			const double dt = .5 / count;
			constexpr double kHalfLength = 6., kRounding = .02;
			const double radius = Sqrt(Square(kHalfLength) + Square(kVehicleRadius));
			for (int i = 0; i <= count; ++i)
			{
				const double t = static_cast<double>(i) / count;
				const Vec2 velocity = (a.lerp(b,t)).lerp(b.lerp(c,t),t) * 3;
				const double length = velocity.length();
				const Vec2 forward = length > 1e-6 ? velocity / length : Vec2{ 1,0 };
				// 前後 dt の速度は半径 a·dt の円内。接線の回転で張り出す車端も矩形に含める。
				const double rate = 6 * ((b-a).lerp(c-b,t).length() + (c-2*b+a).length()*dt);
				const double sinAngle = length > rate * dt ? rate * dt / length : 1.;
				const double extra = kRounding + .5 * rate * dt * dt;
				move.samples << Footprint{ move.at(t), forward,
					Min(radius, kHalfLength + kVehicleRadius * sinAngle) + length * dt + extra,
					Min(radius, kVehicleRadius + kHalfLength * sinAngle) + extra };
			}
		}

		/// @brief 横断歩道・停止線は配置側と同じ切り口座標。手動追加分も除外する。
		inline void reserve(Array<Footprint>& blocked, const CubicBezier& curve, const RoadEdge& edge, RoadMarkingPlacement marking)
		{
			const bool crossing = marking.kind == RoadMarkingKind::Crosswalk;
			if (crossing) { marking = RoadMarkingGenerator::fitCrosswalk(marking, edge, curve.totalLength); }
			const Vec2 direction = curve.tangentAt(marking.arcOffset).xz().normalized();
			const double depth = crossing ? RoadMarkingGenerator::crosswalkHalfDepth(marking) : marking.length * .5;
			constexpr double kGap = .32;
			const auto range = RoadGeometry::roadbedRangeAt(edge, marking.arcOffset / curve.totalLength);
			const double half = Max(Abs(range.left), Abs(range.right));
			blocked << Footprint{ curve.positionAt(marking.arcOffset).xz(), direction,
				depth + kGap, half + kGap };
		}

		/// @brief 両端で進行方向をそろえ、区間側にある標示の端点と保護範囲を収集する。
		inline Optional<Arm> approach(const RoadNetwork& network, const RoadNode& node, const EdgeAttachment& attachment,
			Array<Footprint>& blocked)
		{
			const auto& edge = *network.getEdge(attachment.edgeId);
			const auto curve = network.getBezier(edge.id);
			if (!curve || curve->totalLength <= 0) { return none; }
			const bool start = edge.nodeA == node.id;
			const float cut = start ? edge.cutoffA : edge.cutoffB;
			const float arc = start ? cut : curve->totalLength - cut;
			const Vec2 inward = curve->tangentAt(arc).xz().normalized() * (start ? -1. : 1.);
			const bool enabled = !RoadMarkingGenerator::isOverridden(network, RoadMarkingKind::LaneLine, RoadMarkingScope::Edge, edge.id);
			Arm arm{ &edge, arc / curve->totalLength, curve->positionAt(arc).xz(), inward, cut, start,
				enabled && edge.roadType == RoadType::Arterial && edge.lanes.any([](const Lane& lane)
				{
					return lane.lineLeft != LineType::None || lane.lineRight != LineType::None;
				}), attachment.control == TrafficControl::Signal, none, none };
			const auto placement = RoadMarkingGenerator::approachAt(network, edge, node.id);
			if (placement.crosswalk && placement.crosswalk->autoGenerated) { reserve(blocked, *curve, edge, *placement.crosswalk); }
			if (placement.stopLine)
			{
				RoadMarkingPlacement line;
				line.kind = RoadMarkingKind::StopLine;
				line.arcOffset = arc + (start ? 1.f : -1.f) * *placement.stopLine;
				line.length = placement.stopThickness;
				reserve(blocked, *curve, edge, line);
			}
			for (const auto& marking : network.manualMarkings())
			{
				if (marking.edgeId == edge.id && marking.overrideMode != RoadMarkingOverrideMode::Suppress
					&& (marking.kind == RoadMarkingKind::Crosswalk || marking.kind == RoadMarkingKind::StopLine))
				{
					reserve(blocked, *curve, edge, marking);
				}
			}
			if (enabled && NodeMarkings::localOutlines(edge))
			{
				for (const auto& line : RoadMarkingGenerator::collectEdge(network, edge))
				{
					constexpr float kOverlap = .1f;
					const float seam = arc + (start ? -kOverlap : kOverlap);
					if (line.kind != RoadMarkingKind::LaneLine || line.boundaryType != LineType::SolidWhite
						|| seam < line.arcOffset - .01f || seam > line.arcOffset + line.length + .01f) { continue; }
					const auto range = RoadGeometry::roadbedRangeAt(edge, seam / curve->totalLength);
					const float lateral = Math::Lerp(line.lateralCenter, line.lateralEnd, seam / curve->totalLength);
					const bool left = Abs(lateral - range.left) < Abs(lateral - range.right);
					auto& endpoint = left == start ? arm.leftEnd : arm.rightEnd;
					endpoint = (curve->positionAt(seam) + tangentToRight(curve->tangentAt(seam)) * lateral).xz();
				}
			}
			return arm;
		}

		/// @brief 隅切りの断面列を舗装内へ寄せ、実際に外側線の届く端どうしを結ぶ。
		inline void corners(Plan& plan, const Array<Arm>& arms, const JunctionGeometry::Layout& layout, const Array<Footprint>& blocked)
		{
			if (layout.repaired) { return; }
			for (const auto& corner : layout.corners)
			{
				const auto& sections = corner.sections;
				if (sections.size() < 2) { continue; }
				const auto offset = [&](const JunctionGeometry::Section& section, bool first) -> Optional<double>
				{
					constexpr double kInset = .1, kMatch = .8;
					for (const auto& arm : arms)
					{
						const auto& end = first ? arm.leftEnd : arm.rightEnd;
						if (!end || end->distanceFrom(section.position.xz()) > kMatch) { continue; }
						return Max(kInset, (section.position.xz() - *end).dot(section.outward.xz()));
					}
					return none;
				};
				const auto start = offset(sections.front(), true), end = offset(sections.back(), false);
				if (!start && !end) { continue; }
				// 片側だけ無標示のときは隅切りの曲線で止め、横道の直線へ延ばさない。
				const auto& head = sections.front();
				const auto& tail = sections.back();
				constexpr double kTangent = .998;
				if ((!start || !end) && head.outward.dot(tail.outward) > kTangent) { continue; }
				Array<Vec2> chain;
				for (const auto& section : sections)
				{
					if ((!start && section.outward.dot(head.outward) > kTangent)
						|| (!end && section.outward.dot(tail.outward) > kTangent)) { continue; }
					const double inset = Math::Lerp(start.value_or(end.value_or(0.)), end.value_or(start.value_or(0.)), section.fraction);
					const Vec2 point = (section.position - section.outward * inset).xz();
					if (!chain.isEmpty() && blocked.any([&](const Footprint& area) { return area.touches({ chain.back(), point }); }))
					{
						chain.clear();
						break;
					}
					chain << point;
				}
				if (chain.size() >= 2 && ((start && end) || chain.size() >= 4)) { plan.outlines << std::move(chain); }
			}
		}

		constexpr double kMinLength = 3.1, kMaxLength = 13.;

		/// @brief 中心点を残す半平面で順次切り抜き、全ての標本から車幅と近似誤差を確保する。
		inline Optional<Island> fitIsland(Vec2 start, Vec2 axis, double half, double length,
			const Array<Movement>& moves, const Array<Footprint>& blocked)
		{
			const Vec2 side = right(axis);
			const Vec2 end = start + axis * length;
			constexpr double kTaper = .35, kAnchorPart = .35, kMaxAnchor = 1.24;
			const Vec2 tip = side * (half * kTaper);
			Array<Vec2> rim{ start - side * half, start + side * half, end + tip, end - tip };
			const Vec2 anchor = start + axis * Min(length * kAnchorPart, kMaxAnchor);
			for (const auto& move : moves)
			{
				for (const auto& box : move.samples)
				{
					const Vec2 delta = anchor - box.center;
					const double radius = box.width + box.depth;
					if (Abs(delta.dot(side)) > half + radius || Abs(delta.dot(axis)) > length + radius) { continue; }
					const Vec2 limit = box.nearest(anchor);
					if (limit.distanceFromSq(anchor) < 1e-8) { return none; }
					const Vec2 normal = (anchor - limit).normalized();
					if (rim.any([&](Vec2 v) { return (v-limit).dot(normal) < 0; }))
					{
						clip(rim, normal, limit);
						if (rim.size() < 3) { return none; }
					}
				}
			}
			double reach = 0, nearEnd = Math::Inf, area = 0;
			for (size_t i = 0; i < rim.size(); ++i)
			{
				const Vec2 a = rim[i], b = rim[(i+1) % rim.size()];
				reach = Max(reach, (a-start).dot(axis));
				nearEnd = Min(nearEnd, (a-start).dot(axis));
				area += Abs((a-anchor).cross(b-anchor)) * .5;
				if (blocked.any([&](const Footprint& box) { return box.touches({a,b}) || box.touches({anchor,a}); })) { return none; }
			}
			constexpr double kMinWidth = 1.05, kChevronWidth = 2.65;
			if (reach - nearEnd < kMinLength || area < (reach - nearEnd) * kMinWidth) { return none; }
			const bool wide = area > (reach - nearEnd) * kChevronWidth && half >= kChevronWidth * .6;
			return Island{ std::move(rim), start, axis, wide ? NodeZonePattern::Chevron : NodeZonePattern::Zebra };
		}

		/// @brief 中央帯の延長にある余白を、全経路の車両通過範囲の手前で切る。縞の隙間も含めて保護する。
		inline Optional<Island> island(const Arm& arm, const Array<Movement>& moves, const Array<Footprint>& blocked)
		{
			const Vec2 axis = arm.inward, side = right(axis);
			if (!moves.any([&](const Movement& m) { return m.from == &arm; })
				|| !moves.any([&](const Movement& m) { return m.to == &arm; })) { return none; }
			// 閉鎖中や接続先のない走行車線を中央帯として数えない。
			double low = -Math::Inf, high = Math::Inf;
			const double sign = arm.atA ? -1. : 1.;
			for (const auto& lane : arm.edge->lanes)
			{
				if (lane.type == LaneType::KeepOut || lane.type == LaneType::TrafficIsland) { continue; }
				const bool forward = lane.dir == LaneDir::Forward;
				const double a = forward ? lane.offsetA_R : lane.offsetA_L;
				const double b = forward ? lane.offsetB_R : lane.offsetB_L;
				const double inner = Math::Lerp(a, b, arm.fraction) * sign;
				if (lane.dir == (arm.atA ? LaneDir::Backward : LaneDir::Forward))
				{
					low = Max(low, inner);
				}
				else
				{
					high = Min(high, inner);
				}
			}
			if (!std::isfinite(low) || !std::isfinite(high) || high < low - .01) { return none; }
			for (const auto& part : arm.edge->parts)
			{
				if (part.type != RoadPartType::Median || !RoadGeometry::isRenderableStrip(part)) { continue; }
				const double a = RoadGeometry::partOffsetAt(part, arm.fraction, true) * sign;
				const double b = RoadGeometry::partOffsetAt(part, arm.fraction, false) * sign;
				if (Max(a,b) < low || Min(a,b) > high) { continue; }
				low = Min(low, Min(a,b));
				high = Max(high, Max(a,b));
			}

			constexpr double kMaxHalf = 3.6, kFraction = .66;
			const double length = Min(kMaxLength, arm.cut * kFraction);
			constexpr double kShoulder = .42, kMinGap = .4;
			if (high - low < kMinGap) { return none; }
			const double half = Min(kMaxHalf, (high - low) * .5 + kShoulder);
			const Vec2 start = arm.mouth + side * ((low + high) * .5) + axis * kMargin;
			return fitIsland(start, axis, half, length, moves, blocked);
		}

		/// @brief 左折が直進から離れる側にだけ、上流を向く導流帯の候補を置く。
		inline Optional<Island> splitIsland(const Arm& arm, const Array<Movement>& moves, const Array<Footprint>& blocked)
		{
			constexpr double kMinCut = 17, kMinOpening = 4.6, kMaxHalf = 3.2;
			if (arm.cut < kMinCut || !NodeMarkings::wideStreet(*arm.edge)) { return none; }
			const Movement* straight = nullptr;
			const Movement* left = nullptr;
			const Vec2 side = right(arm.inward);
			for (const auto& m : moves)
			{
				if (m.from != &arm || !m.guided()) { continue; }
				if (m.straight && (!straight || (m.link->path.p0 - straight->link->path.p0).xz().dot(side) < 0))
				{
					straight = &m;
				}
				if (side.dot(-m.to->inward) < -kStraightCos
					&& (!left || (m.link->path.p3 - left->link->path.p3).xz().dot(arm.inward) > 0))
				{
					left = &m;
				}
			}
			if (!left || !straight || left->to == straight->to) { return none; }
			constexpr double kCutPart = .68, kTurnPart = .56, kStraightPart = .45;
			const double span = Min({ arm.cut * kCutPart, left->link->path.totalLength * kTurnPart,
				straight->link->path.totalLength * kStraightPart });
			const auto at = [&](const Movement& m) { return m.link->path.positionAt(static_cast<float>(span)).xz(); };
			const Vec2 a = at(*left), b = at(*straight);
			const double gap = (b - a).dot(side);
			if (gap < kMinOpening) { return none; }
			const Vec2 start = (a + b) * .5;
			const Vec2 upstream = (left->link->path.p0 + straight->link->path.p0).xz() * .5 - start;
			if (upstream.length() < kMinLength) { return none; }
			constexpr double kReserve = 1.45;
			return fitIsland(start, upstream.normalized(), Min(kMaxHalf, gap * .5 - kReserve),
				Min(kMaxLength, upstream.length() - kMargin), moves, blocked);
		}

		/// @brief 先に選んだ帯・待機線・指導線に重なる部分は一筆ずつ省く。
		inline bool clear(const Plan& plan, const Array<Footprint>& blocked, const Line& line)
		{
			if (blocked.any([&](const Footprint& box) { return box.touches(line); })) { return false; }
			constexpr double kBuffer = .42;
			const auto close = [&](const Line& other)
			{
				return line.intersects(other) || line.closest(other.begin).distanceFromSq(other.begin) < Square(kBuffer)
					|| line.closest(other.end).distanceFromSq(other.end) < Square(kBuffer)
					|| other.closest(line.begin).distanceFromSq(line.begin) < Square(kBuffer)
					|| other.closest(line.end).distanceFromSq(line.end) < Square(kBuffer);
			};
			if (plan.waits.any(close) || plan.dashes.any(close)) { return false; }
			for (const auto& zone : plan.islands)
			{
				bool inside = true;
				for (size_t i = 0; i < zone.rim.size(); ++i)
				{
					const Line edge{ zone.rim[i], zone.rim[(i+1) % zone.rim.size()] };
					if (close(edge)) { return false; }
					if ((edge.end - edge.begin).cross(line.begin - edge.begin) < 0) { inside = false; }
				}
				if (inside) { return false; }
			}
			return true;
		}

		/// @brief 曲線上の長さから一筆の両端を決める。短い断片や孤立した一筆は描かない。
		inline void guide(Plan& plan, const Array<Footprint>& blocked, const CubicBezier& path, double finish)
		{
			const int count = static_cast<int>(Floor((finish - kMargin - kDash) / kPitch)) + 1;
			if (count < 2) { return; }
			const double first = (finish + kMargin - kDash - (count-1)*kPitch) * .5;
			Array<Line> strokes;
			for (int i = 0; i < count; ++i)
			{
				const double arc = first + i*kPitch;
				const Line stroke{ path.positionAt(static_cast<float>(arc)).xz(), path.positionAt(static_cast<float>(arc + kDash)).xz() };
				if (clear(plan, blocked, stroke)) { strokes << stroke; }
			}
			if (strokes.size() >= 2) { plan.dashes.append(strokes); }
		}

		/// @brief 同方向の隣接する直進車線の間を一本だけ選ぶ。合流や一車線からの枝分かれは結ばない。
		inline Optional<CubicBezier> divider(const Arm& arm, const Array<Movement>& moves)
		{
			Optional<CubicBezier> best;
			double score = -Math::Inf;
			for (const auto& a : moves)
			{
				if (a.from != &arm || !a.straight || !a.guided() || a.link->path.totalLength < kMinSpan) { continue; }
				for (const auto& b : moves)
				{
					if (b.from != &arm || b.to != a.to || !b.straight || !b.guided()) { continue; }
					const auto& p = a.link->path;
					const auto& q = b.link->path;
					const Vec2 sideIn = right(arm.inward), sideOut = right(-a.to->inward);
					const Vec2 leftIn = p.p0.xz() + sideIn * (a.widthIn * .5);
					const Vec2 leftOut = p.p3.xz() + sideOut * (a.widthOut * .5);
					constexpr double kTolerance = .14;
					if (leftIn.distanceFrom(q.p0.xz() - sideIn * (b.widthIn * .5)) > kTolerance
						|| leftOut.distanceFrom(q.p3.xz() - sideOut * (b.widthOut * .5)) > kTolerance) { continue; }
					// 共有境界の始終点は異幅にも対応。制御点は各経路の接線・ハンドル長を内分する。
					const double t = a.widthIn / (a.widthIn + b.widthIn), u = a.widthOut / (a.widthOut + b.widthOut);
					const CubicBezier path{ p.p0.lerp(q.p0,t), p.p1.lerp(q.p1,t), p.p2.lerp(q.p2,u), p.p3.lerp(q.p3,u) };
					const auto painted = [](const Arm& end, int laneA, int laneB)
					{
						const auto& first = end.edge->lanes[laneA];
						const auto& second = end.edge->lanes[laneB];
						return first.dir == LaneDir::Forward
							? first.lineRight != LineType::None || second.lineLeft != LineType::None
							: first.lineLeft != LineType::None || second.lineRight != LineType::None;
					};
					if (!painted(arm, a.link->fromLaneIndex, b.link->fromLaneIndex)
						|| !painted(*a.to, a.link->toLaneIndex, b.link->toLaneIndex)) { continue; }
					const double shift = Abs((leftOut - leftIn).dot(sideIn));
					constexpr double kCenterWeight = .01;
					const double rank = shift - Abs((leftIn - arm.mouth).dot(sideIn)) * kCenterWeight;
					if (rank > score) { score = rank; best = path; }
				}
			}
			return best;
		}

		/// @brief 標示111の中心部。直進と右折の車体を除いた空間に、道路軸を対角線とするひし形を収める。
		inline void centerMark(Plan& plan, const RoadNode& node, const Array<Arm>& arms,
			const Array<Movement>& moves, Array<Footprint>& blocked)
		{
			constexpr double kMinCut = 15., kParallel = .92, kCross = .40;
			if (arms.size() != 4 || !node.signalPlacement || !arms.all([&](const Arm& arm)
			{
				return arm.marked && arm.signalled && arm.cut >= kMinCut && arm.edge->lanes.size() >= 3
					&& moves.any([&](const Movement& m) { return m.from == &arm && m.straight && m.guided(); })
					&& moves.any([&](const Movement& m) { return m.from == &arm && m.turnsRight && m.guided(); });
			})) { return; }

			const Vec2 center = node.position.xz();
			const Vec2 a = arms.front().inward;
			Vec2 b{ 0, 0 };
			int opposite = 0;
			for (const auto& arm : arms)
			{
				if (arm.inward.dot(a) < -kParallel) { ++opposite; }
				if (Abs(arm.inward.dot(a)) < kCross && arm.inward.cross(a) > 0) { b = arm.inward; }
			}
			if (opposite != 1 || b.isZero() || !arms.any([&](const Arm& arm) { return arm.inward.dot(b) < -kParallel; })) { return; }

			// 各車体と中心の分離軸に対し、正負両側の頂点までの上限を解く。
			constexpr double kMaxTip = 2.4, kMinTip = .50, kAspect = 2.25;
			double x = kMaxTip, y = kMaxTip;
			for (const auto& move : moves)
			{
				for (const auto& body : move.samples)
				{
					if (center.distanceFromSq(body.center) > Square(10.)) { continue; }
					// 直進車では車体側面の分離軸を優先。車端への斜めの最近点で長手方向を削らない。
					const Vec2 normal = right(body.forward);
					const double lateral = (center - body.center).dot(normal);
					const Vec2 gap = move.straight && Abs(lateral) > body.width
						? normal * (lateral - Clamp(lateral, -body.width, body.width)) : center - body.nearest(center);
					if (gap.lengthSq() < 1e-8) { return; }
					const auto constrain = [&](Vec2 axis, double& extent)
					{
						const double scale = Abs(gap.dot(axis));
						if (scale > 1e-8) { extent = Min(extent, gap.lengthSq() / scale); }
					};
					constrain(a, x);
					constrain(b, y);
				}
			}
			if (Min(x, y) < kMinTip || Max(x, y) < 1.1) { return; }
			x = Min(x, kAspect * y);
			y = Min(y, kAspect * x);
			constexpr double kKeep = 3.9;
			const Footprint area{ center, a, kKeep, kKeep };
			if (blocked.any([&](const Footprint& box) { return box.nearest(center).distanceFromSq(center) < Square(kKeep); })
				|| plan.waits.any([&](const Line& line) { return area.touches(line); })
				|| plan.dashes.any([&](const Line& line) { return area.touches(line); })
				|| plan.islands.any([&](const Island& island)
				{
					return island.rim.any([&](Vec2 p) { return area.nearest(p).distanceFromSq(p) < 1e-8; });
				})) { return; }
			plan.center = Center{ center, a * x, b * y };
			blocked << area;
		}

		/// @brief 運行用の接続弧長に合わせ、同じ右折専用入口の待機位置を一組にまとめる。
		inline bool waitingPosition(Plan& plan, const RoadNode& node, const Arm& arm, const Array<Movement>& moves, const Array<Footprint>& blocked)
		{
			if (!arm.signalled || arm.cut * 2 < kMinSpan || arm.edge->lanes.size() < 3) { return false; }
			const Movement* selected = nullptr;
			float arc = Math::InfF;
			for (const auto& turn : moves)
			{
				if (turn.from != &arm || !turn.guided() || !turn.turnsRight) { continue; }
				if (moves.any([&](const Movement& other)
				{
					return other.from == &arm && other.link->fromLaneIndex == turn.link->fromLaneIndex
						&& (!other.turnsRight || other.to != turn.to);
				})) { continue; }
				const auto wait = RightTurn::waiting(node, *turn.link);
				if (!wait || wait->frontArc > arc) { continue; }
				if (selected && wait->frontArc == arc)
				{
					const Vec2 side = right(-turn.to->inward);
					if ((turn.link->path.p3 - selected->link->path.p3).xz().dot(side) <= 0) { continue; }
				}
				arc = wait->frontArc;
				selected = &turn;
			}
			if (!selected) { return false; }
			const auto& path = selected->link->path;
			const Vec2 point = path.positionAt(arc).xz();
			const Vec2 side = tangentToRight(path.tangentAt(arc)).xz();
			constexpr double kHalfBar = .41;
			double half = Min(1.6, selected->widthIn * kHalfBar);
			// 車線幅が異なる場合も、横線の端を対向直進の車線内へ出さない。
			for (const auto& through : moves)
			{
				if (through.to != &arm || !through.straight) { continue; }
				constexpr double kExtra = .20;
				const double reserve = Max(through.widthIn, through.widthOut) * .5 + kExtra;
				for (const auto& box : through.samples)
				{
					half = Min(half, point.distanceFrom(box.center) - reserve);
				}
			}
			if (half < 1.) { return false; }
			const Line bar{ point - side * half, point + side * half };
			if (!clear(plan, blocked, bar)) { return false; }
			plan.waits << bar;
			// 右折経路の両側を評価し、導流帯がある場合も長く続く側だけを案内する。
			constexpr double kEndGap = .5;
			const int count = static_cast<int>(Floor((arc - kMargin - kEndGap - kDash) / kPitch)) + 1;
			Array<Line> best;
			for (const double sign : { 1., -1. })
			{
				const auto at = [&](double s)
				{
					const float distance = static_cast<float>(s);
					return path.positionAt(distance).xz() + tangentToRight(path.tangentAt(distance)).xz() * (half * sign);
				};
				Array<Line> markers;
				for (int i = 0; i < count; ++i)
				{
					const double end = arc - kEndGap - i * kPitch;
					const Line line{ at(end - kDash), at(end) };
					if (!clear(plan, blocked, line)) { break; }
					markers << line;
				}
				if (markers.size() > best.size()) { best = std::move(markers); }
			}
			plan.dashes.append(best);
			return true;
		}
	}

	/// @brief 高速、優先道路、手動設定は従来経路に任せる。市街地では同じ入口から全進路を線で結ばない。
	[[nodiscard]] inline Plan build(const RoadNetwork& network, const RoadNode& node, const JunctionGeometry::Layout& layout)
	{
		using namespace Detail;
		Plan plan;
		if (!NodeMarkings::streetApplies(network, node) || RoadPriority::through(network, node)
			|| RoadMarkingGenerator::isOverridden(network, RoadMarkingKind::LaneLine, RoadMarkingScope::Node, node.id)) { return plan; }
		Array<Footprint> blocked;
		// 斜め横断の縞と縞の間にも、指導線や右折待機線を描かない。
		if (node.signalPlacement && node.signalPlacement->pedestrianControl >= PedestrianControl::DiagonalA)
		{
			const auto crossings = JunctionCrossings::build(network, node);
			for (const auto& line : crossings.diagonals)
			{
				const Vec2 a = crossings.corners[line.from].point().xz(), b = crossings.corners[line.to].point().xz();
				blocked << Footprint{(a + b) * .5, (b - a).normalized(), (b - a).length() * .5 + .32, line.width * .5 + .32};
			}
		}
		Array<Arm> arms;
		for (const auto& attachment : node.attachments)
		{
			auto arm = approach(network, node, attachment, blocked);
			if (!arm) { return {}; }
			arms << *arm;
		}
		corners(plan, arms, layout, blocked);
		if (!arms.any([](const Arm& arm) { return arm.marked && NodeMarkings::wideStreet(*arm.edge); })) { return plan; }
		// 同じ交差点なら登録順を変えても同じ進路を優先する。
		arms.sort_by([](const Arm& a, const Arm& b)
		{
			if (a.edge->lanes.size() != b.edge->lanes.size()) { return a.edge->lanes.size() > b.edge->lanes.size(); }
			return a.edge->id < b.edge->id;
		});
		Array<Movement> moves;
		for (const auto& link : node.laneConnections)
		{
			const auto find = [&](int id) { return std::find_if(arms.begin(), arms.end(), [&](const Arm& a) { return a.edge->id == id; }); };
			const auto from = find(link.fromEdgeId), to = find(link.toEdgeId);
			if (from == arms.end() || to == arms.end() || !isPassable(*from->edge, link.fromLaneIndex)
				|| !isPassable(*to->edge, link.toLaneIndex) || link.path.totalLength <= 0) { continue; }
			if (!RoadMarkingGenerator::enters(from->edge->lanes[link.fromLaneIndex], from->atA)
				|| !RoadMarkingGenerator::enters(to->edge->lanes[link.toLaneIndex], !to->atA)) { continue; }
			const double cosine = from->inward.dot(-to->inward);
			moves << Movement{ &link, &*from, &*to, from->width(link.fromLaneIndex), to->width(link.toLaneIndex),
				from != to && cosine >= kStraightCos, from != to && Abs(cosine) < kStraightCos && right(from->inward).dot(-to->inward) > 0, {} };
			sample(moves.back());
		}

		const auto hidden = [&](RoadMarkingKind kind) { return RoadMarkingGenerator::isOverridden(network, kind, RoadMarkingScope::Node, node.id); };
		if (!hidden(RoadMarkingKind::ZebraZone))
		{
			for (const auto& arm : arms)
			{
				if (!arm.marked || arm.cut * 2 < kMinSpan
					|| RoadMarkingGenerator::isOverridden(network, RoadMarkingKind::ZebraZone, RoadMarkingScope::Edge, arm.edge->id)) { continue; }
				auto zone = island(arm, moves, blocked);
				if (!zone) { zone = splitIsland(arm, moves, blocked); }
				if (!zone) { continue; }
				bool free = true;
				for (size_t i = 0; i < zone->rim.size() && free; ++i)
				{
					free = clear(plan, blocked, { zone->rim[i], zone->rim[(i+1)%zone->rim.size()] });
				}
				if (free) { plan.islands << std::move(*zone); }
			}
		}

		if (!hidden(RoadMarkingKind::StopLine))
		{
			for (const auto& arm : arms)
			{
				if (plan.waits.size() >= 2) { break; }
				waitingPosition(plan, node, arm, moves, blocked);
			}
		}
		if (!hidden(RoadMarkingKind::ZebraZone) && !hidden(RoadMarkingKind::DirectionArrow))
		{
			centerMark(plan, node, arms, moves, blocked);
		}
		// 一つの直進軸だけを強調し、交差方向との格子を避ける。
		Optional<Vec2> axis;
		for (const auto& arm : arms)
		{
			if (!arm.marked || (axis && axis->dot(arm.inward) > -kStraightCos)) { continue; }
			if (const auto path = divider(arm, moves))
			{
				guide(plan, blocked, *path, path->totalLength - kMargin);
				if (axis) { break; }
				axis = arm.inward;
			}
		}
		return plan;
	}
}
