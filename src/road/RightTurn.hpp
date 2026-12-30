#pragma once
#include "RoadTypes.hpp"

/// @brief 車線接続を走る車両と指導線で共有する右折の幾何。描画や道路網全体に依存しない。
namespace RightTurn
{
	/// @brief 車両前端が目安線に達する弧長。停止余裕と車体半長は運行側で引く。
	struct Wait
	{
		int connectionId;
		float frontArc;
	};

	constexpr double kStraightCos = .70710678; ///< 進行方向の分類境界（45度）
	constexpr double kMinReach = 10.;         ///< 切り口から交差点中心までの最小距離 [m]

	/// @brief 入口の接線は変えず、中央の内側を通るように両ハンドルの長さを同時に解く。
	[[nodiscard]] inline CubicBezier path(const CubicBezier& original, Vec2 center, double laneWidth, Vec2 innerExit)
	{
		const Vec2 start = original.p0.xz(), end = innerExit;
		const Vec3 in = (original.p1 - original.p0).normalized(), out = (original.p3 - original.p2).normalized();
		const Vec2 a = in.xz(), b = out.xz();
		const double cross = a.cross(b);
		if (cross >= -kStraightCos || (center - start).dot(a) < kMinReach || (end - center).dot(b) < kMinReach)
		{
			return original;
		}
		// 接線の交点を越えて制御点を延ばすと逆向きにふくらむ。交点までの距離で上限を決める。
		const double entry = (end - start).cross(b) / cross;
		const double exit = a.cross(end - start) / cross;
		if (Min(entry, exit) < kMinReach) { return original; }

		// 右折先の中央寄り車線を基準にする。右折レーンから先の全出口で進入時の曲率をそろえる。
		constexpr double kMinOffset = 4., kMaxOffset = 5., kWidthFactor = 1.43, kSpread = .15;
		const double lateral = Abs((end - center).cross(b));
		const double offset = Clamp(laneWidth * kWidthFactor - lateral * kSpread, kMinOffset, kMaxOffset);
		const Vec2 middle = center + (b - a).normalized() * offset;
		// B(1/2) = (P0 + P3)/2 + 3/8 (a h0 - b h1)
		const Vec2 shift = (middle - (start + end) * .5) * (8. / 3.);
		constexpr double kMinHandle = .34, kMaxHandle = .96;
		const double baseIn = Clamp(shift.cross(b) / cross, entry * kMinHandle, entry * kMaxHandle);
		const double baseOut = Clamp(shift.cross(a) / cross, exit * kMinHandle, exit * kMaxHandle);
		// 出口が遠いほど少し手前から向きを変える。始点の曲率は (exit - h1) / h0² に比例する。
		constexpr double kFan = .24;
		const double delta = a.cross(original.p3.xz() - end) / cross;
		const double h0 = Max(baseIn * .7, baseIn - kFan * original.p3.xz().distanceFrom(end));
		const double h1 = exit + delta - (exit - baseOut) * Square(h0 / baseIn);
		if (h1 < kMinReach * .25) { return original; }
		// 狭い側の出口でも入口から元の大回りに戻さず、必要な分だけハンドルを戻す。
		constexpr double kMinRadius = 7., kRetain = .8;
		for (double blend : { 1., kRetain, kRetain * kRetain })
		{
			const CubicBezier candidate{ original.p0, original.p1.lerp(original.p0 + in * h0, blend),
				original.p2.lerp(original.p3 - out * h1, blend), original.p3 };
			if (candidate.minimumHorizontalRadius() >= kMinRadius) { return candidate; }
		}
		return original;
	}

	/// @brief 青が重なる対向直進がある場合だけ待機する。個別の矢印現示による右折は除く。
	[[nodiscard]] inline bool simultaneous(const RoadNode& node, int turnId, int opposingId)
	{
		if (!node.signalPlacement || node.signalPlacement->phases.isEmpty()) { return true; }
		return node.signalPlacement->phases.any([&](const SignalPhaseDef& phase)
		{
			return phase.greenConnectionIds.contains(turnId) && phase.greenConnectionIds.contains(opposingId);
		});
	}

	/// @brief 車線数変化などで対向側の走行域が入口に迫る場合は内部待機を設けない。
	[[nodiscard]] inline bool enoughRoom(double reach, float arc)
	{
		constexpr double kStorage = 4.6, kMinFraction = .45;
		return arc >= Max(kStorage, reach * kMinFraction);
	}

	/// @brief 右折と対向直進が同時に通行できる場面で、両車線が接近する手前の弧長を求める。
	[[nodiscard]] inline Optional<float> limitFor(const RoadNode& node, const LaneConnection& turn)
	{
		const auto& curve = turn.path;
		const Vec2 in = curve.tangentAt(0).xz().normalized();
		const Vec2 out = curve.tangentAt(curve.totalLength).xz().normalized();
		const double reach = (node.position - curve.p0).xz().dot(in);
		if (in.cross(out) >= -kStraightCos || reach < kMinReach) { return none; }

		// 対向車線の半幅、横線の半長と塗装余裕を確保。旋回した車体の後部は流入車線側に残る。
		constexpr float kBeforeCenter = 5.4f, kClearance = 3.15f, kTurnPart = .65f;
		constexpr int kSections = 24, kIterations = 12;
		float limit = Min(static_cast<float>(reach) - kBeforeCenter, curve.totalLength * kTurnPart);
		bool conflict = false;
		for (const auto& other : node.laneConnections)
		{
			if (other.toEdgeId != turn.fromEdgeId || other.fromEdgeId == turn.fromEdgeId) { continue; }
			const auto& through = other.path;
			const Vec2 against = through.tangentAt(0).xz().normalized();
			if (against.dot(in) > -kStraightCos || against.dot(through.tangentAt(through.totalLength).xz()) < kStraightCos
				|| !simultaneous(node, turn.id, other.id)) { continue; }
			conflict = true;
			// 有限長の弦に対する最近点を使い、斜交・車線数変化で遠くの接線を延長しない。
			std::array<Line, kSections> segments;
			Vec2 previous = through.p0.xz();
			for (int i = 0; i < kSections; ++i)
			{
				const Vec2 next = through.evaluate(static_cast<float>(i + 1) / kSections).xz();
				segments[i] = Line{ previous, next };
				previous = next;
			}
			const auto close = [&](float arc)
			{
				const Vec2 p = curve.positionAt(arc).xz();
				for (const auto& segment : segments)
				{
					if (segment.closest(p).distanceFromSq(p) < Square(kClearance)) { return true; }
				}
				return false;
			};
			if (!close(limit)) { continue; }
			float first = 0, last = limit;
			for (int step = 0; step < kIterations; ++step)
			{
				const float mid = (first + last) * .5f;
				if (close(mid)) { last = mid; } else { first = mid; }
			}
			limit = first;
		}
		if (!conflict || !enoughRoom(reach, limit)) { return none; }
		return limit;
	}

	/// @brief 同じ流入車線で複数の出口に分かれても、一つの横線に各経路の前端が届く弧長を求める。
	[[nodiscard]] inline float beforeSplit(const CubicBezier& a, const CubicBezier& b, float limit)
	{
		// 横線の最小半長 1 m に端の余白を取り、接線方向には線幅程度のずれだけを許す。
		constexpr double kSpread = .90, kLongitudinal = .20;
		const auto together = [&](float arc)
		{
			const Vec2 delta = (a.positionAt(arc) - b.positionAt(arc)).xz();
			return delta.lengthSq() <= Square(kSpread)
				&& Abs(delta.dot(a.tangentAt(arc).xz())) <= kLongitudinal
				&& Abs(delta.dot(b.tangentAt(arc).xz())) <= kLongitudinal;
		};
		if (together(limit)) { return limit; }
		float first = 0;
		for (int i = 0; i < 12; ++i)
		{
			const float mid = (first + limit) * .5f;
			if (together(mid)) { first = mid; } else { limit = mid; }
		}
		return first;
	}

	/// @brief 同じ車線から同じ右折先へ分かれる接続のうち、最も手前の位置を共用する。
	/// @details 弧長は接続始点から車両前端まで [m]。通行の許可・安全判定は運行側に委ねる。
	[[nodiscard]] inline Optional<Wait> waiting(const RoadNode& node, const LaneConnection& turn)
	{
		const auto* arm = node.getAttachment(turn.fromEdgeId);
		if (node.type != NodeType::Intersection || !arm || arm->control != TrafficControl::Signal) { return none; }
		auto limit = limitFor(node, turn);
		if (!limit) { return none; }
		const auto sharesEntry = [&](const LaneConnection& other)
		{
			return turn.fromEdgeId == other.fromEdgeId && turn.fromLaneIndex == other.fromLaneIndex
				&& turn.toEdgeId == other.toEdgeId && (other.id == turn.id || simultaneous(node, turn.id, other.id));
		};
		for (const auto& other : node.laneConnections)
		{
			if (other.id == turn.id || !sharesEntry(other)) { continue; }
			const auto arc = limitFor(node, other);
			if (!arc) { return none; }
			*limit = Min(*limit, *arc);
		}
		for (const auto& a : node.laneConnections)
		{
			if (!sharesEntry(a)) { continue; }
			for (const auto& b : node.laneConnections)
			{
				if (a.id < b.id && sharesEntry(b)) { *limit = beforeSplit(a.path, b.path, *limit); }
			}
		}
		const auto& curve = turn.path;
		const double reach = (node.position - curve.p0).xz().dot(curve.tangentAt(0).xz().normalized());
		if (!enoughRoom(reach, *limit)) { return none; }
		return Wait{ turn.id, *limit };
	}
}
