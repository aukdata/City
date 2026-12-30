#pragma once
#include "../road/JunctionCrossings.hpp"

namespace JunctionCrossings
{
	/// @brief 横断方向に等間隔の白帯を並べる。二本の交点では後の列を途切れさせて二重塗りを防ぐ。
	template <class AppendBar>
	void stripes(const Plan& plan, AppendBar appendBar)
	{
		constexpr float kStripeWidth = .45f, kPitch = .90f; // 既存の外周横断と共通
		for (size_t i = 0; i < plan.diagonals.size(); ++i)
		{
			const auto& line = plan.diagonals[i];
			const Vec3 a = plan.corners[line.from].point(), b = plan.corners[line.to].point();
			const double length = a.xz().distanceFrom(b.xz());
			if (length <= kStripeWidth) { continue; }
			const Vec3 lateral = tangentToRight(b - a) * (line.width * .5);
			// 歩道の中心でなく車道端から白帯を割り付け、角に三角形の断片を残さない。
			const Vec2 axis = (b - a).xz().normalized();
			const double start = Max(0., (plan.corners[line.from].rim - a.xz()).dot(axis)) + .16;
			const double end = length - Max(0., (b.xz() - plan.corners[line.to].rim).dot(axis)) - .16;
			const int count = 1 + static_cast<int>(Floor((end - start - kStripeWidth) / kPitch));
			for (int k = 0; k < count; ++k)
			{
				const double t = ((start + end) * .5 + (k - (count - 1) * .5) * kPitch) / length;
				const Vec3 center = a.lerp(b, t);
				if (i > 0)
				{
					const auto& first = plan.diagonals.front();
					const Vec3 origin = plan.corners[first.from].point();
					const Vec3 normal = tangentToRight(plan.corners[first.to].point() - origin);
					const double reach = first.width * .5 + Abs(normal.dot(lateral)) + kStripeWidth * .5;
					if (Abs(normal.dot(center - origin)) < reach) { continue; }
				}
				appendBar(center - lateral, center + lateral, kStripeWidth * .5f);
			}
		}
	}

	/// @brief 既存の路盤に投影して、歩道上や交差点外へのはみ出しを切り落とす。
	template <class AppendBar>
	[[nodiscard]] MeshData diagonalPaint(const RoadNetwork& roads, const RoadNode& node, const World& world, AppendBar appendBar)
	{
		MeshData surface;
		const auto plan = build(roads, node, &surface, &world);
		if (plan.diagonals.isEmpty()) { return {}; }
		MeshData paint;
		stripes(plan, [&](Vec3 a, Vec3 b, float halfWidth)
		{
			appendBar(paint.vertices, paint.indices, a, b, halfWidth);
		});
		return RoadGeometry::projectMarking(paint, surface);
	}
}
