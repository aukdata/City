#pragma once
#include "../traffic/TrafficLight.hpp"
#include "../world/World.hpp"

namespace JunctionCrossings
{
	/// @brief 対岸の歩道へ正面を向けた歩行者用二灯。上が停止、下が歩行・青点滅。
	inline void drawLights(const TrafficLight& light, GameTime now, const World& world, double distanceSq)
	{
		constexpr double kRange = 140., kDetailRange = 55., kFlashPeriod = .5;
		if (!light.crossings().separated() || distanceSq > Square(kRange)) { return; }
		const bool flashing = light.stage() == TrafficLight::Stage::Flashing;
		const bool green = light.canStartWalking() || flashing;
		const bool lit = !flashing || std::fmod(light.phaseElapsed(now), kFlashPeriod) < kFlashPeriod * .5;
		const auto draw = [&](Vec3 from, Vec3 to)
		{
			constexpr double kPostHeight = 2.65, kPostRadius = .047, kSideOffset = .90;
			const Vec3 right = tangentToRight(to - from), up{ 0, 1, 0 };
			const Vec3 front{ -right.z, 0, right.x };
			Vec3 base = from + right * kSideOffset;
			base.y = Clamp(static_cast<double>(world.sampleHeight(static_cast<float>(base.x), static_cast<float>(base.z))), from.y - .18, from.y);
			const Vec3 center = base + up * kPostHeight;
			Cylinder{ base, center, kPostRadius }.draw(ColorF{ .32 });
			OrientedBox{ center, Vec3{ .38, .76, .18 }, Quaternion::RotateY(Math::Atan2(front.x, front.z)) }.draw(ColorF{ .055 });
			if (!lit) { return; }
			const Vec3 face = center + front * .10 + up * (green ? -.18 : .18);
			const ColorF color = green ? ColorF{ .05, 1., .56 } : ColorF{ 1., .035, .01 };
			if (distanceSq > Square(kDetailRange))
			{
				Sphere{ face, .105 }.draw(color);
				return;
			}
			Sphere{ face + up * .115, .034 }.draw(color);
			Cylinder{ face + up * .065, face - up * .03, .032 }.draw(color);
			for (const double side : { -1., 1. })
			{
				const Vec3 across = right * side;
				Cylinder{ face + up * .05, face + across * (green ? .102 : .05) - up * .017, .014 }.draw(color);
				Cylinder{ face - up * .022, face + across * (green ? .08 : .019) - up * .135, .019 }.draw(color);
			}
		};
		const auto& plan = light.crossings();
		for (const auto& arm : plan.arms)
		{
			draw(arm.left, arm.right);
			draw(arm.right, arm.left);
		}
		for (const auto& line : plan.diagonals)
		{
			const auto a = plan.corners[line.from].point(), b = plan.corners[line.to].point();
			draw(a, b);
			draw(b, a);
		}
	}
}
