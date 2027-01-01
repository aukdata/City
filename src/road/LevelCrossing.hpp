#pragma once
#include <Siv3D.hpp>

/// @brief 道路と単線は別の閉塞を保ち、交点だけを共有する。距離は各辺のA端基準。
struct LevelCrossing
{
	int road, rail;
	float roadArc, railArc;
	Vec3 center, along;
	double halfWidth;
	double warning = 0;
	bool occupied = false;
	bool requested = false;

	[[nodiscard]] bool closed() const { return requested || warning>0; }
	[[nodiscard]] double arm() const { return Clamp((warning-1.)/3.,0.,1.); }

	/// @brief 遮断開始時に停止位置を越えた車は退出を優先する。
	[[nodiscard]] Optional<float> stop(int edge, float arc, bool forward, float half) const
	{
		if (!closed() || edge!=road) { return none; }
		const float distance = (roadArc-arc)*(forward ? 1.f : -1.f)-half-5.5f;
		if (distance<-.02f) { return none; }
		return Max(0.f,distance);
	}

	/// @brief 遠景の歩行者が一更新で渡り切る場合も、遮断桿の手前までに制限する。
	[[nodiscard]] float walk(Vec3 a, Vec3 b, float travel) const
	{
		if (!closed() || Abs(a.y-center.y)>2.) { return travel; }
		const double start=(a-center).dot(along), end=(b-center).dot(along);
		if (Abs(start)<4.99 || start*(end-start)>=0 || Abs(end-start)<.0001) { return travel; }
		const double t=Max(0.,Abs(start)-5.)/Abs(end-start);
		if (t>1 || a.lerp(b,t).xz().distanceFromSq(center.xz())>Square(halfWidth+1)+25.) { return travel; }
		return static_cast<float>(travel*t);
	}
};
