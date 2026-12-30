#pragma once
#include <Siv3D.hpp>

/// @brief 信号・徒歩グラフ・横断標示で共有する歩車分離交差点の配置。空なら通常制御。
namespace JunctionCrossings
{
	/// @brief 交差点の一辺。車道端から停止線までの範囲には、横断後の余白も含む。
	struct Arm
	{
		int edgeId;
		bool atA;
		float mouthArc;
		float stopLine;
		float crossingEnd;
		float halfDepth; ///< 横断歩道の奥行の半分 [m]。
		double angle;
		Vec3 left, right; ///< 道路を節点から外向きに見た横断歩道両端の歩道中心。

		/// @brief 進入側は前端が停止線を越えた車、退出側は後端が横断歩道を抜けていない車を保護する。
		[[nodiscard]] bool occupied(float arc, float length, bool forward) const
		{
			const float outward = atA ? arc - mouthArc : mouthArc - arc;
			return outward - length * .5f < (forward != atA ? stopLine : crossingEnd);
		}
	};

	/// @brief 隣り合う道路の歩道をつなぐ隅切りと、そこに設ける斜め横断の待機点。
	struct Corner
	{
		Array<Vec3> path;
		size_t landing = 0;
		Vec2 rim; ///< 待機点の正面にある車道端。
		Array<double> heights; ///< 斜め横断の乗り口だけに使う歩道天端高。
		[[nodiscard]] Vec3 point() const { return path[landing]; }
	};

	/// @brief 対角線ごとに一つの双方向リンク。中心で別の斜め横断には乗り換えない。
	struct Diagonal
	{
		size_t from, to;
		double width;
	};

	struct Plan
	{
		Array<Arm> arms;
		Array<Corner> corners;
		Array<Diagonal> diagonals;

		[[nodiscard]] bool separated() const { return !arms.isEmpty(); }

		/// @brief 歩道の待機点から対岸まで、最も長い横断に合わせて青時間を定める。
		[[nodiscard]] float greenSeconds() const
		{
			constexpr double kDesignSpeed = 1.0, kStartSeconds = 3.0, kMinimumGreen = 10.0;
			double longest = 0;
			for (const auto& arm : arms) { longest = Max(longest, arm.left.distanceFrom(arm.right)); }
			for (const auto& diagonal : diagonals)
			{
				longest = Max(longest, corners[diagonal.from].point().distanceFrom(corners[diagonal.to].point()));
			}
			return static_cast<float>(Max(kMinimumGreen, Ceil(longest / kDesignSpeed + kStartSeconds)));
		}
	};
}
