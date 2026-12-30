#pragma once
#include "../road/RoadNetwork.hpp"
#include "../world/World.hpp"
#include "../world/HeightSnapshot.hpp"

/// @brief 山側の擁壁と谷側の防護柵。通行空間を空け、道路と現地盤をつなぐ。
/// @details 高い切土の上は、国道41号の飛騨川沿いのような渓谷の道に多い吹付法面と格子状の法枠で覆う。
namespace MountainRoadGeometry
{
	/// @brief 峠へ抜けられない山間国道の終端。谷側の待避帯と管理用通路の位置を描画と除草で共有する。
	struct Trailhead
	{
		bool atEnd=false;
		int side=0;
		int pathLength=26; ///< 舗装終端から安全に辿れる管理道の長さ。
		double shoulder(float arc,float length,int direction) const
		{
			if (direction!=side) { return 0; }
			return 4.4*Clamp((20.-(atEnd ? length-arc : arc))/9.,0.,1.);
		}
	};
	[[nodiscard]] Optional<Trailhead> trailhead(const RoadNetwork& roads,const World& world,const RoadEdge& edge,const CubicBezier& curve);

	/// @brief 1本の道の左右（0: 左、1: 右）で、防護柵を置く区間。
	/// @details 「防護柵の設置基準」にならう。路側が高く急な所と川に近い所に置き、前後に20m延ばし、近い区間どうしはつなぐ。
	///   判定は隣の道まで続けて行うので、短い道に分かれていても柵は途切れない。
	struct GuardRail
	{
		/// @brief 上道の床版と取付舗装。非同期の法面構築には近傍の短い区間だけを渡す。
		struct Deck { Vec3 a, b; double halfWidth; };
		Array<Deck> decks;
		/// 隣の道と柵をつなぐ端。両側の道が同じ点を使う。
		struct Joint { Vec3 right; std::array<double,2> offset; };
		int count=0;                        ///< 道を等分した区間の数
		std::array<Array<bool>,2> covered;  ///< 区間ごとに柵を置くか
		Optional<Joint> start,end;
		Optional<Joint> wallStart,wallEnd;   ///< 防護柵を別に持つ道路でも擁壁と法枠は継ぎ目までつなぐ。
		Optional<Trailhead> terminal;
	};
	[[nodiscard]] GuardRail planGuardRail(const RoadNetwork& roads,const World& world,const RoadEdge& edge);

	struct Geometry { MeshData wall, moss, rail, posts, reflectors, shotcrete, frame; };
	[[nodiscard]] Geometry build(const RoadEdge& edge,const CubicBezier& curve,const World& world,const GuardRail& rail,float start,float end);
	/// @brief CPU worker overload sharing the same geometry algorithm.
	[[nodiscard]] Geometry build(const RoadEdge& edge,const CubicBezier& curve,const HeightSnapshot& world,const GuardRail& rail,float start,float end);
}
