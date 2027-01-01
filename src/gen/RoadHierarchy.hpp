#pragma once
#include "MapGenerator.hpp"

/// @brief 道の格（幹線・県道・生活道路）に合わせて、断面とつながり方を道路網全体で整える。
namespace RoadHierarchy
{
	/// @brief 用地・桁下・曲折経路を確保できる大交差点の直進を立体化する。
	void separateArterials(uint64 seed, RoadNetwork& roads, const World& world);

	/// @brief 地理院の道路データ（松本・金沢・長崎の各20km四方）と区画線の設置基準から決めた値。
	/// @details 起伏は400m四方の高低差。県道のうち車道5.5m未満は、起伏100m以上の山地で約4割、30m未満の平地で約7%。
	/// 中央線は車道5.5m以上の区間が対象なので、それより狭い道には引かない。
	struct RuralReport
	{
		double nationalKm = 0;       ///< 町の外の国道
		double prefecturalKm = 0;    ///< 町の外の県道・地域の幹線
		double narrowKm = 0;         ///< そのうち中央線のない区間
		double municipalKm = 0;      ///< 町の外の市町村道
		double municipalNarrowKm = 0; ///< そのうち幅4mの山道
	};
	/// @brief 町の外の道を、国道・県道・市町村道の別と周りの起伏で決めた断面にそろえる。
	RuralReport applyRuralStandards(const Array<MapGenerator::Settlement>& settlements, const World& world, RoadNetwork& roads);

	struct ContinuityReport
	{
		int danglingWide = 0;     ///< 直す前の、4車線が細い道だけにつながる端の数
		int danglingCollector = 0; ///< 直す前の、中央線のある道が中央線のない道だけにつながる端の数
		int promoted = 0, demoted = 0;
		int remaining = 0;        ///< 直した後に残る端の数
		HashSet<int> changed;     ///< 断面を変えた道
	};
	/// @brief 太い道が細い道の途中や行き止まりで急に終わらないようにする。
	/// @details 先の生活道路を通って別の幹線へ届くならそこまで広げ、届かなければ直前の幹線との交差点まで一段細くする。
	/// @param widen false なら、線路や盛土が決まった後でも安全な「細くする」だけを行う
	ContinuityReport connect(const Array<MapGenerator::Settlement>& settlements, RoadNetwork& roads, bool widen);

	/// @brief 新規生成の車線確定後、無信号交差点の従道路に一時停止を設定する。
	void setSideStreetStops(RoadNetwork& roads);

	/// @brief 幅の格。3 = 片側2車線以上、2 = 中央線のある道、1 = それ以外の車道、0 = 対象外（高速道路・農道・歩道）。
	int rank(const RoadEdge& edge);
}
