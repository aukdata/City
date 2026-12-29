#pragma once
#include "TrainNetwork.hpp"
#include "../gen/ParcelGeometry.hpp"

/// @brief 駅・車庫の敷地と線路方向。描画と建物配置で同じ寸法を使う。
class World;
namespace RailwaySite
{
	inline constexpr double kPlatformLength = 90;
	inline constexpr double kStationMinimumRadius = 500;
	inline constexpr double kDepotApproachMinimumRadius = 150;
	inline constexpr double kSidingMinimumRadius = 300;
	/// @brief ホーム長の全区間を検査し、短い区間間の折れも見落とさない。
	double stationMinimumRadius(const TrainNetwork& network,int station);
	struct Frame
	{
		Vec3 origin, along, right;
		Vec3 point(double x, double y, double z) const { return origin + right*x + Vec3{0,y,0} + along*z; }
	};
	/// @brief 駅の周囲に実際に立つ橋脚。駅座標の x,z と基礎の半幅 y [m] を返す。
	Array<Vec3> stationPiers(const TrainNetwork& network,const Frame& frame);
	Array<Array<Vec3>> stationPaths(const TrainNetwork& network, int station);
	Optional<Frame> stationFrame(const TrainNetwork& network, int station);
	Optional<Frame> depotFrame(const TrainNetwork& network, const RailDepot& depot);
	ParcelGeometry::Quad rectangle(const Frame& frame, double left, double right, double start, double end);
	Array<ParcelGeometry::Quad> footprints(const TrainNetwork& network);
	/// @brief ホームが改札階の収まる高さにある駅で、線路の下に駅ビルを置く範囲を決める。
	/// @return 駅ビルを置いた駅の数
	int prepareConcourses(TrainNetwork& network,const World& world,const RoadNetwork& roads);
	/// @brief 主要駅の駅前広場になる場所から、通り抜けに要らない細い街路を先に取り除く。
	/// @return 広場の場所を空けた駅の数
	int reserveForecourts(const TrainNetwork& network,const World& world,RoadNetwork& roads);
	/// @brief 建物配置前に、駅舎の階段下へ接道する地表の広場を確保する。
	void prepareForecourts(TrainNetwork& network,const World& world,const RoadNetwork& roads);
	/// @brief 駅前広場と周りの街路のあいだに半端な空き地が残らないよう、街路の歩道際まで広場を広げる。
	void extendForecourts(TrainNetwork& network,const World& world,const RoadNetwork& roads);
	/// @brief バス・タクシーの回転広場の幅と、街路から入る車道の幅 [m]。
	inline constexpr double kTransitCircleWidth = 27;
	inline constexpr double kTransitApproachWidth = 7;
	/// @brief 車の回転広場と歩行者の広場を並べて置ける駅前広場か。
	inline bool hasTransitCircle(const StationForecourt& site) { return site.size.x >= 44 && site.size.y >= 36; }
	/// @brief 駅前広場の舗装・保護範囲。入口の位置はサイズ変更で動かさない。
	ParcelGeometry::Quad forecourtFootprint(const Frame& station,const StationForecourt& forecourt);
	/// @brief 地上・高架線路と施設の除草範囲。深いトンネル上の森林は残す。
	Array<ParcelGeometry::Quad> landscapeFootprints(const TrainNetwork& network,const World& world);
}
