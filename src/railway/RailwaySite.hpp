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
	/// @brief 共通網の実軌道に対応するホーム断面。outward は軌道からホーム外柵への単位ベクトル。
	struct PlatformPoint
	{
		int edgeId, lane;
		Vec3 track, inner, outward;
		[[nodiscard]] Vec3 point(double offset, double lift = 0) const { return inner + outward * offset + Vec3{0,lift,0}; }
	};

	/// @brief 駅の前後を通して一面。駅座標の奥行き順に並べ、断面編集後は車線から再構成する。
	struct Platform
	{
		double side, width; ///< 駅座標で左 -1 / 右 +1、乗降面幅 [m]。
		Array<PlatformPoint> sections;
		/// @brief 隣接する2断面間の乗降軌道。継ぎ目で断面を共用しても両側の区間を取り違えない。
		struct Segment { int edgeId, lane; double distance; }; ///< 駅端から区間中央までの弧長 [m]。
		Array<Segment> segments;
		[[nodiscard]] Vec3 at(const Frame& frame, double z, double offset, double lift = 0) const;
	};

	/// @brief 駅端での軌道参照。島式や番線割当を実装する場合も RoadEdge に戻って編集する。
	struct StationTrack
	{
		int edgeId, lane;
		double center, width; ///< 駅座標での横位置と車線の実幅 [m]。
	};

	/// @brief 改札階と各ホームの昇降口。高さは線路基準、横・奥行きは駅座標 [m]。
	struct TerminalHall
	{
		bool below = false;
		double left, right, start, end, floor; ///< floor は橋上階のみ。高架下は Arcades の実地盤を使う。
		double gateZ, liftZ;
		Array<double> liftX; ///< ホーム順に対応する昇降口の中心。
		[[nodiscard]] double streetLiftX(double side = -1.) const { return side<0 ? left+1.22 : right-1.22; }
		[[nodiscard]] bool oppositeExit() const { return below || liftX.size()>1; }
		[[nodiscard]] bool nearLift(double z) const { return Abs(z-liftZ)<3. || (!below && Abs(z-gateZ)<3.); }
		[[nodiscard]] double crossingZ() const { return below ? gateZ : liftZ-1.65; }
	};
	struct StationLayout
	{
		Frame frame;
		Array<StationTrack> tracks;
		Array<Platform> platforms;
		double bedLeft = 0, bedRight = 0;
		Optional<TerminalHall> hall;
		/// @brief 普通駅舎も幅広の路盤・軌道から外へ逃がす。
		[[nodiscard]] Frame localBuilding() const;
	};
	inline constexpr double kPlatformHeight = 1.05;
	inline constexpr double kBoardingOffset = 1.70;
	inline constexpr double kPlatformClearance = 1.85;
	inline constexpr double kLocalWidth = 4.30;
	/// @brief 配線・ホーム端・駅舎の正本。列車用の運行車線選択に依存しない。
	[[nodiscard]] bool fitIslandApproaches(TrainNetwork& network, const World& world, int station);
	[[nodiscard]] bool islandStation(const TrainNetwork& network, const TrackNode& node);
	/// @brief 出発側の辺を基準に進入・退出両方を同じ停車線に揃える。
	[[nodiscard]] int stopDirection(const TrackNode& node, const TrackEdge& edge, bool forward);
	[[nodiscard]] bool innerLane(const TrackEdge& edge, int index);
	[[nodiscard]] Optional<StationLayout> stationLayout(const TrainNetwork& network, int station);
	/// @brief 駅前広場に面する地表の出入口。
	[[nodiscard]] Vec3 stationEntrance(const World& world, const StationLayout& layout, const TrackNode& node);

	/// @brief 高架下の連続する一棟。改札と店の位置、地盤から決めた床の高さを歩行経路と描画で共有する。
	struct Arcade
	{
		Vec2 span;
		double low,high;
		int bays,first;
		double pitch() const { return (span.y-span.x)/bays; }
		double center(int index) const { return span.x+pitch()*(index+.5); }
		bool gate(int index,double side) const { return first+index==0 && side<0; }
		uint32 tenant(int station,int index,double side) const;
		static bool tableService(uint32 tenant) { return tenant==2 || tenant==7 || tenant==11; }
		static bool retail(uint32 tenant) { return tenant==10 || tenant>=15; }
	};
	[[nodiscard]] Array<Arcade> arcades(const World& world,const Frame& frame,const StationConcourse& site);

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
	/// @brief 歩行者広場の待合は駅舎の向かいで、街路からの進入方向を避けた端へ寄せる。
	[[nodiscard]] inline Vec2 waitingBench(const Frame& surface,const StationForecourt& site)
	{
		const bool far=(site.streetAccess-site.origin).dot(surface.along)<site.size.y*.5;
		return {4.-site.size.x+2.15,far ? site.size.y-3.8 : 3.8};
	}
	/// @brief 駅前の植え込みと腰掛け。歩行グラフと模型で同じ位置を参照する。
	inline constexpr double kBenchOffset = 1.95;
	inline constexpr double kFirstTree = 11.;
	inline constexpr double kTreeSpacing = 8.5;
	inline constexpr double kCycleSetback = 9.;
	[[nodiscard]] inline Array<double> treeRows(const StationForecourt& site)
	{
		const double width = site.size.x - kTransitCircleWidth;
		const double left = 4. - width;
		if (width > 38.) { return {left + 13., -5.}; }
		return {(left + 9.) * .5};
	}
	/// @brief 白線と実車が共有するロータリーの座標。駅側の縁石をバスの左扉に合わせる。
	struct TransitCircle
	{
		RectF pavement;
		double radius, gateZ, busSpan;
		int stops;
		Vec2 street;
		[[nodiscard]] double bayZ(int index) const
		{
			return pavement.center().y+busSpan*((index+.5)/stops-.5);
		}
	};

	inline TransitCircle transitCircle(const Frame& station,const StationForecourt& site)
	{
		const RectF pavement{4.-site.size.x+2.4,2.4,kTransitCircleWidth-2.4,site.size.y-4.8};
		const Vec3 delta=site.streetAccess-site.origin;
		const Vec2 street{delta.dot(station.right),delta.dot(station.along)};
		const double radius=Min(9.8,pavement.h*.30),inset=radius+kTransitApproachWidth*.5;
		const double gate=street.x<pavement.x ? Clamp(street.y,pavement.y+inset,pavement.y+pavement.h-inset) : pavement.center().y;
		const double span=pavement.h-2*radius+2.;
		return {pavement,radius,gate,span,Max(1,static_cast<int>(span/11.5)),street};
	}

	/// @brief 回転広場への進入路。敷地の確保幅は片側4.5m、駅寄りの1.35mを歩道に使う。
	struct TransitWalk
	{
		static constexpr double outer=kTransitApproachWidth*.5+1.;
		static constexpr double inner=outer-1.35;
		Vec2 curb, landing; ///< 街路端から外周歩道に合流するまでの歩道中心。
		double side;        ///< 進入路を街路へ向いて見た左右。
		bool west, far;     ///< 外周の長辺から入るか、短辺なら改札の反対側か。
	};

	/// @brief 車道の向きに直交する方向に歩道を取り、広場外周の歩道との交点を求める。
	[[nodiscard]] inline TransitWalk transitWalk(const TransitCircle& circle)
	{
		const Vec2 start{circle.pavement.center().x,circle.gateZ};
		const Vec2 delta=circle.street-start;
		const Vec2 direction=delta/Max(.001,delta.length());
		const double depth=circle.pavement.h+4.8;
		const bool west=circle.street.x<circle.pavement.x &&
			Abs(delta.x)*circle.pavement.h>=Abs(delta.y)*circle.pavement.w;
		const bool far=!west && delta.y>0;
		const double side=far ? 1. : -1.;
		const Vec2 curb=circle.street+Vec2{direction.y,-direction.x}*(side*(TransitWalk::inner+TransitWalk::outer)*.5);
		const double end=far ? depth-1.2 : 1.2;
		const double run=west ? (circle.pavement.x-1.2-curb.x)/Min(-.001,direction.x)
			: (end-curb.y)/(far ? Max(.001,direction.y) : Min(-.001,direction.y));
		Vec2 landing=curb+direction*Clamp(run,-delta.length(),0.);
		if (west) { landing.x=circle.pavement.x-1.2; }
		else { landing.y=end; }
		return {curb,landing,side,west,far};
	}

	/// @brief 駅前広場の舗装・保護範囲。入口の位置はサイズ変更で動かさない。
	ParcelGeometry::Quad forecourtFootprint(const Frame& station,const StationForecourt& forecourt);
	/// @brief 地上・高架線路と施設の除草範囲。深いトンネル上の森林は残す。
	Array<ParcelGeometry::Quad> landscapeFootprints(const TrainNetwork& network,const World& world);
}
