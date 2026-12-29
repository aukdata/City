#pragma once
#include "BusRoute.hpp"
#include "VehicleManager.hpp"

class TrainNetwork;

/// @brief バス停・路線の所有とヘッドウェイ運行を管理する
class BusSystem
{
public:
	/// @brief 最寄り道路へ吸着したバス停を追加する。失敗時は -1
	int addStop(Vec3 position, String name, const RoadNetwork& network,
		float maximumSnapDistance = 40.0f);

	/// @brief 2停留所以上の路線を作成する。失敗時は -1
	int addRoute(const Array<int>& stopIds, float headwaySec = 120.0f);

	/// @brief 発車間隔に従ってバスを生成する
	void update(GameTime gameNow, const SimGraph& simGraph, VehicleManager& vehicles);

	/// @brief 公道と接続し、往復経路を確保できる駅だけに路線を開く。
	void prepareStations(const TrainNetwork& rail,const World& world,const RoadNetwork& roads,
		const SimGraph& graph,VehicleManager& vehicles);
	/// @brief 駅への到着・乗り場での停車と発車を進める。
	void updateStations(double dt,GameTime now,double hour,const TrainNetwork& rail,const RoadNetwork& roads,
		const SimGraph& graph,VehicleManager& vehicles);
	/// @brief ロータリー上の車両を公道と同じ描画用配列へ追加する。
	void appendStationBuses(Array<Vehicle>& visible) const;

	const Array<BusStop>& stops() const { return m_stops; }
	const Array<BusRoute>& routes() const { return m_routes; }
	int activeRouteCount() const { return static_cast<int>(m_routes.size()+m_shuttles.size()); }

	/// @brief 住宅地の停留所と駅前広場を往復する1台。公道上は VehicleManager が保有する。
	struct Shuttle
	{
		int station=-1,id=-1;
		VehicleManager::StationTrip trip;
		Array<Vec3> path;
		Array<double> distances;
		double arc=0,bay=0,wait=0,hold=0;
		bool merging=false;
		bool onRoad=false, suspended=false;
	};
	/// @brief 乗降判定で運行中の便と停車中の車両を直接参照する。
	[[nodiscard]] const Array<Shuttle>& shuttles() const { return m_shuttles; }

private:
	Array<Shuttle> m_shuttles;
	Array<BusStop> m_stops;
	Array<BusRoute> m_routes;
	int m_nextStopId = 0;
	int m_nextRouteId = 0;

	const BusStop* getStop(int id) const;
};

