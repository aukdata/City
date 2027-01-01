#pragma once
#include "Vehicle.hpp"
class World;
class PedestrianManager;
#include "TrafficLight.hpp"
#include "LaneVehicleIndex.hpp"
#include "BuildingAccess.hpp"
#include "OutsideConnections.hpp"
#include "TrafficCommon.hpp"
#include "../sim/SimMessages.hpp"
#include "../sim/SimGraph.hpp"
#include "../road/RoadNetwork.hpp"
#include "../debug/PerfStats.hpp"
#include "../gameplay/CitySimulation.hpp"

/// @brief メインスレッド側の車両管理クラス
/// @details 車両の所有・IDM 更新・Active/Dormant 管理・経路リクエスト生成を行う。
///   SimThread とはメッセージキュー経由で通信し、shared_mutex は不要。
class VehicleManager
{
public:
	/// @brief SimGraph から信号機を構築する
	void init(const SimGraph& simGraph, const RoadNetwork& network, const World* world = nullptr);
	const BuildingAccessIndex& buildingAccess() const { return m_buildingAccess; }

	/// @brief 市内の通常交通と市外行きの車に共通の車室管理を接続する。
	void useParking(PedestrianManager& parking) { m_origins=&parking; }
	bool reserveExit(const Vehicle& car,const SimGraph& graph,float gateArc);
	/// @brief 車線から車室へ旋回中の車体を、後続車の追従判定に残す。
	void holdBayEntry(int id,VehicleType type,const BuildingAccessPoint& gate);
	void releaseExit(int id) { m_lotExits.erase(id); }
	bool joinFromLot(Vehicle& car,const SimGraph& graph);
	/// @brief ネットワーク変更通知
	void onNetworkChanged(const SimGraph& simGraph, const RoadNetwork& network,
	                      const NetworkChangeContext& context);

	/// @brief 毎フレーム更新
	void update(double dt, GameTime gameNow,
	            const SimGraph& simGraph,
	            const RoadNetwork& network,
	            const HashSet<int>& visibleEdges);

	/// @brief Sim からの RouteResponse を適用する
	void applyRouteResponse(const RouteResponse& resp);

	/// @brief ランダムなエッジに車両をスポーンする
	void spawnRandom(const SimGraph& simGraph, VehicleType type = VehicleType::PassengerCar);

	/// @brief 指定エッジに車両をスポーンする（デバッグ用）
	/// @param goalEdgeId 目的地エッジ (-1 でランダム)
	void spawnOnEdge(int edgeId, const SimGraph& simGraph,
	                 VehicleType type = VehicleType::PassengerCar, int goalEdgeId = -1);

	/// @brief 自動車専用道だけの節点（継ぎ目・分合流）を通る接続の巡航速度 [m/s]。交差点は none。
	static Optional<float> jointCruiseSpeed(VehicleType type, const RoadNode& node, const LaneConnection& connection,
		const SimGraph& simGraph, const RoadNetwork& network, float multiplier);

	/// @brief 車両のゴールを変更して経路を再探索する
	void setGoalAndReroute(int vehicleId, int goalEdgeId, const SimGraph& simGraph);

	/// @brief 送信待ちの SimRequest を全て取り出す
	Array<SimRequest> collectRequests();

	struct PopulationStats
	{
		int spawned = 0, completed = 0, recycled = 0, routeFailures = 0;
		int localVehicles = 0, localTarget = 0;
	};
	const PopulationStats& populationStats() const { return m_populationStats; }
	/// @brief 現在の外部接続（地図端で途切れる道路）。交通の補充時に更新する。
	const Array<OutsideConnections::Connection>& outsideConnections() const { return m_outsideConnections; }
	/// @brief 地図外から来た車・地図外へ向かう車の台数。
	struct OutsideTraffic { int inbound = 0, outbound = 0, targetInbound = 0, targetOutbound = 0; };
	const OutsideTraffic& outsideTraffic() const { return m_outsideTraffic; }
	struct PassengerArrival { int passengerId; int64 parkingKey; Vec3 position; bool arrived; };
	/// @brief 駐車場の出入口から、指定した駐車場へ向かう実車を生成する。満車線では乗車を待つ。
	Optional<int> boardPassenger(int passengerId, const BuildingAccessPoint& from, const BuildingAccessPoint& to,
		const SimGraph& graph, const RoadNetwork& roads, int parkedId=-1, VehicleType type=VehicleType::PassengerCar,
		const Array<RouteWaypoint>& reservedRoute={});
	/// @brief ゲーム開始時に既に施設を利用中の車にも、出庫後まで固有の車両番号を割り当てる。
	int allocateParkedId() { return m_nextId++; }
	Array<PassengerArrival> drainPassengerArrivals();

	/// @brief 共用車路で入出庫中の車がいるときは、後続車を車道側で待たせる。
	void clearBusyParking() { m_busyParking.clear(); }
	void blockParking(int64 space) { m_busyParking.insert(space); }
	/// @brief 見ている街の通常交通を維持する。建物の前で発着する。
	void setTrafficFocus(Vec3 point)
	{
		const Vec2 next{point.x, point.z};
		if (!m_trafficFocus || m_trafficFocus->distanceFrom(next) > 100) { m_spawnRefresh = 0; }
		m_trafficFocus = next;
	}

	/// @brief 自由運転車を交通の障害物として公開する。降車時は none。
	void setDrivenVehicle(Optional<Vehicle> vehicle,const World* world=nullptr) { m_drivenVehicle=std::move(vehicle);m_drivingWorld=world; }
	const Array<Vehicle>& vehicles() const { return m_vehicles; }
	void setPassengerDemand(int count) { m_waitingPassengerCount=Max(0,count); }
	/// @brief 横断中の歩行者がいる交差点と横断先の道路。区間指定がなければ交差点全体を保護する。
	void setPedestrianCrossings(HashSet<int> nodes, HashSet<uint64> sections = {})
	{
		m_pedestrianCrossings=std::move(nodes);
		m_crossingSections=std::move(sections);
	}
	/// @brief 同じ道路の両端にある横断歩道を区別する。
	static uint64 crossingKey(int node,int edge)
	{
		return (static_cast<uint64>(node)<<32) | static_cast<uint32>(edge);
	}
	int vehicleCount() const { return static_cast<int>(m_vehicles.size()); }

	/// @brief 人口・用途から算出済みの交通需要を反映する
	void setTrafficDemand(const TrafficDemand& demand) { m_trafficDemand = demand; m_trafficDemandConfigured = true; }

	/// @brief イベント等による全車速度係数を設定する
	void setGlobalSpeedMultiplier(double multiplier)
	{
		m_globalSpeedMultiplier = Clamp(multiplier, 0.05, 2.0);
	}

	/// @brief イベントによる速度・交通量補正をまとめて反映する
	void applyTrafficEventEffect(const TrafficEventEffect& effect)
	{
		setGlobalSpeedMultiplier(effect.speedMultiplier);
		m_eventDemandMultiplier = Clamp(effect.demandMultiplier, 0.0, 4.0);
	}

	/// @brief 直近200件の完了トリップ時間 [分]
	const Array<double>& completedTripMinutes() const { return m_completedTripMinutes; }

	/// @brief 駅前広場で待機するバスに公道走行中も変わらない番号を与える。
	/// @brief 広場から出る前に合流先を確保し、後続車にも車体長を知らせる。
	bool reserveBusMerge(int id,const BuildingAccessPoint& exit,const SimGraph& graph);
	void cancelBusMerge(int id) { m_busMerges.erase(id); }
	/// @brief 車庫とロータリーの車両にも公道と同じ一意なIDを割り振る。
	int reserveVehicleId() { return m_nextId++; }
	/// @brief 空いている車線にだけ合流し、市内の停留所で待ってから駅に戻る。
	struct StationTrip
	{
		BuildingAccessPoint exit{},stop{},entry{};
		Array<RouteWaypoint> outward,inward;
		bool atStop=false;
	};
	/// @brief 同じ車両が公道上の指定停留所で扉を開いている間だけ乗降できる。
	[[nodiscard]] bool atBusStop(int id) const
	{
		const auto it=m_busReturns.find(id);
		return it!=m_busReturns.end() && it->second.atStop;
	}
	/// @brief 住宅地までの停車位置と接続車線の確定した路線で運行を開始する。
	bool dispatchStationBus(int id,int line,const StationTrip& trip,const SimGraph& graph,const RoadNetwork& roads);
	struct BusArrival { int id; bool arrived; };
	Array<BusArrival> drainBusArrivals();
	/// @brief 停留所エッジ列を循環するバスを生成し、生成IDを返す
	int spawnBus(const Array<int>& stopEdgeIds, int routeId, const SimGraph& simGraph);

	const SimTickStats& lastStats() const { return m_stats; }

	/// @brief 信号機の再構築を要求する（TrafficControl 変更時に呼ぶ）
	void markLightsDirty() { m_lightsDirty = true; }

	/// @brief 信号機マップを返す（描画用）
	const HashTable<int, TrafficLight>& trafficLights() const { return m_trafficLights; }

	/// @brief 指定ノードの信号機を返す（なければ nullptr）
	const TrafficLight* getTrafficLight(int nodeId) const;

private:
	Array<Vehicle> m_vehicles;
	PedestrianManager* m_origins=nullptr;
	HashTable<int,std::array<Vehicle,2>> m_lotExits; ///< 門の前から合流完了点までの車線を予約。
	bool dispatch(VehicleType type,const SimGraph& graph,bool local,const OutsideConnections::Connection* exit=nullptr);
	Array<PassengerArrival> m_passengerArrivals;
	HashSet<int64> m_busyParking;
	HashTable<int,StationTrip> m_busReturns;
	HashTable<int,BuildingAccessPoint> m_busMerges;
	Array<BusArrival> m_busArrivals;
	HashSet<int> m_pedestrianCrossings;
	HashSet<uint64> m_crossingSections;
	bool crossesPedestrians(const Vehicle& vehicle,int node,const SimGraph& graph) const;
	/// @brief 全車停止中、停止線内に車体が出現する発車・合流を保留する。
	bool blocksDeparture(const SimGraph::Edge& edge, int lane, float arc, VehicleType type) const;
	int m_waitingPassengerCount=0;
	Optional<Vehicle> m_drivenVehicle;
	const World* m_drivingWorld=nullptr;
	void avoidDrivenVehicle(Vehicle& vehicle,double dt,const RoadNetwork& roads) const;
	Optional<Vec2> m_trafficFocus;
	Array<int> m_localSpawnEdges, m_globalSpawnEdges;
	double m_spawnRefresh = 0, m_spawnCredit = 0;
	const World* m_world = nullptr;
	BuildingAccessIndex m_buildingAccess;
	LaneVehicleIndex m_laneTraffic;
	HashTable<int, size_t> m_vehicleIndices;
	HashSet<int> m_localSpawnSet;
	/// @brief 車線ごとの停止列。旅行時間を平滑化し赤信号のたびに経路が反転するのを防ぐ。
	struct LaneQueue { float meters=0, delay=0; int count=0; };
	HashTable<uint64,LaneQueue> m_queues;
	double m_queueTimer=0;
	void reportQueues(double dt,const RoadNetwork& network);
	bool assignBuildingGoal(Vehicle& vehicle, const SimGraph& graph);
	int m_localTrafficTarget = 0;
	PopulationStats m_populationStats;
	OutsideTraffic m_outsideTraffic;
	bool tryAutomaticSpawn(int edgeId, const SimGraph& graph, VehicleType type, const RoadNetwork* network);
	/// @brief 高速道路本線に、本線と連絡路だけをたどる通過交通を出す。
	void replenishTraffic(double dt, const SimGraph& graph, const RoadNetwork& network, const HashSet<int>& visibleEdges);
	/// @brief 外部接続（地図端の道路）から、需要に応じて流入・流出する車を補充する。
	void replenishOutsideTraffic(double dt, const SimGraph& graph);
	/// @brief 地図端の流入車線に車を出し、街の建物を目的地にする。
	bool trySpawnInbound(const OutsideConnections::Connection& connection, const SimGraph& graph, VehicleType type);
	/// @brief 街の建物から、地図端の流出車線を目的地にする車を出す。
	bool trySpawnOutbound(const OutsideConnections::Connection& connection, const SimGraph& graph, VehicleType type);
	Array<OutsideConnections::Connection> m_outsideConnections;
	double m_outsideCredit = 0;
	int m_outsideFailureLogs = 0; ///< 外部交通の発生失敗を記録した回数（診断用）
	size_t m_loggedOutsideConnections = SIZE_MAX; ///< 診断ログを出した時の外部接続数
	int            m_nextId = 0;
	int            m_targetVehicleCount = 20;  ///< 自動スポーンの目標台数
	TrafficDemand  m_trafficDemand;
	bool           m_trafficDemandConfigured = false;
	double         m_globalSpeedMultiplier = 1.0;
	double         m_eventDemandMultiplier = 1.0;
	GameTime       m_lastGameNow = 0.0;
	Array<double>  m_completedTripMinutes;

	// 信号機（Main 所有）
	HashTable<int, TrafficLight> m_trafficLights;
	bool m_lightsDirty = true;
	void buildTrafficLights(const SimGraph& simGraph, const RoadNetwork* network = nullptr);
	void rebuildTrafficLightForNode(int nodeId, const SimGraph& simGraph, const RoadNetwork& network);
	void updateTrafficLights(GameTime gameNow, const SimGraph& graph);

	// 送信待ちリクエスト
	Array<SimRequest> m_pendingRequests;

	// パフォーマンス計測
	SimTickStats m_stats;

	// --- 車両更新 ---
	void updateActiveVehicle(Vehicle& v, double dt, const SimGraph& simGraph, const RoadNetwork& network);
	void advanceOnSegment(Vehicle& v, double dt, const SimGraph& simGraph, const RoadNetwork& network);
	void advanceOnConnection(Vehicle& v, double dt, const SimGraph& simGraph, const RoadNetwork& network);
	void advanceOnLane(Vehicle& v, double dt, const SimGraph& simGraph, const RoadNetwork& network);
	bool transitToNextWaypoint(Vehicle& v, const SimGraph& simGraph, const RoadNetwork& network);
	bool fallbackRandomTransit(Vehicle& v, const SimGraph& simGraph, const RoadNetwork& network);

	// --- 交通規制 ---
	/// 同じ接続で車長・停止余裕が変わらない間は、車体の通過範囲を再計算しない。
	struct TurnStop { float length, margin, arc; };
	HashTable<uint64, TurnStop> m_turnStops;
	Optional<float> waitingCenter(const RoadNode& node, const LaneConnection& turn, const SimGraph& graph, const Vehicle& car);
	void refreshTurnHolds(const SimGraph& graph, const RoadNetwork& roads);
	bool pedestriansAtExit(int node, int edge) const;
	bool oncomingStraight(const RoadNode& node, const LaneConnection& turn, const Vehicle& car,
		const SimGraph& graph, const RoadNetwork& roads) const;
	bool canEnter(const RoadNode& node, const LaneConnection& turn, const Vehicle& car,
		const SimGraph& graph, const RoadNetwork& roads, float& waitArc);
	TrafficControl getEdgeControl(int nodeId, int edgeId, const SimGraph& simGraph) const;
	bool hasConflictingTraffic(const Vehicle& v, int nodeId, const SimGraph& simGraph, const RoadNetwork& network) const;

	// --- 車線変更 ---
	/// @param routedLane 経路の次の道へ進める車線（なければ -1）
	void tryLaneChange(Vehicle& v, const SimGraph& simGraph, const RoadNetwork& roads, int routedLane);
	Array<int> m_routeTargetLanes; ///< update() の間だけ使う、各車の経路上の次の車線

	// --- 経路リクエスト ---
	void requestRoute(Vehicle& v, const SimGraph& simGraph);
	VehicleType selectDemandVehicleType() const;
	void recordCompletedTrip(const Vehicle& vehicle, GameTime gameNow);
};
