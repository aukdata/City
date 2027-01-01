#pragma once
#include "PedestrianNetwork.hpp"
#include "../traffic/VehicleManager.hpp"
#include "../railway/TrainManager.hpp"

class BusSystem;

/// @brief 住民の移動手段。見た目のLODを切り替えても乗換の状態は共通。
enum class PedestrianTripMode : uint8
{
	Walk,
	Train,
	Car,
	ParkAndRide,
	Bus,
	DriveAndWalk ///< 街なかの車室に駐車して目的の建物まで歩き、同じ車で戻る。
};
enum class PedestrianState : uint8
{
	Inside,
	Planning,
	Walking,
	WaitingTrain,
	RidingTrain,
	WaitingCar,
	RidingCar,
	Parking,
	LeavingParking,
	WaitingBus,
	RidingBus,
	Resting ///< 駅前での休憩・買い物・食事。
};
struct Pedestrian
{
	int id = -1, node = -1, carrier = -1;
	int64 workplace=-1; ///< 自家用車で通う駅前の店・事業所。閉店や改築時には解除する。
	double nextShift=0; ///< 次に自宅から通勤する時刻。
	int64 residence=-1; ///< 入居時の住宅。立ち寄り先を自宅の車庫として扱わない。
	int64 household=-1; ///< 戸建ては住宅単位、集合住宅は入居世帯ごとに車を所有する。
	int64 garageKey(int64 site) const { return site==residence ? household : site; }
	int64 origin = -1, destination = -1, fromParking = -1, toParking = -1;
	int fromStation = -1, toStation = -1;
	PedestrianState state = PedestrianState::Inside;
	PedestrianTripMode mode = PedestrianTripMode::Walk;
	PedestrianNetwork::Route route;
	size_t step = 0;
	float distance = 0, speed = 1.35f, heading = 0;
	Vec3 position;
	double sampledAt = 0, readyAt = 0, waitingSince = 0;
	bool finalWalk = false;
	int64 space=-1, home=-1; ///< 予約車室と帰宅先。復路の降車まで同じ住民が使う。
	int parkedVehicle=-1;
	VehicleType parkedType=VehicleType::PassengerCar;
	double parkingDistance=0;
	bool returning=false;
	PedestrianStation::Place visit; ///< 予約したベンチ・客席・売り場。復路では解放する。
	int bus=-1, fromStop=0; ///< 往復に用いる便と乗車側。0 は駅、1 は沿線。
};
/// @brief 敷地間の移動、駅・駐車場の乗換、距離別の更新予算を管理する。
class PedestrianManager
{
public:
	void setCarsEnabled(bool enabled) { m_carsEnabled = enabled; }
	struct Stats
	{
		int population = 0, walking = 0, waitingTrain = 0, ridingTrain = 0, waitingCar = 0, ridingCar = 0;
		int waitingBus=0, ridingBus=0, boardedBuses=0, alightedBuses=0;
		int planned = 0, nearUpdates = 0, farUpdates = 0, expansions = 0;
		int completed = 0, boardedTrains = 0, boardedCars = 0, failedRoutes = 0;
		int parked=0, parkingArrivals=0, transfersToRail=0, retrieved=0;
		int stationVisits=0, stationDepartures=0; ///< 鉄道へ乗り継がず駅の共用車室を利用した回数。
		int lotArrivals=0, lotDepartures=0, lotParked=0;
		double updateMs = 0;
	};
	void setRoadParts(const RoadPartRegistry& registry) { m_walk.setRoadParts(registry); }
	void initialize(const World& world, const RoadNetwork& roads, const BuildingAccessIndex& access,
		const TrainNetwork& trains, int population = -1);
	void invalidate() { m_dirty = true; }
	/// @brief 敷地の空き車室・荷さばき枠を検索し、出庫が終わるまで予約する。
	const ParkingSpace* departureBay(VehicleType type,const HashSet<int>* nearby);
	void queueDeparture(Vehicle car,int64 key);
	int departures(bool outside) const { return outside ? m_outboundCount : static_cast<int>(m_departures.size())-m_outboundCount; }
	/// @brief 車道を離れた構内走行中・駐車中の車を道路上の車両と一緒に描画する。
	void appendParkingCars(Array<Vehicle>& visible) const;
	void update(double dt, Vec3 camera, const World& world, const RoadNetwork& roads, const SimGraph& graph,
		VehicleManager& vehicles, TrainNetwork& network, TrainManager& trains, const BusSystem* buses=nullptr);
	/// @brief 明示的な目的地変更。通常生成とテストは同じ乗換計画を使う。
	bool beginTrip(int personId, int64 destination, PedestrianTripMode mode);
	[[nodiscard]] const Array<Pedestrian>& people() const { return m_people; }
	/// @brief 市内の人口・住宅に含めない通過客。
	const Array<Pedestrian>& visitors() const { return m_visitors; }
	[[nodiscard]] const PedestrianNetwork& network() const { return m_walk; }
	/// @brief 乗降用の歩道と同じ座標系で標柱を描く。
	struct BusSign { Vec3 point,back; };
	[[nodiscard]] const Array<BusSign>& busSigns() const { return m_busSigns; }
	[[nodiscard]] const Stats& stats() const { return m_stats; }
	[[nodiscard]] double now() const { return m_now; }

private:
	bool m_carsEnabled = true;
	struct Parking
	{
		int available = 0, reserved = 0;
	};
	/// @brief 駅側と住宅地側の徒歩圏・待機列。同じ車両が両端間を往復する。
	struct BusEnd
	{
		int node=-1;
		Vec3 back{0,0,0};
		Array<size_t> sites;
		Array<int> queue;
	};
	struct BusLine
	{
		std::array<BusEnd,2> stops;
		Array<int> passengers;
		double nextDoor=0;
	};
	HashTable<int,BusLine> m_busLines;
	Array<BusSign> m_busSigns;
	bool m_busDirty=true;
	void indexBuses(const BusSystem& buses,const RoadNetwork& roads);
	void updateBuses(const BusSystem& buses,const RoadNetwork& roads,const VehicleManager& vehicles);
	bool chooseBusTrip(Pedestrian& person);
	void joinBusQueue(Pedestrian& person);
	void arrangeBusQueue(const BusEnd& stop,bool station);
	/// @brief 世帯で共有する1台。外出中は道路か目的地の車室が描画を引き継ぐ。
	enum class GarageState { Parked,Leaving,Away,Returning };
	struct HomeCar
	{
		int id=-1,driver=-1;
		int64 residence=-1; ///< 世帯が属する建物。複数の世帯が同じ玄関を使う。
		int64 lease=-1; ///< 外出中も確保する月極車室。負なら自宅敷地内。
		VehicleType type=VehicleType::PassengerCar;
		GarageState state=GarageState::Parked;
		double distance=0;
	};
	struct Departure { Vehicle car; double remaining, ready; };
	HashTable<int64,Departure> m_departures;
	HashTable<int64,double> m_nextDispatch; ///< 同じ車室から続けて背景車を出さない。入庫や月極契約は妨げない。
	std::array<Array<int64>,3> m_origins;
	HashSet<int64> m_departingLots;
	int m_outboundCount=0;
	void moveDepartures(VehicleManager& vehicles,const SimGraph& graph);
	bool occupied(int64 key) const { return m_spaceOwners.contains(key) || m_leasedSpaces.contains(key) || m_departures.contains(key); }
	bool m_garagesDirty=true;
	HashTable<int64,HomeCar> m_homeCars;
	HashSet<int64> m_leasedSpaces;
	HashSet<int64> m_movingLots; ///< 月極・時間貸しが共用する一台幅の車路。
	[[nodiscard]] const ParkingSpace* homeSpace(int64 home) const;
	[[nodiscard]] const ParkingSpace* nearbyLease(size_t site,int resident);
	void updateGarages(VehicleManager& vehicles);
	Optional<int> departHome(Pedestrian& person,const BuildingAccessPoint& from,const BuildingAccessPoint& to,
		VehicleType type,VehicleManager& vehicles,const SimGraph& graph,const RoadNetwork& roads);
	PedestrianNetwork m_walk;
	HashTable<int64,int> m_spaceOwners;
	HashTable<int,Array<int64>> m_stationSpaces;
	HashTable<int64,Array<int64>> m_lotSpaces;
	/// @brief 建物の玄関から駐車場の歩行者入口までの実歩行距離。負なら初回利用時に調べる。
	struct NearbyLot { int64 lot; double walk=-1.; };
	[[nodiscard]] double walkToLot(size_t site, NearbyLot& entry);
	Array<Array<NearbyLot>> m_nearLots;
	HashTable<int,Array<size_t>> m_shoppingSites;
	HashTable<int,Array<size_t>> m_stationShops; ///< 駅の駐車場から歩いて行ける店・事業所。
	void indexStreetParking();
	bool chooseShoppingTrip(Pedestrian& person, int component);
	bool driveToLot(Pedestrian& person, VehicleManager& vehicles, const SimGraph& graph, const RoadNetwork& roads);
	HashTable<int,Array<int>> m_railDestinations;
	Array<int> m_driveStation;
	void indexStationParking();
	/// @brief 駅へ向かう車の出発地。住宅に割り当てた車はその敷地からだけ発車する。
	int parkRideOrigin(size_t source) const;
	/// @brief 同じ乗降面の候補内で、住民ごとに同じ乗車口を選ぶ。
	static int boardingNode(int person, const Array<int>& nodes);
	void joinTrainQueue(Pedestrian& person);
	bool chooseRailTrip(Pedestrian& person,size_t source,bool drive);
	void releaseSpace(Pedestrian& person);
	void updateParking(VehicleManager& vehicles,const SimGraph& graph,const RoadNetwork& roads);
	void resumeWalk(Pedestrian& person,int node,bool finalWalk);
	/// @brief 休憩施設の車室は到着前に確保し、出庫が完了するまで他車に割り当てない。
	struct RestBay
	{
		ParkingSpace space;
		Array<Vec3> footpath;
		int driver=-1;
	};
	struct RestStop
	{
		Array<RestBay> bays;
		Array<RouteWaypoint> incoming, freightIncoming, outgoing;
		double nextArrival=0;
	};
	HashTable<int,RestStop> m_restStops;
	Array<Pedestrian> m_visitors;
	bool m_restDirty=true, m_firstRestUpdate=true;
	void updateRestStops(VehicleManager& vehicles,const SimGraph& graph,const RoadNetwork& roads,const World& world);
	void restArrival(const VehicleManager::PassengerArrival& arrival);
	Array<Pedestrian> m_people;
	HashTable<int64, Parking> m_parking;
	Array<int> m_nearStation, m_nearParking;
	HashTable<int, Array<int>> m_stationQueues, m_trainPassengers;
	HashSet<uint64> m_busyCrossings;
	HashTable<uint64,Array<int>> m_servedStations; ///< 駅間ごとの乗車口。ダイヤの往路・復路を別々に検索。
	/// @brief 停車時間ゼロで到着通知と予約解放が同一更新に入ったときのため、進入中の予約を保持。
	struct Arrival { int station; Array<int> nodes; };
	HashTable<int,Arrival> m_trainArrivals;
	uint64 m_accessRevision = 0;
	HashSet<int> m_busyJunctions, m_reservedPlaces;
	bool visitPlaza(Pedestrian& person,size_t source);
	HashTable<int, Array<size_t>> m_components, m_stationSites;
	Stats m_stats;
	double m_now = 0, m_refresh = 0, m_stepDt = 0;
	bool m_dirty = false;
	size_t m_planCursor = 0;
	uint32 m_random = 42;
	int m_targetPopulation = 0;
	void populate();
	uint32 random();
	static uint64 pairKey(int first, int second);
	void rebuild(
		const World& world, const RoadNetwork& roads, const BuildingAccessIndex& access, const TrainNetwork& trains);
	void refreshServices(const TrainNetwork& trains);
	void chooseTrip(Pedestrian& person);
	bool plan(Pedestrian& person);
	void arriveOnFoot(Pedestrian& person);
	void startFinalWalk(Pedestrian& person, int node);
	void advance(Pedestrian& person, double elapsed, const RoadNetwork& roads, const VehicleManager& vehicles);
	void transfers(VehicleManager& vehicles, const SimGraph& graph, const RoadNetwork& roads,
		const TrainNetwork& network, TrainManager& trains);
	void transferTrains(const TrainNetwork& network, TrainManager& trains);
	void boardTrain(const TrainNetwork& network, const Train& train, int station);
	void finish(Pedestrian& person);
};
