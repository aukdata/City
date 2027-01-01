#pragma once
#include "../traffic/BuildingAccess.hpp"
#include "../railway/TrainNetwork.hpp"
#include "../road/CrosswalkSurface.hpp"

class RoadPartRegistry;

/// @brief 徒歩の目的地。車道上の発着点と敷地の出入口を区別する。
struct PedestrianSite
{
	int64 key = -1;
	int node = -1;
	Vec3 entrance;
	BuildingAccessPoint vehicle;
	bool parking = false;
	int sidewalk = -1; ///< 玄関の前を通る歩道上の接続点。
};
struct PedestrianStation
{
	int stationId = -1, node = -1;
	Vec3 platform;
	/// @brief 待機列の右手が軌道になる向きと、その場所に接する実軌道。
	struct Boarding
	{
		int node;
		Vec3 along;
		int edgeId, lane;
		double distance; ///< 駅からの弧長 [m]。編成外の乗車位置を除く。
	};
	Array<Boarding> boarding;
	/// @brief 始発は出発側、それ以外は進入側の編成長内にある乗車口。列車ID指定時はその予約線に限定。
	[[nodiscard]] Array<int> trainNodes(const TrainNetwork& network, const Array<int>& route, bool departure,
		float length, int trainId = -1) const;
	/// @brief 停車時に記録した進入線の駅端に最も近い降車口。記録のない通知のみ座標で照合する。
	[[nodiscard]] Optional<int> arrivalNode(const TrainNetwork& network, Vec3 trackEnd, int edgeId = -1, int laneIndex = -1) const;
	int busNode=-1; ///< ロータリーの乗車位置。乗り場前の点字ブロックに沿って進む。
	Vec3 queueDirection{0,0,0};
	/// @brief 立ち寄り先の歩行ノードと向き。座面高は床からの実寸、0 なら立ったまま買い物をする。
	struct Place { int node=-1; float heading=0,seatHeight=.398f; bool shop=false; };
	Array<Place> benches,shops;
};
/// @brief 駅と街なかの駐車1台分。車線からの進入経路と、降車後の歩道への接続を共有する。
struct ParkingSpace
{
	int64 key=-1;
	int station=-1, node=-1;
	int walkGate=-1; ///< 同じ駐車場の全車室が歩道へ出る共通の接続点。
	double walkToGate=0; ///< 車列を横切らず門まで歩く構内距離。
	int64 lot=-1; ///< 街なかの駐車場の識別子。高架下は駅IDで管理する。
	BuildingAccessPoint exit{};
	Array<Vec3> exitPath; ///< 出庫先の車線から車室まで。出庫時は逆順にたどる。
	double exitLength=0;
	size_t reverseEnd=0; ///< 出庫時に後退から前進へ切り替える経路上の点。0 は連続した従来の出庫。
	float gateArc=0; ///< 出庫中、後続車を止めておく門前の位置。
	double loadingLength=0; ///< 荷さばき枠の有効長。0 は通常の駐車区画。
	bool leaseable=false; ///< 住宅が月極で確保できる車室。駅・店舗の専用駐車場は除く。
	bool direct=false; ///< 間口の小さな車室では進入した経路を後退して道路へ戻る。
	BuildingAccessPoint road{};
	Array<Vec3> path;
	double length=0;
};
/// @brief 変更時だけ作る歩道・路肩・横断歩道のグラフ。高速道路と専用線路を含めない。
class PedestrianNetwork
{
public:
	void setRoadParts(const RoadPartRegistry& registry);
	struct Node
	{
		Vec3 position;
		Array<int> links;
		int component = -1;
	};
	struct Link
	{
		int a = -1, b = -1, roadShape = -1, crossingNode = -1, crossingEdge = -1;
		float arcA = 0, arcB = 0, length = 0;
		int side = 0;
		bool unmarkedArterial = false; ///< 横断歩道のない幹線の横断箇所。徒歩経路の選択時にのみ考慮する。
	};
	struct Route
	{
		Array<int> steps;
		float length = 0;
	}; ///< 符号付き(link ID + 1)で歩く向きを表す。
	void rebuild(
		const World& world, const RoadNetwork& roads, const BuildingAccessIndex& access, const TrainNetwork& trains);
	[[nodiscard]] Optional<Route> route(int from, int to, int expansionLimit);
	[[nodiscard]] Vec3 position(int step, float distance) const;
	/// @brief 駅の出入口を既設の別駅のホームに直結しないよう、必要なら街路歩道だけを探す。
	[[nodiscard]] Optional<int> nearestNode(Vec3 point, double maximum = 800, bool streetOnly = false) const;
	[[nodiscard]] Optional<size_t> siteIndex(int64 key) const;
	[[nodiscard]] Optional<size_t> stationIndex(int id) const;
	[[nodiscard]] const Array<Node>& nodes() const { return m_nodes; }
	/// @brief 道路の A 端・B 端で歩行者が車道を横断する弧長位置 [m]。
	[[nodiscard]] const HashTable<int,std::array<float,2>>& crossingArcs() const { return m_crossingArcs; }
	[[nodiscard]] const Array<Link>& links() const { return m_links; }
	[[nodiscard]] const Array<PedestrianSite>& sites() const { return m_sites; }
	[[nodiscard]] const Array<PedestrianStation>& stations() const { return m_stations; }
	[[nodiscard]] const HashTable<int64,ParkingSpace>& spaces() const { return m_spaces; }
	/// @brief 自宅の出入口と前面道路の間の経路。時間貸しの空車検索からは除く。
	[[nodiscard]] const HashTable<int64,ParkingSpace>& garages() const { return m_garages; }
	[[nodiscard]] uint64 revision() const { return m_revision; }
	[[nodiscard]] int lastExpansions() const { return m_lastExpansions; }

private:
	HashTable<String,float> m_repeatPitch;
	struct Shape
	{
		CubicBezier curve;
		std::array<Vec2, 2> offsets;
		std::array<double, 2> heights;
		int surface = -1; ///< 切り下げた歩道がある道路だけ高さ列を保持。
		float start = 0, end = 0; ///< 巻込み内も含む歩行リンクの両端。
	};
	Array<Node> m_nodes;
	Array<Link> m_links;
	Array<Shape> m_shapes;
	Array<CrosswalkSurface::Surface> m_surfaces;
	HashTable<int, Array<Vec2>> m_crossingPaths; ///< 横断リンクごとの進捗率と足元の高さ。
	HashTable<int,std::array<float,2>> m_crossingArcs;
	Array<PedestrianSite> m_sites;
	Array<PedestrianStation> m_stations;
	HashTable<int64,ParkingSpace> m_spaces, m_garages;
	HashTable<int64, size_t> m_siteIndices;
	HashTable<int, size_t> m_stationIndices;
	HashTable<Point, Array<int>> m_spatial;
	HashTable<uint64, Route> m_cache;
	Array<uint64> m_cacheKeys;
	size_t m_cacheCursor = 0;
	Array<double> m_costs;
	Array<int> m_parents;
	Array<uint32> m_marks;
	uint32 m_search = 0;
	uint64 m_revision = 0;
	int m_lastExpansions = 0;
	int addNode(Vec3 point);
	void addLink(Link link);
	Vec3 onShape(int shape, int side, float arc) const;
	void connectParking(const World& world, const RoadEdge& edge, const CubicBezier& curve,
		const struct ParkingLayout& layout, int64 lot, float arc, int sidewalk, bool openLot,
		const RoadNetwork& roads,const class RoadPlanSnapIndex& streets);
	void components();
};
