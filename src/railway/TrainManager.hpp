#pragma once
#include "Train.hpp"

class TrainNetwork;
struct TrainSchedule;
struct StopEntry;

/// @brief ダイヤに基づく編成生成・駅停車・進行方向の軌道予約。
class TrainManager
{
public:
	/// @brief 線路網を参照し、列車と占有状態を初期化する。
	void init(TrainNetwork* network);
	/// @brief シミュレーション秒で更新する。停止中は生成も行わない。
	void update(double dt, GameTime gameNow);
	const Array<Train>& trains() const { return m_trains; }
	/// @brief 手動で列車を追加する。
	void addTrain(Train train);
	/// @brief 通常の乗降は予約軌道の駅端座標を返す。終了時は駅IDが -1 で位置は最終列車位置。
	struct StopEvent
	{
		int trainId, stationId;
		Vec3 position;
		bool ended = false;
		int edgeId = -1; ///< 始発は出発側、途中・終着は進入側の区間。運行終了時は未指定。
		int lane = -1;   ///< 予約解放前に記録した当該区間の軌道車線インデックス。
	};
	/// @brief 乗客管理が接続された場合だけ停車イベントを記録する。
	void enablePassengerEvents() { m_passengerEventsEnabled = true; }
	Array<StopEvent> drainStopEvents();
	void setPassengerCount(int trainId,int count);

private:
	static constexpr double kMaximumStep = 0.1;  ///< 積分の最大刻み [秒]
	static constexpr float kMaxAccel = 1.0f;     ///< 最大加速度 [m/s²]
	static constexpr float kMaxDecel = 1.0f;     ///< 最大減速度 [m/s²]
	static constexpr float kArrivalTolerance = 0.05f;
	static constexpr float kLookAheadDistance = 1000.0f;
	static constexpr float kDepartureClearance = 2.0f;

	TrainNetwork* m_network = nullptr;
	Array<Train> m_trains;
	int m_nextId = 0;
	bool m_passengerEventsEnabled = false;
	Array<StopEvent> m_stopEvents;

	void updateTrain(Train& train, double dt);
	void advanceTrain(Train& train, double dt);
	void updatePosition(Train& train);
	/// @brief 終着・経路喪失で便を終了し、予約をまとめて解放する。
	void finishService(Train& train);
	/// @brief 往路・復路で共通の停車駅選択。
	Optional<StopEntry> nextStop(const Train& train) const;
	float targetSpeed(const Train& train) const;

	void spawnScheduledTrains(GameTime gameNow);
	Array<int> buildServiceRoute(const TrainSchedule& schedule) const;
	/// @brief 検証済みの経路。線路とダイヤが前回と同じなら計算し直さない。
	/// @param network TrainNetwork::routingSignature() の値
	Array<int> plannedServiceRoute(const TrainSchedule& schedule, uint64 network);
	struct ServiceRoute { uint64 key = 0; Array<int> route; };
	HashTable<int, ServiceRoute> m_serviceRoutes; ///< ダイヤ id → 直近の経路
	int reserveDeparture(const Array<int>& route, const TrainSchedule& schedule, int origin);
	/// @brief 乗降対象は予約済み軌道の駅端位置。短い始発区間では先頭が次区間にいても始発側を参照する。
	void recordStop(const Train& train, int stationId, bool departure);
	void releaseBehind(Train& train);
	Train makeScheduledTrain(const TrainSchedule& schedule, Array<int> route, GameTime now) const;
};
