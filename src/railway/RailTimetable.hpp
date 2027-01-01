#pragma once
#include "TrainNetwork.hpp"

/// @brief 毎日の発車時刻・経路検証・初期ダイヤを共用する。
namespace RailTimetable
{
	inline constexpr int kMinutesPerDay = 24 * 60;
	inline constexpr size_t kMaximumStops = 12; ///< ダイヤ編集で保持できる発着点を含む停車数
	String formatTime(int minute);
	Optional<int> parseTime(const String& text);
	Array<int> route(const TrainNetwork& network, const TrainSchedule& schedule, bool reverse = false);
	/// @brief 保存する設定値の妥当性。線路撤去による一時的な経路不成立とは分ける。
	String validateSettings(const TrainSchedule& schedule);
	String validate(const TrainNetwork& network, const TrainSchedule& schedule);
	double journeySeconds(const TrainNetwork& network, const TrainSchedule& schedule);
	TrainSchedule makeDefault(const TrainNetwork& network, int from, int to);
	/// @brief 生成した駅間接続を、分岐・終着・折返しのない範囲で一つの運行にまとめる。
	Array<TrainSchedule> makeLocalServices(const TrainNetwork& network, const Array<std::pair<int,int>>& connections);
	/// @brief 過去の未消化便を積み上げず、現在の運行時間帯の直近の1便だけ発車待ちにする。
	Optional<GameTime> dueDeparture(const TrainSchedule& schedule, GameTime now);
	/// @brief now 以後の発車予定。遅れている場合は、その発車予定時刻を返す。
	Optional<GameTime> nextDeparture(const TrainSchedule& schedule, GameTime now);
	Array<GameTime> departures(const TrainSchedule& schedule, GameTime now, int count = 5);
	/// @brief 実際の線路上の順で外部直通ダイヤを作る。両端とその隣の旅客駅を残す。
	Optional<TrainSchedule> makeOutside(const TrainNetwork& network, const Array<int>& stations);
	/// @brief 地図外と直通する路線の運行間隔 [分]。人口に比例した毎時本数を上下限で抑える。
	float outsideHeadwayMinutes(int population);
	/// @brief 外部直通路線の運行間隔を需要に合わせる。変わった路線数を返す。
	int applyOutsideDemand(TrainNetwork& network, int population);
}
