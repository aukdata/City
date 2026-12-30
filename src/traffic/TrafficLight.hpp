#pragma once
#include "../time/GameClock.hpp"
#include "../road/CrossingPlan.hpp"

/// @brief 黄色信号の持続時間 [ゲーム秒]
constexpr float kYellowDuration = 3.0f;

/// @brief 信号フェーズ（どの LaneConnection が青かを定義する）
struct SignalPhase
{
	float       duration;             ///< 青信号の持続時間 [ゲーム秒]（黄色時間を含まない）
	Array<int>  greenConnectionIds;   ///< このフェーズで青になる LaneConnection の ID リスト
};

/// @brief 信号機（RoadNode に紐づく）
class TrafficLight
{
public:
	/// @brief コンストラクタ
	/// @param nodeId    対象 RoadNode の ID
	/// @param phases    信号フェーズのリスト（空なら常時青）
	/// @param crossings 歩行者専用現示を持つ場合の横断定義。
	explicit TrafficLight(int nodeId, Array<SignalPhase> phases, JunctionCrossings::Plan crossings = {});

	/// @brief ゲーム時刻に基づいてフェーズを更新する
	void update(GameTime gameNow, bool vehiclesInside = false, bool pedestriansInside = false);

	/// @brief 車両の全赤フェーズでは歩行者を青にしない。歩行者専用現示は周期末に一度だけ入れる。
	enum class Stage : uint8 { Vehicles, ClearVehicles, Walk, Flashing, ClearPedestrians };
	[[nodiscard]] Stage stage() const { return m_stage; }
	[[nodiscard]] bool canStartWalking() const { return m_stage == Stage::Walk; }
	[[nodiscard]] const JunctionCrossings::Plan& crossings() const { return m_crossings; }
	[[nodiscard]] bool vehiclesStopped() const { return m_stage != Stage::Vehicles; }

	/// @brief 指定の LaneConnection が現在青かどうかを返す
	bool isGreen(int connectionId) const;

	/// @brief 指定の LaneConnection の期待待ち時間 [ゲーム秒] を返す
	float expectedWaitTime(int connectionId) const;

	int nodeId() const { return m_nodeId; }

	/// @brief 現在の車両フェーズ。歩行者専用現示中は次の車両現示を指す。
	int currentPhaseIndex() const { return m_currentPhase; }

	/// @brief フェーズ数を返す
	int phaseCount() const { return static_cast<int>(m_phases.size()); }

	/// @brief 現在のフェーズで青になっている LaneConnection ID リストを返す
	const Array<int>& currentGreenConnections() const;

	/// @brief 現在のフェーズの経過時間 [ゲーム秒] を返す
	float phaseElapsed(GameTime gameNow) const;

	/// @brief 現在のフェーズの持続時間を返す
	float currentPhaseDuration() const;

private:
	void updateSeparated(GameTime gameNow, bool vehiclesInside, bool pedestriansInside);
	JunctionCrossings::Plan m_crossings;
	Stage m_stage = Stage::Vehicles;
	bool m_started = false;
	float m_walkSeconds = 0;
	int                m_nodeId;
	Array<SignalPhase> m_phases;
	int                m_currentPhase  = 0;
	GameTime           m_phaseStart    = 0.0;
};
