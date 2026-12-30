#include "TrafficLight.hpp"
#include <cmath>

TrafficLight::TrafficLight(int nodeId, Array<SignalPhase> phases, JunctionCrossings::Plan crossings)
	: m_crossings(std::move(crossings))
	, m_walkSeconds(m_crossings.separated() ? m_crossings.greenSeconds() : 0.f)
	, m_nodeId(nodeId)
	, m_phases(std::move(phases))
	, m_currentPhase(0)
	, m_phaseStart(0.0)
{
}

/// @brief 占有が解けるまで実際に待つ。時間の剰余で待機や渡り切りを飛ばさない。
void TrafficLight::updateSeparated(GameTime gameNow, bool vehiclesInside, bool pedestriansInside)
{
	const auto begin = [&](Stage stage)
	{
		m_stage = stage;
		m_phaseStart = gameNow;
	};
	if (!m_started || gameNow < m_phaseStart)
	{
		m_started = true;
		m_currentPhase = 0;
		begin(pedestriansInside ? Stage::ClearPedestrians : Stage::Vehicles);
	}
	if (m_stage == Stage::Vehicles && pedestriansInside)
	{
		// 信号の再構築直後にも、横断中の歩行者を優先する。
		begin(Stage::ClearPedestrians);
	}
	if (m_stage == Stage::Walk && vehiclesInside)
	{
		begin(Stage::Flashing);
	}
	if (phaseElapsed(gameNow) < currentPhaseDuration()) { return; }
	switch (m_stage)
	{
	case Stage::Vehicles:
		if (++m_currentPhase == phaseCount())
		{
			m_currentPhase = 0;
			begin(Stage::ClearVehicles);
		}
		else { begin(Stage::Vehicles); }
		break;
	case Stage::ClearVehicles:
		if (!vehiclesInside) { begin(Stage::Walk); }
		break;
	case Stage::Walk:
		begin(Stage::Flashing);
		break;
	case Stage::Flashing:
		begin(Stage::ClearPedestrians);
		break;
	case Stage::ClearPedestrians:
		if (!pedestriansInside) { begin(Stage::Vehicles); }
		break;
	}
}

void TrafficLight::update(GameTime gameNow, bool vehiclesInside, bool pedestriansInside)
{
	// 現在フェーズの青時間と黄時間をまとめて 1 周期とみなし、時間超過で次フェーズへ進める。
	if (m_phases.isEmpty())
	{
		return;
	}

	if (m_crossings.separated())
	{
		updateSeparated(gameNow, vehiclesInside, pedestriansInside);
		return;
	}

	// 読込直後や時刻を戻した場合も、同じ交差点では同時刻に同じ表示になる。
	// 交差点ごとに開始点をずらし、全市の幹線が一斉に赤になるのを防ぐ。
	if (gameNow>=m_phaseStart && gameNow<m_phaseStart+currentPhaseDuration() && m_phaseStart!=0.) { return; }
	double cycle=0;
	for (const auto& phase : m_phases) { cycle+=phase.duration+kYellowDuration; }
	if (cycle<=0.) { return; }
	const double offset=cycle*((static_cast<uint32>(m_nodeId)*2654435761u)>>16)/65536.;
	double elapsed=std::fmod(gameNow+offset,cycle);
	if (elapsed<0) { elapsed+=cycle; }
	m_currentPhase=0;
	while (m_currentPhase+1<static_cast<int>(m_phases.size()) && elapsed>=currentPhaseDuration())
	{
		elapsed-=currentPhaseDuration();
		++m_currentPhase;
	}
	m_phaseStart=gameNow-elapsed;
}

bool TrafficLight::isGreen(int connectionId) const
{
	if (vehiclesStopped()) { return false; }
	// 信号判定は現在フェーズの許可接続一覧だけを参照し、未設定信号は常時通行可として扱う。
	if (m_phases.isEmpty())
	{
		return true;
	}

	const auto& phase = m_phases[m_currentPhase];
	for (const int cid : phase.greenConnectionIds)
	{
		if (cid == connectionId)
		{
			return true;
		}
	}
	return false;
}

const Array<int>& TrafficLight::currentGreenConnections() const
{
	static const Array<int> empty;
	if (vehiclesStopped() || m_phases.isEmpty())
	{
		return empty;
	}
	return m_phases[m_currentPhase].greenConnectionIds;
}

float TrafficLight::phaseElapsed(GameTime gameNow) const
{
	return static_cast<float>(gameNow - m_phaseStart);
}

float TrafficLight::currentPhaseDuration() const
{
	constexpr float kClearance = 2.f, kFlashing = 5.f;
	if (m_stage == Stage::Walk) { return m_walkSeconds; }
	if (m_stage == Stage::Flashing) { return kFlashing; }
	if (vehiclesStopped()) { return kClearance; }
	if (m_phases.isEmpty())
	{
		return 0.0f;
	}
	return m_phases[m_currentPhase].duration + kYellowDuration;
}

float TrafficLight::expectedWaitTime(int connectionId) const
{
	// 待ち時間は厳密予測ではなく、今が赤なら現在フェーズ残り相当を返す保守的近似に留める。
	if (m_phases.isEmpty())
	{
		return 0.0f;
	}
	if (isGreen(connectionId))
	{
		return 0.0f;
	}

	return currentPhaseDuration();
}
