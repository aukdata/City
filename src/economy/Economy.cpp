
#include "Economy.hpp"

void Economy::initializeGeneratedCity(int64 housingCapacity)
{
	constexpr double kInitialOccupancy=.72;
	population=static_cast<int>(Clamp<int64>(static_cast<int64>(Max<int64>(0,housingCapacity)*kInitialOccupancy),0,std::numeric_limits<int>::max()));
	funds=30.0;
	happiness=.70;
}


double Economy::monthlyGrant() const
{
	// 単価は都道府県と市町村の土木費（令和4年度決算の純計 12 兆 4,444 億円）を人口と 12 か月で割った額。
	constexpr double kGrantPerPerson = 0.000083;
	double grant = static_cast<double>(population) * kGrantPerPerson;

	if      (happiness >= 0.80) grant *= 1.1;
	else if (happiness <  0.40) grant *= 0.8;

	return grant;
}

double Economy::roadMaintenanceCost(const RoadNetwork& net) const
{
	// 単価は道路統計年報（2013年度）の維持・舗装補修・橋梁補修・その他修繕の合計を実延長で割った値。
	// 市町村道は年 6,278 億円 / 約 103 万 km、国道・都道府県道は年 1 兆 2,654 億円 / 約 18.4 万 km。
	// 高速道路は料金収入で管理されるため、街が負担する分だけを計上する（ゲーム上の値）。
	double total = 0.0;
	for (const auto& edge : net.edges())
	{
		if (edge.id < 0 || edge.edgeState == EdgeState::Planned || edge.edgeState == EdgeState::UnderConstruction) { continue; }
		const double km = edge.length / 1000.0;
		double costPerKm = 0.0;
		switch (edge.roadType)
		{
		case RoadType::LocalRoad:  costPerKm = 0.0005; break;
		case RoadType::Arterial:   costPerKm = 0.0057; break;
		case RoadType::Expressway: costPerKm = 0.02; break;
		default:                   costPerKm = 0.0005; break;
		}
		total += km * costPerKm;
	}
	return total;
}

void Economy::applyMonthly(const RoadNetwork& net)
{
	// 月初処理では収入と維持費をまとめて資金へ反映し、経済状態を一段進める。
	funds += monthlyGrant();
	funds -= roadMaintenanceCost(net);
}

MonthlyEconomyResult Economy::previewMonthly(const RoadNetwork& net,
	const CitySnapshot& snapshot, int activeBusRouteCount) const
{
	MonthlyEconomyResult result;
	const MonthlyCityOutcome cityOutcome = calculateMonthlyCityOutcome(
		population, happiness, snapshot);
	Economy projected = *this;
	projected.happiness = cityOutcome.happiness;
	result.grant = projected.monthlyGrant();
	result.roadMaintenance = roadMaintenanceCost(net);
	result.busOperation = Max(0, activeBusRouteCount) * 0.10;
	result.balance = result.grant - result.roadMaintenance - result.busOperation;
	result.populationDelta = cityOutcome.populationDelta;
	result.happiness = cityOutcome.happiness;
	return result;
}

MonthlyEconomyResult Economy::applyMonthly(const RoadNetwork& net,
	const CitySnapshot& snapshot, int activeBusRouteCount)
{
	const MonthlyEconomyResult result = previewMonthly(net, snapshot, activeBusRouteCount);
	happiness = result.happiness;
	population = Max(0, population + result.populationDelta);
	funds += result.balance;
	return result;
}
