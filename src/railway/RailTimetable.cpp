#include "RailTimetable.hpp"
#include "TrainConsist.hpp"
#include "../gen/GenerationSettings.hpp"

namespace RailTimetable
{
	namespace
	{
		constexpr double kEpsilon = .0001;
		double calendarAt(GameTime now) { return GameClock::calendarMinuteFromTime(now); }
		GameTime simulationAt(double minute) { return minute - calendarAt(0); }
		double duration(const TrainSchedule& schedule)
		{
			return (schedule.lastDepartureMinute - schedule.firstDepartureMinute + kMinutesPerDay) % kMinutesPerDay;
		}
		bool validTimes(const TrainSchedule& schedule)
		{
			return InRange(schedule.firstDepartureMinute, 0, kMinutesPerDay - 1)
				&& InRange(schedule.lastDepartureMinute, 0, kMinutesPerDay - 1)
				&& std::isfinite(schedule.headwaySec) && schedule.headwaySec >= 1 && schedule.headwaySec <= kMinutesPerDay;
		}
	}
	String formatTime(int minute)
	{
		minute = (minute % kMinutesPerDay + kMinutesPerDay) % kMinutesPerDay;
		return U"{:02}:{:02}"_fmt(minute / 60, minute % 60);
	}
	Optional<int> parseTime(const String& text)
	{
		const auto pieces = text.trimmed().split(U':');
		if (pieces.size() != 2) { return none; }
		const auto hour = ParseIntOpt<int>(pieces[0], Arg::radix = 10), minute = ParseIntOpt<int>(pieces[1], Arg::radix = 10);
		if (!hour || !minute || !InRange(*hour, 0, 23) || !InRange(*minute, 0, 59)) { return none; }
		return *hour * 60 + *minute;
	}
	namespace
	{
		/// @brief 路線の端でだけ向きを初期化する。停車しない駅・分岐・停車駅の継ぎ目も同じ規則で調べる。
		String trace(const TrainNetwork& network, const TrainSchedule& schedule, bool reverse, Array<int>* routeEdges)
		{
			HashSet<int> visited;
			Vec2 arrival{0, 0};
			for (size_t index = 1; index < schedule.stops.size(); ++index)
			{
				const size_t from = reverse ? schedule.stops.size() - index : index - 1;
				const size_t to = reverse ? from - 1 : index;
				int cursor = schedule.stops[from].stationNodeId;
				const auto leg = network.findRoute(cursor, schedule.stops[to].stationNodeId);
				if (leg.isEmpty()) { return reverse ? U"復路に使える向きの軌道がありません" : U"停車駅の間が線路でつながっていません"; }
				double length = 0;
				if (index == 1) { visited.insert(cursor); }
				for (const int id : leg)
				{
					const auto* edge = network.getEdge(id);
					if (!edge || !edge->electrified || edge->speedLimit <= 0 || !std::isfinite(edge->speedLimit))
					{
						return U"全区間を電化し、制限速度を設定してください";
					}
					const bool forward = edge->nodeA == cursor;
					const int next = forward ? edge->nodeB : edge->nodeA;
					const Vec3 a = network.getNode(cursor)->position, b = network.getNode(next)->position;
					const Vec3 out = (forward ? edge->ctrlA : edge->ctrlB) - a;
					const Vec3 in = b - (forward ? edge->ctrlB : edge->ctrlA);
					const Vec2 chord{b.x - a.x, b.z - a.z};
					const auto heading = [&](Vec3 handle)
					{
						const Vec2 flat{handle.x, handle.z};
						return flat.isZero() ? chord : flat;
					};
					if (!visited.insert(next).second || arrival.dot(heading(out)) < 0)
					{
						return U"途中で折り返さない順序に停車駅を並べてください";
					}
					arrival = heading(in);
					length += edge->length;
					cursor = next;
				}
				if (length <= TrainConsist::length(schedule.type) + 2) { return U"駅間が編成長より短いため発車できません"; }
				if (routeEdges) { routeEdges->append(leg); }
			}
			return U"";
		}
	}
	Array<int> route(const TrainNetwork& network, const TrainSchedule& schedule, bool reverse)
	{
		Array<int> result;
		if (!trace(network, schedule, reverse, &result).isEmpty()) { return {}; }
		return result;
	}
	String validateSettings(const TrainSchedule& schedule)
	{
		if (!validTimes(schedule)) { return U"始発・終発は00:00〜23:59、間隔は1〜1440分です"; }
		if (schedule.stops.size() < 2 || schedule.stops.size() > kMaximumStops) { return U"停車駅を2〜12駅選んでください"; }
		HashSet<int> stations;
		for (const auto& stop : schedule.stops)
		{
			if (stop.stationNodeId < 0) { return U"存在する駅を選んでください"; }
			if (stations.contains(stop.stationNodeId)) { return U"同じ駅は一度だけ指定します。復路は自動で逆順です"; }
			stations.insert(stop.stationNodeId);
			if (!std::isfinite(stop.dwellSec) || !InRange(stop.dwellSec, 0.0f, 120.0f)) { return U"停車時間は0〜120分です"; }
		}
		return U"";
	}
	String validate(const TrainNetwork& network, const TrainSchedule& schedule)
	{
		const String settingsError = validateSettings(schedule);
		if (!settingsError.isEmpty()) { return settingsError; }
		for (const auto& stop : schedule.stops)
		{
			const auto* station = network.getNode(stop.stationNodeId);
			if (!station || station->type != TrackNodeType::Station) { return U"存在する駅を選んでください"; }
		}
		for (const bool reverse : {false, true})
		{
			const String error = trace(network, schedule, reverse, nullptr);
			if (!error.isEmpty()) { return error; }
		}
		return U"";
	}
	double journeySeconds(const TrainNetwork& network, const TrainSchedule& schedule)
	{
		double seconds = 0;
		for (const int id : route(network, schedule))
		{
			const auto* edge = network.getEdge(id);
			seconds += edge->length / Max(1.0, Min(static_cast<double>(edge->speedLimit), static_cast<double>(TrainConsist::profile(schedule.type).maximumSpeed)) / 3.6);
		}
		// 各駅の加減速と停車を含む目安。経路予約による待ち時間は含めない。
		for (const auto& stop : schedule.stops) { seconds += stop.dwellSec + 15; }
		return seconds;
	}
	TrainSchedule makeDefault(const TrainNetwork& network, int from, int to)
	{
		TrainSchedule schedule;
		schedule.stops = {{from, 2}, {to, 2}};
		const auto* a = network.getNode(from); const auto* b = network.getNode(to);
		schedule.name = a && b ? U"{}・{}線"_fmt(a->name, b->name) : U"新しい路線";
		if (a && b && a->position.distanceFromSq(b->position) > Square(12000.0)) { schedule.type = TrainType::Express; }
		schedule.headwaySec = static_cast<float>(Clamp(std::ceil((journeySeconds(network, schedule) + 15) / 30) * 30, 120.0, 1440.0));
		return schedule;
	}
	Array<TrainSchedule> makeLocalServices(const TrainNetwork& network, const Array<std::pair<int,int>>& connections)
	{
		HashTable<int, Array<size_t>> incident;
		for (size_t i = 0; i < connections.size(); ++i)
		{
			const auto [a,b] = connections[i];
			incident[a] << i;
			incident[b] << i;
		}

		Array<TrainSchedule> services;
		Array<bool> used(connections.size(), false);
		for (size_t i = 0; i < connections.size(); ++i)
		{
			if (used[i]) { continue; }
			const auto [a,b] = connections[i];
			auto schedule = makeDefault(network,a,b);
			used[i] = true;

			for (const bool prepend : {true,false})
			{
				while (schedule.stops.size() < kMaximumStops)
				{
					const int end = (prepend ? schedule.stops.front() : schedule.stops.back()).stationNodeId;
					const auto& links = incident.at(end);
					if (links.size() != 2) { break; }
					const auto link = std::find_if(links.begin(),links.end(),[&](size_t index) { return !used[index]; });
					if (link == links.end()) { break; }
					const auto [from,to] = connections[*link];
					const int next = from == end ? to : from;
					auto candidate = schedule;
					candidate.stops.insert(prepend ? candidate.stops.begin() : candidate.stops.end(), StopEntry{next,2});
					if (!validate(network,candidate).isEmpty()) { break; }
					// 区間便をつないだことで、元の区間の運行間隔を広げない。
					candidate.headwaySec = Min(schedule.headwaySec,makeDefault(network,from,to).headwaySec);
					schedule = std::move(candidate);
					used[*link] = true;
				}
			}
			if (schedule.stops.size() > 2)
			{
				const auto* first = network.getNode(schedule.stops.front().stationNodeId);
				const auto* last = network.getNode(schedule.stops.back().stationNodeId);
				schedule.name = U"{}・{}線"_fmt(first->name,last->name);
			}
			services << std::move(schedule);
		}
		return services;
	}

	Optional<GameTime> dueDeparture(const TrainSchedule& schedule, GameTime now)
	{
		if (!schedule.enabled || !validTimes(schedule) || !std::isfinite(now)) { return none; }
		const double minute = calendarAt(now), today = std::floor(minute / kMinutesPerDay) * kMinutesPerDay;
		for (const int day : {0, -1})
		{
			const double start = today + day * kMinutesPerDay + schedule.firstDepartureMinute;
			if (minute < start || minute >= start + duration(schedule) + 1) { continue; }
			const double latest = start + std::floor((Min(minute - start, duration(schedule)) + kEpsilon) / schedule.headwaySec) * schedule.headwaySec;
			const GameTime departure = simulationAt(latest);
			if (departure > schedule.lastSpawnAt + kEpsilon) { return departure; }
		}
		return none;
	}
	Optional<GameTime> nextDeparture(const TrainSchedule& schedule, GameTime now)
	{
		if (!schedule.enabled || !validTimes(schedule)) { return none; }
		if (const auto due = dueDeparture(schedule, now)) { return due; }
		const double minute = calendarAt(now), today = std::floor(minute / kMinutesPerDay) * kMinutesPerDay;
		const double after = Max(minute, calendarAt(Max(0.0, schedule.lastSpawnAt)) + kEpsilon);
		for (int day = -1; day <= 2; ++day)
		{
			const double start = today + day * kMinutesPerDay + schedule.firstDepartureMinute;
			const double next = start + Max(0.0, std::ceil((after - start) / schedule.headwaySec)) * schedule.headwaySec;
			if (next <= start + duration(schedule) + kEpsilon) { return simulationAt(next); }
		}
		return none;
	}
	Optional<TrainSchedule> makeOutside(const TrainNetwork& network, const Array<int>& stations)
	{
		if (stations.size() < 2) { return none; }
		const auto* first = network.getNode(stations.front());
		const auto* last = network.getNode(stations.back());
		if (!first || !first->isPortal() || !last || (last->isPortal() && stations.size() == 2)) { return none; }
		TrainSchedule schedule;
		schedule.outside = true;
		schedule.name = U"{}・{}直通"_fmt(first->name, last->name);
		constexpr double kExpressDistance = 12000;
		if (first->position.distanceFromSq(last->position) > Square(kExpressDistance)) { schedule.type = TrainType::Express; }
		schedule.headwaySec = outsideHeadwayMinutes(0);
		schedule.firstDepartureMinute = 5 * 60;
		schedule.lastDepartureMinute = 23 * 60 + 30;
		const size_t count = Min(stations.size(), kMaximumStops);
		for (size_t i = 0; i < count; ++i)
		{
			// 編集上限を超えるときも両側の最初の旅客駅を通過させない。
			size_t index = i;
			if (i + 1 == count) { index = stations.size() - 1; }
			else if (i > 0 && stations.size() > count) { index = 1 + (i - 1) * (stations.size() - 3) / (count - 3); }
			const auto* station = network.getNode(stations[index]);
			if (!station || (i > 0 && i + 1 < count && !station->isPassengerStation())) { return none; }
			schedule.stops << StopEntry{station->id, station->isPortal() ? 0.0f : 1.0f};
		}
		if (!validate(network, schedule).isEmpty()) { return none; }
		return schedule;
	}
	float outsideHeadwayMinutes(int population)
	{
		const auto& settings = GenerationSettings::get();
		const double low = settings.railway_outsideMinimumTrainsPerHour, high = Max(low, settings.railway_outsideMaximumTrainsPerHour);
		const double perHour = Clamp(Max(0, population) / settings.railway_outsidePeoplePerTrain, low, high);
		// 時刻表として読みやすい 1 分単位に丸める。
		return static_cast<float>(Clamp(std::round(60.0 / perHour), 1.0, static_cast<double>(kMinutesPerDay)));
	}
	int applyOutsideDemand(TrainNetwork& network, int population)
	{
		const float headway = outsideHeadwayMinutes(population);
		int changed = 0;
		for (auto& schedule : network.schedules())
		{
			if (!schedule.outside || Abs(schedule.headwaySec - headway) < .5f) { continue; }
			schedule.headwaySec = headway; ++changed;
		}
		return changed;
	}
	Array<GameTime> departures(const TrainSchedule& schedule, GameTime now, int count)
	{
		Array<GameTime> result; auto preview = schedule;
		for (int index = 0; index < count; ++index)
		{
			const auto next = nextDeparture(preview, now);
			if (!next) { break; }
			result << *next; preview.lastSpawnAt = Max(*next, now); now = Max(now, *next);
		}
		return result;
	}
}
