#pragma once
#include "GenerationSettings.hpp"
#include "../world/World.hpp"

/// @brief 駅間の線形が決まった後、進行方向が続く幹線と地図端への延長候補を選ぶ。
namespace RailThroughService
{
	/// @brief 駅の軸に対する線路の取付端。正側が 0、負側が 1。
	struct End
	{
		int station;
		int side;
		bool operator==(const End&) const = default;
	};

	/// @brief 各駅の二つの端から接続先の駅端を引く。
	using Connections = Array<std::array<Array<End>, 2>>;

	struct Trunk
	{
		End first, last; ///< 幹線を延長する側。既設区間の取付端の反対側。
		Array<int> stations;
		int shared;
		double score;
	};

	/// @brief 分岐で同一端の二線を乗り継がず、反対端に続く駅だけをたどる。孤立した別地域へ飛ばない。
	inline Array<Trunk> trunks(const Connections& links, const Array<Vec2>& positions)
	{
		Array<Trunk> result;
		if (links.size() == 1)
		{
			result << Trunk{{0, 0}, {0, 1}, {0}, 0, 0};
			return result;
		}
		for (int start = 0; start < static_cast<int>(links.size()); ++start)
		{
			Array<int> path{start};
			const auto visit = [&](auto&& self, End first, End exit, double travelled) -> void
			{
				for (const auto entry : links[exit.station][exit.side])
				{
					if (path.contains(entry.station)) { continue; }
					const End last{entry.station, 1 - entry.side};
					const double length = travelled + positions[exit.station].distanceFrom(positions[last.station]);
					path << last.station;
					if (start < last.station && length > 0)
					{
						const int shared = !links[start][first.side].isEmpty() + !links[last.station][last.side].isEmpty();
						// 到達範囲と停車駅数を重視し、遠回りや使用中の端からの分岐には不利な評価を与える。
						const double span = positions[start].distanceFrom(positions[last.station]);
						const double turn = Math::TwoPi * GenerationSettings::get().railway_minimumRadius;
						const double score = (span + turn * path.size()) * (span / length);
						result << Trunk{first, last, path, shared, score};
					}
					self(self, first, last, length);
					path.pop_back();
				}
			};
			for (const int side : {0, 1}) { visit(visit, {start, 1 - side}, {start, side}, 0); }
		}
		result.stable_sort_by([](const Trunk& a, const Trunk& b)
		{
			if (a.shared != b.shared) { return a.shared < b.shared; }
			if (a.score != b.score) { return a.score > b.score; }
			return a.stations.size() > b.stations.size();
		});
		return result;
	}

	/// @brief 発着点の向きは実際の地図端で決める。
	struct Border
	{
		Vec2 point;
		Vec2 normal;
		StringView name;
		double cost;
	};

	/// @brief 駅端の前方にある陸地を全辺から探す。近い向きに集中しないよう離れた候補を残す。
	inline Array<Border> borders(const World& world, Vec2 from, Vec2 axis, Vec2 outward)
	{
		const auto& settings = GenerationSettings::get();
		const double inset = settings.railway_outsideBorderInset;
		constexpr double kStride = 500, kApproach = 400, kBankHeight = 2, kRiseCost = 30;
		constexpr double kDirectionCost = 12000, kSeparation = 3000;
		const auto ground = [&](Vec2 point) { return world.sampleHeight(static_cast<float>(point.x), static_cast<float>(point.y)); };
		const auto land = [&](Vec2 point) { return ground(point) > world.waterPlanningHeight(point.x, point.y) + kBankHeight; };
		const double origin = ground(from);
		Array<Border> choices;
		const double far = WORLD_SIZE - inset;
		const auto scan = [&](Vec2 corner, Vec2 along, Vec2 normal, StringView name)
		{
			const auto consider = [&](double distance)
			{
				if (distance < 0 || distance > far - inset) { return; }
				const Vec2 point = corner + along * distance, delta = point - from;
				// 駅と地図端の直線取付区間が逆向きに重なる場合は別の辺を試す。
				if (delta.dot(axis) <= settings.railway_stationStraightLead || delta.dot(normal) <= settings.railway_stationStraightLead
					|| delta.length() <= 2 * settings.railway_stationStraightLead || !land(point)) { return; }
				const Vec2 direction = delta.normalized();
				if (!land(point - direction * kApproach)) { return; }
				const double bend = (1 - axis.dot(direction)) + (1 - outward.dot(direction));
				choices << Border{point, normal, name, delta.length() + bend * kDirectionCost + Abs(ground(point) - origin) * kRiseCost};
			};
			// 軸や幹線をそのまま延長した点も標本に含め、平地で余計に曲げない。
			for (const Vec2 ray : {axis, outward})
			{
				if (ray.dot(normal) > 0)
				{
					const double reach = (corner - from).dot(normal) / ray.dot(normal);
					consider((from + ray * reach - corner).dot(along));
				}
			}
			for (double distance = 0; distance <= far - inset; distance += kStride) { consider(distance); }
		};
		scan({inset, inset}, {0, 1}, {-1, 0}, U"西方面");
		scan({far, inset}, {0, 1}, {1, 0}, U"東方面");
		scan({inset, inset}, {1, 0}, {0, -1}, U"北方面");
		scan({inset, far}, {1, 0}, {0, 1}, U"南方面");
		choices.stable_sort_by([](const auto& a, const auto& b) { return a.cost < b.cost; });
		Array<Border> result;
		for (const auto& border : choices)
		{
			if (result.none([&](const auto& other) { return other.point.distanceFromSq(border.point) < Square(kSeparation); }))
			{
				result << border;
			}
		}
		return result;
	}
}
