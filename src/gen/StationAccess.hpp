#pragma once
#include "../road/RoadNetwork.hpp"
#include <queue>

/// @brief 駅の地上出入口から街路に沿って届く範囲。新規生成中だけ使う。
class StationAccess
{
public:
	/// @brief 徒歩で街路を使える区間。農道・自動車専用道・軌道専用の区間を除く。
	static bool isStreet(const RoadEdge& edge)
	{
		return edge.id >= 0 && !edge.farmAccess && edge.length > 0
			&& (edge.roadType == RoadType::LocalRoad || edge.roadType == RoadType::Arterial)
			&& edge.hasRoadLanes() && edge.isRoadbedBuilt();
	}

	/// @brief 駅前広場から接する道路とその道路上の位置、道路までの距離[m]。
	struct Entrance { int edgeId; double arc, distance; };

	/// @brief すべての駅を起点に両方向に歩ける距離を一度だけ計算する。
	StationAccess(const RoadNetwork& roads, const Array<Entrance>& entrances)
	{
		using Entry = std::pair<double, int>;
		std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
		const auto reach = [&](int nodeId, double distance)
		{
			if (distance >= kReach || distance >= distanceTo(nodeId)) { return; }
			m_distances[nodeId] = distance;
			queue.emplace(distance, nodeId);
		};
		for (auto start : entrances)
		{
			const auto* edge = roads.getEdge(start.edgeId);
			if (!edge || !isStreet(*edge)) { continue; }
			start.arc = Clamp(start.arc, 0.0, static_cast<double>(edge->length));
			m_entrances[start.edgeId] << start;
			reach(edge->nodeA, start.distance + start.arc);
			reach(edge->nodeB, start.distance + edge->length - start.arc);
		}
		while (!queue.empty())
		{
			const auto [distance, id] = queue.top();
			queue.pop();
			const auto* node = roads.getNode(id);
			if (!node || distance > distanceTo(id)) { continue; }
			for (const auto& link : node->attachments)
			{
				const auto* edge = roads.getEdge(link.edgeId);
				if (!edge || !isStreet(*edge)) { continue; }
				reach(edge->nodeA == id ? edge->nodeB : edge->nodeA, distance + edge->length);
			}
		}
	}

	/// @brief 道路途中の駅からは交差点へ迂回せずに測る。未接続・圏外なら無限大。
	[[nodiscard]] double metres(const RoadEdge& edge, double arc) const
	{
		if (!isStreet(edge)) { return Math::Inf; }
		arc = Clamp(arc, 0.0, static_cast<double>(edge.length));
		double distance = Min(distanceTo(edge.nodeA) + arc, distanceTo(edge.nodeB) + edge.length - arc);
		if (const auto it = m_entrances.find(edge.id); it != m_entrances.end())
		{
			for (const auto& entry : it->second) { distance = Min(distance, entry.distance + Abs(arc - entry.arc)); }
		}
		return distance < kReach ? distance : Math::Inf;
	}

private:
	static constexpr double kReach = 900;
	HashTable<int, double> m_distances;
	HashTable<int, Array<Entrance>> m_entrances;

	[[nodiscard]] double distanceTo(int id) const
	{
		const auto it = m_distances.find(id);
		return it == m_distances.end() ? Math::Inf : it->second;
	}
};
