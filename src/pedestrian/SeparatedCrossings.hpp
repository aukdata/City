#pragma once
#include "../road/JunctionCrossings.hpp"
#include "../traffic/TrafficLight.hpp"

namespace JunctionCrossings
{
	/// @brief 待機は歩道上だけ。点滅後や信号変更後も横断中の人は同じリンクを最後まで歩く。
	[[nodiscard]] inline bool mayWalk(float distance, int crossingEdge, const TrafficLight* light,
		const RoadNode* node, bool busyEdge, bool busyJunction)
	{
		if (distance > 0.f) { return true; }
		if (busyJunction) { return false; }
		if (light && light->crossings().separated())
		{
			// 全方向の残留を信号側で確認する。停止線手前で減速中の車には反応しない。
			return light->canStartWalking() && (crossingEdge >= 0 || !light->crossings().diagonals.isEmpty());
		}
		if (crossingEdge < 0 || busyEdge) { return false; }
		if (light && node)
		{
			for (const auto& connection : node->laneConnections)
			{
				if (connection.fromEdgeId == crossingEdge && light->isGreen(connection.id)) { return false; }
			}
		}
		return true;
	}

	/// @brief 同じ道路の左右を区別する歩道端。side はその道路の A→B 基準。
	struct Port
	{
		int walkNode, edge;
		double angle;
		int side;
	};

	/// @brief 歩道を隅切りに沿ってつなぎ、対角の待機点を一つの横断リンクで直結する。
	template <class AddNode, class LinkCorner, class LinkDiagonal>
	bool connect(const Plan& plan, const Array<Port>& ports, AddNode addNode, LinkCorner linkCorner, LinkDiagonal linkDiagonal)
	{
		if (!plan.separated() || ports.size() != plan.arms.size() * 2) { return false; }
		Array<std::pair<int, int>> ends;
		for (const auto& arm : plan.arms)
		{
			const auto findPort = [&](int side)
			{
				return std::find_if(ports.begin(), ports.end(), [&](const Port& port)
					{ return port.edge == arm.edgeId && port.side == side; });
			};
			const auto left = findPort(arm.atA ? 0 : 1), right = findPort(arm.atA ? 1 : 0);
			if (left == ports.end() || right == ports.end()) { return false; }
			ends.emplace_back(left->walkNode, right->walkNode);
		}
		Array<int> landings;
		for (size_t i = 0; i < plan.corners.size(); ++i)
		{
			const auto& corner = plan.corners[i];
			int previous = ends[i].first;
			for (size_t k = 0; k < corner.path.size(); ++k)
			{
				const int point = addNode(corner.path[k]);
				linkCorner(previous, point);
				if (k == corner.landing) { landings << point; }
				previous = point;
			}
			linkCorner(previous, ends[(i + 1) % ends.size()].second);
		}
		for (const auto& line : plan.diagonals) { linkDiagonal(landings[line.from], landings[line.to]); }
		return true;
	}
}
