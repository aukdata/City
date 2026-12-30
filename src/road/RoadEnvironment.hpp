#pragma once
#include "RoadNetwork.hpp"
#include "../world/World.hpp"

/// @brief 覆工と屋外設備が共有する、中心線からの土被り判定。
namespace RoadEnvironment
{
	inline constexpr double kRoadTunnelCrown = 5.8;
	inline constexpr double kRailTunnelCrown = 6.5;
	inline constexpr double kMinimumCover = 1.0;
	inline constexpr float kSectionStep = 3.0f;

	template<class Heights>
	[[nodiscard]] inline bool coveredAt(const Heights& world, Vec3 position, bool tunnelCandidate,
		double crown = kRoadTunnelCrown)
	{
		return tunnelCandidate && world.sampleHeight(static_cast<float>(position.x),static_cast<float>(position.z))
			- position.y >= crown + kMinimumCover;
	}

	/// @brief 地上の道路と交わる橋端。高架どうしが接続する節点を除く。
	[[nodiscard]] inline bool bridgeEnd(const RoadNetwork& network, int nodeId)
	{
		const auto* node = network.getNode(nodeId);
		if (!node) { return false; }
		for (const auto& link : node->attachments)
		{
			const auto* road = network.getEdge(link.edgeId);
			if (road && !road->useElevation && !road->tunnel && road->hasRoadLanes()) { return true; }
		}
		return false;
	}

	/// @brief 橋が地上の街路と直接つながる区間。わずかな土被りは道路幅に合わせて切り下げる。
	[[nodiscard]] inline bool bridgeApproach(const RoadNetwork& network, const RoadEdge& edge)
	{
		return edge.useElevation && !edge.tunnel && edge.hasRoadLanes()
			&& (bridgeEnd(network, edge.nodeA) || bridgeEnd(network, edge.nodeB));
	}

	/// @brief 両端が屋外でも、短いトンネルを架空線が横切らないよう区間全体を調べる。
	template<class Heights>
	[[nodiscard]] inline bool outdoorSpan(const Heights& world,const CubicBezier& curve,
		float start,float end,bool tunnelCandidate)
	{
		if (!tunnelCandidate) { return true; }
		const int count = Max(1,static_cast<int>(Ceil(Abs(end-start)/kSectionStep)));
		for (int i=0;i<=count;++i)
		{
			if (coveredAt(world,curve.positionAt(Math::Lerp(start,end,static_cast<float>(i)/count)),true)) { return false; }
		}
		return true;
	}
}
