#pragma once
#include "../world/World.hpp"
#include "../road/RoadNetwork.hpp"
#include "DebugLog.hpp"
#include <bit>

/// @brief 生成した街の内容を短い数値にまとめる。高速化の前後で、同じシードから同じ街ができることの確認に使う。
namespace WorldDigest
{
	class Hasher
	{
	public:
		void add(uint64 value) { m_value=(m_value^value)*0x9E3779B97F4A7C15ULL;m_value^=m_value>>29; }
		void add(double value) { add(std::bit_cast<uint64>(value)); }
		void add(Vec2 value) { add(value.x);add(value.y); }
		void add(Vec3 value) { add(value.x);add(value.y);add(value.z); }
		uint64 value() const { return m_value; }
	private:
		uint64 m_value=0xCBF29CE484222325ULL;
	};

	inline void print(const World& world,const RoadNetwork& roads)
	{
		Hasher heights,buildings,patches,nodes,edges,connections,signs;
		for (int z=0;z<WORLD_CHUNKS;++z) { for (int x=0;x<WORLD_CHUNKS;++x)
		{
			const auto* chunk=world.getChunk({x,z}); if (!chunk) { continue; }
			for (const float height : chunk->heightMap) { heights.add(static_cast<double>(height)); }
			for (const auto& building : chunk->buildingGrid)
			{
				buildings.add(static_cast<uint64>(building.type));
				if (building.type==BuildingType::None) { continue; }
				buildings.add(Vec3{building.offsetX,building.offsetZ,building.angle});buildings.add(static_cast<uint64>(building.edgeId));
			}
			for (const auto& patch : chunk->landPatches)
			{
				patches.add(static_cast<uint64>(patch.type));patches.add(static_cast<uint64>(patch.materialVariant));
				for (const Vec2 point : patch.polygon) { patches.add(point); }
			}
		} }
		for (const auto& node : roads.nodes())
		{
			nodes.add(static_cast<uint64>(node.id)); if (node.id<0) { continue; }
			nodes.add(node.position);nodes.add(static_cast<uint64>(node.type));
			for (const auto& connection : node.laneConnections)
			{
				connections.add(static_cast<uint64>(connection.fromEdgeId)<<32|static_cast<uint32>(connection.toEdgeId));
				connections.add(static_cast<uint64>(connection.fromLaneIndex)<<32|static_cast<uint32>(connection.toLaneIndex));
				for (const Vec3 point : {connection.path.p0,connection.path.p1,connection.path.p2,connection.path.p3}) { connections.add(point); }
			}
		}
		for (const auto& edge : roads.edges())
		{
			edges.add(static_cast<uint64>(edge.id)); if (edge.id<0) { continue; }
			edges.add(edge.ctrlA);edges.add(edge.ctrlB);edges.add(static_cast<uint64>(edge.nodeA)<<32|static_cast<uint32>(edge.nodeB));
			edges.add(static_cast<uint64>(edge.lanes.size()));edges.add(static_cast<double>(edge.length));edges.add(static_cast<double>(edge.totalWidth()));
			edges.add(static_cast<double>(edge.cutoffA));edges.add(static_cast<double>(edge.cutoffB));edges.add(static_cast<uint64>(edge.useElevation));
		}
		for (const auto& sign : roads.guideSigns())
		{
			signs.add(static_cast<uint64>(sign.id)); if (sign.id<0) { continue; }
			signs.add(static_cast<uint64>(sign.parentEdgeId));signs.add(static_cast<double>(sign.arcOffset));signs.add(static_cast<double>(sign.lateralOffset));signs.add(static_cast<uint64>(sign.elements.size()));
		}
		DBG_LOG(U"[WorldDigest] heights={:016X} buildings={:016X} patches={:016X} nodes={:016X} edges={:016X} connections={:016X} guideSigns={:016X}"_fmt(
			heights.value(),buildings.value(),patches.value(),nodes.value(),edges.value(),connections.value(),signs.value()));
	}
}
