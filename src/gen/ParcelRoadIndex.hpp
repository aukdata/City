#pragma once
#include "GenerationSettings.hpp"
#include "ParcelGeometry.hpp"
#include "../road/RoadNetwork.hpp"
#include "../road/RoadGeometry.hpp"
#include "../road/PierLayout.hpp"
#include "../railway/TrainNetwork.hpp"
#include "../railway/RailwaySite.hpp"
#include "../road/RoadEnvironment.hpp"
#include "../world/World.hpp"
#include "../sim/ParallelJobs.hpp"

/// @brief Canonical road-clearance quads shared by placement and developability diagnostics.
namespace ParcelRoadGeometry
{
	/// @brief 地下線の天端と建物の基礎の間に必要な土被りがあるか。地形不明時は用地を保護する。
	inline bool buriedRail(const World* world, Vec3 point)
	{
		constexpr double kFoundationDepth = 1.5;
		return world && RoadEnvironment::coveredAt(*world,point,true,RoadEnvironment::kRailTunnelCrown+kFoundationDepth);
	}

	template <class Visitor>
	inline void forEachRibbon(const RoadEdge& edge,const CubicBezier& bezier,Visitor&& visit,const World* railTerrain=nullptr)
	{
		constexpr float kSampleLength=4.0f;
		const int count=Max(1,static_cast<int>(Ceil(bezier.totalLength/kSampleLength)));
		Vec2 previousLeft{0,0},previousRight{0,0}; bool hasPrevious=false, previousBuried=false;
		for (int sample=0;sample<=count;++sample)
		{
			const float fraction=static_cast<float>(sample)/count;
			const float arc=bezier.totalLength*fraction;
			const Vec3 position=bezier.positionAt(arc),right3=tangentToRight(bezier.tangentAt(arc));
			const Vec2 right{right3.x,right3.z};
			const auto range=RoadGeometry::structuralRangeAt(edge,fraction);
			if (!range.valid) { hasPrevious=false; continue; }
			const float margin=GenerationSettings::get().parcels_roadMargin;
			const Vec2 center{position.x,position.z};
			const Vec2 leftPoint=center+right*(range.left-margin),rightPoint=center+right*(range.right+margin);
			const bool buried = buriedRail(railTerrain,position);
			if (hasPrevious && !(previousBuried && buried)) { visit(ParcelGeometry::Quad{previousLeft,leftPoint,rightPoint,previousRight}); }
			previousBuried=buried;
			previousLeft=leftPoint; previousRight=rightPoint; hasPrevious=true;
		}
	}
}

/// @brief Spatial index of ground-level road ribbons used to protect every side of a lot.
class ParcelRoadIndex
{
public:
	explicit ParcelRoadIndex(const RoadNetwork& network,bool includeElevated=false,bool includeRailway=true,const World* world=nullptr)
	{
		// 帯の形は道路ごとに独立しているので並列に求め、登録だけを道路の並び順に行う。
		constexpr size_t kBatch=512;
		const auto& edges=network.edges();
		Array<Array<std::pair<int64,ParcelGeometry::Quad>>> batches((edges.size()+kBatch-1)/kBatch);
		ParallelJobs::run(static_cast<int>(batches.size()),[&](int batch)
		{
			for (size_t i=batch*kBatch;i<Min(edges.size(),(batch+1)*kBatch);++i)
			{
				const RoadEdge& edge=edges[i];
				if ((!includeRailway && !edge.hasRoadLanes()) || edge.id < 0 || !edge.isRoadbedBuilt() || (edge.useElevation && !includeElevated)) { continue; }
				const auto bezier = network.getBezier(edge.id);
				if (!bezier || bezier->totalLength < 0.1f) { continue; }
				ParcelRoadGeometry::forEachRibbon(edge,*bezier,[&](const ParcelGeometry::Quad& quad)
				{
					visitBuckets(quad,[&](int64 key) { batches[batch].emplace_back(key,quad); });
				},world && !edge.hasRoadLanes() ? world : nullptr);
			}
		});
		for (const auto& batch : batches) { for (const auto& [key,quad] : batch) { m_buckets[key] << quad; } }
		if (!includeElevated) { return; }
		// 門型の橋脚の柱は床版の外に立つので、建物が重ならないように登録する。
		for (const auto& object : network.objects())
		{
			if (object.id < 0 || object.type != RoadObjectType::Pier || !PierLayout::isPortal(object)) { continue; }
			const auto* edge = network.getEdge(object.parentEdgeId);
			const auto curve = network.getBezier(object.parentEdgeId);
			if (!edge || !curve || (!includeRailway && !edge->hasRoadLanes())) { continue; }
			for (const auto& column : PierLayout::columnsOf(*edge, *curve, object))
			{
				add(ParcelGeometry::footprint({column.position.x, column.position.z}, column.footingHalf, 0));
			}
		}
	}

	/// @brief 街の生成・再配置・検査では、共通道路網の線路と鉄道側の用地に同じ土被り判定を適用する。
	ParcelRoadIndex(const RoadNetwork& roads,const TrainNetwork& trains,const World& world)
		: ParcelRoadIndex(roads,true,true,&world)
	{
		addRailway(trains,&world);
	}

	/// @param world 指定時は、十分な土かぶりのある地下の線路を除く。地下鉄の上には建物が建つ。
	void addRailway(const TrainNetwork& network,const World* world=nullptr)
	{
		for (const auto& site : RailwaySite::footprints(network))
		{
			visitBuckets(site,[&](int64 key) { m_buckets[key] << site; });
		}
		for (const auto& edge : network.edges())
		{
			const auto curve=network.getBezier(edge.id);
			if (!curve) { continue; }
			Vec2 previousLeft{0, 0}, previousRight{0, 0}; bool previousBuried=false;
			const int count=Max(1,static_cast<int>(std::ceil(curve->totalLength/8)));
			for (int i=0;i<=count;++i)
			{
				const float arc=curve->totalLength*i/count;
				const Vec3 point=curve->positionAt(arc),right=tangentToRight(curve->tangentAt(arc));
				const Vec2 left{point.x-right.x*5,point.z-right.z*5},other{point.x+right.x*5,point.z+right.z*5};
				const bool buried=ParcelRoadGeometry::buriedRail(world,point);
				if (i>0 && !(buried && previousBuried))
				{
					const ParcelGeometry::Quad quad{previousLeft,left,other,previousRight};
					visitBuckets(quad,[&](int64 key) { m_buckets[key] << quad; });
				}
				previousLeft=left; previousRight=other; previousBuried=buried;
			}
		}
	}

	[[nodiscard]] bool overlaps(const ParcelGeometry::Quad& footprint) const
	{
		bool collision = false;
		visitBuckets(footprint, [&](int64 key)
		{
			const auto bucket = m_buckets.find(key);
			if (collision || bucket == m_buckets.end())
			{
				return;
			}
			for (const auto& road : bucket->second)
			{
				if (ParcelGeometry::overlaps(footprint, road))
				{
					collision = true;
					return;
				}
			}
		});
		return collision;
	}

	/// @brief Visit the exact registered validator obstacles near a query, without bucket duplicates.
	template <class Visitor>
	void forEachNearby(const RectF& bounds,Visitor&& visitor) const
	{
		Array<ParcelGeometry::Quad> visited;
		const ParcelGeometry::Quad query{bounds.tl(),bounds.tr(),bounds.br(),bounds.bl()};
		visitBuckets(query,[&](int64 key)
		{
			const auto bucket=m_buckets.find(key); if (bucket==m_buckets.end()) { return; }
			for (const auto& quad : bucket->second)
			{
				if (visited.contains(quad)) { continue; }
				visited << quad; visitor(quad);
			}
		});
	}
	/// @brief 生成中に追加した接道面・敷地を同じ空間索引へ登録する。
	void add(const ParcelGeometry::Quad& quad) { visitBuckets(quad,[&](int64 key){m_buckets[key] << quad;}); }

	/// @brief 接道を確保できず撤去した建物だけを索引から外す。同じ形の障害物があれば残す。
	void remove(const ParcelGeometry::Quad& quad)
	{
		visitBuckets(quad,[&](int64 key)
		{
			const auto found=m_buckets.find(key);
			if (found==m_buckets.end()) { return; }
			auto& entries=found->second;
			const auto entry=std::find(entries.begin(),entries.end(),quad);
			if (entry!=entries.end()) { entries.erase(entry); }
		});
	}

private:
	template <class Visitor>
	static void visitBuckets(const ParcelGeometry::Quad& quad, Visitor visitor)
	{
		constexpr double kBucketSize = 64.0;
		double minX = quad[0].x, maxX = minX, minZ = quad[0].y, maxZ = minZ;
		for (const Vec2& point : quad)
		{
			minX = Min(minX, point.x); maxX = Max(maxX, point.x);
			minZ = Min(minZ, point.y); maxZ = Max(maxZ, point.y);
		}
		for (int z = static_cast<int>(Floor(minZ / kBucketSize)); z <= static_cast<int>(Floor(maxZ / kBucketSize)); ++z)
		{
			for (int x = static_cast<int>(Floor(minX / kBucketSize)); x <= static_cast<int>(Floor(maxX / kBucketSize)); ++x)
			{
				const int64 key = static_cast<int64>((static_cast<uint64>(static_cast<uint32>(x)) << 32) | static_cast<uint32>(z));
				visitor(key);
			}
		}
	}
	HashTable<int64, Array<ParcelGeometry::Quad>> m_buckets;
};
