#pragma once
#include "GenerationSettings.hpp"
#include "../world/World.hpp"
#include "../road/RoadNetwork.hpp"
#include "../sim/ParallelJobs.hpp"
#include "../debug/DebugLog.hpp"

/// @brief 同じ設計路面から切土・盛土と橋を区分し、横断勾配に応じた法面で地形へ戻す。
namespace RoadTerrainFit
{
	/// @param highFillEdges 盛土・切土の上限を highFill まで上げる道路（高速道路の IC のランプ・料金所。大きな盛土・切土で地平に下ろす）
	inline int apply(RoadNetwork& roads,World& world,const HashSet<int>& onlyEdges={},const HashSet<int>& highFillEdges={},double highFill=0)
	{
		constexpr double spacing=static_cast<double>(CHUNK_SIZE)/HEIGHT_CELLS;
		constexpr int kLastLine=WORLD_CHUNKS*HEIGHT_CELLS;
		const auto& config=GenerationSettings::get();
		/// 1本の道路を縦断方向に刻んだ点と、その道路が地面を動かしうる格子の範囲。
		struct Strip { Array<Vec3> points; double half=0; int id=-1; bool converted=false, mountain=false; Rect area{0,0,0,0}; };
		Array<const RoadEdge*> edges;
		for (const auto& edge : roads.edges())
		{
			if (edge.id>=0 && !edge.tunnel && (onlyEdges.empty() || onlyEdges.contains(edge.id))) { edges << &edge; }
		}
		constexpr int kEdgesPerTask=64;
		const auto parallelRange=[](size_t count,size_t grain,const auto& body)
		{
			ParallelJobs::run(static_cast<int>((count+grain-1)/grain),[&](int task) { for (size_t i=task*grain;i<Min(count,(task+1)*grain);++i) { body(i); } });
		};
		Array<Strip> strips(edges.size());
		parallelRange(edges.size(),kEdgesPerTask,[&](size_t index)
		{
			const auto& edge=*edges[index];
			const auto curve=roads.getBezier(edge.id);
			if (!curve) { return; }
			const int count=Max(2,static_cast<int>(std::ceil(curve->totalLength/6)));
			bool fits=true;
			// 同じ国道でも平野では通常の路床幅を保つ。谷沿いか、道路を横断する高低差が大きな区間だけ片切り片盛りにする。
			bool mountain=false;
			if (edge.designGrade && edge.roadType==RoadType::Arterial && !edge.leveeRoad)
			{
				const Vec3 center=curve->evaluate(.5f);
				const Vec3 side=tangentToRight(curve->tangent(.5f))*config.network_mountainRoadSideSample;
				const auto height=[&](Vec3 p) { return world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z)); };
				const auto river=world.rivers().nearest(center.xz(),config.network_mountainRouteBankOffset+65.);
				mountain=Abs(height(center+side)-height(center-side))>config.network_mountainRoadRelief
					|| (river.reach>=0 && !RiverNetwork::leveed(world.rivers().reaches[river.reach])
						&& Max(height(center+side),height(center-side))>center.y+3.);
			}
			const double maximumFill=highFillEdges.contains(edge.id) ? Max(highFill,config.roads_maximumFill) : config.roads_maximumFill;
			// IC のランプ・料金所は切土も同じ深さまで許す（丘を浅いトンネルで抜けず、切通しにする）。
			const double maximumCut=highFillEdges.contains(edge.id) ? Max(highFill,config.roads_maximumCut) : config.roads_maximumCut;
			if (edge.useElevation)
			{
				for (int i=0;i<=count && fits;++i)
				{
					const Vec3 point=curve->evaluate(static_cast<float>(i)/count),right=tangentToRight(curve->tangent(static_cast<float>(i)/count));
					for (const int side : {-1,0,1})
					{
						const Vec3 sample=point+right*(edge.totalWidth()*.5*side);
						const double terrain=world.sampleHeight(static_cast<float>(sample.x),static_cast<float>(sample.z));
						// 山側の路肩で必要な余分な切土は擁壁で受ける。谷側は水面を避け、深い谷は橋のまま残す。
						const bool shoulder = mountain && side != 0;
						fits &= point.y-terrain <= maximumFill + (shoulder ? 3. : 0.)
							&& terrain-point.y <= maximumCut + (shoulder ? 5. : 0.)
							&& terrain > world.waterPlanningHeight(sample.x,sample.z) + config.crossings_earthworkWaterMargin;
						if (fits)
						{
							const auto river = world.rivers().nearest({sample.x,sample.z},RiverNetwork::kLeveeInnerToe);
							const bool managed=river.reach>=0 && RiverNetwork::leveed(world.rivers().reaches[river.reach]);
							if (managed || (mountain && river.reach>=0))
							{
								const double setback=managed
									? RiverNetwork::kLeveeInnerToe : Min(8.,river.halfWidth*.5);
								if (river.distance < river.halfWidth + setback) { fits=false; }
							}
						}
					}
				}
				if (!fits) { return; }
			}
			auto& strip=strips[index];
			strip.id=edge.id;strip.converted=edge.useElevation;strip.mountain=mountain;strip.half=edge.totalWidth()*.5;
			const double radius=strip.half+64;
			int left=kLastLine,top=kLastLine,right=0,bottom=0;
			for (int i=0;i<=count;++i)
			{
				Vec3 point=curve->evaluate(static_cast<float>(i)/count);
				if (!edge.usesDesignHeight()) { point.y=world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.z)); }
				left=Min(left,Max(0,static_cast<int>((point.x-radius)/spacing)));right=Max(right,Min(kLastLine,static_cast<int>((point.x+radius)/spacing)+1));
				top=Min(top,Max(0,static_cast<int>((point.z-radius)/spacing)));bottom=Max(bottom,Min(kLastLine,static_cast<int>((point.z+radius)/spacing)+1));
				strip.points << point;
			}
			strip.area=Rect{left,top,right-left+1,bottom-top+1};
		});
		HashSet<int> converted;
		// 格子を帯に分け、帯ごとに並列で決める。どの点も最も近い道路に合わせ、同じ近さなら先の道路を優先する。
		constexpr int kBandLines=32,kBands=kLastLine/kBandLines+1;
		Array<Array<int>> bandStrips(kBands);
		for (size_t index=0;index<strips.size();++index)
		{
			const auto& strip=strips[index];
			if (strip.id<0) { continue; }
			if (strip.converted) { converted.insert(strip.id); }
			for (int band=strip.area.y/kBandLines;band<=(strip.area.y+strip.area.h-1)/kBandLines;++band) { bandStrips[band] << static_cast<int>(index); }
		}
		Array<Array<World::GridHeight>> bandHeights(kBands);
		struct Extent { double cut=0,fill=0; };
		Array<Extent> bandExtents(kBands);
		ParallelJobs::run(kBands,[&](int band)
		{
			if (bandStrips[band].isEmpty()) { return; }
			const int firstLine=band*kBandLines,lastLine=Min(kLastLine,firstLine+kBandLines-1);
			int left=kLastLine,right=0;
			for (const int index : bandStrips[band]) { const Rect& area=strips[index].area;left=Min(left,area.x);right=Max(right,area.x+area.w-1); }
			const int width=right-left+1;
			enum class Ground : uint8 { Unknown,Wet,Dry };
			struct Cell { double terrain=0,height=0,distance=1e30; Ground ground=Ground::Unknown; };
			Array<Cell> cells(static_cast<size_t>(width)*(lastLine-firstLine+1));
			for (const int index : bandStrips[band])
			{
				const auto& strip=strips[index]; const double half=strip.half,radius=half+64;
				for (const Vec3& point : strip.points)
				{
					for (int z=Max(firstLine,static_cast<int>((point.z-radius)/spacing));z<=Min(lastLine,static_cast<int>((point.z+radius)/spacing)+1);++z)
					{
						for (int x=Max(0,static_cast<int>((point.x-radius)/spacing));x<=Min(kLastLine,static_cast<int>((point.x+radius)/spacing)+1);++x)
						{
							const Vec2 sample{x*spacing,z*spacing}; const double distance=sample.distanceFrom({point.x,point.z});
							auto& cell=cells[static_cast<size_t>(z-firstLine)*width+(x-left)];
							if (distance>=radius || distance>=cell.distance) { continue; }
							if (cell.ground==Ground::Unknown)
							{
								cell.terrain=world.sampleHeight(static_cast<float>(sample.x),static_cast<float>(sample.y));
								cell.ground=cell.terrain>world.waterPlanningHeight(sample.x,sample.y)+config.crossings_earthworkWaterMargin ? Ground::Dry : Ground::Wet;
							}
							if (cell.ground==Ground::Wet) { continue; }
							// One grid margin keeps interpolation flat across a narrow road; outside it the slope is bounded.
							const double relief=Max(0.0,distance-half-spacing)*config.crossings_earthworkSlope;
							// 山道でさらに16m平らにすると切土が消える。山側は擁壁から斜面を立ち上げ、谷側は盛土にする。
							const double cut = strip.mountain ? 1.2 + Max(0.,distance-half)*.95 : relief;
							const double fill = strip.mountain ? Max(0.,distance-half)*config.crossings_earthworkSlope : relief;
							cell.height=Clamp(cell.terrain,point.y-fill,point.y+cut);cell.distance=distance;
						}
					}
				}
			}
			for (int z=firstLine;z<=lastLine;++z) { for (int x=left;x<=right;++x)
			{
				auto& cell=cells[static_cast<size_t>(z-firstLine)*width+(x-left)];
				if (cell.distance>=1e30 || Abs(cell.height-cell.terrain)<.001) { continue; }
				// 山道の盛土を水際まで一律に延ばすと、最後の一列だけが川を塞ぎ、斜めの沢に鋸歯状の岸ができる。
				// 水際に接する格子の盛土を避け、次の格子で計画高に戻す。切土と堤防道路は計画高を保つ。
				constexpr double transition = 2 * spacing;
				const auto river = world.rivers().nearest({x*spacing,z*spacing},transition);
				if (cell.height > cell.terrain && river.reach >= 0)
				{
					// 堤防では橋の取り付け盛土を川表の法尻で止める。高水敷の奥から徐々にすり付ける。
					const bool managed=RiverNetwork::leveed(world.rivers().reaches[river.reach]);
					const double begin=managed ? RiverNetwork::kBenchStart : spacing;
					const double end=managed ? RiverNetwork::kLeveeInnerToe : transition;
					const double t = Clamp((river.distance - river.halfWidth - begin) / (end - begin), 0., 1.);
					cell.height = Math::Lerp(cell.terrain, cell.height, t*t*(3-2*t));
					if (Abs(cell.height-cell.terrain)<.001) { continue; }
				}
				bandExtents[band].cut=Max(bandExtents[band].cut,cell.terrain-cell.height);bandExtents[band].fill=Max(bandExtents[band].fill,cell.height-cell.terrain);
				bandHeights[band] << World::GridHeight{x,z,static_cast<float>(cell.height)};
			} }
		});
		double cut=0,fill=0; Array<World::GridHeight> heights;
		for (int band=0;band<kBands;++band) { cut=Max(cut,bandExtents[band].cut);fill=Max(fill,bandExtents[band].fill);heights.append(bandHeights[band]); }
		const int changed=static_cast<int>(heights.size());
		world.setGridHeights(heights);
		for (const int id : converted)
		{
			roads.getEdge(id)->useElevation=false;
			Array<int> piers;
			for (const auto& object : roads.objects()) { if (object.id>=0 && object.parentEdgeId==id && object.type==RoadObjectType::Pier) { piers<<object.id; } }
			for (const int pier : piers) { roads.removeObject(pier); }
		}
		if (onlyEdges.empty())
		{
			for (const auto& route : roads.routes())
			{
				if (route.id < 0 || route.kind != RoadRouteKind::NationalRoute || route.number == 0) { continue; }
				double earth=0,bridge=0,tunnel=0;
				for (const int id : route.edgeIds)
				{
					const auto* edge = roads.getEdge(id);
					if (!edge) { continue; }
					(edge->tunnel ? tunnel : edge->useElevation ? bridge : earth) += edge->length;
				}
				DBG_LOG(U"[NationalRoadEarthworks] route={} earth={:.0f}m bridge={:.0f}m tunnel={:.0f}m"_fmt(route.number,earth,bridge,tunnel));
			}
		}
		const auto& nodes=roads.nodes();
		parallelRange(nodes.size(),512,[&](size_t index)
		{
			const auto& value=nodes[index];
			if (value.id<0) { return; }
			bool ground=true;
			for (const auto& attachment : value.attachments) { const auto* edge=roads.getEdge(attachment.edgeId); ground&=edge && !edge->usesDesignHeight(); }
			if (ground) { roads.getNode(value.id)->position.y=world.sampleHeight(static_cast<float>(value.position.x),static_cast<float>(value.position.z)); }
		});
		ParallelJobs::run(WORLD_CHUNKS,[&](int z) { for (int x=0;x<WORLD_CHUNKS;++x) { if (auto* chunk=world.getChunk({x,z});chunk && chunk->meshDirty) { chunk->updateHeightBounds(); } } });
		DBG_LOG(U"[RoadEarthworks] groundedEdges={} adjustedVertices={} maxCut={:.2f} maxFill={:.2f} slope=1:1.5"_fmt(converted.size(),changed,cut,fill));
		return static_cast<int>(converted.size());
	}
}
