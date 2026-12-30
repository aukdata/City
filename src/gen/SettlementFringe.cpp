#include "GenerationSettings.hpp"
#include "SettlementFringe.hpp"
#include "StationAccess.hpp"
#include "StreetProfile.hpp"
#include "../debug/DebugLog.hpp"

namespace SettlementFringe
{
	namespace
	{



		Vec2 horizontal(Vec3 point) { return {point.x,point.z}; }

		bool fitsTerrain(const World& world, Line line, const auto& isFarmland)
		{
			const int steps=Max(2,static_cast<int>(Ceil(line.length()/GenerationSettings::get().fringe_terrainStep)));
			double previous=world.sampleHeight(static_cast<float>(line.begin.x),static_cast<float>(line.begin.y));
			for (int step=0;step<=steps;++step)
			{
				const Vec2 point=line.begin.lerp(line.end,static_cast<double>(step)/steps);
				const double height=world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y));
				if (point.x<0 || point.y<0 || point.x>=WORLD_SIZE || point.y>=WORLD_SIZE
					|| isFarmland(point) || std::isfinite(world.rivers().leveeRoadFloor(point))
					|| height<world.waterPlanningHeight(point.x,point.y)+GenerationSettings::get().fringe_waterFreeboard
					|| Abs(height-previous)>line.length()/steps*GenerationSettings::get().fringe_maximumGrade) { return false; }
				previous=height;
			}
			return true;
		}

		/// @brief 未分割の交差や近接した平行道路を作らない。共有する始終点だけを許す。
		bool clearOfRoads(const RoadNetwork& network, Line proposed, int startNode, int endNode)
		{
			// 計画した道に近づき得ない道は、曲線を作る前に外接矩形で除く。
			const double reach=GenerationSettings::get().fringe_roadClearance+1;
			const RectF nearby=RectF::FromPoints(proposed.begin,proposed.end).stretched(reach);
			for (const auto& edge : network.edges())
			{
				if (edge.id<0) { continue; }
				const RectF bounds=network.getControlBounds(edge);
				if (bounds.x>nearby.x+nearby.w || bounds.x+bounds.w<nearby.x || bounds.y>nearby.y+nearby.h || bounds.y+bounds.h<nearby.y) { continue; }
				const auto curve=network.getBezier(edge.id);
				if (!curve) { continue; }
				const int steps=Max(2,static_cast<int>(Ceil(curve->totalLength/GenerationSettings::get().fringe_terrainStep)));
				for (int step=0;step<=steps;++step)
				{
					const Vec2 point=horizontal(curve->positionAt(curve->totalLength*step/steps));
					const bool sharedStart=edge.nodeA==startNode || edge.nodeB==startNode;
					const bool sharedEnd=edge.nodeA==endNode || edge.nodeB==endNode;
					if ((sharedStart && point.distanceFrom(proposed.begin)<GenerationSettings::get().fringe_sharedNodeRadius)
						|| (sharedEnd && point.distanceFrom(proposed.end)<GenerationSettings::get().fringe_sharedNodeRadius)) { continue; }
					const Vec2 span=proposed.end-proposed.begin;
					const double t=Clamp((point-proposed.begin).dot(span)/span.lengthSq(),0.0,1.0);
					if (point.distanceFrom(proposed.begin+span*t)<GenerationSettings::get().fringe_roadClearance) { return false; }
				}
			}
			return true;
		}
	}

	void generate(MapGenerator::Settlement& settlement, const World& world, RoadNetwork& network)
	{
		auto& plan=settlement.plan;
		if (plan.origin==UrbanMorphology::Origin::Rural) { return; }
		plan.fringeStreets.clear();
		const auto local=[&](Vec2 point)
		{
			const Vec2 delta=point-settlement.center;
			return Vec2{delta.dot(settlement.gridAxisX),delta.dot(settlement.gridAxisZ)};
		};
		const auto global=[&](Vec2 point)
		{
			return settlement.center+settlement.gridAxisX*point.x+settlement.gridAxisZ*point.y;
		};
		const auto record=[&](Vec2 a,Vec2 b) { plan.fringeStreets << Line{local(a),local(b)}; };
		const auto position=[&](Vec2 point)
		{
			return Vec3{point.x,world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y)),point.y};
		};
		// Existing regional streets carry ribbon development beyond the old town limit.
		const double kRibbonDepth=plan.scale==0 ? GenerationSettings::get().fringe_cityRibbonDepth : GenerationSettings::get().fringe_townRibbonDepth;
		for (const auto& edge : network.edges())
		{
			if (edge.id<0 || edge.useElevation || edge.roadType!=RoadType::Arterial) { continue; }
			const auto curve=network.getBezier(edge.id);
			if (!curve) { continue; }
			const int steps=Max(1,static_cast<int>(Ceil(curve->totalLength/GenerationSettings::get().fringe_ribbonSampleStep)));
			for (int step=0;step<steps;++step)
			{
				const Vec2 a=horizontal(curve->positionAt(curve->totalLength*step/steps));
				const Vec2 b=horizontal(curve->positionAt(curve->totalLength*(step+1)/steps));
				const Vec2 middle=local((a+b)*.5);
				if (!UrbanMorphology::inCore(plan,middle,GenerationSettings::get().fringe_coreMargin) && UrbanMorphology::inCore(plan,middle,kRibbonDepth)) { record(a,b); }
			}
		}
		if (plan.frontageRoads) { return; }
		const auto isGroundStreet = [&](const EdgeAttachment& attachment)
		{
			const auto* road = network.getEdge(attachment.edgeId);
			return road && StationAccess::isStreet(*road) && !road->useElevation && !road->tunnel;
		};
		const auto isFarmland = [&](Vec2 point)
		{
			return plan.footprint.at(local(point)) == UrbanMorphology::Footprint::Use::Farm;
		};
		const size_t approachCount = plan.fringeStreets.size();
		const auto nearApproach = [&](Vec2 point)
		{
			for (size_t i = 0; i < approachCount; ++i)
			{
				if (Geometry2D::Distance(point, plan.fringeStreets[i]) < 220) { return true; }
			}
			return false;
		};
		int neighborhoods=0;
		for (int side=0;side<4;++side)
		{
			const bool alongX=side<2;
			const double sign=side%2==0 ? -1.0 : 1.0;
			const Vec2 outward=alongX ? Vec2{0,sign} : Vec2{sign,0};
			const Vec2 along=alongX ? Vec2{1,0} : Vec2{0,1};
			const double extent=alongX ? plan.halfExtent.y : plan.halfExtent.x;
			Array<std::pair<double,int>> anchors;
			for (const auto& node : network.nodes())
			{
				if (node.id<0 || node.attachments.isEmpty()) { continue; }
				const Vec2 point=local(horizontal(node.position));
				// 自然発生的な町の街路は列ごとに最大9mずれる（DistrictRoads）。内側の格子とは40m以上離れているので取り違えない。
				constexpr double kFrameTolerance = 9.5;
				// 距離格子の外では端の値が続く。矩形の端では交差点自体が市街地かを調べる。
				const bool onFrame = Abs(point.dot(outward) - extent) < kFrameTolerance;
				constexpr double kOutlineReach = 60;
				const bool edge = onFrame
					? plan.footprint.empty() || plan.footprint.builtDistance(point) >= 0
					: !plan.footprint.empty() && point.dot(outward) > 0 && plan.footprint.outlineDistance(point) > -kOutlineReach
						&& plan.footprint.outlineDistance(point + outward * kOutlineReach) < 0
						&& plan.footprint.outlineDistance(point + outward * (kOutlineReach * 2.5)) < -kOutlineReach;
				if (edge && Abs(point.dot(along)) < (alongX ? plan.halfExtent.x : plan.halfExtent.y) - GenerationSettings::get().fringe_cornerMargin
					&& node.attachments.any(isGroundStreet))
				{
					anchors << std::make_pair(point.dot(along),node.id);
				}
			}
			anchors.sort_by([](const auto& a,const auto& b) { return a.first<b.first; });
			if (!plan.footprint.empty())
			{
				// 同じ列に縁が2か所あるときは、外側の交差点だけを使う。
				Array<std::pair<double,int>> outermost;
				for (const auto& anchor : anchors)
				{
					const auto reach=[&](int id) { return local(horizontal(network.getNode(id)->position)).dot(outward); };
					if (outermost.isEmpty() || anchor.first-outermost.back().first>20) { outermost << anchor; }
					else if (reach(anchor.second)>reach(outermost.back().second)) { outermost.back()=anchor; }
				}
				anchors=std::move(outermost);
			}
			const bool city = plan.structure != UrbanStructure::Type::None;
			for (size_t index=0;index+2<anchors.size();index+=GenerationSettings::get().fringe_anchorStride)
			{
				int first=anchors[index].second,last=anchors[index+2].second;
				const uint64 salt=UrbanMorphology::mix(plan.salt+side*137+index*71);
				// Fewer streets continue into each outer belt; the spaces between them remain countryside.
				int tiers=plan.scale==0 ? (salt%GenerationSettings::get().fringe_cityShallowPeriod==0 ? 1 : (salt%GenerationSettings::get().fringe_cityDeepPeriod==0 ? GenerationSettings::get().fringe_cityMaximumTiers : GenerationSettings::get().fringe_normalTiers)) : (salt%GenerationSettings::get().fringe_townShallowPeriod==0 ? 1 : GenerationSettings::get().fringe_normalTiers);
				// 街道の近くは数街区の奥までまとまって宅地化し、間の耕地には道路の列を延ばさない。
				if (city)
				{
					const Vec2 startAnchor = local(horizontal(network.getNode(first)->position));
					const Vec2 endAnchor = local(horizontal(network.getNode(last)->position));
					const Vec2 middle = startAnchor.lerp(endAnchor, .5);
					const bool arterial = nearApproach(middle + outward * 150);
					const double growth = UrbanMorphology::patchValue(plan, middle, 420, 0x46524E47ULL);
					if (startAnchor.distanceFrom(endAnchor) > 360 || (!arterial && growth < .32)) { continue; }
					if (!arterial && growth < .72) { tiers = 1; }
				}
				for (int tier=0;tier<tiers;++tier)
				{
					const double depth=(GenerationSettings::get().fringe_baseDepth+static_cast<double>((salt>>(tier*4))%4)*GenerationSettings::get().fringe_depthVariation+tier*GenerationSettings::get().fringe_tierDepthIncrement)*(plan.scale==0 ? 1.0 : GenerationSettings::get().fringe_townDepthScale);
					double skew=tier==0 ? static_cast<double>((salt>>16)%GenerationSettings::get().fringe_skewSteps)-GenerationSettings::get().fringe_skewOffset : 0;
					const Vec2 a=local(horizontal(network.getNode(first)->position));
					const Vec2 b=local(horizontal(network.getNode(last)->position));
					const double increment = GenerationSettings::get().fringe_secondLegDepthIncrement;
					double left = depth, right = depth + increment;
					if (city)
					{
						const uint64 bend = UrbanMorphology::mix(salt + tier);
						skew = (static_cast<double>(bend % 101) - 50) * .006 * depth;
						left *= .55 + ((bend >> 8) % 50) * .01;
						right = left + Clamp((static_cast<double>((bend >> 16) % 121) - 60),
							-left * .32, left * .32);
					}
					const Array<Vec2> points{global(a),global(a+outward*left+along*skew),
						global(b+outward*right+along*skew),global(b)};
					bool accepted=true;
					for (size_t piece=1;piece<points.size();++piece)
					{
						const Line line{points[piece-1],points[piece]};
						accepted &= fitsTerrain(world, line, isFarmland) && clearOfRoads(network,line,piece==1 ? first : -1,piece==3 ? last : -1);
					}
					if (!accepted) { break; }
					Array<int> nodes{first,network.addNode(position(points[1]),NodeType::Joint),
						network.addNode(position(points[2]),NodeType::Joint),last};
					for (size_t piece=1;piece<points.size();++piece)
					{
						const Vec3 begin=position(points[piece-1]),end=position(points[piece]);
						if (const auto id=network.addEdge(nodes[piece-1],nodes[piece],begin.lerp(end,1.0/3),begin.lerp(end,2.0/3),RoadType::LocalRoad,2))
						{
							GeneratedStreet::apply(*network.getEdge(*id),GeneratedStreet::describe(GeneratedStreet::Role::Local));
							record(points[piece-1],points[piece]);
						}
					}
					first=nodes[1]; last=nodes[2];
					++neighborhoods;
				}
			}
		}
		DBG_LOG(U"[SettlementFringe] neighborhoods={} frontageSegments={}"_fmt(neighborhoods,plan.fringeStreets.size()));
	}
}
