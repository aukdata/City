#include "TransportLandscape.hpp"
#include "../world/ServiceArea.hpp"
#include "../gen/ExpresswayCrossSection.hpp"
#include "MountainRoadGeometry.hpp"
#include "../world/World.hpp"
#include "../road/RoadEnvironment.hpp"

Array<ParcelGeometry::Quad> TransportLandscape::footprints(const TrainNetwork& railway,const RoadNetwork& roads,const World& world)
{
	auto result=RailwaySite::landscapeFootprints(railway,world);
	for (const auto& object : roads.objects())
	{
		if (object.id<0 || (object.type!=RoadObjectType::ServiceArea && object.type!=RoadObjectType::TollGate)) { continue; }
		const auto* road=roads.getEdge(object.parentEdgeId);
		if (!road) { continue; }
		const auto curve=roads.getBezier(road->id);
		if (!curve) { continue; }
		if (object.type==RoadObjectType::TollGate)
		{
			using Toll=ExpresswayCrossSection::TollPlazaLayout;
			const auto& layout=Toll::get();
			const Vec2 axis=curve->tangentAt(object.arcPos).xz().normalized();
			const Vec3 right{axis.y,0,-axis.x};
			const RailwaySite::Frame frame{curve->positionAt(object.arcPos)+right*object.lateralOffset,{axis.x,0,axis.y},right};
			result<<RailwaySite::rectangle(frame,layout.left-Toll::kCanopyEave,layout.right+Toll::kCanopyEave,
				-Toll::kExitUpstream-1.,Toll::kEntranceUpstream+1.);
			// 出口側の事務所・駐車場の基壇。
			result<<RailwaySite::rectangle(frame,layout.left-Toll::kOuterShoulder-26.,layout.left,
				Toll::kExitDownstream-16.,Toll::kExitDownstream+30.);
			continue;
		}
		if (const auto a=ServiceArea::layout(*road,*curve,object,world))
		{
			const RailwaySite::Frame frame{a->center,a->along,-a->left};
			// すり付け外側の林は残す。施設の舗装外周と同じ形で樹木を除外。
			for (double x=-a->gate();x<a->gate();x+=6.)
			{
				const double end=Min(x+6.,a->gate());
				result<<RailwaySite::rectangle(frame,-Max(a->boundary(x),a->boundary(end))-1.,0.,x,end);
			}
			result<<RailwaySite::rectangle(frame,-a->door-14.,-a->walk,-a->shopWidth*.5-2,a->shopWidth*.5+2);
		}
	}
	for (const auto& edge : roads.edges())
	{
		if (edge.id>=0 && (!edge.routeIds.isEmpty() || edge.designGrade) && !edge.useElevation && !edge.tunnel)
		{
			if (const auto curve=roads.getBezier(edge.id))
			{
				if (const auto site=MountainRoadGeometry::trailhead(roads,world,edge,*curve))
				{
					const float arc=site->atEnd ? curve->totalLength : 0.f;
					const Vec3 across=tangentToRight(curve->tangentAt(arc))*(site->atEnd ? 1. : -1.);
					const RailwaySite::Frame frame{curve->positionAt(arc),{-across.z,0,across.x},across};
					const double outer=site->side*(site->atEnd ? 1. : -1.)*(edge.totalWidth()*.5+5.);
					if (site->side) { result << RailwaySite::rectangle(frame,Min(0.,outer),Max(0.,outer),-21,2); }
					if (site->pathLength>0) { result << RailwaySite::rectangle(frame,-3,3,0,site->pathLength); }
				}
			}
		}
		// Ground roads already supply their complete roadbed footprint through terrain cutting.
		if (edge.id<0 || !edge.hasRoadLanes() || !edge.isRoadbedBuilt() || (!edge.useElevation && !edge.tunnel)) { continue; }
		const auto curve=roads.getBezier(edge.id);if (!curve) { continue; }
		const int count=Max(1,static_cast<int>(Ceil(curve->totalLength/8)));
		for (int i=0;i<count;++i)
		{
			const Vec3 a=curve->positionAt(curve->totalLength*i/count),b=curve->positionAt(curve->totalLength*(i+1)/count);
			if (RoadEnvironment::coveredAt(world,(a+b)*.5,true,RoadEnvironment::kRoadTunnelCrown)) { continue; }
			Vec3 along=b-a;along.y=0;const double length=along.length();if (length<.01) { continue; }along/=length;
			result<<RailwaySite::rectangle({a,along,{along.z,0,-along.x}},-edge.totalWidth()*.5-.5,edge.totalWidth()*.5+.5,-.5,length+.5);
		}
	}
	return result;
}
