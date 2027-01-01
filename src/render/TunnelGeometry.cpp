#include "TunnelGeometry.hpp"
#include "../road/RoadGeometry.hpp"
#include "../road/RoadNetwork.hpp"
#include "../railway/RailwaySite.hpp"
#include "../debug/DebugLog.hpp"

namespace
{
	constexpr double kCutOverlap = .25;
	constexpr double kCutClearance = .08;
	constexpr double kMaintenanceWidth = .7;
	constexpr double kStationTaper = 50;
	constexpr double kStationReach = RailwaySite::kPlatformLength + 10 + kStationTaper;

	/// @brief ホームを分割した接続点を通り、分岐・他駅・車庫線では止める。
	const RoadEdge* continuation(const TrainNetwork& railway, const TrackNode& node, int previous)
	{
		if (node.type == TrackNodeType::Station || node.edgeIds.size() != 2) { return nullptr; }
		const auto* next = railway.getEdge(node.edgeIds[0] == previous ? node.edgeIds[1] : node.edgeIds[0]);
		if (!next || next->depotTrack || next->hasRoadLanes() || next->length < .01f) { return nullptr; }
		return next;
	}

	/// @brief 線数の変わる継ぎ目では両側のホームが外側を共有する。駅全体で最大の路盤幅を使う。
	double stationWidth(const TrainNetwork& railway, const TrackNode& station)
	{
		double width = 0;
		for (const int id : station.edgeIds)
		{
			const auto* edge = railway.getEdge(id);
			if (!edge || edge->depotTrack || edge->hasRoadLanes()) { continue; }
			int at = station.id;
			double distance = 0;
			while (edge && distance < RailwaySite::kPlatformLength - .01)
			{
				width = Max(width, static_cast<double>(edge->totalWidth()));
				distance += edge->length;
				at = edge->nodeA == at ? edge->nodeB : edge->nodeA;
				const auto* node = railway.getNode(at);
				if (!node) { break; }
				edge = continuation(railway, *node, edge->id);
			}
		}
		return width;
	}

	/// @brief 各端点から最寄りの地下駅までの弧長と、その駅のホーム部の路盤幅。
	struct StationApproach
	{
		double distance = Math::Inf;
		double width = 0;
	};

	StationApproach stationApproach(const TrainNetwork& railway, const RoadEdge& edge, int at)
	{
		if (edge.depotTrack) { return {}; }
		int previous = edge.id;
		double distance = 0;
		while (distance < kStationReach)
		{
			const auto* node = railway.getNode(at);
			if (!node) { break; }
			if (node->type == TrackNodeType::Station && node->stationKind == StationKind::Underground)
			{
				return {distance, stationWidth(railway, *node)};
			}
			const auto* next = continuation(railway, *node, previous);
			if (!next || next->id == edge.id) { break; }
			distance += next->length;
			previous = next->id;
			at = next->nodeA == at ? next->nodeB : next->nodeA;
		}
		return {};
	}

	/// @brief Float3メッシュから平面を逆算せず、倍精度の断面と縦断勾配から切削平面を作る。
	Array<MeshBoolean::HalfSpace> excavationPlanes(Vec3 start,Vec3 end,double half,double crown,bool covered, double floorDepth)
	{
		const Vec3 delta=end-start;
		const double length=Vec2{delta.x,delta.z}.length();
		const Vec3 along{delta.x/length,0,delta.z/length},right{along.z,0,-along.x};
		const double grade=delta.y/length;
		Array<Vec2> section{{-half,-floorDepth},{half,-floorDepth}};
		if (covered)
		{
			for (int i=0;i<=TunnelGeometry::kArchSegments;++i)
			{
				const double angle=i*Math::Pi/TunnelGeometry::kArchSegments;
				section<<Vec2{Cos(angle)*half,2.2+Sin(angle)*(crown-2.2)};
			}
		}
		else { section<<Vec2{half,1000}<<Vec2{-half,1000}; }
		Array<MeshBoolean::HalfSpace> result{{-along,-along.dot(start)},{along,along.dot(end)}};
		for (size_t i=0;i<section.size();++i)
		{
			const Vec2 point=section[i],edge=section[(i+1)%section.size()]-point;
			const Vec2 outward{edge.y,-edge.x};
			const Vec3 normal=(right*outward.x+Vec3{0,outward.y,0}-along*(outward.y*grade)).normalized();
			result<<MeshBoolean::HalfSpace{normal,normal.dot(start+right*point.x+Vec3{0,point.y,0})};
		}
		return result;
	}

	/// @brief 路面の横移動と拡幅に追随する断面。基準線と構造幅の中央は一致しない場合がある。
	struct Profile
	{
		Vec3 center;
		double half;
	};

	Profile roadProfile(const RoadEdge& edge, const CubicBezier& curve, float arc)
	{
		const auto [left, right] = edge.structuralSpanAt(arc / curve.totalLength);
		return { curve.positionAt(arc) + tangentToRight(curve.tangentAt(arc)) * ((left + right) * .5),
			(right - left) * .5 + kMaintenanceWidth };
	}

	/// @brief 地形の切削と隣接する覆工の開口に同じ勾配付きの断面を使う。
	TunnelGeometry::Opening passage(Vec3 a, Vec3 b, double half, double crown, bool enclosed, double floorDepth = .5)
	{
		TunnelGeometry::Opening opening;
		const Vec3 along = (b - a).normalized(), right = tangentToRight(along);
		const Vec3 from = a - along * kCutOverlap, to = b + along * kCutOverlap;
		Vec2 low{ Math::Inf, Math::Inf }, high{ -Math::Inf, -Math::Inf };
		for (const Vec3 point : { from - right * half, to - right * half, to + right * half, from + right * half })
		{
			opening.footprint << point.xz();
			low.x = Min(low.x, point.x); low.y = Min(low.y, point.z);
			high.x = Max(high.x, point.x); high.y = Max(high.y, point.z);
		}
		opening.bounds = RectF{ low, high - low };
		opening.floor = static_cast<float>(Min(a.y, b.y) - floorDepth);
		opening.planes = excavationPlanes(from, to, half, crown, enclosed, floorDepth);
		return opening;
	}
}

/// @brief 鉄道のホーム拡幅と道路の非対称断面を共通の測点列で処理する。
static TunnelGeometry::Geometry buildSection(const CubicBezier& curve, const World& world, double width,
	bool railwayTrack, StationApproach stationA, StationApproach stationB, const RoadEdge* road)
{
	using namespace TunnelGeometry;
	Geometry result;
	if (curve.totalLength<.01f) { return result; }
	const double crown=railwayTrack ? RoadEnvironment::kRailTunnelCrown : RoadEnvironment::kRoadTunnelCrown;
	const double normalHalf=width*.5+kMaintenanceWidth;
	// 地下駅は既存複線の片側 5.3 m の余裕を、複々線でも路盤の外に残す。
	constexpr double kStationSideSpace = 5.3, kMinimumStationHalfWidth = 9.5;
	const auto approachHalf = [&](const StationApproach& station, double arc)
	{
		const double distance = station.distance + arc;
		if (distance >= kStationReach) { return normalHalf; }
		const double half = Max(kMinimumStationHalfWidth, Max(width, station.width) * .5 + kStationSideSpace);
		const double blend = Min((kStationReach - distance) / kStationTaper, 1.0);
		return Math::Lerp(normalHalf, half, blend * blend * (3 - 2 * blend));
	};
	// 地下ホーム部分だけを広げ、一般部へ滑らかに戻す。同じ端点断面を隣接面で共有する。
	const auto profileAt = [&](float arc) -> Profile
	{
		if (road) { return roadProfile(*road, curve, arc); }
		return {curve.positionAt(arc), Max(approachHalf(stationA, arc), approachHalf(stationB, curve.totalLength - arc))};
	};
	const double surfaceLift=railwayTrack ? .15 : kRoadSurfaceLift;
	const int count=Max(2,static_cast<int>(Ceil(curve.totalLength/RoadEnvironment::kSectionStep)));
	Array<float> cuts;
	const auto covered=[&](float arc) { return RoadEnvironment::coveredAt(world,profileAt(arc).center,true,crown); };
	for (int i=0;i<=count;++i) { cuts<<curve.totalLength*i/count; }
	for (int i=0;i<count;++i)
	{
		float low=curve.totalLength*i/count,high=curve.totalLength*(i+1)/count;
		const bool before=covered(low);
		if (before==covered(high)) { continue; }
		for (int iteration=0;iteration<20;++iteration)
		{
			const float middle=(low+high)*.5f;
			if (covered(middle)==before) { low=middle; } else { high=middle; }
		}
		const float arc=(low+high)*.5f;cuts<<arc;
		const auto profile = profileAt(arc);
		BridgeStructure::append(result.lining,portal(profile.center+Vec3{0,surfaceLift,0},curve.tangentAt(arc),profile.half,crown));
	}
	cuts.sort();
	for (size_t i=0;i+1<cuts.size();++i)
	{
		const float start=cuts[i],end=cuts[i+1],middle=(start+end)*.5f;
		if (end-start<.01f) { continue; }
		const auto mid = profileAt(middle);
		const Vec3 offset = tangentToRight(curve.tangentAt(middle)) * mid.half;
		const auto depth = [&](Vec3 p) { return world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z)) - p.y; };
		if (depth(mid.center) < .1 && (!road || Max(depth(mid.center - offset), depth(mid.center + offset)) < .1)) { continue; }
		const auto first = profileAt(start), last = profileAt(end);
		const double halfA = first.half, halfB = last.half, half = Max(halfA, halfB);
		const Vec3 a = first.center + Vec3{0,surfaceLift,0}, b = last.center + Vec3{0,surfaceLift,0};
		if (a.xz().distanceFromSq(b.xz()) < 1e-8) { continue; }
		const Vec3 rightA=tangentToRight(curve.tangentAt(start)),rightB=tangentToRight(curve.tangentAt(end));
		const bool enclosed=covered(middle);
		auto opening = passage(a, b, half + kCutClearance, crown + kCutClearance, enclosed);
		if (enclosed)
		{
			BridgeStructure::append(result.lining,lining(a,b,rightA,rightB,halfA,crown,false,halfB));
			// 舗装端と壁を連続した点検路で結び、下には閉じたインバートを残す。
			for (const int side : {-1,1})
			{
				const double innerA = road ? halfA - kMaintenanceWidth : width * .5;
				const double innerB = road ? halfB - kMaintenanceWidth : width * .5;
				const Vec3 p = a + rightA * ((innerA - .04) * side), q = b + rightB * ((innerB - .04) * side);
				const Vec3 r = b + rightB * (halfB * side), s = a + rightA * (halfA * side);
				BridgeStructure::quad(result.lining,p,q,r,s);BridgeStructure::quad(result.lining,s,r,q,p);
			}
		}
		else
		{
			if (road)
			{
				// 屋外は地面を抜かずに路床まで切り下げる。矩形の重なりも弦の勾配を延ばしておく。
				const double excess = (b-a).normalized().y * kCutOverlap;
				opening.openRise = static_cast<float>(b.y - a.y + 2*excess);
				opening.floor = static_cast<float>(Min(a.y-excess,b.y+excess) - .12);
			}
			for (const int side : {-1,1})
			{
				const Vec3 p=a+rightA*(halfA*side),q=b+rightB*(halfB*side);
				if (road)
				{
					// ガードレールや法面パーツの帯には路盤がない場合がある。点検路は実際の舗装端と重ねる。
					const auto shoulder = [&](float arc, Vec3 right, Vec3 outer)
					{
						const auto range = RoadGeometry::roadbedRangeAt(*road, arc / curve.totalLength);
						return range.valid ? curve.positionAt(arc) + Vec3{0,surfaceLift,0}
							+ right * ((side < 0 ? range.left : range.right) - side * .06) : outer - right * (side * kMaintenanceWidth);
					};
					const Vec3 down{0,.035,0}, u = shoulder(start,rightA,p)-down, v = shoulder(end,rightB,q)-down;
					BridgeStructure::quad(result.lining,u,v,q-down,p-down);
					BridgeStructure::quad(result.lining,p-down,q-down,v,u);
				}
				Vec3 topP=p,topQ=q;
				topP.y=Max(p.y,static_cast<double>(world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z))))+.15;
				topQ.y=Max(q.y,static_cast<double>(world.sampleHeight(static_cast<float>(q.x),static_cast<float>(q.z))))+.15;
				const Vec3 skirt{0,road ? .34 : 0.,0};
				BridgeStructure::quad(result.lining,p-skirt,q-skirt,topQ,topP);
				BridgeStructure::quad(result.lining,topP,topQ,q-skirt,p-skirt);
				if (road)
				{
					// 切削の余幅を覆う笠石。外側は地形に差し込み、坑口の通行断面へは張り出さない。
					const Vec3 outerP=topP+rightA*(side*(half-halfA+kCutClearance+.25));
					const Vec3 outerQ=topQ+rightB*(side*(half-halfB+kCutClearance+.25));
					BridgeStructure::quad(result.lining,topP,topQ,outerQ,outerP);
					BridgeStructure::quad(result.lining,outerP,outerQ,topQ,topP);
					BridgeStructure::quad(result.lining,outerP,outerQ,q-skirt,p-skirt);
				}
			}
		}
		result.openings << std::move(opening);
		if (enclosed && i%8==0)
		{
			for (const int side : {-1,1})
			{
				BridgeStructure::append(result.lights,MeshData::Box(Float3{a+rightA*(side*(half-.22))+Vec3{0,3,0}},Float3{.15,.22,1.5}));
			}
		}
	}
	return result;
}

TunnelGeometry::Geometry TunnelGeometry::build(const CubicBezier& curve,const World& world,double width,bool railwayTrack,bool stationA,bool stationB)
{
	return buildSection(curve, world, width, railwayTrack,
		{stationA ? 0.0 : Math::Inf}, {stationB ? 0.0 : Math::Inf}, nullptr);
}

TunnelGeometry::Geometry TunnelGeometry::buildRailway(const CubicBezier& curve, const World& world,
	const TrainNetwork& railway, const RoadEdge& edge)
{
	return buildSection(curve, world, edge.totalWidth(), true,
		stationApproach(railway, edge, edge.nodeA), stationApproach(railway, edge, edge.nodeB), nullptr);
}

namespace
{
	MeshData excludeTunnelVolumes(const MeshData& mesh,const Array<TunnelGeometry::Opening>& volumes)
	{
		MeshData result;
		for (const auto& triangle : mesh.indices)
		{
			const auto a=mesh.vertices[triangle.i0],b=mesh.vertices[triangle.i1],c=mesh.vertices[triangle.i2];
			const RectF bounds{Vec2{Min({a.pos.x,b.pos.x,c.pos.x}),Min({a.pos.z,b.pos.z,c.pos.z})},
				Vec2{Max({a.pos.x,b.pos.x,c.pos.x})-Min({a.pos.x,b.pos.x,c.pos.x}),Max({a.pos.z,b.pos.z,c.pos.z})-Min({a.pos.z,b.pos.z,c.pos.z})}};
			Array<MeshBoolean::Face> fragments{{a,b,c}};
			for (const auto& volume : volumes)
			{
				if (!bounds.stretched(.01).intersects(volume.bounds)) { continue; }
				Array<MeshBoolean::Face> next;
				for (const auto& face : fragments) { next.append(MeshBoolean::subtractFace(face,volume.planes)); }
				fragments=std::move(next); if (fragments.isEmpty()) { break; }
			}
			for (const auto& face : fragments) { MeshBoolean::append(result,face); }
		}
		return result;
	}
	/// @brief 分岐方向に沿って、二つの断面が離れるまでだけ相手の覆工を抜く。
	/// @details 高さは各区間の縦断に追随させ、切通しでも他層まで上方に切り抜かない。
	void openAdjacentWall(const RoadEdge& source, const RoadEdge& other, const RoadNetwork& roads,
		int nodeId, Array<TunnelGeometry::Opening>& cuts)
	{
		const auto a = roads.getBezier(source.id), b = roads.getBezier(other.id);
		if (!a || !b || Min(a->totalLength, b->totalLength) < .01f) { return; }
		const auto sample = [&](const RoadEdge& edge, const CubicBezier& curve, float distance)
		{
			return roadProfile(edge, curve, edge.nodeA == nodeId ? distance : curve.totalLength - distance);
		};
		constexpr double kInside = .12; // 内面のわずかに内側まで抜き、重なった天端を両方消さない。
		constexpr double kWallMargin = 2;
		const float length = Min(a->totalLength, b->totalLength);
		Profile previous = sample(source, *a, 0);
		for (float arc = 0; arc < length; )
		{
			arc = Min(length, arc + RoadEnvironment::kSectionStep);
			const Profile next = sample(source, *a, arc), facing = sample(other, *b, arc);
			const Vec3 lift{ 0, kRoadSurfaceLift, 0 };
			// 隣り合うインバートを同時に抜かないよう、覆工の切削は路面直下で止める。
			if (previous.center.xz().distanceFromSq(next.center.xz()) > 1e-8)
			{
				cuts << passage(previous.center + lift, next.center + lift, Max(previous.half, next.half) - kInside,
					RoadEnvironment::kRoadTunnelCrown - kInside, true, .25);
			}
			if (next.center.xz().distanceFrom(facing.center.xz()) > next.half + facing.half + kWallMargin) { break; }
			previous = next;
		}
	}

	/// @brief 鼻端では各車線の接続曲線も通路となる。切り欠きの中で壁・坑門・地形が進路を遮らないようにする。
	void openLanePaths(const RoadNode& node, const RoadNetwork& roads, const Array<int>& arms,
		HashTable<int, Array<TunnelGeometry::Opening>>& cuts, Array<TunnelGeometry::Opening>& terrain)
	{
		constexpr double kLaneMargin = .25, kClearHeight = 4.5;
		for (const auto& connection : node.laneConnections)
		{
			const auto* from = roads.getEdge(connection.fromEdgeId);
			const auto* to = roads.getEdge(connection.toEdgeId);
			if (!from || !to || !from->hasRoadLanes() || !to->hasRoadLanes()
				|| static_cast<size_t>(connection.fromLaneIndex) >= from->lanes.size()
				|| static_cast<size_t>(connection.toLaneIndex) >= to->lanes.size()) { continue; }
			const double half = Max(from->lanes[connection.fromLaneIndex].nominalWidth,
				to->lanes[connection.toLaneIndex].nominalWidth) * .5 + kLaneMargin;
			const auto& path = connection.path;
			const int count = Max(1, static_cast<int>(Ceil(path.totalLength / RoadEnvironment::kSectionStep)));
			Vec3 a = path.p0;
			for (int i = 1; i <= count; ++i)
			{
				const Vec3 b = path.positionAt(path.totalLength * i / count);
				if (a.xz().distanceFromSq(b.xz()) < .0001) { continue; }
				const auto opening = passage(a, b, half, kClearHeight, true, .25);
				terrain << opening;
				for (const int id : arms) { cuts[id] << opening; }
				a = b;
			}
		}
	}

	TunnelGeometry::Geometry junctionChamber(Vec3 center,double radius)
	{
		using namespace TunnelGeometry;
		constexpr int kSides=32;
		constexpr double kHeight=RoadEnvironment::kRoadTunnelCrown+1;
		Geometry result;Opening opening;opening.floor=static_cast<float>(center.y-.5);
		opening.bounds={center.x-radius,center.z-radius,radius*2,radius*2};
		opening.planes={{Vec3{0,-1,0},-center.y+.5},{Vec3{0,1,0},center.y+kHeight+.08}};
		for (int i=0;i<kSides;++i)
		{
			const double angle=i*Math::TwoPi/kSides,next=(i+1)*Math::TwoPi/kSides;
			const Vec3 a=center+Vec3{Cos(angle)*radius,0,Sin(angle)*radius},b=center+Vec3{Cos(next)*radius,0,Sin(next)*radius};
			const Vec3 normal{Cos((angle+next)*.5),0,Sin((angle+next)*.5)};
			opening.footprint<<Vec2{a.x,a.z};opening.planes<<MeshBoolean::HalfSpace{normal,normal.dot(a)};
			BridgeStructure::quad(result.lining,a-Vec3{0,.35,0},a+Vec3{0,kHeight,0},b+Vec3{0,kHeight,0},b-Vec3{0,.35,0});
			for (const double y : {-.35,kHeight})
			{
				const Float3 up{0,y<0 ? 1.0f : -1.0f,0};
				MeshBoolean::Face face;
				for (const Vec3 point : {center+Vec3{0,y,0},a+Vec3{0,y,0},b+Vec3{0,y,0}})
				{
					face<<Vertex3D{Float3{point},up,Float2{static_cast<float>((point.x-center.x)*.5),static_cast<float>((point.z-center.z)*.5)}};
				}
				MeshBoolean::append(result.lining,face,y<0);
			}
		}
		result.openings<<std::move(opening);
		for (int i=0;i<4;++i)
		{
			const double angle=i*Math::HalfPi;
			BridgeStructure::append(result.lights,MeshData::Box(Float3{center+Vec3{Cos(angle)*radius*.5,kHeight-.2,Sin(angle)*radius*.5}},Float3{1.6f,.18f,.5f}));
		}
		return result;
	}
}
Array<TunnelGeometry::Section> TunnelGeometry::buildRoadNetwork(const World& world,const RoadNetwork& roads)
{
	Array<Section> result;HashTable<int,size_t> sections;HashTable<int,Array<Opening>> cuts;
	for (const auto& edge : roads.edges())
	{
		if (!edge.hasRoadLanes()) { continue; }
		if (edge.id<0 || !(edge.useElevation || edge.tunnel) || !edge.isRoadbedBuilt()) { continue; }
		const auto curve=roads.getBezier(edge.id);if (!curve) { continue; }
		// 橋の取り付けで坑口の点検路まで掘ると、交差点の歩道と岸の間が抜ける。
		// 途中で実際に山をくぐる道路だけは、従来どおり坑口と覆工を作る。
		if (RoadEnvironment::bridgeApproach(roads, edge)
			&& RoadEnvironment::outdoorSpan(world, *curve, 0.f, curve->totalLength, true)) { continue; }
		auto geometry=buildSection(*curve,world,edge.totalWidth(),false,{},{},&edge);if (geometry.openings.isEmpty()) { continue; }
		sections[edge.id]=result.size(); result<<Section{curve->positionAt(curve->totalLength*.5f),curve->totalLength*.5,std::move(geometry)};
	}
	int junctions=0;
	for (const auto& node : roads.nodes())
	{
		if (node.id < 0 || node.attachments.size() < 3
			|| !node.attachments.any([&](const auto& arm) { return sections.contains(arm.edgeId); })) { continue; }
		Array<int> arms, connected;
		Array<Vec2> directions;
		constexpr double kForkCosine = .5; // 流出方向の開きが60度未満なら円形の交差空間を広げない。
		bool acute = false;
		double radius = 12;
		for (const auto& attachment : node.attachments)
		{
			const auto* edge = roads.getEdge(attachment.edgeId);
			if (!edge || !edge->hasRoadLanes() || !edge->isRoadbedBuilt()) { continue; }
			const Vec2 delta = ((edge->nodeA == node.id ? edge->ctrlA : edge->ctrlB) - node.position).xz();
			if (delta.lengthSq() > 1e-8)
			{
				const Vec2 direction = delta.normalized();
				acute |= directions.any([&](Vec2 prior) { return prior.dot(direction) > kForkCosine; });
				directions << direction;
			}
			connected << edge->id;
			if (!sections.contains(edge->id)) { continue; }
			arms << edge->id;
			radius = Max(radius, Max(edge->totalWidth() * 2.0, static_cast<double>(edge->nodeA == node.id ? edge->cutoffA : edge->cutoffB) + 2));
		}
		if (arms.isEmpty() || connected.size() < 3) { continue; }
		// 鋭角の分合流や坑口では円形の部屋を広げると対向車線や谷側の屋外まで壁が張り出す。
		// 共通節点を持つ枝の内空と接続車線を使い、勾配の異なる分岐に沿って開口する。
		if (acute || arms.size() < connected.size() || !RoadEnvironment::coveredAt(world, node.position, true))
		{
			for (const int id : arms)
			{
				for (const int source : connected)
				{
					if (id != source) { openAdjacentWall(*roads.getEdge(source), *roads.getEdge(id), roads, node.id, cuts[id]); }
				}
			}
			openLanePaths(node, roads, arms, cuts, result[sections[arms.front()]].geometry.openings);
			++junctions;
			continue;
		}
		const Vec3 center=node.position+Vec3{0,kRoadSurfaceLift,0};auto room=junctionChamber(center,radius);
		Array<Opening> passages;
		for (const int id : arms)
		{
			cuts[id].append(room.openings);
			for (const auto& opening : result[sections[id]].geometry.openings)
			{
				if (opening.bounds.intersects(room.openings.front().bounds.stretched(2))) { passages<<opening; }
			}
		}
		room.lining=excludeTunnelVolumes(room.lining,passages);
		result<<Section{center,radius,std::move(room)};++junctions;
	}
	for (const auto& [id,volumes] : cuts)
	{
		auto& geometry=result[sections[id]].geometry;
		geometry.lining=excludeTunnelVolumes(geometry.lining,volumes);
		geometry.lights=excludeTunnelVolumes(geometry.lights,volumes);
	}
	DBG_LOG(U"[TunnelJunction] rooms={} roadSections={}"_fmt(junctions,sections.size()));
	return result;
}
