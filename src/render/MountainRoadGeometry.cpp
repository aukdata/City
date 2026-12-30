#include "MountainRoadGeometry.hpp"
#include "BridgeStructure.hpp"
#include "TerrainSurfaceGeometry.hpp"
#include "TreeGeometry.hpp"
#include "../road/RoadGeometry.hpp"
#include "../road/RoadEnvironment.hpp"

namespace
{
	constexpr float kStationSpacing = 4;
	constexpr double kBridgeDrop = 1.5;          ///< 橋や高架で柵を置く高さ [m]
	constexpr double kRoadsideHeight = 4;        ///< 路外の危険度が高いとみなす路側高さ [m]
	constexpr double kRoadsideSteepness = .5;    ///< 同じく、のり面の傾き（高さ/水平距離）
	constexpr double kWaterDepth = .3;           ///< 川とみなす水深 [m]
	constexpr double kRailExtension = 20;        ///< 必要な区間の前後に延ばす長さ [m]
	constexpr double kRailGap = 40;              ///< これより短い切れ目はつなぐ [m]
	constexpr double kRailReach = 80;            ///< 隣の道をたどって調べる長さ [m]
	constexpr double kWallOffset = .10;
	constexpr double kSlopeProtectionWall = .65; ///< 法面保護を付ける擁壁の高さ [m]
	constexpr double kSlopeStep = 1.8;           ///< 法枠の格子間隔（斜面方向）[m]
	constexpr int kSlopeRows = 8;                ///< 斜面方向の最大段数（水平約 14m）
	constexpr double kSlopeSteepness = .28;      ///< これより緩い斜面には吹付をしない（高さ/水平距離）

	/// @brief 下道から見た床版の下面。法枠が斜面に沿って上の道路へ伸びるのを防ぐ。
	double deckBottom(const MountainRoadGeometry::GuardRail& plan, Vec3 point, double roadY, double margin)
	{
		double ceiling = Math::Inf;
		for (const auto& deck : plan.decks)
		{
			const Vec2 axis = (deck.b - deck.a).xz();
			const double t = Clamp((point - deck.a).xz().dot(axis) / Max(.001, axis.lengthSq()), 0., 1.);
			const Vec3 centre = deck.a.lerp(deck.b, t);
			if (centre.y < roadY + 3 || (point - centre).xz().lengthSq() > Square(deck.halfWidth + margin)) { continue; }
			ceiling = Min(ceiling, centre.y - BridgeLayout::kSlabBottom);
		}
		return ceiling;
	}

	template<class Heights>
	Vec3 groundPosition(const Heights& world,Vec3 position)
	{
		position.y=world.sampleHeight(static_cast<float>(position.x),static_cast<float>(position.z));
		return position;
	}

	void doubleQuad(MeshData& mesh,Vec3 a,Vec3 b,Vec3 c,Vec3 d)
	{
		BridgeStructure::quad(mesh,a,b,c,d);BridgeStructure::quad(mesh,d,c,b,a);
	}

	/// @brief 法面に埋め込む、面取りしたコンクリート梁。断面を法面の法線方向に立ち上げる。
	void concreteBeam(MeshData& mesh,Vec3 a,Vec3 b,Vec3 outward,double width,double depth)
	{
		if (a.distanceFromSq(b)<.001) { return; }
		const Vec3 axis=(b-a).normalized();
		const Vec3 across=axis.cross(outward).normalized();
		const Vec3 up=across.cross(axis);
		const double half=width*.5, bevel=Min(.035,width*.15);
		const std::array<Vec2,6> profile{{{-half,-.07},{half,-.07},{half,depth-bevel},
			{half-bevel,depth},{-half+bevel,depth},{-half,depth-bevel}}};
		const auto at=[&](Vec3 base,size_t i) { return base+across*profile[i].x+up*profile[i].y; };
		// 梁の交点と地中の継ぎ目をわずかに重ね、斜面の勾配が変わる場所にも隙間を残さない。
		a-=axis*.045; b+=axis*.045;
		for (size_t i=0;i<profile.size();++i)
		{
			const size_t j=(i+1)%profile.size();
			BridgeStructure::quad(mesh,at(a,i),at(b,i),at(b,j),at(a,j));
		}
		BridgeStructure::quad(mesh,at(a,0),at(a,1),at(a,2),at(a,5));
		BridgeStructure::quad(mesh,at(a,5),at(a,2),at(a,3),at(a,4));
		BridgeStructure::quad(mesh,at(b,5),at(b,2),at(b,1),at(b,0));
		BridgeStructure::quad(mesh,at(b,4),at(b,3),at(b,2),at(b,5));
	}

	/// @brief 柵を別に持つ道（高速道路など）と農道には置かない。
	bool railEligible(const RoadEdge& edge)
	{
		return edge.id>=0 && edge.hasRoadLanes() && edge.isRoadbedBuilt() && (!edge.farmAccess || edge.useElevation)
			&& !edge.parts.any([](const RoadPart& part) { return part.type==RoadPartType::Guardrail || part.type==RoadPartType::Wall; });
	}

	/// @brief 急角度の折れや交差点を避け、一本道の両側から同じ路肩の位置を求める。
	Optional<MountainRoadGeometry::GuardRail::Joint> jointSection(const RoadEdge& edge, const CubicBezier& curve,
		const RoadEdge& next, const CubicBezier& path, bool forward)
	{
		const bool startsHere = next.nodeA == (forward ? edge.nodeB : edge.nodeA);
		const bool reversed = startsHere != forward;
		const auto own = RoadGeometry::structuralRangeAt(edge, forward ? 1.f : 0.f);
		const auto other = RoadGeometry::structuralRangeAt(next, startsHere ? 0.f : 1.f);
		const Vec3 sum = tangentToRight(curve.tangentAt(forward ? curve.totalLength : 0))
			+ tangentToRight(path.tangentAt(startsHere ? 0 : path.totalLength)) * (reversed ? -1 : 1);
		constexpr double kSharpestCorner = 1.75; // 約58度
		if (!own.valid || !other.valid || sum.length() < kSharpestCorner) { return none; }
		return MountainRoadGeometry::GuardRail::Joint{sum.normalized(),
			{(own.left + (reversed ? -other.right : other.left)) / sum.length(),
			 (own.right + (reversed ? -other.left : other.right)) / sum.length()}};
	}

	/// @brief この地点の路外が、柵の要る危険な所か。
	bool needsRail(const World& world,const RoadEdge& edge,const CubicBezier& curve,float arc,int side)
	{
		const Vec3 center=curve.positionAt(arc),right=tangentToRight(curve.tangentAt(arc));
		if (RoadEnvironment::coveredAt(world,center,edge.useElevation || edge.tunnel)) { return false; }
		const auto range=RoadGeometry::structuralRangeAt(edge,arc/Max(.01f,curve.totalLength));
		if (!range.valid) { return false; }
		const double surface=RoadGeometry::surfaceY(edge,center,world.sampleHeight(static_cast<float>(center.x),static_cast<float>(center.z)));
		const double offset=side<0 ? range.left : range.right;
		const auto outside=[&](double distance) { return groundPosition(world,center+right*(offset+side*distance)); };
		if (edge.useElevation) { return surface-outside(4).y>kBridgeDrop; }
		for (const double distance : {4.0,8.0,12.0,16.0,20.0,25.0})
		{
			const double drop=surface-outside(distance).y;
			if (drop>=kRoadsideHeight && drop>=distance*kRoadsideSteepness) { return true; }
		}
		for (const double distance : {4.0,10.0})
		{
			const Vec3 ground=outside(distance);
			if (world.waterPlanningHeight(ground.x,ground.z)>ground.y+kWaterDepth) { return true; }
		}
		return false;
	}
}

Optional<MountainRoadGeometry::Trailhead> MountainRoadGeometry::trailhead(const RoadNetwork& roads,const World& world,
	const RoadEdge& edge,const CubicBezier& curve)
{
	if (edge.roadType!=RoadType::Arterial || (edge.routeIds.isEmpty() && !edge.designGrade) || edge.useElevation || edge.tunnel
		|| edge.totalWidth()>9 || curve.totalLength<5 || !railEligible(edge)) { return none; }
	for (const bool atEnd : {true,false})
	{
		const auto* node=roads.getNode(atEnd ? edge.nodeB : edge.nodeA);
		if (!node || node->attachments.size()!=1) { continue; }
		const Vec3 tip=node->position;
		if (Min({tip.x,tip.z,WORLD_SIZE-tip.x,WORLD_SIZE-tip.z})<70 || tip.y<90) { continue; }
		const auto river=world.rivers().nearest(tip.xz(),100.);
		if (river.reach<0 || RiverNetwork::leveed(world.rivers().reaches[river.reach])) { continue; }
		// 切土を増やさず擁壁で受けられる側だけ広げる。水面・住宅地や急な崖へは張り出さない。
		const Vec3 across=tangentToRight(curve.tangentAt(atEnd ? curve.totalLength : 0.f));
		const double left=groundPosition(world,tip-across*8).y,right=groundPosition(world,tip+across*8).y;
		// 行き止まりの遮断棒は拡幅の可否と独立。川や急斜面に突き当たるときは轍を手前で止める。
		const Vec3 forward=Vec3{-across.z,0,across.x}*(atEnd ? 1. : -1.);
		Trailhead result{atEnd,0,0};
		double last=groundPosition(world,tip).y;
		for (int i=1;i<=26;++i)
		{
			const Vec3 point=groundPosition(world,tip+forward*i);
			const auto* chunk=world.getChunk({static_cast<int>(point.x/CHUNK_SIZE),static_cast<int>(point.z/CHUNK_SIZE)});
			const Point cell{static_cast<int>(point.x/16)%ZONE_CELLS,static_cast<int>(point.z/16)%ZONE_CELLS};
			if (Abs(point.y-last)>.48 || (chunk && chunk->buildingGrid[cell].type!=BuildingType::None)
				|| point.y<world.waterPlanningHeight(point.x,point.z)+.6) { break; }
			result.pathLength=i;
			last=point.y;
		}
		if (curve.totalLength<20 || Abs(left-right)<1. || river.distance-river.halfWidth<13) { return result; }
		result.side=left<right ? -1 : 1;
		bool safe=true;
		for (int i=0;i<=20 && safe;i+=2)
		{
			const float arc=atEnd ? curve.totalLength-i : static_cast<float>(i);
			const Vec3 center=curve.positionAt(arc);
			const double y=RoadGeometry::surfaceY(edge,center,groundPosition(world,center).y);
			const Vec3 foot=groundPosition(world,center+tangentToRight(curve.tangentAt(arc))*
				(result.side*(edge.totalWidth()*.5+result.shoulder(arc,curve.totalLength,result.side))));
			const Point coord{static_cast<int>(foot.x/CHUNK_SIZE),static_cast<int>(foot.z/CHUNK_SIZE)};
			const auto* chunk=world.getChunk(coord);
			const Point cell{static_cast<int>(foot.x/16)%ZONE_CELLS,static_cast<int>(foot.z/16)%ZONE_CELLS};
			safe=foot.y<=y+.15 && foot.y>=y-7 && foot.y>world.waterPlanningHeight(foot.x,foot.z)+.4
				&& (!chunk || chunk->buildingGrid[cell].type==BuildingType::None);
		}
		// 待避帯を造れない急崖でも、路肩の内側にゲートを設ける。
		if (!safe) { result.side=0; }
		return result;
	}
	return none;
}

MountainRoadGeometry::GuardRail MountainRoadGeometry::planGuardRail(const RoadNetwork& roads,const World& world,const RoadEdge& edge)
{
	GuardRail result;
	const auto curve=roads.getBezier(edge.id);
	if (!curve || curve->totalLength<.1f || !edge.hasRoadLanes() || !edge.isRoadbedBuilt()) { return result; }
	const bool planRail = railEligible(edge);
	struct Station { double position; std::array<bool,2> need; };
	Array<Station> stations;
	const auto sample=[&](const RoadEdge& road,const CubicBezier& path,float arc,double position,bool reversed)
	{
		const bool left=needsRail(world,road,path,arc,-1),right=needsRail(world,road,path,arc,1);
		stations << Station{position,reversed ? std::array<bool,2>{right,left} : std::array<bool,2>{left,right}};
	};
	/// 一本道でつながる先の道。交差点では柵を切り、出入口を空ける。
	const auto follow=[&](int node,int from) -> const RoadEdge*
	{
		const auto* junction=roads.getNode(node);
		if (!junction || junction->attachments.size()!=2) { return nullptr; }
		for (const auto& attachment : junction->attachments)
		{
			const auto* next=roads.getEdge(attachment.edgeId);
			if (attachment.edgeId!=from && next) { return next; }
		}
		return nullptr;
	};
	for (const bool forward : {false,true})
	{
		int node=forward ? edge.nodeB : edge.nodeA,previous=edge.id;
		double travelled=0;
		while (travelled<kRailReach)
		{
			const auto* next=follow(node,previous);
			if (!next || next->id==edge.id) { break; }
			const bool continueRail = planRail && railEligible(*next);
			// 橋の取付けは下道の切削後に地形側で合わせる。坑口や交差点には延ばさない。
			const bool joinEarthwork = travelled == 0 && !edge.useElevation && !edge.tunnel
				&& (!next->useElevation || (continueRail && !edge.designGrade))
				&& !next->tunnel && next->hasRoadLanes() && next->isRoadbedBuilt();
			if (!continueRail && !joinEarthwork) { break; }
			const auto path=roads.getBezier(next->id);
			if (!path || path->totalLength<.1f) { break; }
			const bool startsHere=next->nodeA==node,reversed=startsHere!=forward;
			if (travelled==0)
			{
				const auto joint = jointSection(edge, *curve, *next, *path, forward);
				if (!joint) { break; }
				if (joinEarthwork) { (forward ? result.wallEnd : result.wallStart) = joint; }
				if (!continueRail) { break; }
				(forward ? result.end : result.start) = joint;
			}
			const double limit=Min<double>(path->totalLength,kRailReach-travelled);
			for (double along=kStationSpacing;along<=limit;along+=kStationSpacing)
			{
				const double position=travelled+along;
				sample(*next,*path,static_cast<float>(startsHere ? along : path->totalLength-along),forward ? curve->totalLength+position : -position,reversed);
			}
			travelled+=path->totalLength; previous=next->id; node=startsHere ? next->nodeB : next->nodeA;
		}
	}
	if (!planRail) { return result; }
	result.terminal=trailhead(roads,world,edge,*curve);
	result.count=Max(1,static_cast<int>(Ceil(curve->totalLength/kStationSpacing)));
	for (int i=0;i<=result.count;++i)
	{
		const float arc=curve->totalLength*static_cast<float>(i)/result.count;
		sample(edge,*curve,arc,arc,false);
	}
	stations.sort_by([](const Station& a,const Station& b) { return a.position<b.position; });
	for (int side=0;side<2;++side)
	{
		// 必要な地点を前後へ延ばした区間を並べ、短い切れ目をつなぐ。
		Array<std::pair<double,double>> spans;
		for (const auto& station : stations)
		{
			if (!station.need[side]) { continue; }
			const double low=station.position-kRailExtension,high=station.position+kRailExtension;
			if (!spans.isEmpty() && low-spans.back().second<=kRailGap) { spans.back().second=high; }
			else { spans.emplace_back(low,high); }
		}
		result.covered[side].resize(result.count,false);
		for (int i=0;i<result.count;++i)
		{
			const double middle=curve->totalLength*(i+.5)/result.count;
			result.covered[side][i]=(result.terminal && result.terminal->shoulder(static_cast<float>(middle),curve->totalLength,side==0 ? -1 : 1)>0)
				|| spans.any([&](const std::pair<double,double>& span) { return middle>=span.first && middle<=span.second; });
		}
	}
	return result;
}

/// @brief 計画した区間に、波形の横梁と支柱と視線誘導標を並べる。
template<class Heights>
void buildGuardRail(MountainRoadGeometry::Geometry& result,const RoadEdge& edge,const CubicBezier& curve,
	const Heights& world,const MountainRoadGeometry::GuardRail& rail,float start,float end)
{
	const float length=curve.totalLength;
	// 隣の道へ続く端では、つなぎ目の舗装の上も節点まで柵を通す。
	const float low=rail.start ? 0 : start,high=rail.end ? length : end;
	for (const int side : {-1,1})
	{
		const auto& covered=rail.covered[side<0 ? 0 : 1];
		const auto anchor=[&](float arc)
		{
			Vec3 center=curve.positionAt(arc),right=tangentToRight(curve.tangentAt(arc));
			const auto range=RoadGeometry::structuralRangeAt(edge,arc/length);
			double offset=side<0 ? range.left : range.right;
			for (const auto& [joint,here] : {std::pair{&rail.start,arc<=0},std::pair{&rail.end,arc>=length}})
			{
				if (here && *joint) { right=(*joint)->right; offset=(*joint)->offset[side<0 ? 0 : 1]; }
			}
			center.y=RoadGeometry::surfaceY(edge,center,world.sampleHeight(static_cast<float>(center.x),static_cast<float>(center.z)));
			if (rail.terminal) { offset+=side*rail.terminal->shoulder(arc,length,side); }
			return std::pair{center+right*(offset+side*kWallOffset),right};
		};
		const auto post=[&](const Vec3& foot) { TreeGeometry::branch(result.rail,foot,foot+Vec3{0,.85,0},.055); };
		for (int i=0;i<rail.count;++i)
		{
			if (!covered[i]) { continue; }
			const float from=Max(low,length*i/rail.count),to=Min(high,length*(i+1)/rail.count);
			if (to-from<.05f || !RoadEnvironment::outdoorSpan(world,curve,from,to,edge.useElevation || edge.tunnel)) { continue; }
			const auto [first,rightA]=anchor(from); const auto [last,rightB]=anchor(to);
			post(first);
			constexpr std::array<double,5> heights{.53,.61,.69,.77,.85};
			constexpr std::array<double,5> folds{0,.055,0,.055,0};
			for (size_t index=0;index+1<heights.size();++index)
			{
				const Vec3 p=first+Vec3{0,heights[index],0}+rightA*(side*folds[index]);
				const Vec3 q=first+Vec3{0,heights[index+1],0}+rightA*(side*folds[index+1]);
				const Vec3 r=last+Vec3{0,heights[index+1],0}+rightB*(side*folds[index+1]);
				const Vec3 s=last+Vec3{0,heights[index],0}+rightB*(side*folds[index]);
				doubleQuad(result.rail,p,q,r,s);
			}
			const bool ends=i+1<rail.count ? !covered[i+1] : !rail.end;
			if (ends) { post(last); }
			if (i%3==0)
			{
				const Vec3 marker=first+rightA*(side*.18);
				TreeGeometry::branch(result.posts,marker,marker+Vec3{0,1.02,0},.025);
				MeshData reflector=MeshData::Sphere(.065,6);reflector.translate(Float3{marker+Vec3{0,.99,0}});
				BridgeStructure::append(result.reflectors,reflector);
			}
		}
	}
}

template<class Heights>
MountainRoadGeometry::Geometry buildMountainGeometry(const RoadEdge& edge,const CubicBezier& curve,
	const Heights& world,const MountainRoadGeometry::GuardRail& rail,float start,float end)
{
	MountainRoadGeometry::Geometry result;
	buildGuardRail(result,edge,curve,world,rail,start,end);
	if (rail.terminal)
	{
		const bool atEnd=rail.terminal->atEnd;
		const float arc=atEnd ? curve.totalLength : 0.f;
		const Vec3 across=tangentToRight(curve.tangentAt(arc))*(atEnd ? 1. : -1.);
		const Vec3 along{-across.z,0,across.x},up{0,1,0};
		Vec3 center=curve.positionAt(arc);
		center.y=RoadGeometry::surfaceY(edge,center,groundPosition(world,center).y);
		// 一般車はここまで。上流の林内に続く細い管理道と、両開きの遮断棒を置く。
		const double half=edge.totalWidth()*.5;
		Vec3 lastA=center-across*half,lastB=center+across*half;
		for (int i=1;i<=rail.terminal->pathLength;++i)
		{
			const double t=Clamp((i-4.)/12.,0.,1.);
			const double width=Math::Lerp(half,1.08,Clamp(i/7.,0.,1.));
			const Vec3 axis=center+along*i+across*(Sin(i*.17)*1.5*t);
			const auto rim=[&](double side)
			{
				const Vec3 p=axis+across*(side*width);
				const Vec3 g=groundPosition(world,p);
				return Vec3{p.x,Max(g.y+.13,Math::Lerp(center.y,g.y+.13,Clamp(i/3.,0.,1.))),p.z};
			};
			const Vec3 a=rim(-1.),b=rim(1.);
			if (i<6) { doubleQuad(result.shotcrete,lastA,a,b,lastB); }
			else
			{
				// 林内で二筋の轍だけが細く残り、草地に消える。
				const auto rut=[&](Vec3 left,Vec3 right,double at,int step)
				{
					const Vec3 p=left.lerp(right,at);
					return Vec3{p.x,groundPosition(world,p).y+.075+.08*Clamp((10.-step)/5.,0.,1.),p.z};
				};
				const auto widthAt=[](int step){ return .105*Clamp((27.-step)/10.,.04,1.); };
				for (const double at : {.19,.81})
				{
					doubleQuad(result.shotcrete,rut(lastA,lastB,at-widthAt(i-1),i-1),rut(a,b,at-widthAt(i),i),
						rut(a,b,at+widthAt(i),i),rut(lastA,lastB,at+widthAt(i-1),i-1));
				}
			}
			if (i<4)
			{
				for (const auto& [p,q] : {std::pair{lastA,a},std::pair{lastB,b}})
				{
					doubleQuad(result.wall,p,q,groundPosition(world,q)-up*.25,groundPosition(world,p)-up*.25);
				}
			}
			lastA=a;lastB=b;
		}
		const Vec3 gate=center-along*1.2;
		for (const double side : {-1.,1.})
		{
			const Vec3 pivot=gate+across*(side*(half-.33));
			TreeGeometry::branch(result.posts,pivot,pivot+up*1.33,.095);
			TreeGeometry::branch(result.reflectors,pivot+up*1.32,pivot+up*1.45,.105);
			const Vec3 crossbar=pivot+up*1.03,tip=gate+up*1.03+across*(side*.04);
			for (int i=0;i<7;++i)
			{
				TreeGeometry::branch(i%2 ? result.posts : result.reflectors,crossbar.lerp(tip,i/7.),crossbar.lerp(tip,(i+1)/7.),.086);
			}
			TreeGeometry::branch(result.rail,pivot+up*.32,tip,.045);
		}
	}
	// 一本道では交差点用の余白を空けず、接続先と同じ断面まで擁壁と法枠を延ばす。
	if (rail.wallStart) { start=0; }
	if (rail.wallEnd) { end=curve.totalLength; }
	for (const int side : {-1,1})
	{
		// 格子の稜線を長い平面でまたぐと途中で地面に埋まる。法枠は梁1本ごとに地形を拾う。
		const float step=edge.designGrade && edge.roadType==RoadType::Arterial ? 2.f : kStationSpacing;
		const int segments=Max(1,static_cast<int>(Ceil((end-start)/step)));
		for (int station=0;station<segments;++station)
		{
			const float arc=station==0 ? start : start+(end-start)*station/segments;
			const float finish=station+1==segments ? end : start+(end-start)*(station+1)/segments;
			if (!RoadEnvironment::outdoorSpan(world,curve,arc,finish,edge.useElevation || edge.tunnel)) { continue; }
			Vec3 a=curve.positionAt(arc),b=curve.positionAt(finish);
			a.y=RoadGeometry::surfaceY(edge,a,world.sampleHeight(static_cast<float>(a.x),static_cast<float>(a.z)));
			b.y=RoadGeometry::surfaceY(edge,b,world.sampleHeight(static_cast<float>(b.x),static_cast<float>(b.z)));
			const Vec3 rightA=rail.wallStart && station==0 ? rail.wallStart->right : tangentToRight(curve.tangentAt(arc));
			const Vec3 rightB=rail.wallEnd && station+1==segments ? rail.wallEnd->right : tangentToRight(curve.tangentAt(finish));
			const auto rangeA=RoadGeometry::structuralRangeAt(edge,arc/curve.totalLength),rangeB=RoadGeometry::structuralRangeAt(edge,finish/curve.totalLength);
			if (!rangeA.valid || !rangeB.valid) { continue; }
			double offsetA=rail.wallStart && station==0 ? rail.wallStart->offset[side<0 ? 0 : 1] : (side<0 ? rangeA.left : rangeA.right);
			double offsetB=rail.wallEnd && station+1==segments ? rail.wallEnd->offset[side<0 ? 0 : 1] : (side<0 ? rangeB.left : rangeB.right);
			if (rail.terminal && side==rail.terminal->side)
			{
				const Vec3 oldA=a+rightA*offsetA,oldB=b+rightB*offsetB;
				offsetA+=side*rail.terminal->shoulder(arc,curve.totalLength,side);
				offsetB+=side*rail.terminal->shoulder(finish,curve.totalLength,side);
				const Vec3 wideA=a+rightA*offsetA,wideB=b+rightB*offsetB;
				if (oldA!=wideA || oldB!=wideB)
				{
					doubleQuad(result.shotcrete,oldA,wideA,wideB,oldB);
					if (rail.terminal->atEnd ? station+1==segments : station==0)
					{
						const Vec3 p=rail.terminal->atEnd ? oldB : oldA,q=rail.terminal->atEnd ? wideB : wideA;
						doubleQuad(result.wall,p,q,groundPosition(world,q)-Vec3{0,.3,0},groundPosition(world,p)-Vec3{0,.3,0});
					}
				}
			}
			const Vec3 first=a+rightA*(offsetA+side*kWallOffset),last=b+rightB*(offsetB+side*kWallOffset);
			if (edge.useElevation) { continue; }
			Vec3 topA=groundPosition(world,first),topB=groundPosition(world,last);
			// 谷側は盛土の法面で路肩から地表までを閉じる。橋桁の下は空けたままにする。
			const double dropA = first.y - topA.y, dropB = last.y - topB.y;
			if (Max(dropA,dropB) > .12)
			{
				const auto toe = [&](Vec3 rim, Vec3 right, double drop)
				{
					const Vec3 foot = rim + right * (side * Clamp(drop * .31, .15, 2.4));
					return Vec3{foot.x, Min(rim.y,groundPosition(world,foot).y)-.25, foot.z};
				};
				const Vec3 rimA = a + rightA * (offsetA - side * .04) - Vec3{0,.025,0};
				const Vec3 rimB = b + rightB * (offsetB - side * .04) - Vec3{0,.025,0};
				const Vec3 footA=toe(first,rightA,dropA),footB=toe(last,rightB,dropB);
				if (Max(dropA,dropB)<.65)
				{
					doubleQuad(result.moss,rimA,rimB,footB,footA);
				}
				else
				{
					// 急な谷側では天端を路肩の直下に置き、根元ほど川側へ張り出す擁壁で盛土を受ける。
					const Vec3 up{0,1,0};
					concreteBeam(result.frame,rimA-up*.12,rimB-up*.12,up,.34,.105);
					doubleQuad(result.shotcrete,rimA,rimB,footB,footA);
					const double heightA=rimA.y-footA.y,heightB=rimB.y-footB.y;
					const auto course=[](Vec3 rim,Vec3 foot,double height,double depth)
					{
						return rim.lerp(foot,Min(1.,depth/height));
					};
					// 天端から一定の高さで目地を通し、谷底の凹凸に沿って最下段を切り詰める。
					const Vec3 outA=rightA*(side*.035),outB=rightB*(side*.035);
					const double maxDepth=Min(24.,Max(heightA,heightB));
					for (double depth=.16;depth<maxDepth;depth+=.65)
					{
						const Vec3 left=course(rimA,footA,heightA,depth)+outA;
						const Vec3 right=course(rimB,footB,heightB,depth)+outB;
						const Vec3 bottomA=course(rimA,footA,heightA,depth+.61)+outA;
						const Vec3 bottomB=course(rimB,footB,heightB,depth+.61)+outB;
						const double inset=station%3==0 ? .015 : 0.;
						if (left.distanceFromSq(bottomA)>.0001 && right.distanceFromSq(bottomB)>.0001)
						{
							doubleQuad(result.wall,left.lerp(right,inset),right,bottomB,bottomA.lerp(bottomB,inset));
							doubleQuad(result.wall,left-outA,right-outB,right,left);
						}
					}
					// 橋へ切り替わる端で盛土の中が見えないように小口を床版まで巻き込む。
					const auto closeEnd=[&](Vec3 center,Vec3 rim,Vec3 foot)
					{
						const Vec3 inner=center-up*.08;
						const Vec3 bottom{inner.x,Min(foot.y,groundPosition(world,center).y-.25),inner.z};
						doubleQuad(result.wall,rim,inner,bottom,foot);
					};
					if (station==0 && dropA>.65) { closeEnd(a,rimA,footA); }
					if (station+1==segments && dropB>.65) { closeEnd(b,rimB,footB); }
				}
			}
			const double deckA = deckBottom(rail, first, first.y, .25);
			const double deckB = deckBottom(rail, last, last.y, .25);
			topA.y = Min(Max(first.y, topA.y) + .03, deckA);
			topB.y = Min(Max(last.y, topB.y) + .03, deckB);
			// 路肩が平らな切通しでも、その奥で山が立ち上がる区間には法枠を付ける。
			const bool cutSlope = edge.designGrade && edge.roadType == RoadType::Arterial
				&& groundPosition(world,first+rightA*(side*10.)).y > topA.y+3.2
				&& groundPosition(world,last+rightB*(side*10.)).y > topB.y+3.2;
			if (!cutSlope && Max(topA.y-first.y,topB.y-last.y)<TerrainSurfaceGeometry::kWallRelief) { continue; }
			// 切土の垂直面を閉じる。舗装上に土色の大きな面を重ねない。
			doubleQuad(result.wall,first-Vec3{0,.15,0},last-Vec3{0,.15,0},topB,topA);
			doubleQuad(result.wall,a+rightA*(offsetA-side*.03),b+rightB*(offsetB-side*.03),last,first);
			const Vec3 lipA=topA+rightA*(side*.20),lipB=topB+rightB*(side*.20);
			doubleQuad(result.wall,topA,topB,lipB,lipA);
			const double height=Min(topA.y-first.y,topB.y-last.y);
			// 橋下は垂直な擁壁で受け、切削前の斜面に沿う吹付や法枠を張らない。
			if ((cutSlope || height>=kSlopeProtectionWall) && !IsFinite(deckA) && !IsFinite(deckB))
			{
				// 擁壁の上の急な切土をモルタル吹付で覆い、法枠を斜面に沿って格子に組む。緩くなった所で止める。
				Vec3 previousA=topA,previousB=topB;
				for (int row=1;row<=kSlopeRows;++row)
				{
					const double reach=row*kSlopeStep;
					Vec3 nextA=groundPosition(world,first+rightA*(side*reach)),nextB=groundPosition(world,last+rightB*(side*reach));
					// 格子の一辺が路肩をまたぐ段もここで止める。
					const double margin = .3 + .5 * (nextA - nextB).xz().length();
					if (IsFinite(deckBottom(rail, (nextA + nextB) * .5, (a.y + b.y) * .5, margin))) { break; }
					const double rise=Min(nextA.y-topA.y,nextB.y-topB.y);
					if (rise<reach*kSlopeSteepness && !(cutSlope && row<=2)) { break; }
					if (Min(nextA.y-previousA.y,nextB.y-previousB.y)<-.5) { break; }
					// 斜面が途中で折れた場合も、吹付面が地中に潜らないよう区間中央の高さを使う。
					const Vec3 midpoint=(nextA+nextB)*.5;
					const double cover=.18+Max(0.,groundPosition(world,midpoint).y-midpoint.y);
					nextA.y+=cover;nextB.y+=cover;
					doubleQuad(result.shotcrete,previousA,previousB,nextB,nextA);
					Vec3 normal=(previousB-previousA).cross(nextA-previousA);
					if (normal.lengthSq()<.0001) { break; }
					normal.normalize();
					if (normal.y<0) { normal=-normal; }
					concreteBeam(result.frame,nextA,nextB,normal,.22,.18);
					concreteBeam(result.frame,previousA,nextA,normal,.24,.20);
					if (row==1) { concreteBeam(result.frame,topA,topB,normal,.32,.22); }
					if (station+1==segments && !rail.wallEnd) { concreteBeam(result.frame,previousB,nextB,normal,.24,.20); }
					previousA=nextA;previousB=nextB;
				}
			}
			for (int patch=0;patch<5;++patch)
			{
				const double seed=station*13.0+patch*7.0+edge.id;
				if (Sin(seed*3.713)<.22) { continue; }
				const double fraction=(patch+.4+.3*Sin(seed*2.74))/5;
				const double bottom=.01+height*(.035+.05*(1+Sin(seed)));
				const double rise=Min(height-bottom,.09+height*(.035+.035*(1+Cos(seed*.7))));
				if (rise<=.05) { continue; }
				const Vec3 across=first.lerp(last,Min(1.0,fraction+.14))-first.lerp(last,fraction);
				const Vec3 base=first.lerp(last,fraction)-rightA*(side*.018)+Vec3{0,bottom,0};
				doubleQuad(result.moss,base,base+across,base+across*.8+Vec3{0,rise*.82,0},base+Vec3{0,rise,0});
			}
		}
	}
	return result;
}

MountainRoadGeometry::Geometry MountainRoadGeometry::build(const RoadEdge& edge,const CubicBezier& curve,const World& world,const GuardRail& rail,float start,float end)
{
	return buildMountainGeometry(edge,curve,world,rail,start,end);
}
MountainRoadGeometry::Geometry MountainRoadGeometry::build(const RoadEdge& edge,const CubicBezier& curve,const HeightSnapshot& world,const GuardRail& rail,float start,float end)
{
	return buildMountainGeometry(edge,curve,world,rail,start,end);
}
