#include "RoadRenderer.hpp"
#include "MeshGeometry.hpp"
#include "../world/ServiceArea.hpp"
#include "../gen/ExpresswayCrossSection.hpp"
#include "../gen/GenerationSettings.hpp"
#include "../road/RoadGeometry.hpp"
#include "../road/JunctionGeometry.hpp"

using MeshGeometry::appendOrientedBox;

/// @file
/// @brief 高速道路の施設（料金所・分岐点滅灯・PA/SA）。料金所は NEXCO 設計要領の寸法、点滅灯は CSL の道路テーマ MOD を簡略化したもの。

namespace
{
	/// @brief 施設ごとの材質。
	enum FacilityMaterial : size_t { Canopy, Steel, Concrete, Booth, Etc, General, Housing, LampUpper, LampLower, Asphalt, Paint, Frame, Wall, Roof, Glass, CushionRed, CushionWhite,
		Fascia, Soffit, Downlight, IslandTop, Yellow, Black, SignalGreen, Turf, Leaves, Shade, RestPavement, MaterialCount };

	/// @brief 施設の直線標示。施設原点からの縦横距離と、縦軸からの角度で保持する。
	void addStroke(Array<RoadMarkingPlacement>& out,int edgeId,Vec2 a,Vec2 b,double width,
		RoadMarkingKind kind=RoadMarkingKind::LaneLine)
	{
		const Vec2 span=b-a;
		if (span.lengthSq()<.001) { return; }
		RoadMarkingPlacement p;
		p.edgeId=edgeId;
		p.shape=MarkingForm::FacilityStroke;
		p.kind=kind;
		p.arcOffset=static_cast<float>((a.x+b.x)*.5);
		p.lateralCenter=static_cast<float>((a.y+b.y)*.5);
		p.length=static_cast<float>(span.length());
		p.width=static_cast<float>(width);
		p.angleOffset=static_cast<float>(Atan2(span.y,span.x));
		out << p;
	}

	/// @brief 施設座標を道路・駐車場の座標に戻す。高さと外周は投影先の舗装が決める。
	template<class ToWorld>
	MeshData facilityPaint(const Array<RoadMarkingPlacement>& strokes,const ToWorld& toWorld)
	{
		MeshData mesh;
		for (const auto& p : strokes)
		{
			const Vec2 center{p.arcOffset,p.lateralCenter};
			const Vec2 axis{Cos(p.angleOffset),Sin(p.angleOffset)};
			const Vec2 half=axis*(p.length*.5),side=Vec2{-axis.y,axis.x}*(p.width*.5);
			const auto base=static_cast<uint32>(mesh.vertices.size());
			for (const auto v : {center-half-side,center-half+side,center+half-side,center+half+side})
			{
				mesh.vertices << Vertex3D{Float3{toWorld(v)},Float3{0,1,0},Float2{0,0}};
			}
			mesh.indices << TriangleIndex32{base,base+1,base+2} << TriangleIndex32{base+2,base+1,base+3};
		}
		return mesh;
	}

	/// @brief 取付部の各車線の左右端と中心線をたどり、拡幅・合流の標示を実際の舗装に投影する。
	void appendTollGuidance(std::array<MeshData,MaterialCount>& meshes,const RoadNetwork& roads,
		const RoadEdge& booths,const World& world)
	{
		for (const int end : {booths.nodeA,booths.nodeB})
		{
			const auto* node=roads.getNode(end);
			if (!node || node->attachments.size()!=2) { continue; }
			for (const auto& arm : node->attachments)
			{
				const auto* edge=roads.getEdge(arm.edgeId);
				if (!edge || edge->id==booths.id || edge->roadType!=RoadType::Expressway ||
					edge->lanes.size()!=booths.lanes.size() || edge->lanes.size()<4) { continue; }
				const auto curve=roads.getBezier(edge->id);
				if (!curve || curve->totalLength<1.f) { continue; }
				const bool atB=edge->nodeB==end;
				const double length=curve->totalLength;
				// すり付けと料金所が共有する継ぎ目の舗装も投影先に含める。
				const double start=0.;
				const double finish=length-(atB ? edge->cutoffA : edge->cutoffB);
				const auto parameter=[&](double d){ return static_cast<float>(atB ? 1.-d/length : d/length); };
				const auto pos=[&](double d,double offset)
				{
					const float arc=parameter(d)*curve->totalLength;
					return curve->positionAt(arc)+tangentToRight(curve->tangentAt(arc))*offset;
				};
				// 幅が変わる分離帯の端面を閉じ、舗装が切れる継ぎ目まで島の縁石を延ばす。
				const auto& inner=edge->lanes[edge->lanes.size()-2];
				const auto median=[&](double d,double side)
				{
					const float half=Math::Lerp(inner.offsetA_L,inner.offsetB_L,parameter(d));
					auto center=pos(d,0);
					auto point=pos(d,half*side);
					point.y=RoadGeometry::furnitureBaseY(*edge,center,
						world.sampleHeight(static_cast<float>(center.x),static_cast<float>(center.z)))+.21;
					return point;
				};
				for (double d=0;d<finish;d+=2.)
				{
					const double e=Min(d+2.,finish);
					const Vec3 a=pos(d,0),b=pos(e,0);
					auto slab=MeshData::Box(Float3{0,0,0},Float3{1,1,1});
					const float angle=static_cast<float>(Atan2(b.z-a.z,b.x-a.x));
					for (auto& v : slab.vertices)
					{
						const auto point=median(v.pos.x<0 ? d : e,(v.pos.z<0)==atB ? -1. : 1.);
						const float low=v.pos.y<0 ? .65f : 0.f;
						v.pos=Float3{point}-Float3{0,low,0};
						const auto n=v.normal;
						v.normal=Float3{n.x*Cos(angle)-n.z*Sin(angle),n.y,n.x*Sin(angle)+n.z*Cos(angle)};
					}
					MeshGeometry::appendMeshData(meshes[Concrete],slab);
				}
				Array<RoadMarkingPlacement> white,blue;
				const Vec3 origin=pos(0,0);
				const auto toWorld=[&](Vec2 v) { return origin+Vec3{v.x,0,v.y}; };
				const auto strip=[&](Array<RoadMarkingPlacement>& strokes,Vec3 a,Vec3 b,double width,
					RoadMarkingKind kind=RoadMarkingKind::LaneLine)
				{
					addStroke(strokes,edge->id,(a-origin).xz(),(b-origin).xz(),width,kind);
				};
				for (size_t i=0;i<edge->lanes.size();++i)
				{
					const auto& lane=edge->lanes[i];
					const bool inbound=(lane.dir==LaneDir::Forward)==atB;
					const auto axis=[&](double d,double x=0.) { return pos(d,lane.centerAt(parameter(d))+x); };
					// 合流側は短い破線で先を示し、進入側は島の鼻へ向けて白い導流線を広げる。
					if (i>0 && lane.dir==edge->lanes[i-1].dir)
					{
						const auto& other=edge->lanes[i-1];
						const auto divider=[&](double d,double side)
						{
							const float t=parameter(d);
							const double a=Math::Lerp(other.offsetA_R,other.offsetB_R,t);
							const double b=Math::Lerp(lane.offsetA_L,lane.offsetB_L,t);
							return pos(d,(a+b)*.5+side*Max(0.,(b-a)*.5-.08));
						};
						const double split=Min(finish,start+(finish-start)*(inbound ? .72 : .48));
						for (const double side : {-1.,1.})
						{
							strip(white,divider(start,side),divider(split,0),.16);
						}
						for (double d=split+1.5;d<finish-.5;d+=4.) { strip(white,divider(d,0),divider(Min(finish,d+2.),0),.16); }
						for (double d=start+1.;d<split-2.;d+=2.4)
						{
							const double extent=Min(1.,(split-d)/(split-start)*1.35);
							strip(white,divider(d,-extent),divider(d+.65,extent),.24,RoadMarkingKind::ZebraZone);
						}
					}
					if (finish-start<9.) { continue; }
					const double arrow=start+(finish-start)*(inbound ? .62 : .48);
					const double direction=inbound ? -1. : 1.;
					strip(white,axis(arrow-2.*direction),axis(arrow+2.*direction),.23,RoadMarkingKind::DirectionArrow);
					for (const double side : {-1.,1.})
					{
						strip(white,axis(arrow+.25*direction,side*.68),axis(arrow+2.*direction),.24,RoadMarkingKind::DirectionArrow);
					}
					if (!inbound) { continue; }
					const bool dedicated=Abs(lane.centerAt(parameter(start)))<4.;
					if (dedicated) { strip(blue,axis(start),axis(start+Min(8.,(finish-start)*.32)),2.7); }
					for (int j=0;j<4;++j)
					{
						const double d=finish-1.-j*1.45;
						if (d<=arrow+2.5) { break; }
						for (const double side : {-1.,1.}) { strip(white,axis(d,side*.85),axis(d,side*1.43),.25); }
					}
				}
				auto surface=RoadGeometry::roadbedSurface(*edge,*curve,world);
				MeshGeometry::appendMeshData(surface,JunctionGeometry::build(roads,end,false,&world).asphalt);
				MeshGeometry::appendMeshData(meshes[Paint],RoadGeometry::projectMarking(facilityPaint(white,toWorld),surface));
				MeshGeometry::appendMeshData(meshes[Etc],RoadGeometry::projectMarking(facilityPaint(blue,toWorld),surface));
			}
		}
	}

	/// @brief IC の料金所（NEXCO 設計要領 第六集の寸法）。base は屋根の中心の路面、tangent は連絡路の A→B（出口の進行方向）。
	/// @details アイランド・ブース・発進制御機（開閉バー）・路側表示器・ETC アンテナ・屋根（幕板と天井の照明）・
	///   高所照明・料金所事務所を置く。車線表示板（ETC 専用など）は案内標識として幕板の前に付く。
	void appendTollGate(std::array<MeshData, MaterialCount>& meshes, Vec3 base, Vec2 tangent,const RoadEdge& booths)
	{
		using Toll = ExpresswayCrossSection::TollPlazaLayout;
		const auto& layout = Toll::get();
		const Vec2 right{ tangent.y, -tangent.x };
		const float yaw = static_cast<float>(std::atan2(tangent.y, tangent.x));
		const auto at = [&](double along, double lateral, double up) { return Vec3{ base.x + tangent.x * along + right.x * lateral, base.y + up, base.z + tangent.y * along + right.y * lateral }; };
		const auto box = [&](size_t material, double along, double lateral, double bottom, double length, double height, double width)
		{
			appendOrientedBox(meshes[material], at(along, lateral, bottom + height * .5), Float3{ static_cast<float>(length), static_cast<float>(height), static_cast<float>(width) }, yaw);
		};
		Array<RoadMarkingPlacement> etcBands,borders,dashes,stops,stalls;
		const auto addBand=[&](Array<RoadMarkingPlacement>& out,double x,double z,double length,double width,
			RoadMarkingKind kind=RoadMarkingKind::LaneLine)
		{
			addStroke(out,booths.id,{x-length*.5,z},{x+length*.5,z},width,kind);
		};
		constexpr double curb = Toll::kIslandCurb + .05, clearance = Toll::kCanopyClearance, halfCanopy = Toll::kCanopyLength * .5;
		constexpr double fasciaHeight = 1.5, roofTop = clearance + fasciaHeight;
		// 屋根の長辺の軒は、最も外のアイランドの中心から 7.1m。
		double outerLeft = Math::Inf, outerRight = -Math::Inf;
		for (const auto& island : layout.islands)
		{
			outerLeft = Min(outerLeft, static_cast<double>(island.left + island.width * .5f));
			outerRight = Max(outerRight, static_cast<double>(island.left + island.width * .5f));
		}
		const double canopyLeft = outerLeft - Toll::kCanopyEave, canopyRight = outerRight + Toll::kCanopyEave;
		const double canopyWidth = canopyRight - canopyLeft, canopyMid = (canopyLeft + canopyRight) * .5;
		const auto islandAt = [&](float edge, bool leftEdge) -> const ExpresswayCrossSection::TollIsland*
		{
			for (const auto& island : layout.islands) { if (Abs((leftEdge ? island.left : island.left + island.width) - edge) < .01f) { return &island; } }
			return nullptr;
		};

		// ---- アイランド: 縁石で囲ったコンクリートの島。進入側の鼻に黄黒の衝撃緩衝材と黄色の防護ポール ----
		for (const auto& island : layout.islands)
		{
			const double middle = island.left + island.width * .5, length = island.to - island.from;
			const double mid=(island.from+island.to)*.5;
			box(Concrete,mid,middle,-.08,length-1.6,curb+.08,island.width);
			box(IslandTop,mid,middle,curb,length-1.6,.018,island.width-.28);
			for (const double sign : {-1.,1.})
			{
				const double nose=sign<0 ? island.from : island.to;
				auto tip=MeshData::Cylinder(Float3{0,0,0},1.,curb+.08,20);
				const Vec3 center=at(nose-sign*.8,middle,(curb-.08)*.5);
				for (auto& vertex : tip.vertices)
				{
					const Vec3 offset{vertex.pos};
					vertex.pos=Float3{center+Vec3{tangent.x,0,tangent.y}*(offset.x*.8)
						-Vec3{right.x,0,right.y}*(offset.z*island.width*.5)+Vec3{0,offset.y,0}};
					vertex.pos.y-=.002f;
					const Vec3 normal{vertex.normal};
					vertex.normal=Float3{tangent.x*normal.x-right.x*normal.z,normal.y,tangent.y*normal.x-right.y*normal.z};
				}
				MeshGeometry::appendMeshData(meshes[Concrete],tip);
				const bool entry=sign<0 ? island.from<=-Toll::kExitUpstream+.01 : island.to>=Toll::kEntranceUpstream-.01;
				if (!entry) { continue; }
				// 防護材は島の内側。前面に反射板を並べて遠方からも鼻の向きが分かるようにする。
				const double face=nose-sign*.55;
				box(Black,face-sign*.83,middle,curb,1.66,.72,1.62);
				for (int band=-2;band<=2;++band)
				{
					auto tape=MeshData::Box(Float3{0,0,0},Float3{.04f,.71f,.158f});
					for (auto& v : tape.vertices) { v.pos.z+=v.pos.y*.4f; }
					MeshGeometry::rotateMeshY(tape,0,0,yaw);
					const auto origin=Float3{at(face+sign*.023,middle+band*.3,curb+.36)};
					for (auto& v : tape.vertices) { v.pos+=origin; }
					MeshGeometry::appendMeshData(meshes[Yellow],tape);
				}
				box(Yellow,face-sign*.83,middle,curb+.72,1.66,.075,1.62);
				for (double side : {-1.,1.})
				{
					const double x=middle+side*.74;
					box(Yellow,face-sign*2.05,x,curb,.16,1.12,.16);
					box(Paint,face-sign*2.05,x,curb+.76,.18,.14,.18);
				}
			}
		}

		// ---- レーンごとの設備 ----
		for (const auto& lane : layout.lanes)
		{
			// 進行方向（along の向き）と、運転者の右のアイランド（ブースを置く）。
			const double travel = lane.exit ? 1.0 : -1.0, middle = lane.left + lane.width * .5;
			const auto* boothIsland = lane.exit ? islandAt(lane.left + lane.width, true) : islandAt(lane.left, false);
			const auto* farIsland = lane.exit ? islandAt(lane.left, false) : islandAt(lane.left + lane.width, true);
			const bool etc = lane.kind != ExpresswayCrossSection::TollLaneKind::General;
			// 旧セーブの一般レーンは収受設備だけがあり、道路には走行用の車線がない。
			const bool open=booths.lanes.any([&](const Lane& l)
			{
				return l.op==OpState::Open && (l.dir==LaneDir::Forward)==lane.exit && Abs(l.centerAt(.5f)-middle)<.25;
			});
			const double run=lane.exit ? Toll::kExitUpstream : Toll::kEntranceUpstream;
			const double end=lane.exit ? Toll::kExitDownstream : Toll::kEntranceDownstream;
			if (lane.kind==ExpresswayCrossSection::TollLaneKind::EtcOnly)
			{
				addBand(etcBands,-travel*(run+2.6)*.5,middle,run-1.4,2.7);
			}
			for (const double side : {-1.,1.})
			{
				addBand(borders,travel*(end-run)*.5,middle+side*(lane.width*.5-.17),run+end,.14);
			}
			// 島の終端から次のすり付けまでにも車線の中心が分かるよう、短い破線を残す。
			const double limit=lane.exit ? Toll::kEntranceUpstream : Toll::kExitUpstream;
			for (const double side : {-1.,1.})
			{
				const double lateral=middle+side*(lane.width*.5-.17);
				for (double d=end+1.5;d<limit-.5;d+=4.)
				{
					const double len=Min(2.15,limit-d);
					addBand(dashes,travel*(d+len*.5),lateral,len,.14);
				}
			}
			// 通過可否を屋根の車線表示と同じ中心線上に示す。
			const double light=-travel*(halfCanopy+.18);
			box(Frame,light,middle,clearance-.45,.26,.43,1.02);
			for (int n=-3;n<=3;++n)
			{
				const double baseY=open ? clearance-.405+Abs(n)*.045 : clearance-.27+n*.045;
				box(open ? SignalGreen : CushionRed,light-travel*.14,middle+n*.064,baseY,.035,.082,.083);
				if (!open && n!=0) { box(CushionRed,light-travel*.14,middle+n*.064,clearance-.27-n*.045,.035,.082,.083); }
			}
			if (open) { box(SignalGreen,light-travel*.14,middle,clearance-.35,.035,.26,.085); }
			if (boothIsland)
			{
				const double islandMiddle = boothIsland->left + boothIsland->width * .5;
				// 料金収受ブース 2.8 × 1.6 × 2.5m: 白い箱に、レーン側と前後の窓、軒の出た屋根。
				box(Booth, 0, islandMiddle, curb, 2.8, 2.5, 1.6);
				box(Glass, 0, islandMiddle, curb + 1.0, 2.5, 1.1, 1.64);
				box(Glass, 0, islandMiddle, curb + 1.0, 2.84, 1.1, 1.2);
				box(Roof, 0, islandMiddle, curb + 2.5, 3.2, .18, 2.0);
				for (const double side : {-1.,1.})
				{
					box(Steel,side*.68,islandMiddle,curb+.96,.065,1.23,1.68);
					box(Steel,side*1.44,islandMiddle,curb+1.54,.08,.065,1.37);
					box(General,0,islandMiddle+side*.816,curb+.67,2.8,.18,.04);
					box(Frame,0,islandMiddle+side*.85,curb+.96,2.78,.08,.16);
				}
				box(Frame,0,islandMiddle,curb+.04,2.83,.2,1.63);
				box(Downlight,-travel*1.43,islandMiddle,curb+2.24,.1,.11,1.25);
				// 路側表示器（「↑ETC」を示す表示板）: ブースの手前の島の上、運転者の目の高さ。
				if (etc)
				{
					const double display = -travel * 7.0;
					box(Steel, display, islandMiddle, curb, .1, 1.2, .1);
					box(Frame, display, islandMiddle, curb + 1.2, .2, .45, .6);
					box(open ? SignalGreen : CushionRed, display - travel * .11, islandMiddle, curb + 1.3, .02, .25, .45);
				}
				// 通行中はバーを島内に上げ、閉鎖中のレーンだけを横棒で塞ぐ。
				const double gate=travel*3.15, pivot=islandMiddle-travel*.72;
				box(Housing,gate,pivot,curb,.46,1.1,.38);
				box(Frame,gate,pivot,curb+.98,.51,.24,.41);
				for (int stripe=0;stripe<8;++stripe)
				{
					const auto color=stripe%2 ? Paint : CushionRed;
					const double d=.19+stripe*.38;
					if (open) { box(color,gate,pivot,curb+1.02+d,.12,.38,.11); }
					else { box(color,gate,pivot-travel*d,curb+1.06,.12,.11,.38); }
				}
			}
			// 一般・ETC/一般レーンはブースの横に停止線。
			if (lane.kind != ExpresswayCrossSection::TollLaneKind::EtcOnly) { addBand(stops,-travel*1.6,middle,.45,lane.width,RoadMarkingKind::StopLine); }
			// 車線の入口の信号（緑の↓）を島の鼻の柱に。
			if (farIsland)
			{
				const double nose = lane.exit ? -Toll::kExitUpstream + 4.0 : Toll::kEntranceUpstream - 4.0;
				const double post = farIsland->left + farIsland->width * .5;
				box(Steel, nose, post, curb, .14, 2.8, .14);
				box(Frame, nose, post, curb + 2.6, .3, .55, .55);
				box(open ? SignalGreen : CushionRed,nose-travel*.16,post,curb+2.72,.035,.29,.29);
				box(Black,nose-travel*.24,post,curb+3.14,.46,.055,.62);
			}
			// ETC 路側アンテナ: 屋根の進入側の梁から車線の上に吊る（一般レーンはなし）。
			if (etc)
			{
				const double antenna = -travel * (halfCanopy - .8);
				box(Soffit, antenna, middle, clearance - .3, .35, .5, .7);
			}
		}

		// ---- 屋根: 幕板で囲った平屋根と、照明を並べた天井。柱は各アイランドに 2 本 ----
		box(Roof, 0, canopyMid, roofTop - .25, Toll::kCanopyLength, .25, canopyWidth);
		box(Soffit, 0, canopyMid, clearance + .2, Toll::kCanopyLength - .3, .08, canopyWidth - .3);
		for (const double end : { -1.0, 1.0 })
		{
			box(Fascia, end * (halfCanopy - .08), canopyMid, clearance, .16, fasciaHeight, canopyWidth);
			box(General,end*halfCanopy,canopyMid,clearance,.075,.16,canopyWidth);
			box(Downlight,end*halfCanopy,canopyMid,clearance+.16,.065,.045,canopyWidth);
			box(Steel, end * (halfCanopy - .06), canopyMid, roofTop - .32, .2, .14, canopyWidth + .02);
			const double side = end < 0 ? canopyLeft : canopyRight;
			box(Fascia, 0, side - end * .08, clearance, Toll::kCanopyLength, fasciaHeight, .16);
		}
		for (double x=canopyLeft+.4;x<canopyRight-.1;x+=1.18)
		{
			box(Steel,0,x,roofTop,Toll::kCanopyLength-.24,.085,.064);
		}
		for (double lateral = canopyLeft + 1.5; lateral < canopyRight - 1.0; lateral += 3.0)
		{
			for (const double along : { -3.0, 0.0, 3.0 }) { box(Downlight, along, lateral, clearance + .14, .9, .06, .9); }
		}
		for (const auto& island : layout.islands)
		{
			const double middle = island.left + island.width * .5;
			for (const double along : {-4.8,4.8})
			{
				box(Steel,along,middle,curb,.45,clearance+.2-curb,.45);
				box(Frame,along,middle,curb,.65,.51,.65);
				box(Yellow,along,middle,curb+.51,.49,.11,.49);
				box(Steel,along,middle,clearance-.21,.66,.42,2.05);
			}
			box(Steel,0,middle,clearance-.17,Toll::kCanopyLength,.36,.5);
		}

		// ---- 広場の高所照明（料金所幅の半分以上の高さ）: 両側の防護柵の外 ----
		const double mast = Max(15.0, (layout.right - layout.left) * .55);
		for (const auto& [lateral, along] : { std::pair{ static_cast<double>(layout.left) - Toll::kOuterShoulder - 2.0, -16.0 }, std::pair{ static_cast<double>(layout.right) + Toll::kOuterShoulder + 2.0, 24.0 } })
		{
			box(Steel, along, lateral, -3.0, .6, mast + 3.0, .6);
			box(Housing, along, lateral, mast - .4, 2.4, .6, 2.4);
			box(Downlight, along, lateral, mast - .45, 2.0, .06, 2.0);
		}

		// ---- 料金所事務所（出口側）: 車線端の縁石から 5m 以上離した 2 階建て、前に駐車場 ----
		const double officeNear = layout.left - Toll::kOuterShoulder - 6.0, officeDepth = 11.0, officeLength = 22.0, officeAlong = Toll::kExitDownstream + officeLength * .5 + 2.0;
		const double officeMiddle = officeNear - officeDepth * .5;
		box(Concrete, officeAlong - 6.0, officeMiddle - 2.0, -4.0, officeLength + 20.0, 4.05, officeDepth + 10.0);
		box(Wall, officeAlong, officeMiddle, 0, officeLength, 7.0, officeDepth);
		for (const double floor : { 1.0, 4.4 })
		{
			box(Glass, officeAlong, officeMiddle, floor, officeLength - 1.5, 1.4, officeDepth + .06);
			box(Glass, officeAlong, officeMiddle, floor, officeLength + .06, 1.4, officeDepth - 1.5);
		}
		box(Roof, officeAlong, officeMiddle, 7.0, officeLength + .6, .4, officeDepth + .6);
		box(Asphalt, officeAlong - officeLength * .5 - 7.0, officeMiddle, .05, 12.0, .03, officeDepth + 6.0);
		for (int stall = 0; stall < 5; ++stall)
		{
			addBand(stalls,officeAlong-officeLength*.5-12.+stall*2.5,officeMiddle,.12,5.);
		}
		// 料金所は通行帯と事務所前の舗装高が異なるため、各面ごとに描く。
		const auto drawBands=[&](const Array<RoadMarkingPlacement>& placements,size_t material,double bottom,double height)
		{
			for (const auto& p : placements) { box(material,p.arcOffset,p.lateralCenter,bottom,p.length,height,p.width); }
		};
		drawBands(etcBands,Etc,.036,.012);
		drawBands(borders,Paint,.048,.014);
		drawBands(dashes,Paint,.047,.012);
		drawBands(stops,Paint,.02,.02);
		drawBands(stalls,Paint,.08,.02);
	}

	/// @brief 休憩施設の一方通行の車路、前向き駐車列、歩道と売店。車体は駐車中も交通側が描く。
	void appendServiceArea(std::array<MeshData, MaterialCount>& meshes, const ServiceArea& a,int edgeId)
	{
		const float yaw = static_cast<float>(Atan2(a.along.z,a.along.x));
		const auto box = [&](size_t mat,double x,double z,double bottom,double w,double d,double h)
		{
			auto& mesh=meshes[mat];
			const size_t start=mesh.vertices.size();
			const Vec3 center=a.at(x,z,bottom+h*.5);
			appendOrientedBox(mesh,center,Float3{static_cast<float>(w),static_cast<float>(h),static_cast<float>(d)},yaw);
			for (size_t i=start;i<mesh.vertices.size();++i)
			{
				auto& v=mesh.vertices[i].pos;
				const Vec3 delta=Vec3{v}-center;
				v.y=static_cast<float>(v.y+a.at(x+delta.dot(a.along),z+delta.dot(a.left)).y-a.at(x,z).y);
			}
		};
		const auto fence=[&](double x,double z,double w)
		{
			if (w<.2) { return; }
			box(Steel,x,z,.53,w,.1,.22);
			for (int i=0;i<=Ceil(w/3.);++i) { box(Steel,x-w*.5+i*w/Ceil(w/3.),z,0,.09,.09,.73); }
		};
		// 舗装の両端をランプへ絞る。横断勾配の変化点で床版を分割。
		const double half=a.halfRow();
		const auto& settings=GenerationSettings::get();
		const double rampHalf=settings.expressway_rampLaneWidth*.5;
		// 外側と本線側で幅の異なるランプの路肩を、場内の舗装幅へ滑らかにすり付ける。
		const auto shoulder=[&](double x,double width)
		{
			return (rampHalf+width-2.5)*ServiceArea::blend(1.-(a.gate()-Abs(x))/(a.taper*.4));
		};
		const auto outer=[&](double x) { return a.boundary(x)+shoulder(x,settings.expressway_rampOuterShoulder); };
		MeshData pavement,paint;
		for (double x=-a.gate();x<a.gate();x+=2.)
		{
			const double end=Min(x+2.,a.gate());
			for (const auto [z0,z1] : {std::pair{-2.5,2.},std::pair{2.,12.},std::pair{12.,42.}})
			{
				if (Max(outer(x),outer(end))<=z0) { continue; }
				auto slab=MeshData::Box(Float3{0,0,0},Float3{1,1,1});
				for (auto& v : slab.vertices)
				{
					const double u=v.pos.x<0 ? x : end;
					const double inner=z0<0 ? z0-shoulder(u,settings.expressway_rampInnerShoulder) : z0;
					const double z=Min(outer(u),v.pos.z<0 ? inner : z1);
					v.pos=Float3{a.at(u,z,v.pos.y<0 ? -5. : 0.)};
					const auto n=v.normal;
					v.normal=Float3{a.along*n.x+a.left*n.z+Vec3{0,n.y,0}};
				}
				MeshGeometry::appendMeshData(meshes[RestPavement],slab);
				// 側面・底面は除き、塗装用に実際の舗装の上面だけを残す。
				slab.indices.remove_if([&](const auto& f) { return slab.vertices[f.i0].normal.y<.5f; });
				MeshGeometry::appendMeshData(pavement,slab);
			}
		}
		Array<RoadMarkingPlacement> markings;
		const auto toWorld=[&](Vec2 v) { return a.at(v.x,v.y); };
		const auto stripe=[&](Vec2 p,Vec2 q,double w=.17,RoadMarkingKind kind=RoadMarkingKind::LaneLine)
		{
			addStroke(markings,edgeId,p,q,w,kind);
		};
		const auto tree=[&](double x,double z)
		{
			const double size=1.55+.32*Sin(x);
			box(Housing,x,z,.1,.24,.24,2.8);
			for (int i=0;i<10;++i)
			{
				const double angle=i*2.4+x;
				auto clump=MeshData::Sphere(size*(i ? .68+.14*Sin(angle*3.) : 1.),5);
				for (auto& v : clump.vertices)
				{
					v.pos*=static_cast<float>(1.+.12*Sin(v.pos.x*13.+v.pos.z*6.+angle));
				}
				clump.translate(Float3{a.at(x+(i ? Cos(angle) : 0.),z+(i ? Sin(angle) : 0.),i ? 3.3+.35*Sin(angle) : 4.3)});
				MeshGeometry::appendMeshData(meshes[i%3 ? Leaves : Shade],clump);
			}
		};
		for (double sign : {-1.,1.})
		{
			fence(sign*(half+a.shopWidth*.5)*.5,a.door-.2,half-a.shopWidth*.5);
			// ランプ側の白線に合わせて路盤端から10cm内側に置く。
			const double laneEdge=rampHalf-.1;
			for (double x=0.;x<a.gate();x+=3.)
			{
				stripe({sign*x,-laneEdge},{sign*Min(x+3.,a.gate()),-laneEdge},.2);
			}
			for (double u=2.;u<=a.taper;u+=2.)
			{
				const double x=sign*(a.gate()-u);
				const auto outline=[&](double d){ return a.boundary(d)-(a.boundary(a.gate())-laneEdge); };
				stripe({x,outline(x)},{x+sign*2,outline(x+sign*2)},.2);
			}
			// 入口は車種別に分岐し、出口では両通路が合流。進路の間に残る面だけを島にする。
			const auto nose=[&](double t,double side)
			{
				const double u=a.taper*(.48+t*.62);
				return Vec2{sign*(a.gate()-u),a.truckRow*a.blend(u/a.taper)+side*5.5*Min(1.,t*2.2)};
			};
			MeshData island;
			Array<RoadMarkingPlacement> hatching;
			for (int i=0;i<=18;++i)
			{
				const double t=i/18.,next=(i+1)/18.;
				const auto base=static_cast<uint32>(island.vertices.size());
				for (double side : {-1.,1.})
				{
					const Vec2 p=nose(t,side);
					island.vertices << Vertex3D{Float3{a.at(p.x,p.y)},Float3{0,1,0},Float2{0,0}};
				}
				if (i>0) { island.indices << TriangleIndex32{base-2,base-1,base} << TriangleIndex32{base,base-1,base+1}; }
				if (i==18) { break; }
				for (double side : {-1.,1.}) { stripe(nose(t,side),nose(next,side),.24); }
			}
			// 外周の曲線の細かさとは独立に太い斜線を割り付け、幅の狭い先端では斜線を短くする。
			const int stripes=a.garden ? 5 : 10;
			for (int i=0;i<stripes;++i)
			{
				const double t=(i+.5)/10.;
				const double skew=.045*Min(1.,t*2.2);
				const Vec2 p=nose(t-skew,-1.),q=nose(t+skew,1.);
				const Vec2 overhang=(q-p).normalized()*.6;
				addStroke(hatching,edgeId,p-overhang,q+overhang,.82,RoadMarkingKind::ZebraZone);
			}
			MeshGeometry::appendMeshData(paint,RoadGeometry::projectMarking(facilityPaint(hatching,toWorld),island));
			stripe(nose(1.,-1.),nose(1.,1.),.24);
			if (a.garden)
			{
				const double x=sign*(a.gate()-.95*a.taper);
				box(Concrete,x,a.truckRow,0.,16.,7.4,.14);
				box(Turf,x,a.truckRow,.14,15.6,7.,.08);
				for (double dx : {-5.,0.,5.}) { tree(x+dx,a.truckRow+Sin(dx)); }
			}
			// 施設前の歩道の端に植込み。店舗入口と各車室からの徒歩経路は空ける。
			for (double u=a.shopWidth*.5+4.;u<half;u+=8.)
			{
				box(Turf,u*sign,a.door-1.,.11,6.,1.6,.15);
				tree(u*sign,a.door-1.);
			}
		}
		box(Concrete,0,a.walk+.6,-.02,2*half+9,4.8,.13);
		box(Yellow,0,a.walk-.8,.114,2*half+9,.18,.012);
		for (int i=0;i<a.count();++i)
		{
			const double x=a.bay(i);
			const bool heavy=a.heavy(i);
			const double w=heavy ? a.truckPitch : a.pitch;
			const Vec2 delta=heavy ? a.truckAxis*a.truckHalf : Vec2{0,ParkingLayout::kBayDepth*.5};
			const Vec2 center{x,heavy ? a.truckRow : a.row};
			const bool first=i==0 || i==a.cars;
			const double gap=first ? 0. : x-a.bay(i-1)-w;
			if (first || gap>.1)
			{
				const Vec2 start=center-Vec2{w*.5,0};
				stripe(start-delta,start+delta);
			}
			if (a.garden && !first && gap>5.9 && a.bay(i-1)*x>0)
			{
				const double mid=x-w*.5-3.;
				box(Concrete,mid,center.y,0.,4.8,heavy ? 2.2 : 5.3,.14);
				box(Turf,mid,center.y,.14,4.5,heavy ? 1.9 : 5.,.08);
				tree(mid,center.y);
			}
			const Vec2 end=center+Vec2{w*.5,0};
			stripe(end-delta,end+delta);
			if (!heavy)
			{
				for (double side : {-.74,.74}) { box(Concrete,x+side,a.row+1.52,0,.58,.16,.12); }
				stripe({x-w*.5,a.row+2.65},{x+w*.5,a.row+2.65},.12);
			}
		}
		for (double z=23.6;z<37.;z+=.86) { stripe({-1.9,z},{1.9,z},.42,RoadMarkingKind::Crosswalk); }
		for (double lane : {a.truckAisle,a.aisle})
		{
			for (double x=-half-8.;x<half+10.;x+=20.)
			{
				if (Abs(x)<5.) { continue; }
				stripe({x-1.9,lane},{x+1.9,lane},.22,RoadMarkingKind::DirectionArrow);
				for (double sign : {-1.,1.}) { stripe({x+.35,lane+sign*.62},{x+1.9,lane},.23,RoadMarkingKind::DirectionArrow); }
			}
		}
		MeshGeometry::appendMeshData(paint,facilityPaint(markings,toWorld));
		MeshGeometry::appendMeshData(meshes[Paint],RoadGeometry::projectMarking(paint,pavement));
		const double width=a.shopWidth;
		box(Concrete,0,a.door+5.,-5,width+1,10,5.11);
		box(Wall,0,a.door+5.,.11,width,10,4.);
		box(Wall,-width*.25,a.door+11.,-2.,width*.46,4.,5.4);
		box(Roof,-width*.25,a.door+11.,3.4,width*.46+.6,4.6,.32);
		box(Wall,width*.24,a.door+5.,4.52,width*.44,9.8,.78);
		box(IslandTop,width*.24,a.door+5.,5.3,width*.45,10.2,.24);
		for (double x=-width*.45;x<width*.45;x+=2.5)
		{
			box(Steel,x,a.door+5.,x>0 ? 5.55 : 4.54,.08,9.9,.05);
		}
		box(Roof,0,a.door+5.,4.11,width+.6,10.6,.42);
		box(Glass,0,a.door-.07,.65,width-2,.14,2.35);
		box(Housing,0,a.door-.2,.11,3.7,.2,2.95);
		box(Glass,0,a.door-.33,.14,3.3,.08,2.62);
		box(Steel,0,a.door-.42,.11,.07,.06,2.72);
		for (double x=2.;x<width*.5-.6;x+=2.)
		{
			for (double sign : {-1.,1.}) { box(Booth,x*sign,a.door-.2,.1,.14,.24,3.2); }
		}
		box(Soffit,0,a.door-1.1,3.18,width+1,3.,.25);
		box(General,0,a.door-2.62,3.4,width+1,.16,.56);
		box(Booth,0,a.door-2.74,3.5,4,.14,.36);
		for (double sign : {-1.,1.})
		{
			box(Steel,sign*(width*.5-.4),a.door-2.2,.11,.2,.2,3.1);
			for (double offset : {-1.1,1.1})
			{
				const double x=sign*width*.29;
				const double base=sign>0 ? 5.55 : 4.54;
				box(Steel,x,a.door+5.+offset,base,2.3,1.8,.78);
				box(Frame,x,a.door+5.+offset,base+.78,1.4,1.35,.05);
			}
			box(Steel,sign*(a.halfRow()+3),a.walk-1.,.11,.16,.16,6.);
			box(IslandTop,sign*(a.halfRow()+3),a.walk-1.7,6.,.44,1.6,.17);
			box(Downlight,sign*(a.halfRow()+3),a.walk-2.2,5.96,.36,.52,.04);
		}
	}

	void appendBlinker(std::array<MeshData, MaterialCount>& meshes, Vec3 base, Vec2 tangent)
	{
		const float yaw = static_cast<float>(std::atan2(tangent.y, tangent.x));
		const auto at = [&](double along, double up) { return Vec3{ base.x + tangent.x * along, base.y + up, base.z + tangent.y * along }; };
		MeshGeometry::appendMeshData(meshes[Steel], MeshData::Cylinder(Float3{ at(0, 1.1) }, .065, 2.2, 10));
		appendOrientedBox(meshes[Housing], at(0, 2.18), Float3{ .22f, .87f, .48f }, yaw);
		// 2 眼の灯器は上流（接近車両）側を向く。
		appendOrientedBox(meshes[LampUpper], at(-.13, 2.4), Float3{ .04f, .2f, .2f }, yaw);
		appendOrientedBox(meshes[LampLower], at(-.13, 1.97), Float3{ .04f, .2f, .2f }, yaw);
		// 分流鼻のクッションドラム: 赤白の帯を巻いた樹脂製の円筒を 2 列に並べる。
		const Vec2 right{ tangent.y, -tangent.x };
		for (int row = 0; row < 3; ++row)
		{
			for (const double side : { -.5, .5 })
			{
				if (row == 0 && side > 0) { continue; }
				const double along = -1.1 - row * 1.05, lateral = row == 0 ? 0.0 : side;
				const Vec3 drum{ base.x + tangent.x * along + right.x * lateral, base.y, base.z + tangent.y * along + right.y * lateral };
				for (int band = 0; band < 4; ++band)
				{
					MeshGeometry::appendMeshData(meshes[band % 2 == 0 ? CushionRed : CushionWhite], MeshData::Cylinder(Float3{ drum + Vec3{ 0, .12 + band * .225, 0 } }, .45, .225, 16));
				}
			}
		}
	}
}

Array<RoadRenderer::FacilityMesh> RoadRenderer::buildFacilityMeshes(const RoadNetwork& network, const RoadEdge& edge, const World& world) const
{
	const auto curve = network.getBezier(edge.id);
	if (!curve) { return {}; }
	std::array<MeshData, MaterialCount> meshes;
	for (const auto& object : network.objects())
	{
		if (object.id < 0 || object.parentEdgeId != edge.id
			|| (object.type != RoadObjectType::TollGate && object.type != RoadObjectType::DivergeBlinker && object.type != RoadObjectType::ServiceArea)) { continue; }
		const float arc = Clamp(object.arcPos, 0.0f, curve->totalLength);
		const Vec3 tangent3 = curve->tangentAt(arc);
		Vec2 tangent{ tangent3.x, tangent3.z };
		if (tangent.lengthSq() < 1e-9) { continue; }
		tangent.normalize();
		Vec3 base = curve->positionAt(arc) + tangentToRight(tangent3) * object.lateralOffset;
		const double terrain = world.sampleHeight(static_cast<float>(base.x), static_cast<float>(base.z));
		base.y = RoadGeometry::furnitureBaseY(edge, curve->positionAt(arc), edge.usesDesignHeight() ? curve->positionAt(arc).y : terrain);
		if (object.type == RoadObjectType::TollGate)
		{
			appendTollGuidance(meshes,network,edge,world);
			appendTollGate(meshes,base,tangent,edge);
		}
		else if (object.type == RoadObjectType::ServiceArea)
		{
			if (const auto a=ServiceArea::layout(edge,*curve,object,world)) { appendServiceArea(meshes,*a,edge.id); }
		}
		else { appendBlinker(meshes, base, tangent); }
	}
	static constexpr std::array<ColorF, MaterialCount> kColors{
		ColorF{ .80, .90, .88 }, ColorF{ .58, .60, .60 }, ColorF{ .66, .66, .62 }, ColorF{ .92, .92, .90 },
		ColorF{ .42, .20, .55 }, ColorF{ .10, .50, .26 }, ColorF{ .73, .50, .06 }, ColorF{ 1 }, ColorF{ 1 },
		ColorF{ .19, .19, .20 }, ColorF{ .92, .92, .90 },
		ColorF{ .12, .13, .16 }, ColorF{ .86, .82, .74 }, ColorF{ .30, .31, .33 }, ColorF{ .36, .48, .56 }, ColorF{ .78, .10, .08 }, ColorF{ .93, .93, .91 },
		ColorF{ .94, .94, .92 }, ColorF{ .78, .79, .78 }, ColorF{ 1.0, .98, .90 }, ColorF{ .72, .72, .69 }, ColorF{ .95, .76, .05 }, ColorF{ .08, .08, .09 }, ColorF{ .15, .95, .45 },
		ColorF{ .43, .52, .30 }, ColorF{ .30, .45, .25 }, ColorF{ .21, .35, .22 }, ColorF{ 1. } };
	Array<FacilityMesh> result;
	for (size_t i = 0; i < meshes.size(); ++i)
	{
		if (meshes[i].indices.isEmpty()) { continue; }
		const int phase = i == LampUpper ? 0 : i == LampLower ? 1 : -1;
		result << FacilityMesh{ Mesh{ meshes[i] }, kColors[i].removeSRGBCurve(), phase, i==RestPavement };
	}
	return result;
}

void RoadRenderer::drawFacilities(const RoadNetwork& network, const RoadEdge& edge, const World& world)
{
	auto found = m_facilityMeshCache.find(edge.id);
	if (found == m_facilityMeshCache.end())
	{
		if (!canBuildCache()) { return; }
		found = m_facilityMeshCache.emplace(edge.id, buildFacilityMeshes(network, edge, world)).first;
	}
	// 分岐点滅灯は上下の灯器を 0.5 秒ごとに交互点灯する（CSL AnimateBlinkers）。
	const int lit = static_cast<int>(Math::Floor(Scene::Time() / .5)) & 1;
	for (const auto& facility : found->second)
	{
		if (facility.asphalt)
		{
			const auto& def=m_partRegistry.get(U"roadbed_asphalt");
			const PartMeshEntry surface{{},def.color,def.texture ? &*def.texture : nullptr,RoadPartType::Roadbed,true};
			drawSurface(surface,facility.mesh);
			continue;
		}
		if (facility.blinkPhase < 0) { facility.mesh.draw(facility.color); continue; }
		facility.mesh.draw(facility.blinkPhase == lit ? ColorF{ 1.0, .57, .025 }.removeSRGBCurve() : ColorF{ .10, .055, .012 }.removeSRGBCurve());
	}
}
