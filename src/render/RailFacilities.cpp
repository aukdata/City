#include "RailFacilities.hpp"
#include "FrontageGeometry.hpp"
#include "RailStructure.hpp"
#include "BuildingSignage.hpp"
#include "../gen/GenerationSettings.hpp"

namespace RailFacilities
{
	namespace
	{
		void box(MeshData& mesh, const RailwaySite::Frame& frame, Vec3 center, Vec3 size)
		{
			RailStructure::prism(mesh,frame.point(0,0,center.z-size.z*.5),frame.point(0,0,center.z+size.z*.5),
				frame.right,frame.right,center.x,size.x*.5,center.y+size.y*.5,center.y-size.y*.5);
		}
		/// @brief 灯具は同じ基準点を照明地図と立体形状の両方に使う。
		void fixture(Geometry& geometry,Material material,const RailwaySite::Frame& frame,Vec3 center,Vec3 size)
		{
			box(geometry.parts[material],frame,center,size);
			if (material==Light)
			{
				const Vec3 p=frame.point(center.x,center.y,center.z);
				geometry.lamps << Float4{Float3{p},1.f};
			}
		}
		void gable(MeshData& mesh, const RailwaySite::Frame& frame, double left, double right, double start, double end, double eave, double ridge)
		{
			const double middle = (left+right)*.5;
			// 上面・下面・小口を閉じた2枚の屋根板にする。
			for (const auto span : {Vec2{left,middle},Vec2{middle,right}})
			{
				const double a = span.x == middle ? ridge : eave, b = span.y == middle ? ridge : eave;
				const Vec3 p = frame.point(span.x,a,start), q = frame.point(span.x,a,end), r = frame.point(span.y,b,end), s = frame.point(span.y,b,start);
				const Vec3 down{0,-.16,0};
				BridgeStructure::quad(mesh,p,q,r,s); BridgeStructure::quad(mesh,p+down,s+down,r+down,q+down);
				BridgeStructure::quad(mesh,p,p+down,q+down,q); BridgeStructure::quad(mesh,s,r,r+down,s+down);
				BridgeStructure::quad(mesh,p,s,s+down,p+down); BridgeStructure::quad(mesh,q,q+down,r+down,r);
			}
		}
		double groundAt(const World& world, Vec3 point) { return world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.z)); }
		/// @brief 地表の起伏を保つ厚み付き舗装。浮いた一枚板を広場全体へ置かない。
		void groundTile(MeshData& mesh,const World& world,const RailwaySite::Frame& frame,double left,double right,double start,double end,double lift)
		{
			Array<Vec3> corners{frame.point(left,0,start),frame.point(right,0,start),frame.point(right,0,end),frame.point(left,0,end)};
			for (auto& point : corners) { point.y = groundAt(world,point) + lift; }
			constexpr double kPavingThickness = .08;
			const Vec3 down{0,-kPavingThickness,0};
			const size_t top = mesh.vertices.size();
			BridgeStructure::quad(mesh,corners[0],corners[3],corners[2],corners[1]);
			// 舗石の目地は4mごとの地形分割と無関係に、広場・通路それぞれの軸で連続させる。
			for (size_t i=top; i<mesh.vertices.size(); ++i)
			{
				const Vec3 delta=Vec3{mesh.vertices[i].pos}-frame.origin;
				mesh.vertices[i].tex=Float2{static_cast<float>(delta.dot(frame.right)),static_cast<float>(delta.dot(frame.along))};
			}
			BridgeStructure::quad(mesh,corners[0] + down,corners[1] + down,corners[2] + down,corners[3] + down);
			for (size_t i = 0; i < corners.size(); ++i)
			{
				const size_t next = (i + 1) % corners.size();
				BridgeStructure::quad(mesh,corners[i],corners[next],corners[next] + down,corners[i] + down);
			}
		}
		/// @brief 植栽は位置と樹形だけを持ち、街路樹と同じ枝葉と遠景モデルを共有する。
		void tree(Geometry& geometry,Vec3 base,double height,bool shrub=false)
		{
			const uint32 seed=static_cast<uint32>(Abs(base.x*71+base.z*137));
			const float angle=static_cast<float>(seed%360)*static_cast<float>(1_deg);
			const float h=static_cast<float>(height*(.91+.017*(seed%12)));
			const float width=h*(shrub ? 1.55f : .88f);
			const uint8 model=shrub ? TreeInstanceRenderer::kShrubModel : static_cast<uint8>((seed/7)%4);
			geometry.trees << TreeInstance{{Float4{static_cast<float>(base.x),static_cast<float>(base.y),static_cast<float>(base.z),width},Float4{h,Cos(angle),Sin(angle),0}},model,static_cast<uint8>(seed%2)};
		}

		/// @brief 広場のラックごとに空き枠、塗装と前籠の有無を決める。
		void parkedBicycle(Geometry& geometry,const World& world,const RailwaySite::Frame& surface,
			double x,double z,bool sideways)
		{
			const Vec3 center=surface.point(x,0,z);
			const uint32 seed=static_cast<uint32>(Abs(center.x)*100)*2654435761u ^ static_cast<uint32>(Abs(center.z)*100)*2246822519u;
			if ((seed>>16)%10<3) { return; }
			const Vec3 axis=sideways ? surface.right : surface.along;
			const auto paint=(seed&4) ? Sash : ((seed&8) ? Glass : Timber);
			FrontageGeometry::bicycle(geometry.parts[Recess],geometry.parts[paint],geometry.parts[Steel],
				center.xz(),axis.xz(),groundAt(world,center)+.14,seed,
				[&](bool metal,Vec2 point,double y,double w,double h,double d)
				{
					const auto delta=Vec3{point.x,0,point.y}-surface.origin;
					box(geometry.parts[metal ? Steel : Recess],surface,{delta.dot(surface.right),y-surface.origin.y,delta.dot(surface.along)},
						sideways ? Vec3{w,h,d} : Vec3{d,h,w});
				});
		}

		/// @brief 主要駅の駅前広場。街路側にバス・タクシーの回転広場、駅側に植栽のある歩行者の広場を置く。
		void transitPlaza(Geometry& geometry,const World& world,const RailwaySite::Frame& station,const StationForecourt& site)
		{
			constexpr double kTileSize = 4;
			constexpr double kEntranceInset = 4;
			constexpr double kLaneWidth = 8.5;   // 停車帯とすれ違いの車線
			constexpr double kCurbWidth = .2;
			constexpr double kEdgeWalk = 2.4;    // 回転広場の外周の歩道
			const RailwaySite::Frame surface{site.origin,station.along,station.right};
			const double left = kEntranceInset - site.size.x, right = kEntranceInset, depth = site.size.y;
			const auto rotary=RailwaySite::transitCircle(station,site);
			const RectF circle=rotary.pavement;
			const RectF island = circle.stretched(-kLaneWidth);
			const auto region = [&](Material material,RectF area,double lift)
			{
				for (double z = area.y; z < area.y + area.h - .001; z += kTileSize)
				{
					for (double x = area.x; x < area.x + area.w - .001; x += kTileSize)
					{
						groundTile(geometry.parts[material],world,surface,x,Min(x + kTileSize,area.x + area.w),z,Min(z + kTileSize,area.y + area.h),lift);
					}
				}
			};
			// 車道を底に、外周の歩道と中央島を載せる。隅切りの縁石にも厚みを付ける。
			const double radius=rotary.radius;
			const double nose=island.w*.5;
			const auto top=[&](Vec2 at,double lift)
			{
				Vec3 p=surface.point(at.x,0,at.y);
				p.y=groundAt(world,p)+lift;
				return p;
			};
			const auto corner=[&](Material material,Vec2 pivot,Vec2 signs,double r,bool outer)
			{
				const double height=outer ? .12 : .17;
				const Vec2 apex=outer ? pivot+signs*r : pivot;
				const auto radial=[&](int section)
				{
					const double angle=section*(Math::HalfPi/12.);
					return Vec2{signs.x*Cos(angle),signs.y*Sin(angle)};
				};
				for (int i=0;i<12;++i)
				{
					Vec2 u=radial(i),v=radial(i+1);
					if ((signs.x==signs.y)!=outer) { std::swap(u,v); }
					const Vec2 a=pivot+u*r,b=pivot+v*r;
					auto& fill=geometry.parts[material];
					const uint32 base=static_cast<uint32>(fill.vertices.size());
					const Float3 normal{(top(a,height)-top(apex,height)).cross(top(b,height)-top(apex,height)).normalized()};
					for (const Vec2 p : {apex,a,b}) { fill.vertices << Vertex3D{Float3{top(p,height)},normal,Float2{p}}; }
					fill.indices << TriangleIndex32{base,base+1,base+2};
					const double edgeRadius=r+(outer ? -kCurbWidth : kCurbWidth);
					const Vec2 c=pivot+u*edgeRadius,d=pivot+v*edgeRadius;
					const double y=height+.025;
					BridgeStructure::quad(geometry.parts[Concrete],top(a,y),top(c,y),top(d,y),top(b,y));
					BridgeStructure::quad(geometry.parts[Concrete],top(c,y),top(c,.02),top(d,.02),top(d,y));
				}
			};
			region(Asphalt,circle,.045);
			for (const double sx : {-1.,1.})
			{
				const double cx=circle.center().x+sx*(circle.w*.5-radius);
				const double x=circle.center().x+sx*(circle.w*.5-kCurbWidth*.5);
				region(Concrete,{x-kCurbWidth*.5,circle.y+radius,kCurbWidth,circle.h-2*radius},.145);
				region(Concrete,{island.center().x+sx*(nose+kCurbWidth*.5)-kCurbWidth*.5,island.y+nose,kCurbWidth,island.h-2*nose},.195);
				for (const double sz : {-1.,1.})
				{
					const double cy=circle.center().y+sz*(circle.h*.5-radius);
					corner(Paving,{cx,cy},{sx,sz},radius,true);
					corner(Greenery,{island.center().x,island.center().y+sz*(island.h*.5-nose)},{sx,sz},nose,false);
				}
				const double y=circle.center().y+sx*(circle.h*.5-kCurbWidth*.5);
				region(Concrete,{circle.x+radius,y-kCurbWidth*.5,circle.w-2*radius,kCurbWidth},.145);
			}
			region(Paving,{left,0,kEdgeWalk,depth},.12);
			region(Paving,{left+kEdgeWalk,0,circle.w,kEdgeWalk},.12);
			region(Paving,{left+kEdgeWalk,depth-kEdgeWalk,circle.w,kEdgeWalk},.12);
			const double walkLeft=circle.x+circle.w;
			region(Paving,{walkLeft,0,right-walkLeft,depth},.12);
			region(Greenery,{island.x,island.y+nose,island.w,island.h-2*nose},.17);
			const auto ground = [&](double x,double z) { return groundAt(world,surface.point(x,0,z)) - surface.origin.y; };
			const auto furniture = [&](Material material,Vec3 position,Vec3 size)
			{
				position.y += ground(position.x,position.z); fixture(geometry,material,surface,position,size);
			};
			const auto plant = [&](double x,double z,double height,double soil,bool shrub=false)
			{
				Vec3 base = surface.point(x,0,z);
				base.y = groundAt(world,base) + soil;
				tree(geometry,base,height,shrub);
			};
			for (double z = island.y + 3; z < island.y + island.h - 1; z += 6.5)
			{
				const double x = island.center().x;
				plant(x,z,6.5,.17);
				for (const double side : {-1.,1.})
				for (const double dz : {-.9,0.,.9}) { plant(x + side*1.15,z+dz,.91,.16,true); }
			}
			// 左側通行で島を時計回りに回る。端の曲線は大型車の旋回用に空けておく。
			const Vec2 center=circle.center();
			const double run=circle.h-2*radius;
			const double busSpan=rotary.busSpan;
			const int stops=rotary.stops;
			const double busLine=circle.x+circle.w-3.2;
			const auto bay=[&](double x,double width,double first,double last)
			{
				for (double z=first;z<last-.1;z+=1.5)
				{
					region(WhiteLine,{x-.065,z,.13,Min(1.,last-z)},.073);
				}
				for (const double z : {first,last}) { region(WhiteLine,{Min(x,x+width),z-.065,Abs(width),.13},.073); }
			};
			for (int i=0;i<stops;++i)
			{
				const double first=center.y+busSpan*(static_cast<double>(i)/stops-.5);
				bay(busLine,2.95,first,first+busSpan/stops-.16);
			}
			// 街路からの出入口と離した位置に長さ 6m の乗降枠を取る。
			// 広場の奥行きが後で広がっても、通りと直交する出入口の位置を優先する。
			const double gateZ=rotary.gateZ;
			const double taxiZ=center.y+(gateZ>=center.y ? -1. : 1.)*(run*.5-2.6);
			const bool taxi=Abs(taxiZ-gateZ)>RailwaySite::kTransitApproachWidth*.5+3.4;
			if (taxi) { bay(circle.x+2.65,-2.4,taxiZ-3.,taxiZ+3.); }
			const auto arrow=[&](Vec2 at,Vec2 direction)
			{
				const Vec2 side{direction.y,-direction.x};
				const auto strip=[&](double from,double to,double w0,double w1)
				{
					const Vec2 a=at+direction*from,b=at+direction*to;
					BridgeStructure::quad(geometry.parts[WhiteLine],top(a-side*w0,.078),top(b-side*w1,.078),
						top(b+side*w1,.078),top(a+side*w0,.078));
				};
				strip(-1.55,.35,.105,.105);
				strip(.35,1.48,.63,.035);
			};
			arrow({busLine-2.55,center.y},{0,-1});
			for (const double sign : {-1.,1.}) { arrow({center.x,center.y+sign*(circle.h*.5-4.1)},{sign,0}); }
			// バス乗り場ごとの上屋と標柱。
			const double shelterX = walkLeft + 1.7;
			for (int stop = 0; stop < stops; ++stop)
			{
				const double z=rotary.bayZ(stop);
				furniture(Roof,{shelterX,2.75,z},{2.6,.14,7.0});
				furniture(Light,{shelterX-.4,2.64,z},{.18,.08,3.6});
				for (const double side : {-1.,1.}) { furniture(Steel,{shelterX+side*1.28,2.75,z},{.08,.26,7.02}); }
				for (int panel=-3; panel<=3; ++panel) { furniture(Sash,{shelterX,2.83,z+panel},{2.54,.045,.05}); }
				furniture(Steel,{shelterX,2.65,z-3.45},{2.4,.12,.12});
				furniture(Steel,{shelterX+.99,1.34,z-3.38},{.11,2.68,.11});
				for (const double side : {-2.8,0.0,2.8}) { furniture(Steel,{shelterX + .9,1.37,z + side},{.10,2.74,.10}); }
				furniture(Glass,{shelterX + 1.0,1.35,z},{.05,1.5,5.2});
				for (const double y : {.63,1.42,2.07}) { furniture(Steel,{shelterX+1.,y,z},{.1,.06,5.6}); }
				furniture(Sash,{shelterX+.95,1.44,z-1.78},{.10,1.13,.86});
				furniture(Timber,{shelterX + .5,.50,z},{.45,.09,3.0});
				for (const double side : {-1.1,1.1}) { furniture(Steel,{shelterX + .5,.29,z + side},{.08,.40,.08}); }
				geometry.signs << Sign{surface.point(shelterX,ground(shelterX,z - 3.45) + 2.35,z - 3.45),surface.right,U"{} バスのりば"_fmt(stop + 1),2.3};
			}
			// 改札から各乗り場まで上屋を連ねる。勾配に沿って柱脚を下ろし、軒先の高さは継ぎ目で合わせる。
			const double aisle=walkLeft+4.65,canopyZ=3.,canopyRight=2.;
			const double canopyLeft=aisle-1.65;
			const double last=rotary.bayZ(stops-1)+3.55;
			const auto shelter=[&](bool across,double first,double finish)
			{
				const auto at=[&](double s,double offset){ return across ? Vec2{s,canopyZ+offset} : Vec2{aisle+offset,s}; };
				const auto size=[&](double length,double height,double width){return across ? Vec3{length,height,width} : Vec3{width,height,length};};
				const int spans=Max(1,static_cast<int>(Ceil((finish-first)/5.2)));
				const double pitch=(finish-first)/spans;
				const auto height=[&](double distance)
				{
					const Vec2 q=at(distance,0);
					return ground(q.x,q.y)+3.45;
				};
				for (int i=0;i<spans;++i)
				{
					const double s=first+i*pitch,t=s+pitch;
					const Vec2 a=at(s,0),b=at(t,0);
					const Vec3 normal=across ? -surface.along : surface.right;
					const auto beam=[&](Material material,double offset,double width,double y,double h)
					{
						RailStructure::prism(geometry.parts[material],surface.point(a.x,height(s),a.y),surface.point(b.x,height(t),b.y),
							normal,normal,offset,width*.5,y+h*.5,y-h*.5);
					};
					beam(Roof,0,3.30,0,.14);
					beam(Sash,0,.76,.095,.065);
					for (const double side : {-1.,1.})
					{
						beam(Steel,side*1.62,.09,-.015,.27);
						beam(Steel,side*.43,.045,.12,.055);
					}
					for (int joint=0;joint<4;++joint)
					{
						const double where=s+joint*pitch*.25;
						const auto q=at(where,0);
						fixture(geometry,Steel,surface,{q.x,Math::Lerp(height(s),height(t),joint*.25)+.14,q.y},size(.055,.06,3.23));
					}
					const auto lamp=at((s+t)*.5,0);
					furniture(Light,{lamp.x,3.30,lamp.y},size(1.55,.08,.15));
					const auto post=at(s+.24,1.33);
					furniture(Steel,{post.x,1.73,post.y},{.14,3.46,.14});
					furniture(Concrete,{post.x,.27,post.y},{.36,.48,.36});
					const auto joist=at(s+.24,0);
					furniture(Steel,{joist.x,3.24,joist.y},size(.15,.22,3.12));
				}
			};
			shelter(true,canopyLeft,canopyRight);
			shelter(false,4.65,last);
			// 視覚障害者誘導用ブロック。分岐で点状に広げ、ベンチの切れ目から乗車位置に導く。
			region(Tactile,{aisle,canopyZ-.15,canopyRight-aisle,.30},.157);
			region(Tactile,{aisle-.15,canopyZ,.30,last-canopyZ},.16);
			region(Tactile,{aisle-.31,canopyZ-.31,.62,.62},.167);
			for (int i=0;i<stops;++i)
			{
				const double at=rotary.bayZ(i)-3.91;
				region(Tactile,{walkLeft+.55,at-.15,aisle-walkLeft-.55,.30},.152);
				region(Tactile,{aisle-.31,at-.31,.62,.62},.168);
				region(Tactile,{walkLeft+.36,at-.6,.6,1.2},.163);
			}
			// 歩行者が集まる駅舎前には案内板を設ける。乗り場側と駅側の両方から読める向き。
			if (right-walkLeft>26.)
			{
				const double x=aisle+3.55,z=6.9;
				for (const double dx : {-1.55,1.55}) { furniture(Steel,{x+dx,1.4,z},{.13,2.8,.13}); }
				furniture(Sash,{x,1.58,z},{3.05,1.9,.23});
				furniture(WhiteLine,{x,1.5,z},{2.82,1.42,.25});
				furniture(Roof,{x,2.78,z},{3.55,.15,1.05});
				for (int i=0;i<4;++i)
				{
					furniture(i==0 ? Greenery : Concrete,{x-1.+i*.67,1.5,z},{.56,1.23,.27});
				}
				for (const double side : {-1.,1.})
				{
					geometry.signs << Sign{surface.point(x,ground(x,z)+2.42,z+.13*side),surface.right*side,U"駅周辺案内図",2.72};
				}
			}
			// 歩行者の広場。植え込みと高木、腰掛け、駐輪場、時計、照明。
			const double middle = (walkLeft + 5.0 + right) * .5;
			const auto rows=RailwaySite::treeRows(site);
			if (rows.size()==2)
			{
				// 幅の広い駅前は、植栽の間を抜ける横断路と中央の通り道を御影石の帯で縁取る。
				const double axis=(rows.front()+rows.back())*.5;
				for (const double side : {-1.,1.})
				{
					region(Concrete,{axis+side*2.8-.23,4.6,.46,depth-10.8},.135);
				}
				int index=0;
				for (double z=RailwaySite::kFirstTree; z<depth-RailwaySite::kCycleSetback; z+=RailwaySite::kTreeSpacing,++index)
				{
					const double through=z+RailwaySite::kTreeSpacing*.5;
					if (through<=depth-6.5)
					{
						region(Concrete,{aisle+.42,through-.26,right-aisle-1.64,.52},.138);
					}
					if (index%3==0) { continue; }
					// 片側ずつ交互に日陰を作る。支柱はベンチの両端に寄せ、通り抜ける幅を残す。
					const double side=(index%2) ? 1. : -1.;
					const double x=(side>0 ? rows.front() : rows.back())+side*RailwaySite::kBenchOffset;
					for (const double end : {-1.,1.})
					{
						furniture(Steel,{x,1.44,z+end*1.69},{.13,2.65,.13});
						furniture(Concrete,{x,.28,z+end*1.69},{.38,.34,.38});
						furniture(Steel,{x+side*1.12,2.71,z+end*1.69},{3.04,.17,.12});
					}
					for (int rail=0;rail<10;++rail)
					{
						furniture(Timber,{x+side*(-.27+rail*.32),2.88,z},{.19,.17,3.94});
					}
					furniture(Light,{x+side*.36,2.69,z},{.11,.1,1.48});
				}
			}
			for (const double row : rows)
			for (double z = RailwaySite::kFirstTree; z < depth - RailwaySite::kCycleSetback; z += RailwaySite::kTreeSpacing)
			{
				furniture(Concrete,{row,.30,z},{3.0,.60,3.6}); furniture(Greenery,{row,.68,z},{2.6,.28,3.2}); plant(row,z,6.0,.8);
				for (const double side : {-1.,1.})
				for (const double dx : {-.75,0.,.75}) { plant(row+dx,z+side*.96,.68,.80,true); }
				for (const double side : {-1.0,1.0})
				{
					const double x = row + side * RailwaySite::kBenchOffset;
					furniture(Timber,{x,.48,z},{.5,.10,2.8});
					furniture(Steel,{x,.26,z},{.1,.36,2.2});
				}
			}
			const double clockX=right-3.;
			furniture(Steel,{clockX,2.4,7.0},{.16,4.8,.16}); furniture(Light,{clockX,4.6,7.0},{1.1,1.1,.22});
			const double cycleZ = depth - 3.4;
			for (const double x : {middle - 3.2,middle + 3.2})
			{
				furniture(Roof,{x,2.3,cycleZ},{5.6,.10,4.2});
				for (const double side : {-2.5,2.5}) { furniture(Steel,{x + side,1.15,cycleZ + 1.8},{.09,2.3,.09}); }
				for (double bike = -2.4; bike <= 2.41; bike += .6)
				{
					furniture(Steel,{x+bike,.44,cycleZ-.52},{.05,.07,1.35});
					furniture(Steel,{x+bike,.31,cycleZ+.11},{.05,.37,.07});
					furniture(Steel,{x+bike,.31,cycleZ-1.15},{.05,.37,.07});
					furniture(Steel,{x+bike,2.36,cycleZ},{.04,.05,4.2});
					parkedBicycle(geometry,world,surface,x+bike,cycleZ-.52,false);
				}
			}
			// 改札のひさしとバス上屋の下には既設の照明がある。広場灯は屋根と出入口を避けて建てる。
			const auto lamp=[&](double x,double z)
			{
				furniture(Steel,{x,2.75,z},{.12,5.5,.12});
				furniture(Light,{x,5.5,z},{.9,.14,.4});
			};
			for (const double z : {1.2,depth * .66,depth - 1.0})
			{
				if (Abs(z-gateZ)>RailwaySite::kTransitApproachWidth*.5+.6) { lamp(left+1.2,z); }
				bool covered=false;
				for (int i=0;i<stops;++i) { covered |= Abs(z-rotary.bayZ(i))<3.85; }
				if (!covered) { lamp(walkLeft+.6,z); }
				if (z>5.) { lamp(right-2.,z); }
			}
			// 車道上の出入口を避け、外周歩道の縁石手前に乗り場の標柱を立てる。
			if (taxi)
			{
				const double taxiX=circle.x-.65;
				for (const double dz : {-1.12,1.12}) { furniture(Steel,{taxiX,1.41,taxiZ+dz},{.10,2.82,.10}); }
				furniture(Steel,{taxiX,2.86,taxiZ},{.09,.07,2.4});
				geometry.signs << Sign{surface.point(taxiX,ground(taxiX,taxiZ)+2.43,taxiZ),surface.along,U"タクシーのりば",2.4};
			}
			// 街路から回転広場へ入る車道。広場の外は敷地として建物を避けてある。
			const Vec3 start=surface.point(center.x,0,gateZ);
			Vec3 along = site.streetAccess - start; along.y = 0; const double length = along.length();
			if (length > .1)
			{
				along /= length; const RailwaySite::Frame path{start,along,{along.z,0,-along.x}};
				const auto walk=RailwaySite::transitWalk(rotary);
				const double inner=RailwaySite::TransitWalk::inner,outer=RailwaySite::TransitWalk::outer;
				const double walkStart=(walk.landing-walk.curb).length();
				const double lower=walk.side<0 ? -inner : -RailwaySite::kTransitApproachWidth*.5;
				const double upper=walk.side>0 ? inner : RailwaySite::kTransitApproachWidth*.5;
				// 街路の歩道は連続させる。斜めの進入路も白線と舗装を歩道の手前で止め、乗入れ部は舗石でつなぐ。
				const double threshold=Max(0.,length-1.25);
				for (double z = 0; z < length; z += 1)
				{
					const Vec3 delta = path.point(0,0,z + .5) - surface.origin;
					const Vec2 local{delta.dot(surface.right),delta.dot(surface.along)};
					if (circle.stretched(-.5).contains(local)) { continue; }
					// 歩行者の広場を横切る向きにしか道がないときは、車道を引かず歩道だけでつなぐ。
					if (local.x > circle.x + circle.w) { break; }
					const double finish=Min(length,z+1.);
					if (finish-z<.02) { continue; }
					if (finish>threshold)
					{
						groundTile(geometry.parts[Paving],world,path,lower,upper,Max(z,threshold),finish,.195);
					}
					const double end=Min(finish,threshold);
					if (end>z) { groundTile(geometry.parts[Asphalt],world,path,lower,upper,z,end,.205); }
					if (z<length && finish>length-walkStart-.65)
					{
						const double curb=walk.side*inner;
						groundTile(geometry.parts[Paving],world,path,Min(curb,walk.side*outer),Max(curb,walk.side*outer),z,finish,.24);
						if (end>z) { groundTile(geometry.parts[Concrete],world,path,curb-.09,curb+.09,z,end,.29); }
					}
					if (end>z)
					{
						groundTile(geometry.parts[WhiteLine],world,path,-.075,.075,z,end,.23);
						for (const double edge : {lower+.22,upper-.22})
						{
							groundTile(geometry.parts[WhiteLine],world,path,edge-.06,edge+.06,z,end,.23);
						}
					}
				}
			}
		}
		/// @brief 車道がつながるロータリーと、歩いて入る広場を敷地に合わせて作り分ける。
		void forecourt(Geometry& geometry,const World& world,const RailwaySite::Frame& station,const StationForecourt& site,const Optional<Vec3>& entrance)
		{
			constexpr double kTileSize = 4;
			constexpr double kEntranceInset = 4;
			const RailwaySite::Frame surface{site.origin,station.along,station.right};
			const double left = kEntranceInset - site.size.x, right = kEntranceInset;
			const bool transit = RailwaySite::hasTransitCircle(site);
			if (transit) { transitPlaza(geometry,world,station,site); }
			for (double z = 0; z < site.size.y && !transit; z += kTileSize)
			{
				const double end = Min(z + kTileSize,site.size.y);
				for (double x = left; x < right; x += kTileSize)
				{
					groundTile(geometry.parts[Paving],world,surface,x,Min(x + kTileSize,right),z,end,.10);
				}
				groundTile(geometry.parts[Tactile],world,surface,-.15,.15,z,end,.115);
			}
			// 駅舎から既存の歩道まで舗装を連続させる。経路も同じ地表位置を使う。
			const Vec3 center = surface.point(kEntranceInset - site.size.x * .5,0,site.size.y * .5);
			Vec3 along = site.streetAccess - center; along.y = 0;
			const double length = along.length();
			if (length > .1 && !transit)
			{
				along /= length; const RailwaySite::Frame path{center,along,{along.z,0,-along.x}};
				for (double z = 0; z < length; z += kTileSize)
				{
					groundTile(geometry.parts[Paving],world,path,-1.2,1.2,z,Min(z + kTileSize,length),.105);
				}
			}
			// 横断道路の先に設けた広場へは、駅舎の出口から歩道をつなぐ。
			if (entrance)
			{
				Vec3 toPlaza = site.origin - *entrance; toPlaza.y = 0;
				const double gap = toPlaza.length();
				if (gap > .1)
				{
					toPlaza /= gap; const RailwaySite::Frame walk{*entrance,toPlaza,{toPlaza.z,0,-toPlaza.x}};
					for (double z = 0; z < gap; z += kTileSize) { groundTile(geometry.parts[Paving],world,walk,-1.2,1.2,z,Min(z + kTileSize,gap),.105); }
				}
			}
			if (transit) { return; }
			const auto furniture = [&](Material material,Vec3 position,Vec3 size)
			{
				position.y += groundAt(world,surface.point(position.x,0,position.z)) - surface.origin.y;
				fixture(geometry,material,surface,position,size);
			};
			const auto bench=RailwaySite::waitingBench(surface,site);
			const double x=bench.x,z=bench.y;
			furniture(Roof,{x,2.8,z},{2.95,.15,5.6});
			furniture(Light,{x+.72,2.69,z},{.16,.08,3.55});
			for (int panel=-3;panel<=3;++panel) { furniture(Sash,{x,2.89,z+panel*.85},{2.92,.05,.055}); }
			for (const double end : {z-2.46,z+2.46})
			{
				furniture(Steel,{x-.86,1.4,end},{.13,2.8,.13});
				furniture(Steel,{x,2.62,end},{2.65,.14,.13});
			}
			furniture(Glass,{x-.86,1.44,z},{.07,1.6,4.89});
			for (const double y : {.61,1.37,2.25}) { furniture(Steel,{x-.86,y,z},{.09,.06,4.94}); }
			furniture(Timber,{x,.48,z},{.55,.12,2.86});
			furniture(Timber,{x-.28,.8,z},{.08,.55,2.86});
			for (const double dz : {-.9,.9}) { furniture(Steel,{x,.29,z+dz},{.08,.45,.08}); }
			const auto marker=surface.point(x,0,z-2.47);
			geometry.signs << Sign{{marker.x,groundAt(world,marker)+2.28,marker.z},surface.right,U"待合所",2.28};
			// 屋根付きの駐輪ラックは歩行動線と離して端部へ。
			// 小さな駅前では待合と重なるため、駐輪ラックは奥行きに余裕がある広場だけに置く。
			constexpr double kCycleRackMinimumDepth = 24;
			if (site.size.y >= kCycleRackMinimumDepth)
			{
				const double cycleZ = site.size.y - 3;
				furniture(Roof,{1.6,2.3,cycleZ},{3.6,.12,4});
				for (const double postZ : {cycleZ - 1.5,cycleZ + 1.5}) { furniture(Steel,{3.2,1.15,postZ},{.09,2.3,.09}); }
				for (int i = 0; i < 5; ++i)
				{
					const double bikeZ = cycleZ - 1.4 + i * .7;
					parkedBicycle(geometry,world,surface,1.4,bikeZ,true);
					furniture(Steel,{1.4,.35,bikeZ},{1.5,.05,.05}); furniture(Steel,{2.1,.2,bikeZ},{.05,.4,.05});
				}
			}
			// 玄関と街路の間を空け、待合の脇に緑陰を作る。対角線を横切る歩行者の幅も見込む。
			const Vec2 start=center.xz(),path=site.streetAccess.xz()-start;
			for (double at=3.3;at<site.size.y-1.65;at+=6.8)
			{
				if (Abs(at-z)<4.8) { continue; }
				Vec3 foot=surface.point(x,0,at);
				const double t=Clamp((foot.xz()-start).dot(path)/Max(.01,path.lengthSq()),0.,1.);
				if ((start+path*t).distanceFrom(foot.xz())<2.85) { continue; }
				foot.y=groundAt(world,foot)+.5;
				furniture(Concrete,{x,.27,at},{2.24,.42,2.64});
				furniture(Greenery,{x,.48,at},{2.06,.14,2.46});
				tree(geometry,foot,5.3);
				for (const double shift : {-.74,.74}) { tree(geometry,foot+surface.along*shift,.77,true); }
			}
		}
	}
	namespace
	{
		/// @brief 高架下駐車場の外周。車路の取付口、駅舎の壁、橋脚の基礎でフェンスを切る。
		void parkingFence(Geometry& geometry,const World& world,const RailwaySite::Frame& base,
			const StationConcourse& site,const StationYard& yard,const Array<Vec3>& piers)
		{
			constexpr double kHalfGate=3.35, kPitch=2., kTop=1.32;
			const Vec3 up{0,1,0};
			const auto edge=[&](Vec2 start,Vec2 end)
			{
				const double length=start.distanceFrom(end);
				const Vec2 direction=(end-start)/length, normal{direction.y,-direction.x};
				const Vec3 along=base.right*direction.x+base.along*direction.y;
				const Vec3 right{along.z,0,-along.x};
				const auto foot=[&](double at)
				{
					const Vec2 q=start+direction*at;
					Vec3 p=base.point(q.x,0,q.y);
					p.y=groundAt(world,p)+.085;
					return p;
				};
				Array<Vec2> gaps;
				const auto skip=[&](Vec2 center,double halfWidth,double depth)
				{
					if (Abs((center-start).dot(normal))>depth) { return; }
					const double at=(center-start).dot(direction);
					if (at+halfWidth>0 && at-halfWidth<length)
					{
						gaps << Vec2{Max(0.,at-halfWidth),Min(length,at+halfWidth)};
					}
				};
				skip(yard.gate,kHalfGate,.15);
				for (Vec3 p : piers) { skip({p.x,p.z},p.y+.15,p.y+.1); }
				if (direction.x!=0)
				{
					for (Vec2 span : site.spans)
					{
						skip({(site.left+site.right)*.5,(span.x+span.y)*.5},(site.right-site.left)*.5+1.3,(span.y-span.x)*.5+1.);
					}
				}
				gaps.sort_by([](Vec2 a,Vec2 b) { return a.x<b.x; });
				gaps << Vec2{length,length};
				double from=0;
				for (const Vec2 gap : gaps)
				{
					const double low=from, span=gap.x-low;
					from=Max(from,gap.y);
					if (span<.42) { continue; }
					const int count=static_cast<int>(Ceil(span/kPitch));
					Vec3 previous{};
					for (int i=0;i<=count;++i)
					{
						const double at=low+span*i/count;
						const Vec3 current=foot(at);
						const RailwaySite::Frame post{current,along,right};
						box(geometry.parts[Steel],post,{0,.68,0},{.067,1.36,.067});
						if ((i==0 || i==count) && Abs((start+direction*at).distanceFrom(yard.gate)-kHalfGate)<.08)
						{
							box(geometry.parts[Tactile],post,{0,1.17,0},{.092,.22,.092});
						}
						if (i>0)
						{
							RailStructure::prism(geometry.parts[Concrete],previous,current,right,right,0,.10,.14,-.09);
							for (double y : {.21,kTop})
							{
								RailStructure::prism(geometry.parts[Steel],previous,current,right,right,0,.026,y+.022,y-.022);
							}
							// 細線は両面の帯にし、奥の車や人が網目の間から見えるようにする。
							const auto wire=[&](Vec3 a,Vec3 b,Vec3 width)
							{
								auto& mesh=geometry.parts[FenceMesh];
								BridgeStructure::quad(mesh,a-width,b-width,b+width,a+width);
								BridgeStructure::quad(mesh,a+width,b+width,b-width,a-width);
							};
							for (int row=1;row<7;++row)
							{
								const Vec3 lift=up*(.21+(kTop-.21)*row/7.);
								wire(previous+lift,current+lift,up*.006);
							}
							const int wires=static_cast<int>(Ceil(span/count/.13));
							for (int j=1;j<wires;++j)
							{
								const Vec3 p=previous.lerp(current,static_cast<double>(j)/wires);
								wire(p+up*.21,p+up*kTop,along*.006);
							}
						}
						previous=current;
					}
				}
			};
			for (double x : {yard.left,yard.right}) { edge({x,yard.start},{x,yard.end}); }
			for (double z : {yard.start,yard.end}) { edge({yard.left,z},{yard.right,z}); }
		}

		/// @brief 高架下の車路を街路から見分けられるよう、門の脇に両面看板と精算機を置く。
		void parkingEntrance(Geometry& geometry,const World& world,const RailwaySite::Frame& base,
			const StationYard& yard,const StationYard::Layout& layout,const Array<Vec3>& piers,int station)
		{
			if (layout.spaces.isEmpty()) { return; }
			const Vec2 out=Abs(yard.gate.y-yard.start)<.01 ? Vec2{0,-1} : Abs(yard.gate.y-yard.end)<.01 ? Vec2{0,1}
				: Vec2{yard.gate.x<yard.middle() ? -1. : 1.,0};
			const Vec2 right{out.y,-out.x};
			const Vec3 along=base.right*out.x+base.along*out.y;
			const Vec3 gate=base.point(yard.gate.x,0,yard.gate.y);
			const RailwaySite::Frame entrance{gate,along,{along.z,0,-along.x}};
			// 歩道を横切る部分は空け、構内に入った所だけに左側通行の矢印を描く。
			for (const double side : {-1.,1.})
			{
				const auto paint=[&](double x,double z)
				{
					Vec3 p=entrance.point(1.25*side+x,0,-1.37-z*side);
					p.y=groundAt(world,p)+.117;
					return p;
				};
				const auto stripe=[&](double z0,double z1,double w0,double w1)
				{
					BridgeStructure::quad(geometry.parts[WhiteLine],paint(side*w0,z0),paint(side*w1,z1),
						paint(-side*w1,z1),paint(-side*w0,z0));
				};
				stripe(-.95,.16,.085,.085);
				stripe(.16,.94,.46,.018);
			}
			for (const double side : {-1.,1.})
			{
				const Vec2 centre=yard.gate+right*(side*2.94)-out*.9;
				if (!InRange(centre.x,yard.left+.65,yard.right-.65) || !InRange(centre.y,yard.start+.65,yard.end-.65)
					|| piers.any([&](Vec3 p){ return centre.distanceFrom(p.xz())<p.y+1.1; })) { continue; }
				const Vec2 point=layout.transverse ? Vec2{centre.y,-centre.x} : centre;
				if (layout.spaces.any([&](const auto& stall)
					{ return Abs(stall.center.x-point.x)<3.16 && Abs(stall.center.y-point.y)<1.99; })) { continue; }
				Vec3 foot=base.point(centre.x,0,centre.y);
				foot.y=groundAt(world,foot)+.085;
				if (foot.y+4.55>base.origin.y) { continue; }
				const RailwaySite::Frame stand{foot,along,entrance.right};
				box(geometry.parts[Concrete],stand,{0,.075,0},{.83,.15,1.32});
				box(geometry.parts[Steel],stand,{0,1.54,0},{.15,3.08,.15});
				box(geometry.parts[Sash],stand,{0,2.94,0},{.22,1.23,1.23});
				BuildingSignage::Builder panel{geometry.parts[ShopSign]};
				const auto plate=BuildingSignage::Atlas::plate(BuildingSignage::Atlas::ParkingYellow+station%3);
				for (double face : {-1.,1.})
				{
					panel.face(Float3{stand.point(.122*face,2.94,0)},Float3{stand.right*face},1.18f,1.18f,plate);
				}
				box(geometry.parts[Tactile],stand,{0,.91,0},{.55,1.54,.77});
				box(geometry.parts[Recess],stand,{-.286*side,1.22,0},{.035,.57,.66});
				box(geometry.parts[Glass],stand,{-.308*side,1.30,0},{.025,.23,.37});
				box(geometry.parts[Sash],stand,{-.32*side,.83,0},{.09,.067,.36});
				box(geometry.parts[Roof],stand,{-.12*side,1.91,0},{1.02,.084,1.16});
				fixture(geometry,Light,stand,{-.43*side,1.85,0},{.1,.055,.76});
				break;
			}
		}

		/// @brief 高架下店舗の奥行きは躯体から切り欠いた寸法。引き戸の内側に通路を残す。
		void shopInterior(Geometry& geometry,const RailwaySite::Frame& frame,double side,double wall,
			double baseY,double z,double bay,double depth,uint32 tenant)
		{
			const bool bakery=tenant==10,flowers=tenant==23,retail=tenant>=15;
			const bool cool=retail && !flowers;
			const double half=(bay-.56)*.5;
			auto& mesh=geometry.parts[Interior];
			// 店ごとの色調と商品色を頂点に格納し、棚ごとの描画呼び出しを避ける。
			const auto piece=[&](Color color,double x,double y,double offset,double d,double h,double w,bool lamp=false)
			{
				const size_t start=mesh.vertices.size();
				box(mesh,frame,{wall-side*x,baseY+y,z+offset},{d,h,w});
				// 整数部に色と照明種別、小数部に左右の位置と床からの高さを持たせる。
				const Float2 paint{static_cast<float>((color.r/4)*64+color.g/4),static_cast<float>(color.b+(cool?256:0)+(lamp?512:0))};
				const Vec3 origin=frame.point(wall,baseY,z);
				for (size_t i=start;i<mesh.vertices.size();++i)
				{
					const Vec3 delta=Vec3{mesh.vertices[i].pos}-origin;
					mesh.vertices[i].tex=paint+Float2{static_cast<float>(.5+.38*delta.dot(frame.along)/half),static_cast<float>(.125+.25*delta.y)};
				}
			};
			const Color oak{166,107,61},dark{66,51,43},steel{89,96,100},ivory{219,213,187};
			const Color trim=cool ? steel : dark;
			const bool tableService=RailwaySite::Arcade::tableService(tenant);
			const Color wallColor=tableService ? Color{142,123,101} : (tenant==6 ? Color{200,196,162} : Color{182,151,112});
			piece(cool ? Color{185,198,203} : wallColor,depth-.055,1.5,0,.10,2.78,half*2);
			piece(cool ? Color{159,168,169} : Color{123,92,66},depth*.5,.137,0,depth,.048,half*2);
			const double back=depth-.32;
			if (flowers)
			{
				// 花屋は段々の花台と切り花のバケツを置く。ガラス戸の中央を空ける。
				static constexpr std::array<Color,5> blossom{{{219,69,88},{245,195,61},{231,155,187},{251,246,221},{156,138,194}}};
				for (int row=0;row<3;++row)
				{
					const double d=.51+.87*row,y=.37+row*.47;
					for (int j=-5;j<=5;++j)
					{
						if (row<2 && Abs(j)<2) { continue; }
						const double dz=j*half*.178;
						piece(trim,d,(.16+y)*.5,dz,.54,y-.16,half*.177);
						piece(steel,d,y+.16,dz,.22,.33,.22);
						for (int k=-1;k<=1;++k)
						{
							const uint32 seed=BuildingSignage::pick(tenant+row*37u,static_cast<uint32>(j*3+k+16));
							const double top=y+.52+.037*(seed%8);
							piece(Color{56,104,48},d-.03,(y+.25+top)*.5,dz+k*.108,.14,top-y-.25,.107);
							piece(blossom[(seed/8)%blossom.size()],d-.04,top,dz+k*.108,.15,.15,.126);
						}
					}
				}
				piece(ivory,1.37,2.86,0,.14,.07,half*1.7,true);
				return;
			}
			if (retail || bakery)
			{
				// 書店の背表紙、薬局の箱、ベーカリーのトレイ。通路と両側の低い陳列台。
				const double shelfW=half*1.84;
				const int tiers=bakery ? 3 : 5, columns=tenant==25 ? 21 : 14;
				static constexpr std::array<Color,8> goods{{{171,56,38},{215,209,170},{53,111,144},{207,148,38},
					{103,137,96},{234,237,225},{138,77,69},{193,201,191}}};
				for (int level=0;level<tiers;++level)
				{
					const double y=.45+level*(bakery ? .51 : .39);
					piece(cool ? ivory : oak,back,y,0,.41,.055,shelfW);
					for (int col=0;col<columns;++col)
					{
						const uint32 pattern=BuildingSignage::pick(tenant+level*41u,static_cast<uint32>(col));
						const double h=bakery ? .12+.025*(pattern%4) : .19+.029*(pattern%5);
						const Color color=bakery ? (pattern%3 ? Color{211,143,68} : Color{172,94,47}) : goods[pattern%goods.size()];
						const double dz=shelfW*((col+.5)/columns-.5),w=.84*shelfW/columns;
						piece(color,back-.036,y+.03+h*.5,dz,.25,h,w);
						if (bakery) { piece(Color{237,177,94},back-.036,y+.04+h,dz,.16,.042,w*.8); }
						piece(ivory,back-.211,y,dz,.016,.042,.078);
					}
				}
				for (const double end : {-1.,1.})
				{
					const double offset=end*half*.73;
					piece(trim,.68,.56,offset,.84,.8,half*.46);
					piece(ivory,.68,.99,offset,.92,.07,half*.48);
					for (int j=-2;j<=2;++j)
					{
						const double dz=offset+j*half*.082;
						const Color package=bakery ? (j%2 ? Color{194,118,45} : Color{226,164,87}) : goods[static_cast<size_t>(j+2)];
						const double h=bakery ? .1+.026*(j%2) : .2;
						piece(package,.54,1.03+h*.5,dz,.34,h,half*.07);
						piece(ivory,.211,.99,dz,.014,.064,.089);
					}
					piece(Color{232,240,228},1.1,2.84,end*half*.52,1.57,.072,.19,true);
				}
				return;
			}
			// 喫茶店と定食屋にはボックス席と壁の腰板。中央の通路の先にレジを置く。
			const Color seat=tenant==7 ? Color{48,99,77} : (tenant==6 ? Color{94,82,54} : Color{145,47,31});
			if (tableService)
			{
				piece(oak,back,.69,0,.47,1.04,half*1.91);
				piece(steel,back-.03,1.36,.21,.21,.31,.43);
				for (const double end : {-1.,1.})
				{
					const double mid=end*half*.6;
					piece(dark,back-.036,1.94,mid,.105,1.04,1.08);
					piece(ivory,back-.10,1.94,mid,.046,.91,.96);
					piece(seat,back-.13,1.95,mid,.028,.57,.64);
					piece(steel,1.13,.48,mid,.21,.66,.21);
					piece(tenant==11 ? ivory : oak,1.13,.85,mid,1.23,.09,.72);
					piece(dark,1.5,.99,mid,.15,.2,.14);
					for (const double dir : {-1.,1.})
					{
						const double dz=mid+dir*half*.233;
						piece(trim,1.13,.36,dz,1.18,.4,.38);
						piece(seat,1.13,.61,dz,1.24,.115,.41);
						piece(seat,1.13,.86,dz+dir*.19,1.24,.63,.109);
						piece(ivory,.84,.94,mid+dir*.23,.087,.11,.087);
					}
					piece(dark,1.13,2.54,mid,.025,.81,.025);
					piece(Color{254,229,173},1.13,2.13,mid,.31,.27,.31,true);
					piece(seat,1.13,2.29,mid,.38,.064,.38);
				}
				return;
			}
			// 食堂のカウンター、椅子、吊り下げ灯と厨房の上の短冊メニュー。
			piece(dark,depth*.61,.58,0,.56,.85,half*1.79);
			piece(oak,depth*.61,1.05,0,.82,.11,half*1.86);
			piece(steel,back,.61,0,.39,.92,half*1.88);
			piece(trim,back,2.35,0,.27,.49,half*1.91);
			for (int j=-4;j<=4;++j)
			{
				const double offset=j*half*.20;
				piece(ivory,back-.16,2.32,offset,.04,.37,half*.155);
				piece(dark,back-.19,2.33,offset,.018,.045,half*.115);
			}
			for (int j=-2;j<=2;++j)
			{
				const double offset=j*half*.353;
				piece(steel,.78,.43,offset,.085,.54,.085);
				piece(seat,.78,.75,offset,.38,.10,.39);
				piece(steel,1.28,2.66,offset,.023,.55,.023);
				piece(seat,1.28,2.39,offset,.32,.16,.31);
				piece(Color{255,223,164},1.28,2.29,offset,.24,.065,.23,true);
				if (j%2==0) { piece(ivory,depth*.63,1.18,offset,.12,.15,.14); }
			}
		}

		/// @brief 乗降端からの距離で床・点字帯・柵・上屋を置く。曲線でも隣接区画の端面をそろえる。
		void platformMesh(Geometry& geometry, const World& world, const TrackNode& node,
			const RailwaySite::StationLayout& layout, size_t index)
		{
			const auto& platform = layout.platforms[index];
			const auto& base = layout.frame;
			const bool underground = node.stationKind == StationKind::Underground;
			const bool island = index>0 && index+1<layout.platforms.size();
			const double side = platform.side, width = platform.width;
			constexpr double kFloor = RailwaySite::kPlatformHeight;
			const double fence = width-.13, column = width-1.25;
			double distance = 0, nextColumn = 0, nextBench = 16;
			for (size_t i = 1; i < platform.sections.size(); ++i)
			{
				const auto& a = platform.sections[i-1];
				const auto& b = platform.sections[i];
				const double length = a.inner.distanceFrom(b.inner);
				if (length < .01) { continue; }
				const Vec3 right = a.outward * side;
				const Vec3 along{-right.z,0,right.x};
				const RailwaySite::Frame local{a.inner,along,right};
				const double z = (a.inner-base.origin).dot(base.along);
				const double middle = ((a.inner+b.inner)*.5-base.origin).dot(base.along);
				const auto strip = [&](Material material, double center, double span, double top, double bottom)
				{
					RailStructure::prism(geometry.parts[material],a.inner,b.inner,right,b.outward*side,side*center,span*.5,top,bottom);
				};
				// 地表から橋上階へ入る扉の正面だけ、ホーム床と外柵を欠き取る。
				const double endZ = (b.inner-base.origin).dot(base.along);
				const bool streetLift = !island && layout.hall && !layout.hall->below && (side<0 || layout.hall->oppositeExit());
				const double cut = streetLift ? layout.hall->gateZ : Math::Inf;
				const auto slab = [&](double from, double to, bool opening)
				{
					if (to-from<.001) { return; }
					const double t0 = (from-z)/(endZ-z), t1 = (to-z)/(endZ-z);
					const auto part = [&](Material material, double offset, double half, double top, double bottom)
					{
						RailStructure::prism(geometry.parts[material],a.inner.lerp(b.inner,t0),a.inner.lerp(b.inner,t1),
							right.lerp(b.outward*side,t0),right.lerp(b.outward*side,t1),side*offset,half,top,bottom);
					};
					const double half = (opening ? width-2.14 : width)*.5;
					part(Concrete,half,half,kFloor,-.38);
					if (!opening && !island)
					{
						for (const double height : {1.60,2.13}) { part(Steel,fence,.035,height+.035,height-.035); }
					}
				};
				slab(z,Min(endZ,cut-.98),false);
				slab(Max(z,cut-.98),Min(endZ,cut+.98),true);
				slab(Max(z,cut+.98),endZ,false);
				if (!island && Abs(z-cut)>1.) { box(geometry.parts[Steel],local,{side*fence,1.60,0},{.09,1.15,.09}); }
				strip(Tactile,.38,.34,kFloor+.016,kFloor);
				const bool elevator = layout.hall && layout.hall->nearLift(z);
				const bool bridge = layout.hall && !layout.hall->below && middle > layout.hall->start-2. && middle < layout.hall->end+2.;
				const double canopy = layout.hall ? RailwaySite::kPlatformLength : layout.platforms.size()>1 ? 78. : 48.;
				if (underground && distance >= nextColumn)
				{
					fixture(geometry,Light,local,{side*1.55,3.6,1},{.22,.10,1.45});
					nextColumn = distance+12;
				}
				if (!underground && Abs(middle) < canopy)
				{
					if (!bridge)
					{
						strip(Roof,width*.5,width,4.95,4.76);
						const int seams = Max(1,static_cast<int>(Ceil(width/.5)));
						for (int seam = 1; seam < seams; ++seam) { strip(Steel,width*seam/seams,.036,5.,4.94); }
						for (const double x : {.09,width-.09}) { strip(Sash,x,.14,5.02,4.73); }
						strip(Steel,column,.20,4.76,4.53);
					}
					if (!elevator && distance >= nextColumn)
					{
						const double beam = bridge ? layout.hall->floor-.52 : 4.64;
						box(geometry.parts[Steel],local,{side*column,(beam+kFloor)*.5,0},{.22,beam-kFloor,.22});
						box(geometry.parts[Sash],local,{side*(width-.18),(beam+kFloor)*.5,0},{.10,beam-kFloor,.10});
						box(geometry.parts[Steel],local,{side*width*.5,beam,0},{width-.2,.20,.22});
						fixture(geometry,Light,local,{side*1.55,beam-.16,0},{1.68,.10,.21});
						nextColumn = distance+11.;
					}
				}
				if (!elevator && distance>=nextBench && i+1<platform.sections.size())
				{
					const double seat = (width-.82)*side;
					box(geometry.parts[Timber],local,{seat,1.52,0},{.55,.12,2.4});
					box(geometry.parts[Timber],local,{seat+side*.24,1.85,0},{.09,.55,2.4});
					for (const double dz : {-.8,.8}) { box(geometry.parts[Steel],local,{seat,1.26,dz},{.09,.45,.09}); }
					const String label = layout.hall ? U"{}　{}"_fmt(index+1,node.name) : node.name;
					geometry.signs << Sign{local.point(seat,3.18,2.2),along,label,3.2};
					for (const double dz : {.8,3.6}) { box(geometry.parts[Steel],local,{seat,2.1,dz},{.075,2.2,.075}); }
					nextBench = distance+32.;
				}
				if (!node.concourse && !underground && !elevator && i%3==0)
				{
					const double ground = groundAt(world,a.point(column))-a.inner.y;
					if (ground<-.8) { box(geometry.parts[Concrete],local,{side*column,(ground-.3)*.5,0},{.6,-ground-.3,.6}); }
				}
				distance += length;
			}
		}

		/// @brief 駅前からの昇降口と、改札内のホーム別昇降口。短辺に乗降扉を残す。
		void lift(Geometry& geometry, const RailwaySite::Frame& frame, double x, double z, double lower, double upper, double streetSide = 0.)
		{
			const bool street = streetSide!=0.;
			const double top = upper + 2.72, height = top-lower;
			for (const double side : {-1.,1.})
			{
				for (const double end : {-1.,1.})
				{
					box(geometry.parts[Steel],frame,{x+side*.90,lower+height*.5,z+end*.92},{.12,height,.12});
				}
				if (side!=streetSide) { box(geometry.parts[Glass],frame,{x+side*.88,lower+height*.5,z},{.07,height,1.78}); }
			}
			box(geometry.parts[Glass],frame,{x,lower+height*.5,z+(street ? -.90 : .90)},{1.78,height,.07});
			box(geometry.parts[Roof],frame,{x,top,z},{2.,.16,2.});
			for (const double y : {lower,upper})
			{
				const double face = street ? 1. : -1.;
				fixture(geometry,Light,frame,{x,y+2.36,z+face*.94},{1.74,.16,.12});
				geometry.signs << Sign{frame.point(x,y+2.56,z+face*1.01),frame.right,U"EV",1.2};
			}
		}

		/// @brief 橋上改札。床・外壁・表示と天窓を確保した敷地の幅と長さから組む。
		void bridgeHall(Geometry& geometry, const World& world, const TrackNode& node, const RailwaySite::StationLayout& layout)
		{
			const auto& hall = *layout.hall;
			const auto& frame = layout.frame;
			const double length = hall.end-hall.start, width = hall.right-hall.left;
			const double x = (hall.left+hall.right)*.5, z = (hall.start+hall.end)*.5;
			const double floor = hall.floor, roof = floor+4.5;
			box(geometry.parts[Concrete],frame,{x,floor-.22,z},{width,.44,length});
			box(geometry.parts[Roof],frame,{x,roof,z},{width+.95,.3,length+.95});
			box(geometry.parts[Glass],frame,{x,roof+.34,z},{width*.28,.58,length*.72});
			for (const double side : {-1.,1.})
			{
				const double wall = x+side*width*.5;
				const double end = z+side*length*.5;
				box(geometry.parts[Glass],frame,{wall,floor+2.2,z},{.10,4.4,length});
				box(geometry.parts[Glass],frame,{x,floor+2.2,end},{width,4.4,.10});
				for (const double y : {floor+.45,roof-.54})
				{
					box(geometry.parts[Concrete],frame,{wall,y,z},{.32,.95,length});
					box(geometry.parts[Concrete],frame,{x,y,end},{width,.95,.32});
				}
				for (double at = hall.start+.14; at < hall.end; at+=4.)
				{
					box(geometry.parts[Steel],frame,{wall,floor+2.2,at},{.23,4.4,.17});
				}
				for (double at = hall.left+.14; at < hall.right; at+=3.)
				{
					box(geometry.parts[Steel],frame,{at,floor+2.2,end},{.17,4.4,.23});
				}
				for (double at = hall.start+4.; at < hall.end-2.; at+=9.)
				{
					box(geometry.parts[Sash],frame,{x+side*width*.31,roof+.42,at},{1.85,.65,2.8});
					box(geometry.parts[Steel],frame,{x+side*width*.31,roof+.78,at},{1.7,.12,2.5});
					fixture(geometry,Light,frame,{x+side*width*.24,roof-.32,at},{1.9,.1,.45});
				}
			}
			geometry.signs << Sign{frame.point(x,roof-.54,hall.start-.21),frame.right,node.name+U"駅",Min(10.,width*.76)};
			geometry.signs << Sign{frame.point(hall.left-.21,roof-.54,z),frame.along,node.name+U"駅",Min(10.,length*.68)};
			const double access = hall.streetLiftX();
			const double ground = groundAt(world,frame.point(access,0,hall.gateZ))-frame.origin.y;
			lift(geometry,frame,access,hall.gateZ,ground,floor,-1.);
			if (hall.oppositeExit())
			{
				const double opposite = hall.streetLiftX(1.);
				const double level = groundAt(world,frame.point(opposite,0,hall.gateZ))-frame.origin.y;
				lift(geometry,frame,opposite,hall.gateZ,level,floor,1.);
				box(geometry.parts[Roof],frame,{hall.right+.25,level+3.25,hall.gateZ},{1.2,.22,3.});
				groundTile(geometry.parts[Paving],world,frame,hall.right-.4,hall.right+.96,hall.gateZ-1.4,hall.gateZ+1.4,.09);
				geometry.signs << Sign{frame.point(hall.right+.9,level+3.,hall.gateZ),-frame.along,node.name+U"駅",2.8};
			}
			constexpr double kCanopy = 3.6;
			box(geometry.parts[Roof],frame,{hall.left-kCanopy*.5,ground+3.25,hall.gateZ},{kCanopy,.22,4.});
			for (const double end : {-1.,1.})
			{
				box(geometry.parts[Steel],frame,{hall.left-3.3,ground+1.6,hall.gateZ+end*1.8},{.16,3.2,.16});
			}
			groundTile(geometry.parts[Paving],world,frame,hall.left-4.3,hall.left+.4,hall.gateZ-1.8,hall.gateZ+1.8,.09);
			geometry.signs << Sign{frame.point(hall.left-3.65,ground+3.,hall.gateZ),frame.along,node.name+U"駅",3.4};
			const int passages = Clamp(static_cast<int>(width/3.),2,7);
			for (int i = 0; i <= passages; ++i)
			{
				const double gate = access + (i-.5)*1.34;
				box(geometry.parts[Steel],frame,{gate,floor+.50,hall.gateZ+2.25},{.28,1.,1.46});
				box(geometry.parts[Recess],frame,{gate,floor+1.04,hall.gateZ+2.25},{.30,.10,1.5});
				box(geometry.parts[Tactile],frame,{gate,floor+1.11,hall.gateZ+1.84},{.22,.04,.24});
			}
			geometry.signs << Sign{frame.point(access+1.5,floor+2.65,hall.gateZ+2.25),frame.right,U"中央改札",3.};
			for (const double liftX : hall.liftX) { lift(geometry,frame,liftX,hall.liftZ,RailwaySite::kPlatformHeight,floor); }
		}

		/// @brief 受け梁と車止標識。駅端から線路の外側に向けて据える。
		void bufferStop(Geometry& geometry, const RailwaySite::Frame& base, double x, double beam, double post)
		{
			box(geometry.parts[StopBand],base,{x,1.,beam},{2.70,.43,.27});
			for (double dx : {-.94,0.,.94}) { box(geometry.parts[WhiteLine],base,{x+dx,1.,beam+.143},{.44,.41,.02}); }
			box(geometry.parts[Steel],base,{x,1.86,post},{.095,1.12,.095});
			box(geometry.parts[Recess],base,{x,2.28,post+.08},{.89,.89,.09});
			for (double slope : {-1.,1.})
			{
				const Vec3 center=base.point(x,2.28,post+.14);
				const Vec3 diagonal=(base.right+Vec3{0,slope,0})*.34;
				const Vec3 across=(Vec3{0,1,0}-base.right*slope)*.053;
				BridgeStructure::quad(geometry.parts[WhiteLine],center-diagonal-across,center+diagonal-across,
					center+diagonal+across,center-diagonal+across);
			}
		}

		/// @brief 床版を伸ばす用地がない終着駅では、路盤の端に直接取り付ける。
		void compactTrackEnd(Geometry& geometry, const RailwaySite::StationLayout& layout)
		{
			for (const auto& track : layout.tracks)
			{
				const double x = track.center;
				box(geometry.parts[Concrete],layout.frame,{x,.50,-.43},{2.70,1.66,.48});
				box(geometry.parts[Steel],layout.frame,{x,-.16,-.11},{2.70,.32,.24});
				bufferStop(geometry,layout.frame,x,-.20,-.43);
			}
		}

		/// @brief 線路が実際に終わる高架駅。既存の駐車場の上だけに床版を張り出し、車路に柱を増やさない。
		void trackEnd(Geometry& geometry,const RailwaySite::Frame& base,double offset,double width)
		{
			auto& steel=geometry.parts[Steel];
			auto& concrete=geometry.parts[Concrete];
			const double outer=offset+RailwaySite::kPlatformClearance+width;
			box(concrete,base,{0,-.30,-1.45},{2*outer,.60,2.9});
			box(concrete,base,{0,.52,-2.62},{2*outer,1.04,.56});
			box(steel,base,{0,1.65,-2.72},{2*outer-.18,.07,.08});
			box(steel,base,{0,2.13,-2.72},{2*outer-.18,.08,.08});
			const int spans=static_cast<int>(Ceil(outer*2/1.45));
			for (int i=0;i<=spans;++i)
			{
				box(steel,base,{(outer-.13)*(2.*i/spans-1),1.60,-2.72},{.09,1.15,.09});
			}
			fixture(geometry,Light,base,{0,-.66,-1.36},{.32,.12,1.68});
			// 終端の架線を門形の支持柱へ引き留める。
			box(steel,base,{0,6.35,-2.65},{2*offset+5.4,.34,.28});
			for (double side : {-1.,1.})
			{
				const double x=side*offset;
				const double platform=x+side*(RailwaySite::kPlatformClearance+width*.5);
				box(concrete,base,{platform,.525,-1.17},{width,1.05,2.34});
				box(geometry.parts[Tactile],base,{platform,1.06,-1.85},{width-.22,.02,.34});
				for (double edge : {side*(outer-.13),x+side*(RailwaySite::kPlatformClearance+.13)})
				{
					for (double z : {-1.36,0.}) { box(steel,base,{edge,1.6,z},{.09,1.15,.09}); }
					for (double h : {1.60,2.13}) { box(steel,base,{edge,h,-1.36},{.07,.07,2.72}); }
				}
				box(steel,base,{x+side*2.44,3.78,-2.65},{.24,5.54,.26});
				box(steel,base,{x,5.79,-2.65},{.17,1.28,.22});
				for (double h : {5.27,5.95})
				{
					box(steel,base,{x,h,-1.325},{.042,.042,2.65});
					for (int i=0;i<5;++i) { box(geometry.parts[Sash],base,{x,h,-2.32+i*.10},{.19,.19,.05}); }
				}
				for (double z : {-.40,-1.05}) { box(geometry.parts[Ballast],base,{x,.05,z},{1.55,.1,.15}); }
				for (double rail : {x-.5335,x+.5335}) { box(steel,base,{rail,.125,-.63},{.14,.09,1.26}); }
				box(concrete,base,{x,.69,-1.76},{2.64,1.38,1.32});
				for (double dx : {-.76,.76}) { box(steel,base,{x+dx,.98,-.90},{.36,.35,.6}); }
				bufferStop(geometry,base,x,-.54,-1.55);
			}
		}

		/// @brief 高架下の駅ビル。改札とコンコースの入口、通りに面した店、上の階の窓を並べる。
		void concourse(Geometry& geometry,const World& world,const TrackNode& node,const RailwaySite::Frame& base,const Array<Vec3>& piers,bool stub,const RailwaySite::StationLayout& layout)
		{
			constexpr double kUnderDeck = -.45, kStoreyHeight = 4.4, kApron = 2.5, kFoundation = .8;
			BuildingSignage::Builder signs{geometry.parts[ShopSign]};
			const auto& site = *node.concourse;
			const double width = site.right - site.left, middleX = (site.left + site.right) * .5;
			for (const auto& arcade : RailwaySite::arcades(world,base,site))
			{
				const Vec2 span=arcade.span;
				const double length=span.y-span.x,middleZ=(span.x+span.y)*.5,low=arcade.low,high=arcade.high;
				// 改札と地上店舗の開口を別々に切り欠く。床・階間・側壁・駅ビル中央の躯体はつなげる。
				constexpr double gateDepth=3.6;
				const double bottom=low-kFoundation;
				const auto mass=[&](double x,double a,double b,double from,double to)
				{
					if (b<=a || to<=from) { return; }
					box(geometry.parts[Concrete],base,{(x+site.right)*.5,(a+b)*.5,(from+to)*.5},{site.right-x,b-a,to-from});
				};
				const int storeys = Max(1,static_cast<int>((kUnderDeck - high) / kStoreyHeight + .35));
				const double storey = (kUnderDeck - high) / storeys;
				const int bays=arcade.bays;
				const double bay=arcade.pitch();
				const double shopDepth=Min(2.86,width*.30);
				const bool terminal = layout.hall && arcade.first == 0;
				if (terminal)
				{
					for (const double x : layout.hall->liftX)
					{
						lift(geometry,base,x,layout.hall->liftZ,high+.11,RailwaySite::kPlatformHeight);
					}
				}
				mass(site.left,bottom,high+.11,span.x,span.y);
				mass(site.left,high+2.95,kUnderDeck,terminal ? span.x+bay : span.x,span.y);
				if (terminal)
				{
					// 両側の入口からEVまでを中空に保ち、線路下の天井だけを渡す。
					mass(site.left,high+2.95,kUnderDeck,span.x,layout.hall->liftZ-1.);
					mass(site.left,high+2.95,kUnderDeck,layout.hall->liftZ+1.,span.x+bay);
					fixture(geometry,Light,base,{middleX,high+2.87,layout.hall->gateZ},{width*.55,.10,.3});
				}
				for (int i=0;i<=bays;++i)
				{
					const double z=span.x+bay*i;
					mass(site.left,high+.11,high+2.95,Max(span.x,z-.25),Min(span.y,z+.25));
					if (i==bays || (terminal && i==0)) { continue; }
					const double left=site.left+(arcade.gate(i,-1.) ? gateDepth : shopDepth);
					const double right=site.right-shopDepth;
					if (right>left)
					{
						box(geometry.parts[Recess],base,{(left+right)*.5,high+1.53,z+bay*.5},{right-left,2.84,bay-.5});
					}
				}
				for (const double side : {-1.0,1.0})
				{
					const double wall = side < 0 ? site.left : site.right; const Vec3 along = base.along * -side;
					const auto facade = [&](Material material,double z,double y,double depth,double tall,double wide)
					{
						box(geometry.parts[material],base,{wall + side * depth * .5,y,z},{depth,tall,wide});
					};
					for (int index = 0; index <= bays; ++index) { facade(Concrete,Clamp(span.x + bay * index,span.x + .25,span.y - .25),(high + kUnderDeck) * .5,.35,kUnderDeck - high,.5); }
					for (int index = 0; index < bays; ++index)
					{
						const double z=arcade.center(index);
						const bool gate=arcade.gate(index,side) || (terminal && index==0);
						const auto detail = [&](Material material,double dx,double y,double dz,double d,double h,double w)
						{
							fixture(geometry,material,base,{wall+side*dx,high+y,z+dz},{d,h,w});
						};
						const uint32 tenant=arcade.tenant(node.id,index,side);
						const double canopy=gate ? 3.2 : (tenant%3==1 ? 1.35 : .88);
						facade(Roof,z,high+3.03,canopy,.14,bay-.5);
						detail(Sash,canopy,3.02,0,.07,.19,bay-.5);
						detail(Light,canopy*.6,2.93,0,.14,.05,bay*.5);
						if (gate)
						{
							if (terminal)
							{
								const double aisle = layout.hall->gateZ-z;
								for (const double post : {-1.,1.})
								{
									detail(Steel,3.,1.5,post*(bay*.5-.5),.14,3.,.14);
									detail(Sash,-1.16,.61,aisle+post*.65,1.52,.99,.28);
									detail(Recess,-1.16,1.14,aisle+post*.65,1.54,.08,.30);
									detail(Tactile,-.62,1.21,aisle+post*.65,.2,.05,.22);
								}
								facade(Steel,z,high+3.57,.24,.94,bay-.55);
								geometry.signs << Sign{base.point(wall+side*.29,high+3.58,z),along,side<0 ? U"中央改札" : U"反対口",bay-.85};
								continue;
							}
							// 広場から見える改札機・券売機・天井灯。中央の通り抜けを空けておく。
							detail(Recess,-gateDepth+.05,1.55,0,.12,2.87,bay-.98);
							detail(Light,-1.65,2.96,0,.24,.08,bay-.99);
							for (const double post : {-1.0,1.0})
							{
								detail(Steel,3.0,1.5,post*(bay*.5-.5),.14,3.0,.14);
								detail(Sash,-1.9,.60,post*.75,1.65,.98,.27);
								detail(Recess,-1.9,1.11,post*.75,1.68,.09,.28);
								detail(Tactile,-1.3,1.17,post*.75,.22,.04,.20);
							}
							detail(Steel,-2.7,1.07,bay*.5-.96,1.0,1.92,.79);
							detail(Light,-2.18,1.37,bay*.5-.96,.07,.49,.63);
							detail(Recess,-2.18,.84,bay*.5-.96,.08,.14,.47);
							facade(Steel,z,high+3.57,.24,.94,bay-.55);
							geometry.signs << Sign{base.point(wall+side*.29,high+3.58,z),along,U"改札口",3.2};
						}
						else
						{
							const Float3 normal{base.right*side};
							const auto panel=[&](double dx,double y,double dz,double w,double h,const RectF& uv)
							{
								signs.face(Float3{base.point(wall+side*dx,high+y,z+dz)},normal,static_cast<float>(w),static_cast<float>(h),uv);
							};
							// ガラスの腰壁と欄間、引き戸、建具の引き手を分ける。
							const double sill=(tenant%2) ? .45 : .24;
							shopInterior(geometry,base,side,wall,high,z,bay,shopDepth,tenant);
							BuildingSignage::Builder pane{geometry.parts[Showcase]};
							pane.face(Float3{base.point(wall+side*.055,high+1.53,z)},normal,
								static_cast<float>(bay-.50),2.84f,RectF{0,0,1,1});
							facade(Steel,z,high+2.45,.15,.09,bay-.56);
							facade(Sash,z,high+.14,.14,.12,bay-.5);
							const Material trim=(tenant%3==0) ? Timber : Sash;
							for (const double offset : {-1.,1.})
							{
								const double wing=bay*.25-.16;
								detail(trim,.1,.19+sill*.5,offset*(bay*.25+wing*.5),.1,sill,wing);
								detail(trim,.10,1.52,offset*bay*.25,.12,2.7,.08);
								detail(Steel,.10,1.52,offset*bay*.40,.08,2.7,.06);
								detail(Sash,.16,1.12,offset*.13,.08,.48,.04);
							}
							facade(Steel,z,high+1.32,.12,2.31,.06);
							facade(Steel,z,high+3.56,.18,.93,bay-.54);
							panel(.205,3.56,0,bay-.6,.88,BuildingSignage::Atlas::ground(tenant));
							panel(.235,3.56,0,3.32,.83,BuildingSignage::Atlas::name(tenant));
							panel(.19,1.47,(tenant%2 ? 1 : -1)*bay*.33,.6,.96,BuildingSignage::Atlas::stand(tenant));
							if (tenant%3!=0)
							{
								detail(Steel,.64,.68,-bay*.36,.13,1.16,.62);
								detail(Steel,.60,.16,-bay*.36,.58,.09,.7);
								panel(.73,.73,-bay*.36,.6,1.01,BuildingSignage::Atlas::stand(tenant));
							}
						}
						for (int floor = 1; floor < storeys; ++floor)
						{
							const double y = high + storey * floor + storey * .5 + .15;
							facade(Recess,z,y,.08,1.89,bay-1.04);
							facade(Sash,z,y-.92,.26,.09,bay-.94);
							facade(Steel,z,y+.94,.24,.12,bay-.88);
							for (int pane=0; pane<4; ++pane)
							{
								const double paneWidth=(bay-1.18)*.25;
								const double center=z+paneWidth*(pane-1.5);
								facade(Glass,center,y,.1,1.73,paneWidth-.06);
								// 階とテナントでブラインドを下ろす高さを変える。
								const uint32 shade=BuildingSignage::pick(tenant+static_cast<uint32>(index*41+floor*7),static_cast<uint32>(pane/2));
								const double drop=.14+.27*(shade%6);
								facade(shade%4==0 ? Sash : Steel,center,y+.86-drop*.5,.115,drop,paneWidth-.09);
								if (pane>0) { facade(Sash,center-paneWidth*.5,y,.13,1.74,.055); }
							}
							facade(Steel,z,y+.43,.14,.06,bay-1.12);
						}
					}
					facade(Concrete,middleZ,kUnderDeck - .25,.45,.5,length);
					for (double z = span.x; z < span.y - .01; z += 4)
					{
						const double from = side < 0 ? site.left - kApron : site.right;
						groundTile(geometry.parts[Paving],world,base,from,from + kApron,z,Min(z + 4,span.y),.09);
					}
				}
				// 妻側は道路に面するので、上の階と同じ窓を付ける。
				for (const double z : {span.x,span.y})
				{
					for (int floor = 0; floor < storeys; ++floor)
					{
						const double y=high+storey*(floor+.5)+.1;
						const double paneWidth=width*.62/6;
						box(geometry.parts[Recess],base,{middleX,y,z},{width*.62+.2,1.9,.15});
						for (int pane=0; pane<6; ++pane)
						{
							const double x=middleX+paneWidth*(pane-2.5);
							box(geometry.parts[Glass],base,{x,y,z},{paneWidth-.07,1.76,.21});
							box(geometry.parts[Steel],base,{x,y+.65,z},{paneWidth-.09,.40,.24});
						}
						box(geometry.parts[Sash],base,{middleX,y-.93,z},{width*.62+.24,.09,.48});
					}
				}
				const double nameWidth=Min(Clamp((node.name.size()+1)*.83+1.2,4.,8.),length*.6);
				for (const double side : {-1.,1.})
				{
					const double wall=side<0 ? site.left : site.right;
					box(geometry.parts[Steel],base,{wall+.25*side,kUnderDeck+.65,middleZ},{.5,.92,nameWidth+.16});
					geometry.signs << Sign{base.point(wall+.54*side,kUnderDeck+.65,middleZ),base.along*-side,node.name+U"駅",nameWidth};
				}
			}
			// 車路と空き車室も含めて歩道際まで舗装する。車体は実際の入出庫状態から描く。
			for (const auto& yard : site.yards)
			{
				// 道路予約帯の余白と測量の端数を歩道の下に差し込む。
				const double apron=GenerationSettings::get().parcels_roadMargin+.29;
				for (double z=yard.start-apron;z<yard.end+apron-.01;z+=2) for (double x=yard.left-apron;x<yard.right+apron-.01;x+=2)
				{
					groundTile(geometry.parts[Asphalt],world,base,x,Min(x+2,yard.right+apron),z,Min(z+2,yard.end+apron),.085);
				}
				if (yard.edgeId<0) { continue; }
				parkingFence(geometry,world,base,site,yard,piers);
				// 高架下の車路を照らす直付け照明。高架橋の床版幅からはみ出さない。
				for (double z=yard.start+4.;z<yard.end-1.;z+=10.)
				{
					if (stub && z<.85) { continue; }
					const double x=Clamp((yard.left+yard.right)*.5,-3.,3.);
					if (x<yard.left || x>yard.right || groundAt(world,base.point(x,0,z))>base.origin.y-3.8) { continue; }
					fixture(geometry,Light,base,{x,-.52,z},{.32,.12,1.68});
				}
				const Vec3 gate=base.point(yard.gate.x,0,yard.gate.y),curb=base.point(yard.curb.x,0,yard.curb.y);
				const Vec3 axis=(curb-gate).normalized();
				const RailwaySite::Frame path{gate,axis,{axis.z,0,-axis.x}};
				for (double z=-1;z<gate.distanceFrom(curb);z+=1)
				{
					groundTile(geometry.parts[Asphalt],world,path,-2.65,2.65,z,Min(z+1,gate.distanceFrom(curb)),.09);
				}
				const auto parking=yard.layout(piers);
				parkingEntrance(geometry,world,base,yard,parking,piers,node.id);
				const RailwaySite::Frame row=parking.transverse ? RailwaySite::Frame{base.origin,-base.right,base.along} : base;
				for (const auto& stall : parking.spaces)
				{
					const Vec2 spot=stall.center;
					const double side=spot.x<stall.aisle ? -1. : 1.;
					for (const double line : {spot.y-1.28,spot.y+1.28})
					{
						groundTile(geometry.parts[WhiteLine],world,row,spot.x-2.47,spot.x+2.47,line-.045,line+.045,.114);
					}
					const double x=spot.x+side*1.78;
					const double y=groundAt(world,row.point(x,0,spot.y))-base.origin.y;
					box(geometry.parts[Concrete],row,{x,y+.17,spot.y},{.16,.16,1.58});
				}
			}
		}
	}
	ColorF color(size_t material)
	{
		const std::array<ColorF,Count> palette={ColorF{.60,.59,.54},ColorF{.50,.53,.54},ColorF{.38,.42,.43},ColorF{.23,.38,.43},
			ColorF{.94,.71,.20},ColorF{.49,.33,.20},ColorF{.95,.93,.78},ColorF{.34,.35,.32},
			ColorF{.72,.69,.62},ColorF{.24,.25,.25},ColorF{.29,.44,.24},ColorF{.92,.92,.86},ColorF{.32,.45,.42},
			ColorF{1},ColorF{.14,.16,.17},ColorF{.72,.74,.73},ColorF{1},ColorF{.23,.38,.43},ColorF{.77,.13,.09}};
		return palette[material].removeSRGBCurve();
	}
	Geometry station(const TrainNetwork& network, const World& world, int stationId)
	{
		Geometry geometry; const auto* node = network.getNode(stationId);
		const auto layout = RailwaySite::stationLayout(network,stationId);
		if (!node || !layout) { return geometry; }
		const auto base = (node->stationKind==StationKind::Local && !node->concourse && !layout->hall) ? layout->localBuilding() : layout->frame;
		const bool urban = layout->platforms.size()>1 || node->edgeIds.size()>1;
		const bool underground = node->stationKind == StationKind::Underground;
		for (size_t i = 0; i < layout->platforms.size(); ++i)
		{
			platformMesh(geometry,world,*node,*layout,i);
		}
		if (underground)
		{
			// 地上は階段屋根とエレベーター棟だけ。ホームの駅舎を地上へ複製しない。
			const Vec3 entrance = RailwaySite::stationEntrance(world,*layout,*node);
			const RailwaySite::Frame surface{entrance, base.along, base.right};
			for (const double x : {-2.5, 1.3})
			{
				box(geometry.parts[Concrete], surface, {x, -1.5, 0}, {.18, 3, 7.8});
			}
			box(geometry.parts[Concrete], surface, {-.6, -2.8, 3.3}, {3.6, .2, 1.1});
			box(geometry.parts[Concrete], surface, {-3.6, .12, 0}, {2.4, .24, 9.6});
			box(geometry.parts[Concrete], surface, {3.0, .12, 0}, {3.6, .24, 9.6});
			for (const double z : {-4.3, 4.3})
			{
				box(geometry.parts[Concrete], surface, {-.6, .12, z}, {3.6, .24, 1.0});
			}
			for (const double x : {-2.5, 1.3})
			{
				box(geometry.parts[Concrete], surface, {x, .4, 0}, {.18, .8, 7.8});
				box(geometry.parts[Glass], surface, {x, 1.75, 0}, {.07, 1.9, 7.8});
				for (const double z : {-3.7, 0.0, 3.7})
				{
					box(geometry.parts[Steel], surface, {x, 1.5, z}, {.09, 3, .09});
				}
			}
			box(geometry.parts[Roof], surface, {-.6, 3.1, 0}, {4.2, .18, 8.3});
			box(geometry.parts[Glass], surface, {3.2, 1.9, .6}, {2.4, 3.8, 3.8});
			box(geometry.parts[Steel], surface, {3.2, 3.85, .6}, {2.55, .16, 3.95});
			box(geometry.parts[Steel], surface, {3.2, 1.1, -1.33}, {1.1, 2.2, .05});
			geometry.signs << Sign{surface.point(-.6, 2.68, -3.98), surface.right, node->name + U"駅", 3.5};
			geometry.signs << Sign{surface.point(3.2, 3.1, -1.4), surface.right, U"EV", 1.5};
			// 開口した階段口と地下の中間踊り場。黒い立方体で入口を塞がない。
			for (int step = 0; step < 16; ++step)
			{
				box(geometry.parts[Concrete], surface, {-.6, -step * .18, -3.5 + step * .42}, {3.5, .18, .43});
			}
			fixture(geometry,Light, surface, {-.6, 2.9, 0}, {.25, .1, 5.8});
			return geometry;
		}
		// 分岐・通過線や車庫線には車止めを置かない。車道併設の電停も除く。
		const bool stub = node->edgeIds.size() == 1 && (node->concourse || layout->hall)
			&& !network.getEdge(node->edgeIds.front())->hasRoadLanes();
		if (stub)
		{
			const double offset = -layout->tracks.front().center;
			const double width = layout->platforms.front().width;
			const double span = offset + RailwaySite::kPlatformClearance + width - .01;
			const bool extended = node->concourse && layout->tracks.size() == 2 && offset > 1.5
				&& Abs(layout->tracks.back().center - offset) < .01
				&& layout->tracks.all([](const auto& track) { return track.width <= 3.201; })
				&& node->concourse->yards.any([&](const StationYard& yard)
					{ return yard.left <= -span && yard.right >= span && yard.start <= -2.9 && yard.end >= 0; });
			if (extended) { trackEnd(geometry,base,offset,width); }
			else { compactTrackEnd(geometry,*layout); }
		}
		if (node->concourse)
		{
			concourse(geometry,world,*node,base,RailwaySite::stationPiers(network,base),stub,*layout);
			if (node->forecourt) { forecourt(geometry,world,base,*node->forecourt,node->entrance); }
			return geometry;
		}
		if (layout->hall)
		{
			bridgeHall(geometry,world,*node,*layout);
			if (node->forecourt) { forecourt(geometry,world,base,*node->forecourt,node->entrance); }
			return geometry;
		}
		box(geometry.parts[Concrete],base,{-11, .45,14},{9,1.2,17});
		for (const double x : {-14.0,-8.0})
		{
			for (const double z : {8.0,20.0})
			{
				const double ground=groundAt(world,base.point(x,0,z))-base.origin.y;
				if (ground<-.15) { box(geometry.parts[Concrete],base,{x,(ground-.15)*.5,z},{.7,-ground-.15,.7}); }
			}
		}
		// 駅舎を中空の壁と開いた入口にする。改札・券売機・窓口が外から見える。
		const Material wall = urban ? Concrete : Timber;
		box(geometry.parts[wall],base,{-14.45,2.65,14},{.18,3.2,14});
		box(geometry.parts[wall],base,{-11,2.65,7.08},{7,3.2,.18});
		for (const Vec2 span : {Vec2{-14.5,-13.25},Vec2{-10.75,-7.5}})
		{
			box(geometry.parts[wall],base,{(span.x + span.y) * .5,2.65,20.92},{span.y - span.x,3.2,.18});
		}
		box(geometry.parts[wall],base,{-12,3.95,20.92},{2.5,.6,.18});
		box(geometry.parts[wall],base,{-7.55,1.65,14},{.18,1.2,14});
		for (const double z : {7.0,11.5,16.5,21.0}) { box(geometry.parts[wall],base,{-7.55,2.9,z},{.18,2.6,.22}); }
		box(geometry.parts[Steel],base,{-13.25,1.7,18.3},{.8,1.3,.5});
		box(geometry.parts[Glass],base,{-13.25,2.0,18.57},{.58,.32,.035});
		for (const double x : {-12.7,-11.3}) { box(geometry.parts[Steel],base,{x,1.58,17},{.3,1.06,1.7}); }
		geometry.signs << Sign{base.point(-12,3.38,21.04),base.right,U"改札",2.2};
		geometry.signs << Sign{base.point(-13.25,2.58,18.62),base.right,U"きっぷ",1.2};
		gable(geometry.parts[Roof], base, -15.3, -6.7, 5.8, 22.2, 4.35, 5.65);
		for (const double z : {9.0,14.0,19.0})
		{
			box(geometry.parts[Steel],base,{-7.46,2.75,z},{.10,1.65,2.8});
			box(geometry.parts[Glass],base,{-7.39,2.75,z},{.035,1.43,2.56});
			box(geometry.parts[Steel],base,{-7.35,2.75,z},{.025,1.5,.05});
		}
		box(geometry.parts[Concrete],base,{-6.7,1.0,14},{1.7,.10,5});
		box(geometry.parts[Roof],base,{-6.1,3.9,14},{3,.16,5.4});
		geometry.signs << Sign{base.point(-7.30,3.85,14),base.along,node->name+U"駅",4.8};
		// 地面から駅舎へ連続する階段。高架駅でも入口を浮かせない。
		const double ground = (node->forecourt ? node->forecourt->origin.y : groundAt(world,base.point(-12,0,40))) - base.origin.y;
		const double rise = Max(.18,1.05-ground); const int steps = Max(1,static_cast<int>(std::ceil(rise/.18)));
		for (int step = 0; step < steps; ++step)
		{
			const double top = 1.05-rise*step/steps;
			box(geometry.parts[Concrete],base,{-12,(top+ground)*.5,22.3+step*.28},{2.4,Max(.05,top-ground),.29});
		}
		for (const double x : {-13.3,-10.7})
		{
			RailStructure::prism(geometry.parts[Steel],base.point(x,1.05,22.1),base.point(x,ground,22.3+steps*.28),
				base.right,base.right,0,.035,.96,.90);
		}
		if (node->forecourt) { forecourt(geometry,world,base,*node->forecourt,node->entrance); }
		return geometry;
	}
	Geometry depot(const TrainNetwork& network, const World& world, const RailDepot& depot)
	{
		Geometry geometry; const auto frame = RailwaySite::depotFrame(network,depot); if (!frame) { return geometry; }
		const auto& base = *frame;
		box(geometry.parts[Ballast],base,{3.5,-.38,66},{18,.65,140});
		for (const double x : {-4.8,11.8})
		{
			for (int z = 0; z <= 132; z += 12)
			{
				box(geometry.parts[Steel],base,{x,1.0,static_cast<double>(z)},{.08,2.0,.08});
				const double ground = groundAt(world,base.point(x,0,z))-base.origin.y;
				if (ground<-.7) { box(geometry.parts[Concrete],base,{x,(ground-.7)*.5,static_cast<double>(z)},{.8,-ground-.7,.8}); }
			}
			for (const double height : {.65,1.35,1.96}) { box(geometry.parts[Steel],base,{x,height,66},{.045,.045,132}); }
		}
		// 2線とも間口を開け、車体の位置にシャッターや柱を置かない。
		for (const double x : {-4.2,3.5,11.2})
		{
			for (const double z : {35.0,55.0,75.0,95.0,115.0}) { box(geometry.parts[Steel],base,{x,2.9,z},{.25,5.8,.25}); }
		}
		for (const double x : {-4.35,11.35})
		{
			box(geometry.parts[Concrete],base,{x,1.3,75},{.16,2.6,80});
			box(geometry.parts[Glass],base,{x,3.5,75},{.10,1.5,79});
			box(geometry.parts[Roof],base,{x,5.0,75},{.16,1.4,80});
		}
		for (const Vec2 span : {Vec2{-4.6,3.5},Vec2{3.5,11.6}}) { gable(geometry.parts[Roof],base,span.x,span.y,34,116,5.9,6.9); }
		for (const double z : {35.0,55.0,75.0,95.0,115.0})
		{
			box(geometry.parts[Steel],base,{3.5,5.7,z},{15.5,.25,.25});
		}
		for (const double x : {0.0,7.0})
		{
			box(geometry.parts[Steel],base,{x,.6,129},{2.2,.18,.18});
			for (const double offset : {-.7,.7}) { box(geometry.parts[Steel],base,{x+offset,.3,129},{.12,.6,.18}); }
		}
		geometry.signs << Sign{base.point(-4.48,4.7,52),base.along,depot.name,6.0};
		return geometry;
	}
	Array<Train> parkedTrains(const TrainNetwork& network)
	{
		Array<Train> result;
		for (const auto& depot : network.depots())
		{
			for (size_t siding = 0; siding < depot.sidingNodes.size(); ++siding)
			{
				const auto route = network.findRoute(depot.throatNodeId,depot.sidingNodes[siding]); if (route.size()!=1) { continue; }
				const auto* edge = network.getEdge(route.front()); if (!edge || edge->length<120) { continue; }
				Train train; train.type = siding==0 ? TrainType::Local : TrainType::Express;
				train.currentEdge = edge->id; train.routeEdges = route; train.forward = edge->nodeA == depot.throatNodeId;
				train.arcPos = 108; train.state = TrainState::OutOfService;
				result << std::move(train);
			}
		}
		return result;
	}
}
