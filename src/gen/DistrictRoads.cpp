#include "GenerationSettings.hpp"
#include "DistrictRoads.hpp"
#include "RoadNodeIndex.hpp"
#include "StreetProfile.hpp"
#include "RoadAlignment.hpp"
#include "StationAccess.hpp"
#include "SettlementFringe.hpp"
#include "IndustrialLayout.hpp"
#include "TownOutline.hpp"
#include "NewTownLayout.hpp"
#include "UrbanMosaic.hpp"
#include "StreetBlocks.hpp"
#include "ParcelRoadIndex.hpp"
#include "../road/RoadNetwork.hpp"
#include "../world/World.hpp"
#include "../debug/DebugLog.hpp"
#include <algorithm>
#include <cmath>
#include <queue>
#include <random>

namespace DistrictRoads
{
	namespace
	{
		Vec2 safeNormalized(Vec2 v, Vec2 fallback = Vec2{ 1.0, 0.0 })
		{
			if (v.lengthSq() < 1e-6) return fallback;
			v.normalize();
			return v;
		}

		/// @brief 街路が届かない外縁を農地に戻す。駅前は後から追加する広場の取付道路・路地も含める。
		void trimUnservedBlocks(MapGenerator::Settlement& settlement,const RoadNetwork& network,bool stationPass)
		{
			const auto& plan=settlement.plan;
			const Vec2 axisX=settlement.gridAxisX,axisZ=settlement.gridAxisZ,halfExtent=plan.halfExtent;
			if (plan.footprint.empty()) { return; }
			// 都市内の各駅で、広場の取付道路と路地が揃ってから接道を判定する。
			const auto stations = plan.scale == 0 ? UrbanStructure::stationPositions(plan) : Array<Vec2>{};
			if (stationPass && stations.isEmpty()) { return; }
			constexpr double kServedDistance=46,kEstateServedDistance=90,kSampleStep=20;
			auto& footprint=settlement.plan.footprint;
			Grid<float> roadDistance(footprint.cells.size(),1000.0f);
			const Vec2 reach=halfExtent+Vec2{kServedDistance,kServedDistance};
			for (const auto& edge:network.edges())
			{
				if (edge.id<0 || !edge.hasRoadLanes() || (stationPass ? edge.tunnel || edge.useElevation : edge.designGrade)) { continue; }
				const auto toLocal=[&](Vec3 position) { const Vec2 delta{position.x-settlement.center.x,position.z-settlement.center.y}; return Vec2{delta.dot(axisX),delta.dot(axisZ)}; };
				const Vec2 a=toLocal(network.getNode(edge.nodeA)->position),b=toLocal(network.getNode(edge.nodeB)->position);
				if (Min(Abs(a.x),Abs(b.x))>reach.x+edge.length || Min(Abs(a.y),Abs(b.y))>reach.y+edge.length) { continue; }
				const auto curve=network.getBezier(edge.id); if (!curve) { continue; }
				const int samples=Max(1,static_cast<int>(Ceil(curve->totalLength/kSampleStep)));
				for (int sample=0;sample<=samples;++sample)
				{
					const Vec2 point=toLocal(curve->positionAt(curve->totalLength*sample/samples));
					const Point cell{static_cast<int>(Floor((point.x-footprint.origin.x)/UrbanMorphology::Footprint::kCell)),static_cast<int>(Floor((point.y-footprint.origin.y)/UrbanMorphology::Footprint::kCell))};
					for (int dy=-3;dy<=3;++dy) { for (int dx=-3;dx<=3;++dx)
					{
						const Point other=cell+Point{dx,dy};
						if (roadDistance.inBounds(other)) { roadDistance[other]=Min(roadDistance[other],static_cast<float>(footprint.center(other).distanceFrom(point))); }
					} }
				}
			}
			for (const Point cell:step(roadDistance.size()))
			{
				if (roadDistance[cell]<kServedDistance || footprint.at(cell)!=UrbanMorphology::Footprint::Use::Built) { continue; }
				const Vec2 center = footprint.center(cell);
				const bool nearStation = stations.any([&](Vec2 station) { return center.distanceFromSq(station) < Square(420.); });
				if (stationPass!=nearStation) { continue; }
				// 城址と公園は奥に道がなくても残す。工業地は敷地が深いぶん、道から遠い所まで残す。
				const auto district = UrbanMorphology::sample(plan, center).district;
				if (district!=UrbanMorphology::District::Civic && (district!=UrbanMorphology::District::Industry || roadDistance[cell]>=kEstateServedDistance)) { footprint.cells[cell]=static_cast<uint8>(UrbanMorphology::Footprint::Use::Outside); }
			}
			footprint.rebuildDistances();
		}

		struct Lane { Vec2 from, to; Array<Vec2> bends{}; };

		/// @brief 三叉路や折れ点で新たな通りが既存の道と鋭角に重ならないかを調べる。
		bool availableArm(const RoadNetwork& network,int end,Vec2 into)
		{
			const auto* node=network.getNode(end);
			if (node->attachments.size()>=4) { return false; }
			for (const auto& arm : node->attachments)
			{
				const auto path=network.getBezier(arm.edgeId);
				if (!path) { return false; }
				const bool start=network.getEdge(arm.edgeId)->nodeA==end;
				const Vec2 outward=path->tangent(start ? 0.f : 1.f).xz().normalized()*(start ? 1. : -1.);
				if (outward.dot(into)>.57) { return false; }
			}
			return true;
		}

		/// @brief 駅近くで街路の向きが変わる大街区を、既存街路と直交する路地で分ける。
		/// @details 街区の外接矩形には広場・線路も含まれる。道路を引ける連続した奥行きを両側で測る。
		void stationBackstreets(Array<Lane>& lanes,Vec2 station,const MapGenerator::Settlement& town,
			ParcelRoadIndex& occupied,const World& world,const RoadNetwork& network,double snap,bool closeCorner)
		{
			constexpr double kSpan=74.,kReach=210.,kDepth=28.;
			// 駅前通りの先で住宅と商店が混在する一周り外の街区も対象にする。
			constexpr double kInnerRadius=320., kRadius=485.;
			// 細かく分割された道路でも、既存の交差点を生かして反対側へ接続する。
			const auto endpoint=[&](Vec2 point,Vec2 into,int id) -> Optional<Vec2>
			{
				const auto* edge=network.getEdge(id);
				if (!edge || !StationAccess::isStreet(*edge) || edge->useElevation || edge->tunnel) { return none; }
				for (const int end : {edge->nodeA,edge->nodeB})
				{
					const auto* node=network.getNode(end);
					if (node->position.xz().distanceFromSq(point)>=Square(snap)) { continue; }
					if (!availableArm(network,end,into)) { return none; }
					return node->position.xz();
				}
				return point;
			};
			struct Segment { int edgeId; Vec2 a,b; };
			Array<Segment> sides;
			Array<int> junctions;
			struct Opening { Vec2 point,dir; int node; };
			Array<Opening> openings;
			for (const auto& edge : network.edges())
			{
				if (!StationAccess::isStreet(edge) || edge.useElevation || edge.tunnel) { continue; }
				const int id=edge.id;
				const auto* a=network.getNode(edge.nodeA);
				const auto* b=network.getNode(edge.nodeB);
				if (Min(a->position.xz().distanceFromSq(station),b->position.xz().distanceFromSq(station))>Square(kRadius+40.)) { continue; }
				for (const auto* end : {a,b})
				{
					// 広場に近い行き止まりと、幹線が細い道に折れる角は新しい道の接続先にする。
					const auto& arms=end->attachments;
					if (arms.isEmpty() || arms.size()>3 || arms.front().edgeId!=id) { continue; }
					const Vec2 point=end->position.xz();
					if (point.distanceFromSq(station)<Square(350.))
					{
						// 交差点に足りない一辺の向き。既存の通りをまっすぐ伸ばす。
						for (const auto& arm : arms)
						{
							const auto* street=network.getEdge(arm.edgeId);
							if (!street || !StationAccess::isStreet(*street) || street->useElevation || street->tunnel) { continue; }
							const auto path=network.getBezier(arm.edgeId);
							if (!path) { continue; }
							const bool start=street->nodeA==end->id;
							const Vec2 dir=path->tangent(start ? 0.f : 1.f).xz().normalized()*(start ? -1. : 1.);
							if (endpoint(point,dir,id)) { openings << Opening{point,dir,end->id}; }
						}
					}
					if (arms.size()>2 || point.distanceFromSq(station)>Square(145.)) { continue; }
					if (arms.size()==2)
					{
						const auto direction=[&](int arm)
						{
							const auto* road=network.getEdge(arm);
							const auto neighbor=network.getNode(road->nodeA==end->id ? road->nodeB : road->nodeA);
							return (neighbor->position-end->position).xz().normalized();
						};
						if (direction(id).dot(direction(arms.back().edgeId))<-.47) { continue; }
					}
					junctions << end->id;
				}
				const auto curve=network.getBezier(id);
				if (!curve) { continue; }
				const int count=Max(1,static_cast<int>(Ceil(curve->totalLength/13)));
				Vec2 previous=curve->p0.xz();
				for (int i=1;i<=count;++i)
				{
					const Vec2 next=curve->evaluate(static_cast<float>(i)/count).xz();
					sides << Segment{id,previous,next};
					previous=next;
				}
			}
			struct Option { Lane lane; double score; double minimum; };
			Array<Option> options;
			const auto room=[&](const Lane& lane,double inset,double width)
			{
				const Vec2 dir=(lane.to-lane.from).normalized(),side{-dir.y,dir.x};
				const Vec2 a=lane.from+dir*inset,b=lane.to-dir*inset,v=side*width;
				return !occupied.overlaps(ParcelGeometry::Quad{a-v,b-v,b+v,a+v});
			};
			const auto fitsTerrain=[&](const Lane& lane)
			{
				const double length=lane.from.distanceFrom(lane.to);
				const auto ground=[&](Vec2 p){ return world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y)); };
				double previous=ground(lane.from);
				const int steps=static_cast<int>(Ceil(length/5.));
				for (int i=1;i<=steps;++i)
				{
					const Vec2 p=lane.from.lerp(lane.to,static_cast<double>(i)/steps),delta=p-town.center;
					const Vec2 local{delta.dot(town.gridAxisX),delta.dot(town.gridAxisZ)};
					const double h=ground(p);
					if (Abs(h-previous)>.10*length/steps || h<=world.waterPlanningHeight(p.x,p.y)+1.
						|| std::isfinite(world.rivers().leveeRoadFloor(p)) || UrbanMorphology::isReservedGreen(town.plan,local)
						|| UrbanMorphology::inIndustry(town.plan,local) || (town.plan.civic && town.plan.civic->contains(local))) { return false; }
					previous=h;
				}
				return true;
			};
			const auto reserve=[&](const Lane& lane)
			{
				const Vec2 dir=(lane.to-lane.from).normalized(),v=Vec2{-dir.y,dir.x}*2.8;
				occupied.add({lane.from-v,lane.to-v,lane.to+v,lane.from+v});
			};
			const auto consider=[&](const Lane& lane,bool reconnect)
			{
				const Vec2 center=(lane.from+lane.to)*.5;
				const double length=lane.from.distanceFrom(lane.to);
				if (length<(reconnect ? 46. : kSpan) || length>kReach || center.distanceFromSq(station)>Square(kRadius)) { return; }
				const double inset=Min(28.,length*.36);
				// 外側では両側にもう一列ずつ宅地が収まり、市街地の中にある大街区だけを割る。
				const bool outer=center.distanceFromSq(station)>Square(kInnerRadius);
				if (outer)
				{
					const Vec2 delta=center-town.center;
					if (!UrbanMorphology::inCore(town.plan,{delta.dot(town.gridAxisX),delta.dot(town.gridAxisZ)})) { return; }
				}
				const double minimum=reconnect ? 16. : (outer ? 36. : kDepth);
				if (!room(lane,11.,4.) || !room(lane,inset,minimum)) { return; }
				double depth=minimum;
				while (depth<54. && room(lane,inset,depth+4.)) { depth+=4.; }
				if (!fitsTerrain(lane)) { return; }
				options << Option{lane,Min(length,144.)*depth+(reconnect ? 8000. : 0.),minimum};
			};
			// 駅前広場で街区の輪郭が閉じなくなることがある。各通りの法線上で最初に当たる道を探す。
			for (const auto& start : sides)
			{
				if (start.a.distanceFromSq(start.b)<4.) { continue; }
				const Vec2 source=(start.a+start.b)*.5,along=(start.b-start.a).normalized();
				for (const int id : junctions)
				{
					const auto* node=network.getNode(id);
					const Vec2 end=node->position.xz();
					if (end.distanceFromSq(source)>Square(kReach) || end.distanceFromSq(source)<Square(40.)) { continue; }
					const Vec2 dir=(end-source).normalized();
					if (Abs(dir.dot(along))>.55 || !endpoint(end,-dir,node->attachments.front().edgeId)) { continue; }
					if (const auto from=endpoint(source,dir,start.edgeId)) { consider({*from,end},true); }
				}
				for (const double sign : {-1.,1.})
				{
					const Vec2 normal=Vec2{-along.y,along.x}*sign;
					const auto from=endpoint(source,normal,start.edgeId);
					if (!from || !room({*from,*from+normal*kSpan},30.,12.)) { continue; }
					double span=kReach;
					int hit=-1;
					for (const auto& end : sides)
					{
						const double a=(end.a-source).dot(along),b=(end.b-source).dot(along);
						if ((a>0)==(b>0) || Abs(a-b)<1e-6) { continue; }
						const double d=(end.a.lerp(end.b,a/(a-b))-source).dot(normal);
						if (d<.01 || d>=span) { continue; }
						span=d;
						hit=Abs(a-b)>.72*end.a.distanceFrom(end.b) ? end.edgeId : -1;
					}
					if (hit<0 || span<kSpan) { continue; }
					if (const auto to=endpoint(source+normal*span,-normal,hit)) { consider({*from,*to},false); }
				}
			}
			const auto used=[&](Vec2 point)
			{
				return lanes.any([&](const Lane& other)
				{
					return Min(point.distanceFromSq(other.from),point.distanceFromSq(other.to))<Square(14.);
				});
			};
			options.sort_by([](const Option& a,const Option& b){ return a.score>b.score; });
			for (const auto& option : options)
			{
				const auto& lane=option.lane;
				const double length=lane.from.distanceFrom(lane.to);
				if (!room(lane,11.,4.) || !room(lane,Min(28.,length*.36),option.minimum)) { continue; }
				// 候補の採用順で重複する道を除き、同じ交差点に何本も路地を集めない。
				if (used(lane.from) || used(lane.to)) { continue; }
				reserve(lane);
				lanes << lane;
			}
			// 駅裏に向かい合う道がないとき、一街区だけ角を回って別の通りへ抜ける。
			// 線路や高架下の駐車場に沿う区間は、片側に一列分の奥行きがあればよい。
			const auto canExtend=[&](Vec2 point,Vec2 bend)
			{
				if (!room({point,bend},11.,4.)) { return false; }
				const Vec2 dir=(bend-point).normalized(),side{-dir.y,dir.x};
				for (const double sign : {-1.,1.})
				{
					const Vec2 offset=side*(sign*12.);
					if (room({point+offset,bend+offset},23.,12.)) { return fitsTerrain({point,bend}); }
				}
				return false;
			};
			// 線路沿いでは両側の宅地が揃わなくても、既存の通りが向かい合えば片側だけで間口を確保できる。
			for (const auto& a : openings)
			{
				if (a.point.distanceFromSq(station) > Square(155.) || used(a.point)) { continue; }
				for (const auto& b : openings)
				{
					const Vec2 delta = b.point - a.point;
					if (!InRange(delta.lengthSq(), Square(kSpan), Square(kReach))) { continue; }
					const Vec2 dir = delta.normalized();
					if (a.dir.dot(dir) < .98 || b.dir.dot(-dir) < .98 || used(b.point)) { continue; }
					if (!availableArm(network, a.node, dir) || !availableArm(network, b.node, -dir)
						|| !canExtend(a.point, b.point)) { continue; }
					const Lane link{a.point, b.point};
					reserve(link);
					lanes << link;
					break;
				}
			}
			if (!closeCorner) { return; }
			Optional<Lane> best;
			double area=0;
			openings.remove_if([&](const Opening& opening){ return used(opening.point); });
			for (const auto& a : openings)
			{
				if (a.point.distanceFromSq(station)>Square(155.)) { continue; }
				for (const auto& b : openings)
				{
					const Vec2 delta=b.point-a.point;
					const double parallel=a.dir.dot(b.dir);
					// 急斜面などで奥へ抜けられない街区も、平坦な側にある二つの通りを延ばして結ぶ。
					if (parallel>.99 && Abs(delta.dot(a.dir))<12. && InRange(delta.lengthSq(),Square(48.),Square(94.)))
					{
						for (double reach=194.;reach>=82.;reach-=16.)
						{
							const Vec2 first=a.point+a.dir*reach,last=b.point+b.dir*reach;
							const double size=reach*first.distanceFrom(last);
							if (size<=area) { break; }
							if (Max(first.distanceFromSq(station),last.distanceFromSq(station))>Square(265.)
								|| !InRange(first.distanceFromSq(last),Square(48.),Square(94.))) { continue; }
							if (!room({first,last},-5.,12.) || !canExtend(a.point,first) || !canExtend(b.point,last)
								|| !fitsTerrain({first,last})) { continue; }
							best=Lane{a.point,b.point,{first,last}};
							area=size;
							break;
						}
					}
					if (Abs(parallel)>.22) { continue; }
					const double det=a.dir.cross(b.dir);
					const double u=delta.cross(b.dir)/det,v=delta.cross(a.dir)/det;
					if (Min(u,v)<68. || Max(u,v)>238. || u+v>420. || u*v<=area) { continue; }
					const Vec2 bend=a.point+a.dir*u;
					if (bend.distanceFromSq(station)>Square(305.) || occupied.overlaps(ParcelGeometry::footprint(bend,18.,0.))) { continue; }
					if (!canExtend(a.point,bend) || !canExtend(b.point,bend)) { continue; }
					best=Lane{a.point,b.point,{bend}};
					area=u*v;
				}
			}
			if (best)
			{
				Vec2 previous=best->from;
				for (const Vec2 p : best->bends) { reserve({previous,p}); previous=p; }
				reserve({previous,best->to});
				lanes << *best;
			}
		}

		uint32 districtHash(uint64 seed, int a, int b, int c = 0)
		{
			uint64 value = seed ^ (static_cast<uint64>(a) * 0x9E3779B97F4A7C15ULL);
			value ^= static_cast<uint64>(b) * 0xBF58476D1CE4E5B9ULL;
			value ^= static_cast<uint64>(c) * 0x94D049BB133111EBULL;
			value ^= value >> 30;
			value *= 0xBF58476D1CE4E5B9ULL;
			value ^= value >> 27;
			value *= 0x94D049BB133111EBULL;
			value ^= value >> 31;
			return static_cast<uint32>(value);
		}

		float districtHashSigned(uint64 seed, int a, int b, int c = 0)
		{
			return (static_cast<float>(districtHash(seed, a, b, c) & 0xFFFFu) / 32767.5f) - 1.0f;
		}
		/// @brief Arterial / LocalRoad のみを街道候補エッジとみなす
		bool isKaidoEdge(const RoadNetwork& network, int edgeId)
		{
			const RoadEdge* e = network.getEdge(edgeId);
			if (!e || e->id < 0) return false;
			return e->roadType == RoadType::Arterial
				|| e->roadType == RoadType::LocalRoad;
		}

		/// @brief Change generation profiles together: geometry, lane directions and speed.
		void applyStreetProfile(RoadEdge& edge, int laneCount, bool arterial, bool reverse = false)
		{
			edge.roadType = arterial ? RoadType::Arterial : RoadType::LocalRoad;
			edge.lanes = RoadNetwork::buildDefaultLanes(laneCount, edge.roadType);
			edge.speedLimit = arterial ? (laneCount >= 4 ? GenerationSettings::get().districtRoads_mainStreetSpeed : GenerationSettings::get().districtRoads_collectorSpeed) : GenerationSettings::get().districtRoads_localSpeed;
			if (!arterial)
			{
				for (auto& lane : edge.lanes)
				{
					lane.lineLeft = lane.lineRight = LineType::None;
					if (laneCount == 1) { lane.dir = reverse ? LaneDir::Backward : LaneDir::Forward; }
				}
			}
			RoadNetwork::buildDefaultParts(edge);
		}

		/// @param bendA 始点側制御点の横ずれ [m]（左が正）。自然発生的な市街地の生活道路を緩く曲げる。
		/// @param bendB 終点側制御点の横ずれ [m]
		bool tryAddLocalRoadEdge(RoadNetwork& network, int nodeIdA, int nodeIdB, double bendA = 0.0, double bendB = 0.0)
		{
			// 地区内道路として成立する勾配だけを通し、直線ベースの生活道路エッジを追加する。
			if (nodeIdA < 0 || nodeIdB < 0) return false;
			if (nodeIdA == nodeIdB) return false;

			const RoadNode* na = network.getNode(nodeIdA);
			const RoadNode* nb = network.getNode(nodeIdB);
			if (!na || !nb) return false;

			const float dh = static_cast<float>(Math::Abs(na->position.y - nb->position.y));
			const float dist = static_cast<float>((na->position - nb->position).length());
			if (dist < 1.0f) return false;
			if (dh / dist > GenerationSettings::get().districtRoads_maxSlope) return false;

			const Vec3 dir = (nb->position - na->position);
			const Vec2 left = Vec2{ -dir.z, dir.x }.normalized();
			const Vec3 ctrlA = na->position + dir * (1.0 / 3.0) + Vec3{ left.x * bendA, 0.0, left.y * bendA };
			const Vec3 ctrlB = na->position + dir * (2.0 / 3.0) + Vec3{ left.x * bendB, 0.0, left.y * bendB };
			return static_cast<bool>(network.addEdge(nodeIdA, nodeIdB, ctrlA, ctrlB,
			                                         RoadType::LocalRoad, 2));
		}

		int ensureNodeWithMerge(
			RoadNodeIndex& nodeHash,
			const World& world,
			RoadNetwork& network,
			Vec2 xz,
			NodeType type = NodeType::Intersection)
		{
			// 新規候補点は既存近傍ノードへ吸着し、十分離れているときだけ新設する。
			const float y = world.sampleHeight(static_cast<float>(xz.x), static_cast<float>(xz.y));
			if (y < GenerationSettings::get().districtRoads_minimumDryHeight) return -1;
			const Vec3 pos{ xz.x, y, xz.y };

			const auto existing = nodeHash.findNearest(pos, network, GenerationSettings::get().districtRoads_nodeMergeRadius);
			if (existing) { return *existing; }

			const int nid = network.addNode(pos, type);
			nodeHash.insert(pos, nid);
			return nid;
		}

		void rebuildStraightGeometry(int edgeId, const World& world, RoadNetwork& network)
		{
			// 既存エッジを直線基準の制御点へ戻し、長さ・高低差・接続情報をまとめて更新する。
			RoadEdge* edge = network.getEdge(edgeId);
			if (!edge) return;

			const RoadNode* nodeA = network.getNode(edge->nodeA);
			const RoadNode* nodeB = network.getNode(edge->nodeB);
			if (!nodeA || !nodeB) return;

			const Vec3 dir = (nodeB->position - nodeA->position);
			edge->ctrlA = nodeA->position + dir * (1.0 / 3.0);
			edge->ctrlB = nodeA->position + dir * (2.0 / 3.0);

			if (const auto bez = network.getBezier(edgeId))
			{
				edge->length = bez->totalLength;
			}
			network.updateEdgeElevation(edgeId, world);
			network.rebuildNodeConnectivity(edge->nodeA, edge->nodeB);
		}

		bool insideCastleBlock(float lxA, float lzA, float lxB, float lzB)
		{
			const float midX = 0.5f * (lxA + lxB);
			const float midZ = 0.5f * (lzA + lzB);
			// A small civic square leaves the town centre walkable and connected.
			
			return (Math::Abs(midX) <= GenerationSettings::get().districtRoads_civicSquareHalfSize && Math::Abs(midZ) <= GenerationSettings::get().districtRoads_civicSquareHalfSize);
		}

		Array<float> buildCastleGridCoords(float halfExtent, uint64 seed, int axis)
		{
			// 城下町グリッドの分割数を、街区幅制約を守りつつ 64m 近傍になるよう選ぶ。
			Array<float> out;
			const float fullExtent = halfExtent * 2.0f;

			// セル幅制約 [64m, 190m] を満たす分割数を探索し、64m 近傍を優先する
			const int minCells = Max(1, static_cast<int>(Ceil(fullExtent / GenerationSettings::get().districtRoads_maximumBlockWidth)));
			const int maxCells = Max(minCells, static_cast<int>(Floor(fullExtent / GenerationSettings::get().districtRoads_minimumBlockWidth)));

			int bestCells = minCells;
			float bestScore = 1e30f;
			for (int cells = minCells; cells <= maxCells; ++cells)
			{
				const float cellW = fullExtent / cells;
				
				const float score = Math::Abs(cellW - GenerationSettings::get().districtRoads_preferredBlockWidth);
				if (score < bestScore)
				{
					bestScore = score;
					bestCells = cells;
				}
			}

			// Vary entire street intervals, never individual intersection positions.
			// Merchant frontage has shallow blocks; former residential quarters are deeper.
			Array<float> widths;
			float total = 0.0f;
			for (int i = 0; i < bestCells; ++i)
			{
				const bool merchantQuarter = Abs(i - bestCells / 2) <= bestCells / 5;
				const float districtScale = merchantQuarter ? (axis == 0 ? GenerationSettings::get().districtRoads_merchantWidthRatio : GenerationSettings::get().districtRoads_merchantDepthRatio) : (axis == 0 ? GenerationSettings::get().districtRoads_housingWidthRatio : GenerationSettings::get().districtRoads_housingDepthRatio);
				const float width = districtScale * (1.0f + districtHashSigned(seed, i, axis, 11) * 0.045f);
				widths << width;
				total += width;
			}
			out << -halfExtent;
			for (const float width : widths) { out << out.back() + fullExtent * width / total; }
			out.back() = halfExtent;
			return out;
		}

		int findEdgeBetweenNodes(const RoadNetwork& network, int nodeIdA, int nodeIdB)
		{
			if (nodeIdA < 0 || nodeIdB < 0) return -1;
			const RoadNode* nodeA = network.getNode(nodeIdA);
			if (!nodeA) return -1;
			for (const auto& att : nodeA->attachments)
			{
				const RoadEdge* e = network.getEdge(att.edgeId);
				if (!e || e->id < 0) continue;
				if ((e->nodeA == nodeIdA && e->nodeB == nodeIdB)
				 || (e->nodeA == nodeIdB && e->nodeB == nodeIdA))
				{
					return e->id;
				}
			}
			return -1;
		}

		double distanceXZ(const RoadNode* node, const Vec2& center)
		{
			if (!node) return 1e300;
			const double dx = node->position.x - center.x;
			const double dz = node->position.z - center.y;
			return std::sqrt(dx * dx + dz * dz);
		}

		Array<int> collectArterialNodesAroundRadius(
			const Vec2& center,
			float targetRadius,
			float tolerance,
			const RoadNetwork& network)
		{
			HashSet<int> nodeSet;
			for (const auto& edge : network.edges())
			{
				if (edge.id < 0 || edge.roadType != RoadType::Arterial) continue;
				const int ends[2] = { edge.nodeA, edge.nodeB };
				for (const int nodeId : ends)
				{
					const RoadNode* node = network.getNode(nodeId);
					if (!node) continue;
					const double d = distanceXZ(node, center);
					if (Math::Abs(d - targetRadius) <= tolerance)
					{
						nodeSet.insert(nodeId);
					}
				}
			}

			// リング帯で足りないときは半径内の幹線ノードへフォールバック
			if (nodeSet.size() < 2)
			{
				for (const auto& edge : network.edges())
				{
					if (edge.id < 0 || edge.roadType != RoadType::Arterial) continue;
					const int ends[2] = { edge.nodeA, edge.nodeB };
					for (const int nodeId : ends)
					{
						const RoadNode* node = network.getNode(nodeId);
						if (!node) continue;
						if (distanceXZ(node, center) <= targetRadius)
						{
							nodeSet.insert(nodeId);
						}
					}
				}
			}

			Array<int> out;
			out.reserve(nodeSet.size());
			for (const int nodeId : nodeSet) out << nodeId;
			return out;
		}

		/// @brief 広域生成で地図を横断する都市間幹線に割り当てる番号帯。
		bool isThroughRoute(const RoadRoute& route)
		{
			return route.kind == RoadRouteKind::NationalRoute && route.number > 0 && route.number < 100;
		}

		/// @brief 市街地の生成で置き換える前の路線順と進行方向。
		struct ClippedRoute
		{
			RoadRoute route;
			Array<bool> reversed;
			Array<bool> joinsPrevious;
			HashTable<size_t, Array<int>> through; ///< 市内で選定済みの区間。キーは元の路線へ復帰する位置。
		};

		/// @brief Clip the old regional network to the actual rotated town boundary.
		Array<int> cutCastleApproaches(const Vec2& center, const Vec2& axisX, const Vec2& axisZ,
			Vec2 halfExtent, const UrbanMorphology::Footprint& footprint, RoadNetwork& network, Array<ClippedRoute>& clippedRoutes)
		{
			const Vec2 boundary = halfExtent + Vec2{GenerationSettings::get().districtRoads_approachMargin,GenerationSettings::get().districtRoads_approachMargin};
			const auto signedDistance = [&](const Vec3& p)
			{
				const Vec2 local{ p.x - center.x, p.z - center.y };
				const Vec2 planar{ local.dot(axisX), local.dot(axisZ) };
				const double rectangle = Max(Abs(planar.x)-boundary.x, Abs(planar.y)-boundary.y);
				// 外形が矩形より内側にある所では、元の街道を外形の近くまで残す。
				return footprint.empty() ? rectangle : Max(rectangle, -footprint.outlineDistance(planar)-GenerationSettings::get().districtRoads_outlineApproachMargin);
			};
			Array<int> originalEdges;
			for (const auto& edge : network.edges())
			{
				if (edge.id >= 0 && (edge.roadType == RoadType::Arterial || edge.roadType == RoadType::LocalRoad)) { originalEdges << edge.id; }
			}
			HashSet<int> entrances, removedEdges;
			int removed = 0;
			for (const int id : originalEdges)
			{
				const auto original = network.getBezier(id);
				if (!original) { continue; }
				// A regional node may lie exactly on the clipping boundary. Splitting
				// at t=0/1 is intentionally rejected, so retain that existing gateway.
				const auto* source = network.getEdge(id);
				for (const int nodeId : {source->nodeA, source->nodeB})
				{
					if (Abs(signedDistance(network.getNode(nodeId)->position)) <= 0.05)
					{
						entrances.insert(nodeId);
					}
				}
				Array<float> cuts;
				const int steps = Max(8, static_cast<int>(Ceil(original->totalLength / 16.0f)));
				for (int step = 1; step <= steps; ++step)
				{
					float low = (step - 1.0f) / steps, high = step / static_cast<float>(steps);
					const bool inside = signedDistance(original->evaluate(low)) < 0.0;
					if (inside == (signedDistance(original->evaluate(high)) < 0.0)) { continue; }
					for (int iteration = 0; iteration < 20; ++iteration)
					{
						const float mid = (low + high) * 0.5f;
						if ((signedDistance(original->evaluate(mid)) < 0.0) == inside) { low = mid; }
						else { high = mid; }
					}
					cuts << (low + high) * 0.5f;
				}
				Array<int> pieces{ id };
				// Split from the end so earlier parameters remain exact on the prefix.
				int prefix = id;
				float previous = 1.0f;
				for (auto cut = cuts.rbegin(); cut != cuts.rend(); ++cut)
				{
					const auto* edge = network.getEdge(prefix);
					if (!edge) { break; }
					const int start = edge->nodeA;
					const int split = network.splitEdgeAtParameter(prefix, *cut / previous);
					if (split < 0) { continue; }
					entrances.insert(split);
					for (const int child : network.getNode(split)->edgeIds())
					{
						pieces << child;
						if (network.getEdge(child)->nodeA == start) { prefix = child; }
					}
					previous = *cut;
				}
				for (const int piece : pieces)
				{
					const auto curve = network.getBezier(piece);
					if (curve && signedDistance(curve->evaluate(0.5f)) < -0.01)
					{
						removedEdges.insert(piece);
					}
				}
			}
			// Splitting preserves route order. Snapshot only after every boundary split,
			// then defer route fragmentation until the replacement path is known.
			for (const auto& route : network.routes())
			{
				if (route.id<0 || !route.edgeIds.any([&](int id) { return removedEdges.contains(id); })) { continue; }
				ClippedRoute saved; saved.route=route;
				int previousExit=-1;
				for (size_t i=0; i<route.edgeIds.size(); ++i)
				{
					const auto* edge=network.getEdge(route.edgeIds[i]);
					bool reversed=edge && edge->nodeB==previousExit;
					const bool joined=edge && (edge->nodeA==previousExit || edge->nodeB==previousExit);
					if (edge && !joined && i+1<route.edgeIds.size())
					{
						const auto* next=network.getEdge(route.edgeIds[i+1]);
						reversed=next && (next->nodeA==edge->nodeA || next->nodeB==edge->nodeA);
					}
					saved.reversed << reversed; saved.joinsPrevious << joined;
					previousExit=edge ? (reversed ? edge->nodeA : edge->nodeB) : -1;
				}
				clippedRoutes << std::move(saved);
			}
			for (const auto& saved : clippedRoutes) { network.getRoute(saved.route.id)->edgeIds.clear(); }
			network.rebuildEdgeRouteIndex();
			for (const int id : removedEdges) { if (network.getEdge(id)) { network.removeEdge(id); ++removed; } }
			Array<int> result;
			for (const int id : entrances)
			{
				const auto* node = network.getNode(id);
				if (node && !node->attachments.isEmpty()) { result << id; }
			}
			result.sort();
			// Closely spaced parallel regional approaches share one gateway. Giving
			// each a separate city mouth made their curved connectors cross.
			int mergedGateways=0;
			for (size_t first=0;first<result.size();++first)
			{
				RoadNode* kept=network.getNode(result[first]);
				if (!kept) { continue; }
				for (size_t second=first+1;second<result.size();++second)
				{
					const RoadNode* mergedNode=network.getNode(result[second]);
					if (!mergedNode || kept->position.distanceFrom(mergedNode->position)>GenerationSettings::get().districtRoads_nodeMergeRadius
						|| Abs(kept->position.y-mergedNode->position.y)>1) { continue; }
					const auto side=[&](Vec3 position)
					{
						const Vec2 delta{position.x-center.x,position.z-center.y};
						const double x=delta.dot(axisX)/boundary.x,z=delta.dot(axisZ)/boundary.y;
						return Abs(x)>Abs(z) ? (x>0 ? 0 : 1) : (z>0 ? 2 : 3);
					};
					if (side(kept->position)!=side(mergedNode->position)) { continue; }
					const Vec3 shift=kept->position-mergedNode->position;
					const auto attachments=mergedNode->attachments;
					for (const auto& attachment : attachments)
					{
						auto* edge=network.getEdge(attachment.edgeId);
						if (!edge) { continue; }
						if (edge->nodeA==mergedNode->id) { edge->nodeA=kept->id; edge->ctrlA+=shift; }
						if (edge->nodeB==mergedNode->id) { edge->nodeB=kept->id; edge->ctrlB+=shift; }
						if (edge->nodeA==edge->nodeB) { network.removeEdge(edge->id); continue; }
						kept->attachments << attachment;
						edge->length=network.getBezier(edge->id)->totalLength;
					}
					network.removeNode(result[second]);
					network.rebuildNodeConnectivity(kept->id,kept->id);
					++mergedGateways;
				}
			}
			result.remove_if([&](int id) { return !network.getNode(id); });
			DBG_LOG(U"[SettlementPlan] mergedGateways={}"_fmt(mergedGateways));
			DBG_LOG(U"[SettlementPlan] clippedInteriorRoads={} boundaryEntrances={}"_fmt(removed, result.size()));
			return result;
		}

		Optional<std::pair<int, int>> pickMostOppositeNodes(const Array<int>& nodeIds, const Vec2& center, const RoadNetwork& network)
		{
			if (nodeIds.size() < 2) return none;

			std::pair<int, int> best = { -1, -1 };
			double bestDot = 1e300;
			for (size_t i = 0; i < nodeIds.size(); ++i)
			{
				const RoadNode* a = network.getNode(nodeIds[i]);
				if (!a) continue;
				Vec2 va{ static_cast<float>(a->position.x - center.x), static_cast<float>(a->position.z - center.y) };
				va = safeNormalized(va, Vec2{ 1.0f, 0.0f });

				for (size_t j = i + 1; j < nodeIds.size(); ++j)
				{
					const RoadNode* b = network.getNode(nodeIds[j]);
					if (!b) continue;
					Vec2 vb{ static_cast<float>(b->position.x - center.x), static_cast<float>(b->position.z - center.y) };
					vb = safeNormalized(vb, Vec2{ 1.0f, 0.0f });

					const double dot = va.dot(vb);
					if (dot < bestDot)
					{
						bestDot = dot;
						best = { nodeIds[i], nodeIds[j] };
					}
				}
			}

			if (best.first < 0 || best.second < 0) return none;
			return best;
		}

		float castleHalfExtent(const MapGenerator::Settlement& settlement)
		{
			return Max(GenerationSettings::get().districtRoads_castleHalfMin, Min(GenerationSettings::get().districtRoads_castleHalfMax, settlement.radius * GenerationSettings::get().districtRoads_castleExtentRatio));
		}

		bool findNearestArterialDirection(
			const Vec2& center,
			const RoadNetwork& network,
			Vec2& outDir)
		{
			double bestDistSq = 1e300;
			Vec2 bestDir{ 1.0f, 0.0f };

			for (const auto& edge : network.edges())
			{
				if (edge.id < 0 || edge.roadType != RoadType::Arterial) continue;
				const RoadNode* nodeA = network.getNode(edge.nodeA);
				const RoadNode* nodeB = network.getNode(edge.nodeB);
				if (!nodeA || !nodeB) continue;

				const Vec2 mid{
					static_cast<float>((nodeA->position.x + nodeB->position.x) * 0.5),
					static_cast<float>((nodeA->position.z + nodeB->position.z) * 0.5)
				};
				const double dx = mid.x - center.x;
				const double dz = mid.y - center.y;
				const double dSq = dx * dx + dz * dz;
				if (dSq >= bestDistSq) continue;

				Vec2 dir{
					static_cast<float>(nodeB->position.x - nodeA->position.x),
					static_cast<float>(nodeB->position.z - nodeA->position.z)
				};
				if (dir.lengthSq() < 1e-8) continue;
				bestDistSq = dSq;
				bestDir = safeNormalized(dir, Vec2{ 1.0f, 0.0f });
			}

			if (bestDistSq >= 1e299) return false;
			outDir = bestDir;
			return true;
		}

		bool computeArterialAxisTangent(
			const Vec2& center,
			float searchRadius,
			const RoadNetwork& network,
			Vec2& outAxisX)
		{
			double bestDistSq = 1e300;
			Vec2 bestAxis{ 1.0f, 0.0f };
			const double radiusSq = static_cast<double>(searchRadius) * searchRadius;

			for (const auto& edge : network.edges())
			{
				if (edge.id < 0 || edge.roadType != RoadType::Arterial) continue;
				const auto bez = network.getBezier(edge.id);
				if (!bez || bez->totalLength <= 1.0f) continue;

				constexpr int kSamples = 16;
				for (int i = 0; i <= kSamples; ++i)
				{
					const float s = bez->totalLength * (static_cast<float>(i) / kSamples);
					const Vec3 p = bez->positionAt(s);
					const double dx = p.x - center.x;
					const double dz = p.z - center.y;
					const double dSq = dx * dx + dz * dz;
					if (dSq > radiusSq || dSq >= bestDistSq) continue;

					Vec2 tan{ bez->tangentAt(s).x, bez->tangentAt(s).z };
					if (tan.lengthSq() < 1e-8) continue;
					tan.normalize();

					bestDistSq = dSq;
					bestAxis = tan;
				}
			}

			if (bestDistSq >= 1e299) return false;
			outAxisX = bestAxis;
			return true;
		}

		void computeCastleGridAxes(
			const Vec2& center,
			float searchRadius,
			const Array<int>& arterialNodes,
			const RoadNetwork& network,
			Vec2& outAxisX, Vec2& outAxisZ)
		{
			// 城下町グリッドの向きは、近傍幹線の接線を優先し、取れなければノード配置から推定する。
			Vec2 axisX{ 1.0f, 0.0f };

			// 第一候補: 幹線（Arterial）上の中心最寄り点での接線方向
			if (computeArterialAxisTangent(center, searchRadius, network, axisX))
			{
				// keep
			}
			// 第二候補: ノード2点（中心を挟んで最反対）から推定
			else if (const auto axisPair = pickMostOppositeNodes(arterialNodes, center, network))
			{
				const RoadNode* axisNodeA = network.getNode(axisPair->first);
				const RoadNode* axisNodeB = network.getNode(axisPair->second);
				if (axisNodeA && axisNodeB)
				{
					axisX = safeNormalized(
						Vec2{
							static_cast<float>(axisNodeB->position.x - axisNodeA->position.x),
							static_cast<float>(axisNodeB->position.z - axisNodeA->position.z)
						},
							Vec2{ 1.0f, 0.0f });
				}
			}
			// 第三候補: 単独幹線ノードに接続する幹線エッジ方向
			else if (!arterialNodes.isEmpty())
			{
				const int nid = arterialNodes.front();
				const RoadNode* node = network.getNode(nid);
				if (node)
				{
					for (const auto& att : node->attachments)
					{
						const RoadEdge* edge = network.getEdge(att.edgeId);
						if (!edge || edge->roadType != RoadType::Arterial) continue;
						const int otherId = (edge->nodeA == nid) ? edge->nodeB : edge->nodeA;
						const RoadNode* other = network.getNode(otherId);
						if (!other) continue;
						axisX = safeNormalized(
							Vec2{
								static_cast<float>(other->position.x - node->position.x),
								static_cast<float>(other->position.z - node->position.z)
							},
							Vec2{ 1.0f, 0.0f });
						break;
					}
				}
			}
			// 最終候補: 全体で最寄りの幹線エッジ方向
			else
			{
				Vec2 nearestDir;
				if (findNearestArterialDirection(center, network, nearestDir))
				{
					axisX = nearestDir;
				}
			}

			axisX = safeNormalized(axisX, Vec2{ 1.0f, 0.0f });

			Vec2 axisZ{ -axisX.y, axisX.x };
			axisZ = safeNormalized(axisZ, Vec2{ 0.0f, 1.0f });

			outAxisX = axisX;
			outAxisZ = axisZ;
		}



		struct GridAdjEdge
		{
			int   toNodeId = -1;
			int   edgeId   = -1;
			float length   = 0.0f;
		};

		Array<int> findGridPathTurnPenalty(
			const RoadNetwork& network,
			int startNodeId,
			int goalNodeId,
			const HashTable<int, Array<GridAdjEdge>>& graph,
			float turnPenalty, Array<int>* throughNodes = nullptr)
		{
			if (startNodeId < 0 || goalNodeId < 0 || startNodeId == goalNodeId) return {};
			if (!graph.contains(startNodeId) || !graph.contains(goalNodeId)) return {};

			auto encode = [](int prev, int cur) -> int64
			{
				return (static_cast<int64>(prev + 2) << 32) | static_cast<uint32>(cur);
			};
			auto decodePrev = [](int64 k) -> int
			{
				return static_cast<int>((k >> 32) - 2);
			};
			auto decodeCur = [](int64 k) -> int
			{
				return static_cast<int>(static_cast<uint32>(k));
			};

			struct ParentInfo
			{
				int64 parentKey = -1;
				int edgeId = -1;
			};

			using QueueItem = std::pair<double, int64>;
			std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> pq;
			HashTable<int64, double> dist;
			HashTable<int64, ParentInfo> parent;

			const int64 startKey = encode(-1, startNodeId);
			dist[startKey] = 0.0;
			parent[startKey] = ParentInfo{};
			pq.push({ 0.0, startKey });

			int64 bestGoalKey = -1;
			double bestGoalCost = 1e300;

			while (!pq.empty())
			{
				const auto [cost, stateKey] = pq.top();
				pq.pop();
				const auto itDist = dist.find(stateKey);
				if (itDist == dist.end() || cost > itDist->second + 1e-9) continue;
				if (cost >= bestGoalCost) continue;

				const int prevNodeId = decodePrev(stateKey);
				const int curNodeId = decodeCur(stateKey);
				if (curNodeId == goalNodeId)
				{
					bestGoalCost = cost;
					bestGoalKey = stateKey;
					continue;
				}

				const auto itAdj = graph.find(curNodeId);
				if (itAdj == graph.end()) continue;

				const RoadNode* prevNode = (prevNodeId >= 0) ? network.getNode(prevNodeId) : nullptr;
				const RoadNode* curNode = network.getNode(curNodeId);
				if (!curNode) continue;

				for (const auto& adj : itAdj->second)
				{
					const RoadNode* nextNode = network.getNode(adj.toNodeId);
					if (!nextNode) continue;

					double penalty = 0.0;
					if (prevNode)
					{
						Vec2 dirIn{
							static_cast<float>(curNode->position.x - prevNode->position.x),
							static_cast<float>(curNode->position.z - prevNode->position.z)
						};
						Vec2 dirOut{
							static_cast<float>(nextNode->position.x - curNode->position.x),
							static_cast<float>(nextNode->position.z - curNode->position.z)
						};
						dirIn = safeNormalized(dirIn, Vec2{ 1.0f, 0.0f });
						dirOut = safeNormalized(dirOut, Vec2{ 1.0f, 0.0f });
						const double dot = dirIn.dot(dirOut);
						if (throughNodes)
						{
							constexpr double kMinimumTurnCosine = -.25;
							if (dot < kMinimumTurnCosine) { continue; }
							penalty = turnPenalty * (1 - Clamp(dot, -1.0, 1.0));
						}
						else
						{
							if (dot < 0.999) { penalty += turnPenalty; }
							if (dot < -0.5) { penalty += turnPenalty; }
						}
					}

					const double nextCost = cost + adj.length + penalty;
					const int64 nextKey = encode(curNodeId, adj.toNodeId);
					const auto itNext = dist.find(nextKey);
					if (itNext == dist.end() || nextCost < itNext->second)
					{
						dist[nextKey] = nextCost;
						parent[nextKey] = ParentInfo{ stateKey, adj.edgeId };
						pq.push({ nextCost, nextKey });
					}
				}
			}

			if (bestGoalKey < 0) return {};

			Array<int> edgePath;
			for (int64 curKey = bestGoalKey; curKey != startKey; )
			{
				const auto itParent = parent.find(curKey);
				if (itParent == parent.end() || itParent->second.parentKey < 0 || (!throughNodes && itParent->second.edgeId < 0))
				{
					edgePath.clear();
					break;
				}
				if (throughNodes) { *throughNodes << decodeCur(curKey); }
				if (itParent->second.edgeId >= 0) { edgePath << itParent->second.edgeId; }
				curKey = itParent->second.parentKey;
			}
			if (throughNodes) { *throughNodes << startNodeId; throughNodes->reverse(); }
			edgePath.reverse();
			return edgePath;
		}

		/// @brief Replace clipped spans only through the generated arterial corridor.
		void restoreClippedRoutes(RoadNetwork& network, const Array<ClippedRoute>& savedRoutes,
			const Array<int>& eligibleEdges)
		{
			HashTable<int,Array<GridAdjEdge>> graph;
			HashSet<int> eligible;
			for (const int id : eligibleEdges)
			{
				const auto* edge=network.getEdge(id);
				if (!edge || !eligible.insert(id).second) { continue; }
				graph[edge->nodeA] << GridAdjEdge{edge->nodeB,id,edge->length};
				graph[edge->nodeB] << GridAdjEdge{edge->nodeA,id,edge->length};
			}
			for (const auto& saved : savedRoutes)
			{
				Array<Array<int>> fragments; Array<int> current; HashSet<int> used;
				int previousExit=-1; bool removed=false, originalGap=false;
				for (size_t i=0; i<saved.route.edgeIds.size(); ++i)
				{
					if (i>0 && !saved.joinsPrevious[i]) { originalGap=true; }
					const int id=saved.route.edgeIds[i];
					const auto* edge=network.getEdge(id);
					if (!edge) { removed=true; continue; }
					const int entry=saved.reversed[i] ? edge->nodeB : edge->nodeA;
					const int exit=saved.reversed[i] ? edge->nodeA : edge->nodeB;
					Array<int> replacement;
					if (!current.isEmpty() && previousExit!=entry && removed && !originalGap)
					{
						if (const auto match = saved.through.find(i); match != saved.through.end()) { replacement = match->second; }
						else { replacement = findGridPathTurnPenalty(network, previousExit, entry, graph, GenerationSettings::get().districtRoads_turnPenalty); }
						if (replacement.any([&](int member) { return used.contains(member); })) { replacement.clear(); }
					}
					if (!current.isEmpty() && (originalGap || (previousExit!=entry && replacement.isEmpty())))
					{
						fragments << std::move(current); current.clear();
					}
					for (const int member : replacement) { current << member; used.insert(member); }
					if (!used.insert(id).second)
					{
						if (!current.isEmpty()) { fragments << std::move(current); current.clear(); }
						previousExit=-1; removed=false; originalGap=true; continue;
					}
					current << id; previousExit=exit; removed=false; originalGap=false;
				}
				if (!current.isEmpty()) { fragments << std::move(current); }
				if (fragments.isEmpty()) { network.removeRoute(saved.route.id); continue; }
				if (fragments.size() > 1 && isThroughRoute(saved.route))
				{
					// 通り抜けられない場合も道路自体は残す。同じ幹線番号を離れた区間へ複製しない。
					size_t longest = 0;
					double bestLength = 0;
					for (size_t i = 0; i < fragments.size(); ++i)
					{
						double length = 0;
						for (const int id : fragments[i]) { length += network.getEdge(id)->length; }
						if (length > bestLength) { longest = i; bestLength = length; }
					}
					DBG_LOG(U"[RegionalRoute] number={} fragments={} kept={:.0f}m reason=noConnectedStreet"_fmt(
						saved.route.number, fragments.size(), bestLength));
					if (longest != 0) { std::swap(fragments.front(), fragments[longest]); }
					fragments.resize(1);
				}
				if (auto* route=network.getRoute(saved.route.id)) { route->edgeIds=std::move(fragments.front()); }
				for (size_t i=1; i<fragments.size(); ++i)
				{
					const int id=network.addRoute(saved.route.kind,saved.route.name,std::move(fragments[i]),saved.route.number);
					network.getRoute(id)->color=saved.route.color;
				}
			}
			network.rebuildEdgeRouteIndex();
		}

		void pruneCastleGridEdges(uint64 localSeed, const Array<int>& gridEdgeIds, RoadNetwork& network)
		{
			if (gridEdgeIds.isEmpty()) return;

			std::mt19937_64 rng(localSeed ^ 0x5EED1234ULL);
			std::uniform_real_distribution<float> ratioDist(GenerationSettings::get().districtRoads_gridPruneMinimum, GenerationSettings::get().districtRoads_gridPruneMaximum);
			Array<int> candidates = gridEdgeIds;
			std::shuffle(candidates.begin(), candidates.end(), rng);

			const int target = static_cast<int>(candidates.size() * ratioDist(rng));
			int removed = 0;
			for (const int edgeId : candidates)
			{
				if (removed >= target) break;
				const RoadEdge* edge = network.getEdge(edgeId);
				if (!edge) continue;

				const RoadNode* nodeA = network.getNode(edge->nodeA);
				const RoadNode* nodeB = network.getNode(edge->nodeB);
				if (!nodeA || !nodeB) continue;

				if (static_cast<int>(nodeA->attachments.size()) <= 2) continue;
				if (static_cast<int>(nodeB->attachments.size()) <= 2) continue;

				network.removeEdge(edgeId);
				++removed;
			}
		}

		int findNearestKaidoEdgeToCenter(const KaidoSegment& kaido, const Vec2& center, const RoadNetwork& network)
		{
			int bestEdge = -1;
			double bestDistSq = 1e300;

			for (const int edgeId : kaido.edgeIds)
			{
				const auto bez = network.getBezier(edgeId);
				if (!bez) continue;

				const Vec3 p = bez->positionAt(0.5f * bez->totalLength);
				const double dx = p.x - center.x;
				const double dz = p.z - center.y;
				const double dSq = dx * dx + dz * dz;
				if (dSq < bestDistSq)
				{
					bestDistSq = dSq;
					bestEdge = edgeId;
				}
			}
			return bestEdge;
		}

		/// @brief 街道の始端→終端を結ぶ全体方向を返す（クランク後も変化しない）
		Vec2 computeKaidoAxisOverall(const KaidoSegment& kaido, const RoadNetwork& network)
		{
			if (kaido.nodeIds.size() >= 2)
			{
				const RoadNode* first = network.getNode(kaido.nodeIds.front());
				const RoadNode* last  = network.getNode(kaido.nodeIds.back());
				if (first && last)
				{
					Vec2 d{ static_cast<float>(last->position.x - first->position.x),
					        static_cast<float>(last->position.z - first->position.z) };
					if (d.lengthSq() > 1e-6) return safeNormalized(d, Vec2{ 1.0f, 0.0f });
				}
			}
			return safeNormalized(kaido.dirAtCenter, Vec2{ 1.0f, 0.0f });
		}

		void applyCastleKaidoCrank(
			uint64 seed,
			int settlementIndex,
			const MapGenerator::Settlement& settlement,
			const KaidoSegment& kaido,
			const World& world,
			RoadNetwork& network)
		{
			if (!kaido.passesThrough || kaido.edgeIds.isEmpty()) return;

			const int targetEdgeId = findNearestKaidoEdgeToCenter(kaido, settlement.center, network);
			if (targetEdgeId < 0) return;

			const RoadEdge* targetEdge = network.getEdge(targetEdgeId);
			if (!targetEdge) return;
			const RoadNode* nodeA = network.getNode(targetEdge->nodeA);
			const RoadNode* nodeB = network.getNode(targetEdge->nodeB);
			const auto bez = network.getBezier(targetEdgeId);
			if (!nodeA || !nodeB || !bez || bez->totalLength < GenerationSettings::get().districtRoads_crankMinimumLength) return;

			Vec2 dirAB{
				static_cast<float>(nodeB->position.x - nodeA->position.x),
				static_cast<float>(nodeB->position.z - nodeA->position.z)
			};
			dirAB = safeNormalized(dirAB, Vec2{ 1.0, 0.0 });

			const int nodeN1 = network.splitEdgeAt(targetEdgeId, bez->totalLength * GenerationSettings::get().districtRoads_crankFirstSplit);
			if (nodeN1 < 0) return;

			const RoadNode* n1 = network.getNode(nodeN1);
			if (!n1) return;

			int forwardEdgeId = -1;
			double bestDot = -2.0;
			for (const auto& att : n1->attachments)
			{
				const RoadEdge* e = network.getEdge(att.edgeId);
				if (!e || !isKaidoEdge(network, e->id)) continue;
				const int otherId = (e->nodeA == nodeN1) ? e->nodeB : e->nodeA;
				const RoadNode* other = network.getNode(otherId);
				if (!other) continue;

				Vec2 d{
					static_cast<float>(other->position.x - n1->position.x),
					static_cast<float>(other->position.z - n1->position.z)
				};
				d = safeNormalized(d, dirAB);
				const double dot = d.dot(dirAB);
				if (dot > bestDot)
				{
					bestDot = dot;
					forwardEdgeId = att.edgeId;
				}
			}
			if (forwardEdgeId < 0) return;

			const auto bez2 = network.getBezier(forwardEdgeId);
			if (!bez2 || bez2->totalLength < GenerationSettings::get().districtRoads_crankSecondMinimumLength) return;

			const int nodeN2 = network.splitEdgeAt(forwardEdgeId, bez2->totalLength * GenerationSettings::get().districtRoads_crankSecondSplit);
			if (nodeN2 < 0) return;

			const Vec2 kaidoDir = computeKaidoAxisOverall(kaido, network);
			Vec2 normal{ -kaidoDir.y, kaidoDir.x };
			normal = safeNormalized(normal, Vec2{ 0.0, 1.0 });

			std::mt19937_64 rng(seed ^ (0xC1A0D0ULL + static_cast<uint64>(settlementIndex) * 7919ULL));
			std::uniform_real_distribution<float> offDist(GenerationSettings::get().districtRoads_crankOffsetMinimum, GenerationSettings::get().districtRoads_crankOffsetMaximum);
			const float offset = offDist(rng);

			auto moveNode = [&](int nodeId, float sign)
			{
				RoadNode* node = network.getNode(nodeId);
				if (!node) return;

				const float nx = static_cast<float>(node->position.x)
				               + static_cast<float>(normal.x) * offset * sign;
				const float nz = static_cast<float>(node->position.z)
				               + static_cast<float>(normal.y) * offset * sign;
				const float ny = world.sampleHeight(nx, nz);
				if (ny < GenerationSettings::get().districtRoads_minimumDryHeight) return;

				node->position.x = nx;
				node->position.z = nz;
				node->position.y = ny;
			};

			moveNode(nodeN1, +1.0f);
			moveNode(nodeN2, -1.0f);

			HashSet<int> affected;
			if (const RoadNode* node = network.getNode(nodeN1))
			{
				for (const auto& att : node->attachments) affected.insert(att.edgeId);
			}
			if (const RoadNode* node = network.getNode(nodeN2))
			{
				for (const auto& att : node->attachments) affected.insert(att.edgeId);
			}

			for (const int edgeId : affected)
			{
				rebuildStraightGeometry(edgeId, world, network);
			}
		}

		/// @brief ノードがワールド XZ 平面で集落中心の searchRadius 以内か
		bool nodeInRange(const RoadNetwork& network, int nodeId,
		                 const Vec2& center, float searchRadius)
		{
			const RoadNode* n = network.getNode(nodeId);
			if (!n) return false;
			const double dx = n->position.x - center.x;
			const double dz = n->position.z - center.y;
			return dx * dx + dz * dz <= double(searchRadius) * double(searchRadius);
		}

		/// @brief prevNode → startEdge 経由で歩き続け、直進的に街道を辿ったエッジ列を返す
		void walkKaido(const RoadNetwork& network, int startNode, int startEdge,
		               const Vec2& center, float searchRadius,
		               Array<int>& outEdges, Array<int>& outNodes)
		{
			int prevNode = startNode;
			int currentEdge = startEdge;

			while (true)
			{
				const RoadEdge* e = network.getEdge(currentEdge);
				if (!e) break;
				const int nextNode = (e->nodeA == prevNode) ? e->nodeB : e->nodeA;

				outEdges << currentEdge;
				outNodes << nextNode;

				if (!nodeInRange(network, nextNode, center, searchRadius)) break;

				const RoadNode* nn = network.getNode(nextNode);
				const RoadNode* pn = network.getNode(prevNode);
				if (!nn || !pn) break;

				Vec2 curDir{ nn->position.x - pn->position.x,
				             nn->position.z - pn->position.z };
				if (curDir.lengthSq() < 1e-6) break;
				curDir.normalize();

				int bestNext = -1;
				double bestAlign = GenerationSettings::get().districtRoads_minimumKaidoAlignment;
				for (const auto& att : nn->attachments)
				{
					if (att.edgeId == currentEdge) continue;
					if (!isKaidoEdge(network, att.edgeId)) continue;
					const RoadEdge* ne = network.getEdge(att.edgeId);
					if (!ne) continue;
					const int other = (ne->nodeA == nextNode) ? ne->nodeB : ne->nodeA;
					const RoadNode* on = network.getNode(other);
					if (!on) continue;

					Vec2 d{ on->position.x - nn->position.x,
					        on->position.z - nn->position.z };
					if (d.lengthSq() < 1e-6) continue;
					d.normalize();
					const double align = curDir.dot(d);
					if (align > bestAlign)
					{
						bestAlign = align;
						bestNext = att.edgeId;
					}
				}

				if (bestNext < 0) break;
				prevNode = nextNode;
				currentEdge = bestNext;
			}
		}

		Vec2 computeKaidoAxisFromCenter(
			const KaidoSegment& kaido,
			const Vec2& center,
			const RoadNetwork& network)
		{
			Vec2 bestDir = safeNormalized(kaido.dirAtCenter, Vec2{ 1.0, 0.0 });
			double bestDistSq = 1e300;

			for (const int edgeId : kaido.edgeIds)
			{
				const auto bez = network.getBezier(edgeId);
				if (!bez || bez->totalLength <= 1.0f) continue;

				constexpr int kSamples = 12;
				for (int i = 0; i <= kSamples; ++i)
				{
					const float s = bez->totalLength * (static_cast<float>(i) / kSamples);
					const Vec3 p = bez->positionAt(s);
					Vec2 tan{ bez->tangentAt(s).x, bez->tangentAt(s).z };
					if (tan.lengthSq() < 1e-8) continue;
					tan.normalize();

					const double dx = p.x - center.x;
					const double dz = p.z - center.y;
					const double dSq = dx * dx + dz * dz;
					if (dSq < bestDistSq)
					{
						bestDistSq = dSq;
						bestDir = tan;
					}
				}
			}

			return safeNormalized(bestDir, Vec2{ 1.0, 0.0 });
		}

		struct CastleTownFrame
		{
			Vec2  center;
			Vec2  axisX;
			Vec2  axisZ;
			Vec2 halfExtent{0,0};
			float margin     = 0.0f;
		};

		Array<CastleTownFrame> buildCastleTownFrames(
			const Array<MapGenerator::Settlement>& settlements,
			[[maybe_unused]] const RoadNetwork& network)
		{
			Array<CastleTownFrame> frames;
			frames.reserve(settlements.size());

			for (const auto& settlement : settlements)
			{
				if (!settlement.plan.ready || settlement.plan.frontageRoads) { continue; }

				const Vec2 halfExtent = settlement.plan.halfExtent;
				const Vec2 axisX = safeNormalized(settlement.gridAxisX, Vec2{ 1.0f, 0.0f });
				const Vec2 axisZ = safeNormalized(settlement.gridAxisZ, Vec2{ 0.0f, 1.0f });
				frames << CastleTownFrame{
					settlement.center,
					axisX,
					axisZ,
					halfExtent,
					80.0f
				};
			}

			return frames;
		}

		Vec2 toFrameLocal(const Vec2& p, const CastleTownFrame& frame)
		{
			const Vec2 d = p - frame.center;
			return Vec2{ d.dot(frame.axisX), d.dot(frame.axisZ) };
		}


	} // namespace

	KaidoSegment extractKaido(
		const MapGenerator::Settlement& settlement,
		const RoadNetwork& network,
		float searchRadius)
	{
		KaidoSegment out;

		const Vec3 cp{ settlement.center.x, 0.0, settlement.center.y };
		const auto nearOpt = network.findNodeNear(cp, searchRadius);
		if (!nearOpt) return out;

		const int centerId = *nearOpt;
		out.centerNodeId = centerId;

		const RoadNode* centerNode = network.getNode(centerId);
		if (!centerNode) return out;

		Array<int> kaidoAtts;
		for (const auto& att : centerNode->attachments)
		{
			if (isKaidoEdge(network, att.edgeId)) kaidoAtts << att.edgeId;
		}
		if (kaidoAtts.isEmpty()) return out;

		int edgeA = kaidoAtts[0];
		int edgeB = -1;
		if (kaidoAtts.size() >= 2)
		{
			auto dirFromCenter = [&](int edgeId) -> Vec2
			{
				const RoadEdge* e = network.getEdge(edgeId);
				if (!e) return Vec2{ 0, 0 };
				const int other = (e->nodeA == centerId) ? e->nodeB : e->nodeA;
				const RoadNode* on = network.getNode(other);
				if (!on) return Vec2{ 0, 0 };
				Vec2 d{ on->position.x - centerNode->position.x,
				        on->position.z - centerNode->position.z };
				if (d.lengthSq() > 1e-6) d.normalize();
				return d;
			};

			// 枝道の方が偶然直線に近くても、同じ通過国道の二方向を町割の基準にする。
			const auto throughPair = [&](int a, int b)
			{
				const auto& routes = network.getEdge(b)->routeIds;
				return network.getEdge(a)->routeIds.any([&](int id)
				{
					const auto* route = network.getRoute(id);
					return route && isThroughRoute(*route) && routes.contains(id);
				});
			};
			bool through = false;
			double bestOpp = 1.0;
			for (size_t i = 0; i < kaidoAtts.size(); ++i)
			{
				for (size_t j = i + 1; j < kaidoAtts.size(); ++j)
				{
					const double opp = dirFromCenter(kaidoAtts[i]).dot(dirFromCenter(kaidoAtts[j]));
					const bool pair = throughPair(kaidoAtts[i], kaidoAtts[j]);
					if ((pair && !through) || (pair == through && opp < bestOpp))
					{
						through = pair;
						bestOpp = opp;
						edgeA = kaidoAtts[i];
						edgeB = kaidoAtts[j];
					}
				}
			}
		}

		Array<int> aEdges, aNodes;
		walkKaido(network, centerId, edgeA, settlement.center, searchRadius, aEdges, aNodes);

		Array<int> bEdges, bNodes;
		if (edgeB >= 0)
		{
			walkKaido(network, centerId, edgeB, settlement.center, searchRadius, bEdges, bNodes);
		}

		out.edgeIds.reserve(aEdges.size() + bEdges.size());
		out.nodeIds.reserve(aEdges.size() + bEdges.size() + 1);

		for (int i = static_cast<int>(aEdges.size()) - 1; i >= 0; --i) out.edgeIds << aEdges[i];
		for (int i = static_cast<int>(aNodes.size()) - 1; i >= 0; --i) out.nodeIds << aNodes[i];
		out.nodeIds << centerId;
		for (size_t i = 0; i < bEdges.size(); ++i) out.edgeIds << bEdges[i];
		for (size_t i = 0; i < bNodes.size(); ++i) out.nodeIds << bNodes[i];

		int centerIdx = -1;
		for (int i = 0; i < static_cast<int>(out.nodeIds.size()); ++i)
		{
			if (out.nodeIds[i] == centerId) { centerIdx = i; break; }
		}
		const int lastIdx = static_cast<int>(out.nodeIds.size()) - 1;
		if (centerIdx >= 0 && lastIdx >= 1)
		{
			const int idxA = Max(0, centerIdx - 1);
			const int idxB = Min(lastIdx, centerIdx + 1);
			const RoadNode* a = network.getNode(out.nodeIds[idxA]);
			const RoadNode* b = network.getNode(out.nodeIds[idxB]);
			if (a && b)
			{
				Vec2 d{ b->position.x - a->position.x,
				        b->position.z - a->position.z };
				if (d.lengthSq() > 1e-6)
				{
					d.normalize();
					out.dirAtCenter = d;
				}
			}
		}

		out.passesThrough = (out.edgeIds.size() >= 1);
		return out;
	}

	namespace
	{
		bool segmentFitsTerrain(const World& world, Vec3 a, Vec3 b,double minimumHeight=GenerationSettings::get().districtRoads_minimumTerrainHeight)
		{
			const double distance=Vec2{a.x,a.z}.distanceFrom(Vec2{b.x,b.z});
			const int samples=Max(2,static_cast<int>(Ceil(distance/GenerationSettings::get().districtRoads_terrainSampleStep)));
			double previous=world.sampleHeight(static_cast<float>(a.x),static_cast<float>(a.z));
			if (previous<world.waterPlanningHeight(a.x,a.z)+minimumHeight) { return false; }
			for (int sample=1;sample<=samples;++sample)
			{
				const Vec3 p=a+(b-a)*(static_cast<double>(sample)/samples);
				const double height=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z));
				if (height<world.waterPlanningHeight(p.x,p.z)+minimumHeight || Abs(height-previous)>distance/samples*GenerationSettings::get().districtRoads_maxSlope) { return false; }
				previous=height;
			}
			return true;
		}

		/// @brief 切り取った通過国道の両側から、同じ幹線へ入る交差点とその間の経路を同時に選ぶ。
		/// @details 外周の各点への取付費を仮の辺として加える。最寄りの入口を別々に決めてから
		///   格子を結ぶと、大通りから一街区だけ外れた入口で直角に二度曲がることになる。
		Array<int> connectThroughStreet(const World& world, RoadNetwork& network,
			const MapGenerator::Settlement& town, const HashTable<int, Array<GridAdjEdge>>& grid,
			const HashSet<int>& reserved, const HashSet<int>& used,
			int start, int end, int before, int after)
		{
			constexpr double kReach = 500, kMinimumArm = 20, kCollectorCost = 1.5, kLocalCost = 6;
			constexpr double kTurnCost = 360, kMaxDetour = 1.65, kMinLaneWidth = 2.4;
			const auto& settings = GenerationSettings::get();
			const auto position = [&](int id) { return network.getNode(id)->position; };
			const Vec2 span = (position(end) - position(start)).xz();
			if (span.length() < settings.districtRoads_minimumBlockWidth) { return {}; }
			const Vec2 axis = span.normalized();
			HashTable<int, Array<GridAdjEdge>> graph;
			for (const auto& [node, arms] : grid)
			{
				for (auto arm : arms)
				{
					const auto* edge = network.getEdge(arm.edgeId);
					if (!edge || used.contains(edge->id) || edge->farmAccess || edge->leveeRoad || !edge->hasRoadLanes()
						|| edge->lanes.size() < 2 || edge->lanes.front().dir == edge->lanes.back().dir
						|| edge->lanes.front().nominalWidth < kMinLaneWidth || UrbanMosaic::inherited(network, *edge)) { continue; }
					const Vec2 step = (position(arm.toNodeId) - position(node)).xz();
					const double progress = axis.dot(step);
					if (progress < -step.length() * .5) { continue; }
					// 用地を広げる必要のある街路は高く見積もり、既存の大通り・集散道路を優先する。
					const bool local = edge->roadType != RoadType::Arterial;
					if (local)
					{
						if (edge->roadType != RoadType::LocalRoad || edge->useElevation || edge->tunnel || !edge->routeIds.isEmpty()) { continue; }
						const auto curve = network.getBezier(edge->id);
						if (!curve || !RoadAlignment::respectsLimits(*curve, RoadType::Arterial)) { continue; }
					}
					const double factor = local ? kLocalCost : edge->lanes.size() >= 4 ? 1 : kCollectorCost;
					arm.length = static_cast<float>(arm.length * factor + Max(0.0, -progress) * kLocalCost);
					graph[node] << arm;
				}
			}

			const auto approaches = [&](int source, int incoming, bool entering)
			{
				const Vec3 from = position(source);
				const auto* edge = network.getEdge(incoming);
				const Vec2 forward = safeNormalized((from - (edge->nodeA == source ? edge->ctrlA : edge->ctrlB)).xz());
				// 枝の整理で幹線の端が内側へ移ったときも、外から直接届く交差点を使う。
				for (const auto& [id, arms] : grid)
				{
					const auto* node = network.getNode(id);
					if (!node || reserved.contains(id) || arms.size() >= 4) { continue; }
					const Vec3 to = node->position;
					const Vec2 step = (to - from).xz();
					const double length = step.length();
					if (length < kMinimumArm || length > kReach || (entering ? axis : -axis).dot(step) <= 0) { continue; }
					const double alignment = forward.dot(step / length);
					if (alignment < 0 || !availableArm(network, id, -step / length)
						|| !segmentFitsTerrain(world, from, to)) { continue; }
					const CubicBezier curve{ from, from + (to - from) / 3, to - (to - from) / 3, to };
					const double cost = RoadAlignment::constructionCost(world, { curve }, RoadType::Arterial);
					if (!std::isfinite(cost) || RoadAlignment::maximumClearance(world, { curve }) > settings.roads_maximumGeneratedViaductHeight) { continue; }
					// 取付道がほかの街区や城址を横断する候補は除く。
					const Line approach{ from.xz(), to.xz() };
					if (town.plan.civic)
					{
						const auto local = [&](Vec3 p)
						{
							const Vec2 delta = p.xz() - town.center;
							return Vec2{ delta.dot(town.gridAxisX), delta.dot(town.gridAxisZ) };
						};
						if (Line{ local(from), local(to) }.intersects(town.plan.civic->stretched(kMinimumArm))) { continue; }
					}
					bool blocked = false;
					for (const auto& [other, adjacent] : grid)
					{
						if (other == id) { continue; }
						for (const auto& arm : adjacent)
						{
							if (arm.toNodeId == id || arm.toNodeId < other) { continue; }
							if (approach.intersects(Line{ position(other).xz(), position(arm.toNodeId).xz() }))
							{
								blocked = true;
								break;
							}
						}
						if (blocked) { break; }
					}
					if (blocked) { continue; }
					const double accessCost = cost * kCollectorCost + kTurnCost * (1 - alignment);
					graph[entering ? source : id] << GridAdjEdge{ entering ? id : source, -1, static_cast<float>(accessCost) };
				}
			};
			approaches(start, before, true);
			approaches(end, after, false);
			graph.try_emplace(end);
			Array<int> nodes;
			auto edges = findGridPathTurnPenalty(network, start, end, graph, static_cast<float>(kTurnCost), &nodes);
			// 節点列だけに、未建設の取付道2本分の始点・終点も含まれる。
			if (edges.isEmpty() || nodes.size() != edges.size() + 3) { return {}; }
			HashSet<int> visited;
			double length = 0;
			for (size_t i = 0; i < nodes.size(); ++i)
			{
				if (!visited.insert(nodes[i]).second) { return {}; }
				if (i > 0) { length += position(nodes[i - 1]).distanceFrom(position(nodes[i])); }
			}
			if (length > span.length() * kMaxDetour) { return {}; }

			const bool wide = town.plan.scale == 0 && Max(town.plan.halfExtent.x, town.plan.halfExtent.y) > settings.districtRoads_mainArterialTownSize;
			const auto profile = GeneratedStreet::describe(wide ? GeneratedStreet::Role::MainArterial : GeneratedStreet::Role::Collector);
			const auto attach = [&](int a, int b)
			{
				const Vec3 p = position(a), q = position(b);
				return network.addEdge(a, b, p + (q - p) / 3, q - (q - p) / 3, RoadType::Arterial, profile.lanes);
			};
			const auto first = attach(start, nodes[1]);
			if (!first) { return {}; }
			const auto last = attach(nodes[nodes.size() - 2], end);
			if (!last) { network.removeEdge(*first); return {}; }
			edges.insert(edges.begin(), *first);
			edges << *last;
			for (const int id : edges)
			{
				auto& edge = *network.getEdge(id);
				if (id == *first || id == *last || edge.roadType != RoadType::Arterial
					|| (!edge.tunnel && !edge.useElevation && edge.lanes.size() < static_cast<size_t>(profile.lanes)))
				{
					GeneratedStreet::apply(edge, profile);
				}
			}
			return edges;
		}

		/// @brief 駅と拠点を、確定した町割の街区の中央へ合わせる。
		void alignTownCenters(UrbanMorphology::Plan& plan)
		{
			if (plan.station)
			{
				const auto x=UrbanMorphology::streetCoordinates(plan,false),z=UrbanMorphology::streetCoordinates(plan,true);
				const auto center=[](const Array<float>& coordinates,double value)
				{
					for (size_t i=1;i<coordinates.size();++i) { if (value<=coordinates[i]) { return (coordinates[i-1]+coordinates[i])*.5; } }
					return value;
				};
				plan.station=Vec2{center(x,plan.station->x),center(z,plan.station->y)};
			}
			UrbanStructure::alignCenters(plan);
		}

		/// @brief 平地に沿った外形を求め、川と急斜面を避けて街を広げる。中心街を造成できないときだけ、向きを変えるか街を小さくする。
		bool shapeTownToTerrain(MapGenerator::Settlement& settlement, const World& world, const RoadNetwork& roads, bool mayRotate)
		{
			const auto& settings=GenerationSettings::get();
			auto& plan=settlement.plan;
			UrbanMorphology::rescale(plan,settings.districtRoads_outlineExpansion);
			// 格子街路で街道を切り直す前に、実際の進入方向と曲がりを外形に反映する。
			Array<Line> approaches;
			if (plan.structure != UrbanStructure::Type::None)
			{
				const double reach = plan.halfExtent.length() + 200;
				for (const auto& edge : roads.edges())
				{
					if (edge.id < 0 || edge.roadType != RoadType::Arterial || edge.tunnel || edge.useElevation) { continue; }
					if (!roads.getControlBounds(edge).stretched(reach).contains(settlement.center)) { continue; }
					const auto curve = roads.getBezier(edge.id);
					if (!curve) { continue; }
					const int pieces = Max(1, static_cast<int>(Ceil(curve->totalLength / 100)));
					Vec2 a = curve->p0.xz() - settlement.center;
					for (int i = 1; i <= pieces; ++i)
					{
						const Vec2 b = curve->positionAt(curve->totalLength * i / pieces).xz() - settlement.center;
						if (Min(a.lengthSq(), b.lengthSq()) <= Square(reach)) { approaches << Line{ a, b }; }
						a = b;
					}
				}
			}
			const Vec2 baseAxis=settlement.gridAxisX;
			for (int attempt=0;attempt<12;++attempt)
			{
				alignTownCenters(plan);
				Optional<TownOutline::Result> best; Vec2 bestAxis=baseAxis;
				for (const double degrees : {0.0,20.0,-20.0,45.0,-45.0,70.0,-70.0,90.0})
				{
					// 街道に沿う向きで十分に広がるなら、ほかの向きは試さない。
					if (degrees!=0 && (!mayRotate || (best && best->coreFits && best->builtShare>=settings.districtRoads_outlineRotationShare))) { break; }
					const Vec2 axisX=baseAxis.rotated(Math::ToRadians(degrees)),axisZ{-axisX.y,axisX.x};
					const auto global=[&](Vec2 local) { return settlement.center+axisX*local.x+axisZ*local.y; };
					TownOutline::Terrain terrain;
					for (const auto& road : approaches)
					{
						terrain.approaches << Line{ road.begin.dot(axisX), road.begin.dot(axisZ), road.end.dot(axisX), road.end.dot(axisZ) };
					}
					terrain.height=[&](Vec2 local) { const Vec2 p=global(local); return static_cast<double>(world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y))); };
					terrain.water=[&](Vec2 local) { const Vec2 p=global(local); return static_cast<double>(world.waterPlanningHeight(p.x,p.y)); };
					terrain.inWorld=[&](Vec2 local) { const Vec2 p=global(local); return RectF{0,0,WORLD_SIZE,WORLD_SIZE}.stretched(-60).contains(p); };
					auto result=TownOutline::build(plan,terrain);
					// 元の街道の向きを優先し、はっきり広く使える向きがあるときだけ回す。
					const auto value=[](const TownOutline::Result& candidate) { return (candidate.coreFits ? 1.0 : 0.0)+candidate.builtShare; };
					if (!best || value(result)>value(*best)+.08) { best=std::move(result); bestAxis=axisX; }
				}
				if (best->coreFits && best->builtShare>=settings.districtRoads_outlineMinimumShare)
				{
					settlement.gridAxisX=bestAxis; settlement.gridAxisZ={-bestAxis.y,bestAxis.x};
					plan.footprint=std::move(best->footprint); plan.riverBridges=std::move(best->bridges);
					IndustrialLayout::place(plan,plan.origin==UrbanMorphology::Origin::Port || plan.structure==UrbanStructure::Type::CoastalHubs);
					TownOutline::leaveFarmland(plan);
					DBG_LOG(U"[TownOutline] center=({:.0f},{:.0f}) extent=({:.0f},{:.0f}) attempts={} turned={} usable={:.2f} built={:.2f} bridges={} estates={}"_fmt(
						settlement.center.x,settlement.center.y,plan.halfExtent.x,plan.halfExtent.y,attempt+1,bestAxis!=baseAxis,best->builtShare,plan.footprint.builtShare(),plan.riverBridges.size(),plan.industrialEstates.size()));
					return true;
				}
				if (Min(plan.halfExtent.x,plan.halfExtent.y)*settings.districtRoads_townShrinkRatio<settings.districtRoads_minimumTownHalfExtent) { return false; }
				UrbanMorphology::rescale(plan,settings.districtRoads_townShrinkRatio);
			}
			return false;
		}

		/// @brief 学校の予定地を街路に沿う連続した街区に収め、敷地の外まで生活道路が消えるのを防ぐ。
		Optional<RectF> schoolBlock(const RectF& site, const Array<float>& x, const Array<float>& z,
			const MapGenerator::Settlement& town, const World& world)
		{
			const auto& settings = GenerationSettings::get();
			const double inset = Max(.5, settings.landmarks_setback);
			const double half = settings.landmarks_footprint_School * .5;
			const double minimum = 2 * (half + settings.urbanFabric_newTownGreenHalfWidth + inset);
			// 校地を囲む道路の中心線は予定地に含めない。緑道に接する側にも校舎の奥行きを確保する。
			// 生活道路だけを挟む最小の連続街区を列挙する。幹線、緑道、駅前通りを校地の中に取り込まない。
			const auto spans = [&](const Array<float>& streets, Optional<double> station)
			{
				Array<std::pair<double, double>> ranges;
				for (size_t i = 0; i + 1 < streets.size(); ++i)
				{
					for (size_t j = i + 1; j < streets.size(); ++j)
					{
						if (streets[j] - streets[i] >= minimum)
						{
							ranges.emplace_back(streets[i] + inset, streets[j] - inset);
							break;
						}
						const bool stationStreet = station && streets[j - 1] < *station && *station <= streets[j];
						if (j % 4 == (streets.size() / 2) % 4 || NewTownLayout::greenCorridor(j, streets.size()) || stationStreet) { break; }
					}
				}
				return ranges;
			};
			const auto& plan = town.plan;
			const auto columns = spans(x, plan.station ? Optional<double>{plan.station->x} : none);
			const auto rows = spans(z, plan.station ? Optional<double>{plan.station->y} : none);
			Optional<RectF> best;
			double bestScore = Math::Inf;
			for (const auto& [left, right] : columns) for (const auto& [top, bottom] : rows)
			{
				const RectF block{left, top, right - left, bottom - top};
				const Vec2 center = block.center();
				const double distance = site.center().distanceFrom(center);
				if (distance >= bestScore || !UrbanMorphology::inCore(plan, center, -half)
					|| (plan.station && block.stretched(half).contains(*plan.station))) { continue; }
				// 一辺に校門を置ける形で敷地の高低差を調べる。端での数mのずれで上限に掛かる街区より平坦な街区を優先する。
				const double radius = half + .5;
				const double offset = half + settings.urbanFabric_newTownGreenHalfWidth;
				for (const double cx : {left + offset, center.x, right - offset})
				{
					for (const double cz : {top + offset, center.y, bottom - offset})
					{
						if (Max(Abs(cx) / plan.halfExtent.x, Abs(cz) / plan.halfExtent.y) < .32) { continue; }
						double low = Math::Inf, high = -Math::Inf;
						for (const double dx : {-radius, 0., radius}) for (const double dz : {-radius, 0., radius})
						{
							const Vec2 p = town.center + town.gridAxisX * (cx + dx) + town.gridAxisZ * (cz + dz);
							const double h = world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.y));
							low = Min(low, h);
							high = Max(high, h);
						}
						if (high - low > settings.landmarks_maximumRelief) { continue; }
						const double score = distance + minimum * Square((high - low) / settings.landmarks_maximumRelief);
						if (score < bestScore) { best = block; bestScore = score; }
					}
				}
			}
			return best;
		}

		/// @brief 計画住宅地は外形を設計で決めるため、全体が造成できる大きさまで縮める。
		bool fitPlannedTownToTerrain(MapGenerator::Settlement& settlement, const World& world)
		{
			for (int attempt=0;attempt<12;++attempt)
			{
				const auto x=UrbanMorphology::streetCoordinates(settlement.plan,false);
				const auto z=UrbanMorphology::streetCoordinates(settlement.plan,true);
				const auto civic = settlement.plan.civic;
				if (civic) { settlement.plan.civic = schoolBlock(*civic, x, z, settlement, world); }
				const auto position=[&](float localX,float localZ)
				{
					const Vec2 p=settlement.center+settlement.gridAxisX*localX+settlement.gridAxisZ*localZ;
					return Vec3{p.x,world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y)),p.y};
				};
				bool fits=true;
				for (size_t row=0;row<z.size() && fits;++row)
				{
					for (size_t col=0;col<x.size() && fits;++col)
					{
						if (col+1<x.size() && UrbanMorphology::allowStreet(settlement.plan,{x[col],z[row]},{x[col+1],z[row]}))
						{
							fits=segmentFitsTerrain(world,position(x[col],z[row]),position(x[col+1],z[row]),GenerationSettings::get().districtRoads_townFreeboard);
						}
						if (fits && row+1<z.size() && UrbanMorphology::allowStreet(settlement.plan,{x[col],z[row]},{x[col],z[row+1]}))
						{
							fits=segmentFitsTerrain(world,position(x[col],z[row]),position(x[col],z[row+1]),GenerationSettings::get().districtRoads_townFreeboard);
						}
					}
				}
				// Street surfaces alone do not establish buildable plots: sample the full block interiors.
				for (double localZ=-settlement.plan.halfExtent.y+GenerationSettings::get().districtRoads_buildableSampleInset;localZ<settlement.plan.halfExtent.y && fits;localZ+=GenerationSettings::get().districtRoads_buildableSampleStep)
				{
					for (double localX=-settlement.plan.halfExtent.x+GenerationSettings::get().districtRoads_buildableSampleInset;localX<settlement.plan.halfExtent.x && fits;localX+=GenerationSettings::get().districtRoads_buildableSampleStep)
					{
						const Vec3 point=position(static_cast<float>(localX),static_cast<float>(localZ));
						fits=point.y>=world.waterPlanningHeight(point.x,point.z)+GenerationSettings::get().districtRoads_townFreeboard;
					}
				}
				if (fits)
				{
					alignTownCenters(settlement.plan);
					return true;
				}
				settlement.plan.civic = civic;
				if (Min(settlement.plan.halfExtent.x,settlement.plan.halfExtent.y)*GenerationSettings::get().districtRoads_townShrinkRatio<GenerationSettings::get().districtRoads_minimumTownHalfExtent) { return false; }
				UrbanMorphology::rescale(settlement.plan,GenerationSettings::get().districtRoads_townShrinkRatio);
			}
			return false;
		}

		/// @brief 幹線と集散道路をつないだまま、生活道路の交差点を間引いて学校・公園・工場が入る街区を残す。
		Grid<bool> reserveLargeBlocks(UrbanMorphology::Plan& plan, const Array<float>& x, const Array<float>& z)
		{
			const int cols = static_cast<int>(x.size()), rows = static_cast<int>(z.size());
			Grid<bool> merged(cols, rows, false);
			if (plan.structure == UrbanStructure::Type::None || plan.footprint.empty()) { return merged; }

			struct Site { Point cell; Vec2 center; uint64 priority; };
			Array<Site> candidates;
			for (int row = 1; row + 1 < rows; ++row) for (int col = 1; col + 1 < cols; ++col)
			{
				const Vec2 center{x[col], z[row]};
				if (!UrbanMorphology::inCore(plan, center, -100) || UrbanStructure::intensity(plan, center) > .58
					|| UrbanMorphology::isReservedGreen(plan, center) || (plan.civic && plan.civic->stretched(70).contains(center))) { continue; }
				bool local = true;
				for (const Point offset : {Point{1,0}, Point{-1,0}, Point{0,1}, Point{0,-1}})
				{
					if (UrbanStructure::streetRole(plan, x, z, col, row, col + offset.x, row + offset.y) != GeneratedStreet::Role::Local)
					{
						local = false;
						break;
					}
				}
				if (local) { candidates << Site{{col, row}, center, UrbanMorphology::mix(plan.salt + row * cols + col)}; }
			}
			candidates.sort_by([](const Site& a, const Site& b) { return a.priority < b.priority; });
			Array<Vec2> sites;
			const size_t existing = plan.neighborhoodParks.size();
			for (const auto& site : candidates)
			{
				const Vec2 center = site.center;
				if (sites.any([&](Vec2 p) { return center.distanceFrom(p) < 340; })) { continue; }
				const int col = site.cell.x, row = site.cell.y;
				// 公園の外周は周囲の街路と一緒に曲げ、歩道の分だけ内側へ寄せる。
				Array<Vec2> corners;
				for (const Point offset : {Point{-1,-1}, Point{1,-1}, Point{1,1}, Point{-1,1}})
				{
					const Vec2 corner{x[col + offset.x], z[row + offset.y]};
					corners << corner + UrbanStructure::streetBend(plan, corner) - Vec2{offset} * 11;
				}
				const Polygon lot{corners};
				if (plan.neighborhoodParks.any([&](const Polygon& park) { return park.intersects(lot); })
					|| corners.any([&](Vec2 p) { return !UrbanMorphology::inCore(plan, p); })) { continue; }
				merged[site.cell] = true;
				sites << center;
				if (sites.size() % 3 == 1 && !UrbanMorphology::inIndustry(plan, center)
					&& !corners.any([&](Vec2 p) { return UrbanMorphology::inIndustry(plan, p); }))
				{
					// 広場を含む公園と、一辺を住宅や学校に譲った細長い公園を混ぜる。
					const size_t side = site.priority % 4;
					if ((site.priority >> 8) % 3 != 0 && lot.area() > 6000)
					{
						corners[side] = corners[side].lerp(corners[(side + 3) % 4], .42);
						corners[(side + 1) % 4] = corners[(side + 1) % 4].lerp(corners[(side + 2) % 4], .36);
					}
					plan.neighborhoodParks << Polygon{corners};
				}
			}
			DBG_LOG(U"[LargeBlocks] salt={} sites={} parks={}"_fmt(plan.salt, sites.size(), plan.neighborhoodParks.size() - existing));
			return merged;
		}

		/// @brief 集村は裏道の輪、散村は農地への取付道、谷筋は短い枝道。街道自体は保存する。
		void generateRuralFrontage(MapGenerator::Settlement& settlement,const World& world,RoadNetwork& network)
		{
			settlement.plan.frontageRoads=true;
			Array<int> originalRoads;
			const Vec2 plannedExtent=settlement.plan.halfExtent;
			const double searchRadius=plannedExtent.length()+GenerationSettings::get().districtRoads_ruralRoadSearchMargin;
			for (const auto& edge : network.edges())
			{
				if (edge.id<0 || (edge.roadType!=RoadType::Arterial && edge.roadType!=RoadType::LocalRoad)) { continue; }
				const Vec3 a=network.getNode(edge.nodeA)->position,b=network.getNode(edge.nodeB)->position;
				const double minX=Min(Min(a.x,b.x),Min(edge.ctrlA.x,edge.ctrlB.x)), maxX=Max(Max(a.x,b.x),Max(edge.ctrlA.x,edge.ctrlB.x));
				const double minZ=Min(Min(a.z,b.z),Min(edge.ctrlA.z,edge.ctrlB.z)), maxZ=Max(Max(a.z,b.z),Max(edge.ctrlA.z,edge.ctrlB.z));
				if (settlement.center.x<minX-searchRadius || settlement.center.x>maxX+searchRadius
					|| settlement.center.y<minZ-searchRadius || settlement.center.y>maxZ+searchRadius) { continue; }
				originalRoads << edge.id;
			}
			Array<int> spineRoads=originalRoads;
			Array<int> backNodes;
			int added=0,noAnchor=0,noTerrain=0,noConnection=0;
			const bool clustered=settlement.plan.ruralForm==UrbanMorphology::RuralForm::Clustered;
			const bool dispersed=settlement.plan.ruralForm==UrbanMorphology::RuralForm::Dispersed;
			const bool ribbonTown=settlement.plan.origin==UrbanMorphology::Origin::Post || settlement.plan.origin==UrbanMorphology::Origin::Temple;
			for (int index=-2;index<=2;++index)
			{
				const Vec2 desired=settlement.center+settlement.gridAxisX*(index*plannedExtent.x*GenerationSettings::get().districtRoads_ruralAnchorRatio);
				int bestNode=-1;
				Vec3 anchorPosition{},tangent{};
				const double anchorStep=plannedExtent.x*GenerationSettings::get().districtRoads_ruralAnchorRatio;
				double bestDistance=Square(Min(GenerationSettings::get().districtRoads_ruralAnchorSearchRadius,Max(20.0,anchorStep*.4)));
				for (const int id : spineRoads)
				{
					const auto* edge=network.getEdge(id);
					const auto curve=network.getBezier(id);
					if (!edge || !curve || curve->totalLength<3) { continue; }
					for (const int nodeId : {edge->nodeA,edge->nodeB})
					{
						const auto* node=network.getNode(nodeId);
						if (!node || node->attachments.size()>2) { continue; }
						const double distance=desired.distanceFromSq(Vec2{node->position.x,node->position.z});
						if (distance>=bestDistance) { continue; }
						bestDistance=distance;bestNode=nodeId;anchorPosition=node->position;
						tangent=curve->tangentAt(nodeId==edge->nodeA ? 0 : curve->totalLength);
					}
				}
				if (bestNode<0)
				{
					// 交差点のない長い街道にも枝道の接続点を作る。
					int bestEdge=-1;float bestArc=0;
					double bestRoadDistance=Square(GenerationSettings::get().districtRoads_ruralAnchorSearchRadius);
					for (const int id:spineRoads)
					{
						const auto curve=network.getBezier(id);
						if (!curve) { continue; }
						const int samples=Max(8,static_cast<int>(Ceil(curve->totalLength/16.0f)));
						for (int sample=1;sample<samples;++sample)
						{
							const float arc=curve->totalLength*sample/samples;
							if (arc<GenerationSettings::get().districtRoads_minimumRuralBranchLength
								|| curve->totalLength-arc<GenerationSettings::get().districtRoads_minimumRuralBranchLength) { continue; }
							const Vec3 point=curve->positionAt(arc);
							const double distance=desired.distanceFromSq({point.x,point.z});
							if (distance<bestRoadDistance) { bestRoadDistance=distance;bestEdge=id;bestArc=arc; }
						}
					}
					if (bestEdge>=0)
					{
						const auto curve=network.getBezier(bestEdge);
						tangent=curve->tangentAt(bestArc);
						bestNode=network.splitEdgeAt(bestEdge,bestArc);
						if (bestNode>=0)
						{
							anchorPosition=network.getNode(bestNode)->position;
							spineRoads.remove_if([&](int id) { return id==bestEdge; });
							for (const auto& attachment:network.getNode(bestNode)->attachments)
							{
								if (!spineRoads.contains(attachment.edgeId)) { spineRoads << attachment.edgeId; }
							}
						}
					}
				}
				if (bestNode<0) { ++noAnchor;continue; }
				Vec2 normal{-tangent.z,tangent.x};
				if (normal.lengthSq()<.001) { continue; }
				normal.normalize();
				const double length=dispersed ? GenerationSettings::get().districtRoads_dispersedBranchLength : (clustered ? GenerationSettings::get().districtRoads_clusterBranchLength : GenerationSettings::get().districtRoads_valleyBranchLength);
				const double side=(dispersed && !ribbonTown && index%2!=0 ? -1.0 : 1.0)*(settlement.plan.salt%2==0 ? 1.0 : -1.0);
				Vec2 end{};Vec3 endPosition{};bool terrainFits=false;
				for (const double candidateSide : {side,-side})
				{
					for (const double fraction : {1.0,.75,.5})
					{
						const double reach=Max(GenerationSettings::get().districtRoads_minimumRuralBranchLength,length*fraction);
						const Vec2 candidate=Vec2{anchorPosition.x,anchorPosition.z}+normal*(reach*candidateSide);
						const Vec3 target{candidate.x,world.sampleHeight(static_cast<float>(candidate.x),static_cast<float>(candidate.y)),candidate.y};
						if (!segmentFitsTerrain(world,anchorPosition,target)) { continue; }
						end=candidate;endPosition=target;terrainFits=true;break;
					}
					if (terrainFits) { break; }
				}
				if (!terrainFits) { ++noTerrain;continue; }
				const int anchor=bestNode;
				const int endNode=network.addNode(endPosition,NodeType::Endpoint);
				if (!tryAddLocalRoadEdge(network,anchor,endNode)) { network.removeNode(endNode);++noConnection;continue; }
				GeneratedStreet::apply(*network.getEdge(findEdgeBetweenNodes(network,anchor,endNode)),GeneratedStreet::describe(dispersed ? GeneratedStreet::Role::FarmAccess : GeneratedStreet::Role::Village));
				if ((clustered || ribbonTown || !dispersed) && !backNodes.isEmpty())
				{
					const Vec3 previous=network.getNode(backNodes.back())->position;
					const double previousSide=Vec2{previous.x-settlement.center.x,previous.z-settlement.center.y}.dot(settlement.gridAxisZ);
					const double currentSide=(end-settlement.center).dot(settlement.gridAxisZ);
					if (previousSide*currentSide>0 && previous.distanceFrom(endPosition)>GenerationSettings::get().districtRoads_minimumRuralBranchLength && segmentFitsTerrain(world,previous,endPosition)
						&& tryAddLocalRoadEdge(network,backNodes.back(),endNode))
					{
						GeneratedStreet::apply(*network.getEdge(findEdgeBetweenNodes(network,backNodes.back(),endNode)),GeneratedStreet::describe(GeneratedStreet::Role::Village));
					}
				}
				backNodes << endNode;
				const Vec2 delta=end-settlement.center;
				const Vec2 local{delta.dot(settlement.gridAxisX),delta.dot(settlement.gridAxisZ)};
				settlement.plan.ruralHomes << local;
				settlement.plan.halfExtent.x=Max(settlement.plan.halfExtent.x,Abs(local.x)+GenerationSettings::get().districtRoads_ruralPlanMargin);
				settlement.plan.halfExtent.y=Max(settlement.plan.halfExtent.y,Abs(local.y)+GenerationSettings::get().districtRoads_ruralPlanMargin);
				++added;
			}
			DBG_LOG(U"[RuralFrontage] form={} accesses={} noAnchor={} noTerrain={} noConnection={} regionalRoadsPreserved=true"_fmt(
				static_cast<int>(settlement.plan.ruralForm),added,noAnchor,noTerrain,noConnection));
		}
	}

		void generateSettlement(
			uint64 seed,
			int settlementIndex,
			MapGenerator::Settlement& settlement,
			const KaidoSegment& kaido,
			const World& world,
			RoadNetwork& network)
		{
			if (!settlement.plan.ready)
			{
				const auto origin=settlement.kind==MapGenerator::SettlementKind::RegionalCity ? UrbanMorphology::Origin::Castle
					: (settlement.kind==MapGenerator::SettlementKind::LocalTown ? UrbanMorphology::Origin::Post : UrbanMorphology::Origin::Rural);
				settlement.plan=UrbanMorphology::makePlan(origin,static_cast<uint8>(settlement.kind),UrbanMorphology::Site{},seed+settlementIndex,false);
			}
			const auto& plan=settlement.plan;

			Vec2 halfExtent=plan.halfExtent;
			const float arterialRadius = static_cast<float>(halfExtent.length());
			const float ringTolerance = Max(GenerationSettings::get().districtRoads_ringToleranceMinimum, arterialRadius * GenerationSettings::get().districtRoads_ringToleranceRatio);

			// 1) 城下町サイズに合わせた半径で幹線ノード抽出
			Array<int> arterialNodes = collectArterialNodesAroundRadius(
				settlement.center, arterialRadius, ringTolerance, network);

			// 2) 既存街道から町割の軸を決める
			// Select the historical street axis before clipping the regional roads.

			// 3) グリッド軸：街道が通過する場合はその方向を優先し、settlement に保存（buildCastleTownFrames と共有）
			Vec2 axisX, axisZ;
			if (plan.origin==UrbanMorphology::Origin::Port || plan.structure==UrbanStructure::Type::CoastalHubs || plan.structure==UrbanStructure::Type::ConstrainedLinear || (plan.origin==UrbanMorphology::Origin::Rural && plan.ruralForm==UrbanMorphology::RuralForm::Valley))
			{
				axisX=settlement.gridAxisX; axisZ=settlement.gridAxisZ;
			}
			else if (kaido.passesThrough && kaido.dirAtCenter.lengthSq() > 1e-6f)
			{
				axisX = safeNormalized(kaido.dirAtCenter, Vec2{ 1.0f, 0.0f });
				axisZ = Vec2{ -axisX.y, axisX.x };
			}
			else
			{
				computeCastleGridAxes(settlement.center, arterialRadius, arterialNodes, network, axisX, axisZ);
				axisX = safeNormalized(axisX, Vec2{ 1.0f, 0.0f });
				axisZ = safeNormalized(axisZ, Vec2{ 0.0f, 1.0f });
			}
			settlement.gridAxisX = axisX;
			settlement.gridAxisZ = axisZ;

			// 宿場・門前町は既存の街道を骨格にする。町全域を矩形街路へ置き換えない。
			if (plan.origin == UrbanMorphology::Origin::Rural ||
				(plan.scale == 1 &&
					(plan.origin == UrbanMorphology::Origin::Post || plan.origin == UrbanMorphology::Origin::Temple)))
			{
				generateRuralFrontage(settlement,world,network); return;
			}
			const bool fixedAxis=plan.origin==UrbanMorphology::Origin::Port || plan.structure==UrbanStructure::Type::CoastalHubs || plan.structure==UrbanStructure::Type::ConstrainedLinear;
			const bool fits=plan.origin==UrbanMorphology::Origin::Planned ? fitPlannedTownToTerrain(settlement,world) : shapeTownToTerrain(settlement,world,network,!fixedAxis);
			axisX=settlement.gridAxisX; axisZ=settlement.gridAxisZ;
			if (!fits)
			{
				DBG_LOG(U"[SettlementPlan] index={} terrainConstrained=true preserveRegionalRoads=true"_fmt(settlementIndex));
				generateRuralFrontage(settlement,world,network);
				SettlementFringe::generate(settlement,world,network); return;
			}
			halfExtent=plan.halfExtent;

			// Regional roads stop outside the complete rotated grid, including its corners.
			Array<ClippedRoute> clippedRoutes;
			const Array<int> arterialWorkNodes = cutCastleApproaches(settlement.center, axisX, axisZ, halfExtent, plan.footprint, network, clippedRoutes);

			// 4) 街路ごとの間隔で町人地・住宅地の街区を構築
			const Array<float> coordsX=UrbanMorphology::streetCoordinates(plan,false);
			const Array<float> coordsZ=UrbanMorphology::streetCoordinates(plan,true);
			const int n = static_cast<int>(coordsX.size());
			const int rows=static_cast<int>(coordsZ.size());
			const bool useMosaic=UrbanMosaic::enabled(plan);
			UrbanMosaic::Layout inherited;
			bool collectorPhase=useMosaic;
			int reservedInfill=0;
			const int firstUrbanEdge=network.nextEdgeId();

		Grid<int> nodeIds(n, rows, -1);
		HashSet<int> outerGridPointSet;
		// 写真の郊外住宅地のように、自然発生的な町は曲がった生活道路と丁字路を持つ。
		const bool organicStreets = plan.origin != UrbanMorphology::Origin::Castle && plan.origin != UrbanMorphology::Origin::Planned
			&& plan.origin != UrbanMorphology::Origin::Industrial;
		HashSet<int> plainLocalEdges;
		HashTable<int, Array<GridAdjEdge>> gridGraph;

		// 造成地のニュータウンも街区ごとに向きと形が少しずつ違う。緩やかな変位で交差点をずらし、四角い格子の繰り返しにしない。
		// 外周の緑地帯へ向けて変位を弱め、町の範囲と幹線の接続位置は保つ。
		const uint64 warpSeed = seed + static_cast<uint64>(settlementIndex) * 0x9E3779B97F4A7C15ULL;
		const auto phase = [&](int index) { return static_cast<double>((warpSeed >> (index * 8)) & 255u) / 255.0 * Math::TwoPi; };
		auto plannedWarp = [&](float lx, float lz) -> Vec2
		{
			// 自然発生的な町は、街路の列ごとに緩く傾き曲がる。軸方向のずれは南北の位置だけで決め、直交方向のずれは
			// 町の軸（街道）から外向きにだけ広げるので、交差点の間隔は元の格子より短くならない。街道の近くの列はずらさない。
			// 城下町の地割と工業団地は整列を保つ。
			if (plan.structure != UrbanStructure::Type::None) { return UrbanStructure::streetBend(plan, { lx, lz }); }
			if (organicStreets)
			{
				constexpr double kShear = 9.0, kAxisCalm = 120.0;
				const double calm = Min(1.0, Abs(lz) / kAxisCalm);
				const double along = (Sin(lz / 190.0 + phase(0)) + .5 * Sin(lz / 83.0 + phase(2))) / 1.5 * calm;
				const double outward = Abs(Sin(lx / 210.0 + phase(3)) + .5 * Sin(lx / 91.0 + phase(5))) / 1.5 * Clamp(lz / kAxisCalm, -1.0, 1.0);
				return Vec2{ along, outward } * kShear;
			}
			if (plan.origin != UrbanMorphology::Origin::Planned) { return { 0, 0 }; }
			constexpr double kWarpAmplitude = 4.0;
			constexpr double kWarpFadeStart = 0.7, kWarpFadeEnd = 0.88;
			const double extent = Max(Abs(lx) / plan.halfExtent.x, Abs(lz) / plan.halfExtent.y);
			const double fade = 1.0 - Clamp((extent - kWarpFadeStart) / (kWarpFadeEnd - kWarpFadeStart), 0.0, 1.0);
			return Vec2{ Sin(lx / 170.0 + phase(0)) * Cos(lz / 230.0 + phase(1)) + .5 * Sin((lx + lz) / 97.0 + phase(2)),
				Cos(lx / 210.0 + phase(3)) * Sin(lz / 160.0 + phase(4)) + .5 * Cos((lx - lz) / 113.0 + phase(5)) } * (kWarpAmplitude * fade);
		};
		auto localToWorld = [&](float lx, float lz) -> Vec3
		{
			const Vec2 warp = plannedWarp(lx, lz);
			lx += static_cast<float>(warp.x); lz += static_cast<float>(warp.y);
			const Vec2 xz = settlement.center + axisX * lx + axisZ * lz;
			const float y = world.sampleHeight(static_cast<float>(xz.x), static_cast<float>(xz.y));
			return Vec3{ xz.x, y, xz.y };
		};

		const Grid<bool> merged = reserveLargeBlocks(settlement.plan, coordsX, coordsZ);
		const bool shaped = !plan.footprint.empty();
		// 3本おきの集散道路は田畑の中も通り、離れた街区をつなぐ。
		const auto insideOutline = [&](Vec2 local)
		{
			if (!shaped) { return UrbanMorphology::inCore(plan, local, .5); }
			return Abs(local.x) <= halfExtent.x + .5 && Abs(local.y) <= halfExtent.y + .5
				&& (plan.footprint.at(local) != UrbanMorphology::Footprint::Use::Outside || plan.footprint.outlineDistance(local) > -10);
		};
		const auto throughStreet = [](int index, int count) { return Abs(index - count / 2) % 3 == 0; };

		for (int row = 0; row < rows; ++row)
		{
			for (int col = 0; col < n; ++col)
			{
				if (merged[{col, row}]) { continue; }
				const float lx = coordsX[col];
				const float lz = coordsZ[row];

				const Vec3 pos = localToWorld(lx, lz);
				if (pos.y < GenerationSettings::get().districtRoads_minimumDryHeight) continue;
				// 計画住宅地は丸めた不整形な外形の内側だけを造成する。
				if (plan.origin == UrbanMorphology::Origin::Planned && !UrbanMorphology::inCore(plan, { lx, lz }, 1.0)) continue;
				// 地形に沿った外形の外には街路を作らない。田畑の中は、街区をつなぐ通りだけが抜ける。
				if (shaped)
				{
					const auto use = plan.footprint.at(Vec2{ lx, lz });
					if (use == UrbanMorphology::Footprint::Use::Outside || (use == UrbanMorphology::Footprint::Use::Farm && !throughStreet(row, rows) && !throughStreet(col, n))) { continue; }
				}

				const int nid = network.addNode(pos, NodeType::Intersection);
				nodeIds[{ col, row }] = nid;

				if (row == 0 || row == rows - 1 || col == 0 || col == n - 1)
				{
					outerGridPointSet.insert(nid);
				}
			}
		}
		// 外形を欠いた計画住宅地と地形に沿った街では、範囲の縁の格子点も外周として扱い、幹線との接続候補にする。
		if (plan.origin == UrbanMorphology::Origin::Planned || shaped)
		{
			for (int row = 1; row + 1 < rows; ++row) for (int col = 1; col + 1 < n; ++col)
			{
				const int nid = nodeIds[{ col, row }];
				const auto outside = [&](Point p) { return nodeIds[p] < 0 && !merged[p]; };
				if (nid >= 0 && (outside({col - 1, row}) || outside({col + 1, row}) || outside({col, row - 1}) || outside({col, row + 1})))
				{
					outerGridPointSet.insert(nid);
				}
			}
		}

		auto registerGridEdge = [&](int edgeId, int nodeA, int nodeB)
		{
			if (edgeId < 0 || nodeA < 0 || nodeB < 0) return;
			const RoadNode* na = network.getNode(nodeA);
			const RoadNode* nb = network.getNode(nodeB);
			if (!na || !nb) return;
			const float len = static_cast<float>((na->position - nb->position).length());
			gridGraph[nodeA] << GridAdjEdge{ nodeB, edgeId, len };
			gridGraph[nodeB] << GridAdjEdge{ nodeA, edgeId, len };
		};

		auto tryAddGridEdge = [&](int colA, int rowA, int colB, int rowB)
		{
			if (!UrbanMorphology::allowStreet(plan,{coordsX[colA],coordsZ[rowA]},{coordsX[colB],coordsZ[rowB]})) { return; }
			if (plan.structure != UrbanStructure::Type::None && !UrbanStructure::allowStreet(plan,coordsX,coordsZ,colA,rowA,colB,rowB))
			{
				const auto site = [&](Point p) { return merged.inBounds(p) && merged[p]; };
				const Point a{colA, rowA}, b{colB, rowB}, normal{rowA - rowB, colB - colA};
				if (!site(a + normal) && !site(a - normal) && !site(b + normal) && !site(b - normal)) { return; }
			}

			const bool outerFrame = (colA == colB && (colA == 0 || colA == n - 1))
				|| (rowA == rowB && (rowA == 0 || rowA == rows - 1));

			const int nodeA = nodeIds[{ colA, rowA }];
			const int nodeB = nodeIds[{ colB, rowB }];
			if (nodeA < 0 || nodeB < 0 || nodeA == nodeB) return;
			if (shaped && plan.footprint.at((Vec2{ coordsX[colA], coordsZ[rowA] } + Vec2{ coordsX[colB], coordsZ[rowB] }) * .5) != UrbanMorphology::Footprint::Use::Built
				&& !(rowA == rowB ? throughStreet(rowA, rows) : throughStreet(colA, n))
				&& (plan.footprint.at(Vec2{ coordsX[colA], coordsZ[rowA] }) != UrbanMorphology::Footprint::Use::Built
					|| plan.footprint.at(Vec2{ coordsX[colB], coordsZ[rowB] }) != UrbanMorphology::Footprint::Use::Built)) { return; }
			if (useMosaic)
			{
				const bool localStreet=!outerFrame && UrbanStructure::streetRole(plan,coordsX,coordsZ,colA,rowA,colB,rowB)==GeneratedStreet::Role::Local;
				if ((collectorPhase && localStreet) || (!collectorPhase && !localStreet)) { return; }
				const Vec2 from{coordsX[colA],coordsZ[rowA]},to{coordsX[colB],coordsZ[rowB]};
				if (localStreet && inherited.reserves(from,to))
				{
					++reservedInfill;
					UrbanMosaic::connectInfill(inherited,settlement,world,network,nodeA,nodeB,from,to);
					return;
				}
			}

			const Vec3 start=network.getNode(nodeA)->position, end=network.getNode(nodeB)->position;
			const int samples=Max(2,static_cast<int>(Ceil(start.distanceFrom(end)/GenerationSettings::get().districtRoads_terrainSampleStep)));
			double previous=start.y;
			for (int sample=1;sample<=samples;++sample)
			{
				const Vec3 point=start+(end-start)*(static_cast<double>(sample)/samples);
				const double height=world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.z));
				if (shaped && height<world.waterPlanningHeight(point.x,point.z)+GenerationSettings::get().districtRoads_minimumTerrainHeight) { return; }
				if (height<GenerationSettings::get().districtRoads_minimumConnectorHeight || Abs(height-previous)>start.distanceFrom(end)/samples*GenerationSettings::get().districtRoads_maximumConnectorSlope) { return; }
				previous=height;
			}
			const bool crossingInfill=useMosaic && !collectorPhase
				&& inherited.crossesInherited({coordsX[colA],coordsZ[rowA]},{coordsX[colB],coordsZ[rowB]});
			Optional<RoadNetwork> beforeCrossing;
			if (crossingInfill) { ++inherited.transactionCopies; beforeCrossing=network; }
			const int firstCandidate=network.nextEdgeId();
			int edgeId = findEdgeBetweenNodes(network, nodeA, nodeB);
			if (edgeId < 0)
			{
				// 城下町・計画市街地以外の生活道路は、外周を除いて一部だけがわずかに曲がる。
				// 日本の住宅地の街路は直線が主体で、どの区間も弧を描くと不自然になる。
				double bendA = 0.0, bendB = 0.0;
				const uint64 bendHash = (seed + static_cast<uint64>(settlementIndex) * 0x9E3779B97F4A7C15ULL)
					^ (static_cast<uint64>(Min(nodeA, nodeB)) * 0xBF58476D1CE4E5B9ULL) ^ (static_cast<uint64>(Max(nodeA, nodeB)) * 0x94D049BB133111EBULL);
				if (organicStreets && !outerFrame && !useMosaic && (bendHash >> 24) % 3u == 0u)
				{
					const uint64 hash = bendHash;
					const double reach = Min(3.0, start.distanceFrom(end) * 0.03);
					const double amount = (static_cast<double>((hash >> 8) % 2001u) / 1000.0 - 1.0) * reach;
					bendA = amount;
					bendB = ((hash >> 40) % 5u) < 2u ? -amount : amount;
				}
				// 丘陵のニュータウンの幹線街路は、勾配が大きく緩む場合に限って等高線に沿って曲がる。
				// 平坦な造成地と区画街路は直線のまま通す。
				const int corridorLine = rowA == rowB ? rowA : colA;
				const int centreLine = rowA == rowB ? rows / 2 : n / 2;
				const bool distributor = outerFrame || Abs(corridorLine - centreLine) % 4 == 0;
				if (plan.origin == UrbanMorphology::Origin::Planned && distributor)
				{
					const double length = start.distanceFrom(end);
					const double reach = Min(22.0, length * .22);
					const Vec3 dir = end - start;
					const Vec2 left = Vec2{ -dir.z, dir.x }.normalized();
					double bestRoughness = Math::Inf;
					for (const double first : { 0.0, -1.0, 1.0, -.5, .5 })
					{
						for (const double second : { first, -first })
						{
							const Vec3 ctrlA = start + dir / 3.0 + Vec3{ left.x * first * reach, 0.0, left.y * first * reach };
							const Vec3 ctrlB = start + dir * (2.0 / 3.0) + Vec3{ left.x * second * reach, 0.0, left.y * second * reach };
							const CubicBezier curve{ start, ctrlA, ctrlB, end };
							constexpr int kGradeSamples = 12;
							double roughness = 0, previousHeight = start.y; Vec3 previousPoint = start;
							for (int sample = 1; sample <= kGradeSamples; ++sample)
							{
								const Vec3 point = curve.evaluate(static_cast<float>(sample) / kGradeSamples);
								const double height = world.sampleHeight(static_cast<float>(point.x), static_cast<float>(point.z));
								const double run = Max(1.0, Vec2{ point.x - previousPoint.x, point.z - previousPoint.z }.length());
								roughness += Square((height - previousHeight) / run) * run;
								previousHeight = height; previousPoint = point;
							}
							// 曲げるほど道は長くなり見通しも悪くなるため、勾配が大きく緩む場合だけ曲げる。
							roughness *= 1.0 + Abs(first) * .8;
							if (roughness < bestRoughness) { bestRoughness = roughness; bendA = first * reach; bendB = second * reach; }
						}
					}
				}
				if (!tryAddLocalRoadEdge(network, nodeA, nodeB, bendA, bendB))
				{
					if (beforeCrossing) { network=std::move(*beforeCrossing); }
					return;
				}
				edgeId = findEdgeBetweenNodes(network, nodeA, nodeB);
			}
			if (RoadEdge* edge = network.getEdge(edgeId))
			{
				const int corridor = rowA == rowB ? rowA : colA;
				const int centreCorridor = rowA == rowB ? rows / 2 : n / 2;
				const int offset = Abs(corridor - centreCorridor);
				const bool largeCity=plan.scale==0 && Max(halfExtent.x,halfExtent.y)>GenerationSettings::get().districtRoads_mainArterialTownSize;
				const bool boulevard = largeCity && !outerFrame && offset==0;
				const auto& coordinates=rowA==rowB ? coordsZ : coordsX;
				int stationCorridor=-1;
				if (plan.station)
				{
					const double desired=rowA==rowB ? plan.station->y : plan.station->x;
					for (int index=0;index<static_cast<int>(coordinates.size());++index)
					{
						if (coordinates[index]>=desired) { stationCorridor=index; break; }
					}
				}
				const bool collector = plan.scale!=2 && !boulevard && ((!outerFrame && (plan.origin==UrbanMorphology::Origin::Planned ? offset % 4 == 0 : offset % 3 == 0)) || (outerFrame && plan.origin!=UrbanMorphology::Origin::Castle) || (corridor==stationCorridor && (plan.origin!=UrbanMorphology::Origin::Planned || corridor%2==0)));
				const bool oneWay = plan.scale!=2 && plan.origin!=UrbanMorphology::Origin::Planned && !boulevard && !collector && rowA != rowB && offset < 3;
				using Role=GeneratedStreet::Role;
				const Role role=plan.scale==2 ? (offset==0 ? Role::Village : Role::FarmAccess)
					: (boulevard ? Role::MainArterial : (collector ? Role::Collector : (oneWay ? Role::OneWay
					: (plan.origin==UrbanMorphology::Origin::Planned ? Role::ResidentialWalkways : Role::Local))));
				GeneratedStreet::Profile profile=GeneratedStreet::describe(plan.structure==UrbanStructure::Type::None ? role
					: UrbanStructure::streetRole(plan,coordsX,coordsZ,colA,rowA,colB,rowB));
				if (corridor==stationCorridor) { profile.walkwayLeft=profile.walkwayRight=GenerationSettings::get().districtRoads_stationWalkwayWidth; }
				if (!outerFrame && corridor!=stationCorridor && plan.structure==UrbanStructure::Type::None && role==Role::Local) { plainLocalEdges.insert(edgeId); }
				if (outerFrame && plan.scale!=2)
				{
					// Only the developed side of the urban edge needs a raised walkway.
					const bool developedOnLeft=rowA==rowB ? rowA==0 : colA==n-1;
					if (developedOnLeft) { profile.walkwayRight=0; }
					else { profile.walkwayLeft=0; }
				}
				GeneratedStreet::apply(*edge,profile,(corridor%2)!=0);
			}
			if (beforeCrossing)
			{
				// A seam intersection may shift a fitted endpoint. Validate all descendants
				// before accepting the local insertion; never discard the older corridor.
				network.resolveIntersections(firstCandidate);
				if (!UrbanMosaic::validNewGeometry(network,firstCandidate))
				{
					network=std::move(*beforeCrossing); return;
				}
			}
			registerGridEdge(edgeId, nodeA, nodeB);
		};

		for (int row = 0; row < rows; ++row)
		{
			for (int col = 0; col + 1 < n; ++col)
			{
				tryAddGridEdge(col, row, col + 1, row);
			}
		}
		for (int col = 0; col < n; ++col)
		{
			for (int row = 0; row + 1 < rows; ++row)
			{
				tryAddGridEdge(col, row, col, row + 1);
			}
		}

		if (useMosaic)
		{
			// Inherited lanes precede ordinary local infill, so the latter cannot erase them.
			inherited=UrbanMosaic::build(settlement,world,network);
			collectorPhase=false;
			for (int row=0;row<rows;++row)
			{
				for (int col=0;col+1<n;++col) { tryAddGridEdge(col,row,col+1,row); }
			}
			for (int col=0;col<n;++col)
			{
				for (int row=0;row+1<rows;++row) { tryAddGridEdge(col,row,col,row+1); }
			}
			// Splitting keeps route identity but replaces edge IDs: use the actual completed graph.
			gridGraph.clear();
			for (const auto& edge : network.edges())
			{
				if (edge.id<0 || !edge.hasRoadLanes()) { continue; }
				const auto inside=[&](int id)
				{
					const auto* node=network.getNode(id); if (!node) { return false; }
					const Vec2 delta{node->position.x-settlement.center.x,node->position.z-settlement.center.y};
					return insideOutline({delta.dot(axisX),delta.dot(axisZ)});
				};
				if (inside(edge.nodeA) && inside(edge.nodeB)) { registerGridEdge(edge.id,edge.nodeA,edge.nodeB); }
			}
			DBG_LOG(U"[UrbanMosaicInfill] cores={} reservedLocalEdges={} seamConnections={} transactionCopies={}"_fmt(inherited.cores.size(),reservedInfill,inherited.seamConnections,inherited.transactionCopies));
		}

		// 対岸の市街地へ幹線の橋を渡す。橋の高さと取り付けの勾配は、ほかの道路と同じく水面から後で決める。
		int riverBridges = 0;
		for (const auto& bridge : plan.riverBridges)
		{
			const auto nodeAt = [&](Vec2 local)
			{
				for (int row = 0; row < rows; ++row) { for (int col = 0; col < n; ++col)
				{
					if (Vec2{ coordsX[col], coordsZ[row] }.distanceFrom(local) < 1) { return nodeIds[{ col, row }]; }
				} }
				return -1;
			};
			const int from = nodeAt(bridge.begin), to = nodeAt(bridge.end);
			if (from < 0 || to < 0 || !network.getNode(from) || !network.getNode(to)) { continue; }
			const Vec3 start = network.getNode(from)->position, end = network.getNode(to)->position;
			if (const auto id = network.addEdge(from, to, start.lerp(end, 1.0 / 3), start.lerp(end, 2.0 / 3), RoadType::Arterial, 2))
			{
				GeneratedStreet::apply(*network.getEdge(*id), GeneratedStreet::describe(GeneratedStreet::Role::Collector));
				registerGridEdge(*id, from, to); ++riverBridges;
			}
		}

		// 不整形な外形で切り離された小片は、最大の街路網だけを残して撤去する。
		if (plan.origin == UrbanMorphology::Origin::Planned || shaped)
		{
			HashSet<int> largest;
			HashSet<int> visited;
			for (const auto& [start, adjacency] : gridGraph)
			{
				if (visited.contains(start)) { continue; }
				HashSet<int> component{ start }; Array<int> pending{ start }; visited.insert(start);
				for (size_t cursor = 0; cursor < pending.size(); ++cursor)
				{
					for (const auto& next : gridGraph[pending[cursor]])
					{
						if (visited.insert(next.toNodeId).second) { component.insert(next.toNodeId); pending << next.toNodeId; }
					}
				}
				if (component.size() > largest.size()) { largest = std::move(component); }
			}
			int removedFragments = 0;
			for (int& id : nodeIds)
			{
				if (id < 0 || largest.contains(id)) { continue; }
				if (const auto* node = network.getNode(id))
				{
					const auto attachments = node->attachments;
					for (const auto& attachment : attachments) { network.removeEdge(attachment.edgeId); }
				}
				gridGraph.erase(id); outerGridPointSet.erase(id);
				network.removeNode(id); id = -1; ++removedFragments;
			}
			Array<int> strays;
			for (const auto& [id, adjacency] : gridGraph) { if (!largest.contains(id)) { strays << id; } }
			for (const int id : strays)
			{
				if (const auto* node = network.getNode(id))
				{
					const auto attachments = node->attachments;
					for (const auto& attachment : attachments) { network.removeEdge(attachment.edgeId); }
					network.removeNode(id); ++removedFragments;
				}
				gridGraph.erase(id); outerGridPointSet.erase(id);
			}
			DBG_LOG(U"[PlannedOutline] removedFragmentNodes={} riverBridges={}/{}"_fmt(removedFragments, riverBridges, plan.riverBridges.size()));
		}

		// 生活道路の一部を抜いて丁字路と不整形な街区を作る。どの交差点も3方向以上を残し、格子全体の連結を保つ。
		int removedForJunctions = 0;
		if (plan.origin != UrbanMorphology::Origin::Planned)
		{
			const uint32 removalPerMille = organicStreets ? 150u : 80u;
			Array<int> candidates(plainLocalEdges.begin(), plainLocalEdges.end());
			candidates.sort();
			for (const int edgeId : candidates)
			{
				const RoadEdge* edge = network.getEdge(edgeId);
				if (!edge) { continue; }
				const int a = edge->nodeA, b = edge->nodeB;
				const uint64 hash = (seed ^ (static_cast<uint64>(settlementIndex) << 32)) + static_cast<uint64>(edgeId) * 0x9E3779B97F4A7C15ULL;
				if (((hash >> 17) % 1000u) >= removalPerMille) { continue; }
				if (!gridGraph.contains(a) || !gridGraph.contains(b) || gridGraph[a].size() < 4 || gridGraph[b].size() < 3) { continue; }
				// 抜いた後も両端が格子内でつながるときだけ除く。
				HashSet<int> seen{ a };
				Array<int> pending{ a };
				bool reachable = false;
				for (size_t cursor = 0; cursor < pending.size() && !reachable; ++cursor)
				{
					for (const auto& adjacency : gridGraph[pending[cursor]])
					{
						if (adjacency.edgeId == edgeId || !seen.insert(adjacency.toNodeId).second) { continue; }
						if (adjacency.toNodeId == b) { reachable = true; break; }
						pending << adjacency.toNodeId;
					}
				}
				if (!reachable) { continue; }
				gridGraph[a].remove_if([&](const GridAdjEdge& adjacency) { return adjacency.edgeId == edgeId; });
				gridGraph[b].remove_if([&](const GridAdjEdge& adjacency) { return adjacency.edgeId == edgeId; });
				network.removeEdge(edgeId);
				++removedForJunctions;
			}
		}
		DBG_LOG(U"[SettlementPlan] organic={} removedForJunctions={}"_fmt(organicStreets, removedForJunctions));

		// Removing civic/terrain blocks must not leave interior road stubs.
		// Preserve boundary vertices because they may be regional gateways.
		int prunedStubs=0;
		bool pruned=true;
		while (pruned)
		{
			pruned=false;
			for (int& id : nodeIds)
			{
				const auto* node=network.getNode(id);
				if (!node || (!shaped && outerGridPointSet.contains(id)) || node->attachments.size()!=1) { continue; }
				const int edgeId=node->attachments.front().edgeId;
				const auto* edge=network.getEdge(edgeId);
				const int other=edge->nodeA==id ? edge->nodeB : edge->nodeA;
				gridGraph[other].remove_if([&](const GridAdjEdge& adjacency) { return adjacency.edgeId==edgeId; });
				gridGraph.erase(id); outerGridPointSet.erase(id);
				network.removeEdge(edgeId); network.removeNode(id); id=-1;
				++prunedStubs; pruned=true;
			}
		}
		DBG_LOG(U"[SettlementPlan] prunedInteriorStubs={}"_fmt(prunedStubs));

		Array<int> outerGridPoints;
		outerGridPoints.reserve(outerGridPointSet.size());
		for (const int nid : outerGridPointSet) outerGridPoints << nid;
		if (outerGridPoints.isEmpty()) { restoreClippedRoutes(network,clippedRoutes,{}); return; }

			const auto clearApproach=[&](Vec2 from,Vec2 to,bool throughTown)
			{
				constexpr int kSamples=8;
				for (int sample=1;sample<kSamples;++sample)
				{
					const Vec2 point=from.lerp(to,static_cast<double>(sample)/kSamples);
					if ((!throughTown && plan.footprint.outlineDistance(point)>12) || (plan.civic && plan.civic->stretched(12).contains(point))) { return false; }
				}
				return true;
			};
			// 5) 矩形外側の街道端を、同じ辺の城下口へ接続
			// 6) 接続した格子点リストを保持
			Array<int> connectedOuterGridPoints;
			HashSet<int> connectedOuterSet;
			Array<int> newlyAddedArterials;
			// 一・二桁国道は枝道より先に、元の路線順で対応する入口と出口の組を確保する。
			HashSet<int> trunkEntrances, trunkStreets;
			for (auto& saved : clippedRoutes)
			{
				const auto& route = saved.route;
				if (!isThroughRoute(route)) { continue; }
				Optional<size_t> previous;
				for (size_t i = 0; i < route.edgeIds.size(); ++i)
				{
					if (!saved.joinsPrevious[i]) { previous.reset(); }
					const auto* next = network.getEdge(route.edgeIds[i]);
					if (!next) { continue; }
					const auto prior = previous;
					previous = i;
					if (!prior || *prior + 1 == i) { continue; }
					const auto* last = network.getEdge(route.edgeIds[*prior]);
					const int start = saved.reversed[*prior] ? last->nodeA : last->nodeB;
					const int end = saved.reversed[i] ? next->nodeB : next->nodeA;
					if (start == end || trunkEntrances.contains(start) || trunkEntrances.contains(end)) { continue; }
					auto path = connectThroughStreet(world, network, settlement, gridGraph,
						connectedOuterSet, trunkStreets, start, end, last->id, next->id);
					if (path.isEmpty()) { continue; }
					trunkEntrances.insert(start);
					trunkEntrances.insert(end);
					for (const int entry : { network.getEdge(path.front())->nodeB, network.getEdge(path.back())->nodeA })
					{
						connectedOuterSet.insert(entry);
						connectedOuterGridPoints << entry;
					}
					for (const int id : path) { trunkStreets.insert(id); }
					newlyAddedArterials.append(path);
					saved.through.emplace(i, std::move(path));
				}
			}
			const size_t trunkGateways = connectedOuterGridPoints.size();
			for (const int arterialNodeId : arterialWorkNodes)
			{
				if (trunkEntrances.contains(arterialNodeId)) { continue; }
				const RoadNode* src = network.getNode(arterialNodeId);
				if (!src) continue;

			int bestOuterNode = -1;
			const Vec2 sourceLocal{src->position.x-settlement.center.x,src->position.z-settlement.center.y};
			const double sx=sourceLocal.dot(axisX),sz=sourceLocal.dot(axisZ);
			const bool onXSide=Abs(sx)/(halfExtent.x+100)>Abs(sz)/(halfExtent.y+100);
			// Prefer an interior gateway. A compact temple town may only have a corner
			// gateway on the shrine side; connect there through the exterior buffer.
			for (int pass=0;pass<3 && bestOuterNode<0;++pass)
			{
				double bestDistSq=1e300;
				for (const int outerNodeId : outerGridPoints)
				{
					const RoadNode* dst=network.getNode(outerNodeId);
					if (!dst || dst->attachments.isEmpty() || connectedOuterSet.contains(outerNodeId)) { continue; }
					const Vec2 local{dst->position.x-settlement.center.x,dst->position.z-settlement.center.y};
					const double tx=local.dot(axisX),tz=local.dot(axisZ);
					if (shaped)
					{
						// 外形の縁の交差点のうち、街の中を横切らずに届くものを選ぶ。なければ街の中を通るが、城址や寺社の敷地は最後まで避ける。
						if (pass<2 && !clearApproach({sx,sz},{tx,tz},pass==1)) { continue; }
						const double distance=src->position.distanceFromSq(dst->position);
						if (distance<bestDistSq) { bestDistSq=distance; bestOuterNode=outerNodeId; }
						continue;
					}
					if (onXSide ? (Abs(tx)<halfExtent.x-.1 || tx*sx<=0)
						: (Abs(tz)<halfExtent.y-.1 || tz*sz<=0)) { continue; }
					if (pass==0 && (onXSide ? Abs(tz)>halfExtent.y-GenerationSettings::get().districtRoads_gatewayCornerSetback : Abs(tx)>halfExtent.x-GenerationSettings::get().districtRoads_gatewayCornerSetback)) { continue; }
					const double distance=src->position.distanceFromSq(dst->position);
					if (distance<bestDistSq) { bestDistSq=distance; bestOuterNode=outerNodeId; }
				}
			}
			if (bestOuterNode < 0) continue;

			bool connected = false;
			int approachNode = arterialNodeId;
			if (shaped && plan.civic)
			{
				// 城址や寺社の敷地に当たるときは、敷地の角を回ってから街へ入る。
				const Vec3 target=network.getNode(bestOuterNode)->position;
				const Vec2 offset{target.x-settlement.center.x,target.z-settlement.center.y},from{sx,sz},to{offset.dot(axisX),offset.dot(axisZ)};
				if (!clearApproach(from,to,true))
				{
					const RectF around=plan.civic->stretched(36);
					Optional<Vec2> corner; double shortest=Math::Inf;
					for (const Vec2 candidate : {Vec2{around.tl()},Vec2{around.tr()},Vec2{around.br()},Vec2{around.bl()}})
					{
						const Vec2 point=settlement.center+axisX*candidate.x+axisZ*candidate.y;
						const double length=from.distanceFrom(candidate)+candidate.distanceFrom(to);
						if (length>=shortest || from.distanceFrom(candidate)<60 || to.distanceFrom(candidate)<60 || !clearApproach(from,candidate,true) || !clearApproach(candidate,to,true)
							|| world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y))<world.waterPlanningHeight(point.x,point.y)+GenerationSettings::get().districtRoads_minimumTerrainHeight) { continue; }
						shortest=length; corner=point;
					}
					if (corner)
					{
						const Vec3 begin=src->position,turn{corner->x,world.sampleHeight(static_cast<float>(corner->x),static_cast<float>(corner->y)),corner->y};
						const int turnNode=network.addNode(turn,NodeType::Joint);
						if (const auto id=network.addEdge(arterialNodeId,turnNode,begin+(turn-begin)/3.0,turn-(turn-begin)/3.0,plan.scale==2 ? RoadType::LocalRoad : RoadType::Arterial,plan.scale==0 ? 4 : 2))
						{
							GeneratedStreet::apply(*network.getEdge(*id),GeneratedStreet::describe(plan.scale==2 ? GeneratedStreet::Role::Regional : GeneratedStreet::Role::Collector));
							newlyAddedArterials << *id;
							approachNode=turnNode;
						}
					}
				}
			}
			const Vec3 start = network.getNode(approachNode)->position;
			const Vec3 end = network.getNode(bestOuterNode)->position;
			const Vec2 inward=shaped ? Vec2{end.x-start.x,end.z-start.z}.normalized() : (onXSide ? axisX*(sx>0 ? -1.0 : 1.0) : axisZ*(sz>0 ? -1.0 : 1.0));
			const Vec3 tangent{ inward.x, 0, inward.y };
			const double handle = Min(GenerationSettings::get().districtRoads_gatewayMaximumHandle, start.distanceFrom(end) / 3.0);
			if (const auto id = network.addEdge(approachNode, bestOuterNode,
				start + (end-start)/3.0, end-tangent*handle, plan.scale==2 ? RoadType::LocalRoad : RoadType::Arterial, plan.scale==0 ? 4 : 2))
			{
				GeneratedStreet::apply(*network.getEdge(*id),GeneratedStreet::describe(plan.scale==0 && Max(halfExtent.x,halfExtent.y)>GenerationSettings::get().districtRoads_mainArterialTownSize ? GeneratedStreet::Role::MainArterial
					: (plan.scale==2 ? GeneratedStreet::Role::Regional : GeneratedStreet::Role::Collector)));
				newlyAddedArterials << *id;
				connected = true;
			}

			if (connected && !connectedOuterSet.contains(bestOuterNode))
			{
				connectedOuterSet.insert(bestOuterNode);
				connectedOuterGridPoints << bestOuterNode;
			}
		}

		// 7) 接続格子点ペアを格子内探索（曲がりペナルティ）して経路を幹線化
		
		HashSet<int> arterialGridEdges;
		for (size_t i = 0; i < Min(size_t{1},connectedOuterGridPoints.size()); ++i)
		{
			for (size_t j = i + 1; j < connectedOuterGridPoints.size(); ++j)
			{
				if (j < trunkGateways && i + 1 == j) { continue; }
				const int startNodeId = connectedOuterGridPoints[i];
				const int goalNodeId = connectedOuterGridPoints[j];
				const Array<int> edgePath = findGridPathTurnPenalty(
					network, startNodeId, goalNodeId, gridGraph, GenerationSettings::get().districtRoads_turnPenalty);
				for (const int edgeId : edgePath)
				{
					arterialGridEdges.insert(edgeId);
				}
			}
		}

		HashSet<int> widenedRows, widenedColumns;
		for (int row=0;row<rows;++row)
		{
			for (int col=0;col<n;++col)
			{
				if (col+1<n && arterialGridEdges.contains(findEdgeBetweenNodes(network,nodeIds[{col,row}],nodeIds[{col+1,row}]))) { widenedRows.insert(row); }
				if (row+1<rows && arterialGridEdges.contains(findEdgeBetweenNodes(network,nodeIds[{col,row}],nodeIds[{col,row+1}]))) { widenedColumns.insert(col); }
			}
		}
		for (int row=0;row<rows;++row)
		{
			for (int col=0;col<n;++col)
			{
				const auto widen = [&](int a,int b,bool perimeter)
				{
					const int edgeId=findEdgeBetweenNodes(network,a,b);
					if (auto* edge=network.getEdge(edgeId))
					{
						if (!perimeter && !trunkStreets.contains(edgeId)) { GeneratedStreet::apply(*edge,GeneratedStreet::describe(plan.scale==2 ? GeneratedStreet::Role::Regional
						: (plan.scale!=0 || Max(halfExtent.x,halfExtent.y)<=GenerationSettings::get().districtRoads_mainArterialTownSize ? GeneratedStreet::Role::Collector : GeneratedStreet::Role::MainArterial))); }
						newlyAddedArterials << edgeId;
					}
				};
				if (col+1<n && widenedRows.contains(row)) { widen(nodeIds[{col,row}],nodeIds[{col+1,row}],row==0 || row==rows-1); }
				if (row+1<rows && widenedColumns.contains(col)) { widen(nodeIds[{col,row}],nodeIds[{col,row+1}],col==0 || col==n-1); }
			}
		}

		if (useMosaic)
		{
			// Collector segments split by inherited diagonals still belong to the eligible backbone.
			for (const auto& edge : network.edges())
			{
				if (edge.id<firstUrbanEdge || edge.roadType!=RoadType::Arterial) { continue; }
				const auto inside=[&](int id)
				{
					const auto* node=network.getNode(id); if (!node) { return false; }
					const Vec2 delta{node->position.x-settlement.center.x,node->position.z-settlement.center.y};
					return insideOutline({delta.dot(axisX),delta.dot(axisZ)});
				};
				if (inside(edge.nodeA) && inside(edge.nodeB) && !newlyAddedArterials.contains(edge.id)) { newlyAddedArterials << edge.id; }
			}
		}
		// Keep each original route ordered; neighboring branches do not inherit it.
		restoreClippedRoutes(network,clippedRoutes,newlyAddedArterials);

		// Split deep blocks with a 4.4 m access lane. Shared midpoints preserve topology.
		HashTable<int64,int> midpoints;
		const auto midpointKey = [](int a,int b) { return static_cast<int64>(Min(a,b))*0x100000000LL+Max(a,b); };
		const auto hasSide = [&](int a,int b) { return a>=0 && b>=0 && (midpoints.contains(midpointKey(a,b)) || findEdgeBetweenNodes(network,a,b)>=0); };
		const auto midpoint = [&](int a,int b)
		{
			const int64 key=midpointKey(a,b);
			if (midpoints.contains(key)) { return midpoints[key]; }
			const int id=network.splitEdgeAtParameter(findEdgeBetweenNodes(network,a,b),.5f);
			midpoints[key]=id; return id;
		};
		int alleyCount=0;
		for (int row=0;row+1<rows;++row)
		{
			for (int col=0;col+1<n;++col)
			{
				const float width=coordsX[col+1]-coordsX[col],depth=coordsZ[row+1]-coordsZ[row];
				const Vec2 blockCenter{(coordsX[col]+coordsX[col+1])*.5,(coordsZ[row]+coordsZ[row+1])*.5};
				const bool denseCity=plan.scale==0 && plan.origin!=UrbanMorphology::Origin::Planned
					&& plan.origin!=UrbanMorphology::Origin::Industrial && plan.origin!=UrbanMorphology::Origin::Rural
					&& UrbanMorphology::downtownIntensity(plan,blockCenter)>=.5;
				const double minimumLength=denseCity ? GenerationSettings::get().urbanFabric_downtownAlleyMinimumBlockLength
					: GenerationSettings::get().districtRoads_alleyMinimumBlockLength;
				const double minimumDepth=denseCity ? GenerationSettings::get().urbanFabric_downtownAlleyMinimumBlockDepth
					: GenerationSettings::get().districtRoads_alleyMinimumBlockDepth;
				if (plan.origin==UrbanMorphology::Origin::Planned || Max(width,depth)<minimumLength || Min(width,depth)<minimumDepth) { continue; }
				const int a=nodeIds[{col,row}],b=nodeIds[{col+1,row}],c=nodeIds[{col+1,row+1}],d=nodeIds[{col,row+1}];
				if (!hasSide(a,b) || !hasSide(b,c) || !hasSide(c,d) || !hasSide(d,a)) { continue; }
				const bool alongZ=width>=depth;
				const Vec2 start=alongZ ? Vec2{(coordsX[col]+coordsX[col+1])*.5,coordsZ[row]} : Vec2{coordsX[col],(coordsZ[row]+coordsZ[row+1])*.5};
				const Vec2 end=alongZ ? Vec2{start.x,coordsZ[row+1]} : Vec2{coordsX[col+1],start.y};
				if (!UrbanMorphology::allowStreet(plan,start,end)) { continue; }
				const int startId=alongZ ? midpoint(a,b) : midpoint(a,d),endId=alongZ ? midpoint(d,c) : midpoint(b,c);
				if (startId<0 || endId<0) { continue; }
				const Vec3 from=network.getNode(startId)->position,to=network.getNode(endId)->position;
				if (const auto id=network.addEdge(startId,endId,from+(to-from)/3,to-(to-from)/3,RoadType::LocalRoad,2))
				{
					auto profile=GeneratedStreet::describe(GeneratedStreet::Role::FarmAccess); profile.laneWidth=GenerationSettings::get().districtRoads_alleyLaneWidth; profile.shoulder=GenerationSettings::get().districtRoads_alleyShoulderWidth;
					GeneratedStreet::apply(*network.getEdge(*id),profile);
					++alleyCount;
				}
			}
		}
		if (plan.origin!=UrbanMorphology::Origin::Planned) { SettlementFringe::generate(settlement,world,network); }
		NewTownLayout::finish(settlement,network,&world);
		if (plan.scale==0)
		{
			HashSet<int> wide,reviewed;
			for (const auto& edge:network.edges())
			{
				if (edge.id<0 || edge.designGrade || edge.lanes.size()<4) { continue; }
				const auto* a=network.getNode(edge.nodeA);
				const auto* b=network.getNode(edge.nodeB);
				if (!a || !b) { continue; }
				const Vec2 edgeMidpoint{(a->position.x+b->position.x)*.5-settlement.center.x,
					(a->position.z+b->position.z)*.5-settlement.center.y};
				if (Abs(edgeMidpoint.dot(axisX))<halfExtent.x+250 && Abs(edgeMidpoint.dot(axisZ))<halfExtent.y+250) { wide.insert(edge.id); }
			}
			int shortRuns=0,downgraded=0;
			for (const int seedEdge:wide)
			{
				if (reviewed.contains(seedEdge)) { continue; }
				Array<int> component{seedEdge};
				reviewed.insert(seedEdge);
				double length=0;
				for (size_t cursor=0;cursor<component.size();++cursor)
				{
					const auto* edge=network.getEdge(component[cursor]);
					if (!edge) { continue; }
					if (const auto curve=network.getBezier(edge->id)) { length+=curve->totalLength; }
					for (const int nodeId:{edge->nodeA,edge->nodeB})
					{
						const auto* node=network.getNode(nodeId);
						if (!node) { continue; }
						for (const auto& attachment:node->attachments)
						{
							if (!wide.contains(attachment.edgeId) || reviewed.contains(attachment.edgeId)) { continue; }
							reviewed.insert(attachment.edgeId);
							component << attachment.edgeId;
						}
					}
				}
				if (length>=240) { continue; }
				++shortRuns;
				for (const int id:component)
				{
					const auto* road = network.getEdge(id);
					if (road && road->routeIds.any([&](int routeId)
						{
							const auto* route = network.getRoute(routeId);
							return route && isThroughRoute(*route);
						})) { continue; }
					if (auto* edge=network.getEdge(id))
					{
						GeneratedStreet::apply(*edge,GeneratedStreet::describe(GeneratedStreet::Role::Local));
						++downgraded;
					}
				}
			}
			DBG_LOG(U"[ShortArterialReview] town={} shortRuns={} downgraded={}"_fmt(settlementIndex,shortRuns,downgraded));
		}
		trimUnservedBlocks(settlement,network,false);
		DBG_LOG(U"[BlockAlleys] town={} alleys={}"_fmt(settlementIndex,alleyCount));
		DBG_LOG(U"[SettlementPlan] index={} origin={} scale={} extent=({}, {}) nodes={} entrances={} connected={} station={}"_fmt(
			settlementIndex,UrbanMorphology::originName(plan.origin),plan.scale,halfExtent.x,halfExtent.y,n*rows,arterialWorkNodes.size(),connectedOuterGridPoints.size(),plan.station.has_value()));
	}

	HashSet<int> subdivideDeepBlocks(Array<MapGenerator::Settlement>& settlements, const World& world,
		RoadNetwork& network, const TrainNetwork& railway)
	{
		// 両側に1列ずつ宅地（奥行き約32m）を取っても内側に空地が残る深さから分割する。
		constexpr double kMinimumDepth = 84, kMinimumLength = 60, kMaximumLength = 420;
		constexpr double kEndClearance = 9, kHalfWidth = 2.6, kMaximumGrade = .12, kEndpointSnap = 9;
		constexpr int kPasses = 3;
		const Stopwatch timer{StartImmediately::Yes};
		HashSet<int> lanesAdded;
		int added = 0, rejectedCrossing = 0, rejectedTerrain = 0, rejectedEdge = 0;
		Array<Vec2> stations;
		for (const auto& station : railway.nodes())
		{
			// ロータリーがない駅や、まだ改札口が確定していない駅にも商業街区はできる。
			if (!station.isValid() || !station.isPassengerStation()) { continue; }
			stations << station.entrance.value_or(station.position).xz();
		}
		// 端点の接続先を探すため、道路の制御点の外接矩形を64m格子へ登録する。分割・追加した道路はその都度登録する。
		constexpr double kEdgeBucket = 64, kSearchMargin = 40;
		HashTable<Point, Array<int>> edgeBuckets;
		const auto bucketOf = [&](double x, double z) { return Point{static_cast<int>(Floor(x / kEdgeBucket)), static_cast<int>(Floor(z / kEdgeBucket))}; };
		const auto indexEdge = [&](int id)
		{
			const auto* edge = network.getEdge(id);
			if (!edge || edge->id < 0 || edge->useElevation || edge->tunnel) { return; }
			const auto curve = network.getBezier(id); if (!curve) { return; }
			double left = Math::Inf, right = -Math::Inf, top = Math::Inf, bottom = -Math::Inf;
			for (const Vec3 p : {curve->p0, curve->p1, curve->p2, curve->p3}) { left = Min(left, p.x); right = Max(right, p.x); top = Min(top, p.z); bottom = Max(bottom, p.z); }
			const Point low = bucketOf(left, top), high = bucketOf(right, bottom);
			for (int z = low.y; z <= high.y; ++z) for (int x = low.x; x <= high.x; ++x) { edgeBuckets[{x, z}] << id; }
		};
		for (const auto& edge : network.edges()) { indexEdge(edge.id); }
		const auto indexNode = [&](int nodeId)
		{
			if (const auto* node = network.getNode(nodeId)) { for (const auto& attachment : node->attachments) { indexEdge(attachment.edgeId); } }
		};
		const auto nearestOnEdges = [&](Vec2 point, int& edgeId, float& parameter)
		{
			double best = Math::Inf; edgeId = -1;
			HashSet<int> visited;
			const Point low = bucketOf(point.x - kSearchMargin, point.y - kSearchMargin), high = bucketOf(point.x + kSearchMargin, point.y + kSearchMargin);
			for (int z = low.y; z <= high.y; ++z) for (int x = low.x; x <= high.x; ++x)
			{
				const auto found = edgeBuckets.find({x, z}); if (found == edgeBuckets.end()) { continue; }
				for (const int id : found->second)
				{
					if (!visited.insert(id).second) { continue; }
					// 分割で消えた道路は取得できないか id が -1 になる。
					const auto* edge = network.getEdge(id); if (!edge || edge->id != id) { continue; }
					const auto curve = network.getBezier(id); if (!curve) { continue; }
					constexpr int kSamples = 48;
					for (int i = 0; i <= kSamples; ++i)
					{
						const float t = static_cast<float>(i) / kSamples; const Vec3 p = curve->evaluate(t);
						const double distance = Vec2{p.x, p.z}.distanceFrom(point);
						if (distance < best) { best = distance; edgeId = id; parameter = t; }
					}
				}
			}
			return best;
		};
		double collectMs = 0, attachMs = 0;
		const auto attachLanes=[&](const Array<Lane>& lanes,bool station)
		{
			int passAdded = 0;
			const Stopwatch attachTimer{StartImmediately::Yes};
			for (const auto& lane : lanes)
			{
				// 端点を既存の街路へつなぐ。交差点の近くでは新しい節点を作らず既存の節点を使う。
				const auto attach = [&](Vec2 point) -> int
				{
					int edgeId = -1; float parameter = 0;
					if (nearestOnEdges(point, edgeId, parameter) > 3) { return -1; }
					const auto* edge = network.getEdge(edgeId);
					for (const int nodeId : {edge->nodeA, edge->nodeB})
					{
						const Vec3 node = network.getNode(nodeId)->position;
						if (Vec2{node.x, node.z}.distanceFrom(point) < kEndpointSnap) { return nodeId; }
					}
					const int split = network.splitEdgeAtParameter(edgeId, parameter);
					indexNode(split);
					return split;
				};
				const int a = attach(lane.from), b = attach(lane.to);
				if (a < 0 || b < 0 || a == b) { ++rejectedEdge; continue; }
				const auto connect=[&](int from,int to)
				{
					const Vec3 start = network.getNode(from)->position, end = network.getNode(to)->position;
					if (const auto id = network.addEdge(from, to, start + (end - start) / 3, end - (end - start) / 3, RoadType::LocalRoad, 2))
					{
						auto profile = GeneratedStreet::describe(GeneratedStreet::Role::FarmAccess);
						profile.laneWidth = GenerationSettings::get().districtRoads_alleyLaneWidth; profile.shoulder = GenerationSettings::get().districtRoads_alleyShoulderWidth;
						GeneratedStreet::apply(*network.getEdge(*id), profile);
						// 道路の後処理は済んでいるので、ここで供用中にする。
						network.getEdge(*id)->edgeState = EdgeState::Open;
						if (station) { DBG_LOG(U"[StationBackstreet] edge={} from={} to={}"_fmt(*id,start,end)); }
						lanesAdded.insert(*id);
						indexEdge(*id);
						++passAdded;
					}
				};
				int previous=a;
				for (const Vec2 p : lane.bends)
				{
					const int turn=network.addNode({p.x,world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y)),p.y},NodeType::Joint);
					connect(previous,turn);
					previous=turn;
				}
				connect(previous,b);
			}
			attachMs += attachTimer.msF();
			added += passAdded;
			return passAdded;
		};
		for (int pass=0; pass<kPasses; ++pass)
		{
			const Stopwatch passTimer{StartImmediately::Yes};
			ParcelRoadIndex occupied{network, true}; occupied.addRailway(railway,&world);
			Array<Lane> lanes;
			const auto blocks=StreetBlocks::collect(network);
			collectMs += passTimer.msF();
			for (const auto& block : blocks)
			{
				const MapGenerator::Settlement* town = nullptr;
				for (const auto& candidate : settlements)
				{
					if (candidate.plan.origin == UrbanMorphology::Origin::Planned) { continue; }
					const Vec2 delta = block.center - candidate.center;
					const Vec2 local{delta.dot(candidate.gridAxisX), delta.dot(candidate.gridAxisZ)};
					if (UrbanMorphology::inCore(candidate.plan, local)) { town = &candidate; break; }
				}
				if (!town) { continue; }
				double uMin = Math::Inf, uMax = -Math::Inf, vMin = Math::Inf, vMax = -Math::Inf;
				for (const Vec2 point : block.outline)
				{
					const Vec2 delta = point - block.center;
					uMin = Min(uMin, delta.dot(town->gridAxisX)); uMax = Max(uMax, delta.dot(town->gridAxisX));
					vMin = Min(vMin, delta.dot(town->gridAxisZ)); vMax = Max(vMax, delta.dot(town->gridAxisZ));
				}
				const bool alongX = uMax - uMin >= vMax - vMin;
				const double length = alongX ? uMax - uMin : vMax - vMin, depth = alongX ? vMax - vMin : uMax - uMin;
				if (depth < kMinimumDepth || length < kMinimumLength) { continue; }
				// 大規模施設が収まる一街区を後から路地で分断しない。極端に広い空白には引き続き道を通す。
				if (town->plan.structure != UrbanStructure::Type::None)
				{
					const Vec2 delta = block.center - town->center;
					const Vec2 local{delta.dot(town->gridAxisX), delta.dot(town->gridAxisZ)};
					if (UrbanMorphology::isReservedGreen(town->plan, local) || UrbanMorphology::inIndustry(town->plan, local)
						|| (depth >= 98 && length <= 195 && UrbanStructure::intensity(town->plan, local) < .58)) { continue; }
				}
				// 長辺と平行に短辺方向の中央を通す。鉄道や川が街区を横切る場合は、ずらした位置や直交方向も試す。
				const Vec2 longAxis = alongX ? town->gridAxisX : town->gridAxisZ, shortAxis = alongX ? town->gridAxisZ : town->gridAxisX;
				const double shortMin = alongX ? vMin : uMin, shortMax = alongX ? vMax : uMax, longMin = alongX ? uMin : vMin, longMax = alongX ? uMax : vMax;
				struct Candidate { Vec2 major, minor, origin; };
				Array<Candidate> candidates;
				for (const double fraction : {.5, .34, .66, .25, .75}) { candidates << Candidate{longAxis, shortAxis, block.center + shortAxis * Math::Lerp(shortMin, shortMax, fraction)}; }
				if (length >= kMinimumDepth * 2) { for (const double fraction : {.5, .34, .66}) { candidates << Candidate{shortAxis, longAxis, block.center + longAxis * Math::Lerp(longMin, longMax, fraction)}; } }
				Optional<Lane> chosen;
				bool anyCrossing = false, anyTerrain = false;
				for (const auto& candidate : candidates)
				{
					const Vec2 major = candidate.major, minor = candidate.minor, origin = candidate.origin;
					Optional<double> before, after;
					for (size_t i = 0; i < block.outline.size(); ++i)
					{
						const Vec2 a = block.outline[i], b = block.outline[(i + 1) % block.outline.size()];
						const double da = (a - origin).dot(minor), db = (b - origin).dot(minor);
						if ((da > 0) == (db > 0) || Abs(da - db) < 1e-9) { continue; }
						const double t = (a.lerp(b, da / (da - db)) - origin).dot(major);
						if (t < 0 && (!before || t > *before)) { before = t; }
						if (t >= 0 && (!after || t < *after)) { after = t; }
					}
					if (!before || !after || *after - *before < kMinimumLength || *after - *before > kMaximumLength) { continue; }
					const Vec2 from = origin + major * *before, to = origin + major * *after;
					// 両端の接続部を除いた路地の本体が、他の道路・鉄道・駅用地と重ならないこと。
					bool crossing = false;
					const double span = from.distanceFrom(to);
					for (double distance = kEndClearance; distance + kEndClearance < span && !crossing; distance += 16)
					{
						const Vec2 a = from + major * distance, b = from + major * Min(span - kEndClearance, distance + 16);
						crossing = occupied.overlaps(ParcelGeometry::Quad{a - minor * kHalfWidth, b - minor * kHalfWidth, b + minor * kHalfWidth, a + minor * kHalfWidth});
					}
					if (crossing) { anyCrossing = true; continue; }
					bool terrain = true; double previous = world.sampleHeight(static_cast<float>(from.x), static_cast<float>(from.y));
					for (double distance = 8; distance <= span && terrain; distance += 8)
					{
						const Vec2 point = from + major * Min(distance, span);
						const double height = world.sampleHeight(static_cast<float>(point.x), static_cast<float>(point.y));
						terrain = Abs(height - previous) / 8 <= kMaximumGrade && height > world.waterPlanningHeight(point.x, point.y) + 1;
						previous = height;
					}
					if (!terrain) { anyTerrain = true; continue; }
					chosen = Lane{from, to};
					break;
				}
				if (!chosen) { rejectedCrossing += anyCrossing; rejectedTerrain += anyTerrain && !anyCrossing; continue; }
				const Vec2 from = chosen->from, to = chosen->to;
				lanes << Lane{from, to};
			}
			if (!attachLanes(lanes,false)) { break; }
		}
		// 通常の分割が終わった後に、駅と広場で途切れた街路や、斜めの街区を補完する。
		// 一度目の補完で生まれた通りに、駅裏の行き止まりから接続できる場合がある。
		for (int pass=0;pass<2 && !stations.isEmpty();++pass)
		{
			const Stopwatch passTimer{StartImmediately::Yes};
			ParcelRoadIndex occupied{network,true};
			occupied.addRailway(railway,&world);
			Array<Lane> lanes;
			for (const Vec2 station : stations)
			{
				for (const auto& town : settlements)
				{
					if (town.plan.origin==UrbanMorphology::Origin::Planned) { continue; }
					const Vec2 delta=station-town.center;
					if (!UrbanMorphology::inCore(town.plan,{delta.dot(town.gridAxisX),delta.dot(town.gridAxisZ)})) { continue; }
					stationBackstreets(lanes,station,town,occupied,world,network,kEndpointSnap,pass==0);
					break;
				}
			}
			collectMs+=passTimer.msF();
			if (!attachLanes(lanes,true)) { break; }
		}
		for (auto& town : settlements) { trimUnservedBlocks(town,network,true); }
		DBG_LOG(U"[DeepBlockLanes] added={} rejectedCrossing={} rejectedTerrain={} rejectedEdge={} ms={:.0f} collectMs={:.0f} attachMs={:.0f}"_fmt(added, rejectedCrossing, rejectedTerrain, rejectedEdge, timer.msF(), collectMs, attachMs));
		return lanesAdded;
	}

	HashSet<int> addPlazaStreets(const World& world, RoadNetwork& network, TrainNetwork& railway)
	{
		constexpr double kReach = 170, kSearchRadius = 320, kGap = .6, kMaximumGrade = .10, kEndpointSnap = 10, kMinimumCrossing = .35;
		const auto profile = GeneratedStreet::describe(GeneratedStreet::Role::ResidentialWalkways);
		// 側溝と縁石を含む実際の道路断面で、広場から歩道端までの余白を測る。
		RoadEdge street;
		GeneratedStreet::apply(street,profile);
		const double halfWidth = street.totalWidth() * .5;
		HashSet<int> added;
		Array<int> stations;
		for (const auto& node : railway.nodes())
		{
			if (node.isPassengerStation() && node.forecourt) { stations << node.id; }
		}
		if (stations.isEmpty()) { return added; }
		ParcelRoadIndex occupied{network, true, true, &world};
		for (const int id : stations)
		{
			const auto frame = RailwaySite::stationFrame(railway, id); if (!frame) { continue; }
			auto& site = *railway.getNode(id)->forecourt;
			const auto footprint = RailwaySite::forecourtFootprint(*frame, site);
			// 広場の線路と反対側の辺に平行な、通りの中心線。
			const Vec2 along{frame->along.x, frame->along.z}, right{frame->right.x, frame->right.z};
			const Vec2 frontage = (footprint[0] + footprint[3]) * .5;
			const bool rotary = RailwaySite::hasTransitCircle(site);
			if (!rotary)
			{
				// 歩行者広場が街路から通り一本分も離れていなければ、今の接続を残す。
				const Vec2 toCurb = site.streetAccess.xz() - frontage;
				const double x = toCurb.dot(right), z = toCurb.dot(along);
				if (Square(x - Clamp(x,0.,site.size.x)) + Square(z - Clamp(z,-site.size.y*.5,site.size.y*.5)) < Square(2*halfWidth)) { continue; }
			}
			// 広場のすぐ脇を別の道が横切るときは、店1軒ぶんまで離して試す。
			for (const double shift : {0.0, 8.0, 16.0, 24.0})
			{
				if (!rotary && shift > 8.) { break; }
				const Vec2 middle = frontage - right * (halfWidth + kGap + shift);
				struct End { int edgeId = -1; float parameter = 0; Vec2 point{}; double distance = Math::Inf; };
				std::array<End, 2> ends;
				double accessDistance=Math::Inf;
				for (const auto& edge : network.edges())
				{
					if (edge.id < 0 || !edge.hasRoadLanes() || edge.useElevation || edge.tunnel || edge.roadType == RoadType::Expressway) { continue; }
					const Vec3 a = network.getNode(edge.nodeA)->position, b = network.getNode(edge.nodeB)->position;
					if (Min(middle.distanceFrom({a.x, a.z}), middle.distanceFrom({b.x, b.z})) > kSearchRadius) { continue; }
					const auto curve = network.getBezier(edge.id); if (!curve || curve->totalLength < 1) { continue; }
					const int samples = Max(4, static_cast<int>(Ceil(curve->totalLength / 4)));
					Vec3 previous = curve->evaluate(0);
					for (int i = 1; i <= samples; ++i)
					{
						const Vec3 next = curve->evaluate(static_cast<float>(i) / samples);
						const Vec2 from = Vec2{previous.x, previous.z} - middle, to = Vec2{next.x, next.z} - middle;
						previous = next;
						// 外周の中央から線路と反対側へ伸ばした線で最初に当たる街路を探す。
						const double za=from.dot(along),zb=to.dot(along);
						if (shift==0 && StationAccess::isStreet(edge) && za*zb<=0 && Abs(za-zb)>.65*from.distanceFrom(to))
						{
							const double t=za/(za-zb);
							const double crossing=halfWidth+kGap-from.lerp(to,t).dot(right);
							const auto span=edge.structuralSpanAt(static_cast<float>((i-1+t)/samples));
							const double shoulder=Max(Abs(span.first),Abs(span.second));
							if (crossing>=shoulder-.5 && crossing-shoulder<=24)
							{
								accessDistance=Min(accessDistance,Max(.2,crossing-shoulder+.6));
							}
						}
						const double before = from.dot(right), after = to.dot(right);
						if ((before > 0) == (after > 0) || Abs(after - before) < kMinimumCrossing * from.distanceFrom(to)) { continue; }
						const double t = before / (before - after); const Vec2 hit = from.lerp(to, t);
						const double z = hit.dot(along); auto& end = ends[z > 0 ? 1 : 0];
						if (Abs(z) < end.distance) { end = End{edge.id, static_cast<float>((i - 1 + t) / samples), middle + hit, Abs(z)}; }
					}
				}
				if (accessDistance<Math::Inf)
				{
					const auto ground=[&](Vec2 p){ return world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y)); };
					bool clear=true;
					Vec2 previous=frontage;
					for (double d=2.;d<accessDistance+2.;d+=2.)
					{
						const Vec2 point=frontage-right*Min(d,accessDistance);
						const double height=ground(point);
						if (Abs(height-ground(previous))>kMaximumGrade*previous.distanceFrom(point)+.02 ||
							height<=world.waterPlanningHeight(point.x,point.y)+1.) { clear=false; break; }
						previous=point;
					}
					if (clear)
					{
						const Vec2 access=frontage-right*accessDistance;
						site.streetAccess={access.x,ground(access),access.y};
						DBG_LOG(U"[PlazaStreet] station={} existing=true approach={:.1f}"_fmt(railway.getNode(id)->name,accessDistance));
						break;
					}
				}
				const auto reject = [&](StringView reason) { DBG_LOG(U"[PlazaStreet] station={} shift={} rejected={} ends={:.0f},{:.0f}"_fmt(railway.getNode(id)->name, shift, reason, ends[0].distance, ends[1].distance)); };
				if (ends[0].distance > kReach || ends[1].distance > kReach || ends[0].edgeId == ends[1].edgeId) { reject(U"no-street"); continue; }
				// 広場をつくるときに途中で切れた道があれば、行き止まりにせず、その先端を通りの途中につなぐ。
				Optional<int> spur; double spurOffset = 0;
				for (const auto& node : network.nodes())
				{
					if (node.id < 0 || node.attachments.size() != 1) { continue; }
					const Vec2 delta = Vec2{node.position.x, node.position.z} - middle;
					if (Abs(delta.dot(right) + 7) > 9 || delta.dot(along) < -ends[0].distance + 16 || delta.dot(along) > ends[1].distance - 16) { continue; }
					spur = node.id; spurOffset = ends[0].distance + delta.dot(along);
				}
				// 既存の交差点へ寄せてから、実際の中心線と両側の歩道で広場・鉄道・堤防との間隔を調べる。
				std::array<int, 2> nodes{-1, -1};
				bool clear = true;
				for (size_t side = 0; side < ends.size(); ++side)
				{
					auto& end = ends[side];
					const auto* edge = network.getEdge(end.edgeId);
					if (!StationAccess::isStreet(*edge)) { clear = false; break; }
					double nearest = Square(kEndpointSnap);
					for (const int nodeId : {edge->nodeA, edge->nodeB})
					{
						const double distance = network.getNode(nodeId)->position.xz().distanceFromSq(end.point);
						if (distance < nearest) { nodes[side] = nodeId; nearest = distance; }
					}
					if (nodes[side] >= 0) { end.point = network.getNode(nodes[side])->position.xz(); }
				}
				const Vec2 span = ends[1].point - ends[0].point;
				const double length = span.length();
				if (!clear || span.dot(along) < site.size.y + 8.) { reject(U"short-or-restricted"); continue; }
				const Vec2 axis = span / length, normal{axis.y,-axis.x};
				if (!rotary)
				{
					if (spur || (ends[0].point - frontage).dot(along) > -site.size.y * .5
						|| (ends[1].point - frontage).dot(along) < site.size.y * .5) { reject(U"partial-frontage"); continue; }
					for (size_t side = 0; side < nodes.size(); ++side)
					{
						if (nodes[side] >= 0 && !availableArm(network,nodes[side],side == 0 ? axis : -axis)) { clear = false; }
					}
					if (!clear) { reject(U"junction"); continue; }
				}
				const Vec2 shoulder = normal * halfWidth;
				const auto ribbon = [&](Vec2 a, Vec2 b) { return ParcelGeometry::Quad{a - shoulder,b - shoulder,b + shoulder,a + shoulder}; };
				if (ParcelGeometry::overlaps(footprint,ribbon(ends[0].point,ends[1].point))) { reject(U"plaza"); continue; }
				for (double distance = 12; distance + 12 < length && clear; distance += 4)
				{
					const Vec2 a = ends[0].point + axis * distance, b = ends[0].point + axis * Min(length - 12.,distance + 4.);
					clear = (spur && Abs(distance + 2 - spurOffset) < 14) || !occupied.overlaps(ribbon(a,b));
				}
				if (!clear) { reject(U"occupied"); continue; }
				const int steps = static_cast<int>(Ceil(length / 5.));
				for (const double offset : {-halfWidth,0.,halfWidth})
				{
					double previous = 0;
					for (int step = 0; step <= steps && clear; ++step)
					{
						const Vec2 point = ends[0].point + axis * (length * step / steps) + normal * offset;
						const double height = world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y));
						clear = (step == 0 || Abs(height - previous) <= kMaximumGrade * length / steps)
							&& height > world.waterPlanningHeight(point.x,point.y) + 1 && !std::isfinite(world.rivers().leveeRoadFloor(point));
						previous = height;
					}
				}
				if (!clear) { reject(U"terrain"); continue; }
				for (size_t side = 0; side < nodes.size(); ++side)
				{
					if (nodes[side] < 0) { nodes[side] = network.splitEdgeAtParameter(ends[side].edgeId, ends[side].parameter); }
				}
				if (nodes[0] < 0 || nodes[1] < 0 || nodes[0] == nodes[1]) { reject(U"attach"); continue; }
				const size_t beforeCount = added.size();
				Array<int> stops{nodes[0]};
				if (spur) { stops << *spur; }
				stops << nodes[1];
				for (size_t i = 0; i + 1 < stops.size(); ++i)
				{
					const Vec3 start = network.getNode(stops[i])->position, end = network.getNode(stops[i + 1])->position;
					const auto lane = network.addEdge(stops[i], stops[i + 1], start + (end - start) / 3, end - (end - start) / 3, RoadType::LocalRoad, 2);
					if (!lane) { continue; }
					GeneratedStreet::apply(*network.getEdge(*lane), profile);
					network.getEdge(*lane)->edgeState = EdgeState::Open;
					added.insert(*lane);
					const auto path = network.getBezier(*lane);
					if (path) { ParcelRoadGeometry::forEachRibbon(*network.getEdge(*lane),*path,[&](const auto& quad) { occupied.add(quad); }); }
				}
				if (added.size() - beforeCount != stops.size() - 1) { reject(U"connect"); continue; }
				// 新しい道路の歩道内に着地させる。交差点へ寄せた結果、通りが斜めになる場合もある。
				const Vec2 access = !spur ? frontage - normal * ((frontage - ends[0].point).dot(normal) - halfWidth + .5)
					: frontage - right * (kGap + shift + .5);
				site.streetAccess = Vec3{access.x, world.sampleHeight(static_cast<float>(access.x), static_cast<float>(access.y)), access.y};
				DBG_LOG(U"[PlazaStreet] station={} shift={} spur={} length={:.0f}"_fmt(railway.getNode(id)->name, shift, spur.has_value(), length));
				break;
			}
		}
		return added;
	}

	void generateCastleTown(uint64 seed,int index,MapGenerator::Settlement& settlement,const KaidoSegment& kaido,const World& world,RoadNetwork& network)
	{
		generateSettlement(seed,index,settlement,kaido,world,network);
	}

	void straightenCastleTownRoads(
		const Array<MapGenerator::Settlement>& settlements,
		const World& world,
		RoadNetwork& network)
	{
		const Array<CastleTownFrame> frames = buildCastleTownFrames(settlements, network);
		if (frames.isEmpty()) return;

		Array<int> targetEdgeIds;
		targetEdgeIds.reserve(network.edges().size());

		for (const auto& edge : network.edges())
		{
			if (edge.id < 0 || edge.designGrade) continue;
			const RoadNode* nodeA = network.getNode(edge.nodeA);
			const RoadNode* nodeB = network.getNode(edge.nodeB);
			if (!nodeA || !nodeB) continue;

			const Vec2 a{ nodeA->position.x, nodeA->position.z };
			const Vec2 b{ nodeB->position.x, nodeB->position.z };
			for (const auto& frame : frames)
			{
				const Vec2 delta = b - a;
				const Vec2 localA = a-frame.center, localB = b-frame.center;
				const bool inside = Abs(localA.dot(frame.axisX))<=frame.halfExtent.x+0.1 && Abs(localA.dot(frame.axisZ))<=frame.halfExtent.y+0.1
					&& Abs(localB.dot(frame.axisX))<=frame.halfExtent.x+0.1 && Abs(localB.dot(frame.axisZ))<=frame.halfExtent.y+0.1;
				if (inside && Min(Abs(delta.dot(frame.axisX)),Abs(delta.dot(frame.axisZ))) < 0.01)
				{
					targetEdgeIds << edge.id;
					break;
				}
			}
		}

		{
			int localCount = 0;
			for (const int eid : targetEdgeIds)
			{
				const RoadEdge* e = network.getEdge(eid);
				if (e && e->roadType == RoadType::LocalRoad) ++localCount;
			}
			DebugLog::print(U"[straighten] target={} (LocalRoad={})"_fmt(targetEdgeIds.size(), localCount));
			if (!frames.isEmpty())
				DebugLog::print(U"[straighten] frame axisX=({:.3f},{:.3f})"_fmt(frames[0].axisX.x, frames[0].axisX.y));
		}

		for (const int edgeId : targetEdgeIds)
		{
			RoadEdge* edge = network.getEdge(edgeId);
			if (!edge) continue;
			const RoadNode* nodeA = network.getNode(edge->nodeA);
			const RoadNode* nodeB = network.getNode(edge->nodeB);
			if (!nodeA || !nodeB) continue;

			const Vec3 dir = nodeB->position - nodeA->position;
			if (dir.lengthSq() < 1e-8) continue;

			edge->ctrlA = nodeA->position + dir * (1.0 / 3.0);
			edge->ctrlB = nodeA->position + dir * (2.0 / 3.0);
			if (const auto bez = network.getBezier(edgeId))
			{
				edge->length = bez->totalLength;
			}
			network.updateEdgeElevation(edgeId, world);
			network.rebuildNodeConnectivity(edge->nodeA, edge->nodeB);
		}


	}

}
