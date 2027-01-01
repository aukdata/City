#pragma once
#include "GenerationSettings.hpp"
#include "MapGenerator.hpp"
#include "RoadPathfinder.hpp"
#include "TransportClearance.hpp"
#include "RailCostProfile.hpp"
#include "RailThroughService.hpp"
#include "../road/PierLayout.hpp"
#include "UrbanFacilities.hpp"
#include "RoadAlignment.hpp"
#include "../railway/RailTimetable.hpp"
#include "../railway/RailDepotBuilder.hpp"
#include "../debug/DebugLog.hpp"
#include "../sim/ParallelJobs.hpp"

/// @brief 近接駅の接続ごとに複数の地形回廊と縦断施工費を比較して線形を選ぶ。
namespace RailwayAlignment
{
	struct CandidateAudit { int variant; bool profile; double radius; double grade; };
	/// @brief turnarounds は駅の反対端から回り込んだ接続数、sharedStationEnds は反対端が空いているのに 2 本以上の線路が出る駅端の数（通り抜けると折り返す）。
	struct Audit
	{
		Array<CandidateAudit> candidates;
		int turnarounds = 0, sharedStationEnds = 0, reversingJunctions = 0;
		int outsideAttempts = 0; ///< 地図端への実際の線形探索回数
		int roadConflicts = 0, underWater = 0;
		double maximumGrade = 0;
	};
	inline void generate(TrainNetwork& network,World& world,const Array<MapGenerator::Settlement>& towns,RoadNetwork* roads=nullptr, Audit* audit=nullptr)
	{
		if (audit) { *audit = {}; }
		const TransportClearance crossings{roads,world};
		// 縦断の標本間も完成曲線を監査と同じ間隔で調べ、道路や水面を横切る案は敷設前に除外する。
		constexpr double kClearanceStep = 6, kRoadTolerance = .1, kSubmergedCover = 8;
		const auto conflictsAt = [&](Vec3 point)
		{
			const auto crossing = crossings.interval({point.x, point.z});
			const double ground = world.sampleHeight(static_cast<float>(point.x), static_cast<float>(point.z));
			const double water = world.waterPlanningHeight(point.x, point.z);
			return std::pair{point.y < crossing.second - kRoadTolerance && point.y > crossing.first + kRoadTolerance,
				ground < water + 1 && point.y < water && point.y > ground - kSubmergedCover};
		};
		const auto clearOfCrossings = [&](const CubicBezier& curve)
		{
			const int count = Max(2, static_cast<int>(std::ceil(curve.totalLength / kClearanceStep)));
			for (int i = 0; i <= count; ++i)
			{
				const auto [road, water] = conflictsAt(curve.evaluate(static_cast<float>(i) / count));
				if (road || water) { return false; }
			}
			return true;
		};
		network=TrainNetwork{};
		network.bind(roads);
		struct StationCandidate { Vec3 position; String name; StationKind kind; };
		Array<StationCandidate> candidates;
		Array<int> stations; HashTable<int,Vec3> axes; HashTable<int,int> builtStations;
		// Candidate IDs are separate from the live graph. Only feasible corridors create stations.
		const auto buildStation=[&](int candidate)
		{
			if (!builtStations.contains(candidate))
			{
				builtStations[candidate]=network.addStation(candidates[candidate].position,candidates[candidate].name);
				network.getNode(builtStations[candidate])->stationKind=candidates[candidate].kind;
			}
			return builtStations[candidate];
		};
		// 地点の地表と、道路・水面をまたぐかくぐるために空ける高さ。
		const auto clearanceAt=[&](Vec2 position,double margin)
		{
			const auto& settings=GenerationSettings::get();
			RailCostProfile::Sample sample{position,world.sampleHeight(static_cast<float>(position.x),static_cast<float>(position.y))};
			for (int dz=-1;dz<=1;++dz) for (int dx=-1;dx<=1;++dx)
			{
				const Vec2 around=position+Vec2{dx*settings.railway_crossingSideSample,dz*settings.railway_crossingSideSample};
				const double terrain=world.sampleHeight(static_cast<float>(around.x),static_cast<float>(around.y)),water=world.waterPlanningHeight(around.x,around.y);
				const auto corridor=crossings.interval(around,margin);
				sample.roadClearance=Max(sample.roadClearance,corridor.second+settings.railway_crossingExtraClearance);
				sample.underpass=Min(sample.underpass,corridor.first-settings.railway_crossingExtraClearance);
				if (terrain<water+1) { sample.roadClearance=Max(sample.roadClearance,water+settings.railway_waterClearance); sample.underpass=Min(sample.underpass,terrain-settings.railway_waterTunnelCover); }
			}
			return sample;
		};
		const double kPlatformLevel=RailwaySite::kPlatformLength+GenerationSettings::get().railway_platformLevelMargin;
		// 駅の高さは決め打ちにせず、高さごとの費用を比べて選ぶ。own は駅そのもの（広い高架、乗客の上り下り、町への圧迫、改札階）の費用、
		// total は両側の線路を合わせた費用。上限値は設けず、高いほど急に増える費用で低い駅が選ばれるようにする。
		struct StationLevel { double height=0,own=0,total=0; };
		const auto stationCosts=[&](Vec2 point,Vec2 axis,StationKind kind)
		{
			const auto& settings=GenerationSettings::get();
			constexpr double kPlatformStep=10,kLineStep=35;
			std::array<Array<RailCostProfile::Sample>,2> legs; size_t levelCount=0;
			for (size_t side=0;side<legs.size();++side)
			{
				for (double distance=0;distance<=settings.railway_stationApproachLength;)
				{
					const Vec2 position=point+axis*(side==0 ? distance : -distance);
					if (position.x<0 || position.y<0 || position.x>=WORLD_SIZE || position.y>=WORLD_SIZE) { break; }
					const bool platform=distance<=kPlatformLevel;
					auto sample=clearanceAt(position,platform ? kPlatformStep*.5 : settings.railway_crossingMargin);
					sample.minimum=platform ? sample.ground+.5 : sample.ground-settings.railway_maximumTunnelDepth;
					sample.maximum=sample.ground+settings.railway_maximumViaductHeight+(platform ? 30.0 : 0.0);
					legs[side] << sample; levelCount=Max(levelCount,platform ? legs[side].size() : size_t{0});
					distance+=platform ? kPlatformStep : kLineStep;
				}
			}
			const double ground=legs.front().front().ground,demand=kind==StationKind::Terminal ? settings.railway_stationTerminalDemand : 1.0;
			HashTable<int,std::pair<int,double>> lines;
			const auto keyOf=[&](double height) { return static_cast<int>(std::round(height/settings.railway_profileHeightStep)); };
			for (const auto& leg : legs)
			{
				for (const auto& [height,cost] : RailCostProfile::costsByStartHeight(leg,Min(levelCount,leg.size()),none,settings.railway_maximumGrade*.97))
				{
					auto& entry=lines[keyOf(height)]; ++entry.first; entry.second+=cost;
				}
			}
			Array<StationLevel> levels;
			for (const auto& [key,line] : lines)
			{
				if (line.first<2) { continue; }
				const double height=key*settings.railway_profileHeightStep,rise=height-ground;
				const double structure=RailCostProfile::unitCost(rise)*RailwaySite::kPlatformLength*2*settings.railway_stationPlatformScale;
				const double access=demand*(settings.railway_stationClimbCost*Abs(rise)+settings.railway_stationHeightCostSquared*Square(rise));
				// 高架下に改札階を収められない高さでは、線路の上に橋上駅舎を載せる費用がかかる。
				const double overTrack=kind==StationKind::Terminal && rise<settings.railway_stationConcourseHeight ? demand*settings.railway_stationOverTrackCost : 0.0;
				const double own=structure+access+overTrack;
				levels << StationLevel{height,own,own+line.second};
			}
			if (levels.isEmpty())
			{
				const auto required=clearanceAt(point,settings.railway_crossingMargin).roadClearance;
				levels << StationLevel{std::ceil(Max(required,ground+1)/settings.railway_profileHeightStep)*settings.railway_profileHeightStep,0,0};
			}
			levels.sort_by([](const auto& a,const auto& b) { return a.height<b.height; });
			return levels;
		};
		Array<Array<StationLevel>> stationLevels;
		Array<Array<int>> townStations; HashTable<int,int> townOf;
		for (const auto& town : towns)
		{
			townStations.emplace_back();
			const auto positions=UrbanStructure::stationPositions(town.plan);
			for (size_t stationIndex=0;stationIndex<positions.size();++stationIndex)
			{
				const Vec2 local=positions[stationIndex];
				const Vec2 point=town.center+town.gridAxisX*local.x+town.gridAxisZ*local.y;
				const StationKind kind=town.plan.scale==0 && stationIndex==0 ? StationKind::Terminal : StationKind::Local;
				stationLevels << stationCosts(point,town.gridAxisX,kind);
				const double elevation=std::min_element(stationLevels.back().begin(),stationLevels.back().end(),[](const auto& a,const auto& b) { return a.total<b.total; })->height;
				const int id=static_cast<int>(candidates.size());
				candidates << StationCandidate{{point.x,elevation,point.y},stationIndex==0 ? town.name : U"{}第{}地区"_fmt(town.name,stationIndex+1),kind};
				stations << id; axes[id]={town.gridAxisX.x,0,town.gridAxisX.y}; townOf[id]=static_cast<int>(townStations.size()-1); townStations.back() << id;
			}
		}
		if (stations.isEmpty()) { UrbanFacilities::generateSubways(world,network,towns); return; }
		HashSet<int> connected; HashSet<uint64> rejected,strictRejected;
		constexpr int kMaximumStrictAttempts=4; int strictFailures=0; int lines=0,failures=0;
		// 近い順に3駅から通せない駅は、山や海で隔てられた別の地域とみなす。遠い駅からの探索を繰り返して生成を長引かせない。
		constexpr int kMaximumTargetAttempts=3;
		HashTable<int,int> targetFailures;
		const auto pairKey=[](int a,int b) { return (static_cast<uint64>(Min(a,b))<<32)|static_cast<uint32>(Max(a,b)); };
		// 駅の両端（0: 軸の正側、1: 負側）から出ている線路の数。同じ端から 2 本出すと、通り抜ける列車が駅で折り返す（スイッチバック）。
		HashTable<int,std::array<int,2>> endUse;
		const auto facingEnd=[&](int candidate,Vec2 target)
		{
			const Vec3 position=candidates[candidate].position;
			return axes[candidate].x*(target.x-position.x)+axes[candidate].z*(target.y-position.z)>=0 ? 0 : 1;
		};
		const auto usedEnd=[&](int candidate,int side) { return endUse.contains(candidate) ? endUse[candidate][side] : 0; };
		// 回り込みのループは最小半径の円より外を通す。駅構内へ戻る経路は探索で避ける。
		const double kTurnaroundRadius=GenerationSettings::get().railway_minimumRadius*1.6+TransportCrossSection::kTrackSpacing;
		// 駅で折り返さない接続を優先する。面した端が使用済みの駅からの接続は、ループ 1 周分ほど遠いものとして比べる。
		const double kReversalPenalty=Math::Pi*GenerationSettings::get().railway_minimumRadius*2+GenerationSettings::get().railway_stationStraightLead*2;
		int turnarounds=0,reversingJunctions=0,insertions=0;
		// 駅間の線形計画。網へ敷設する前に、途中駅の挿入で計画を差し替えられるようにする。
		struct Plan { int from=-1,to=-1,fromEnd=0,toEnd=0; Array<Vec3> points; bool turnaround=false; int variant=-1; double cost=0; Array<RailCostProfile::Sample> samples; };
		Array<Plan> plans; Array<bool> livePlans;
		bool lastProfileFeasible=false; ///< 直前の計画で、縦断勾配が成立する候補が 1 つでもあったか（平面線形だけの不成立か）
		const auto recordPlan=[&](const Plan& plan,int sign) { endUse[plan.from][plan.fromEnd]+=sign; endUse[plan.to][plan.toEnd]+=sign; };
		// 駅の高さを変え、つながる線路の縦断をすべて引き直す。どれかが成立しなければ none。
		const auto restation=[&](int station,double height) -> Optional<Array<std::pair<size_t,Plan>>>
		{
			Array<std::pair<size_t,Plan>> changed; const Vec2 center{candidates[station].position.x,candidates[station].position.z};
			for (size_t k=0;k<plans.size();++k)
			{
				if (!livePlans[k] || (plans[k].from!=station && plans[k].to!=station)) { continue; }
				auto plan=plans[k];
				for (auto& sample : plan.samples) { if (sample.position.distanceFrom(center)<=kPlatformLevel) { sample.minimum=sample.maximum=height; } }
				const auto profile=RailCostProfile::solve(plan.samples,plan.from==station ? height : plan.points.front().y,plan.to==station ? height : plan.points.back().y,GenerationSettings::get().railway_maximumGrade*.97);
				if (!profile.feasible) { return none; }
				for (size_t i=0;i<plan.points.size();++i) { plan.points[i].y=profile.heights[i]; }
				const auto curves = RoadAlignment::fit(plan.points);
				if (curves.isEmpty() || !curves.all([&](const CubicBezier& curve)
				{
					return RoadAlignment::respectsLimits(curve, RoadType::LocalRoad, TransportMode::Rail) && clearOfCrossings(curve);
				})) { return none; }
				plan.cost=profile.cost; changed << std::pair{k,std::move(plan)};
			}
			return changed;
		};
		const auto setStationHeight=[&](int station,double height,Array<std::pair<size_t,Plan>> changed)
		{
			for (auto& [k,plan] : changed) { plans[k]=std::move(plan); }
			candidates[station].position.y=height;
		};
		// 2 つの候補を fromEnd・toEnd の駅端で結ぶ線形を比較して計画する。成立しなければ none。
		const auto planEnds=[&](int from,int to,int fromEnd,int toEnd,bool turnToTarget=false) -> Optional<Plan>
		{
				const Vec3 start=candidates[from].position,end=candidates[to].position;
				const bool portalEnd=candidates[to].kind==StationKind::Portal;
				const Vec2 delta{end.x-start.x,end.z-start.z};
				const double kStationStraightLead=GenerationSettings::get().railway_stationStraightLead;
				// fromAxis は出発駅から出ていく向き、toAxis は到着駅へ入る向き。
				const Vec3 fromAxis=axes[from]*(fromEnd==0 ? 1.0 : -1.0);
				const Vec3 toAxis=axes[to]*(toEnd==0 ? -1.0 : 1.0);
				const Vec3 startGate=start+fromAxis*kStationStraightLead,endGate=end-toAxis*kStationStraightLead;
				// 相手に背を向けた駅端から出入りするときは、引き上げ線の先で相手の方へ向き直る円弧（ループ）を描いて駅の周りを回り込む。
				// 戻り値は円弧上の標本（引き上げ線の端を除く）と円弧を出る向き。向き直る必要がなければ空。
				const auto turnLead=[&](Vec3 gate,Vec3 axis,Vec3 target)
				{
					Array<Vec3> arc;
					Vec2 position{gate.x,gate.z},heading=Vec2{axis.x,axis.z}.normalized();
					const Vec2 goal{target.x,target.z};
					// 通常は相手に背を向けるときだけ回り込む。turnToTarget では、引き上げ線の端で大きく向きを変える場合も円弧で向き直る。
					if (heading.dot((goal-position).normalized())>=(turnToTarget ? std::cos(Math::ToRadians(30.0)) : 0.0)) { return std::pair{arc,Vec3{heading.x,0,heading.y}}; }
					const double side=heading.x*(goal.y-position.y)-heading.y*(goal.x-position.x)>=0 ? 1.0 : -1.0;
					constexpr double kStep=10;
					const double turn=side*kStep/kTurnaroundRadius,sampleLength=GenerationSettings::get().railway_profileSampleLength;
					double travelled=0,turned=0;
					constexpr double kRetryAngle = 5, kInitialAngle = 30;
					const double alignment = std::cos(Math::ToRadians(turnToTarget ? kRetryAngle : kInitialAngle));
					while (heading.dot((goal-position).normalized()) < alignment && turned < Math::ToRadians(210.0))
					{
						heading=Vec2{heading.x*std::cos(turn)-heading.y*std::sin(turn),heading.x*std::sin(turn)+heading.y*std::cos(turn)};
						position+=heading*kStep; travelled+=kStep; turned+=Abs(turn);
						if (travelled>=sampleLength) { arc << Vec3{position.x,gate.y,position.y}; travelled=0; }
					}
					if (travelled>0) { arc << Vec3{position.x,gate.y,position.y}; }
					// 円弧の先に直線を置き、探索経路の曲線が円弧へ急に折れ込まないようにする。
					for (double run=sampleLength;run<=kStationStraightLead+1;run+=sampleLength) { arc << Vec3{position.x+heading.x*run,gate.y,position.y+heading.y*run}; }
					return std::pair{arc,Vec3{heading.x,0,heading.y}};
				};
				const auto [startArc,startHeading]=turnLead(startGate,fromAxis,end);
				auto [endArc,endHeading]=turnLead(endGate,-toAxis,start);
				if (portalEnd) { endArc.clear(); endHeading=-toAxis; }
				const bool fromTurnaround=!startArc.isEmpty(),toTurnaround=!endArc.isEmpty();
				// 経路探索と曲線は routeStart から routeEnd まで。駅から引き上げ線・円弧までは固定の線形を前後に付ける。
				const Vec3 routeStart=fromTurnaround ? startArc.back() : startGate,routeEnd=toTurnaround ? endArc.back() : endGate;
				const Vec3 routeStartAxis=startHeading,routeEndAxis=-endHeading;
				Array<Vec3> startLead,endLead;
				{
					const int count=Max(1,static_cast<int>(std::ceil(kStationStraightLead/GenerationSettings::get().railway_profileSampleLength)));
					for (int i=0;i<count;++i) { startLead << start.lerp(startGate,static_cast<double>(i)/count); }
					if (fromTurnaround) { startLead << startGate; for (size_t i=0;i+1<startArc.size();++i) { startLead << startArc[i]; } }
					if (toTurnaround) { for (size_t i=endArc.size()-1;i-->0;) { endLead << endArc[i]; } }
					for (int i=0;i<count;++i) { endLead << endGate.lerp(end,static_cast<double>(i)/count); }
					endLead << end;
				}
				// 円弧で回り込む駅の周りは、探索経路が駅構内へ戻らないよう高くする。
				const auto turnaroundCost=[&](Vec2 point)
				{
					double cost=0;
					if (fromTurnaround && point.distanceFrom({start.x,start.z})<kTurnaroundRadius) { cost+=60; }
					if (toTurnaround && point.distanceFrom({end.x,end.z})<kTurnaroundRadius) { cost+=60; }
					return cost;
				};
				Array<Vec3> bestPoints; Array<double> bestHeights; Array<RailCostProfile::Sample> bestSamples; double bestCost=Math::Inf; int chosen=-1;
				lastProfileFeasible=false;
				// 広い曲線で通せない場合にだけ、取り付け付近で曲げる候補も比較する。
				constexpr int kAlternatives = 5;
				const int alternativeCount = kAlternatives + (turnToTarget ? 1 : 0);
				struct Alternative { Array<Vec3> points; RailCostProfile::Result profile; bool planned=false; Array<RailCostProfile::Sample> samples; };
				Array<Alternative> planned(alternativeCount);
				const auto onPlatform=[&](Vec2 position,Vec3 station) { return position.distanceFrom({station.x,station.z})<=kPlatformLevel; };
				ParallelJobs::run(alternativeCount,[&](int alternative)
				{
					auto& [points,profile,finished,samples]=planned[alternative];
					points=startLead;
					// 解析曲線候補は探索経路を使わないため、破棄されていた5回目の探索を省く。
					if (alternative < 4)
					{
						const double padding = alternative < 3 ? GenerationSettings::get().railway_corridorMargin
															   : GenerationSettings::get().railway_wideCorridorMargin;
						const Vec2 offset{Max(0.0, Min(start.x, end.x) - padding), Max(0.0, Min(start.z, end.z) - padding)};
						const Vec2 upper{Min(static_cast<double>(WORLD_SIZE), Max(start.x, end.x) + padding),
							Min(static_cast<double>(WORLD_SIZE), Max(start.z, end.z) + padding)};
						RoadPathfinder finder;
						finder.setRailwayRouting(true);
						finder.setConstructionCost([&](Vec2 point, double ground)
						{
							const double t =
								Clamp((point - Vec2{start.x, start.z}).dot(delta) / Max(1.0, delta.lengthSq()), 0.0, 1.0);
							const double reference = Math::Lerp(start.y, end.y, t);
							const double coefficient =
								alternative == 0   ? GenerationSettings::get().railway_corridorCostWeight0
								: alternative == 1 ? GenerationSettings::get().railway_corridorCostWeight1
								: alternative == 2 ? GenerationSettings::get().railway_corridorCostWeight2
												   : GenerationSettings::get().railway_corridorCostWeight3;
							const double water = world.waterPlanningHeight(point.x, point.y);
							return 1 + RailCostProfile::unitCost(reference - ground) * coefficient +
								   (ground < water + 1 ? GenerationSettings::get().railway_waterCorridorCost : 0.0) + turnaroundCost(point);
						});
						finder.setup(world, offset,
							Max(2, static_cast<int>((upper.x - offset.x) / GenerationSettings::get().railway_routingCell)),
							Max(2, static_cast<int>((upper.y - offset.y) / GenerationSettings::get().railway_routingCell)),
							GenerationSettings::get().railway_routingCell);
						const auto path = finder.findPath(
							finder.worldToGrid(static_cast<float>(routeStart.x), static_cast<float>(routeStart.z)),
							finder.worldToGrid(static_cast<float>(routeEnd.x), static_cast<float>(routeEnd.z)));
						auto coarse = finder.samplePath(path, 2);
						if (coarse.size() < 2)
						{
							return;
						}
						coarse.front() = routeStart;
						coarse.back() = routeEnd;
						for (int pass = 0; pass < 24 + alternative * 12; ++pass)
						{
							auto next = coarse;
							for (size_t i = 1; i + 1 < coarse.size(); ++i)
							{
								next[i] = coarse[i] * .5 + (coarse[i - 1] + coarse[i + 1]) * .25;
							}
							coarse = std::move(next);
						}
						// 引き上げ線の端で向きを大きく変える探索点は、最小半径で曲がり切れる距離まで間引く。
						const double kTurnRadius=GenerationSettings::get().railway_minimumRadius*1.4;
						const auto required=[&](Vec3 gate,Vec3 axis,Vec3 next)
						{
							const Vec2 heading=Vec2{axis.x,axis.z}.normalized(),direction=Vec2{next.x-gate.x,next.z-gate.z};
							const double angle=std::acos(Clamp(heading.dot(direction.normalized()),-1.0,1.0));
							constexpr double kInitialMargin = 1.5, kRetryMargin = 5;
							return direction.length() >= 2 * kTurnRadius * std::sin(angle * .5) * (turnToTarget ? kRetryMargin : kInitialMargin);
						};
						while (coarse.size()>2 && !required(coarse.front(),routeStartAxis,coarse[1])) { coarse.erase(coarse.begin()+1); }
						while (coarse.size()>2 && !required(coarse.back(),-routeEndAxis,coarse[coarse.size()-2])) { coarse.erase(coarse.end()-2); }
						for (size_t i = 0; i + 1 < coarse.size(); ++i)
						{
							const Vec3 direction = coarse[i + 1] - coarse[i];
							const double handle = Vec2{direction.x, direction.z}.length() / 3;
							Vec3 a = i > 0 ? coarse[i + 1] - coarse[i - 1] : routeStartAxis;
							Vec3 b = i + 2 < coarse.size() ? coarse[i + 2] - coarse[i] : routeEndAxis;
							a.y = b.y = 0;
							const CubicBezier curve{coarse[i], coarse[i] + a.normalized() * handle,
								coarse[i + 1] - b.normalized() * handle, coarse[i + 1]};
							const int count = Max(1,
								static_cast<int>(
									std::ceil(curve.totalLength / GenerationSettings::get().railway_profileSampleLength)));
							for (int sample = 0; sample < count; ++sample)
							{
								points << curve.positionAt(curve.totalLength * sample / count);
							}
						}
					}
					if (alternative >= 4)
					{
						// 駅の接線を固定した大きな曲線も、地形追従候補と同じ費用・制約で比較する。
						// 再試行では駅の向きの影響を取付部に限定する。長距離の大回りで別の山や海へ入るのを避ける。
						constexpr double kArmRadii = 3;
						const double span = Vec2{routeEnd.x-routeStart.x,routeEnd.z-routeStart.z}.length();
						const double arm = alternative == kAlternatives ? Min(span / 3, kArmRadii * GenerationSettings::get().railway_minimumRadius) : span / 3;
						const CubicBezier curve{routeStart,routeStart+routeStartAxis*arm,routeEnd-routeEndAxis*arm,routeEnd};
						const int count = Max(1,static_cast<int>(Ceil(curve.totalLength/GenerationSettings::get().railway_profileSampleLength)));
						for (int i=0;i<count;++i) { points << curve.positionAt(curve.totalLength*i/count); }
					}
					points.append(endLead);

					// 地形・費用を評価する前に曲率を収める。平面を後から動かして縦断評価を無効にしない。
					if (points.size() > 6)
					{
						for (int pass=0;pass<GenerationSettings::get().railway_smoothingPasses;++pass)
						{
							bool curved = false;
							const auto fitted = RoadAlignment::fit(points);
							for (size_t i=0;i<fitted.size();++i)
							{
								const double radius = (i<2 || i+2>=fitted.size()) ? RailwaySite::kStationMinimumRadius : GenerationSettings::get().railway_minimumRadius+TransportCrossSection::kTrackSpacing*.5;
								curved |= fitted[i].minimumHorizontalRadius() < radius*1.02;
							}
							if (!curved) { break; }
							auto softened = points;
							for (size_t i=2;i+2<points.size();++i) { softened[i] = points[i].lerp((points[i-1]+points[i+1])*.5,.45); }
							points = std::move(softened);
						}
					}
					// ほぼ一直線の往復は曲率だけでは尖点を見落とす。標本間で進む向きが逆転した候補は捨てる。
					for (size_t i = 1; i + 1 < points.size(); ++i)
					{
						const Vec3 before = points[i] - points[i - 1], after = points[i + 1] - points[i];
						if (before.x * after.x + before.z * after.z <= 0) { return; }
					}
					// 地図端は縦断の高さ候補が多い。平面で既に不成立なら高さの探索を省く。
					if (portalEnd)
					{
						// 途中の地形に沿う小さな蛇行は許し、目的地の反対へ半径以上引き返す経路を除く。
						const Vec2 direction = delta.normalized();
						double furthest = 0;
						for (const auto& point : points)
						{
							const double progress = direction.dot({point.x - start.x, point.z - start.z});
							if (furthest - progress > GenerationSettings::get().railway_minimumRadius) { return; }
							furthest = Max(furthest, progress);
						}
						const auto curves = RoadAlignment::fit(points);
						const double radius = GenerationSettings::get().railway_minimumRadius + TransportCrossSection::kTrackSpacing * .5;
						if (curves.isEmpty() || curves.any([&](const auto& curve) { return curve.minimumHorizontalRadius() < radius; })) { return; }
					}
					if (points.any([&](Vec3 point)
					{
						return point.x<0 || point.z<0 || point.x>=WORLD_SIZE || point.z>=WORLD_SIZE
							|| !world.getChunk({static_cast<int>(point.x)/CHUNK_SIZE,static_cast<int>(point.z)/CHUNK_SIZE});
					})) { return; }
					for (size_t i=0;i<points.size();++i)
					{
						const auto& point=points[i]; const Vec2 position{point.x,point.z};
						auto sample=clearanceAt(position,GenerationSettings::get().railway_crossingMargin);
						sample.minimum=Max(GenerationSettings::get().railway_minimumAltitude,sample.ground-GenerationSettings::get().railway_maximumTunnelDepth*(portalEnd ? 1000.0 : 1.0));
						sample.maximum=sample.ground+GenerationSettings::get().railway_maximumViaductHeight;
						// ホームの下の道路は、駅の高さを選ぶときに細かく調べてある。
						if (onPlatform(position,start) || (!portalEnd && onPlatform(position,end))) { sample.roadClearance=-1e9; sample.underpass=1e9; }
						samples << sample;
					}
					// 外部接続は山地の地図端へもトンネルで抜けられるよう土被りの上限を外す（上の minimum）。
					// 外部接続の端点（ホームを持たない）は高さを固定せず、地図端で取れる高さから最も安い縦断を選ぶ。
					Array<double> endHeights{end.y};
					if (portalEnd)
					{
						const auto& last=samples.back();
						constexpr int kHeightDivisions = 8;
						for (int k = 0; k <= kHeightDivisions; ++k)
						{
							endHeights << Math::Lerp(last.minimum, last.maximum, static_cast<double>(k) / kHeightDivisions);
						}
						endHeights << Clamp(start.y, last.minimum, last.maximum);
						endHeights.remove_if([&](double height)
						{
							return !InRange(height, last.minimum, last.maximum) || (height < last.roadClearance && height > last.underpass);
						});
						endHeights.stable_unique();
					}
					const auto attempt=[&](double startHeight,double endHeight)
					{
						for (auto& sample : samples)
						{
							if (onPlatform(sample.position,start)) { sample.minimum=sample.maximum=startHeight; }
							if (!portalEnd && onPlatform(sample.position,end)) { sample.minimum=sample.maximum=endHeight; }
						}
						return RailCostProfile::solve(samples,startHeight,endHeight,GenerationSettings::get().railway_maximumGrade*.97);
					};
					for (const double endHeight : endHeights)
					{
						auto result=attempt(start.y,endHeight);
						if (result.feasible && (!profile.feasible || result.cost<profile.cost)) { profile=std::move(result); }
					}
					// 駅の先の地形や道路と高さが合わないときは、駅の費用が安い順に高さを選び直す。敷設済みの駅は動かさない。
					constexpr size_t kMaximumHeights=10,kHeightStride=2;
					for (const bool atEnd : {true,false})
					{
						const int station=atEnd ? to : from;
						if (profile.feasible || portalEnd || builtStations.contains(station)) { continue; }
						auto levels=stationLevels[station]; levels.sort_by([](const auto& a,const auto& b) { return a.total<b.total; });
						for (size_t k=0;k<levels.size() && k<kMaximumHeights*kHeightStride && !profile.feasible;k+=kHeightStride)
						{
							profile=atEnd ? attempt(start.y,levels[k].height) : attempt(levels[k].height,end.y);
						}
					}
					finished=true;
				});
				for (int alternative=0;alternative<alternativeCount;++alternative)
				{
					auto& [points,profile,finished,samples]=planned[alternative];
					if (!finished) { continue; }
					if (audit) { audit->candidates << CandidateAudit{alternative,profile.feasible,Math::Inf,0}; }
					DBG_LOG(U"[RailCostCandidate] line={} variant={} feasible={} cost={:.0f} points={}"_fmt(lines,alternative,profile.feasible,profile.cost,points.size()));
					lastProfileFeasible|=profile.feasible;
					if (profile.feasible && profile.cost<bestCost)
					{
						for (size_t i=0;i<points.size();++i) { points[i].y=profile.heights[i]; }
						const auto curves = RoadAlignment::fit(points);
						bool legal = curves.size()+1 == points.size();
						if (audit)
						{
							for (const auto& curve : curves)
							{
								audit->candidates.back().radius = Min(audit->candidates.back().radius,curve.minimumHorizontalRadius());
								for (int i=0;i<=32;++i) { const Vec3 t=curve.tangent(i/32.0f); audit->candidates.back().grade=Max(audit->candidates.back().grade,Abs(t.y)/Max(1e-8,Vec2{t.x,t.z}.length())); }
							}
						}
						for (const auto& curve : curves) { legal &= RoadAlignment::respectsLimits(curve,RoadType::LocalRoad,TransportMode::Rail); }
						// 回り込みが駅構内を横切らないこと（引き上げ線より先の区間が駅の近くへ戻らない）。
						if (fromTurnaround || toTurnaround)
						{
							double travelled=0; const double total=[&] { double length=0; for (size_t i=1;i<points.size();++i) { length+=Vec2{points[i].x-points[i-1].x,points[i].z-points[i-1].z}.length(); } return length; }();
							for (size_t i=1;i<points.size();++i)
							{
								travelled+=Vec2{points[i].x-points[i-1].x,points[i].z-points[i-1].z}.length();
								const Vec2 flat{points[i].x,points[i].z};
								const double clearance=kStationStraightLead*.75;
								if (fromTurnaround && travelled>kStationStraightLead*1.5 && flat.distanceFrom({start.x,start.z})<clearance) { legal=false; }
								if (toTurnaround && total-travelled>kStationStraightLead*1.5 && flat.distanceFrom({end.x,end.z})<clearance) { legal=false; }
							}
						}
						// 線路中心だけでなく、内側軌道にも最小半径の余裕を確保する。
						for (const auto& curve : curves) { legal &= curve.minimumHorizontalRadius()+.001 >= GenerationSettings::get().railway_minimumRadius+TransportCrossSection::kTrackSpacing*.5; }
						if (legal && !curves.all(clearOfCrossings))
						{
							DBG_LOG(U"[RailAlignmentRejected] variant={} reason=road-or-water"_fmt(alternative));
							continue;
						}
						if (legal) { bestCost=profile.cost; bestPoints=std::move(points); bestSamples=std::move(samples); bestHeights=profile.heights; chosen=alternative; }
						else
						{
							double radius=Math::Inf,grade=0; size_t worst=0;
							for (size_t i=0;i<curves.size();++i)
							{
								if (curves[i].minimumHorizontalRadius()<radius) { radius=curves[i].minimumHorizontalRadius(); worst=i; }
								for (int k=0;k<=16;++k) { const Vec3 t=curves[i].tangent(k/16.0f); grade=Max(grade,Abs(t.y)/Max(1e-8,Vec2{t.x,t.z}.length())); }
							}
							DBG_LOG(U"[RailAlignmentRejected] variant={} reason=radius-or-grade radius={:.0f} at={}/{} grade={:.4f}"_fmt(alternative,radius,worst,curves.size(),grade));
						}
					}
				}
				if (bestPoints.isEmpty()) { DBG_LOG(U"[RailCostFailure] from={} to={}"_fmt(from,to)); return none; }
				for (size_t i=0;i<bestPoints.size();++i) { bestPoints[i].y=bestHeights[i]; }
				DBG_LOG(U"[RailCostPlanned] from={} to={} variant={} cost={:.0f} sections={} turnaround={}"_fmt(candidates[from].name,candidates[to].name,chosen,bestCost,bestPoints.size()-1,fromTurnaround || toTurnaround));
				// 高さを選び直した駅にすでに線路があるなら、その線路も新しい高さで成り立つことを確かめる。
				for (const auto& [station,height] : {std::pair{from,bestPoints.front().y},std::pair{to,bestPoints.back().y}})
				{
					if (candidates[station].kind!=StationKind::Portal && height!=candidates[station].position.y && !restation(station,height))
					{
						DBG_LOG(U"[RailCostFailure] from={} to={} reason=station-height"_fmt(from,to)); return none;
					}
				}
				const bool turnaround=fromEnd!=facingEnd(from,{end.x,end.z}) || (!portalEnd && toEnd!=facingEnd(to,{start.x,start.z}));
				return Plan{from,to,fromEnd,toEnd,std::move(bestPoints),turnaround,chosen,bestCost,std::move(bestSamples)};
		};
		// 計画した線形を網へ敷設し、両端の駅 ID を返す。
		const auto commit=[&](const Plan& plan)
		{
			if (candidates[plan.to].kind==StationKind::Portal) { candidates[plan.to].position.y=plan.points.back().y; }
			const int firstStation=buildStation(plan.from),lastStation=buildStation(plan.to);
			Array<int> ids{firstStation};
			for (size_t i=1;i+1<plan.points.size();++i) { ids << network.addNode(plan.points[i]); }
			ids << lastStation;
			const auto curves = RoadAlignment::fit(plan.points);
			for (size_t i=0;i<curves.size();++i)
			{
				const auto& curve = curves[i];
				const int id = network.addEdge(ids[i],ids[i+1],curve.p1,curve.p2,80,true);
				if (auto* edge = network.getEdge(id))
				{
					for (int sample=0;sample<=8;++sample)
					{
						const Vec3 point = curve.evaluate(sample/8.0f);
						const double height = point.y-world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.z));
						edge->useElevation |= height>3; edge->tunnel |= height < -5;
					}
				}
			}
			turnarounds+=plan.turnaround;
			DBG_LOG(U"[RailCostChosen] line={} variant={} cost={:.0f} sections={} turnaround={}"_fmt(lines,plan.variant,plan.cost,plan.points.size()-1,plan.turnaround));
			return std::pair{firstStation,lastStation};
		};
		const auto flatPosition=[&](int candidate) { return Vec2{candidates[candidate].position.x,candidates[candidate].position.z}; };
		const auto add=[&](Plan plan)
		{
			for (const auto& [station,height] : {std::pair{plan.from,plan.points.front().y},std::pair{plan.to,plan.points.back().y}})
			{
				if (candidates[station].position.y==height) { continue; }
				if (auto changed=restation(station,height)) { setStationHeight(station,height,std::move(*changed)); }
			}
			recordPlan(plan,1);
			plans << std::move(plan); livePlans << true;
		};
		// station の end 端を使う計画のうち、target がその線の途中（両端の駅の間）にあるもの。target を途中駅として挿入できる。
		const auto insertionCandidates=[&](int station,int end,int target)
		{
			Array<size_t> result;
			const Vec2 x=flatPosition(station),t=flatPosition(target);
			for (size_t k=0;k<plans.size();++k)
			{
				if (!livePlans[k]) { continue; }
				const auto& plan=plans[k];
				const bool atFrom=plan.from==station && plan.fromEnd==end,atTo=plan.to==station && plan.toEnd==end;
				if (!atFrom && !atTo) { continue; }
				const int other=atFrom ? plan.to : plan.from;
				const Vec2 y=flatPosition(other);
				if (x.distanceFrom(t)+t.distanceFrom(y)<=x.distanceFrom(y)*1.35 && facingEnd(target,x)!=facingEnd(target,y)) { result << k; }
			}
			return result;
		};
		// 駅で折り返さない端を選んで計画する。面した端が使用済みなら、その端の線の途中駅として挿入するか、反対端からループで回り込む。
		// 成立しなければ到着駅の反対端へ回り込み、最後に相手に面した端を共用する分岐駅にする。成立した計画を plans に加える。
		// 先に通常の駅端を試し、近くに別候補がある大回りと同一端への折り返しは後回しにする。
		HashSet<uint64> postponedTurns;
		enum class Reversal { Avoid, Allow, Only };
		const auto connect=[&](int from,int to,Reversal reversal) -> bool
		{
			for (const int station : {from, to})
			{
				if (usedEnd(station, 0) + usedEnd(station, 1) >= RoadNetwork::kMaxEdgesPerNode) { return false; }
			}
			const Vec2 start=flatPosition(from),end=flatPosition(to);
			const int fromFacing=facingEnd(from,end),toFacing=facingEnd(to,start);
			if (usedEnd(from,fromFacing)>0 && usedEnd(to,0)+usedEnd(to,1)==0 && reversal!=Reversal::Only)
			{
				for (const size_t k : insertionCandidates(from,fromFacing,to))
				{
					const Plan line=plans[k];
					const bool atFrom=line.from==from;
					const int other=atFrom ? line.to : line.from,otherEnd=atFrom ? line.toEnd : line.fromEnd;
					auto first=planEnds(from,to,fromFacing,toFacing);
					if (!first) { continue; }
					auto second=planEnds(to,other,facingEnd(to,flatPosition(other)),otherEnd);
					if (!second) { continue; }
					livePlans[k]=false; recordPlan(line,-1);
					add(std::move(*first)); add(std::move(*second));
					++insertions;
					DBG_LOG(U"[RailStationInserted] station={} between={} and={}"_fmt(candidates[to].name,candidates[from].name,candidates[other].name));
					return true;
				}
			}
			// 両駅の端の組を、共用する駅端（折り返し）が少なく、回り込みが少ない順に試す。
			// 同じ数の回り込みなら、駅の直後に進路を大きく戻す組を避ける。
			const Vec2 direction = (end - start).normalized();
			const auto against = [&](int station, int side, Vec2 toward)
			{
				const Vec2 axis{axes[station].x, axes[station].z};
				return Max(0.0, axis.dot(toward) * (side == 0 ? -1 : 1));
			};
			const double reach = start.distanceFrom(end) + kReversalPenalty;
			const uint64 key = pairKey(from, to);
			if (reversal == Reversal::Avoid && stations.any([&](int next)
			{
				return next != to && !connected.contains(next) && !strictRejected.contains(pairKey(from, next))
					&& !rejected.contains(pairKey(from, next)) && flatPosition(next).distanceFrom(start) <= reach;
			}))
			{
				postponedTurns.insert(key);
			}
			// 近隣の駅が別経路で接続されても、再試行時には最初に保留した組だけを調べる。
			struct Option
			{
				int first, second;
				bool reverses, deferred;
				int shared, turns;
				double backtrack;
				auto priority() const { return std::tuple{reverses, deferred, shared, turns, backtrack}; }
			};
			Array<Option> options;
			for (const int first : {0, 1}) for (const int second : {0, 1})
			{
				const int shared = (usedEnd(from, first) > 0) + (usedEnd(to, second) > 0);
				const int turns = (first != fromFacing) + (second != toFacing);
				const bool reverses = (usedEnd(from, first) > 0 && usedEnd(from, 1 - first) == 0)
					|| (usedEnd(to, second) > 0 && usedEnd(to, 1 - second) == 0);
				const double backtrack = Max(against(from, first, direction), against(to, second, -direction));
				constexpr double kSharpTurn = .5; // 目標方向から120度を超えて離れる
				const bool deferred = reverses || (postponedTurns.contains(key) && backtrack > kSharpTurn);
				options << Option{first, second, reverses, deferred, shared, turns, backtrack};
			}
			options.stable_sort_by([](const auto& a, const auto& b) { return a.priority() < b.priority(); });
			constexpr size_t kMaximumEndPairs = 3;
			for (size_t i = 0; i < Min(options.size(), kMaximumEndPairs); ++i)
			{
				const auto& option = options[i];
				if ((reversal == Reversal::Avoid && option.deferred) || (reversal == Reversal::Only && !option.deferred)) { continue; }
				const int first = option.first, second = option.second;
				auto plan=planEnds(from,to,first,second);
				// 縦断が全滅した組では、この回の再探索を打ち切る。
				if (!plan && !lastProfileFeasible) { break; }
				if (!plan) { plan=planEnds(from,to,first,second,true); }
				if (plan)
				{
					add(std::move(*plan));
					if (option.reverses)
					{
						++reversingJunctions;
						DBG_LOG(U"[RailReversingJunction] from={} to={} reason=no-feasible-loop"_fmt(candidates[from].name,candidates[to].name));
					}
					return true;
				}
			}
			return false;
		};
		// 同じ町の駅は町の軸に沿って並べ、先に 1 本の線でつなぐ。町の外からの線は並びの両端の駅へ入るので、町の中の駅で折り返さない。
		HashTable<int,int> groupOf; Array<Array<int>> groups;
		for (auto members : townStations)
		{
			if (members.isEmpty()) { continue; }
			const Vec3 axis=axes[members.front()];
			members.sort_by([&](int a,int b) { return axis.dot(candidates[a].position)<axis.dot(candidates[b].position); });
			groups.push_back({members.front()});
			for (size_t i=1;i<members.size();++i)
			{
				const int previous=members[i-1],current=members[i];
				auto plan=planEnds(previous,current,facingEnd(previous,flatPosition(current)),facingEnd(current,flatPosition(previous)));
				if (plan) { add(std::move(*plan)); groups.back() << current; }
				else { groups.push_back({current}); }
			}
		}
		for (size_t g=0;g<groups.size();++g) { for (const int member : groups[g]) { groupOf[member]=static_cast<int>(g); } }
		const auto join=[&](int candidate) { for (const int member : groups[groupOf[candidate]]) { connected.insert(member); } };
		join(stations.front());
		// 町のどれかの駅が既に網につながっていれば、残りの駅は同じ町の駅からだけつなぐ。町の外から並行する 2 本目の線を引かない。
		const auto parallelLine=[&](int a,int b)
		{
			return townOf[a]!=townOf[b] && townStations[townOf[b]].any([&](int member) { return member!=b && connected.contains(member); });
		};
		while (connected.size()<stations.size())
		{
			int from=-1,to=-1; double nearest=1e30;
			for (const int a : stations) if (connected.contains(a)) for (const int b : stations) if (!connected.contains(b))
			{
				if (rejected.contains(pairKey(a,b)) || strictRejected.contains(pairKey(a,b)) || parallelLine(a,b)) { continue; }
				const Vec2 flatA=flatPosition(a),flatB=flatPosition(b);
				const int facing=facingEnd(a,flatB);
				const bool reverses=(usedEnd(a,facing)>0 && usedEnd(a,1-facing)==0 && insertionCandidates(a,facing,b).isEmpty()) || usedEnd(b,facingEnd(b,flatA))>0;
				const double distance=flatA.distanceFrom(flatB)+(reverses ? kReversalPenalty : 0.0);
				if (distance<nearest) { nearest=distance; from=a; to=b; }
			}
			// 駅で折り返さない接続がどの組でも成立しないときだけ、折り返しを許して最も近い組を敷設する。
			// 折り返さない接続の失敗が続く場合も、生成を長引かせないよう折り返しを許す。
			bool allowReversal=false;
			if (from<0 || strictFailures>=kMaximumStrictAttempts)
			{
				from=to=-1; nearest=1e30;
				allowReversal=true;
				for (const int a : stations) if (connected.contains(a)) for (const int b : stations) if (!connected.contains(b))
				{
					if (rejected.contains(pairKey(a,b)) || parallelLine(a,b)) { continue; }
					const double distance=flatPosition(a).distanceFrom(flatPosition(b));
					if (distance<nearest) { nearest=distance; from=a; to=b; }
				}
			}
			if (from<0)
			{
				// A sea or mountain barrier can separate railway regions without invalidating the city.
				for (const int candidate : stations)
				{
					if (connected.contains(candidate)) { continue; }
					join(candidate);
					DBG_LOG(U"[RailwaySeparateRegion] candidate={} position={} reason=no-feasible-corridor"_fmt(candidate,candidates[candidate].position));
					break;
				}
				continue;
			}
			if (!connect(from,to,!allowReversal ? Reversal::Avoid : strictRejected.contains(pairKey(from,to)) ? Reversal::Only : Reversal::Allow))
			{
				if (!allowReversal) { strictRejected.insert(pairKey(from,to)); ++strictFailures; continue; }
				++failures; rejected.insert(pairKey(from,to));
				if (++targetFailures[to]>=kMaximumTargetAttempts)
				{
					join(to);
					DBG_LOG(U"[RailwaySeparateRegion] candidate={} position={} reason=attempts-exhausted"_fmt(to,candidates[to].position));
				}
				continue;
			}
			strictFailures=0;
			join(to);
		}
		// 線路の平面が決まったら、つながる線路の実際の縦断と合わせて駅の高さを選び直す。隣の駅の高さが変わると最適な高さも変わるので繰り返す。
		{
			constexpr int kPasses=2,kMaximumTrials=6;
			const double reach=GenerationSettings::get().railway_stationHeightReach,grade=GenerationSettings::get().railway_maximumGrade*.97;
			for (int pass=0;pass<kPasses;++pass) for (const int station : stations)
			{
				Array<size_t> stationLines; for (size_t k=0;k<plans.size();++k) { if (livePlans[k] && (plans[k].from==station || plans[k].to==station)) { stationLines << k; } }
				if (stationLines.isEmpty()) { continue; }
				const Vec2 center=flatPosition(station);
				auto levels=stationLevels[station];
				for (const size_t k : stationLines)
				{
					auto samples=plans[k].samples; auto points=plans[k].points;
					if (plans[k].from!=station) { samples.reverse(); points.reverse(); }
					size_t count=1,level=1; double travelled=0;
					for (;count<samples.size() && travelled<reach;++count) { travelled+=samples[count].position.distanceFrom(samples[count-1].position); }
					while (level<count && samples[level].position.distanceFrom(center)<=kPlatformLevel) { ++level; }
					samples.resize(count);
					for (size_t i=0;i<level;++i) { samples[i].minimum=samples[i].ground+.5; samples[i].maximum=Math::Inf; }
					double highest=points[count-1].y; for (const auto& entry : levels) { highest=Max(highest,entry.height); }
					for (size_t i=0;i<level;++i) { samples[i].maximum=highest+1; }
					HashTable<int,double> costs; const auto keyOf=[](double height) { return static_cast<int>(std::round(height*100)); };
					for (const auto& [height,cost] : RailCostProfile::costsByStartHeight(samples,level,points[count-1].y,grade)) { costs[keyOf(height)]=cost; }
					levels.remove_if([&](const StationLevel& entry) { return !costs.contains(keyOf(entry.height)); });
					for (auto& entry : levels) { entry.own+=costs[keyOf(entry.height)]; }
				}
				levels.sort_by([](const auto& a,const auto& b) { return a.own<b.own; });
				const double before=candidates[station].position.y;
				for (size_t trial=0;trial<Min<size_t>(levels.size(),kMaximumTrials);++trial)
				{
					const double height=levels[trial].height; if (height==before) { break; }
					if (auto changed=restation(station,height)) { setStationHeight(station,height,std::move(*changed)); break; }
				}
				const double ground=world.sampleHeight(static_cast<float>(center.x),static_cast<float>(center.y));
				DBG_LOG(U"[StationHeight] pass={} station={} ground={:.1f} before={:.1f} height={:.1f} options={}"_fmt(pass,candidates[station].name,ground,before-ground,candidates[station].position.y-ground,levels.size()));
			}
		}
		Array<std::pair<int,int>> localConnections;
		for (size_t k=0;k<plans.size();++k)
		{
			if (!livePlans[k]) { continue; }
			localConnections << commit(plans[k]);
			++lines;
		}
		for (auto& schedule : RailTimetable::makeLocalServices(network,localConnections))
		{
			network.addSchedule(std::move(schedule));
		}
		// 地域内の運行とは別に、両側の延長線が決まってから地図外直通のダイヤを作る。
		const int outsideLimit = GenerationSettings::get().railway_outsideConnections;
		if (outsideLimit > 0 && (!builtStations.empty() || stations.size() == 1))
		{
			using namespace RailThroughService;
			Connections links(stations.size());
			Array<Vec2> positions;
			for (const int station : stations) { positions << flatPosition(station); }
			for (size_t k = 0; k < plans.size(); ++k)
			{
				if (!livePlans[k]) { continue; }
				const auto& plan = plans[k];
				links[plan.from][plan.fromEnd] << End{plan.to, plan.toEnd};
				links[plan.to][plan.toEnd] << End{plan.from, plan.fromEnd};
			}
			const auto routes = trunks(links, positions);
			// 失敗時に別の駅端を試せるよう、候補のまま保持する。同じ延長線を経路ごとに引き直さない。
			struct Extension { End exit; Border border; Plan plan; };
			Array<Extension> extensions;
			Array<std::array<Array<Vec2>, 2>> attempted(stations.size());
			constexpr size_t kAttemptsPerEnd = 4;
			constexpr int kTotalAttempts = 10;
			constexpr double kMinimumSpan = WORLD_SIZE * .35;
			int trials = 0;
			const auto extend = [&](End exit, End other, Optional<size_t> opposite, size_t limit) -> Optional<size_t>
			{
				const int station = exit.station;
				if (usedEnd(station, 0) + usedEnd(station, 1) >= RoadNetwork::kMaxEdgesPerNode) { return none; }
				const auto compatible = [&](const Border& border)
				{
					if (!opposite) { return true; }
					const auto& first = extensions[*opposite].border;
					return first.normal != border.normal && first.point.distanceFromSq(border.point) >= Square(kMinimumSpan);
				};
				for (size_t i = 0; i < extensions.size(); ++i)
				{
					if (extensions[i].exit == exit && compatible(extensions[i].border)) { return i; }
				}
				auto& tried = attempted[station][exit.side];
				if (tried.size() >= limit || trials >= kTotalAttempts) { return none; }
				const Vec2 from = positions[station];
				const Vec2 axis = Vec2{axes[station].x, axes[station].z} * (exit.side == 0 ? 1 : -1);
				const Vec2 outward = station == other.station ? axis : (from - positions[other.station]).normalized();
				const auto points = borders(world, from, axis, outward);
				const int id = static_cast<int>(candidates.size());
				for (const auto& border : points)
				{
					if (!compatible(border) || tried.contains(border.point)) { continue; }
					if (tried.size() >= limit || trials >= kTotalAttempts) { break; }
					tried << border.point;
					++trials;
					const Vec2 point = border.point, direction = (point - from).normalized();
					const double ground = world.sampleHeight(static_cast<float>(point.x), static_cast<float>(point.y));
					candidates << StationCandidate{{point.x, ground, point.y}, String{border.name}, StationKind::Portal};
					axes[id] = Vec3{direction.x, 0, direction.y};
					if (auto plan = planEnds(station, id, exit.side, 1))
					{
						extensions << Extension{exit, border, std::move(*plan)};
						return extensions.size() - 1;
					}
					candidates.pop_back();
					axes.erase(id);
					DBG_LOG(U"[RailwayOutside] retry station={} side={} point={} reason=no-feasible-corridor"_fmt(candidates[station].name, exit.side, point));
				}
				return none;
			};
			Optional<size_t> first, last;
			Array<int> path;
			// 一つの駅端で予算を使い切らず、別の幹線候補も調べてから探索を広げる。
			const auto done = [&] { return last || (first && outsideLimit == 1) || trials >= kTotalAttempts; };
			for (const size_t limit : {kAttemptsPerEnd / 2, kAttemptsPerEnd})
			{
				for (const auto& route : routes)
				{
					// 一方の最安候補がもう一方の出口を塞いだときは、先に決める側も入れ替える。
					for (const bool reverse : {false, true})
					{
						const End a = reverse ? route.last : route.first, b = reverse ? route.first : route.last;
						const auto start = extend(a, b, none, limit);
						if (!start) { continue; }
						const auto finish = outsideLimit > 1 ? extend(b, a, start, limit) : none;
						if (!first || finish)
						{
							first = start;
							last = finish;
							path = route.stations;
							if (reverse) { path.reverse(); }
						}
						if (done()) { break; }
					}
					if (done()) { break; }
				}
				if (done()) { break; }
			}
			if (audit) { audit->outsideAttempts = trials; }
			const auto buildExit = [&](size_t index)
			{
				const auto& plan = extensions[index].plan;
				recordPlan(plan, 1);
				const auto [station, portal] = commit(plan);
				++lines;
				DBG_LOG(U"[RailwayOutside] portal={} station={} side={} position={}"_fmt(portal, station, plan.fromEnd, candidates[plan.to].position));
				return portal;
			};
			if (first)
			{
				Array<int> stops{buildExit(*first)};
				for (const int station : path) { stops << builtStations.at(station); }
				if (last) { stops << buildExit(*last); }
				if (const auto schedule = RailTimetable::makeOutside(network, stops))
				{
					network.addSchedule(*schedule);
					DBG_LOG(U"[RailThrough] name={} through={} stops={} path={} trials={} headwayMinutes={}"_fmt(
						schedule->name, last.has_value(), schedule->stops.size(), stops, trials, schedule->headwaySec));
				}
				else
				{
					// 例外的に実軌道を往復できなければ、成立する各側の駅までに限って運行する。
					DBG_LOG(U"[RailThrough] rejected path={} reason=no-round-trip"_fmt(stops));
					for (const auto exit : {first, last})
					{
						if (!exit) { continue; }
						const auto& plan = extensions[*exit].plan;
						const Array<int> local{builtStations.at(plan.to), builtStations.at(plan.from)};
						if (const auto service = RailTimetable::makeOutside(network, local)) { network.addSchedule(*service); }
					}
				}
			}
			else { DBG_LOG(U"[RailwayOutside] skipped routes={} trials={} reason=no-feasible-border"_fmt(routes.size(), trials)); }
		}
		// Shallow cuts are physical earthworks, not track meshes hidden inside the original terrain.
		HashTable<int64,float> cutting;
		for (const auto& edge : network.edges())
		{
			const auto curve=network.getBezier(edge.id);
			for (float arc=0;arc<=curve->totalLength;arc+=8)
			{
				const Vec3 point=curve->positionAt(arc); const int gx=static_cast<int>(point.x/16),gz=static_cast<int>(point.z/16);
				for (int z=Max(0,gz-1);z<=Min(WORLD_CHUNKS*HEIGHT_CELLS,gz+2);++z) for (int x=Max(0,gx-1);x<=Min(WORLD_CHUNKS*HEIGHT_CELLS,gx+2);++x)
				{
					if (Vec2{x*16.0,z*16.0}.distanceFrom({point.x,point.z})>22) { continue; }
					const float ground=world.sampleHeight(static_cast<float>(x*16),static_cast<float>(z*16));
					const float target=static_cast<float>(point.y-.35); if (ground<=target || ground-target>5) { continue; }
					const int64 key=static_cast<int64>(z)*65536+x; if (!cutting.contains(key) || cutting[key]>target) { cutting[key]=target; }
				}
			}
		}
		for (const auto& [key,height] : cutting) { world.setGridHeight(static_cast<int>(key%65536),static_cast<int>(key/65536),height); }
		for (int z=0;z<WORLD_CHUNKS;++z) for (int x=0;x<WORLD_CHUNKS;++x) { if (auto* chunk=world.getChunk({x,z});chunk && chunk->meshDirty) { chunk->updateHeightBounds(); } }
		Array<double> clearances; double maximumGrade=0; int conflicts=0,underWater=0;
		for (const auto& edge : network.edges())
		{
			const auto curve=network.getBezier(edge.id); const int count=Max(2,static_cast<int>(std::ceil(curve->totalLength/kClearanceStep)));
			for (int i=0;i<=count;++i)
			{
				const Vec3 point=curve->evaluate(static_cast<float>(i)/count),tangent=curve->tangent(static_cast<float>(i)/count);
				clearances << point.y-world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.z));
				maximumGrade=Max(maximumGrade,Abs(tangent.y)/Max(.001,Vec2{tangent.x,tangent.z}.length()));
				const auto [road, water] = conflictsAt(point);
				conflicts += road;
				underWater += water;
			}
		}
		clearances.sort();
		if (!clearances.isEmpty()) { DBG_LOG(U"[RailHeight] samples={} median={} p95={} maximum={}"_fmt(clearances.size(),clearances[clearances.size()/2],clearances[clearances.size()*95/100],clearances.back())); }
		DBG_LOG(U"[RailwayAudit] maxGrade={} roadConflicts={} underWater={} failedConnections={}"_fmt(maximumGrade,conflicts,underWater,stations.count_if([&](int candidate) { return !builtStations.contains(candidate); })));
		int stationViolations=0;
		for (const int candidate : stations)
		{
			if (!builtStations.contains(candidate))
			{
				DBG_LOG(U"[RailwayStationOmitted] candidate={} name={} position={} reason=no-feasible-corridor"_fmt(candidate,candidates[candidate].name,candidates[candidate].position));
				continue;
			}
			const int station=builtStations[candidate];
			const double radius=RailwaySite::stationMinimumRadius(network,station);
			stationViolations+=radius<RailwaySite::kStationMinimumRadius;
			DBG_LOG(U"[StationCurvature] station={} minimumRadius={}"_fmt(station,radius));
		}
		DBG_LOG(U"[StationCurvature] violations={}"_fmt(stationViolations));
		if (roads) { RailDepotBuilder::generate(network,world,*roads); }
		PierLayout::placeAll(network.infrastructure(),world);
		UrbanFacilities::generateSubways(world,network,towns);
		int sharedEnds=0;
		for (const auto& entry : endUse) { sharedEnds+=(entry.second[0]>1 && entry.second[1]==0)+(entry.second[1]>1 && entry.second[0]==0); }
		if (audit)
		{
			audit->turnarounds = turnarounds;
			audit->sharedStationEnds = sharedEnds;
			audit->reversingJunctions = reversingJunctions;
			audit->roadConflicts = conflicts;
			audit->underWater = underWater;
			audit->maximumGrade = maximumGrade;
		}
		DBG_LOG(U"[RailwayAlignment] stations={} lines={} sections={} rejectedCorridors={} turnarounds={} insertions={} sharedStationEnds={} reversingJunctions={}"_fmt(builtStations.size(),lines,network.edges().size(),failures,turnarounds,insertions,sharedEnds,reversingJunctions));
	}
}
