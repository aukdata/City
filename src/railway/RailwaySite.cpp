#include "RailwaySite.hpp"
#include "../world/World.hpp"
#include "../road/RoadEnvironment.hpp"
#include "../gen/ParcelRoadIndex.hpp"
#include "../gen/StationAccess.hpp"
#include "../debug/DebugLog.hpp"

/// @brief 側面に出入口がある横長の区画では、線路を横切る車路にすると橋脚の両側を使える。
StationYard::Layout StationYard::layout(const Array<Vec3>& piers) const
{
	auto result=rowsAlongTrack(piers);
	if (edgeId<0 || right-left<=end-start || (gate.x>left+.1 && gate.x<right-.1)) { return result; }
	// 橋脚・道路端も同じ向きに回す。車室、出入りする車と歩行者のすべてが同じ配置を使う。
	const StationYard rotated{start,end,-right,-left,{gate.y,-gate.x},{curb.y,-curb.x},edgeId,arc};
	Array<Vec3> columns;
	for (const Vec3 p : piers) { columns << Vec3{p.z,p.y,-p.x}; }
	auto other=rotated.rowsAlongTrack(columns);
	if (other.spaces.size()<=result.spaces.size()) { return result; }
	other.transverse=true;
	return other;
}

/// @brief 車路に沿って車室を並べる。狭い用地では入口の延長線から奥行きが取れる側だけに置く。
StationYard::Layout StationYard::rowsAlongTrack(const Array<Vec3>& piers) const
{
	Layout result;
	if (edgeId<0 || right-left<11. || end-start<10) { return result; }
	const bool single=right-left<15.9;
	if (single && gate.y>start+.1 && gate.y<end-.1) { return result; }
	result.gate=gate;
	result.cross=crossLane(piers);
	constexpr double pitch=2.65;
	const double cross=result.cross;
	const int rows=static_cast<int>((end-start-5.)/pitch);
	for (int i=0;i<rows;++i)
	{
		const double z=(start+end)*.5+(i-(rows-1)*.5)*pitch;
		for (int lane=0;lane<(twoAisles() ? 2 : 1);++lane)
		{
			const double x=single ? Clamp(gate.x,left+3.,right-3.) : aisle(lane ? right : left);
			// 進入路・横断通路・縦車路に車幅と旋回の余裕を確保する。
			const auto blocked=[&](Vec2 a,Vec2 b)
			{
				return piers.any([&](Vec3 p)
				{
					const double r=p.y+1.5;
					return p.x>Min(a.x,b.x)-r && p.x<Max(a.x,b.x)+r && p.z>Min(a.y,b.y)-r && p.z<Max(a.y,b.y)+r;
				});
			};
			if (blocked(curb,{gate.x,cross}) || blocked({gate.x,cross},{x,cross}) || blocked({x,cross},{x,z})) { continue; }
			for (const double side : {-1.,1.})
			{
				if (Abs(cross-z)<4.6 && ((gate.x-x)*side>1 || (twoAisles() && (middle()-x)*side>1))) { continue; }
				const double stall=x+side*5.3;
				if (stall<left+2.64 || stall>right-2.64) { continue; }
				if (piers.any([&](Vec3 p) { return Abs(stall-p.x)<p.y+2.65 && Abs(z-p.z)<p.y+1.4; })) { continue; }
				result.spaces << Layout::Bay{{stall,z},x};
			}
		}
	}
	return result;
}

namespace RailwaySite
{
	uint32 Arcade::tenant(int station,int index,double side) const
	{
		// 広場側は最初の一軒が改札になる。反対側は異なる店から始める。
		constexpr std::array<uint32,12> shops{10,6,25,16,7,9,23,0,11,15,2,5};
		const int offset=side<0 ? Max(0,first+index-1) : first+index+5;
		return shops[static_cast<size_t>(station+offset)%shops.size()];
	}

	Array<Arcade> arcades(const World& world,const Frame& frame,const StationConcourse& site)
	{
		Array<Arcade> result;
		int first=0;
		for (const Vec2 span : site.spans)
		{
			double low=Math::Inf,high=-Math::Inf;
			for (double z=span.x;z<=span.y;z+=2.)
			for (const double x : {site.left,site.right})
			{
				const Vec3 p=frame.point(x,0,z);
				const double ground=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z))-frame.origin.y;
				low=Min(low,ground);
				high=Max(high,ground);
			}
			const int bays=Max(1,static_cast<int>((span.y-span.x)/6.+.5));
			result << Arcade{span,low,high,bays,first};
			first+=bays;
		}
		return result;
	}

	double stationMinimumRadius(const TrainNetwork& network,int station)
	{
		const auto* node=network.getNode(station); if (!node) { return 0; }
		double minimum=Math::Inf; bool any=false;
		for (const int first : node->edgeIds)
		{
			const auto* edge=network.getEdge(first); if (!edge || edge->depotTrack) { continue; }
			any=true; int current=station; double remaining=kPlatformLength; Optional<Vec3> previousTangent; HashSet<int> visited;
			while (edge && remaining>.01 && !visited.contains(edge->id))
			{
				visited.insert(edge->id); const auto curve=network.getBezier(edge->id); if (!curve) { return 0; }
				const bool forward=edge->nodeA==current; const double length=Min(remaining,static_cast<double>(edge->length));
				const double from=forward ? 0 : curve->tFromArcLength(static_cast<float>(edge->length-length));
				const double to=forward ? curve->tFromArcLength(static_cast<float>(length)) : 1;
				minimum=Min(minimum,curve->minimumHorizontalRadius(from,to));
				Vec3 start=curve->tangent(forward ? 0.0f : 1.0f)*(forward ? 1 : -1);start.y=0;start.normalize();
				if (previousTangent && previousTangent->dot(start)<Cos(.5_deg)) { return 0; }
				Vec3 end=curve->tangent(forward ? 1.0f : 0.0f)*(forward ? 1 : -1);end.y=0;previousTangent=end.normalized();
				remaining-=length;current=forward ? edge->nodeB : edge->nodeA;
				const auto* next=network.getNode(current);const int previous=edge->id;edge=nullptr;
				if (remaining<=.01) { break; }
				if (!next || next->type==TrackNodeType::Station || next->edgeIds.size()!=2) { return 0; }
				for (const int id : next->edgeIds) { if (id!=previous && !network.getEdge(id)->depotTrack) { edge=network.getEdge(id);break; } }
			}
			if (remaining>.01) { return 0; }
		}
		return any ? minimum : 0;
	}
	Optional<Frame> stationFrame(const TrainNetwork& network, int station)
	{
		const auto* node = network.getNode(station);
		if (!node || !node->isPassengerStation()) { return none; }
		// 車線の開閉・テーパー・格納スロットの再利用で駅舎の向きを変えない。
		Array<int> ids = node->edgeIds;
		ids.sort();
		for (const int id : ids)
		{
			const auto* edge = network.getEdge(id);
			if (!edge || edge->depotTrack) { continue; }
			const auto curve = network.getBezier(id);
			if (!curve || curve->totalLength < .01f) { continue; }
			const bool forward = edge->nodeA == station;
			Vec3 tangent = curve->tangentAt(forward ? 0.f : curve->totalLength) * (forward ? 1 : -1);
			tangent.y = 0;
			if (tangent.lengthSq() < .001) { continue; }
			return Frame{node->position,tangent.normalized(),tangentToRight(tangent)};
		}
		return none;
	}

	Frame StationLayout::localBuilding() const
	{
		constexpr double kStandardOuter = 7.95;
		double left = bedLeft;
		for (const auto& section : platforms.front().sections)
		{
			const double z = (section.inner-frame.origin).dot(frame.along);
			if (z>=0 && z<=24.) { left = Min(left,(section.point(platforms.front().width)-frame.origin).dot(frame.right)); }
		}
		return {frame.point(Min(0.,left+kStandardOuter),0,0),frame.along,frame.right};
	}

	Vec3 Platform::at(const Frame& frame, double z, double offset, double lift) const
	{
		const auto depth = [&](const PlatformPoint& section) { return (section.inner - frame.origin).dot(frame.along); };
		for (size_t i = 1; i < sections.size(); ++i)
		{
			const double a = depth(sections[i-1]), b = depth(sections[i]);
			if (z > b || b <= a) { continue; }
			return sections[i-1].point(offset,lift).lerp(sections[i].point(offset,lift),Clamp((z-a)/(b-a),0.,1.));
		}
		return sections.back().point(offset,lift);
	}

	namespace
	{
		/// @brief 駅からたどる一つの共通エッジ。start/end は駅からの距離で正負を持たない。
		struct Approach
		{
			const RoadEdge* edge;
			CubicBezier curve;
			double start, end;
			bool forward;
		};

		/// @brief 分割点の両断面と、同じ駅端を共用する全路線の外包を調べる。
		Optional<PlatformPoint> outermost(const Array<Approach>& approaches, const Frame& frame,
			double distance, double direction, double side, bool island)
		{
			Optional<PlatformPoint> result;
			double farthest = -Math::Inf;
			for (const auto& part : approaches)
			{
				if (distance < part.start - .001 || distance > part.end + .001) { continue; }
				const float length = part.curve.totalLength;
				const float run = Clamp(static_cast<float>(distance - part.start),0.f,length);
				const float arc = part.forward ? run : length - run;
				const float fraction = arc / length;
				const Vec3 normal = tangentToRight(part.curve.tangentAt(arc));
				const Vec3 outward = normal * (side * direction * (part.forward ? 1. : -1.));
				const auto& edge = *part.edge;
				for (size_t laneIndex = 0; laneIndex < edge.lanes.size(); ++laneIndex)
				{
					const auto& lane = edge.lanes[laneIndex];
					if (lane.type != LaneType::Rail) { continue; }
					if (island && !innerLane(edge,static_cast<int>(laneIndex))) { continue; }
					const Vec3 track = TransportCrossSection::lanePosition(edge,part.curve,arc,static_cast<int>(laneIndex));
					if (island && (track-part.curve.positionAt(arc)).dot(outward)>=0) { continue; }
					const double width = Abs(Math::Lerp(lane.offsetA_R-lane.offsetA_L,lane.offsetB_R-lane.offsetB_L,fraction));
					constexpr double kShoulder = .25;
					const Vec3 inner = track + outward * Max(kPlatformClearance,width*.5+kShoulder);
					const double extent = (inner - frame.origin).dot(frame.right) * side;
					if (extent <= farthest) { continue; }
					farthest = extent;
					result = PlatformPoint{edge.id,static_cast<int>(laneIndex),track,inner,outward};
				}
			}
			return result;
		}

		/// @brief 高架下では最初の店舗区画を通路に、地上では橋上階の手前を改札口にする。
		TerminalHall terminalHall(const StationLayout& layout, const TrackNode& node)
		{
			const auto& frame = layout.frame;
			const auto x = [&](Vec3 p) { return (p - frame.origin).dot(frame.right); };
			TerminalHall hall{};
			hall.below = node.concourse && !node.concourse->spans.isEmpty();
			if (hall.below)
			{
				const auto& site = *node.concourse;
				const Vec2 span = site.spans.front();
				hall.left = site.left;
				hall.right = site.right;
				hall.start = span.x;
				hall.end = span.y;
				const double pitch = (span.y-span.x) / Max(1,static_cast<int>((span.y-span.x)/6.+.5));
				hall.gateZ = span.x + pitch*.27;
				hall.liftZ = span.x + pitch*.71;
			}
			else
			{
				// 架線の門形梁（天端約7.5m）の上に床版を置く。
				constexpr double kBridgeFloor = 8.25;
				const auto site = node.terminalSite.value_or(TerminalSite{});
				hall.floor = kBridgeFloor;
				hall.left = layout.bedLeft;
				hall.right = layout.bedRight;
				hall.start = 3.;
				hall.end = hall.start + site.hallLength;
				for (const auto& platform : layout.platforms)
				{
					for (const auto& section : platform.sections)
					{
						const double z = (section.inner-frame.origin).dot(frame.along);
						if (z < 0 || z > hall.end+4.) { continue; }
						const double outer = x(section.point(platform.width));
						hall.left = Min(hall.left,outer);
						hall.right = Max(hall.right,outer);
					}
				}
				hall.gateZ = hall.start + 3.;
				hall.liftZ = hall.gateZ + Min(9.,site.hallLength*.43);
			}
			for (const auto& platform : layout.platforms)
			{
				hall.liftX << x(platform.at(frame,hall.liftZ,platform.width-1.22));
			}
			return hall;
		}
	}

	bool innerLane(const TrackEdge& edge, int index)
	{
		const auto& lane = edge.lanes[index];
		return Abs(Max(Abs(lane.centerAt(0.f)),Abs(lane.centerAt(1.f)))-TransportCrossSection::kIslandOffset)<.01f;
	}

	int stopDirection(const TrackNode& node, const TrackEdge& edge, bool forward)
	{
		const bool first = edge.id == Min(node.edgeIds[0],node.edgeIds[1]);
		return first == (forward == (edge.nodeA == node.id)) ? 0 : 1;
	}

	/// @brief 両端にホーム長を確保できる、連続した地上の広幅複々線に限定する。
	bool islandStation(const TrainNetwork& network, const TrackNode& node)
	{
		if (!node.isPassengerStation() || node.stationKind == StationKind::Underground || node.concourse
			|| node.edgeIds.size()!=2) { return false; }
		Vec3 first{};
		for (const int id : node.edgeIds)
		{
			const auto* edge = network.getEdge(id);
			if (!edge || edge->depotTrack || edge->useElevation || edge->tunnel || edge->length < kPlatformLength
				|| edge->lanes.size()!=4) { return false; }
			// 一閉塞に別駅のホームが重なると一方の指定で他方に着けなくなる。
			int previous = id;
			int next = edge->nodeA==node.id ? edge->nodeB : edge->nodeA;
			for (double run=0; run<kPlatformLength-.01;)
			{
				const auto* joint = network.getNode(next);
				if (!joint || joint->isPassengerStation()) { return false; }
				if (joint->edgeIds.size()!=2 || joint->isPortal()) { break; }
				const auto* part = network.getEdge(joint->edgeIds[0]==previous ? joint->edgeIds[1] : joint->edgeIds[0]);
				if (!part || part->length<.01 || part->id==id) { return false; }
				run += part->length;
				previous = part->id;
				next = part->nodeA==next ? part->nodeB : part->nodeA;
			}
			const bool fan = TransportCrossSection::stationFan(*edge);
			const float atStation = edge->nodeA==node.id ? 0.f : 1.f;
			if (fan && edge->length<TransportCrossSection::kStationStraight+TransportCrossSection::kFanLength) { return false; }
			int seen = 0;
			for (const auto& lane : edge->lanes)
			{
				const float x = lane.centerAt(atStation);
				const float opposite = fan ? (x<0 ? -.5f : .5f)*TransportCrossSection::kTrackSpacing : x;
				const float delta = Abs(x)-TransportCrossSection::kIslandOffset;
				if (lane.type!=LaneType::Rail || lane.bidirectional || lane.dir!=(x<0 ? LaneDir::Forward : LaneDir::Backward)
					|| Abs(opposite-lane.centerAt(1.f-atStation))>.01f || (Abs(delta)>.01f && Abs(delta-TransportCrossSection::kTrackSpacing)>.01f))
				{ return false; }
				seen |= 1 << ((x<0 ? 0 : 2) + (delta>1.f ? 1 : 0));
			}
			if (seen!=15) { return false; }
			const auto curve = network.getBezier(id);
			if (!curve) { return false; }
			const bool fromA = edge->nodeA==node.id;
			const Vec3 tangent = curve->tangentAt(fromA ? 0.f : curve->totalLength)*(fromA ? 1. : -1.);
			if (id==node.edgeIds.front()) { first=tangent.normalized(); }
			else if (first.dot(tangent.normalized())>-.9999) { return false; }
		}
		return stationMinimumRadius(network,node.id)>=kStationMinimumRadius;
	}

	Optional<StationLayout> stationLayout(const TrainNetwork& network, int station)
	{
		const auto frame = stationFrame(network,station);
		if (!frame) { return none; }
		const auto& node = *network.getNode(station);
		StationLayout layout{};
		layout.frame = *frame;
		layout.bedLeft = Math::Inf;
		layout.bedRight = -Math::Inf;
		std::array<Array<Approach>,2> ends;
		Array<int> incident = node.edgeIds;
		incident.sort();
		for (const int id : incident)
		{
			const auto* edge = network.getEdge(id);
			if (!edge || edge->depotTrack) { continue; }
			const auto first = network.getBezier(id);
			if (!first || first->totalLength < .01f) { continue; }
			const bool fromA = edge->nodeA == station;
			const double sign = first->tangentAt(fromA ? 0.f : first->totalLength).dot(frame->along) < 0 ? -1. : 1.;
			const double direction = fromA ? sign : -sign;
			const auto [left,right] = edge->structuralSpanAt(fromA ? 0.f : 1.f);
			layout.bedLeft = Min(layout.bedLeft,sign > 0 ? left * sign : right * sign);
			layout.bedRight = Max(layout.bedRight,sign > 0 ? right * sign : left * sign);
			for (size_t i = 0; i < edge->lanes.size(); ++i)
			{
				const auto& lane = edge->lanes[i];
				if (lane.type != LaneType::Rail) { continue; }
				const double center = lane.centerAt(fromA ? 0.f : 1.f) * sign;
				const double width = Abs(fromA ? lane.offsetA_R-lane.offsetA_L : lane.offsetB_R-lane.offsetB_L);
				// 往復の連続線や共用端を別の番線として数えない。
				if (layout.tracks.none([&](const StationTrack& track) { return Abs(track.center-center)<.05; }))
				{
					layout.tracks << StationTrack{id,static_cast<int>(i),center,width};
				}
			}
			auto& end = ends[direction > 0 ? 1 : 0];
			double run = 0;
			int current = station;
			HashSet<int> seen;
			while (edge && !edge->depotTrack && run < kPlatformLength-.01 && seen.insert(edge->id).second)
			{
				const auto curve = network.getBezier(edge->id);
				if (!curve || curve->totalLength < .01f) { break; }
				const bool forward = edge->nodeA == current;
				const double nextRun = Min(kPlatformLength,run + curve->totalLength);
				end << Approach{edge,*curve,run,nextRun,forward};
				current = forward ? edge->nodeB : edge->nodeA;
				run = nextRun;
				const auto* next = network.getNode(current);
				if (!next || next->type == TrackNodeType::Station || next->edgeIds.size() != 2) { break; }
				edge = network.getEdge(next->edgeIds[0] == edge->id ? next->edgeIds[1] : next->edgeIds[0]);
			}
		}
		layout.tracks.sort_by([](const auto& a, const auto& b) { return a.center < b.center; });
		const bool terminal = node.stationKind == StationKind::Terminal;
		const double width = terminal ? node.terminalSite.value_or(TerminalSite{}).platformWidth : kLocalWidth;
		const bool wide = islandStation(network,node);
		for (const int face : {-1,2,-2,1})
		{
			const bool island = Abs(face)==2;
			if (island && !wide) { continue; }
			const double side = face<0 ? -1. : 1.;
			if (side > 0 && layout.tracks.size() < 2) { continue; }
			Platform platform{side,island ? TransportCrossSection::kIslandOffset-kPlatformClearance : width,{},{}};
			for (size_t index = 0; index < ends.size(); ++index)
			{
				const auto& end = ends[index];
				if (end.isEmpty()) { continue; }
				// 併用軌道では車線を塞ぐ相対式ホームを設けない。
				if (end.any([](const Approach& part) { return part.edge->hasRoadLanes(); })) { continue; }
				Array<double> samples{0.};
				constexpr double kPitch = 4.;
				for (const auto& part : end)
				{
					const int steps = Max(1,static_cast<int>(Ceil((part.end-part.start)/kPitch)));
					for (int i = 1; i <= steps; ++i) { samples << Math::Lerp(part.start,part.end,static_cast<double>(i)/steps); }
				}
				samples.sort();
				if (index == 0) { samples.reverse(); }
				double last = -1;
				for (const double run : samples)
				{
					if (Abs(run-last)<.01) { continue; }
					const double direction = index == 0 ? -1. : 1.;
					auto point = outermost(end,*frame,run,direction,side,island);
					if (!point) { continue; }
					if (last >= 0)
					{
						const double distance = (last+run)*.5;
						const auto mid = outermost(end,*frame,distance,direction,side,island);
						if (!mid) { return none; }
						platform.segments << Platform::Segment{mid->edgeId,mid->lane,distance};
					}
					last = run;
					if (index==1 && run == 0 && !platform.sections.isEmpty())
					{
						auto& previous = platform.sections.back();
						if ((point->inner-previous.inner).dot(frame->right)*side > 0) { previous = *point; }
					}
					else { platform.sections << *point; }
				}
			}
			if (platform.sections.size() > 1) { layout.platforms << std::move(platform); }
		}
		if (layout.platforms.isEmpty()) { return none; }
		if (terminal || wide) { layout.hall = terminalHall(layout,node); }
		return layout;
	}

	Array<Array<Vec3>> stationPaths(const TrainNetwork& network, int station)
	{
		Array<Array<Vec3>> paths;
		if (const auto layout = stationLayout(network,station))
		{
			for (const auto& platform : layout->platforms)
			{
				Array<Vec3> path;
				for (const auto& section : platform.sections) { path << section.track; }
				if (platform.side > 0) { path.reverse(); }
				paths << std::move(path);
			}
		}
		return paths;
	}
	Optional<Frame> depotFrame(const TrainNetwork& network, const RailDepot& depot)
	{
		const auto* throat = network.getNode(depot.throatNodeId);
		const auto* end = depot.sidingNodes.isEmpty() ? nullptr : network.getNode(depot.sidingNodes.front());
		if (!throat || !end) { return none; }
		Vec3 along = end->position-throat->position; along.y = 0;
		if (along.lengthSq() < .001) { return none; }
		along.normalize(); return Frame{throat->position, along, {along.z,0,-along.x}};
	}
	ParcelGeometry::Quad rectangle(const Frame& frame, double left, double right, double start, double end)
	{
		const auto flat = [](Vec3 point) { return Vec2{point.x,point.z}; };
		return {flat(frame.point(left,0,start)),flat(frame.point(right,0,start)),flat(frame.point(right,0,end)),flat(frame.point(left,0,end))};
	}
	ParcelGeometry::Quad forecourtFootprint(const Frame& station,const StationForecourt& forecourt)
	{
		constexpr double kEntranceInset = 4;
		return rectangle({forecourt.origin,station.along,station.right},kEntranceInset - forecourt.size.x,kEntranceInset,0,forecourt.size.y);
	}
	namespace
	{
		// 駅舎の出口に横断道路が接している駅では、道を渡った先の街区に広場を設ける。
		constexpr std::array<double,3> kPlazaOffsets{0.0,16.0,32.0};
		/// @brief 主要駅の広場。バスとタクシーの回転広場と、歩行者の広場を並べて置ける大きさ。
		constexpr std::array<Vec2,3> kTerminalPlazas{Vec2{56,46},Vec2{50,40},Vec2{44,38}};
		constexpr double kSurveyStep = 4;
		/// @brief 広場の舗装は地表に沿うので、広いほど全体の高低差を許せる。
		double maximumRelief(Vec2 size) { return size.x >= 44 ? 2.6 : 1.5; }
		/// @brief 駅舎の階段を下りきった地表の位置。
		Vec3 localEntrance(const World& world,const Frame& frame,const Optional<StationConcourse>& concourse)
		{
			if (concourse)
			{
				// 高架下の駅ビルは、広場に面した壁の入口から地表のまま出入りする。
				constexpr double kEntranceInset = 4, kWallGap = .3;
				Vec3 door = frame.point(concourse->left - kEntranceInset - kWallGap,0,concourse->spans.front().x + 3);
				door.y = world.sampleHeight(static_cast<float>(door.x),static_cast<float>(door.z));
				return door;
			}
			constexpr double kStepRise = .18;
			constexpr double kStepRun = .28;
			constexpr double kStairStart = 22.3;
			constexpr double kStationFloor = 1.05;
			constexpr int kLandingIterations = 4;
			Vec3 entrance = frame.point(-12,0,40);
			for (int pass = 0; pass < kLandingIterations; ++pass)
			{
				const double ground = world.sampleHeight(static_cast<float>(entrance.x),static_cast<float>(entrance.z));
				const int steps = Max(1,static_cast<int>(Ceil(Max(kStepRise,frame.origin.y + kStationFloor - ground) / kStepRise)));
				entrance = frame.point(-12,0,kStairStart + steps * kStepRun);
			}
			entrance.y = world.sampleHeight(static_cast<float>(entrance.x),static_cast<float>(entrance.z));
			return entrance;
		}
		/// @brief 調査格子の隙間と通路の幅を見込んで川裏の法尻からも離す。
		bool outsideLevee(const World& world,Vec3 p)
		{
			const auto& rivers=world.rivers();
			const auto sample=rivers.nearest(p.xz(),RiverNetwork::kLeveeOuterToe+4.);
			return sample.reach<0 || !RiverNetwork::leveed(rivers.reaches[sample.reach]);
		}
		/// @brief 広場の地表の高低差 [m]。水辺や地図の外にかかるなら none。
		Optional<double> plazaRelief(const World& world,const Frame& surface,Vec2 size)
		{
			double low = Math::Inf, high = -Math::Inf;
			const int rows = static_cast<int>(Ceil(size.y / kSurveyStep)), columns = static_cast<int>(Ceil(size.x / kSurveyStep));
			for (int row = 0; row <= rows; ++row) { for (int column = 0; column <= columns; ++column)
			{
				const Vec3 p = surface.point(4 - size.x + size.x * column / columns,0,size.y * row / rows);
				if (p.x < 0 || p.z < 0 || p.x >= WORLD_SIZE || p.z >= WORLD_SIZE) { return none; }
				const double height = world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z));
				if (!outsideLevee(world,p) || height <= world.waterPlanningHeight(p.x,p.z) + 1) { return none; }
				low = Min(low,height); high = Max(high,height);
			} }
			return high - low;
		}
		/// @brief 広場のために取り除いてよい街路か。路線番号のある道と4車線以上の道は、町を通り抜ける道なので残す。
		bool isRemovableStreet(const RoadEdge& edge)
		{
			return (edge.roadType == RoadType::LocalRoad || edge.roadType == RoadType::Arterial) && edge.lanes.size() <= 2
				&& edge.routeIds.isEmpty() && !edge.useElevation && !edge.tunnel && !edge.leveeRoad && !edge.hasRailLanes();
		}
		HashSet<int> adjacentNodes(const RoadNetwork& roads,const Array<int>& edges)
		{
			HashSet<int> nodes;
			for (const int id : edges) { nodes.insert(roads.getEdge(id)->nodeA); nodes.insert(roads.getEdge(id)->nodeB); }
			return nodes;
		}
		/// @brief 街路を取り除いても、その両端が周りの道だけで行き来できるか。
		bool staysConnected(const RoadNetwork& roads,const Array<int>& removed)
		{
			constexpr size_t kMaximumVisited = 600;
			HashSet<int> targets;
			for (const int nodeId : adjacentNodes(roads,removed))
			{
				// 取り除く道しかつながっていない交差点は、一緒になくなる。
				if (roads.getNode(nodeId)->attachments.any([&](const auto& attachment) { return !removed.contains(attachment.edgeId); })) { targets.insert(nodeId); }
			}
			if (targets.empty()) { return false; }
			Array<int> pending{*targets.begin()}; HashSet<int> visited{pending.front()};
			size_t found = 0;
			for (size_t head = 0; head < pending.size() && head < kMaximumVisited; ++head)
			{
				if (targets.contains(pending[head]) && ++found == targets.size()) { return true; }
				for (const auto& attachment : roads.getNode(pending[head])->attachments)
				{
					const auto* edge = roads.getEdge(attachment.edgeId);
					if (!edge || !edge->hasRoadLanes() || removed.contains(edge->id)) { continue; }
					const int next = edge->nodeA == pending[head] ? edge->nodeB : edge->nodeA;
					if (visited.insert(next).second) { pending << next; }
				}
			}
			return false;
		}
	}
	/// @brief 最寄り街路から徒歩500m以内の街路延長を利用圏の指標にする。未接続の街区は算入しない。
	static double reachableStreets(const RoadNetwork& roads, const Frame& frame)
	{
		constexpr double kReach = 500., kAccess = 100., kSample = 25.;
		Optional<StationAccess::Entrance> entrance;
		Array<int> nearby;
		for (const auto& edge : roads.edges())
		{
			if (!StationAccess::isStreet(edge) || edge.useElevation || edge.tunnel) { continue; }
			const auto a = roads.getNode(edge.nodeA)->position.xz();
			if (a.distanceFromSq(frame.origin.xz()) > Square(kReach+edge.length)) { continue; }
			nearby << edge.id;
			if (a.distanceFromSq(frame.origin.xz()) > Square(kAccess+edge.length)) { continue; }
			const auto curve = roads.getBezier(edge.id);
			if (!curve) { continue; }
			const int n = Max(1,static_cast<int>(Ceil(edge.length/kSample)));
			for (int i = 0; i <= n; ++i)
			{
				const float arc = edge.length * i / n;
				const double distance = curve->positionAt(arc).xz().distanceFrom(frame.origin.xz());
				if (distance < kAccess && (!entrance || distance < entrance->distance))
				{
					entrance = StationAccess::Entrance{edge.id,arc,distance};
				}
			}
		}
		if (!entrance) { return 0; }
		const StationAccess walk{roads,{*entrance}};
		double length = 0;
		for (const int id : nearby)
		{
			const auto& edge = *roads.getEdge(id);
			const int n = Max(1,static_cast<int>(Ceil(edge.length/kSample)));
			for (int i = 0; i < n; ++i)
			{
				if (walk.metres(edge,edge.length*(i+.5)/n) < kReach) { length += static_cast<double>(edge.length)/n; }
			}
		}
		return length;
	}

	/// @brief ホームの乗降側は固定し、外側への拡幅分のみを敷地に合わせて削る。
	static TerminalSite surveyTerminal(const StationLayout& layout, const RoadNetwork& roads, const World& world,
		const ParcelRoadIndex& occupied, double clearance)
	{
		const auto& frame = layout.frame;
		const auto& settings = GenerationSettings::get();
		constexpr double kDenseStreets = 5000., kFullTracks = 4.;
		const double demand = Clamp(reachableStreets(roads,frame)/kDenseStreets,0.,1.);
		const double scale = Min(1.,layout.tracks.size()/kFullTracks);
		const double width = Clamp(settings.landmarks_terminalWidth*(.16+.055*demand+.045*scale),kLocalWidth,9.);
		const double length = Clamp(settings.landmarks_terminalLength*(.66+.28*demand+.20*scale),16.,kPlatformLength-6.);
		const auto fits = [&](double extra)
		{
			for (const auto& platform : layout.platforms)
			{
				for (size_t i = 1; i < platform.sections.size(); ++i)
				{
					const auto& a = platform.sections[i-1];
					const auto& b = platform.sections[i];
					const Vec3 p = a.point(extra), q = b.point(extra);
					const double ground = world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z));
					if (p.y-ground >= clearance) { continue; }
					if (ground < world.waterPlanningHeight(p.x,p.z)+1 || !outsideLevee(world,p)
						|| occupied.overlaps({a.inner.xz(),b.inner.xz(),q.xz(),p.xz()})) { return false; }
				}
			}
			return true;
		};
		if (fits(width)) { return {width,length}; }
		if (fits((width+kLocalWidth)*.5)) { return {(width+kLocalWidth)*.5,length*.8}; }
		return {kLocalWidth,16.};
	}

	Vec3 stationEntrance(const World& world, const StationLayout& layout, const TrackNode& node)
	{
		if (node.entrance) { return *node.entrance; }
		if (!layout.hall)
		{
			if (node.stationKind == StationKind::Underground)
			{
				Vec3 point = layout.frame.point(-12,0,8);
				point.y = world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.z));
				return point;
			}
			return localEntrance(world,node.concourse ? layout.frame : layout.localBuilding(),node.concourse);
		}
		const auto& hall = *layout.hall;
		Vec3 entrance = layout.frame.point(hall.left-4.3,0,hall.gateZ);
		entrance.y = world.sampleHeight(static_cast<float>(entrance.x),static_cast<float>(entrance.z));
		return entrance;
	}

	/// @brief 地上の直線複線を両側まとめて広げる。ホームと分岐器を一閉塞に収める。
	bool fitIslandApproaches(TrainNetwork& network, const World& world, int station)
	{
		using namespace TransportCrossSection;
		const auto* node = network.getNode(station);
		if (!node || !node->isPassengerStation() || node->stationKind==StationKind::Underground
			|| node->concourse || node->forecourt || node->edgeIds.size()!=2) { return false; }
		auto& roads = network.infrastructure();
		const auto frame = stationFrame(network,station);
		if (!frame) { return false; }
		Array<TrackEdge> proposed;
		for (const int id : node->edgeIds)
		{
			const auto* edge = network.getEdge(id);
			if (!edge || edge->length<kStationStraight+kFanLength || edge->useElevation || edge->tunnel
				|| edge->depotTrack || edge->lanes.size()!=2 || edge->parts.size()!=1 || !edge->isRoadbedBuilt()) { return false; }
			const bool wideA = edge->nodeA==station;
			const int far = wideA ? edge->nodeB : edge->nodeA;
			const auto* joint = network.getNode(far);
			if (!joint || joint->type!=TrackNodeType::Joint || joint->edgeIds.size()!=2) { return false; }
			const auto* main = network.getEdge(joint->edgeIds[0]==id ? joint->edgeIds[1] : joint->edgeIds[0]);
			if (!main || main->lanes.size()!=2 || main->depotTrack) { return false; }
			const auto curve = network.getBezier(id);
			const auto beyond = network.getBezier(main->id);
			if (!curve || !beyond) { return false; }
			const Vec3 axis = frame->along * (id==Min(node->edgeIds[0],node->edgeIds[1]) ? 1. : -1.);
			const auto aligned = [&](Vec3 tangent)
			{
				tangent.y = 0;
				return tangent.normalized().dot(axis)>.99999;
			};
			const bool onward = main->nodeA==far;
			if (!aligned(beyond->tangentAt(onward ? 0.f : beyond->totalLength)*(onward ? 1. : -1.))) { return false; }
			for (int sample=0; sample<=16; ++sample)
			{
				if (!aligned(curve->tangentAt(curve->totalLength*sample/16.f)*(wideA ? 1. : -1.))) { return false; }
			}
			for (const auto* section : {edge,main})
			{
				for (const bool forward : {true,false})
				{
					const int index = railLane(*section,forward);
					if (index<0) { return false; }
					const auto& lane = section->lanes[index];
					if (lane.bidirectional || lane.reservedBy>=0 || Abs(travelOffset(lane,forward,true)+kTrackSpacing*.5f)>.01f
						|| Abs(travelOffset(lane,forward,false)+kTrackSpacing*.5f)>.01f) { return false; }
				}
			}
			TrackEdge candidate = *edge;
			RailProfile profile{RailTracks::Quadruple};
			profile.island = true;
			railway(candidate,profile);
			candidate.parts.front().defId = edge->parts.front().defId;
			for (auto& lane : candidate.lanes)
			{
				const auto& source = edge->lanes[railLane(*edge,lane.dir==LaneDir::Forward)];
				lane.sleeper = source.sleeper;
				lane.railCondition = source.railCondition;
				(wideA ? lane.offsetB_L : lane.offsetA_L) = source.offsetA_L;
				(wideA ? lane.offsetB_R : lane.offsetA_R) = source.offsetA_R;
			}
			proposed << std::move(candidate);
		}
		if (reachableStreets(roads,*frame)<=0) { return false; }
		const ParcelRoadIndex occupied{roads,true,false};
		const double reach = Max(proposed[0].length,proposed[1].length);
		const auto yard = rectangle(*frame,-21,21,-kStationStraight,kStationStraight);
		const auto trackSpace = rectangle(*frame,-12,12,-reach,reach);
		for (const auto& other : network.edges())
		{
			if (node->edgeIds.contains(other.id)) { continue; }
			const auto curve = network.getBezier(other.id);
			if (!curve || curve->positionAt(0).distanceFrom(frame->origin)>reach+other.length+40.) { continue; }
			bool conflict = false;
			ParcelRoadGeometry::forEachRibbon(other,*curve,[&](const ParcelGeometry::Quad& ribbon)
			{
				const bool adjoining = node->edgeIds.any([&](int id)
				{
					const auto& approach = *network.getEdge(id);
					const int joint = approach.nodeA==station ? approach.nodeB : approach.nodeA;
					return other.nodeA==joint || other.nodeB==joint;
				});
				conflict |= ParcelGeometry::overlaps(ribbon,yard) || (!adjoining && ParcelGeometry::overlaps(ribbon,trackSpace));
			});
			if (conflict) { return false; }
		}
		const int last = WORLD_CHUNKS*ZONE_CELLS-1;
		const int limit = static_cast<int>((reach+100)/16)+1;
		const int cx = static_cast<int>(frame->origin.x/16), cz = static_cast<int>(frame->origin.z/16);
		for (int z=Max(0,cz-limit); z<=Min(last,cz+limit); ++z)
		for (int x=Max(0,cx-limit); x<=Min(last,cx+limit); ++x)
		{
			const auto* chunk = world.getChunk({x/ZONE_CELLS,z/ZONE_CELLS});
			if (!chunk) { continue; }
			const auto& building = chunk->buildingGrid[{x%ZONE_CELLS,z%ZONE_CELLS}];
			if (building.type==BuildingType::None) { continue; }
			const auto lot = ParcelGeometry::footprint({(x+.5)*16+building.offsetX,(z+.5)*16+building.offsetZ},
				buildingFootprintXZ(building.type)*.5,building.angle);
			if (ParcelGeometry::overlaps(lot,yard) || ParcelGeometry::overlaps(lot,trackSpace)) { return false; }
		}
		for (const auto& edge : proposed)
		{
			const auto curve = *network.getBezier(edge.id);
			const bool fromA = edge.nodeA==station;
			const int steps = static_cast<int>(Ceil(edge.length/4.));
			for (int i=0; i<steps; ++i)
			{
				const float arc = edge.length*i/steps;
				const Vec3 a = curve.positionAt(fromA ? arc : edge.length-arc);
				const Vec3 b = curve.positionAt(fromA ? edge.length*(i+1)/steps : edge.length*(steps-i-1)/steps);
				const Vec3 half = frame->right*(arc<kStationStraight ? 21. : 12.);
				if (occupied.overlaps({(a-half).xz(),(a+half).xz(),(b+half).xz(),(b-half).xz()})) { return false; }
				for (const double side : {-1.,-.5,0.,.5,1.})
				{
					const Vec3 p = a+half*side;
					const double y = world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z));
					if (Abs(p.y-y)>1.5 || y<=world.waterPlanningHeight(p.x,p.z)+1 || !outsideLevee(world,p)) { return false; }
				}
			}
		}
		for (auto& edge : proposed) { std::swap(*network.getEdge(edge.id),edge); }
		if (!islandStation(network,*node))
		{
			for (auto& edge : proposed) { std::swap(*network.getEdge(edge.id),edge); }
			return false;
		}
		for (const int id : {station,proposed[0].nodeA==station ? proposed[0].nodeB : proposed[0].nodeA,
			proposed[1].nodeA==station ? proposed[1].nodeB : proposed[1].nodeA})
		{
			roads.updateNodeCutoffs(id);
			roads.rebuildLaneConnections(id);
		}
		return true;
	}

	int prepareConcourses(TrainNetwork& network,const World& world,const RoadNetwork& roads)
	{
		constexpr double kStep = 2, kApron = 2.5, kMinimumSpan = 10, kLocalLength = 44, kGroundRelief = .8;
		const double clearance = GenerationSettings::get().railway_stationConcourseHeight - kGroundRelief;
		const ParcelRoadIndex occupied{roads,false,false};
		Array<int> stations;
		for (const auto& node : network.nodes()) { if (node.isPassengerStation() && node.stationKind != StationKind::Underground) { stations << node.id; } }
		int created = 0;
		for (const int id : stations)
		{
			auto* node = network.getNode(id);
			auto layout = stationLayout(network,id);
			if (!layout) { continue; }
			if (node->stationKind == StationKind::Terminal)
			{
				node->terminalSite = surveyTerminal(*layout,roads,world,occupied,clearance);
				layout->platforms.front().width = node->terminalSite->platformWidth;
				layout->platforms.back().width = node->terminalSite->platformWidth;
				DBG_LOG(U"[TerminalSite] id={} position={} tracks={} bed=[{:.2f},{:.2f}] platforms={} width={:.2f} hall={:.1f}"_fmt(
					id,node->position,layout->tracks.size(),layout->bedLeft,layout->bedRight,layout->platforms.size(),
					node->terminalSite->platformWidth,node->terminalSite->hallLength));
			}
			const auto* frame = &layout->frame;
			// ホームの外側の端。駅フレームの奥行きごとに左右の幅を調べ、線路が曲がり始めたところで建物を止める。
			constexpr int kHalf = static_cast<int>(kPlatformLength / kStep), kRows = kHalf * 2;
			Array<Vec2> sides(kRows,Vec2{Math::Inf,-Math::Inf});
			for (const auto& platform : layout->platforms)
			{
				for (const auto& section : platform.sections)
				{
					const Vec3 delta = section.inner - frame->origin;
					const Vec3 outer = section.point(platform.width) - frame->origin;
					const double z = delta.dot(frame->along); if (Abs(z) > kPlatformLength + kStep) { continue; }
					const int middle = static_cast<int>(Floor(z / kStep)) + kHalf;
					for (int row = Max(0,middle - 2); row <= Min(kRows - 1,middle + 2); ++row)
					{
						for (const double x : {outer.dot(frame->right),layout->bedLeft,layout->bedRight}) { sides[row].x = Min(sides[row].x,x); sides[row].y = Max(sides[row].y,x); }
					}
				}
			}
			if (!std::isfinite(sides[kHalf].x)) { continue; }
			StationConcourse concourse{sides[kHalf].x,sides[kHalf].y,{},{}};
			const double wanted = node->terminalSite ? Min(kPlatformLength,node->terminalSite->hallLength * 1.5) : kLocalLength;
			double built = 0; Optional<double> start;
			// 道路と水面を避け、床から線路までの高さが足りる区間か。
			const auto open = [&](int row,double height)
			{
				const double z = (row - kHalf) * kStep;
				if (row < 0 || row + 1 >= kRows) { return false; }
				if (!(Abs(sides[row].x - concourse.left) < 1 && Abs(sides[row].y - concourse.right) < 1)
					|| occupied.overlaps(rectangle(*frame,concourse.left - kApron,concourse.right + kApron,z,z + kStep))) { return false; }
				for (const double x : {concourse.left,(concourse.left+concourse.right)*.5,concourse.right})
				{
					const Vec3 p = frame->point(x,0,z); const double ground = world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z));
					if (!outsideLevee(world,p) || frame->origin.y - ground < height || ground <= world.waterPlanningHeight(p.x,p.z) + 1) { return false; }
				}
				return true;
			};
			for (int row = kHalf + 1; row <= kRows; ++row)
			{
				const double z = (row - kHalf) * kStep;
				const bool clear = built + (start ? z - *start : 0) < wanted && open(row,clearance);
				if (clear && !start) { start = z; }
				if (!clear && start)
				{
					if (z - *start >= kMinimumSpan) { concourse.spans << Vec2{*start,z}; built += z - *start; }
					start.reset();
				}
			}
			constexpr double kYardClearance = 2.5, kMinimumYard = 6;
			for (int row = 0; row <= kRows; ++row)
			{
				const double z = (row - kHalf) * kStep;
				const bool clear = open(row,kYardClearance) && !concourse.spans.any([&](Vec2 span) { return z + kStep > span.x && z < span.y; });
				if (clear && !start) { start = z; }
				if (!clear && start) { if (z - *start >= kMinimumYard) { concourse.yards << StationYard{concourse.left,concourse.right,*start,z}; } start.reset(); }
			}
			const Vec3 below = frame->point(0,0,20);
			DBG_LOG(U"[StationConcourse] id={} name={} rise={:.1f} width={:.1f} spans={} length={:.0f}"_fmt(id,node->name,
				frame->origin.y - world.sampleHeight(static_cast<float>(below.x),static_cast<float>(below.z)),concourse.right - concourse.left,concourse.spans.size(),built));
			if (concourse.spans.isEmpty()) { continue; }
			node->concourse = std::move(concourse); ++created;
		}
		return created;
	}
	int reserveForecourts(const TrainNetwork& network,const World& world,RoadNetwork& roads)
	{
		constexpr double kSearchRadius = 400;
		int reserved = 0;
		for (const auto& node : network.nodes())
		{
			if (!node.isPassengerStation() || node.stationKind != StationKind::Terminal || node.forecourt) { continue; }
			const auto layout = stationLayout(network,node.id);
			if (!layout) { continue; }
			const auto* frame = &layout->frame;
			const Vec3 entrance = stationEntrance(world,*layout,node);
			struct Street { int id; double length; bool removable; Array<ParcelGeometry::Quad> ribbon; };
			Array<Street> streets;
			for (const auto& edge : roads.edges())
			{
				if (edge.id < 0 || !edge.isRoadbedBuilt() || edge.useElevation) { continue; }
				const Vec3 a = roads.getNode(edge.nodeA)->position, b = roads.getNode(edge.nodeB)->position;
				if (Min(Vec2{a.x - entrance.x,a.z - entrance.z}.length(),Vec2{b.x - entrance.x,b.z - entrance.z}.length()) > kSearchRadius) { continue; }
				const auto curve = roads.getBezier(edge.id); if (!curve || curve->totalLength < .1f) { continue; }
				Street street{edge.id,curve->totalLength,isRemovableStreet(edge),{}};
				ParcelRoadGeometry::forEachRibbon(edge,*curve,[&](const ParcelGeometry::Quad& quad) { street.ribbon << quad; });
				streets << std::move(street);
			}
			Optional<std::pair<double,Array<int>>> best;
			int blocked = 0, uneven = 0, severed = 0, blocker = -1;
			for (const Vec2 size : kTerminalPlazas)
			{
				for (const double offset : kPlazaOffsets)
				{
					Vec3 origin = entrance + frame->along * offset;
					origin.y = world.sampleHeight(static_cast<float>(origin.x),static_cast<float>(origin.z));
					const auto relief = plazaRelief(world,{origin,frame->along,frame->right},size);
					if (!relief || *relief > maximumRelief(size)) { ++uneven; continue; }
					const auto footprint = forecourtFootprint(*frame,StationForecourt{origin,size,{}});
					Array<int> removed; double cost = offset; bool clear = true;
					for (const auto& street : streets)
					{
						if (!street.ribbon.any([&](const auto& quad) { return ParcelGeometry::overlaps(footprint,quad); })) { continue; }
						if (!street.removable) { clear = false; blocker = street.id; break; }
						removed << street.id; cost += street.length;
					}
					if (!clear) { ++blocked; continue; }
					if (!removed.isEmpty() && !staysConnected(roads,removed)) { ++severed; continue; }
					// 途中で切れて行き止まりになる道が出る置き方は、できるだけ避ける。
					constexpr double kDeadEndCost = 80;
					for (const int nodeId : adjacentNodes(roads,removed))
					{
						const auto rest = roads.getNode(nodeId)->attachments.count_if([&](const auto& attachment) { return !removed.contains(attachment.edgeId); });
						cost += rest == 1 ? kDeadEndCost : 0;
					}
					if (!best || cost < best->first) { best = std::pair{cost,std::move(removed)}; }
				}
				if (best) { break; }
			}
			DebugLog::print(U"[StationPlaza] id={} position={} reserved={} removedStreets={} arterialBlocked={} uneven={} severed={} blocker={}"_fmt(
				node.id,entrance,best.has_value(),best ? best->second.size() : 0,blocked,uneven,severed,blocker));
			if (!best) { continue; }
			++reserved;
			for (const int id : best->second)
			{
				const int ends[2] = {roads.getEdge(id)->nodeA,roads.getEdge(id)->nodeB};
				roads.removeEdge(id);
				for (const int end : ends) { if (const auto* rest = roads.getNode(end); rest && rest->attachments.isEmpty()) { roads.removeNode(end); } }
			}
		}
		return reserved;
	}
	void prepareForecourts(TrainNetwork& network,const World& world,const RoadNetwork& roads)
	{
		constexpr double kMaximumStreetDistance = 100;
		const ParcelRoadIndex occupied{roads,false,false};
		Array<int> stations;
		for (const auto& node : network.nodes()) { if (node.isPassengerStation()) { stations << node.id; } }
		int created = 0;
		for (const int id : stations)
		{
			auto* node = network.getNode(id);
			if (node->stationKind == StationKind::Underground || node->forecourt) { continue; }
			const auto layout = stationLayout(network,id);
			if (!layout) { continue; }
			const auto* frame = &layout->frame;
			const Vec3 entrance = stationEntrance(world,*layout,*node);
			if (layout->hall) { node->entrance = entrance; }
			const double streetLimit = layout->hall ? layout->hall->left : Min(-8.,layout->bedLeft);
			const Array<Vec2> sizes = node->stationKind == StationKind::Terminal
				? Array<Vec2>{kTerminalPlazas[0],kTerminalPlazas[1],kTerminalPlazas[2],{38,42},{28,32},{20,24},{14,18},{12,14},{10,16}} : Array<Vec2>{{24,28},{20,24},{14,18},{12,14},{10,16}};
			int roadOverlap = 0, uneven = 0, noStreet = 0, blockedPath = 0;
			for (size_t attempt = 0; attempt < kPlazaOffsets.size() * sizes.size() && !node->forecourt; ++attempt)
			{
				const Vec2 size = sizes[attempt % sizes.size()];
				Vec3 origin = entrance + frame->along * kPlazaOffsets[attempt / sizes.size()];
				origin.y = world.sampleHeight(static_cast<float>(origin.x),static_cast<float>(origin.z));
				const Frame surface{origin,frame->along,frame->right};
				StationForecourt proposed{origin,size,{}};
				const auto footprint = forecourtFootprint(*frame,proposed);
				if (occupied.overlaps(footprint)) { ++roadOverlap; continue; }
				const auto relief = plazaRelief(world,surface,size);
				if (!relief || *relief > maximumRelief(size)) { ++uneven; continue; }
				// 道路中心ではなく広場側の歩道端へ接続する。線路を横断する接続は除外。
				// 最寄りの道へ別の道路を横切らずに歩けない場合は、次に近い道を試す。
				const Vec3 center = surface.point(4 - size.x * .5,0,size.y * .5);
				Array<std::pair<double,Vec3>> candidates;
				for (const auto& edge : roads.edges())
				{
					if (edge.id < 0 || !edge.hasRoadLanes() || !edge.isRoadbedBuilt() || edge.useElevation || edge.tunnel || edge.roadType == RoadType::Expressway) { continue; }
					const auto curve = roads.getBezier(edge.id); if (!curve) { continue; }
					const int samples = Max(1,static_cast<int>(Ceil(curve->totalLength / kSurveyStep)));
					Optional<std::pair<double,Vec3>> best;
					for (int sample = 0; sample <= samples; ++sample)
					{
						const float arc = curve->totalLength * sample / samples;
						Vec3 p = curve->positionAt(arc); const Vec3 right = tangentToRight(curve->tangentAt(arc));
						p += right * ((center - p).dot(right) > 0 ? 1 : -1) * (edge.totalWidth() * .5 - .5);
						if ((p - frame->origin).dot(frame->right) > streetLimit) { continue; }
						const double distance = Vec2{p.x - center.x,p.z - center.z}.lengthSq();
						if (distance < Square(kMaximumStreetDistance) && (!best || distance < best->first))
						{
							p.y = world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z)); best = std::pair{distance,p};
						}
					}
					if (best) { candidates << *best; }
				}
				if (candidates.isEmpty()) { ++noStreet; continue; }
				candidates.sort_by([](const auto& a,const auto& b) { return a.first < b.first; });
				Optional<Vec3> access;
				constexpr size_t kMaximumAccessCandidates = 6;
				for (size_t index = 0; index < Min(candidates.size(),kMaximumAccessCandidates) && !access; ++index)
				{
					const Vec3 target = candidates[index].second;
					Vec3 previous = center; previous.y = world.sampleHeight(static_cast<float>(center.x),static_cast<float>(center.z));
					const int samples = Max(1,static_cast<int>(Ceil(Sqrt(candidates[index].first) / kSurveyStep)));
					constexpr double kMaximumWalkGrade = .12;
					constexpr double kConnectionHalfWidth = 1.5;
					bool walkable = true;
					for (int sample = 1; sample <= samples && walkable; ++sample)
					{
						Vec3 point = center.lerp(target,static_cast<double>(sample) / samples);
						point.y = world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.z));
						walkable = outsideLevee(world,point) && point.y > world.waterPlanningHeight(point.x,point.z) + 1
							&& Abs(point.y - previous.y) <= Vec2{point.x - previous.x,point.z - previous.z}.length() * kMaximumWalkGrade
							&& (sample + 1 >= samples || !occupied.overlaps(ParcelGeometry::footprint({point.x,point.z},kConnectionHalfWidth,0)));
						previous = point;
					}
					if (walkable) { access = target; }
				}
				if (!access) { ++blockedPath; continue; }
				proposed.streetAccess = *access; node->forecourt = proposed; node->entrance = entrance; ++created;
				DBG_LOG(U"[StationForecourt] id={} name={} position={} offset={} size={} street={} relief={}"_fmt(id,node->name,entrance,kPlazaOffsets[attempt / sizes.size()],size,*access,*relief));
				break;
			}
			if (!node->forecourt)
			{
				DBG_LOG(U"[StationForecourt] id={} position={} reason=no-clear-ground-with-street-access roadOverlap={} uneven={} noStreet={} blockedPath={}"_fmt(
					id,node->position,roadOverlap,uneven,noStreet,blockedPath));
			}
		}
		DBG_LOG(U"[StationForecourt] created={} stations={}"_fmt(created,stations.size()));
	}
	Array<Vec3> stationPiers(const TrainNetwork& network,const Frame& frame)
	{
		Array<Vec3> piers;
		const auto& roads=network.infrastructure();
		for (const auto& object : roads.objects())
		{
			if (object.id<0 || object.type!=RoadObjectType::Pier) { continue; }
			const auto* edge=roads.getEdge(object.parentEdgeId);
			if (!edge || roads.getNode(edge->nodeA)->position.distanceFrom(frame.origin)>edge->length+150.) { continue; }
			const auto curve=roads.getBezier(edge->id);
			if (!curve) { continue; }
			for (const auto& column : PierLayout::columnsOf(*edge,*curve,object))
			{
				const Vec3 offset=column.position-frame.origin;
				if (offset.lengthSq()<Square(140.)) { piers << Vec3{offset.dot(frame.right),column.footingHalf,offset.dot(frame.along)}; }
			}
		}
		return piers;
	}

	/// @brief 高架下の空地を歩道際まで舗装し、交差点を外して車路の取付位置を確定する。
	static void prepareParking(TrainNetwork& network,const World& world,const RoadNetwork& roads,const ParcelRoadIndex& occupied)
	{
		for (const auto& record : network.nodes())
		{
			if (!record.concourse || record.concourse->yards.isEmpty()) { continue; }
			const auto base=stationFrame(network,record.id);
			if (!base) { continue; }
			auto* station=network.getNode(record.id);
			const auto& site=*station->concourse;
			const auto piers=stationPiers(network,*base);
			const auto available=[&](double left,double right,double from,double to)
			{
				const auto strip=rectangle(*base,left,right,from,to);
				if (occupied.overlaps(strip)) { return false; }
				if (station->forecourt && ParcelGeometry::overlaps(strip,forecourtFootprint(*base,*station->forecourt))) { return false; }
				for (double x=left;x<right+3.;x+=3.) for (double z=from;z<to+3.;z+=3.)
				{
					const Vec3 p=base->point(Min(x,right),0,Min(z,to));
					const double ground=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z));
					if (ground<=world.waterPlanningHeight(p.x,p.z)+1 || !outsideLevee(world,p) || base->origin.y-ground<2.5) { return false; }
				}
				return true;
			};
			for (auto& yard : station->concourse->yards)
			{
				// 駅舎の壁から高架端、さらに街路まで続く帯状の余地を埋める。
				while (yard.left>site.left-18 && available(yard.left-.25,yard.left,yard.start,yard.end)) { yard.left-=.25; }
				while (yard.right<site.right+18 && available(yard.right,yard.right+.25,yard.start,yard.end)) { yard.right+=.25; }
				const auto freeEnd=[&](double a,double b)
				{
					return site.spans.none([&](Vec2 span) { return b>span.x && a<span.y; })
						&& site.yards.none([&](const StationYard& other) { return &other!=&yard && b>other.start && a<other.end; })
						&& available(yard.left,yard.right,a,b);
				};
				for (int i=0;i<32 && freeEnd(yard.start-.25,yard.start);++i) { yard.start-=.25; }
				for (int i=0;i<32 && freeEnd(yard.end,yard.end+.25);++i) { yard.end+=.25; }
				// 接道できない高架の端では農地や宅地まで舗装を延ばさない。
				const auto trimApron=[&]
				{
					yard.left=Max(yard.left,site.left-1.25);
					yard.right=Min(yard.right,site.right+1.25);
				};
				if (yard.end-yard.start<10) { trimApron(); continue; }
				double best=Math::Inf;
				for (const auto& edge : roads.edges())
				{
					if (edge.id<0 || edge.tunnel || edge.useElevation || edge.farmAccess || !edge.hasRoadLanes() ||
						!edge.isRoadbedBuilt() || edge.roadType==RoadType::Expressway || edge.leveeRoad) { continue; }
					if (roads.getNode(edge.nodeA)->position.distanceFrom(base->origin)>edge.length+135.) { continue; }
					const auto curve=roads.getBezier(edge.id);
					if (!curve) { continue; }
					const float first=Max(3.f,edge.cutoffA+1.5f), last=curve->totalLength-Max(3.f,edge.cutoffB+1.5f);
					for (float arc=first;arc<=last;arc+=1.5f)
					{
						const Vec3 p=curve->positionAt(arc), delta=p-base->origin;
						const double x=delta.dot(base->right),z=delta.dot(base->along);
						const double half=edge.totalWidth()*.5;
						if (x<yard.left-half-12 || x>yard.right+half+12 || z<yard.start-half-12 || z>yard.end+half+12) { continue; }
						const bool across=z<yard.start || z>yard.end;
						const double endZ=z<yard.start ? yard.start : yard.end;
						const Vec2 gate=across ? Vec2{yard.aisle(x),endZ}
							: Vec2{x<yard.middle() ? yard.left : yard.right,Clamp(z,yard.start+3.4,yard.end-3.4)};
						const Vec2 offset=Vec2{x,z}-gate;
						const double distance=offset.length();
						if (distance<half-.5 || distance>half+10) { continue; }
						const Vec3 normal=tangentToRight(curve->tangentAt(arc));
						const Vec2 direction=offset/distance;
						if (Abs(direction.dot(Vec2{normal.dot(base->right),normal.dot(base->along)}))<.89 ||
							Abs(across ? direction.y : direction.x)<.88) { continue; }
						const Vec2 curb=gate+direction*Max(.1,distance-half+.3);
						const double cost=distance-half+(across ? Abs(x-gate.x) : 4.+.08*Min(z-yard.start,yard.end-z));
						if (cost>=best) { continue; }
						bool clear=true;
						for (double t=0;t<=1;t+=.2)
						{
							const Vec2 q=gate.lerp(curb,t);
							const Vec3 v=base->point(q.x,0,q.y);
							if (!outsideLevee(world,v) || world.sampleHeight(static_cast<float>(v.x),static_cast<float>(v.z))<=world.waterPlanningHeight(v.x,v.z)+1
								|| site.spans.any([&](Vec2 span) { return q.x>=site.left && q.x<=site.right && q.y>span.x && q.y<span.y; })) { clear=false; break; }
						}
						if (!clear) { continue; }
						StationYard candidate=yard;
						candidate.gate=gate; candidate.curb=curb; candidate.edgeId=edge.id; candidate.arc=arc;
						const auto usable=candidate.layout(piers).spaces.size();
						if (!usable) { continue; }
						// 入口が橋脚の真横だと、横断通路を渡れず片側しか使えない。
						const double score=cost+12./usable;
						if (score<best) { best=score; yard=candidate; }
					}
				}
				if (yard.edgeId<0) { trimApron(); }
				DBG_LOG(U"[StationParking] station={} origin={} bounds=({:.1f},{:.1f},{:.1f},{:.1f}) gate={} edge={} spaces={}"_fmt(
					record.id,base->origin,yard.left,yard.right,yard.start,yard.end,yard.gate,yard.edgeId,yard.layout(piers).spaces.size()));
			}
		}
	}
	/// @brief 拡張後の広場正面で、向かいの通りの軸か、交差点から離れた歩道際に出入口を合わせる。
	static void alignTransitGate(const Frame& frame,StationForecourt& site,const World& world,const RoadNetwork& roads)
	{
		const auto layout=transitCircle(frame,site);
		const double left=4.-site.size.x;
		if (layout.street.x>=layout.pavement.x || layout.pavement.h<44.) { return; }
		const double end=layout.pavement.y+layout.radius+kTransitApproachWidth*.5;
		double best=Math::Inf;
		Vec3 access=site.streetAccess;
		const auto consider=[&](Vec3 p,bool straight)
		{
			const Vec3 delta=p-site.origin;
			const double x=delta.dot(frame.right),z=delta.dot(frame.along);
			if (x>left+.5 || x<left-6. || z<end || z>site.size.y-end) { return; }
			const double score=Abs(z-site.size.y*.5)+Abs(x-left)+(straight ? 0. : 16.);
			if (score>=best) { return; }
			// 車道の両端まで堤防と水面を避ける。道路側の高さも地表から取り直す。
			for (const double side : {-kTransitApproachWidth*.5,0.,kTransitApproachWidth*.5})
			{
				double previous=0;
				for (double u=0;u<=1;u+=.25)
				{
					Vec3 q=p+frame.along*side+frame.right*((left+5.-x)*u);
					q.y=world.sampleHeight(static_cast<float>(q.x),static_cast<float>(q.z));
					if (!outsideLevee(world,q) || q.y<=world.waterPlanningHeight(q.x,q.z)+1
						|| (u>0 && Abs(q.y-previous)>(left+5.-x)*.25*.12)) { return; }
					previous=q.y;
					if (u==0 && side==0) { p.y=q.y; }
				}
			}
			access=p;
			best=score;
		};
		for (const auto& edge : roads.edges())
		{
			if (!StationAccess::isStreet(edge) || edge.tunnel || edge.useElevation || edge.leveeRoad) { continue; }
			const auto* start=roads.getNode(edge.nodeA);
			if (!start || start->position.distanceFrom(site.streetAccess)>edge.length+42.) { continue; }
			const auto curve=roads.getBezier(edge.id);
			if (!curve) { continue; }
			// 既に広場に面している通りに限定し、別の街区を横断する接続は作らない。
			const double curb=edge.totalWidth()*.5-.5;
			const auto at=[&](float arc) { return curve->positionAt(arc)+frame.right*curb; };
			const auto project=[&](Vec3 target)
			{
				float arc=curve->totalLength*.5f;
				for (int i=0;i<4;++i)
				{
					arc=Clamp(arc+static_cast<float>((target-at(arc)).dot(curve->tangentAt(arc))),0.f,curve->totalLength);
				}
				return arc;
			};
			const float orig=project(site.streetAccess);
			if (at(orig).xz().distanceFrom(site.streetAccess.xz())>1.8 || Abs(curve->tangentAt(orig).dot(frame.along))<.95) { continue; }
			for (const int junction : {edge.nodeA,edge.nodeB})
			{
				const auto* node=roads.getNode(junction);
				if (!node) { continue; }
				for (const int id : node->edgeIds())
				{
					const auto* cross=roads.getEdge(id);
					if (!cross || !StationAccess::isStreet(*cross) || cross->useElevation || cross->tunnel || cross->leveeRoad
						|| cross->length<Max(23.f,cross->cutoffA+cross->cutoffB+12.5f)) { continue; }
					const auto* other=roads.getNode(cross->nodeA==junction ? cross->nodeB : cross->nodeA);
					if (other && (node->position-other->position).dot(frame.right)>cross->length*.95)
					{
						consider(node->position+frame.right*curb,true);
					}
				}
			}
			const float low=edge.cutoffA+8.6f,high=edge.length-edge.cutoffB-8.6f;
			if (low>=high) { continue; }
			const Vec3 center=site.origin+frame.right*left+frame.along*(site.size.y*.5);
			consider(at(Clamp(project(center),low,high)),false);
		}
		site.streetAccess=access;
	}
	void extendForecourts(TrainNetwork& network,const World& world,const RoadNetwork& roads)
	{
		constexpr double kStep = 2, kMaximumWidth = 80, kMaximumDepth = 64, kMaximumGain = 24;
		Array<int> stations;
		for (const auto& node : network.nodes()) { if (node.isPassengerStation() && node.forecourt && hasTransitCircle(*node.forecourt)) { stations << node.id; } }
		const ParcelRoadIndex occupied{roads,false,false};
		for (const int id : stations)
		{
			const auto frame = stationFrame(network,id); if (!frame) { continue; }
			auto& site = *network.getNode(id)->forecourt; const Vec2 before = site.size;
			const auto fits = [&](Vec2 size)
			{
				if (size.x > kMaximumWidth || size.y > kMaximumDepth) { return false; }
				const auto relief = plazaRelief(world,{site.origin,frame->along,frame->right},size);
				return relief && *relief <= maximumRelief(size) && !occupied.overlaps(forecourtFootprint(*frame,StationForecourt{site.origin,size,{}}));
			};
			// 街路に届くまで広げる。遠くに街路しかない側は、建物を建てる土地として残す。
			for (const Vec2 direction : {Vec2{kStep,0},Vec2{0,kStep}})
			{
				Vec2 size = site.size;
				while (fits(size + direction)) { size += direction; }
				if ((size - site.size).length() <= kMaximumGain && size != site.size) { site.size = size; }
			}
			alignTransitGate(*frame,site,world,roads);
			DBG_LOG(U"[StationForecourt] id={} extended={} to={}"_fmt(id,before,site.size));
		}
		prepareParking(network,world,roads,occupied);
	}
	Array<ParcelGeometry::Quad> footprints(const TrainNetwork& network)
	{
		Array<ParcelGeometry::Quad> result;
		for (const auto& node : network.nodes())
		{
			if (!node.isPassengerStation()) { continue; }
			if (node.stationKind==StationKind::Underground && node.entrance)
			{
				if (const auto frame=stationFrame(network,node.id))
				{
					result << rectangle({*node.entrance,frame->along,frame->right},-5,5,-5,5);
				}
				continue;
			}
			const auto layout = stationLayout(network,node.id);
			if (!layout) { continue; }
			for (const auto& platform : layout->platforms)
			{
				for (size_t i = 1; i < platform.sections.size(); ++i)
				{
					const auto& a = platform.sections[i-1];
					const auto& b = platform.sections[i];
					constexpr double kMargin = .55;
					result << ParcelGeometry::Quad{a.inner.xz(),b.inner.xz(),b.point(platform.width+kMargin).xz(),a.point(platform.width+kMargin).xz()};
				}
			}
			const auto* frame = &layout->frame;
			{
				if (node.concourse)
				{
					constexpr double kApron = 2.5;
					for (const Vec2 span : node.concourse->spans) { result << rectangle(*frame,node.concourse->left - kApron,node.concourse->right + kApron,span.x - 1,span.y + 1); }
					for (const auto& yard : node.concourse->yards)
					{
						result << rectangle(*frame,yard.left,yard.right,yard.start,yard.end);
						if (yard.edgeId<0) { continue; }
						const Vec3 from=frame->point(yard.gate.x,0,yard.gate.y),to=frame->point(yard.curb.x,0,yard.curb.y);
						const Vec3 axis=(to-from).normalized();
						result << rectangle({from,axis,{axis.z,0,-axis.x}},-2.75,2.75,0,from.distanceFrom(to));
					}
				}
				else if (!layout->hall) { result << rectangle(layout->localBuilding(),-17,-5,2,64); }
				if (node.forecourt)
				{
					const auto& site = *node.forecourt; result << forecourtFootprint(*frame,site);
					const Frame surface{site.origin,frame->along,frame->right};
					Vec3 center = surface.point(4 - site.size.x * .5,0,site.size.y * .5);
					if (hasTransitCircle(site))
					{
						const auto rotary=transitCircle(*frame,site);
						center=surface.point(rotary.pavement.center().x,0,rotary.gateZ);
					}
					Vec3 along = site.streetAccess - center; along.y = 0; const double length = along.length();
					if (length > .1)
					{
						along /= length; const double halfWidth = hasTransitCircle(site) ? kTransitApproachWidth * .5 + 1 : 1.5;
						result << rectangle({center,along,{along.z,0,-along.x}},-halfWidth,halfWidth,0,length);
					}
				}
				if (layout->hall)
				{
					const auto& hall = *layout->hall;
					result << rectangle(*frame,hall.left-4.5,hall.left,hall.gateZ-2.,hall.gateZ+2.);
					if (hall.oppositeExit()) { result << rectangle(*frame,hall.right,hall.right+1.,hall.gateZ-2.,hall.gateZ+2.); }
					if (!hall.below) { result << rectangle(*frame,hall.left-1.,hall.right+1.,hall.start-1.,hall.end+1.); }
				}
			}
		}
		for (const auto& depot : network.depots())
		{
			if (const auto frame = depotFrame(network, depot)) { result << rectangle(*frame, -5, 13, -4, 140); }
		}
		return result;
	}
	Array<ParcelGeometry::Quad> landscapeFootprints(const TrainNetwork& network,const World& world)
	{
		auto result=footprints(network);
		for (const auto& edge : network.edges())
		{
			const auto curve=network.getBezier(edge.id); if (!curve) { continue; }
			const int count=Max(1,static_cast<int>(Ceil(curve->totalLength/12)));
			for (int i=0;i<count;++i)
			{
				const Vec3 a=curve->positionAt(curve->totalLength*i/count),b=curve->positionAt(curve->totalLength*(i+1)/count),middle=(a+b)*.5;
				if (RoadEnvironment::coveredAt(world,middle,true,RoadEnvironment::kRailTunnelCrown)) { continue; }
				Vec3 along=b-a;along.y=0;const double length=along.length();if (length<.01) { continue; } along/=length;
				result<<rectangle({a,along,{along.z,0,-along.x}},-edge.totalWidth()*.5-.5,edge.totalWidth()*.5+.5,-.3,length+.3);
			}
		}
		return result;
	}

}
