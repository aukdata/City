#include "RiverNetwork.hpp"
#include <queue>

namespace
{
	/// @brief 集水格子は水源と流量の推定にだけ使い、河道の方位は連続地形から求める。
	struct Drainage
	{
		double spacing, mapWidth, mapDepth;
		int columns, rows;
		Array<double> ground, filled;
		Array<bool> ocean;
		Array<int> parent, order, flow;

		Drainage(double width, double depth, const std::function<double(double,double)>& height,
			const std::function<bool(double,double)>& marine,bool seaOnly)
			: spacing(GenerationSettings::get().rivers_catchmentGrid), mapWidth(width), mapDepth(depth),
			columns(static_cast<int>(Ceil(width/spacing))+1), rows(static_cast<int>(Ceil(depth/spacing))+1),
			ground(columns*rows), filled(columns*rows), ocean(columns*rows,false), parent(columns*rows,-1), flow(columns*rows,1)
		{
			using Entry=std::pair<double,int>;
			std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> pending;
			Array<bool> visited(columns*rows,false);
			Array<int> coast;
			for (int id=0; id<columns*rows; ++id)
			{
				const Vec2 p=position(id); ground[id]=height(p.x,p.y);
				if ((id%columns==0 || id%columns==columns-1 || id/columns==0 || id/columns==rows-1) && ground[id]<=0 && (!marine || marine(p.x,p.y)))
				{ ocean[id]=true; coast << id; }
			}
			// Only water connected to the map's marine boundary is an outlet; inland lakes overflow.
			for (size_t index=0; index<coast.size(); ++index)
			{
				const int id=coast[index];
				for (const Point offset : {Point{-1,0},Point{1,0},Point{0,-1},Point{0,1}})
				{
					const int x=id%columns+offset.x,z=id/columns+offset.y;
					if (x<0 || x>=columns || z<0 || z>=rows) { continue; }
					const int next=z*columns+x;
					if (!ocean[next] && ground[next]<=0 && (!marine || marine(position(next).x,position(next).y)))
					{ ocean[next]=true; coast << next; }
				}
			}
			for (int id=0; id<columns*rows; ++id)
			{
				const bool boundary=id%columns==0 || id%columns==columns-1 || id/columns==0 || id/columns==rows-1;
				if (ocean[id] || (boundary && (!seaOnly || coast.isEmpty())))
				{ visited[id]=true; filled[id]=Max(0.0,ground[id]); pending.emplace(filled[id],id); }
			}
			while (!pending.empty())
			{
				const auto [level,id]=pending.top(); pending.pop(); order << id;
				for (int dz=-1; dz<=1; ++dz) for (int dx=-1; dx<=1; ++dx)
				{
					const int x=id%columns+dx, z=id/columns+dz;
					if ((dx==0 && dz==0) || x<0 || x>=columns || z<0 || z>=rows) { continue; }
					const int next=z*columns+x; if (visited[next]) { continue; }
					visited[next]=true; parent[next]=id; filled[next]=Max(ground[next],level+.0001*spacing);
					pending.emplace(filled[next],next);
				}
			}
			// 最初に訪問した隣接点は最急降下とは限らない。高さ差を距離で割って下流を選び直す。
			for (const int id : order)
			{
				if (parent[id]<0) { continue; }
				double steepest=0;
				for (int dz=-1; dz<=1; ++dz) for (int dx=-1; dx<=1; ++dx)
				{
					const int x=id%columns+dx,z=id/columns+dz;
					if ((dx==0 && dz==0) || x<0 || x>=columns || z<0 || z>=rows) { continue; }
					const int next=z*columns+x;
					const double grade=(filled[id]-filled[next])/(spacing*std::sqrt(static_cast<double>(dx*dx+dz*dz)));
					if (grade>steepest) { steepest=grade; parent[id]=next; }
				}
			}
			for (auto it=order.rbegin(); it!=order.rend(); ++it) { if (parent[*it]>=0) { flow[parent[*it]]+=flow[*it]; } }
		}
		Vec2 position(int id) const { return {Min(mapWidth,(id%columns)*spacing),Min(mapDepth,(id/columns)*spacing)}; }
		int cell(Vec2 p) const
		{
			const auto nearest=[&](double value,double extent,int count)
			{
				if (value>=((count-2)*spacing+extent)*.5) { return count-1; }
				return Clamp(static_cast<int>(Round(value/spacing)),0,count-2);
			};
			return nearest(p.y,mapDepth,rows)*columns+nearest(p.x,mapWidth,columns);
		}
	};

	struct ChannelNode { Vec2 point; int parent=-1, owner=-1; double flow=1, water=0, incision=0, alluvium=0, ground=0; };
	double cross(Vec2 a,Vec2 b) { return a.x*b.y-a.y*b.x; }
}

void RiverNetwork::generate(double width, double depth, const std::function<double(double,double)>& height,
	const std::function<bool(double,double)>& marine, bool sourcesOnly,bool seaOnly,TerrainVersion version,const Array<Headwater>& headwaters)
{
	waterSources.clear(); reaches.clear(); m_index.clear(); m_fineColumns=m_fineRows=0; m_statistics={};
	const auto& settings=GenerationSettings::get();
	const bool mountainStreams = version >= TerrainVersion::MountainStreams;
	// 山に水源がない領域では、平野の集水だけで川を作らない。
	if (mountainStreams && headwaters.isEmpty())
	{
		DBG_LOG(U"[RiverNetwork] no mountain headwaters domain=({:.0f},{:.0f})"_fmt(width, depth));
		return;
	}
	const Drainage drainage{width,depth,height,marine,seaOnly};
	const double cellArea = Square(drainage.spacing);
	Array<int> sources;
	if (mountainStreams)
	{
		for (size_t i = 0; i < headwaters.size(); ++i)
		{
			const Vec2 p = headwaters[i].position;
			if (height(p.x, p.y) > settings.rivers_mouthAltitude && (!marine || !marine(p.x, p.y))) { sources << static_cast<int>(i); }
		}
	}
	else
	{
		// 侵食データを持たない任意の標高関数では、集水格子から流路を求める。
		const int threshold=settings.rivers_minimumCatchmentCells;
		Array<bool> upstream(drainage.flow.size(),false);
		for (const int id : drainage.order) { if (drainage.parent[id]>=0 && drainage.flow[id]>=threshold) { upstream[drainage.parent[id]]=true; } }
		for (const int id : drainage.order)
		{
			if (drainage.flow[id]>=threshold && !upstream[id] && !drainage.ocean[id] && drainage.ground[id]>settings.rivers_mouthAltitude) { sources << id; }
		}
	}
	const auto sourcePosition = [&](int id) { return mountainStreams ? headwaters[id].position : drainage.position(id); };
	const auto sourceArea = [&](int id) { return mountainStreams ? headwaters[id].area / cellArea : static_cast<double>(drainage.flow[id]); };
	std::sort(sources.begin(), sources.end(), [&](int a, int b) { return sourceArea(a) != sourceArea(b) ? sourceArea(a) > sourceArea(b) : a < b; });
	m_statistics.sources=static_cast<int>(sources.size());
	for (const int id : sources) { waterSources << WaterSource{sourcePosition(id),settings.rivers_sourceRate}; }
	if (sourcesOnly)
	{
		DBG_LOG(U"[RiverNetwork] source-only count={} domain=({:.0f},{:.0f}) reaches=0"_fmt(waterSources.size(),width,depth));
		return;
	}
	Array<ChannelNode> nodes;
	HashTable<Point,Array<int>> segments;
	const double step=settings.rivers_segmentLength, probe=settings.rivers_gradientProbe;
	const double indexSize=Max(32.0,step*4);
	const auto inside=[&](Vec2 p) { return p.x>=0 && p.y>=0 && p.x<=width && p.y<=depth; };
	const auto clipToBoundary=[&](Vec2 from,Vec2 to)
	{
		if (inside(to)) { return to; }
		const Vec2 move=to-from;
		const double toX=move.x>0 ? (width-from.x)/move.x : (move.x<0 ? -from.x/move.x : Math::Inf);
		const double toZ=move.y>0 ? (depth-from.y)/move.y : (move.y<0 ? -from.y/move.y : Math::Inf);
		Vec2 point=from+move*Min(toX,toZ);
		// Assign the intersected coordinate exactly; its original ground is sampled later.
		if (toX<=toZ) { point.x=move.x>0 ? width : 0; }
		if (toZ<=toX) { point.y=move.y>0 ? depth : 0; }
		return Vec2{Clamp(point.x,0.0,width),Clamp(point.y,0.0,depth)};
	};
	const auto gradient=[&](Vec2 p)
	{
		const double left=Max(0.0,p.x-probe),right=Min(width,p.x+probe),top=Max(0.0,p.y-probe),bottom=Min(depth,p.y+probe);
		return Vec2{(height(right,p.y)-height(left,p.y))/Max(.001,right-left),
			(height(p.x,bottom)-height(p.x,top))/Max(.001,bottom-top)};
	};
	const auto indexSegment=[&](int id)
	{
		const Vec2 a=nodes[id].point,b=nodes[nodes[id].parent].point;
		for (int z=static_cast<int>(Floor(Min(a.y,b.y)/indexSize)); z<=static_cast<int>(Floor(Max(a.y,b.y)/indexSize)); ++z)
			for (int x=static_cast<int>(Floor(Min(a.x,b.x)/indexSize)); x<=static_cast<int>(Floor(Max(a.x,b.x)/indexSize)); ++x) { segments[Point{x,z}] << id; }
	};
	int sinks=0,confluences=0,spillways=0;
	for (const int source : sources)
	{
		const int sourceStart=static_cast<int>(nodes.size());
		int current=sourceStart;
		const ChannelNode spring{sourcePosition(source),-1,source,sourceArea(source)};
		nodes << spring;
		bool rerouted=false;
		Array<Vec2> escape;
		size_t escapeIndex=0;
		const int maximumSteps=static_cast<int>(Ceil((width+depth)*4/step));
		for (int iteration=0; iteration<maximumSteps; ++iteration)
		{
			const Vec2 p=nodes[current].point; const double level=height(p.x,p.y);
			if (drainage.ocean[drainage.cell(p)] && level<=0 && (!marine || marine(p.x,p.y))) { break; }
			const Vec2 g=gradient(p);
			// A region is a window into a larger landscape: do not route a stream back over
			// a mountain divide merely because its natural outlet lies outside this map.
			const bool outward=(p.x==0 && g.x>0) || (p.x==width && g.x<0)
				|| (p.y==0 && g.y>0) || (p.y==depth && g.y<0);
			if (outward && !seaOnly) { break; }
			Vec2 next=p; bool accepted=false;
			// 通常は中点法で -grad f を積分する。谷底の折れ目だけ局所の方向微分を最小化する。
			for (double run=step; !rerouted && !outward && escape.isEmpty() && g.lengthSq()>=1e-14 && run>=settings.rivers_minimumTraceStep && !accepted; run*=.5)
			{
				const Vec2 middle=clipToBoundary(p,p-g.normalized()*(run*.5));
				const Vec2 midGradient=gradient(middle);
				if (midGradient.lengthSq()>1e-14)
				{
					next=clipToBoundary(p,p-midGradient.normalized()*run);
					if (inside(next) && height(next.x,next.y)<level-1e-8 && midGradient.normalized().dot(g.normalized())>.9) { accepted=true;break; }
				}
				// 刻みを極端に小さくする前に谷底に沿う降下方向を求め、細かな往復を避ける。
				const auto value=[&](double angle)
				{
					const Vec2 q=p+Vec2{Cos(angle),Sin(angle)}*run;
					return inside(q) ? height(q.x,q.y) : Math::Inf;
				};
				double best=Math::Inf,angle=0;
				for (int i=0;i<32;++i) { const double a=i*Math::TwoPi/32,v=value(a); if (v<best) { best=v;angle=a; } }
				double lo=angle-Math::TwoPi/32,hi=angle+Math::TwoPi/32;
				for (int i=0;i<20;++i)
				{
					const double a=(lo*2+hi)/3,b=(lo+hi*2)/3;
					if (value(a)<value(b)) { hi=b; } else { lo=a; }
				}
				const double direction=(lo+hi)*.5;
				if (value(direction)<level-1e-8)
				{
					next=p+Vec2{Cos(direction),Sin(direction)}*run;
					const Vec2 midpoint=(p+next)*.5;
					accepted=height(midpoint.x,midpoint.y)<=level;
				}
			}
			// Priority flooding supplies the lowest spillway when fine relief traps a local gradient.
			if (!accepted && escape.isEmpty())
			{
				Array<Vec2> controls{p};
				int cell=drainage.cell(p);
				for (size_t count=0; count<drainage.parent.size() && !drainage.ocean[cell] && drainage.parent[cell]>=0; ++count)
				{
					cell=drainage.parent[cell]; controls << drainage.position(cell);
				}
				const Vec2 outlet=drainage.position(cell);
				const bool boundaryOutlet=outlet.x==0 || outlet.y==0 || outlet.x==width || outlet.y==depth;
				if (!seaOnly && boundaryOutlet && controls.size()==1 && p==outlet) { break; }
				if (!seaOnly && boundaryOutlet && controls.size()==1 && p!=outlet) { controls << outlet; }
				if ((!drainage.ocean[cell] && (seaOnly || !boundaryOutlet)) || controls.size()<2)
				{
					++sinks; break;
				}
				// The grid supplies drainage topology; the continuous valley floor supplies channel position.
				for (size_t i=1; i+1<controls.size(); ++i)
				{
					const Vec2 tangent=controls[i+1]-controls[i-1];
					if (tangent.lengthSq()<1e-8 || drainage.ocean[drainage.cell(controls[i])]) { continue; }
					const Vec2 normal=Vec2{-tangent.y,tangent.x}.normalized();
					Vec2 best=controls[i];
					double score=height(best.x,best.y);
					for (int side=-4; side<=4; ++side)
					{
						const double offset=side*drainage.spacing*.1;
						const Vec2 candidate=controls[i]+normal*offset;
						if (!inside(candidate)) { continue; }
						const double value=height(candidate.x,candidate.y)+offset*offset*.00005;
						if (value<score) { score=value; best=candidate; }
					}
					controls[i]=best;
				}
				for (size_t i=0; i+1<controls.size(); ++i)
				{
					const Vec2 a=controls[i==0 ? i : i-1],b=controls[i],c=controls[i+1],d=controls[Min(i+2,controls.size()-1)];
					const int pieces=Max(1,static_cast<int>(Ceil(b.distanceFrom(c)/(step*.5))));
					for (int part=1; part<=pieces; ++part)
					{
						const double t=static_cast<double>(part)/pieces,t2=t*t,t3=t2*t;
						// Preserve the exact authored outlet when a spline reaches its final knot.
						const Vec2 point=part==pieces ? c : (b*2+(c-a)*t+(a*2-b*5+c*4-d)*t2+(-a+b*3-c*3+d)*t3)*.5;
						escape << Vec2{Clamp(point.x,0.0,width),Clamp(point.y,0.0,depth)};
					}
				}
				++spillways;
			}
			if (!escape.isEmpty())
			{
				while (escapeIndex<escape.size() && p==escape[escapeIndex]) { ++escapeIndex; }
				if (escapeIndex>=escape.size()) { ++sinks; ++m_statistics.exhausted; break; }
				const Vec2 toward=escape[escapeIndex]-p;
				const double remaining=toward.length();
				if (remaining<=step) { next=escape[escapeIndex++]; }
				else { next=p+toward*(step/remaining); }
				accepted=true;
			}
			if (!accepted) { ++sinks; break; }
			int joined=-1; double alongBest=2; Vec2 meeting{0,0};
			const Point cell{static_cast<int>(Floor(p.x/indexSize)),static_cast<int>(Floor(p.y/indexSize))};
			HashSet<int> candidates;
			for (int dz=-1; dz<=1; ++dz) for (int dx=-1; dx<=1; ++dx)
			{
				const auto found=segments.find(cell+Point{dx,dz});
				if (found!=segments.end()) { for (int id : found->second) { candidates.insert(id); } }
			}
			for (const int id : candidates)
			{
				if (nodes[id].parent<0 || nodes[id].parent==current) { continue; }
				const Vec2 a=nodes[id].point,b=nodes[nodes[id].parent].point,span=b-a,move=next-p;
				const double denominator=cross(move,span);
				double t=2; Vec2 at{0,0};
				if (Abs(denominator)>1e-10)
				{
					const double u=cross(a-p,move)/denominator,v=cross(a-p,span)/denominator;
					if (u>=0 && u<=1 && v>=0 && v<=1) { t=v; at=p+move*v; }
				}
				if (t>1 && nodes[id].owner!=source)
				{
					const double u=Clamp((next-a).dot(span)/Max(1e-12,span.lengthSq()),0.0,1.0);
					at=a+span*u;
					if (at.distanceFrom(next)<=settings.rivers_confluenceSnap && (at-p).dot(move)>0 && height(at.x,at.y)<=level) { t=1; }
				}
				if (t<alongBest || (t==alongBest && id<joined)) { alongBest=t; joined=id; meeting=at; }
			}
			if (joined>=0 && alongBest<=1)
			{
				// 近接合流の短い接続も再検査する。微小な吸着で隣の流路を横切らせない。
				for (int pass=0; pass<4; ++pass)
				{
					const Vec2 move=meeting-p; double first=1; int crossing=-1; Vec2 point=meeting;
					for (const int id : candidates)
					{
						if (nodes[id].parent<0 || nodes[id].parent==current) { continue; }
						const Vec2 a=nodes[id].point,b=nodes[nodes[id].parent].point,span=b-a;
						const double denominator=cross(move,span); if (Abs(denominator)<1e-10) { continue; }
						const double t=cross(a-p,span)/denominator,u=cross(a-p,move)/denominator;
						if (t>=0 && t<first-1e-8 && u>=0 && u<=1) { crossing=id;first=t;point=p+move*t; }
					}
					if (crossing<0) { break; }
					joined=crossing;meeting=point;
				}
				if (nodes[joined].owner==source)
				{
					++m_statistics.selfIntersections;
					if (rerouted) { ++sinks; break; }
					// The local descent doubled back into its own upstream course. Rebuild this
					// source from its drainage route so the eventual outlet remains acyclic.
					nodes.resize(sourceStart);
					segments.clear();
					for (int id=0; id<sourceStart; ++id) { if (nodes[id].parent>=0) { indexSegment(id); } }
					current=sourceStart;
					nodes << spring;
					escape.clear(); escapeIndex=0; rerouted=true; iteration=-1;
					continue;
				}
				int target=nodes[joined].parent;
				if (meeting.distanceFromSq(nodes[joined].point)<1e-8) { target=joined; }
				else if (meeting.distanceFromSq(nodes[target].point)>=1e-8)
				{
					const int split=static_cast<int>(nodes.size());
					nodes << ChannelNode{meeting,target,nodes[joined].owner,nodes[joined].flow};
					nodes[joined].parent=split; target=split; indexSegment(split);
				}
				nodes[current].parent=target; indexSegment(current); ++confluences; break;
			}
			const int nextId=static_cast<int>(nodes.size());
			nodes << ChannelNode{next,-1,source,static_cast<double>(drainage.flow[drainage.cell(next)])};
			nodes[current].parent=nextId; indexSegment(current); current=nextId;
		}
	}
	// Independently traced outlets can have one exact boundary position but separate node IDs.
	HashTable<Vec2,int> boundaryTerminals;
	for (size_t id=0; id<nodes.size(); ++id)
	{
		const auto& node=nodes[id];
		if (node.parent>=0 || !(node.point.x==0 || node.point.y==0 || node.point.x==width || node.point.y==depth)) { continue; }
		const Vec2 point{node.point.x==0 ? 0 : node.point.x,node.point.y==0 ? 0 : node.point.y};
		const auto found=boundaryTerminals.find(point);
		if (found==boundaryTerminals.end()) { boundaryTerminals.emplace(point,static_cast<int>(id)); continue; }

	}
	// Redirect only incoming terminal edges before solving shared flow, water and sediment.
	// A canonical terminal has no downstream edge, so this identity correction cannot add a cycle.
	for (auto& node : nodes)
	{
		if (node.parent<0 || nodes[node.parent].parent>=0) { continue; }
		const auto& terminal=nodes[node.parent];
		const Vec2 point{terminal.point.x==0 ? 0 : terminal.point.x,terminal.point.y==0 ? 0 : terminal.point.y};
		const auto found=boundaryTerminals.find(point);
		if (found==boundaryTerminals.end() || found->second==node.parent) { continue; }
		nodes[found->second].flow=Max(nodes[found->second].flow,terminal.flow);
		node.parent=found->second;
	}
	// 集水面積は蛇行を作る前に確定する。途中の集水格子を参照すると、隣の流域の幅で急に折れ曲がる。
	const auto openHalfWidth = [&](double cells)
	{
		return settings.rivers_widthBase * settings.rivers_widthFlowScale * Sqrt(cells * cellArea * 1e-6);
	};
	Array<int> inflow(nodes.size(), 0);
	for (const auto& node : nodes) { if (node.parent >= 0) { ++inflow[node.parent]; } }
	if (mountainStreams)
	{
		Array<int> pending = inflow, streams;
		for (size_t i = 0; i < nodes.size(); ++i)
		{
			if (pending[i] == 0) { streams << static_cast<int>(i); }
			else { nodes[i].flow = 0; }
		}
		for (size_t i = 0; i < streams.size(); ++i)
		{
			const auto& node = nodes[streams[i]];
			if (node.parent < 0) { continue; }
			nodes[node.parent].flow += node.flow;
			if (--pending[node.parent] == 0) { streams << node.parent; }
		}
	}
	// 緩勾配の氾濫原では川が自由蛇行する。最急降下の軌跡を基線に、川幅の約 11 倍の波長と
	// 約 1.2 倍の振幅で横へずらす（Leopold & Wolman）。3 倍波で蛇行の非対称を付け、源流・合流・河口では 0 に戻す。
	// 勾配が meanderGradeEnd を超える山地の川は谷の形に従うため動かさない。
	if (settings.rivers_meanderAmplitude>0)
	{
		Array<Vec2> original(nodes.size());
		for (size_t id=0; id<nodes.size(); ++id) { original[id]=nodes[id].point; }
		HashSet<int> visitedOwner;
		for (size_t start=0; start<nodes.size(); ++start)
		{
			const int owner=nodes[start].owner;
			if (owner<0 || visitedOwner.contains(owner)) { continue; }
			visitedOwner.insert(owner);
			Array<int> chain{static_cast<int>(start)};
			while (nodes[chain.back()].parent>=0 && nodes[nodes[chain.back()].parent].owner==owner && chain.size()<=nodes.size()) { chain << nodes[chain.back()].parent; }
			if (nodes[chain.back()].parent>=0) { chain << nodes[chain.back()].parent; }
			if (chain.size()<6) { continue; }
			Array<double> along(chain.size(),0);
			for (size_t i=1; i<chain.size(); ++i) { along[i]=along[i-1]+original[chain[i]].distanceFrom(original[chain[i-1]]); }
			const double total=along.back();
			// 支流が入る地点でも振幅を 0 に戻し、合流点を動かさない。
			Array<double> joins{0.0,total};
			for (size_t i=1; i+1<chain.size(); ++i) { if (inflow[chain[i]]>1) { joins << along[i]; } }
			const double phase0=(owner%97)*.61803*Math::TwoPi;
			double phase=phase0;
			for (size_t i=1; i+1<chain.size(); ++i)
			{
				const int id=chain[i];
				const double channelWidth = mountainStreams ? 2 * Min(openHalfWidth(nodes[id].flow), settings.rivers_maximumHalfWidth)
					: 2*Clamp(settings.rivers_widthBase+std::sqrt(nodes[id].flow)*settings.rivers_widthFlowScale,settings.rivers_minimumHalfWidth,settings.rivers_maximumHalfWidth);
				// 波長は流路ごとにゆっくり揺らし、同じ形の繰り返しにしない。
				const double wavelength=settings.rivers_meanderWavelength*channelWidth*(1+.3*Sin(along[i]/(channelWidth*37)+phase0));
				phase+=Math::TwoPi*(along[i]-along[i-1])/wavelength;
				const size_t reach=Max<size_t>(2,static_cast<size_t>(wavelength*.25/Max(1.0,step)));
				const int behind=chain[i>=reach ? i-reach : 0],ahead=chain[Min(chain.size()-1,i+reach)];
				const Vec2 tangent=original[ahead]-original[behind];
				if (tangent.lengthSq()<1e-6) { continue; }
				const double run=Max(1.0,along[Min(chain.size()-1,i+reach)]-along[i>=reach ? i-reach : 0]);
				const double grade=Max(0.0,(height(original[behind].x,original[behind].y)-height(original[ahead].x,original[ahead].y))/run);
				const double lowland=Clamp((settings.rivers_meanderGradeEnd-grade)/Max(1e-6,settings.rivers_meanderGradeEnd-settings.rivers_meanderGradeStart),0.0,1.0);
				double nearestJoin=Math::Inf;
				for (const double join : joins) { nearestJoin=Min(nearestJoin,Abs(along[i]-join)); }
				const double ends=Clamp(nearestJoin/(wavelength*.5),0.0,1.0);
				// 谷に挟まれた川は谷の形に従う。蛇行の振れ幅の先の地面が高ければ動かさない（勾配は細部の起伏で 0 に見えることがある）。
				const Vec2 normal=Vec2{-tangent.y,tangent.x}.normalized();
				const Vec2 here=original[id],swing=normal*(settings.rivers_meanderAmplitude*channelWidth*1.2+60);
				const double sideRise=(height(here.x+swing.x,here.y+swing.y)+height(here.x-swing.x,here.y-swing.y))*.5-height(here.x,here.y);
				const double open=Clamp((30-sideRise)/20,0.0,1.0);
				const double taper=lowland*lowland*(3-2*lowland)*ends*ends*(3-2*ends)*open;
				if (taper<=0) { continue; }
				// 谷が既に大きく曲がる場所では、元の屈曲の内側へ蛇行を折り返さない。
				const double straight = mountainStreams ? Clamp((tangent.length() / run - .75) * 4., 0., 1.) : 1.;
				const double offset=settings.rivers_meanderAmplitude*channelWidth*taper*straight*(Sin(phase)+.18*Sin(3*phase+.6));
				// 隣の流路（別の水源の河道）へ近づく場合は振幅を縮め、合流せずに交差させない。
				const auto clear=[&](Vec2 point)
				{
					const double clearance=channelWidth*.75+Abs(offset)+20;
					const int reachCells=static_cast<int>(Ceil(clearance/indexSize));
					const Point cell{static_cast<int>(Floor(point.x/indexSize)),static_cast<int>(Floor(point.y/indexSize))};
					for (int dz=-reachCells; dz<=reachCells; ++dz) for (int dx=-reachCells; dx<=reachCells; ++dx)
					{
						const auto found=segments.find(cell+Point{dx,dz}); if (found==segments.end()) { continue; }
						for (const int other : found->second)
						{
							if (nodes[other].owner==owner || nodes[other].parent<0 || other>=static_cast<int>(original.size()) || nodes[other].parent>=static_cast<int>(original.size())) { continue; }
							const Vec2 a=original[other],b=original[nodes[other].parent],span=b-a;
							const double t=Clamp((point-a).dot(span)/Max(1e-9,span.lengthSq()),0.0,1.0);
							if (point.distanceFrom(a+span*t)<clearance) { return false; }
						}
					}
					return true;
				};
				for (const double scale : {1.0,.5,.25})
				{
					const Vec2 moved=original[id]+normal*(offset*scale);
					if (inside(moved) && !drainage.ocean[drainage.cell(moved)] && clear(moved)) { nodes[id].point=moved; break; }
				}
			}
			if (!mountainStreams) { continue; }
			// 土地の細かな勾配差で横ずれが急変しても、川幅より短い突起を岸に残さない。
			// 変位だけを平滑化するので、蛇行のない山あいは元の谷筋を保つ。
			Array<Vec2> offsets;
			for (const int id : chain) { offsets << nodes[id].point - original[id]; }
			for (size_t i = 1; i + 1 < chain.size(); ++i)
			{
				const int id = chain[i];
				double radius = Min(420., 3.5 * openHalfWidth(nodes[id].flow));
				for (const double join : joins) { radius = Min(radius, Abs(along[i] - join)); }
				if (radius < step) { continue; }
				size_t begin = i;
				while (begin > 0 && along[i] - along[begin-1] < radius) { --begin; }
				Vec2 sum{0,0};
				double totalWeight = 0;
				for (size_t j = begin; j < chain.size() && along[j] - along[i] < radius; ++j)
				{
					const double weight = 1. - Abs(along[i] - along[j]) / radius;
					sum += offsets[j] * weight;
					totalWeight += weight;
				}
				const Vec2 point = original[id] + sum / totalWeight;
				if (inside(point) && !drainage.ocean[drainage.cell(point)]) { nodes[id].point = point; }
			}
		}
		// 急な曲がりの内側などで別の区間と交差した流路は、その水源の流路全体を元の最急降下線へ戻す。
		for (int pass=0; pass<4; ++pass)
		{
			HashTable<Point,Array<int>> moved;
			constexpr double kCell=64;
			for (size_t id=0; id<original.size(); ++id)
			{
				const int next=nodes[id].parent; if (next<0) { continue; }
				const Vec2 a=nodes[id].point,b=nodes[next].point;
				for (int z=static_cast<int>(Floor(Min(a.y,b.y)/kCell)); z<=static_cast<int>(Floor(Max(a.y,b.y)/kCell)); ++z)
					for (int x=static_cast<int>(Floor(Min(a.x,b.x)/kCell)); x<=static_cast<int>(Floor(Max(a.x,b.x)/kCell)); ++x) { moved[Point{x,z}] << static_cast<int>(id); }
			}
			HashSet<int> revert;
			for (const auto& [cell,ids] : moved)
			{
				for (size_t i=0; i<ids.size(); ++i) for (size_t j=i+1; j<ids.size(); ++j)
				{
					const int first=ids[i],second=ids[j],firstNext=nodes[first].parent,secondNext=nodes[second].parent;
					if (first==secondNext || second==firstNext || firstNext==secondNext) { continue; }
					const bool displaced=nodes[first].point!=original[first] || nodes[firstNext].point!=original[firstNext]
						|| nodes[second].point!=original[second] || nodes[secondNext].point!=original[secondNext];
					if (!displaced) { continue; }
					const Vec2 a=nodes[first].point,b=nodes[firstNext].point,c=nodes[second].point,d=nodes[secondNext].point;
					const double denominator=cross(b-a,d-c); if (Abs(denominator)<1e-12) { continue; }
					const double t=cross(c-a,d-c)/denominator,u=cross(c-a,b-a)/denominator;
					if (t>=0 && t<=1 && u>=0 && u<=1) { revert.insert(nodes[first].owner); revert.insert(nodes[second].owner); }
				}
			}
			if (revert.empty()) { break; }
			for (size_t id=0; id<original.size(); ++id) { if (revert.contains(nodes[id].owner)) { nodes[id].point=original[id]; } }
		}
		size_t displaced=0; double largest=0;
		for (size_t id=0; id<original.size(); ++id) { const double shift=nodes[id].point.distanceFrom(original[id]); displaced+=shift>1; largest=Max(largest,shift); }
		DBG_LOG(U"[RiverMeander] displaced={}/{} largestShift={:.0f}"_fmt(displaced,original.size(),largest));
		// 外側の曲がりで伸びた区間を分割し、測点間隔を元の刻み程度に保つ。
		const size_t count=nodes.size();
		for (size_t id=0; id<count; ++id)
		{
			const int next=nodes[id].parent; if (next<0) { continue; }
			const Vec2 a=nodes[id].point,b=nodes[next].point;
			const int pieces=static_cast<int>(Ceil(a.distanceFrom(b)/step));
			int previous=static_cast<int>(id);
			for (int piece=1; piece<pieces; ++piece)
			{
				const int inserted=static_cast<int>(nodes.size());
				nodes << ChannelNode{a.lerp(b,static_cast<double>(piece)/pieces),next,nodes[id].owner,nodes[id].flow};
				nodes[previous].parent=inserted; previous=inserted;
			}
		}
	}
	// 合流後の流量と水位はグラフ全体で確定し、支流を跨いでも逆流・川幅の縮小を作らない。
	Array<int> children(nodes.size(),0),queue;
	for (const auto& node : nodes) { if (node.parent>=0) { ++children[node.parent]; } }
	Array<double> incoming(nodes.size(),0);
	for (size_t id=0; id<nodes.size(); ++id)
	{
		nodes[id].ground=height(nodes[id].point.x,nodes[id].point.y);
		nodes[id].water=Max(0.0,nodes[id].ground-settings.rivers_valleyWaterDepth);
		if (children[id]==0) { queue << static_cast<int>(id); }
	}
	for (size_t index=0; index<queue.size(); ++index)
	{
		const int id=queue[index],next=nodes[id].parent;
		// 蛇行で分割した測点にも、分割前の区間の流域が引き継がれている。
		if (!mountainStreams) { nodes[id].flow=Max(nodes[id].flow,incoming[id]); }
		if (next<0) { continue; }
		if (!mountainStreams) { incoming[next]+=nodes[id].flow; }
		nodes[next].water=Min(nodes[next].water,Max(0.0,nodes[id].water-settings.rivers_minimumWaterGrade*nodes[id].point.distanceFrom(nodes[next].point)));
		if (--children[next]==0) { queue << next; }
	}
	// Grade tributary approaches upstream from each shared confluence. A low trunk must not
	// create an instantaneous vertical water step at the final, very short joining segment.
	// Steep natural headwaters retain the original terrain grade instead of being forced flat.
	constexpr double kHeadwaterApproachGrade=.06, kTrunkApproachGrade=.008, kNaturalGradeAllowance=.002;
	for (auto it=queue.rbegin();it!=queue.rend();++it)
	{
		auto& node=nodes[*it];
		if (node.parent<0) { continue; }
		const auto& next=nodes[node.parent];
		const double run=node.point.distanceFrom(next.point);
		if (run<1e-8) { continue; }
		const double channelWidth=settings.rivers_widthBase+Sqrt(node.flow)*settings.rivers_widthFlowScale;
		const double trunk=Clamp((channelWidth-30)/70.0,0.0,1.0);
		const double naturalGrade=Max(0.0,(node.ground-next.ground)/run);
		const double maximumGrade=Max(Math::Lerp(kHeadwaterApproachGrade,kTrunkApproachGrade,trunk),naturalGrade+kNaturalGradeAllowance);
		node.water=Min(node.water,next.water+maximumGrade*run);
	}
	// Sediment load travels through the same directed confluence graph as water.
	// High stream power cuts the bed; falling capacity deposits the carried load.
	Array<double> sediment(nodes.size(),0);
	Array<int> principalChild(nodes.size(),-1);
	for (const int id : queue)
	{
		const int next=nodes[id].parent;
		if (next<0) { continue; }
		const double run=nodes[id].point.distanceFrom(nodes[next].point);
		if (run<1e-6) { continue; }
		const double grade=Max(settings.rivers_minimumWaterGrade,(nodes[id].water-nodes[next].water)/run);
		const double capacity=settings.rivers_sedimentCapacity*std::sqrt(nodes[id].flow)*std::sqrt(grade);
		nodes[id].incision=Min(4.0,Max(0.0,capacity-sediment[id])*settings.rivers_erosionRate);
		nodes[id].alluvium=Min(2.0,Max(0.0,sediment[id]-capacity)*settings.rivers_depositionRate);
		sediment[next]+=sediment[id]+nodes[id].incision-nodes[id].alluvium;
		if (principalChild[next]<0 || nodes[id].flow>nodes[principalChild[next]].flow) { principalChild[next]=id; }
	}
	// 山の川は同じ流量でも平野の川より細い。急な川、標高の高い川、谷に挟まれた川ほど川幅を `mountainWidthFactor` 倍まで狭める。
	// 勾配は下流へ 500m 以上たどった水面の平均で測る。
	Array<double> narrowing(nodes.size(),0.0);
	for (size_t id=0; id<nodes.size(); ++id)
	{
		double run=0; int last=static_cast<int>(id);
		while (nodes[last].parent>=0 && run<500) { run+=nodes[last].point.distanceFrom(nodes[nodes[last].parent].point); last=nodes[last].parent; }
		const double grade=run>1 ? Max(0.0,nodes[id].water-nodes[last].water)/run : 0;
		const double steep=Clamp(grade/settings.rivers_mountainWidthGrade,0.0,1.0);
		const double upland=Clamp((nodes[id].water-100)/settings.rivers_mountainWidthAltitude,0.0,1.0);
		// 両岸 300m 先の地面が水面より高い谷あいの川も細くする。
		double confined=0;
		const Vec2 flow=nodes[last].point-nodes[id].point;
		if (flow.lengthSq()>1)
		{
			const Vec2 side=Vec2{-flow.y,flow.x}.normalized()*300,p=nodes[id].point;
			const double rise=(height(p.x+side.x,p.y+side.y)+height(p.x-side.x,p.y-side.y))*.5-nodes[id].water;
			confined=Clamp((rise-10)/40,0.0,1.0);
		}
		// 海岸の最後の落差や短い段差を峡谷と見なすと、逆順の幅制限で本流全体が沢の太さに戻る。
		const double foothill = mountainStreams ? Clamp(nodes[id].water / 120., 0., 1.) : 1.;
		narrowing[id]=Max(Max(steep,upland),confined) * foothill;
	}
	// 測点ごとの凹凸や合流点で川幅が跳ねないよう、下流 500m の中で最も強い狭まりを使う。
	constexpr double kStreamHalfWidth = 2.2; // 谷頭の半幅 [m]。
	constexpr double kWidening = .018; // 流下1mあたりの半幅の増分上限 [m]。
	Array<double> widths(nodes.size(),0.0);
	for (size_t id=0; id<nodes.size(); ++id)
	{
		double run=0,strongest=narrowing[id]; int last=static_cast<int>(id);
		while (nodes[last].parent>=0 && run<500) { run+=nodes[last].point.distanceFrom(nodes[nodes[last].parent].point); last=nodes[last].parent; strongest=Max(strongest,narrowing[last]); }
		const double factor=Math::Lerp(1.0,settings.rivers_mountainWidthFactor,strongest);
		if (mountainStreams)
		{
			// 通水する沢の流域が4倍なら川幅は約2倍。山地の小流域にも本流の最小幅を課さない。
			widths[id] = Clamp(openHalfWidth(nodes[id].flow) * factor, kStreamHalfWidth, settings.rivers_maximumHalfWidth);
		}
		else
		{
			widths[id]=Clamp((settings.rivers_widthBase+std::sqrt(nodes[id].flow)*settings.rivers_widthFlowScale)*factor,settings.rivers_minimumHalfWidth,settings.rivers_maximumHalfWidth);
		}
	}
	// 川幅は下流へ向かって狭まらない。峡谷が細ければ、その上流の盆地の川も峡谷の幅に合わせる。
	for (auto it=queue.rbegin(); it!=queue.rend(); ++it) { if (nodes[*it].parent>=0) { widths[*it]=Min(widths[*it],widths[nodes[*it].parent]); } }
	// 集水面積の閾値は計算する川の始点を決める。そこで本流と同じ幅の水面を突然始めない。
	// 上流から流下距離に応じた上限を渡す。合流点では長く育った本流を短い支流で狭めない。
	if (version != TerrainVersion::Original)
	{
		const double sourceWidth = mountainStreams ? kStreamHalfWidth : Min(8., settings.rivers_minimumHalfWidth);
		Array<double> limit(nodes.size(), sourceWidth);
		for (const int id : queue)
		{
			widths[id] = Min(widths[id], limit[id]);
			const int next = nodes[id].parent;
			if (next < 0) { continue; }
			const double length = nodes[id].point.distanceFrom(nodes[next].point);
			limit[next] = Max(limit[next], widths[id] + kWidening * length);
		}
	}
	const auto halfWidth=[&](int id) { return widths[id]; };
	double length=0;
	for (const int id : queue)
	{
		const auto& node=nodes[id]; if (node.parent<0) { continue; }
		const auto& next=nodes[node.parent]; if (node.point.distanceFromSq(next.point)<1e-8) { continue; }
		Reach reach; reach.start={node.point.x,node.water,node.point.y}; reach.end={next.point.x,next.water,next.point.y};
		reach.halfWidth=halfWidth(id); reach.endHalfWidth=halfWidth(node.parent); reach.catchment=node.flow*cellArea;
		// 細い支流の末端を本流の幅まで一気に引き伸ばさず、合流後の河道で広げる。
		if (mountainStreams) { reach.endHalfWidth = Min(reach.endHalfWidth, reach.halfWidth + kWidening * node.point.distanceFrom(next.point)); }
		reach.incision=(node.incision+next.incision)*.5;
		reach.alluvium=(node.alluvium+next.alluvium)*.5;
		// A deep channel needs a broad valley shoulder rather than a cliff at the carve boundary.
		const Vec2 flow=next.point-node.point;
		const Vec2 across=Vec2{-flow.y,flow.x}.normalized();
		const Vec2 middle=(node.point+next.point)*.5;
		// 谷壁は川から離れるほど高くなるので、近くと遠くの両方で測る。
		double bankHigh=height(middle.x,middle.y);
		for (const double reachOut : {settings.rivers_carveExtent,settings.rivers_maximumBankExtent*.33,settings.rivers_maximumBankExtent*.66,settings.rivers_maximumBankExtent})
		{
			const double distance=Max(reach.halfWidth,reach.endHalfWidth)+reachOut;
			bankHigh=Max(bankHigh,Max(height(middle.x+across.x*distance,middle.y+across.y*distance),height(middle.x-across.x*distance,middle.y-across.y*distance)));
		}
		const double relief=Max(0.0,bankHigh-(node.water+next.water)*.5);
		// 谷に挟まれた川は、河原の先を谷壁の勾配で地形と交わるまで削る。その範囲を削り幅にする。
		const double shelfRise=settings.rivers_gravelBarWidth*settings.rivers_bankSlope;
		reach.bankExtent=relief>15 ? Clamp(settings.rivers_gravelBarWidth+Max(0.0,relief-shelfRise)/settings.rivers_valleySideSlope+8,settings.rivers_carveExtent,settings.rivers_maximumBankExtent)
			: settings.rivers_carveExtent;
		const int mainChild=principalChild[id];
		if (mainChild>=0 && reach.alluvium>.2 && id%4==0)
		{
			const Vec2 entering=node.point-nodes[mainChild].point,leaving=next.point-node.point;
			if (entering.lengthSq()>1 && leaving.lengthSq()>1)
			{
				const double bend=cross(entering.normalized(),leaving.normalized());
				if (Abs(bend)>.08) { reach.barSide=bend>0 ? -.7 : .7; }
			}
		}
		const Vec2 lower{Min(node.point.x,next.point.x),Min(node.point.y,next.point.y)},upper{Max(node.point.x,next.point.x),Max(node.point.y,next.point.y)};
		reach.bounds=RectF{lower,upper-lower}.stretched(Max(reach.halfWidth,reach.endHalfWidth)+reach.bankExtent+8);
		length+=node.point.distanceFrom(next.point);
		const int reachId=static_cast<int>(reaches.size()); reaches << reach;
		for (int z=static_cast<int>(Floor(reach.bounds.y/512)); z<=static_cast<int>(Floor(reach.bounds.br().y/512)); ++z)
			for (int x=static_cast<int>(Floor(reach.bounds.x/512)); x<=static_cast<int>(Floor(reach.bounds.br().x/512)); ++x) { m_index[key(x,z)] << reachId; }
	}
	buildFineIndex(width,depth);
	m_statistics.spillways=spillways;
	m_statistics.unresolved=sinks;
	// 堤防のある緩流で、川から 300m 離れた地面が水面よりどれだけ高いか。大きいほど川が溝の底を流れている。
	Array<double> bankRise; double leveedLength=0;
	for (size_t id=0; id<reaches.size(); id+=4)
	{
		const auto& reach=reaches[id]; if (!leveed(reach)) { continue; }
		const Vec2 a{reach.start.x,reach.start.z},b{reach.end.x,reach.end.z}; if (a.distanceFromSq(b)<1) { continue; }
		const Vec2 across=Vec2{a.y-b.y,b.x-a.x}.normalized()*(reach.halfWidth+300),middle=(a+b)*.5;
		const double ground=(height(middle.x+across.x,middle.y+across.y)+height(middle.x-across.x,middle.y-across.y))*.5;
		bankRise << ground-(reach.start.y+reach.end.y)*.5; leveedLength+=a.distanceFrom(b)*4;
	}
	if (!bankRise.isEmpty())
	{
		bankRise.sort();
		DBG_LOG(U"[RiverLevees] leveedKm={:.1f} bankRiseMedian={:.1f} bankRiseP90={:.1f}"_fmt(leveedLength/1000,bankRise[bankRise.size()/2],bankRise[bankRise.size()*9/10]));
	}
	DBG_LOG(U"[RiverNetwork] reaches={} lengthKm={:.1f} confluences={} spillways={} sinks={} self={} exhausted={}"_fmt(reaches.size(),length/1000,confluences,spillways,sinks,m_statistics.selfIntersections,m_statistics.exhausted));
}
