#pragma once
#include "../road/BezierUtil.hpp"
#include "../road/BridgeLayout.hpp"
#include "../road/RoadEnvironment.hpp"
#include "../road/PierLayout.hpp"
#include "../world/World.hpp"

/// @brief Shared completed and in-progress concrete geometry, in metres.
namespace BridgeStructure
{
	inline void append(MeshData& target,const MeshData& mesh)
	{
		const uint32 offset=static_cast<uint32>(target.vertices.size());target.vertices.append(mesh.vertices);
		for(const auto& t:mesh.indices) target.indices << TriangleIndex32{offset+t.i0,offset+t.i1,offset+t.i2};
	}
	inline void quad(MeshData& mesh,Vec3 a,Vec3 b,Vec3 c,Vec3 d)
	{
		const Float3 normal{(b-a).cross(c-a).normalized()};const uint32 n=static_cast<uint32>(mesh.vertices.size());
		const double width=a.distanceFrom(d),height=a.distanceFrom(b);
		mesh.vertices << Vertex3D{Float3{a},normal,Float2{0,0}} << Vertex3D{Float3{b},normal,Float2{0,static_cast<float>(height*.5)}}
			<< Vertex3D{Float3{c},normal,Float2{static_cast<float>(width*.5),static_cast<float>(height*.5)}} << Vertex3D{Float3{d},normal,Float2{static_cast<float>(width*.5),0}};
		mesh.indices << TriangleIndex32{n,n+1,n+2} << TriangleIndex32{n,n+2,n+3};
	}
	/// @param columnOffset 柱の中心を床版の中心から横へずらす量 [m]（右が正）。梁は床版の中心に残す。
	inline MeshData pier(Vec3 position,Vec3 right,double ground,double top,double roadWidth,double fraction=1,double columnOffset=0,
		double minimumSoffit = -Math::Inf, Optional<double> foundationGround = none)
	{
		MeshData mesh;const Vec3 along{-right.z,0,right.x};
		auto point=[&](double x,double y,double z){return Vec3{position.x,y,position.z}+right*x+along*z;};
		const auto head = PierLayout::singleCap(roadWidth, ground, top, minimumSoffit);
		const double columnTop = head.bottom, cap = head.top - head.bottom;
		auto ringAt=[&](double x,double y,double width,double depth)
		{
			const double w=width*.5,d=depth*.5,chamfer=.16;
			return std::array<Vec3,8>{point(x-w+chamfer,y,-d),point(x+w-chamfer,y,-d),point(x+w,y,-d+chamfer),point(x+w,y,d-chamfer),
				point(x+w-chamfer,y,d),point(x-w+chamfer,y,d),point(x-w,y,d-chamfer),point(x-w,y,-d+chamfer)};
		};
		auto ring=[&](double y,double width,double depth) { return ringAt(columnOffset,y,width,depth); };
		auto join=[&](const auto& a,const auto& b)
		{
			for(size_t i=0;i<8;++i) {const size_t j=(i+1)%8;quad(mesh,a[i],b[i],b[j],a[j]);}
			const Vec3 center=(b[0]+b[4])*.5;
			for(size_t i=0;i<8;++i)
			{
				const uint32 n=static_cast<uint32>(mesh.vertices.size());
				for(Vec3 p:{center,b[(i+1)%8],b[i]}) mesh.vertices << Vertex3D{Float3{p},Float3{0,1,0},Float2{static_cast<float>(p.x*.5),static_cast<float>(p.z*.5)}};
				mesh.indices << TriangleIndex32{n,n+1,n+2};
			}
		};
		join(ring(foundationGround.value_or(ground)-.25,4.8,4.2),ring(ground+.16,4.8,4.2));
		const double columnHeight=Max(.2,columnTop-ground-.15);
		const double poured=Clamp(fraction,0.0,1.0);
		if(poured>.01) join(ring(ground+.15,2.45,1.85),ring(ground+.15+columnHeight*poured,2.1,1.65));
		if(fraction>=.99)
		{
			const auto shoulder = ringAt(0, columnTop + cap * .65, head.right - head.left, 2 * head.halfLength);
			join(ring(columnTop, 2.1, 1.65), shoulder);
			join(shoulder, ringAt(0, head.top, head.right - head.left, 2 * head.halfLength));
		}
		return mesh;
	}
	/// @brief 道路をまたぐ門型の橋脚。両脇の柱に梁を渡して床版を受ける。
	/// @param position 床版の中心。@param columnLeft,columnRight 柱の中心の横位置 [m]。@param grounds 左右の柱の地面の高さ。
	/// @param centreGround 床版中央直下の地盤高。@param columnHeight 下の道路の高さから求めた柱高。
	inline MeshData portal(Vec3 position, Vec3 right, std::pair<double, double> grounds, double top,
		double columnLeft, double columnRight, double centreGround, double fraction = 1, double scale = 1, double columnHeight = -1, double seatHalfWidth = 0,
		double minimumSoffit = -Math::Inf)
	{
		MeshData mesh;const Vec3 along{-right.z,0,right.x};
		auto box=[&](double left,double rightEdge,double bottom,double upper,double halfDepth)
		{
			auto point=[&](double x,double y,double z){return Vec3{position.x,y,position.z}+right*x+along*z;};
			const Vec3 a=point(left,bottom,-halfDepth),b=point(rightEdge,bottom,-halfDepth),c=point(rightEdge,bottom,halfDepth),d=point(left,bottom,halfDepth);
			const Vec3 up{0,upper-bottom,0};
			quad(mesh,a,a+up,b+up,b);quad(mesh,b,b+up,c+up,c);quad(mesh,c,c+up,d+up,d);quad(mesh,d,d+up,a+up,a);
			quad(mesh,a+up,d+up,c+up,b+up);quad(mesh,a,b,c,d);
		};
		const double columnHalf = .8 * scale, depthHalf = .85 * scale, footing = BridgeLayout::kFootingHalf * scale;
		const auto head = PierLayout::portalCap(seatHalfWidth, columnLeft, columnRight, scale,
			centreGround, columnHeight, top, minimumSoffit);
		const double poured = Clamp(fraction, 0.0, 1.0);
		for (const auto& [x, ground] : { std::pair{ columnLeft, grounds.first }, std::pair{ columnRight, grounds.second } })
		{
			box(x - footing, x + footing, ground - .25 * scale, ground + .16 * scale, footing);
			if (poured > .01)
			{
				box(x - columnHalf, x + columnHalf, ground + .1, ground + .1 + Max(.2, head.bottom - ground - .1) * poured, depthHalf - .05);
			}
		}
		if (fraction >= .99)
		{
			box(head.left, head.right, head.bottom, head.top, head.halfLength);
		}
		return mesh;
	}
	/// @brief 配置済みの橋脚を、単柱か門型かに応じて作る。
	inline MeshData support(const RoadEdge& edge,const CubicBezier& curve,const RoadObject& object,const World& world,double top,double fraction=1,
		double minimumSoffit = -Math::Inf)
	{
		const Vec3 centre=PierLayout::deckCentre(edge,curve,object.arcPos),right=tangentToRight(curve.tangentAt(Clamp(object.arcPos,0.0f,curve.totalLength)));
		const auto groundAt=[&](Vec3 p){return static_cast<double>(world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z)));};
		const auto [left,rightEdge]=edge.structuralSpanAt(curve.totalLength>0 ? Clamp(object.arcPos/curve.totalLength,0.0f,1.0f) : 0.0f);
		if (PierLayout::isPortal(object))
		{
			return portal(centre, right, { groundAt(centre + right * object.columnLeft), groundAt(centre + right * object.columnRight) },
				top, object.columnLeft, object.columnRight, groundAt(centre), fraction, object.scale, object.heightOverride,
				(rightEdge - left) * .5 - .5, minimumSoffit);
		}
		const Vec3 column = centre + right * object.columnLeft;
		const Vec3 along{-right.z,0,right.x};
		const double ground = groundAt(column);
		double foundationGround = ground;
		// 斜面で谷側の角が浮かないよう、基礎の下端を平面寸法内の地表より下まで延ばす。
		for (const double lateral : {-2.4,0.,2.4})
		for (const double longitudinal : {-2.1,0.,2.1})
		{
			foundationGround = Min(foundationGround,groundAt(column + right*lateral + along*longitudinal));
		}
		return pier(centre,right,ground,top,rightEdge-left,fraction,object.columnLeft,minimumSoffit,foundationGround);
	}
	/// @brief 同じ支点から沓座と下道による梁下面の制限を取り出す。施工途中も完成後も同じ高さにする。
	inline MeshData support(const RoadEdge& edge, const CubicBezier& curve, const RoadObject& object,
		const World& world, const BridgeLayout::Edge& layout, double fraction = 1)
	{
		const double top = curve.positionAt(object.arcPos).y + kRoadSurfaceLift - layout.seatDepth(object.arcPos);
		return support(edge, curve, object, world, top, fraction, layout.minimumSoffit(object.arcPos));
	}

	/// @brief 床版の下面と側面。路面の帯は上面だけなので、見上げたときに抜けないようここで閉じる。
	/// @param span girdersAlong と同じ。
	template<class Span>
	inline MeshData deckAlong(const CubicBezier& curve,Span span,double endArc,double startArc=0, bool capA=false, bool capB=false)
	{
		constexpr double kTop=-.02,kBottom=-BridgeLayout::kSlabBottom;
		MeshData mesh;
		for(double arc=startArc;arc<endArc-.01;arc+=5)
		{
			const double next=Min(endArc,arc+5);
			const Vec3 rightA=tangentToRight(curve.tangentAt(static_cast<float>(arc))),rightB=tangentToRight(curve.tangentAt(static_cast<float>(next)));
			const Vec3 a=curve.positionAt(static_cast<float>(arc)),b=curve.positionAt(static_cast<float>(next));
			const auto [leftA,rightEdgeA]=span(arc);const auto [leftB,rightEdgeB]=span(next);
			const Vec3 top{0,kTop,0},bottom{0,kBottom,0};
			const Vec3 al=a+rightA*leftA,ar=a+rightA*rightEdgeA,bl=b+rightB*leftB,br=b+rightB*rightEdgeB;
			quad(mesh,al+bottom,ar+bottom,br+bottom,bl+bottom);
			quad(mesh,bl+bottom,bl+top,al+top,al+bottom);
			quad(mesh,ar+bottom,ar+top,br+top,br+bottom);
			if (capA && arc == startArc) { quad(mesh, al+bottom, al+top, ar+top, ar+bottom); }
			if (capB && next == endArc) { quad(mesh, br+bottom, br+top, bl+top, bl+bottom); }
		}
		return mesh;
	}
	/// @brief 建設中と完成後に共通の上部工。材料ごとに結合し、部材の本数で描画回数を増やさない。
	struct Superstructure
	{
		MeshData deck, girders, steel;
	};

	/// @brief 部材の軸に直交する長方形断面。鉛直材は道路の幅方向を基準にする。
	inline void addMember(MeshData& mesh, Vec3 a, Vec3 b, double width, double depth, Vec3 lateral)
	{
		constexpr double kMinLength = .01;
		if (a.distanceFromSq(b) < kMinLength * kMinLength) { return; }
		const Vec3 axis = (b - a).normalized();
		const Vec3 horizontal = Vec3{ 0, 1, 0 }.cross(axis);
		const Vec3 right = horizontal.lengthSq() > 1e-8 ? horizontal.normalized() : lateral;
		const Vec3 side = right * (width * .5), up = axis.cross(right) * (depth * .5);
		quad(mesh, a-side-up, b-side-up, b-side+up, a-side+up);
		quad(mesh, b+side-up, a+side-up, a+side+up, b+side+up);
		quad(mesh, a-side+up, b-side+up, b+side+up, a+side+up);
		quad(mesh, b-side-up, a-side-up, a+side-up, b+side-up);
		quad(mesh, a-side-up, a-side+up, a+side+up, a+side-up);
		quad(mesh, b+side-up, b+side+up, b-side+up, b-side-up);
	}

	/// @brief 床版中心を原点とする桁列。両端と中央で幅が変わっても桁番号を保つ。
	struct Section
	{
		Vec3 centre, right;
		double spacing, flange, depth;
		int count;

		[[nodiscard]] Vec3 axis(int i) const { return centre + right * ((i - (count - 1) * .5) * spacing); }

		/// @brief 2 主桁は広い底板を持つ閉断面。多主桁は上下フランジとウェブの外周を一筆でたどる。
		[[nodiscard]] std::array<Vec3, 12> profile(int i) const
		{
			const Vec3 p = axis(i);
			const auto at = [&](double x, double d) { return p + right * x - Vec3{ 0, d, 0 }; };
			const double w = .5 * flange;
			if (count == 2)
			{
				return { at(-w, depth), at(-w * 1.28, .18), at(w * 1.28, .18), at(w, depth) };
			}
			const double web = Min(w * .32, .064), lip = Clamp(depth * .055, .075, .125);
			const double shoulder = BridgeLayout::kSlabBottom + lip;
			return { at(-w, depth), at(-w, depth - lip), at(-web, depth - lip), at(-web, shoulder),
				at(-w, shoulder), at(-w, .18), at(w, .18), at(w, shoulder),
				at(web, shoulder), at(web, depth - lip), at(w, depth - lip), at(w, depth) };
		}
	};

	/// @brief 支承は沓座から下フランジまで。中間の対傾構は下フランジより上に収める。
	inline void crossFrame(MeshData& mesh, const Section& section, bool solid, bool pads)
	{
		const Vec3 down{ 0, -1, 0 };
		const Vec3 along{ -section.right.z, 0, section.right.x };
		const double top = BridgeLayout::kSlabBottom + .09, bottom = section.depth - .12;
		if (solid)
		{
			const Vec3 offset = down * ((top + bottom) * .5);
			addMember(mesh, section.axis(0) + offset, section.axis(section.count - 1) + offset,
				.26, bottom - top, along);
		}
		else
		{
			for (int i = 1; i < section.count; ++i)
			{
				const Vec3 a = section.axis(i - 1), b = section.axis(i);
				addMember(mesh, a + down * top, b + down * bottom, .105, .095, along);
				addMember(mesh, a + down * bottom, b + down * top, .105, .095, along);
			}
		}
		if (section.count > 2)
		{
			// 外桁のウェブを、横桁・対傾構の取付位置で上下のフランジへつなぐ。
			for (const int i : { 0, section.count - 1 })
			{
				const Vec3 p = section.axis(i);
				addMember(mesh, p + down * BridgeLayout::kSlabBottom, p + down * (section.depth - .055),
					solid ? .16 : .10, section.flange * .9, along);
			}
		}
		if (!pads) { return; }
		for (int i = 0; i < section.count; ++i)
		{
			const Vec3 p = section.axis(i) + down * (section.depth + BridgeLayout::kPadHeight * .5);
			const double half = Min(.45, .56 * section.flange);
			addMember(mesh, p - section.right * half, p + section.right * half, .72, BridgeLayout::kPadHeight, along);
		}
	}

	/// @brief 橋端と施工中の切り口だけを塞ぐ。分割点や通常の断面間には内部の蓋を作らない。
	inline void closeGirders(MeshData& mesh, const Section& section, bool atStart)
	{
		for (int i = 0; i < section.count; ++i)
		{
			const auto ring = section.profile(i);
			const auto face = [&](int a, int b, int c, int d)
			{
				if (atStart) { quad(mesh, ring[a], ring[b], ring[c], ring[d]); }
				else { quad(mesh, ring[d], ring[c], ring[b], ring[a]); }
			};
			if (section.count == 2) { face(0, 1, 2, 3); }
			else { face(0, 1, 10, 11); face(2, 3, 8, 9); face(4, 5, 6, 7); }
		}
	}

	/// @param span 弧長 [m] → 床版の左右端。各断面の向きと幅を個別に使い、曲線でも隣接する面を共有する。
	template<class Span>
	inline MeshData girdersAlong(const CubicBezier& curve, Span span, double endArc, double startArc = 0,
		const BridgeLayout::Edge& layout = {})
	{
		MeshData mesh;
		if (endArc <= startArc) { return mesh; }
		const auto [left, right] = span((startArc + endArc) * .5);
		const int count = layout.count ? layout.count : BridgeLayout::girderCount(right - left);
		const auto section = [&](double arc, double depth)
		{
			const auto [a, b] = span(arc);
			const double width = b - a;
			const double overhang = count == 2 ? width * .26 : Min(1.35, width / (2 * count));
			const double spacing = (width - 2 * overhang) / (count - 1);
			const double flange = count == 2 ? spacing * .51 : Min(spacing * .36, .48 + .14 * depth);
			const float station = static_cast<float>(arc);
			const Vec3 lateral = tangentToRight(curve.tangentAt(station));
			return Section{ curve.positionAt(station) + lateral * ((a + b) * .5), lateral, spacing, flange, depth, count };
		};
		const int sides = count == 2 ? 4 : 12;
		const auto sweep = [&](const BridgeLayout::GirderSpan& run)
		{
			const double start = Max(run.start, startArc), end = Min(run.end, endArc);
			if (end - start < .001) { return; }
			const double length = run.end - run.start;
			const int cuts = Max(1, static_cast<int>(Ceil(length / 7.5))) * 2;
			Section previous = section(start, run.depthAt(start));
			const bool first = start == startArc && (layout.terminalA || !layout.count || startArc > .001);
			const bool last = end == endArc && (layout.terminalB || !layout.count || endArc < curve.totalLength - .001);
			if (first || layout.reinforced.any([&](const auto& range) { return Abs(start - range.second) < .001; }))
			{
				closeGirders(mesh, previous, true);
			}
			const int from = static_cast<int>(Floor((start - run.start) * cuts / length));
			double cursor = start;
			for (int i = from + 1; i <= cuts && cursor < end; ++i)
			{
				double next = Min(end, run.start + length * i / cuts);
				if (end - next < .001) { next = end; }
				if (next - cursor < .001) { continue; }
				const Section current = section(next, run.depthAt(next));
				for (int j = 0; j < count; ++j)
				{
					const auto p = previous.profile(j), q = current.profile(j);
					for (int k = 0; k < sides; ++k)
					{
						const int l = (k + 1) % sides;
						quad(mesh, p[k], q[k], q[l], p[l]);
					}
				}
				cursor = next;
				previous = current;
			}
			if (last || layout.reinforced.any([&](const auto& range) { return Abs(end - range.first) < .001; }))
			{
				closeGirders(mesh, previous, false);
			}
		};
		if (!layout.count) { sweep({ startArc, endArc, 1.17, 1.17, 1.17 }); }
		else { for (const auto& run : layout.spans) { sweep(run); } }
		for (const auto& frame : layout.frames)
		{
			if (frame.arc < startArc || frame.arc > endArc) { continue; }
			const double depth = layout.seatDepth(frame.arc) - kRoadSurfaceLift - BridgeLayout::kPadHeight;
			crossFrame(mesh, section(frame.arc, depth), frame.support, frame.pads);
		}
		return mesh;
	}

	/// @brief 地上側の舗装端から橋端までの床版下面。盛土を閉じる擁壁や法面は地形側に任せる。
	inline void approachDeck(MeshData& mesh, Vec3 leftA, Vec3 rightA, Vec3 leftB, Vec3 rightB)
	{
		const Vec3 bottom{ 0, -BridgeLayout::kSlabBottom, 0 }, rim{ 0, -.08, 0 };
		quad(mesh, leftA + bottom, rightA + bottom, rightB + bottom, leftB + bottom);
		quad(mesh, leftB + bottom, leftB + rim, leftA + rim, leftA + bottom);
		quad(mesh, rightA + bottom, rightA + rim, rightB + rim, rightB + bottom);
	}

	/// @brief 床版と同じ断面にある端支点だけを構築する。手前の盛土には沓座の背面を差し込む。
	inline void abutments(MeshData& mesh, const RoadEdge& edge, const CubicBezier& curve,
		const BridgeLayout::Edge& layout, double start, double end)
	{
		for (const auto& frame : layout.frames)
		{
			if (!frame.abutment || frame.arc < start || frame.arc > end) { continue; }
			const float arc = static_cast<float>(frame.arc);
			const Vec3 centre = PierLayout::deckCentre(edge, curve, arc);
			const Vec3 right = tangentToRight(curve.tangentAt(arc));
			const auto [a, b] = edge.structuralSpanAt(arc / curve.totalLength);
			const double seat = centre.y + kRoadSurfaceLift - layout.seatDepth(frame.arc);
			const auto head = PierLayout::abutmentCap(b - a, seat, frame.minimumSoffit);
			const Vec3 p{ centre.x, (head.bottom + head.top) * .5, centre.z };
			addMember(mesh, p + right * head.left, p + right * head.right, 2 * head.halfLength, head.top - head.bottom, right);
		}
		for (const bool atB : { false, true })
		{
			const auto& approach = atB ? layout.approachB : layout.approachA;
			if (!approach || (atB ? end < curve.totalLength - .001 : start > .001)) { continue; }
			const float arc = atB ? curve.totalLength : 0.f;
			const Vec3 p = curve.positionAt(arc), right = tangentToRight(curve.tangentAt(arc));
			const auto [a, b] = edge.structuralSpanAt(atB ? 1.f : 0.f);
			if (atB) { approachDeck(mesh, p + right * a, p + right * b, approach->left, approach->right); }
			else { approachDeck(mesh, approach->left, approach->right, p + right * a, p + right * b); }
		}
	}

	/// @brief 一本道では橋台の節点まで桁を通す。分岐交差点では路面と同じ切り口で止める。
	[[nodiscard]] inline std::pair<double, double> limits(const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& curve)
	{
		const double a = !edge.tunnel && RoadEnvironment::bridgeEnd(network, edge.nodeA)
			&& !BridgeLayout::continuation(network, edge, false) ? edge.cutoffA : 0;
		const double b = !edge.tunnel && RoadEnvironment::bridgeEnd(network, edge.nodeB)
			&& !BridgeLayout::continuation(network, edge, true) ? edge.cutoffB : 0;
		return { a, Max(a, curve.totalLength - b) };
	}

	/// @brief 橋軸順に割り付けた部材を架設済み区間で切る。
	/// @param endArc 架設済み床版の終端。主塔の架設中には始端と同じ値を与える。
	[[nodiscard]] inline Superstructure build(const RoadEdge& edge, const CubicBezier& curve, const BridgeLayout::Edge& layout,
		double startArc, double endArc, double towerFraction = 1, bool rigged = true)
	{
		using BridgeLayout::Lift;
		Superstructure result;
		const auto spanAt = [&](double arc) { return edge.structuralSpanAt(static_cast<float>(arc / curve.totalLength)); };
		if (endArc > startArc)
		{
			if (!edge.tunnel)
			{
				result.deck = deckAlong(curve, spanAt, endArc, startArc, (layout.terminalA && !layout.approachA) || startArc > .001,
					(layout.terminalB && !layout.approachB) || endArc < curve.totalLength - .001);
				abutments(result.deck, edge, curve, layout, startArc, endArc);
				// 坑口では橋の割付がなく、既定の主桁を作ると切通しの路肩にフランジが現れる。
				result.girders = girdersAlong(curve, spanAt, endArc, startArc, layout);
			}
		}

		result.steel.vertices.reserve(layout.members.size() * 24);
		result.steel.indices.reserve(layout.members.size() * 12);
		for (const auto& member : layout.members)
		{
			auto a = member.from, b = member.to;
			if (member.lift == Lift::Tower)
			{
				if (towerFraction <= 0) { continue; }
				if (a.position.y == b.position.y && towerFraction < 1) { continue; }
				b.position = a.position.lerp(b.position, towerFraction);
			}
			else if (member.lift == Lift::Cable)
			{
				if (!rigged) { continue; }
			}
			else
			{
				if (a.arc > b.arc) { std::swap(a, b); }
				if (endArc <= startArc || a.arc > endArc || b.arc < startArc) { continue; }
				if (a.arc < b.arc)
				{
					const Vec3 from = a.position, to = b.position;
					if (a.arc < startArc) { a.position = from.lerp(to, (startArc - a.arc) / (b.arc - a.arc)); }
					if (b.arc > endArc) { b.position = from.lerp(to, (endArc - a.arc) / (b.arc - a.arc)); }
				}
			}
			addMember(result.steel, a.position, b.position, member.width, member.depth,
				tangentToRight(curve.tangentAt(static_cast<float>(a.arc))));
		}
		return result;
	}

	[[nodiscard]] inline ColorF girderColor() { return ColorF{ .38, .47, .49 }.removeSRGBCurve(); }
	[[nodiscard]] inline ColorF steelColor() { return ColorF{ .72, .79, .81 }.removeSRGBCurve(); }

	inline MeshData girders(const CubicBezier& curve,double width,double endArc)
	{
		return girdersAlong(curve,[width](double){return std::pair<double,double>{-width*.5,width*.5};},endArc);
	}
}
