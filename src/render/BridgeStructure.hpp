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
	inline MeshData pier(Vec3 position,Vec3 right,double ground,double top,double roadWidth,double fraction=1,double columnOffset=0)
	{
		MeshData mesh;const Vec3 along{-right.z,0,right.x};
		auto point=[&](double x,double y,double z){return Vec3{position.x,y,position.z}+right*x+along*z;};
		const double height=Max(.5,top-ground),cap=Min(.95,height*.2),columnTop=top-cap;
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
		join(ring(ground-.25,4.8,4.2),ring(ground+.16,4.8,4.2));
		const double columnHeight=Max(.2,columnTop-ground-.15);
		const double poured=Clamp(fraction,0.0,1.0);
		if(poured>.01) join(ring(ground+.15,2.45,1.85),ring(ground+.15+columnHeight*poured,2.1,1.65));
		if(fraction>=.99)
		{
			const double crosshead=Clamp(roadWidth*.78,3.6,12.0);
			join(ring(columnTop,2.1,1.65),ringAt(0,columnTop+cap*.65,crosshead,2.0));
			join(ringAt(0,columnTop+cap*.65,crosshead,2.0),ringAt(0,top,crosshead,2.0));
		}
		return mesh;
	}
	/// @brief 道路をまたぐ門型の橋脚。両脇の柱に梁を渡して床版を受ける。
	/// @param position 床版の中心。@param columnLeft,columnRight 柱の中心の横位置 [m]。@param grounds 左右の柱の地面の高さ。
	/// @param centreGround 床版中央直下の地盤高。@param columnHeight 下の道路の高さから求めた柱高。
	inline MeshData portal(Vec3 position, Vec3 right, std::pair<double, double> grounds, double top,
		double columnLeft, double columnRight, double centreGround, double fraction = 1, double scale = 1, double columnHeight = -1)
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
		const double beam = PierLayout::beamDepth(columnRight - columnLeft, scale);
		const double minimum = centreGround + Max(PierLayout::kPortalClearance, columnHeight);
		// 桁下に梁のせいを取れないときは主桁と一体の横梁にし、下端を沓座、上端を床版下面までに収める。
		const double soffit = Min(top, Max(top - beam, minimum));
		const double beamTop = Max(top, soffit + PierLayout::kMinimumBeamDepth);
		const double poured = Clamp(fraction, 0.0, 1.0);
		for (const auto& [x, ground] : { std::pair{ columnLeft, grounds.first }, std::pair{ columnRight, grounds.second } })
		{
			box(x - footing, x + footing, ground - .25 * scale, ground + .16 * scale, footing);
			if (poured > .01)
			{
				box(x - columnHalf, x + columnHalf, ground + .1, ground + .1 + Max(.2, soffit - ground - .1) * poured, depthHalf - .05);
			}
		}
		if (fraction >= .99) { box(columnLeft - columnHalf - .2, columnRight + columnHalf + .2, soffit, beamTop, depthHalf + .1); }
		return mesh;
	}
	/// @brief 配置済みの橋脚を、単柱か門型かに応じて作る。
	inline MeshData support(const RoadEdge& edge,const CubicBezier& curve,const RoadObject& object,const World& world,double top,double fraction=1)
	{
		const Vec3 centre=PierLayout::deckCentre(edge,curve,object.arcPos),right=tangentToRight(curve.tangentAt(Clamp(object.arcPos,0.0f,curve.totalLength)));
		const auto groundAt=[&](Vec3 p){return static_cast<double>(world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.z)));};
		if(PierLayout::isPortal(object))
		{
			return portal(centre,right,{groundAt(centre+right*object.columnLeft),groundAt(centre+right*object.columnRight)},top,object.columnLeft,object.columnRight,groundAt(centre),fraction,object.scale,object.heightOverride);
		}
		const auto [left,rightEdge]=edge.structuralSpanAt(curve.totalLength>0 ? Clamp(object.arcPos/curve.totalLength,0.0f,1.0f) : 0.0f);
		return pier(centre,right,groundAt(centre+right*object.columnLeft),top,rightEdge-left,fraction,object.columnLeft);
	}
	/// @param span 弧長 [m] → 構造の左端・右端（道路中心からの横位置、右が正）。桁は床版の幅と中心に合わせる。
	template<class Span>
	inline MeshData girdersAlong(const CubicBezier& curve,Span span,double endArc,double startArc=0)
	{
		MeshData mesh;
		for(double arc=startArc;arc<endArc-.01;arc+=5)
		{
			const double next=Min(endArc,arc+5);
			const Vec3 rightA=tangentToRight(curve.tangentAt(static_cast<float>(arc))),rightB=tangentToRight(curve.tangentAt(static_cast<float>(next)));
			const auto [leftA,rightEdgeA]=span(arc);const auto [leftB,rightEdgeB]=span(next);
			const double centerA=(leftA+rightEdgeA)*.5,centerB=(leftB+rightEdgeB)*.5,widthA=rightEdgeA-leftA,widthB=rightEdgeB-leftB;
			const Vec3 baseA=curve.positionAt(static_cast<float>(arc)),baseB=curve.positionAt(static_cast<float>(next));
			const Vec3 right=tangentToRight(curve.tangentAt(static_cast<float>((arc+next)*.5)));
			for(double girderSide:{-1.0,1.0})
			{
				const Vec3 a=baseA+rightA*(centerA+girderSide*widthA*.27),b=baseB+rightB*(centerB+girderSide*widthB*.27);
				for(const auto& layer:std::array<Vec3,3>{Vec3{.46,.10,-1.12},Vec3{.12,.86,-.65},Vec3{.46,.10,-.20}})
				{
					const Vec3 p=a+Vec3{0,layer.z,0},q=b+Vec3{0,layer.z,0};
					const Vec3 side=right*layer.x*.5,up{0,layer.y*.5,0};
					quad(mesh,p-side-up,q-side-up,q-side+up,p-side+up);
					quad(mesh,q+side-up,p+side-up,p+side+up,q+side+up);
					quad(mesh,p-side+up,q-side+up,q+side+up,p+side+up);
					quad(mesh,q-side-up,p-side-up,p+side-up,q+side-up);
					quad(mesh,p-side-up,p-side+up,p+side+up,p+side-up);
					quad(mesh,q+side-up,q+side+up,q-side+up,q-side-up);
				}
			}
		}
		return mesh;
	}
	/// @brief 床版の下面と側面。路面の帯は上面だけなので、見上げたときに抜けないようここで閉じる。
	/// @param span girdersAlong と同じ。
	template<class Span>
	inline MeshData deckAlong(const CubicBezier& curve,Span span,double endArc,double startArc=0)
	{
		constexpr double kTop=-.02,kBottom=-.24;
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

	/// @brief 地上交差点の中に橋桁が突き出さないよう、路面と同じ位置で止める。
	[[nodiscard]] inline std::pair<double, double> limits(const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& curve)
	{
		const double a = !edge.tunnel && RoadEnvironment::bridgeEnd(network, edge.nodeA) ? edge.cutoffA : 0;
		const double b = !edge.tunnel && RoadEnvironment::bridgeEnd(network, edge.nodeB) ? edge.cutoffB : 0;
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
			if (!edge.tunnel) { result.deck = deckAlong(curve, spanAt, endArc, startArc); }
			if (layout.reinforced.isEmpty()) { result.girders = girdersAlong(curve, spanAt, endArc, startArc); }
			double cursor = layout.reinforced.isEmpty() ? endArc : startArc;
			for (const auto& [start, end] : layout.reinforced)
			{
				if (start > cursor) { append(result.girders, girdersAlong(curve, spanAt, Min(start, endArc), cursor)); }
				cursor = Max(cursor, end);
			}
			if (cursor < endArc) { append(result.girders, girdersAlong(curve, spanAt, endArc, cursor)); }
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

	[[nodiscard]] inline ColorF girderColor() { return ColorF{ .24, .29, .31 }.removeSRGBCurve(); }
	[[nodiscard]] inline ColorF steelColor() { return ColorF{ .72, .79, .81 }.removeSRGBCurve(); }

	inline MeshData girders(const CubicBezier& curve,double width,double endArc)
	{
		return girdersAlong(curve,[width](double){return std::pair<double,double>{-width*.5,width*.5};},endArc);
	}
}
