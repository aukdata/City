#include "RoadRenderer.hpp"
#include "RoadRenderDetail.hpp"
#include "MeshGeometry.hpp"
#include "MountainRoadGeometry.hpp"
#include "../road/RoadEnvironment.hpp"
#include "../road/RoadGeometry.hpp"
#include "../road/CrosswalkSurface.hpp"

using namespace RoadRenderDetail;
using MeshGeometry::appendOrientedBox;

/// @file
/// @brief 電柱・沿道設備・排水設備の構築。

void RoadRenderer::appendLamps(Array<Float4>& lamps) const
{
	for (const auto& [edge,batches] : m_streetFurnitureCache)
	{
		for (const auto& batch : batches) { if (!batch.lamps.isEmpty()) { lamps.append(batch.lamps); } }
	}
}

namespace
{
	/// @brief CPU cylinders keep round utility hardware in the existing material batches.
	void appendCylinder(MeshData& mesh, Vec3 center, double radius, double height, uint32 sides = 12)
	{
		auto cylinder = MeshData::Cylinder(Float3{center}, radius, height, sides);
		appendMeshData(mesh,cylinder);
	}
	/// @brief 腕金の向きを両端で揃え、高圧線・低圧線・通信線をそれぞれの金具へ渡す。
	void appendWires(MeshData& cableMd, Vec3 fromPole, Vec2 fromSide, Vec3 toPole, Vec2 toSide)
	{
		if (fromSide.dot(toSide)<0) { toSide=-toSide; }
		struct Wire { double side, level, sagRatio; float radius; };
		constexpr std::array<Wire,8> wires{Wire{-.75,3.95,.015,.014f},{0.,3.95,.015,.014f},{.75,3.95,.015,.014f},
			{-.75,3.15,.018,.013f},{.75,3.15,.018,.013f},{-.4,1.08,.022,.027f},{.4,1.08,.024,.018f},{-.28,.79,.026,.018f}};
		for (const auto& wire : wires)
		{
			const Vec3 from=fromPole+Vec3{fromSide.x*wire.side,wire.level,fromSide.y*wire.side};
			const Vec3 to=toPole+Vec3{toSide.x*wire.side,wire.level,toSide.y*wire.side};
			const double sag=Min(wire.level<2 ? .79 : .65,from.distanceFrom(to)*wire.sagRatio);
			constexpr int segments=6;
			Vec3 previous=from;
			for (int step=1;step<=segments;++step)
			{
				const double t=static_cast<double>(step)/segments;
				const Vec3 current=from.lerp(to,t)-Vec3{0,4*sag*t*(1-t),0};
				const Vec3 delta=current-previous;
				if (delta.lengthSq()>1e-6)
				{
					const uint32 base=static_cast<uint32>(cableMd.vertices.size());
					const Float3 dir{delta.normalized()};
					for (const Vec3 end : {previous,current})
					for (const float side : {-1.f,1.f})
					{
						cableMd.vertices << Vertex3D{Float3{end},dir,Float2{side,wire.radius}};
					}
					cableMd.indices << TriangleIndex32{base,base+1,base+2} << TriangleIndex32{base+2,base+1,base+3};
				}
				previous=current;
			}
		}
	}
}

Array<RoadRenderer::PoleLink> RoadRenderer::junctionWires(const RoadNetwork& network,const RoadEdge& edge,
	const CubicBezier& curve,const World& world) const
{
	Array<PoleLink> links;
	if (edge.useElevation || edge.tunnel) { return links; }
	const auto anchor=[&](const RoadEdge& road,const CubicBezier& path,int node)->Optional<PoleAnchor>
	{
		if (road.useElevation || road.tunnel) { return none; }
		StripRange range;
		if (!calcStripRange(path.totalLength,road.cutoffA,road.cutoffB,range)) { return none; }
		for (const auto& part : road.parts)
		{
			if (part.type!=RoadPartType::UtilityPole || part.build!=BuildState::Built
				|| part.placement!=RoadPartPlacement::RepeatAlongEdge) { continue; }
			const float pitch=part.useDefinitionRepeatSpacing && !part.defId.isEmpty()
				? m_partRegistry.get(part.defId).repeatSpacing : part.repeatSpacing;
			const auto spacing=RoadGeometry::poleSpacing(range.sStart,range.sEnd,pitch);
			if (!spacing.count) { continue; }
			const float s=spacing.arc(road.nodeA==node ? 0 : spacing.count-1);
			const Vec3 pos=path.positionAt(s);
			const auto tan=path.tangentAt(s).xz();
			if (tan.lengthSq()<1e-8) { continue; }
			const Vec2 right=Vec2{tan.y,-tan.x}.normalized();
			const double offset=(part.offsetL()+part.offsetR())*.5;
			const double h=road.usesDesignHeight() ? pos.y : world.sampleHeight(static_cast<float>(pos.x),static_cast<float>(pos.z));
			const double base=RoadGeometry::furnitureBaseY(road,pos,h);
			return PoleAnchor{Vec3{pos.x+right.x*offset,base+5.1,pos.z+right.y*offset},right};
		}
		return none;
	};
	for (const int nodeId : {edge.nodeA,edge.nodeB})
	{
		const auto* node=network.getNode(nodeId);
		if (!node || node->attachments.size()<2) { continue; }
		const auto from=anchor(edge,curve,nodeId);
		if (!from) { continue; }
		const Vec2 a=from->center.xz()-node->position.xz();
		if (a.lengthSq()<1.) { continue; }
		for (const auto& branch : node->attachments)
		{
			const auto* next=network.getEdge(branch.edgeId);
			if (!next || next->id==edge.id || !next->isRoadbedBuilt()) { continue; }
			const auto other=network.getBezier(next->id);
			if (!other) { continue; }
			const auto to=anchor(*next,*other,nodeId);
			if (!to || Abs(from->right.dot(to->right))<.92 || Abs(from->center.y-to->center.y)>3.) { continue; }
			const Vec2 b=to->center.xz()-node->position.xz(),span=b-a;
			if (span.lengthSq()>Square(51.) || span.lengthSq()<Square(6.)) { continue; }
			// 急カーブ外側の建物をかすめる弦は張らない。双方の電柱から見て道路方向に続く径間だけを選ぶ。
			const Vec2 direction=span.normalized();
			const double lateral=Max(Abs(direction.dot(from->right)),Abs(direction.dot(to->right)));
			if (lateral>=.45 || a.dot(direction)>-2. || b.dot(direction)<2.) { continue; }
			if ((a-direction*a.dot(direction)).length()>.5*Min(edge.totalWidth(),next->totalWidth())+.8) { continue; }
			// 接続の有無は両側で共有し、メッシュは小さい番号の道路で一度だけ作る。
			links << PoleLink{*from,*to,edge.id<next->id};
		}
	}
	return links;
}

/// @brief 継ぎ目の両側の壁芯を照合する。分合流、坑口、反対側の壁、段差はつながない。
RoadRenderer::BarrierEnds RoadRenderer::barrierEnds(const RoadNetwork& network,const RoadEdge& edge,
	const CubicBezier& curve,const World& world)
{
	BarrierEnds result{};
	if (edge.roadType!=RoadType::Expressway || edge.tunnel) { return result; }
	const auto point=[&](const RoadEdge& road,const CubicBezier& bez,bool atA)->Optional<Vec3>
	{
		for (const auto& part : road.parts)
		{
			if (part.build!=BuildState::Built || part.defId!=U"expressway_noise_barrier") { continue; }
			const float offset=atA ? (part.offsetA_L+part.offsetA_R)*.5f : (part.offsetB_L+part.offsetB_R)*.5f;
			const float s=atA ? 0.f : bez.totalLength;
			const Vec3 pos=bez.positionAt(s);
			auto anchor=pos+tangentToRight(bez.tangentAt(s))*offset;
			anchor.y=RoadGeometry::furnitureBaseY(road,pos,world.sampleHeight(static_cast<float>(anchor.x),static_cast<float>(anchor.z)));
			return anchor;
		}
		return none;
	};
	for (int i=0;i<2;++i)
	{
		const auto a=point(edge,curve,i==0);
		if (!a) { continue; }
		const auto* node=network.getNode(i==0 ? edge.nodeA : edge.nodeB);
		if (!node || node->attachments.size()!=2 || node->transition!=NodeTransition::Blend) { continue; }
		const auto* other=network.getEdge(node->attachments[node->attachments[0].edgeId==edge.id ? 1 : 0].edgeId);
		if (!other || other->roadType!=edge.roadType || other->tunnel) { continue; }
		const auto bez=network.getBezier(other->id);
		if (!bez) { continue; }
		const auto b=point(*other,*bez,other->nodeA==node->id);
		if (b && Abs(a->y-b->y)<.35 && a->xz().distanceFromSq(b->xz())<1.) { result[i]=(*a+*b)*.5; }
	}
	return result;
}

Array<RoadRenderer::LaneLineMeshData> RoadRenderer::buildFurnitureMeshData(
	const RoadEdge& edge, const CubicBezier& bezier,
	const HeightSnapshot& world,
	const MountainRoadGeometry::GuardRail& guardRail,
	float marginA, float marginB,const Array<PoleLink>& wires,const BarrierEnds& barrier,const Array<Vec2>& loweredWalks)
{
	StripRange range;
	if (!calcStripRange(bezier.totalLength, marginA, marginB, range)) return {};

	MeshData poleMd;
	MeshData cableMd;
	for (const auto& [a,b,draw] : wires)
	{
		if (draw) { appendWires(cableMd,a.center,a.right,b.center,b.right); }
	}
	MeshData roadsideMd;
	MeshData markerMd;
	MeshData ironMd;
	// 高速道路の路側設備（CSL road_kit の非常電話・視線誘導標・キロポストを簡略化した形）。
	MeshData cabinetMd;
	MeshData emergencyMd;
	MeshData reflectorMd;
	MeshData whiteReflectorMd;
	MeshData guideGreenMd;
	MeshData barrierMd;
	MeshData barrierGlassMd;
	MeshData lampMd;
	Array<Float4> lights;
	const auto lamp=[&](Vec3 center, Float3 size, float yaw, float kind)
	{
		appendOrientedBox(lampMd,center,size,yaw);
		lights << Float4{Float3{center},kind};
	};
	const auto mountain=MountainRoadGeometry::build(edge,bezier,world,guardRail,range.sStart,range.sEnd);

	if (RoadGeometry::isGreenway(edge))
	{
		const double half = edge.totalWidth() * .5;
		const auto foot = [&](float arc, double offset)
		{
			const Vec3 center = bezier.positionAt(arc);
			Vec3 base = center + tangentToRight(bezier.tangentAt(arc)) * offset;
			base.y = RoadGeometry::surfaceY(edge, center, world.sampleHeight(static_cast<float>(base.x), static_cast<float>(base.z)));
			return base;
		};
		// 交差点から離して低い園路灯を配置。車道用の電柱や架線は付けない。
		const float length = range.sEnd - range.sStart;
		const int count = static_cast<int>(std::round(length / 26.f));
		for (int i = 0; i < count; ++i)
		{
			const float arc = range.sStart + length * ((i + .5f) / count);
			const Vec3 base = foot(arc, (i % 2 ? -1. : 1.) * (half + .48));
			if (RoadEnvironment::coveredAt(world,base,false)) { continue; }
			appendCylinder(roadsideMd, base + Vec3{0,1.83,0}, .065, 3.92, 8);
			appendCylinder(roadsideMd, base + Vec3{0,.22,0}, .115, .54, 8);
			appendCylinder(ironMd, base + Vec3{0,3.78,0}, .18, .12, 8);
			lamp(base + Vec3{0,3.94,0}, {.28f,.25f,.28f}, 0.f, 2.f);
			appendCylinder(roadsideMd, base + Vec3{0,4.10,0}, .25, .09, 8);
		}
		// 車道の歩道まで後退する端だけに反射帯付きの車止めを置く。緑道同士の交点は空ける。
		const auto entrance = [&](float margin, float arc)
		{
			if (margin <= half + .35 || length < 6.f || half < 1.7) { return; }
			for (const double offset : {-.89 * half, 0., .89 * half})
			{
				const Vec3 base = foot(arc, offset);
				appendCylinder(roadsideMd, base + Vec3{0,.49,0}, .078, .98, 10);
				appendCylinder(reflectorMd, base + Vec3{0,.84,0}, .081, .085, 10);
				appendCylinder(ironMd, base + Vec3{0,.98,0}, .081, .035, 10);
			}
		};
		entrance(marginA,range.sStart + 1.55f);
		entrance(marginB,range.sEnd - 1.55f);
	}

	for (size_t partIndex = 0; partIndex < edge.parts.size(); ++partIndex)
	{
		const RoadPart& part = edge.parts[partIndex];
		if (part.build != BuildState::Built || part.placement != RoadPartPlacement::RepeatAlongEdge)
		{
			continue;
		}

		const float offset = (part.offsetL() + part.offsetR()) * 0.5f;
		float spacing = part.repeatSpacing;
		float jitter = part.repeatJitter;
		spacing = Max(spacing, 4.0f);
		jitter = Max(jitter, 0.0f);
		if (part.defId==U"expressway_noise_barrier")
		{
			// 壁は点状の反復設備と異なり、余りを全パネルに配分して両端を厳密に合わせる。
			const float first=barrier[0] ? 0.f : range.sStart;
			const float last=barrier[1] ? bezier.totalLength : range.sEnd;
			const int count=Max(1,static_cast<int>(Round((last-first)/spacing)));
			const float height=GenerationSettings::get().expressway_noiseBarrierHeight;
			const auto anchor=[&](int i,float arc)
			{
				if (!i && barrier[0]) { return *barrier[0]; }
				if (i==count && barrier[1]) { return *barrier[1]; }
				const Vec3 pos=bezier.positionAt(arc);
				const float t=arc/bezier.totalLength;
				const float side=Math::Lerp(part.offsetA_L+part.offsetA_R,part.offsetB_L+part.offsetB_R,t)*.5f;
				auto base=pos+tangentToRight(bezier.tangentAt(arc))*side;
				base.y=RoadGeometry::furnitureBaseY(edge,pos,world.sampleHeight(static_cast<float>(base.x),static_cast<float>(base.z)));
				return base;
			};
			Vec3 a=anchor(0,first);
			float previous=first;
			for (int i=1;i<=count;++i)
			{
				const float arc=Math::Lerp(first,last,static_cast<float>(i)/count);
				const Vec3 b=anchor(i,arc);
				const Vec2 delta=(b-a).xz();
				if (delta.lengthSq()>.001 && RoadEnvironment::outdoorSpan(world,bezier,previous,arc,edge.useElevation || edge.tunnel))
				{
					const float angle=static_cast<float>(Atan2(delta.y,delta.x));
					const auto panel=[&](MeshData& mesh,float y,float h,float depth)
					{
						const auto start=mesh.vertices.size();
						appendOrientedBox(mesh,(a+b)*.5+Vec3{0,y,0},Float3{static_cast<float>(delta.length())+.02f,h,depth},angle);
						for (size_t j=start;j<mesh.vertices.size();++j)
						{
							auto& v=mesh.vertices[j].pos;
							v.y+=static_cast<float>((b.y-a.y)*((Vec2{v.x,v.z}-a.xz()).dot(delta)/delta.lengthSq()-.5));
						}
					};
					panel(barrierMd,height*.32f,height*.64f,.12f);
					panel(barrierGlassMd,height*.82f,height*.36f,.05f);
					const auto post=[&](Vec3 v) { appendOrientedBox(markerMd,v+Vec3{0,height*.5,0},Float3{.15f,height+.05f,.18f},angle); };
					post(a);
					if (i==count && !barrier[1]) { post(b); }
				}
				previous=arc;
				a=b;
			}
			continue;
		}
		const float objectHalfDepth = (part.type == RoadPartType::UtilityPole) ? 0.12f : 0.35f;
		const float sStart = range.sStart + spacing * 0.5f;
		const float sEnd = range.sEnd - spacing * 0.25f;
		const bool pole=part.type==RoadPartType::UtilityPole;
		const auto distribution=RoadGeometry::poleSpacing(range.sStart,range.sEnd,spacing);
		if (pole ? !distribution.count : sEnd<=sStart) { continue; }

		Optional<Vec3> previousPole;
		float previousArc = pole ? distribution.arc(0) : sStart;
		Vec2 previousRight{ 0, 0 };
		const int sampleCount = pole ? distribution.count-1 : Max(1, static_cast<int>((sEnd - sStart) / spacing));
		for (int i = 0; i <= sampleCount; ++i)
		{
			const float jitterOffset = (!pole && jitter > 0.0f)
				? (static_cast<float>(((edge.id * 73856093) ^ (static_cast<int>(partIndex) * 19349663) ^ (i * 83492791)) & 1023) / 1023.0f - 0.5f) * jitter
				: 0.0f;
			const float s = pole ? distribution.arc(i) : Clamp(sStart + static_cast<float>(i) * spacing + jitterOffset, range.sStart, range.sEnd);
			const Vec3 pos = bezier.positionAt(s);
			if (!RoadEnvironment::outdoorSpan(world,bezier,previousArc,s,edge.useElevation || edge.tunnel)) { previousPole.reset(); }
			previousArc=s;
			if (RoadEnvironment::coveredAt(world,pos,edge.useElevation || edge.tunnel)) { continue; }
			const Vec3 tan3 = bezier.tangentAt(s);
			Vec2 tangent{ static_cast<float>(tan3.x), static_cast<float>(tan3.z) };
			if (tangent.lengthSq() <= 1e-8f) continue;
			tangent.normalize();
			const Vec2 right{ tangent.y, -tangent.x };
			const float yaw = static_cast<float>(std::atan2(tangent.y, tangent.x));
			const double anchorX = pos.x + right.x * static_cast<double>(offset);
			const double anchorZ = pos.z + right.y * static_cast<double>(offset);
			const double terrainY = edge.usesDesignHeight()
				? pos.y
				: world.sampleHeight(static_cast<float>(pos.x), static_cast<float>(pos.z));
			const float groundY = static_cast<float>(RoadGeometry::furnitureBaseY(edge, pos, terrainY));

			if (part.type == RoadPartType::UtilityPole)
			{
				// 橋や高架の外には立てる地面がない。電線は手前の電柱から先の電柱へ渡す。
				constexpr double kPoleFooting = 1.5;
				if (edge.useElevation && groundY - world.sampleHeight(static_cast<float>(anchorX), static_cast<float>(anchorZ)) > kPoleFooting) { continue; }
				const Vec3 poleCenter{ anchorX, groundY + 5.1f, anchorZ };
				// 電線のない単独柱は変圧器付きの電柱ではなく独立した防犯灯にする。
				const Vec3 arm=Vec3{right.x,0,right.y}*(offset>0 ? -1. : 1.);
				if (distribution.count==1 && wires.isEmpty())
				{
					appendCylinder(roadsideMd,poleCenter-Vec3{0,2.42,0},.081,5.42,10);
					appendCylinder(poleMd,poleCenter-Vec3{0,4.80,0},.137,.7,10);
					appendOrientedBox(roadsideMd,poleCenter+arm*.36+Vec3{0,.21,0},Float3{.07f,.08f,.80f},yaw);
					lamp(poleCenter+arm*.72+Vec3{0,.11,0},{.21f,.11f,.58f},yaw,2.f);
					continue;
				}
				const float armYaw = yaw + static_cast<float>(Math::HalfPi);
				auto shaft = MeshData::Cylinder(Float3{poleCenter},0.18,10.2,12);
				for (auto& vertex : shaft.vertices)
				{
					const float taper = Math::Lerp(1.0f,0.6f,Clamp((vertex.pos.y-groundY)/10.2f,0.0f,1.0f));
					vertex.pos.x = static_cast<float>(anchorX + (vertex.pos.x-anchorX)*taper);
					vertex.pos.z = static_cast<float>(anchorZ + (vertex.pos.z-anchorZ)*taper);
				}
				appendMeshData(poleMd,shaft);
				// 車道に向けた電柱共架の防犯灯。変圧器より下に短い支持腕を出す。
				appendOrientedBox(roadsideMd,poleCenter+arm*.42+Vec3{0,.21,0},Float3{.09f,.095f,.90f},yaw);
				lamp(poleCenter+arm*.84+Vec3{0,.12,0},{.20f,.095f,.55f},yaw,2.f);
				for (const double level : { 3.6, 2.8 })
				{
					appendOrientedBox(roadsideMd,poleCenter+Vec3{0,level,0},Float3{1.9f,0.10f,0.13f},armYaw);
					appendCylinder(roadsideMd,poleCenter+Vec3{0,level,0},0.19,0.12);
					for (const double armOffset : { -0.75,0.0,0.75 })
					{
						const Vec3 anchor = poleCenter + Vec3{right.x*armOffset,level+.18,right.y*armOffset};
						appendCylinder(markerMd,anchor,.055,.32,8);
						for (const double ring : { -.10,0.0,.10 }) { appendCylinder(markerMd,anchor+Vec3{0,ring,0},.10,.055,8); }
					}
				}
				// Pole-mounted transformer, mounting straps, bushings and service conduit.
				const Vec3 transformer = poleCenter + Vec3{-right.x*.43,1.65,-right.y*.43};
				appendCylinder(roadsideMd,transformer,.27,.92);
				appendCylinder(roadsideMd,transformer+Vec3{0,.49,0},.31,.07);
				appendCylinder(markerMd,transformer+Vec3{0,.63,0},.065,.22,8);
				appendOrientedBox(roadsideMd,poleCenter+Vec3{-right.x*.20,1.55,-right.y*.20},Float3{.65f,.09f,.15f},armYaw);
				appendCylinder(roadsideMd,Vec3{anchorX+right.x*.19,groundY+2.5,anchorZ+right.y*.19},.022,4.6,6);
				appendOrientedBox(markerMd,Vec3{anchorX,groundY+1.3,anchorZ},Float3{.23f,.35f,.23f},yaw);
				for (int rung = 0; rung < 11; ++rung)
				{
					const float side = rung%2 == 0 ? -1.0f : 1.0f;
					appendOrientedBox(roadsideMd,Vec3{anchorX+right.x*.22*side,groundY+2.1+rung*.52,anchorZ+right.y*.22*side},Float3{.23f,.032f,.035f},armYaw);
				}
				// 変圧器の下の通信線用バンドと引留金具。
				for (const double level : {1.08,.79})
				{
					appendCylinder(roadsideMd,poleCenter+Vec3{0,level,0},.17,.12,8);
					appendOrientedBox(roadsideMd,poleCenter+Vec3{0,level,0},Float3{.90f,.07f,.09f},armYaw);
				}
				if (previousPole)
				{
					appendWires(cableMd,*previousPole,previousRight,poleCenter,right);
				}
				previousPole = poleCenter;
				previousRight = right;
			}
			else if (part.defId == U"expressway_delineator" || part.defId == U"expressway_delineator_median")
			{
				// 防護柵上の視線誘導標。左側（路肩側）は白、中央分離帯側は橙の反射体。
				const bool median = part.defId == U"expressway_delineator_median";
				const double side = median ? -1.0 : 1.0;
				appendOrientedBox(markerMd, Vec3{ anchorX, groundY + 0.86, anchorZ }, Float3{ 0.07f, 0.26f, 0.07f }, yaw);
				appendOrientedBox(median ? reflectorMd : whiteReflectorMd, Vec3{ anchorX + right.x * 0.05 * side, groundY + 1.02, anchorZ + right.y * 0.05 * side }, Float3{ 0.03f, 0.10f, 0.10f }, yaw);
			}
			else if (part.defId == U"expressway_antiglare")
			{
				// 中央分離帯の防眩板。進行方向に対して斜めに立つ細い緑の羽板。
				appendOrientedBox(guideGreenMd, Vec3{ anchorX, groundY + 1.18, anchorZ }, Float3{ 0.16f, 0.6f, 0.025f }, yaw + 0.35f);
				appendOrientedBox(markerMd, Vec3{ anchorX, groundY + 0.82, anchorZ }, Float3{ 0.05f, 0.12f, 0.05f }, yaw);
			}
			else if (part.defId == U"expressway_light")
			{
				// ランプの道路照明: 鋼管ポールと車道側へ伸びる腕、灯具。
				const Vec3 base{ anchorX, groundY, anchorZ };
				appendCylinder(markerMd, base + Vec3{ 0, 5.0, 0 }, 0.09, 10.0, 10);
				appendOrientedBox(markerMd, base + Vec3{ right.x * 0.9, 9.9, right.y * 0.9 }, Float3{ 0.08f, 0.08f, 1.8f }, yaw);
				lamp(base + Vec3{ right.x * 1.8, 9.82, right.y * 1.8 }, Float3{ 0.32f, 0.12f, 0.62f }, yaw,3.f);
			}
			else if (part.defId == U"expressway_sos")
			{
				// 非常電話: 白い筐体・扉の朱色帯・上部の SOS 表示板（Expressway_SOS の外形寸法）。
				appendOrientedBox(cabinetMd, Vec3{ anchorX, groundY + 0.78, anchorZ }, Float3{ 0.62f, 1.56f, 0.46f }, yaw);
				appendOrientedBox(emergencyMd, Vec3{ anchorX - right.x * 0.24, groundY + 1.18, anchorZ - right.y * 0.24 }, Float3{ 0.56f, 0.30f, 0.02f }, yaw);
				appendCylinder(markerMd, Vec3{ anchorX + right.x * 0.30, groundY + 1.45, anchorZ + right.y * 0.30 }, 0.045, 2.9, 8);
				appendOrientedBox(emergencyMd, Vec3{ anchorX + right.x * 0.30, groundY + 2.75, anchorZ + right.y * 0.30 }, Float3{ 0.04f, 0.42f, 0.62f }, yaw);
			}
			else if (part.defId == U"expressway_kilopost")
			{
				// 100m ごとのキロポスト（緑地に白縁の小板）。
				appendCylinder(markerMd, Vec3{ anchorX, groundY + 0.55, anchorZ }, 0.03, 1.1, 6);
				appendOrientedBox(guideGreenMd, Vec3{ anchorX, groundY + 1.12, anchorZ }, Float3{ 0.03f, 0.24f, 0.36f }, yaw);
			}
			else if (part.type == RoadPartType::RoadsideObject)
			{
				const Vec3 center{ anchorX, groundY + 0.85f, anchorZ };
				appendOrientedBox(roadsideMd, center, Float3{ 0.45f, 1.70f, objectHalfDepth * 2.0f }, yaw);
			}
		}
	}

	// 排水桝と点検蓋は交差点の切り詰め範囲を避け、道路の地表面に沿わせる。
	if (!edge.useElevation)
	{
		constexpr float kDrainSpacing = 18.0f;
		for (const auto& part : edge.parts)
		{
			if (part.type != RoadPartType::Sidewalk || part.build != BuildState::Built) { continue; }
			const float inner = Abs(part.offsetL()) < Abs(part.offsetR()) ? part.offsetL() : part.offsetR();
			const float offset = inner + (inner < 0 ? -.22f : .22f);
			for (float arc = range.sStart + 8; arc < range.sEnd - 8; arc += kDrainSpacing)
			{
				if (loweredWalks.any([&](Vec2 interval){ return interval.x <= arc && arc <= interval.y; })) { continue; }
				const Vec3 tangent = bezier.tangentAt(arc);
				const Vec3 right = tangentToRight(tangent);
				Vec3 center = bezier.positionAt(arc) + right * offset;
				center.y = makeSlice(bezier,world,arc,kRoadSurfaceLift,edge.usesDesignHeight()).center.y + .155;
				const float yaw = static_cast<float>(Atan2(tangent.z, tangent.x));
				appendOrientedBox(roadsideMd, center, Float3{.70f,.018f,.35f}, yaw);
				for (int bar = -4; bar <= 4; ++bar)
				{
					appendOrientedBox(ironMd, center + tangent * (bar * .072) + Vec3{0,.012,0}, Float3{.022f,.016f,.32f}, yaw);
				}
			}
		}
		constexpr float kCoverSpacing = 47.0f;
		for (float arc = range.sStart + 15; arc < range.sEnd - 12; arc += kCoverSpacing)
		{
			const Vec3 tangent = bezier.tangentAt(arc);
			const Vec3 right = tangentToRight(tangent);
			Vec3 center = bezier.positionAt(arc) + right * .6;
			center.y = makeSlice(bezier,world,arc,kRoadSurfaceLift,edge.usesDesignHeight()).center.y + .012;
			appendCylinder(roadsideMd, center, .32, .012, 24);
			for (int rib = -2; rib <= 2; ++rib)
			{
				appendOrientedBox(ironMd, center + right * (rib * .09) + Vec3{0,.01,0}, Float3{.018f,.006f,.43f}, static_cast<float>(Atan2(right.z,right.x)));
			}
		}
	}
	Array<LaneLineMeshData> batches;
	for (const auto& item : {std::pair<const MeshData*,ColorF>{&mountain.wall,ColorF{.43,.45,.40}},
		{&mountain.moss,ColorF{.24,.34,.16}},{&mountain.rail,ColorF{.48,.49,.43}},
		{&mountain.posts,ColorF{.82,.81,.69}},{&mountain.reflectors,ColorF{1,.36,.07}},
		{&mountain.shotcrete,ColorF{.355,.365,.33}},{&mountain.frame,ColorF{.535,.54,.50}}})
	{
		if (!item.first->indices.isEmpty()) { batches<<LaneLineMeshData{item.second.removeSRGBCurve(),*item.first}; }
	}
	if (!poleMd.vertices.isEmpty()) batches << LaneLineMeshData{ ColorF{ 0.57, 0.57, 0.53 }.removeSRGBCurve(), std::move(poleMd) };
	if (!cableMd.vertices.isEmpty()) batches << LaneLineMeshData{ ColorF{ 0.05, 0.05, 0.045 }.removeSRGBCurve(), std::move(cableMd), true };
	if (!markerMd.vertices.isEmpty()) batches << LaneLineMeshData{ ColorF{ 0.82, 0.78, 0.64 }.removeSRGBCurve(), std::move(markerMd) };
	if (!ironMd.vertices.isEmpty()) { batches << LaneLineMeshData{ColorF{.43,.44,.43}.removeSRGBCurve(),std::move(ironMd)}; }
	if (!roadsideMd.vertices.isEmpty()) batches << LaneLineMeshData{ ColorF{ 0.30, 0.33, 0.33 }.removeSRGBCurve(), std::move(roadsideMd) };
	if (!cabinetMd.vertices.isEmpty()) { batches << LaneLineMeshData{ ColorF{ 0.86, 0.86, 0.82 }.removeSRGBCurve(), std::move(cabinetMd) }; }
	if (!emergencyMd.vertices.isEmpty()) { batches << LaneLineMeshData{ ColorF{ 0.84, 0.24, 0.12 }.removeSRGBCurve(), std::move(emergencyMd) }; }
	if (!reflectorMd.vertices.isEmpty()) { batches << LaneLineMeshData{ ColorF{ 1.0, 0.55, 0.10 }.removeSRGBCurve(), std::move(reflectorMd) }; }
	if (!whiteReflectorMd.vertices.isEmpty()) { batches << LaneLineMeshData{ ColorF{ 0.96, 0.96, 0.94 }.removeSRGBCurve(), std::move(whiteReflectorMd) }; }
	if (!barrierMd.vertices.isEmpty()) { batches << LaneLineMeshData{ ColorF{ 0.62, 0.66, 0.66 }.removeSRGBCurve(), std::move(barrierMd) }; }
	if (!barrierGlassMd.vertices.isEmpty()) { batches << LaneLineMeshData{ ColorF{ 0.72, 0.84, 0.86 }.removeSRGBCurve(), std::move(barrierGlassMd) }; }
	if (!lampMd.vertices.isEmpty()) { batches << LaneLineMeshData{ ColorF{ 0.95, 0.92, 0.78 }.removeSRGBCurve(), std::move(lampMd),false,std::move(lights) }; }
	if (!guideGreenMd.vertices.isEmpty()) { batches << LaneLineMeshData{ ColorF{ 0.0, 0.43, 0.29 }.removeSRGBCurve(), std::move(guideGreenMd) }; }
	return batches;
}

/// @brief 既存の空間索引から上道の断面を拾う。同期描画と詳細描画の両方で同じ法枠を作る。
MountainRoadGeometry::GuardRail RoadRenderer::roadsidePlan(const RoadNetwork& network, const World& world, const RoadEdge& edge) const
{
	auto plan = MountainRoadGeometry::planGuardRail(network, world, edge);
	if (edge.useElevation || edge.tunnel || !edge.hasRoadLanes() || !edge.designGrade) { return plan; }
	const auto cells = m_edgeCells.find(edge.id);
	const auto own = m_boundsCache.find(edge.id);
	if (cells == m_edgeCells.end() || own == m_boundsCache.end()) { return plan; }
	const Vec3 centre{ own->second.center };
	const double radius = Sqrt(own->second.radiusSq) + 20.;
	HashSet<int> seen;
	for (const auto key : cells->second)
	{
		const auto nearby = m_spatialEdges.find(key);
		if (nearby == m_spatialEdges.end()) { continue; }
		for (const int id : nearby->second)
		{
			const auto* upper = network.getEdge(id);
			if (!upper || !upper->useElevation || upper->tunnel || !upper->isRoadbedBuilt() || !upper->hasRoadLanes()) { continue; }
			const auto other = m_boundsCache.find(id);
			if (other == m_boundsCache.end() || !seen.insert(id).second) { continue; }
			const double reach = radius + Sqrt(other->second.radiusSq);
			if ((Vec3{other->second.center} - centre).xz().lengthSq() > Square(reach)) { continue; }
			const auto curve = network.getBezier(id);
			if (!curve || curve->totalLength < .01f) { continue; }
			const auto& layout = BridgeLayout::at(m_bridgeLayout, id);
			const int steps = Max(1, static_cast<int>(Ceil(curve->totalLength / 6.)));
			Vec3 previous = curve->p0;
			double previousWidth = 0;
			for (int i = 0; i <= steps; ++i)
			{
				const float t = static_cast<float>(i) / steps, arc = t * curve->totalLength;
				const auto [left, right] = upper->structuralSpanAt(t);
				const Vec3 point = curve->positionAt(arc) + tangentToRight(curve->tangentAt(arc)) * ((left + right) * .5);
				const double width = (right - left) * .5;
				if (i > 0) { plan.decks << MountainRoadGeometry::GuardRail::Deck{ previous, point, Max(width, previousWidth) }; }
				const auto& end = i == 0 ? layout.approachA : layout.approachB;
				if ((i == 0 || i == steps) && end)
				{
					plan.decks << MountainRoadGeometry::GuardRail::Deck{ point, (end->left + end->right) * .5,
						Max(width, end->left.distanceFrom(end->right) * .5) };
				}
				previous = point;
				previousWidth = width;
			}
		}
	}
	return plan;
}

Array<RoadRenderer::LaneLineBatch> RoadRenderer::buildStreetFurnitureBatches(const RoadNetwork& network,const RoadEdge& edge,const CubicBezier& curve,const World& world,float marginA,float marginB) const
{
	RoadEdge resolved=edge;
	for(auto& part:resolved.parts) if(!part.defId.isEmpty())
	{
		const auto& def=m_partRegistry.get(part.defId);
		if(part.useDefinitionRepeatSpacing) { part.repeatSpacing=def.repeatSpacing; }
		if(part.useDefinitionRepeatJitter) { part.repeatJitter=def.repeatJitter; }
	}
	Vec2 lower{Math::Inf,Math::Inf},upper{-Math::Inf,-Math::Inf};
	for(const auto p:{curve.p0,curve.p1,curve.p2,curve.p3}) { lower.x=Min(lower.x,p.x);lower.y=Min(lower.y,p.z);upper.x=Max(upper.x,p.x);upper.y=Max(upper.y,p.z); }
	HeightSnapshot heights{world,RectF{lower,upper-lower}.stretched(equipmentPadding(edge))};
	Array<LaneLineBatch> batches;
	for(auto& data:buildFurnitureMeshData(resolved,curve,heights,roadsidePlan(network, world, edge),marginA,marginB,junctionWires(network,edge,curve,world),barrierEnds(network,edge,curve,world),
		CrosswalkSurface::drainExclusions(network, edge, curve))) { batches << LaneLineBatch{data.color,data.mesh,data.cable,std::move(data.lamps)}; }
	return batches;
}
