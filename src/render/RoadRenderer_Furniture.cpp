#include "RoadRenderer.hpp"
#include "RoadRenderDetail.hpp"
#include "MeshGeometry.hpp"
#include "MountainRoadGeometry.hpp"
#include "../road/RoadEnvironment.hpp"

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
	/// @brief At acute merges, an approach sidewalk must not continue inside its
	/// neighbour's carriageway beyond the nominal junction cutoff.
	/// @brief CPU cylinders keep round utility hardware in the existing material batches.
	void appendCylinder(MeshData& mesh, Vec3 center, double radius, double height, uint32 sides = 12)
	{
		auto cylinder = MeshData::Cylinder(Float3{center}, radius, height, sides);
		appendMeshData(mesh,cylinder);
	}

}

Array<RoadRenderer::LaneLineMeshData> RoadRenderer::buildFurnitureMeshData(
	const RoadEdge& edge, const CubicBezier& bezier,
	const HeightSnapshot& world,
	const MountainRoadGeometry::GuardRail& guardRail,
	float marginA, float marginB)
{
	StripRange range;
	if (!calcStripRange(bezier.totalLength, marginA, marginB, range)) return {};

	MeshData poleMd;
	MeshData cableMd;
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
		const float objectHalfDepth = (part.type == RoadPartType::UtilityPole) ? 0.12f : 0.35f;
		const float sStart = range.sStart + spacing * 0.5f;
		const float sEnd = range.sEnd - spacing * 0.25f;
		if (sEnd <= sStart) continue;

		Optional<Vec3> previousPole;
		float previousArc = sStart;
		Vec2 previousRight{ 0, 0 };
		const int sampleCount = Max(1, static_cast<int>((sEnd - sStart) / spacing));
		for (int i = 0; i <= sampleCount; ++i)
		{
			const float jitterOffset = (jitter > 0.0f)
				? (static_cast<float>(((edge.id * 73856093) ^ (static_cast<int>(partIndex) * 19349663) ^ (i * 83492791)) & 1023) / 1023.0f - 0.5f) * jitter
				: 0.0f;
			const float s = Clamp(sStart + static_cast<float>(i) * spacing + jitterOffset, range.sStart, range.sEnd);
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
				const Vec3 arm=Vec3{right.x,0,right.y}*(offset>0 ? -1. : 1.);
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
				if (previousPole)
				{
					// 高圧線 3 条（上段の腕金）、低圧線 2 条、通信線 3 条（低い位置で大きくたるむ）。
					struct Wire { float side; double level; double sagRatio; };
					constexpr std::array<Wire, 8> kWires{ Wire{ -0.75f, 3.95, .015 }, { 0.0f, 3.95, .015 }, { 0.75f, 3.95, .015 },
						{ -0.45f, 2.25, .02 }, { 0.45f, 2.25, .02 }, { 0.22f, -0.35, .03 }, { 0.34f, -0.55, .034 }, { -0.28f, -0.75, .03 } };
					for (const auto& wire : kWires)
					{
						const float cableSide = wire.side;
						const Vec3 from = *previousPole + Vec3{ previousRight.x * cableSide, wire.level, previousRight.y * cableSide };
						const Vec3 to = poleCenter + Vec3{ right.x * cableSide, wire.level, right.y * cableSide };
						const double sag = Min(wire.level < 0 ? 1.1 : 0.65, from.distanceFrom(to) * wire.sagRatio);
						constexpr int kCableSegments = 6;
						Vec3 previous = from;
						for (int segment = 1; segment <= kCableSegments; ++segment)
						{
							const double fraction = static_cast<double>(segment) / kCableSegments;
							const Vec3 current = from.lerp(to, fraction) + Vec3{ 0, -4.0 * sag * fraction * (1.0 - fraction), 0 };
							const Vec3 delta = current - previous;
							const double length = delta.length();
							if (length > 0.001)
							{
								const uint32 base = static_cast<uint32>(cableMd.vertices.size());
								const Float3 direction{ delta / length };
								for (const Vec3 endpoint : { previous, current })
								{
									for (const float side : { -1.0f, 1.0f })
									{
										cableMd.vertices << Vertex3D{ Float3{ endpoint }, direction, Float2{ side, 0.014f } };
									}
								}
								cableMd.indices << TriangleIndex32{ base, base + 1, base + 2 } << TriangleIndex32{ base + 2, base + 1, base + 3 };
							}
							previous = current;
						}
					}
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
			else if (part.defId == U"expressway_noise_barrier")
			{
				// 遮音壁: H 形鋼の支柱と、下部の吸音板・上部の透光板。
				const float height = GenerationSettings::get().expressway_noiseBarrierHeight;
				const float panel = spacing;
				appendOrientedBox(barrierMd, Vec3{ anchorX, groundY + height * .32, anchorZ }, Float3{ panel, height * .64f, 0.12f }, yaw);
				appendOrientedBox(barrierGlassMd, Vec3{ anchorX, groundY + height * .82, anchorZ }, Float3{ panel, height * .36f, 0.05f }, yaw);
				appendOrientedBox(markerMd, Vec3{ anchorX - tangent.x * panel * .5, groundY + height * .5, anchorZ - tangent.y * panel * .5 }, Float3{ 0.15f, height + 0.05f, 0.18f }, yaw);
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
	for(auto& data:buildFurnitureMeshData(resolved,curve,heights,MountainRoadGeometry::planGuardRail(network,world,edge),marginA,marginB)) { batches << LaneLineBatch{data.color,data.mesh,data.cable,std::move(data.lamps)}; }
	return batches;
}
