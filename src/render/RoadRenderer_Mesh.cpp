#include "RoadRenderer.hpp"
#include "RoadRenderDetail.hpp"
#include "CrosswalkStrip.hpp"
#include "../road/JunctionGuidance.hpp"
#include "../road/RoadEnvironment.hpp"
#include "BridgeStructure.hpp"
#include "../road/NodeMarkings.hpp"
#include "../world/ServiceArea.hpp"

using namespace RoadRenderDetail;

/// @file
/// @brief 道路部品・路面・交差点の CPU メッシュ構築。

namespace
{
	/// @brief 短い取付道路や鋭角の分岐で、片方の切り口が隣の道路の幅に収まってしまうか。
	bool crampedJunction(const RoadNetwork& network, const RoadNode& node)
	{
		if (node.attachments.size() < 3) { return false; }
		for (const auto& a : node.attachments)
		{
			const auto* edge = network.getEdge(a.edgeId);
			if (!edge || !edge->hasRoadLanes() || edge->useElevation || edge->tunnel) { continue; }
			const bool start = edge->nodeA == node.id;
			const float cutoff = start ? edge->cutoffA : edge->cutoffB;
			if (cutoff > 24) { continue; }
			Vec3 axis = (start ? edge->ctrlA : edge->ctrlB) - node.position;
			axis.y = 0;
			if (axis.lengthSq() < 1e-8) { continue; }
			axis.normalize();
			for (const auto& b : node.attachments)
			{
				if (a.edgeId == b.edgeId) { continue; }
				const auto* other = network.getEdge(b.edgeId);
				if (!other || !other->hasRoadLanes() || other->useElevation || other->tunnel) { continue; }
				Vec3 direction = (other->nodeA == node.id ? other->ctrlA : other->ctrlB) - node.position;
				direction.y = 0;
				if (direction.lengthSq() < 1e-8) { continue; }
				const double cosine = axis.dot(direction.normalized());
				if (cosine < -.35) { continue; }
				const double clearance = cutoff * Sqrt(Max(0., 1. - cosine * cosine))
					- RoadGeometry::structuralWidth(*edge) * .5 * cosine;
				if (clearance < RoadGeometry::structuralWidth(*other) * .5 + .25) { return true; }
			}
		}
		return false;
	}

	/// @brief 休憩施設の舗装が節点まで届いているときだけ、通常の隅切りとその上の防護柵を省く。
	bool coveredByServiceArea(const RoadNetwork& network,int nodeId,const World& world)
	{
		const auto* node=network.getNode(nodeId);
		if (!node || node->attachments.size()!=3 || !NodeMarkings::automaticApplies(network,*node)) { return false; }
		for (const auto& arm : node->attachments)
		{
			const auto* branch=network.getEdge(arm.edgeId);
			if (!branch || branch->lanes.size()!=1 || branch->lanes.front().lineLeft!=LineType::None
				|| branch->lanes.front().lineRight!=LineType::None) { continue; }
			const auto* joint=network.getNode(branch->nodeA==nodeId ? branch->nodeB : branch->nodeA);
			if (!joint || joint->attachments.size()!=2) { continue; }
			const int id=joint->attachments[0].edgeId==branch->id ? joint->attachments[1].edgeId : joint->attachments[0].edgeId;
			for (const auto& object : network.objects())
			{
				if (object.id<0 || object.parentEdgeId!=id || object.type!=RoadObjectType::ServiceArea) { continue; }
				const auto* road=network.getEdge(id);
				const auto curve=network.getBezier(id);
				if (!road || !curve) { continue; }
				const auto area=ServiceArea::layout(*road,*curve,object,world);
				if (area && area->at(branch->nodeA==nodeId ? -area->gate() : area->gate(),0).distanceFrom(node->position)<.5) { return true; }
			}
		}
		return false;
	}

	/// @brief 交差点の中心まで舗装する。延長した車道で相手側の歩道と縁石も切る。
	bool extendPavement(const RoadNetwork& network, const RoadEdge& edge, int nodeId, const World& world, MeshData& mask)
	{
		const auto* node = network.getNode(nodeId);
		if (!node) { return false; }
		if (NodeMarkings::automaticApplies(network, *node)) { return true; }
		if (!crampedJunction(network, *node)) { return false; }
		for (const auto& attachment : node->attachments)
		{
			const auto* other = network.getEdge(attachment.edgeId);
			if (!other || other->id == edge.id || !other->isRoadbedBuilt() || other->useElevation != edge.useElevation
				|| (other->edgeState != EdgeState::Open && other->edgeState != EdgeState::Existing)) { continue; }
			const auto curve = network.getBezier(other->id);
			if (!curve) { continue; }
			RoadEdge crossing = *other;
			// 交差点側の一部だけを対象にし、遠くで立体交差する区間を巻き込まない。
			const bool start = crossing.nodeA == nodeId;
			const auto* end = network.getNode(start ? crossing.nodeB : crossing.nodeA);
			float& nearCut = start ? crossing.cutoffA : crossing.cutoffB;
			float& farCut = start ? crossing.cutoffB : crossing.cutoffA;
			nearCut = 0;
			// 道路の途中の継ぎ目では車道はまだ続く。切り口の手前で縁石が復活しないようにする。
			if (end && end->type == NodeType::Joint) { farCut = 0; }
			farCut = Max(farCut, curve->totalLength - 32.f);
			appendMeshData(mask, RoadGeometry::roadbedSurface(crossing, *curve, world));
		}
		return true;
	}

	float roadPartSideSkirtDrop(RoadPartType type, float heightOffset)
	{
		switch (type)
		{
		case RoadPartType::Curb:
			return Max(0.035f, heightOffset + 0.010f);
		case RoadPartType::Roadbed:
			return Max(0.180f, heightOffset + 0.045f);
		case RoadPartType::RoadsideGutter:
		case RoadPartType::Gutter:
			return Max(0.120f, heightOffset + 0.035f);
		case RoadPartType::Sidewalk:
			return Max(0.030f, heightOffset + 0.008f);
		case RoadPartType::Shoulder:
		case RoadPartType::Median:
			return Max(0.025f, heightOffset + 0.006f);
		default:
			return 0.0f;
		}
	}

	MeshData buildRoadPartModelStrip(const CubicBezier& bezier, const World& world,
	                                 const RoadPartDef& def, const PartModelData& model,
	                                 float offsetA_L, float offsetA_R,
	                                 float offsetB_L, float offsetB_R,
	                                 float sStart, float sEnd, float lodFactor,
	                                 bool useElevation)
	{
		if (model.vertices.isEmpty() || model.indices.isEmpty()) return MeshData{};
		const float spanLen = sEnd - sStart;
		if (spanLen <= 0.1f) return MeshData{};
		const float totalLength = bezier.totalLength;
		const float unitLen = Max(0.1f, def.modelUnitLen);
		const float unitWidth = Max(0.001f, def.modelUnitWidth);
		const int segmentCount = Clamp(static_cast<int>(spanLen / unitLen * lodFactor) + 1,
			3, static_cast<int>(120 * lodFactor));

		MeshData md;
		md.vertices.reserve(model.vertices.size() * segmentCount);
		md.indices.reserve(model.indices.size() * segmentCount);

		for (int segment = 0; segment < segmentCount; ++segment)
		{
			const float segT0 = segment / static_cast<float>(segmentCount);
			const float segT1 = (segment + 1) / static_cast<float>(segmentCount);
			const float segS0 = Math::Lerp(sStart, sEnd, segT0);
			const float segS1 = Math::Lerp(sStart, sEnd, segT1);
			const uint32 indexBase = static_cast<uint32>(md.vertices.size());

			for (const Vertex3D& src : model.vertices)
			{
				const float localAcross = Clamp(src.pos.x / unitWidth, 0.0f, 1.0f);
				const float localAlong = Clamp(src.pos.z / unitLen, 0.0f, 1.0f);
				const float s = Math::Lerp(segS0, segS1, localAlong);
				const float roadT = (totalLength > 0.0f) ? Clamp(s / totalLength, 0.0f, 1.0f) : 0.0f;
				const float offsetL = Math::Lerp(offsetA_L, offsetB_L, roadT);
				const float offsetR = Math::Lerp(offsetA_R, offsetB_R, roadT);
				const float lateral = Math::Lerp(offsetL, offsetR, localAcross);
				const auto sl = makeSlice(bezier, world, s, kRoadSurfaceLift, useElevation);
				Vec3 tangent = bezier.tangentAt(s);
				if (tangent.lengthSq() <= 1e-8) tangent = Vec3{ 1.0, 0.0, 0.0 };
				tangent.normalize();

				Vertex3D dst = src;
				Vec3 pos = sl.center + sl.right * static_cast<double>(lateral) + Vec3{ 0.0, src.pos.y + def.heightOffset, 0.0 };
				if (!useElevation)
				{
					pos.y = sl.center.y + src.pos.y + def.heightOffset;
				}
				dst.pos = Float3{ static_cast<float>(pos.x), static_cast<float>(pos.y), static_cast<float>(pos.z) };
				dst.normal = Float3{
					static_cast<float>(sl.right.x) * src.normal.x + src.normal.y * 0.0f + static_cast<float>(tangent.x) * src.normal.z,
					src.normal.y,
					static_cast<float>(sl.right.z) * src.normal.x + src.normal.y * 0.0f + static_cast<float>(tangent.z) * src.normal.z
				};
				dst.tex = def.type == RoadPartType::Sidewalk || def.type == RoadPartType::Curb
					? Float2{lateral, s} : Float2{src.tex.x + static_cast<float>(segment), src.tex.y};
				md.vertices << dst;
			}

			for (const TriangleIndex32& tri : model.indices)
			{
				md.indices << TriangleIndex32{ tri.i0 + indexBase, tri.i1 + indexBase, tri.i2 + indexBase };
			}
		}

		return md;
	}

}

MeshData RoadRenderer::buildStripMesh(const CubicBezier& bezier, const World& world,
                                      float offsetL, float offsetR, float heightOffset,
                                      float sStart, float sEnd, float lodFactor,
                                      bool useElevation) const
{
	const float spanLen = sEnd - sStart;
	if (spanLen <= 0.1f) return MeshData{};

	const auto grid = RoadGeometry::pavementGrid(sStart, sEnd, lodFactor);
	const int N = grid.count;

	Array<Vertex3D> vertices;
	vertices.reserve((N + 1) * 2);

	for (int i = 0; i <= N; ++i)
	{
		const float s  = grid.arc(i);
		const auto  sl = makeSlice(bezier, world, s, kRoadSurfaceLift + static_cast<double>(heightOffset), useElevation);
		const Vec3  pL = sl.center + sl.right * static_cast<double>(offsetL);
		const Vec3  pR = sl.center + sl.right * static_cast<double>(offsetR);
		vertices << makeVertWorldUV(pL);
		vertices << makeVertWorldUV(pR);
	}

	Array<TriangleIndex32> indices;
	indices.reserve(N * 2);
	for (int i = 0; i < N; ++i)
	{
		appendQuad(indices,
		           static_cast<uint32>(i * 2),
		           static_cast<uint32>(i * 2 + 1),
		           static_cast<uint32>(i * 2 + 2),
		           static_cast<uint32>(i * 2 + 3));
	}

	return MeshData{ vertices, indices };
}

MeshData RoadRenderer::buildStripMeshTapered(const CubicBezier& bezier, const World& world,
                                              float offsetA_L, float offsetA_R,
                                              float offsetB_L, float offsetB_R,
                                              float heightOffset,
                                              float sStart, float sEnd, float lodFactor,
                                              float sideSkirtDrop,
                                              bool useElevation, int trafficLanes) const
{
	const float spanLen = sEnd - sStart;
	if (spanLen <= 0.1f) return MeshData{};

	const float totalLength = bezier.totalLength;

	const auto grid = RoadGeometry::pavementGrid(sStart, sEnd, lodFactor);
	const int N = grid.count;
	const bool addSideSkirts = (sideSkirtDrop > 0.001f);
	// 補修跡の抽選を区間ごとに変える。整数を足しても個々の車線の中心位置は変わらない。
	float laneBase=0;
	if (trafficLanes>0)
	{
		const Vec3 start=bezier.positionAt(sStart);
		laneBase=static_cast<float>((static_cast<uint32>(Abs(start.x)*13.) ^ static_cast<uint32>(Abs(start.z)*97.))%1024);
	}

	Array<Vertex3D> vertices;
	vertices.reserve((N + 1) * (addSideSkirts ? 6 : 2));

	for (int i = 0; i <= N; ++i)
	{
		const float s  = grid.arc(i);
		const float t  = (totalLength > 0.0f) ? Clamp(s / totalLength, 0.0f, 1.0f) : 0.0f;
		const float oL = Math::Lerp(offsetA_L, offsetB_L, t);
		const float oR = Math::Lerp(offsetA_R, offsetB_R, t);
		const auto  sl = makeSlice(bezier, world, s, kRoadSurfaceLift + static_cast<double>(heightOffset), useElevation);
		Vec3 pL = sl.center + sl.right * static_cast<double>(oL);
		Vec3 pR = sl.center + sl.right * static_cast<double>(oR);
		if (!useElevation)
		{
			pL.y = sl.center.y;
			pR.y = sl.center.y;
		}
		vertices << makeVertWorldUV(pL);
		vertices << makeVertWorldUV(pR);
		if (trafficLanes>0)
		{
			// 近景の車道表面だけ、横に車線単位・縦に弧長を渡す。交差点や路肩の通常UVと区別する。
			const float along=-100.f-(s-sStart);
			vertices[vertices.size()-2].tex=Float2{laneBase,along};
			vertices.back().tex=Float2{laneBase+static_cast<float>(trafficLanes),along};
		}
	}

	Array<TriangleIndex32> indices;
	indices.reserve(N * (addSideSkirts ? 6 : 2));
	for (int i = 0; i < N; ++i)
	{
		appendQuad(indices,
		           static_cast<uint32>(i * 2),
		           static_cast<uint32>(i * 2 + 1),
		           static_cast<uint32>(i * 2 + 2),
		           static_cast<uint32>(i * 2 + 3));
	}

	if (addSideSkirts)
	{
		const uint32 sideBase = static_cast<uint32>(vertices.size());
		for (int i = 0; i <= N; ++i)
		{
			const float s  = grid.arc(i);
			const float t  = (totalLength > 0.0f) ? Clamp(s / totalLength, 0.0f, 1.0f) : 0.0f;
			const float oL = Math::Lerp(offsetA_L, offsetB_L, t);
			const float oR = Math::Lerp(offsetA_R, offsetB_R, t);
			const auto  sl = makeSlice(bezier, world, s, kRoadSurfaceLift + static_cast<double>(heightOffset), useElevation);
			Vec3 pL = sl.center + sl.right * static_cast<double>(oL);
			Vec3 pR = sl.center + sl.right * static_cast<double>(oR);
			if (!useElevation)
			{
				pL.y = sl.center.y;
				pR.y = sl.center.y;
			}
			const Vec3  bL{ pL.x, pL.y - static_cast<double>(sideSkirtDrop), pL.z };
			const Vec3  bR{ pR.x, pR.y - static_cast<double>(sideSkirtDrop), pR.z };
			const Float3 leftNormal{ static_cast<float>(-sl.right.x), 0.0f, static_cast<float>(-sl.right.z) };
			const Float3 rightNormal{ static_cast<float>(sl.right.x), 0.0f, static_cast<float>(sl.right.z) };
			vertices << makeVertWorldUVWithNormal(pL, leftNormal);
			vertices << makeVertWorldUVWithNormal(bL, leftNormal);
			vertices << makeVertWorldUVWithNormal(pR, rightNormal);
			vertices << makeVertWorldUVWithNormal(bR, rightNormal);
		}
		for (int i = 0; i < N; ++i)
		{
			const uint32 a = sideBase + static_cast<uint32>(i * 4);
			const uint32 b = sideBase + static_cast<uint32>((i + 1) * 4);
			indices << TriangleIndex32{ a, b + 1, a + 1 };
			indices << TriangleIndex32{ a, b, b + 1 };
			indices << TriangleIndex32{ a + 2, a + 3, b + 3 };
			indices << TriangleIndex32{ a + 2, b + 3, b + 2 };
		}
	}

	return MeshData{ vertices, indices };
}
Array<PartMeshEntry> RoadRenderer::buildPartMeshes(const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& bezier,
                                                    const World& world,
                                                    float marginA, float marginB)
{
	// 断面部品をテーパー付きの帯メッシュへ展開し、近景と遠景の両 LOD を同時に用意する。
	StripRange range;
	if (!calcStripRange(bezier.totalLength, marginA, marginB, range)) return {};

	Array<PartMeshEntry> entries;
	struct MaterialGroup
	{
		const Texture* tex;
		ColorF         color;
		MeshData       md;
	};
	Array<MaterialGroup> groups;


	MeshData overlappingPavement = adjacentPavement(network,edge,world);
	StripRange pavedRange = range;
	if (extendPavement(network, edge, edge.nodeA, world, overlappingPavement)) { pavedRange.sStart = 0.0f; }
	if (extendPavement(network, edge, edge.nodeB, world, overlappingPavement)) { pavedRange.sEnd = bezier.totalLength; }

	const auto profile = CrosswalkSurface::build(network, edge, bezier);
	const auto crossing = CrosswalkSurface::sample(profile, edge, bezier, world,
		RoadGeometry::pavementGrid(range.sStart, range.sEnd));
	const auto farCrossing = CrosswalkSurface::sample(profile, edge, bezier, world,
		RoadGeometry::pavementGrid(range.sStart, range.sEnd, .25f));

	for (const auto& part : edge.parts)
	{
		if (part.build != BuildState::Built || part.placement != RoadPartPlacement::Strip) continue;
		StripRange partRange = part.asphalt() && profile.crossings.isEmpty() ? pavedRange : range;
		// 端で幅 0 へ絞った防護柵・のり面・壁（ランプの本線側・分合流の鼻）は、細く潰れた区間を描かない。
		// 潰れた部材は支柱やのり面が斜めの黒い三角・灰色の壁に見える。幅が通常の 6 割に戻った所から描く。
		if ((part.type == RoadPartType::Guardrail || part.type == RoadPartType::Slope || part.type == RoadPartType::Wall) && bezier.totalLength > 0.0f)
		{
			const float widthA = part.widthA(), widthB = part.widthB(), nominal = Max(widthA, widthB);
			if (nominal > 0.01f && Abs(widthA - widthB) > nominal * 0.2f)
			{
				const float threshold = nominal * 0.6f;
				// 幅は A→B で線形。threshold に達する位置 t。
				const float t = Clamp((threshold - widthA) / (widthB - widthA), 0.0f, 1.0f);
				if (widthA < widthB) { partRange.sStart = Max(partRange.sStart, t * bezier.totalLength); }
				else { partRange.sEnd = Min(partRange.sEnd, t * bezier.totalLength); }
				if (partRange.sEnd - partRange.sStart < 1.0f) { continue; }
			}
		}

		auto [color, heightOff, tex] = getPartVisual(part);
		if (part.asphalt())
		{
			if (edge.roadType == RoadType::Arterial) color = ColorF{ 0.29, 0.30, 0.32 };
			else if (edge.roadType == RoadType::LocalRoad) color = ColorF{ 0.29, 0.30, 0.32 };
		}

		const RoadPartDef& def = m_partRegistry.get(part.defId);
		const RoadPartModel& model = m_partRegistry.getModel(part.defId);
		MeshData mdDetail;
		MeshData mdLod;
		if (part.type != RoadPartType::Roadbed && !model.center.isEmpty())
		{
			const auto makeStrip = [&](const CrosswalkSurface::Surface& surface, const PartModelData& geometry, float detail)
			{
				if (auto strip = crossingStrip(surface, part, def, geometry)) { return std::move(*strip); }
				return buildRoadPartModelStrip(bezier, world, def, geometry,
					part.offsetA_L, part.offsetA_R, part.offsetB_L, part.offsetB_R,
					partRange.sStart, partRange.sEnd, detail, edge.usesDesignHeight());
			};
			mdDetail = makeStrip(crossing, model.center, 1.f);
			const auto& lod = (!model.lods.isEmpty() && !model.lods[0].center.isEmpty()) ? model.lods[0].center : model.center;
			mdLod = makeStrip(farCrossing, lod, .25f);
		}
		else
		{
			int trafficLanes=0;
			if (part.asphalt() && part.type==RoadPartType::Roadbed)
			{
				const float left=(part.offsetA_L+part.offsetB_L)*.5f;
				const float right=(part.offsetA_R+part.offsetB_R)*.5f;
				for (const auto& lane : edge.lanes)
				{
					const float center=lane.centerAt(.5f);
					if (center>left && center<right) { ++trafficLanes; }
				}
			}
			mdDetail = buildStripMeshTapered(bezier, world,
				part.offsetA_L, part.offsetA_R,
				part.offsetB_L, part.offsetB_R,
				heightOff,
				partRange.sStart, partRange.sEnd, 1.0f, roadPartSideSkirtDrop(part.type, heightOff), edge.usesDesignHeight(), trafficLanes);
			mdLod = buildStripMeshTapered(bezier, world,
				part.offsetA_L, part.offsetA_R,
				part.offsetB_L, part.offsetB_R,
				heightOff,
				partRange.sStart, partRange.sEnd, 0.25f, roadPartSideSkirtDrop(part.type, heightOff), edge.usesDesignHeight());
		}
		// 鋭角の交差点に延ばす舗装だけを別に分割し、横断部の路盤は白帯・歩行者と同じ分割を保つ。
		if (part.asphalt() && !profile.crossings.isEmpty())
		{
			const auto extend = [&](float start, float end)
			{
				if (end - start <= .1f) { return; }
				const auto patch = [&](float detail)
				{
					return buildStripMeshTapered(bezier, world, part.offsetA_L, part.offsetA_R, part.offsetB_L, part.offsetB_R,
						heightOff, start, end, detail, roadPartSideSkirtDrop(part.type, heightOff), edge.usesDesignHeight());
				};
				appendMeshData(mdDetail, patch(1.f));
				appendMeshData(mdLod, patch(.25f));
			};
			extend(pavedRange.sStart, range.sStart);
			extend(range.sEnd, pavedRange.sEnd);
		}
		if (part.type != RoadPartType::Roadbed && !overlappingPavement.indices.isEmpty())
		{
			mdDetail = RoadGeometry::excludeSurface(mdDetail,overlappingPavement);
			mdLod = RoadGeometry::excludeSurface(mdLod,overlappingPavement);
		}
		if (mdDetail.vertices.isEmpty()) continue;

		PartMeshEntry entry;
		orientRoadFaces(mdDetail);
		orientRoadFaces(mdLod);
		entry.meshPair.detail = Mesh{ mdDetail };
		if (m_asyncDetails) { entry.source = std::make_shared<const MeshData>(mdDetail); }
		entry.meshPair.lod    = mdLod.vertices.isEmpty() ? Mesh{ mdDetail } : Mesh{ mdLod };
		entry.color   = color;
		entry.texture = tex;
		entry.materialType = part.type;
		entry.asphalt = part.asphalt();
		entries << std::move(entry);
		// 既存グループを検索（部品数は通常 ≤10 なので線形探索で十分）
		MaterialGroup* group = nullptr;
		for (auto& g : groups)
		{
			if (g.tex == tex && g.color == color)
			{
				group = &g;
				break;
			}
		}
		if (!group)
		{
			groups << MaterialGroup{ tex, color, MeshData{} };
			group = &groups.back();
		}

		const uint32 indexBase = static_cast<uint32>(group->md.vertices.size());
		group->md.vertices.append(mdLod.vertices);
		for (const auto& tri : mdLod.indices)
		{
			group->md.indices << TriangleIndex32{ tri.i0 + indexBase, tri.i1 + indexBase, tri.i2 + indexBase };
		}

	}

	auto& batches=m_partLodBatchCache[edge.id];
	batches.clear();
	batches.reserve(groups.size());
	for (auto& g : groups)
	{
		if (g.md.vertices.isEmpty()) continue;
		orientRoadFaces(g.md);
		batches << PartLodBatch{ Mesh{ g.md }, g.color, g.tex };
	}
	return entries;
}

Array<PartMeshEntry> RoadRenderer::buildNodeCapParts(const RoadNetwork& network, int nodeId,
                                                     const World& world, [[maybe_unused]] int div,
                                                     bool onlyOpenEdges)
{
	// 場内の舗装と節点まで延ばしたランプで覆われている。交差点の隅切りを重ねると柵が白線を横切る。
	if (coveredByServiceArea(network,nodeId,world)) { return {}; }
	const auto layout = JunctionGeometry::build(network, nodeId, onlyOpenEdges, &world);
	Array<PartMeshEntry> entries;
	if (layout.asphalt.vertices.isEmpty()) { return entries; }
	auto addEntry = [&](MeshData mesh, ColorF color, const Texture* texture, RoadPartType type, bool isAsphalt)
	{
		if (mesh.vertices.isEmpty() || mesh.indices.isEmpty()) { return; }
		orientRoadFaces(mesh);
		PartMeshEntry entry;
		entry.meshPair.detail = Mesh{ mesh };
		if (m_asyncDetails) { entry.source = std::make_shared<const MeshData>(mesh); }
		// Keep the same boundary at both distances so the terrain cut never opens a gap.
		entry.meshPair.lod = entry.meshPair.detail;
		entry.color = color;
		entry.texture = texture;
		entry.materialType = type;
		entry.asphalt = isAsphalt;
		entries << std::move(entry);
	};
	MeshData asphalt = layout.asphalt;
	for (auto& vertex : asphalt.vertices)
	{
		if (!layout.elevated) { vertex.pos.y = static_cast<float>(world.sampleHeight(vertex.pos.x, vertex.pos.z) + kRoadSurfaceLift); }
	}
	const StringView roadbedId = junctionRoadbed(network, nodeId);
	const auto& roadbedDefinition = m_partRegistry.get(roadbedId);
	ColorF asphaltColor = junctionAsphaltColor(network, nodeId, roadbedDefinition.color);
	// 畦道だけの節点は、畦道の路盤と同じ土の色で描く。
	if (roadbedId != U"roadbed_asphalt") { asphaltColor = roadbedDefinition.color.removeSRGBCurve(); }
	addEntry(std::move(asphalt), asphaltColor, roadbedDefinition.texture ? &*roadbedDefinition.texture : nullptr,
		RoadPartType::Roadbed,roadbedId==U"roadbed_asphalt");
	// Acute arms may overlap beyond their nominal cut mouths. Clip roadside
	// bands against the entire connected pavement, not only the cap polygon.
	MeshData connectedPavement = layout.asphalt;
	const RoadNode* capNode = network.getNode(nodeId);
	// 地上と橋が交わる隅切りでは歩道が地面を離れる。切土と反対の谷側にも床版の厚みを持たせる。
	if (layout.elevated && layout.groundConnected && capNode && capNode->attachments.any([&](const auto& link)
	{
		const auto* road = network.getEdge(link.edgeId);
		return road && RoadEnvironment::bridgeApproach(network, *road);
	}))
	{
		MeshData fascia;
		for (const auto& corner : layout.corners)
		{
			Optional<Vec3> previous;
			for (const auto& section : corner.sections)
			{
				double width = 0.;
				for (const auto& band : corner.bands) { width = Max(width, JunctionGeometry::bandSpan(section,band).second); }
				const Vec3 point = section.position + section.outward * width;
				if (previous && previous->xz().distanceFromSq(point.xz()) > 1e-6)
				{
					const Vec3 thickness{0,.25,0};
					BridgeStructure::quad(fascia, *previous, point, point-thickness, *previous-thickness);
				}
				previous = point;
			}
		}
		addEntry(std::move(fascia), ColorF{.78}, &m_constructionConcrete, RoadPartType::Roadbed, false);
	}
	const bool pavedThrough = capNode && (NodeMarkings::automaticApplies(network, *capNode) || crampedJunction(network, *capNode));
	for (const auto& attachment : network.getNode(nodeId)->attachments)
	{
		const auto* edge = network.getEdge(attachment.edgeId);
		if (!edge || !edge->isRoadbedBuilt() || (edge->edgeState != EdgeState::Open && edge->edgeState != EdgeState::Existing)) { continue; }
		if (const auto bezier = network.getBezier(edge->id))
		{
			// 高速道路の分合流部は舗装を節点の中まで延ばしている（buildPartMeshes）。路側の帯（防護柵など）は切り口どうしを
			// 結ぶ角に沿うので、長い節点（料金所側の鼻は 90m 以上）では曲がった車道を横切り、区画線の上に載る。延ばした車道で抜く。
			RoadEdge extended = *edge;
			if (pavedThrough) { if (extended.nodeA == nodeId) { extended.cutoffA = 0; } if (extended.nodeB == nodeId) { extended.cutoffB = 0; } }
			appendMeshData(connectedPavement,RoadGeometry::roadbedSurface(extended,*bezier,world));
			// 道路の継ぎ目の歩道も、すぐ先の交差点へ斜めに入ってくる車道で切る。
			if (capNode && capNode->type == NodeType::Joint && edge->length < 32)
			{
				const int end = edge->nodeA == nodeId ? edge->nodeB : edge->nodeA;
				extendPavement(network, *edge, end, world, connectedPavement);
			}
		}
	}
	const auto crossings = capNode ? JunctionCrossings::build(network, *capNode) : JunctionCrossings::Plan{};
	for (size_t i = 0; i < layout.corners.size(); ++i)
	{
		const auto& corner = layout.corners[i];
		const auto* landing = i < crossings.corners.size() ? &crossings.corners[i] : nullptr;
		for (const auto& band : corner.bands)
		{
			const auto [color, heightOffset, texture] = getPartVisual(band.part);
			const auto& definition = m_partRegistry.get(band.part.defId);
			const auto& model = m_partRegistry.getModel(band.part.defId).center;
			MeshData mesh;
			double distance=0.;
			const bool tiles=band.part.type==RoadPartType::Sidewalk || band.part.type==RoadPartType::Curb;
			for (size_t segment = 1; segment < corner.sections.size(); ++segment)
			{
				const auto& start = corner.sections[segment-1];
				const auto& end = corner.sections[segment];
				const auto scale = [&](double along)
				{
					if (!landing || landing->heights.size() != corner.sections.size() || !CrosswalkSurface::raised(band.part)) { return 1.; }
					return Math::Lerp(landing->heights[segment-1], landing->heights[segment], along) / CrosswalkSurface::kWalkHeight;
				};
				// 直線部と同じく UV はメートル単位。カーブの中央を基準に目地の間隔を保つ。
				const Vec3 origin=JunctionGeometry::bandPosition(start,band,0.);
				const Vec3 finish=JunctionGeometry::bandPosition(end,band,0.);
				const double startWidth=origin.distanceFrom(JunctionGeometry::bandPosition(start,band,1.));
				const double endWidth=finish.distanceFrom(JunctionGeometry::bandPosition(end,band,1.));
				const double before=distance;
				distance+=JunctionGeometry::bandPosition(start,band,.5).distanceFrom(JunctionGeometry::bandPosition(end,band,.5));
				const auto uv=[&](double across,double along)
				{
					return Float2{static_cast<float>(across*Math::Lerp(startWidth,endWidth,along)),
						static_cast<float>(Math::Lerp(before,distance,along))};
				};
				const uint32 base = static_cast<uint32>(mesh.vertices.size());
				if (!model.isEmpty())
				{
					for (const auto& source : model.vertices)
					{
						const double across = Clamp(source.pos.x / Max(0.001f, definition.modelUnitWidth), 0.0f, 1.0f);
						const double along = Clamp(source.pos.z / Max(0.1f, definition.modelUnitLen), 0.0f, 1.0f);
						Vec3 position = JunctionGeometry::bandPosition(start, band, across).lerp(JunctionGeometry::bandPosition(end, band, across), along);
						if (!layout.elevated) { position.y = world.sampleHeight(static_cast<float>(position.x), static_cast<float>(position.z)) + kRoadSurfaceLift; }
						position.y += (source.pos.y + heightOffset) * scale(along);
						Vertex3D vertex = makeVertWorldUV(position);
						if (tiles) { vertex.tex=uv(across,along); }
						const Vec3 outward = start.outward.lerp(end.outward, along).normalized();
						const Vec3 alongVector{ -outward.z, 0.0, outward.x };
						vertex.normal = Float3{ outward * source.normal.x + Vec3{ 0.0, source.normal.y, 0.0 } + alongVector * source.normal.z };
						mesh.vertices << vertex;
					}
					for (const auto& triangle : model.indices)
					{
						mesh.indices << TriangleIndex32{ base+triangle.i0, base+triangle.i1, base+triangle.i2 };
					}
				}
				else
				{
					for (const auto& section : { start, end })
					{
						for (const double across : { 0.0, 1.0 })
						{
							Vec3 position = JunctionGeometry::bandPosition(section, band, across);
							if (!layout.elevated) { position.y = world.sampleHeight(static_cast<float>(position.x), static_cast<float>(position.z)) + kRoadSurfaceLift; }
							position.y += heightOffset * scale(section.fraction == start.fraction ? 0. : 1.);
							mesh.vertices << makeVertWorldUV(position);
							if (tiles) { mesh.vertices.back().tex=uv(across,section.fraction==start.fraction ? 0. : 1.); }
						}
					}
					appendQuad(mesh.indices, base, base+1, base+2, base+3);
				}
			}
			mesh = RoadGeometry::excludeSurface(mesh,connectedPavement);
			addEntry(std::move(mesh), color, texture, band.part.type, band.part.asphalt());
		}
	}
	return entries;
}

void JunctionGuidance::appendExtensions(MeshData& surface, const RoadNetwork& network, const RoadNode& node, const World& world)
{
	if (!crampedJunction(network, node)) { return; }
	for (const auto& arm : node.attachments)
	{
		const auto* edge = network.getEdge(arm.edgeId);
		const auto curve = network.getBezier(arm.edgeId);
		if (!edge || !curve) { continue; }
		// 延長した切り口から中心までに限定し、離れた立体交差の舗装に線を写さない。
		RoadEdge extension = *edge;
		const bool start = edge->nodeA == node.id;
		const float cut = start ? edge->cutoffA : edge->cutoffB;
		extension.cutoffA = start ? 0.f : curve->totalLength - cut;
		extension.cutoffB = start ? curve->totalLength - cut : 0.f;
		appendMeshData(surface, RoadGeometry::roadbedSurface(extension, *curve, world));
	}
}
