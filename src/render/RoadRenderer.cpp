#include "RoadRenderer.hpp"
#include "RoadRenderDetail.hpp"
#include "CrosswalkStrip.hpp"
#include "RoadNodeBounds.hpp"
#include "ShaderAsset.hpp"
#include "../scene/WorldSelection.hpp"
#include "../asset/ModelLodPath.hpp"
#include "BridgeStructure.hpp"
#include "../debug/DebugLog.hpp"
#include "../road/JunctionGeometry.hpp"
#include "../road/RoadEnvironment.hpp"
#include "MeshGeometry.hpp"

using namespace RoadRenderDetail;

/// @file
/// @brief 道路描画とキャッシュの利用。

namespace
{
	/// @brief RoadPartType のフォールバック色と高さオフセットを返す
	void getPartDefaults(RoadPartType type, ColorF& color, float& heightOff)
	{
		switch (type)
		{
		case RoadPartType::Roadbed:   color = ColorF{ 0.56, 0.56, 0.53 }; break;
		case RoadPartType::Sidewalk:  color = ColorF{ 0.78, 0.77, 0.72 }; heightOff = 0.035f; break;
		case RoadPartType::Curb:      color = ColorF{ 0.84, 0.83, 0.78 }; heightOff = 0.040f; break;
		case RoadPartType::Median:    color = ColorF{ 0.70, 0.69, 0.65 }; break;
		case RoadPartType::Shoulder:  color = ColorF{ 0.60, 0.60, 0.56 }; break;
		case RoadPartType::Slope:     color = ColorF{ 0.45, 0.58, 0.35 }; break;
		case RoadPartType::Guardrail: color = ColorF{ 0.82, 0.82, 0.82 }; break;
		case RoadPartType::Wall:      color = ColorF{ 0.78, 0.78, 0.76 }; break;
		default: break;
		}
	}

}

/// @brief 通常は O(1)。編集時だけ橋脚と部材を再索引し、同じ橋の別エッジでも内容の変わったキャッシュを外す。
void RoadRenderer::synchronizeBridgeLayout(const RoadNetwork& network, const World& world)
{
	// 下道だけの追加・撤去・地形編集でも、交差する高架の使える桁高が変わる。
	if (m_dirtySpatialEdges.empty() && m_bridgeNextEdge == network.nextEdgeId()
		&& m_bridgeObjectCount == network.objects().size()) { return; }
	const Stopwatch timer{ StartImmediately::Yes };
	auto next = BridgeLayout::buildIndex(network, &world);
	const auto invalidate = [&](int id, bool boundsChanged)
	{
		m_pierMeshCache.erase(id);
		m_constructionCache.erase(id);
		// 通常の橋脚だけなら先読み済みのベジェ曲線の外接球を再計算しない。
		if (boundsChanged)
		{
			m_boundsCache.erase(id);
			m_dirtySpatialEdges.insert(id);
		}
		++m_geometryRevision;
	};
	for (const auto& [id, layout] : next)
	{
		const auto& old = BridgeLayout::at(m_bridgeLayout, id);
		if (layout != old) { invalidate(id, !layout.members.isEmpty() || !old.members.isEmpty()); }
	}
	for (const auto& entry : m_bridgeLayout)
	{
		if (!next.contains(entry.first)) { invalidate(entry.first, !entry.second.members.isEmpty()); }
	}
	m_bridgeLayout = std::move(next);
	m_bridgeNextEdge = network.nextEdgeId();
	m_bridgeObjectCount = network.objects().size();
	constexpr double kLogMs = 3.0;
	if (timer.msF() > kLogMs) { DBG_LOG(U"[BridgeLayout] edges={} objects={} ms={:.2f}"_fmt(m_bridgeLayout.size(), m_bridgeObjectCount, timer.msF())); }
}

bool RoadRenderer::loadAssets()
{
	m_asphaltPS = ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl", U"Asphalt_PS");
	m_pavementPS = ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl", U"Pavement_PS");
	m_paintPS = ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl", U"RoadPaint_PS");
	m_asphaltNormal = Texture{U"assets/third_party/polyhaven/asphalt_floor/asphalt_floor_nor_gl_1k.jpg", TextureDesc::Mipped};
	DBG_LOG(U"[StreetMaterials] asphalt={} pavement={} paint={}"_fmt(static_cast<bool>(m_asphaltPS), static_cast<bool>(m_pavementPS), static_cast<bool>(m_paintPS)));
	m_constructionEarthPS=ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"Earth_PS");
	m_constructionAggregatePS=ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"Aggregate_PS");
	m_constructionSoilNormal=Texture{U"assets/third_party/polyhaven/brown_mud/brown_mud_nor_dx_1k.jpg",TextureDesc::Mipped};
	m_constructionGravelNormal=Texture{U"assets/third_party/polyhaven/gravel_ground_01/gravel_ground_01_nor_dx_1k.jpg",TextureDesc::Mipped};
	if(!m_constructionEarthPS || !m_constructionAggregatePS || !m_constructionSoilNormal || !m_constructionGravelNormal) return false;
	m_constructionSoil = Texture{U"assets/third_party/polyhaven/brown_mud/brown_mud_diff_1k.jpg",TextureDesc::MippedSRGB};
	m_constructionGravel = Texture{U"assets/third_party/polyhaven/gravel_ground_01/gravel_ground_01_diff_1k.jpg",TextureDesc::MippedSRGB};
	m_constructionConcrete = Texture{U"assets/third_party/polyhaven/concrete_wall_001/concrete_wall_001_diff_1k.jpg",TextureDesc::MippedSRGB};
	const std::array<String,4> models{U"excavator",U"road_roller",U"asphalt_paver",U"mobile_crane"};
	for(size_t i=0;i<models.size();++i)
	{
		m_constructionModels[i]=Model{U"assets/construction/{}.obj"_fmt(models[i])};
		if(m_constructionModels[i].isEmpty()) return false;
		Model::RegisterDiffuseTextures(m_constructionModels[i],TextureDesc::MippedSRGB);
		m_constructionLodModels[i] = Model{modelLodPath(U"assets/construction/{}.obj"_fmt(models[i]), 2)};
		Model::RegisterDiffuseTextures(m_constructionLodModels[i],TextureDesc::MippedSRGB);
	}
	m_arrowMarkingRegistry.load(U"assets/road_markings");
	m_cableVS = ShaderAsset::vertex(U"shaders/hlsl/city_cable.hlsl", U"Cable_VS");
	m_cablePS = ShaderAsset::pixel(U"shaders/hlsl/city_cable.hlsl", U"Cable_PS");
	if (!m_cableVS || !m_cablePS) { return false; }
	m_signalRegistry.load(U"assets/signals");
	return m_partRegistry.load(U"assets/road_parts");
}

// ─────────────────────────────────────────────────────────────────────────────
// エッジ描画
// ─────────────────────────────────────────────────────────────────────────────

void RoadRenderer::drawEdge(const RoadEdge& edge, const RoadNetwork& network,
                             float marginA, float marginB, const World& world, bool isClose, bool prepareDetail, bool clustered)
{
	// エッジ単位で路面部品・車線線・標識・橋脚までの描画責務をまとめる。
	if (edge.edgeState == EdgeState::Planned) return;
	if (edge.edgeState == EdgeState::UnderConstruction)
	{
		drawConstruction(edge, network, world, isClose);
		return;
	}

	// マージンが変わった場合はキャッシュを破棄して再構築する
	if (auto it = m_marginCache.find(edge.id); it != m_marginCache.end())
	{
		if (it->second.atNodeA != marginA || it->second.atNodeB != marginB)
		{
			eraseEdgeCaches(edge.id);
			eraseNodeCaches(edge.nodeA);
			eraseNodeCaches(edge.nodeB);
		}
	}

	// ---- 部品ごとのメッシュを構築・キャッシュ ----
	Stopwatch buildTimer{StartImmediately::Yes};
	auto meshIt = m_partMeshCache.find(edge.id);
	if (meshIt == m_partMeshCache.end())
	{
		if (!canBuildCache()) { if (!clustered) { drawFallbackEdge(edge, network, world); } return; }
		const auto bez = network.getBezier(edge.id);
		if (!bez) return;
		auto entries = buildPartMeshes(network, edge, *bez, world, marginA, marginB);
		++m_cacheBuildStats.edges;
		m_cacheBuildStats.partsMs += buildTimer.msF();
		m_fallbackEdges.erase(edge.id);
		m_pendingFallbackEdges.erase(edge.id);
		m_drawnFallbackEdges.erase(edge.id);
		++m_geometryRevision;
		meshIt = m_partMeshCache.emplace(edge.id, std::move(entries)).first;
		m_marginCache[edge.id] = { marginA, marginB };
		// Combined LOD batches use the same strip data as the detailed geometry.
	}

	// ---- 部品ごとに描画 ----
	if (clustered) {}
	else if (isClose)
	{
		for (const auto& entry : meshIt->second)
		{
			drawSurface(entry, entry.meshPair.detail);
		}
	}
	else
	{
		// 遠距離: 同マテリアルを結合した LOD バッチで draw call を削減
		const auto lodIt = m_partLodBatchCache.find(edge.id);
		if (lodIt != m_partLodBatchCache.end())
		{
			for (const auto& batch : lodIt->second)
			{
				if (batch.texture)
					batch.mesh.draw(*batch.texture, batch.color);
				else
					batch.mesh.draw(batch.color);
			}
		}
	}

	// ---- 道路標示（遠方では描画しない） ----
	if (isClose || prepareDetail)
	{
		if (!m_markingCacheByEdge.contains(edge.id) && canBuildCache())
		{
			const auto bez = network.getBezier(edge.id);
			if (!bez) return;
			const Stopwatch cacheTimer{StartImmediately::Yes};
			m_markingCacheByEdge[edge.id] = buildEdgeRoadMarkingBatches(network, edge, *bez, world, marginA, marginB);
			m_cacheBuildStats.markingsMs += cacheTimer.msF();
			++m_cacheBuildStats.markings;
		}

		if (const auto markings = m_markingCacheByEdge.find(edge.id); isClose && !clustered && markings != m_markingCacheByEdge.end())
		{
			for (const auto& batch : markings->second) { drawMarking(batch.mesh, batch.color); }
		}
	}

	if(m_asyncDetails && (isClose || prepareDetail)) { startDetailJob(edge,network,world,marginA,marginB); }
	// ---- 道路沿い設備（近距離のみ） ----
	if (isClose || prepareDetail)
	{
		if (!m_asyncDetails && !m_streetFurnitureCache.contains(edge.id) && canBuildCache())
		{
			const auto bez = network.getBezier(edge.id);
			if (!bez) return;
			const Stopwatch cacheTimer{StartImmediately::Yes};
			m_streetFurnitureCache[edge.id] = buildStreetFurnitureBatches(network, edge, *bez, world, marginA, marginB);
			if(cacheTimer.msF()>20) { DBG_LOG(U"[RoadCacheCost] edge={} length={} stage=furniture ms={:.2f}"_fmt(edge.id,edge.length,cacheTimer.msF())); }
			m_cacheBuildStats.furnitureMs += cacheTimer.msF();
			++m_cacheBuildStats.furniture;
			++m_geometryRevision;
		}
		if (const auto furniture = m_streetFurnitureCache.find(edge.id); isClose && furniture != m_streetFurnitureCache.end())
		{
			for (const auto& b : furniture->second)
			{
				if (clustered && !b.cable) { continue; }
				if (b.cable)
				{
					Graphics3D::SetVSConstantBuffer(4, m_cableView);
					const ScopedCustomShader3D shader{ m_cableVS, m_cablePS };
					const ScopedRenderStates3D state{ BlendState::Default2D, RasterizerState::SolidCullNone, DepthStencilState::DepthTest };
					b.mesh.draw(ColorF{ 1 });
				}
				else { b.mesh.draw(b.color); }
			}
		}
	}
	// 規制標識・案内板も接近前に準備し、初回描画で予算外の作業を集中させない。
	if(isClose || prepareDetail)
	{
		if(!m_asyncDetails && !m_signCache.contains(edge.id) && canBuildCache())
		{
			const Stopwatch timer{StartImmediately::Yes};m_signCache[edge.id]=buildEdgeSignMeshes(network,edge.id,world);
			if(timer.msF()>20) { DBG_LOG(U"[RoadCacheCost] edge={} stage=sign ms={:.2f}"_fmt(edge.id,timer.msF())); }m_cacheBuildStats.furnitureMs+=timer.msF();
		}
		if(!m_asyncDetails && !m_guideSignCache.contains(edge.id) && canBuildCache())
		{
			const Stopwatch timer{StartImmediately::Yes};m_guideSignCache[edge.id]=buildEdgeGuideSignDraws(network,edge.id,world);
			if(timer.msF()>20) { DBG_LOG(U"[RoadCacheCost] edge={} stage=guideSign ms={:.2f}"_fmt(edge.id,timer.msF())); }m_cacheBuildStats.furnitureMs+=timer.msF();
		}
		if(const auto found=m_signCache.find(edge.id);isClose && found!=m_signCache.end()) { drawSigns(found->second); }
		if(const auto found=m_guideSignCache.find(edge.id);isClose && found!=m_guideSignCache.end()) { drawGuideSigns(found->second); }
	}

	if (isClose && !clustered && m_asyncDetails && m_markingCacheByEdge.contains(edge.id) && hasPublishedDetails(edge.id))
	{
		if (const auto bounds = m_boundsCache.find(edge.id); bounds != m_boundsCache.end())
		{
			markClusterReady(static_cast<int64>(edge.id) * 2, bounds->second.samples[bounds->second.samples.size() / 2]);
		}
	}

	// ---- 橋脚・床版・上部工 ----
	if (edge.useElevation)
	{
		if (!m_pierMeshCache.contains(edge.id))
		{
			const auto curve = network.getBezier(edge.id);
			if (!curve) { return; }
			const auto& layout = BridgeLayout::at(m_bridgeLayout, edge.id);
			const auto [start, end] = BridgeStructure::limits(network, edge, *curve);
			auto geometry = BridgeStructure::build(edge, *curve, layout, start, end);
			for (const int id : layout.piers)
			{
				const auto* object = network.getObject(id);
				if (!object) { continue; }
				const Vec3 pos = PierLayout::deckCentre(edge, *curve, object->arcPos);
				const double top = pos.y + kRoadSurfaceLift - layout.seatDepth(object->arcPos);
				constexpr double kMinimumHeight = .35;
				if (top < world.sampleHeight(static_cast<float>(pos.x), static_cast<float>(pos.z)) + kMinimumHeight) { continue; }
				BridgeStructure::append(geometry.deck, BridgeStructure::support(edge, *curve, *object, world, layout));
			}
			auto& batches = m_pierMeshCache[edge.id];
			if (!geometry.deck.indices.isEmpty()) { batches << PartLodBatch{ Mesh{ geometry.deck }, ColorF{ 1 }, &m_constructionConcrete }; }
			if (!geometry.girders.indices.isEmpty()) { batches << PartLodBatch{ Mesh{ geometry.girders }, BridgeStructure::girderColor() }; }
			if (!geometry.steel.indices.isEmpty()) { batches << PartLodBatch{ Mesh{ geometry.steel }, BridgeStructure::steelColor() }; }
		}
		for (const auto& batch : m_pierMeshCache[edge.id])
		{
			if (batch.texture) { batch.mesh.draw(*batch.texture, batch.color); }
			else { batch.mesh.draw(batch.color); }
		}
	}
	if (isClose && edge.roadType == RoadType::Expressway) { drawFacilities(network, edge, world); }
}

// ─────────────────────────────────────────────────────────────────────────────
// ノードキャップ描画
// ─────────────────────────────────────────────────────────────────────────────

bool RoadRenderer::prepareNodeCap(const RoadNetwork& network, int nodeId, const World& world)
{
	if (m_nodeCapCache.contains(nodeId)) { return true; }
	if (!canBuildCache()) { return false; }
	const Stopwatch cacheTimer{StartImmediately::Yes};
	auto entries = buildNodeCapParts(network, nodeId, world, 16);
	++m_cacheBuildStats.nodes;
	m_cacheBuildStats.nodesMs += cacheTimer.msF();
	m_fallbackNodes.erase(nodeId);
	m_pendingFallbackNodes.erase(nodeId);
	++m_geometryRevision;
	m_nodeCapCache[nodeId] = std::move(entries);
	return true;
}

void RoadRenderer::drawNodeCap(const RoadNetwork& network, int nodeId, const World& world, bool isClose)
{
	const RoadNode* node = network.getNode(nodeId);
	if (!node || node->attachments.size() < 2) return;
	if (!prepareNodeCap(network, nodeId, world)) { drawFallbackNode(nodeId, network, world); return; }

	for (const auto& entry : m_nodeCapCache[nodeId])
	{
		const Mesh& mesh = isClose ? entry.meshPair.detail : entry.meshPair.lod;
		drawSurface(entry, mesh);
	}

	// 道路標示（停止線・横断歩道・矢印・ノード内区画線）
	const int64 nodeMarkingCacheKey = static_cast<int64>(nodeId) * 2 + (isClose ? 1 : 0);
	if (!m_markingCacheByNode.contains(nodeMarkingCacheKey) && canBuildCache())
	{
		const Stopwatch cacheTimer{StartImmediately::Yes};
		m_markingCacheByNode[nodeMarkingCacheKey] = buildNodeRoadMarkingBatches(network, nodeId, world, isClose);
		m_cacheBuildStats.markingsMs += cacheTimer.msF();
		++m_cacheBuildStats.markings;
	}
	if (const auto markings = m_markingCacheByNode.find(nodeMarkingCacheKey); markings != m_markingCacheByNode.end())
	{
		for (const auto& batch : markings->second) { drawMarking(batch.mesh, batch.color); }
		if (isClose && m_asyncDetails) { markClusterReady(static_cast<int64>(nodeId) * 2 + 1, node->position); }
	}
}

// ─────────────────────────────────────────────────────────────────────────────
// ヘルパー
// ─────────────────────────────────────────────────────────────────────────────

float RoadRenderer::edgeMargin(const RoadEdge& edge, int nodeId)
{
	return (nodeId == edge.nodeA) ? edge.cutoffA : edge.cutoffB;
}

void RoadRenderer::drawMarking(const Mesh& mesh, const ColorF& color) const
{
	Optional<ScopedCustomShader3D> paint;
	if (m_paintPS) { paint.emplace(m_paintPS); }
	mesh.draw(color);
}

void RoadRenderer::drawSurface(const PartMeshEntry& entry, const Mesh& mesh) const
{
	const auto draw = [&]()
	{
		if (entry.texture) { mesh.draw(*entry.texture, entry.color); }
		else { mesh.draw(entry.color); }
	};
	if (entry.asphalt && m_asphaltPS)
	{
		Graphics3D::SetPSTexture(4, m_asphaltNormal);
		const ScopedCustomShader3D shader{m_asphaltPS};
		draw();
	}
	else if ((entry.materialType == RoadPartType::Sidewalk || entry.materialType == RoadPartType::Curb) && m_pavementPS)
	{
		const ScopedCustomShader3D shader{m_pavementPS};
		draw();
	}
	else { draw(); }
}

RoadRenderer::PartVisual RoadRenderer::getPartVisual(const RoadPart& part) const
{
	float heightOff = 0.0f;
	ColorF color{ 0.35 };
	const Texture* tex = nullptr;

	if (!part.defId.isEmpty())
	{
		const auto& def = m_partRegistry.get(part.defId);
		heightOff = def.heightOffset;
		color     = def.color;
		if (def.texture) tex = &(*def.texture);
	}
	else
	{
		getPartDefaults(part.type, color, heightOff);
	}

	// Registry colors are authored in sRGB; the HDR lighting pass expects linear albedo.
	if (!part.asphalt()) { color = color.removeSRGBCurve(); }
	return { color, heightOff, tex };
}

// ─────────────────────────────────────────────────────────────────────────────
// メッシュ生成
// ─────────────────────────────────────────────────────────────────────────────

Array<std::pair<Vec3, Vec3>> RoadRenderer::buildNodeCapWireLines(
	const RoadNetwork& network, int nodeId, const World& world) const
{
	const auto layout = JunctionGeometry::build(network, nodeId, false);
	Array<std::pair<Vec3, Vec3>> lines;
	for (const auto& corner : layout.corners)
	{
		for (size_t index = 1; index < corner.sections.size(); ++index)
		{
			Vec3 a = corner.sections[index-1].position;
			Vec3 b = corner.sections[index].position;
			if (!layout.elevated)
			{
				a.y = world.sampleHeight(static_cast<float>(a.x), static_cast<float>(a.z)) + kRoadSurfaceLift;
				b.y = world.sampleHeight(static_cast<float>(b.x), static_cast<float>(b.z)) + kRoadSurfaceLift;
			}
			a.y += 0.015;
			b.y += 0.015;
			lines << std::pair<Vec3, Vec3>{ a, b };
		}
	}
	return lines;
}


// =============================================================================
// 国道路線標識（3D）
// =============================================================================

void RoadRenderer::drawEdgeSilhouette(int edgeId, const RoadNetwork& network, const World& world,
                                       const ColorF& color)
{
	const RoadEdge* edge = network.getEdge(edgeId);
	if (!edge) return;

	// 必要ならキャッシュ構築
	auto meshIt = m_partMeshCache.find(edgeId);
	if (meshIt == m_partMeshCache.end())
	{
		const auto bez = network.getBezier(edgeId);
		if (!bez) return;
		const float mA = edgeMargin(*edge, edge->nodeA);
		const float mB = edgeMargin(*edge, edge->nodeB);
		auto entries = buildPartMeshes(network, *edge, *bez, world, mA, mB);
		if (entries.isEmpty()) return;
		meshIt = m_partMeshCache.emplace(edgeId, std::move(entries)).first;
		m_marginCache[edgeId] = { mA, mB };
	}

	for (const auto& entry : meshIt->second)
		entry.meshPair.detail.draw(color);

	// 橋脚
	if (edge->useElevation)
	{
		if (const auto it = m_pierMeshCache.find(edgeId); it != m_pierMeshCache.end())
		{
			for (const auto& batch : it->second) { batch.mesh.draw(color); }
		}
	}
}

void RoadRenderer::drawNodeSilhouette(int nodeId, const RoadNetwork& network, const World& world,
                                       const ColorF& color)
{
	const RoadNode* node = network.getNode(nodeId);
	if (!node || node->attachments.size() < 2) return;

	if (!m_nodeCapCache.contains(nodeId))
	{
		auto entries = buildNodeCapParts(network, nodeId, world, 16);
		if (entries.isEmpty()) return;
		m_nodeCapCache.emplace(nodeId, std::move(entries));
	}
	const auto it = m_nodeCapCache.find(nodeId);
	if (it == m_nodeCapCache.end()) return;
	for (const auto& entry : it->second)
		entry.meshPair.detail.draw(color);
}


void RoadRenderer::drawEdgeWireframe(const RoadEdge& edge, const RoadNetwork& network,
                                      const World& world, ColorF color)
{
	const auto bezOpt = network.getBezier(edge.id);
	if (!bezOpt) return;
	const CubicBezier& bez = *bezOpt;

	// 全エッジ幅を包む左端・右端オフセットを計算
	float offL = 0.0f, offR = 0.0f;
	bool hasAny = false;
	for (const auto& part : edge.parts)
	{
		const float pL = Min(part.offsetA_L, part.offsetB_L);
		const float pR = Max(part.offsetA_R, part.offsetB_R);
		if (!hasAny)
		{
			offL = pL; offR = pR;
			hasAny = true;
		}
		else
		{
			offL = Min(offL, pL);
			offR = Max(offR, pR);
		}
	}
	if (!hasAny) { offL = -3.0f; offR = 3.0f; }

	constexpr int kSegs = 20;
	const float mA = edgeMargin(edge, edge.nodeA);
	const float mB = edgeMargin(edge, edge.nodeB);
	const float sStart = mA;
	const float sEnd   = bez.totalLength - mB;
	if (sEnd <= sStart) return;

	// 長手方向の線（左端・右端それぞれ）
	for (int side = 0; side < 2; ++side)
	{
		const float off = (side == 0) ? offL : offR;
		Vec3 prev{};
		for (int i = 0; i <= kSegs; ++i)
		{
			const float s = sStart + (sEnd - sStart) * (i / static_cast<float>(kSegs));
			const Vec3 p = bez.positionAt(s);
			const Vec3 r = tangentToRight(bez.tangentAt(s));
			const double y = edge.usesDesignHeight()
				? p.y + kRoadSurfaceLift + 0.1
				: world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z)) + kRoadSurfaceLift + 0.1;
			const Vec3 cur = Vec3{ p.x, y, p.z } + r * static_cast<double>(off);
			if (i > 0) Line3D{ prev, cur }.draw(color);
			prev = cur;
		}
	}

	// A 端・B 端の幅方向の線
	for (int endIdx = 0; endIdx < 2; ++endIdx)
	{
		const float s = (endIdx == 0) ? sStart : sEnd;
		const Vec3 p = bez.positionAt(s);
		const Vec3 r = tangentToRight(bez.tangentAt(s));
		const double y = edge.usesDesignHeight()
			? p.y + kRoadSurfaceLift + 0.1
			: world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z)) + kRoadSurfaceLift + 0.1;
		const Vec3 center{ p.x, y, p.z };
		Line3D{ center + r * static_cast<double>(offL), center + r * static_cast<double>(offR) }.draw(color);
	}
}

void RoadRenderer::drawNodeCapWireframe(const RoadNetwork& network, int nodeId, const World& world)
{
	const RoadNode* node = network.getNode(nodeId);
	if (!node || node->attachments.size() < 2) return;

	// Planned/UnderConstruction エッジが1つでもあるノードのみ描画
	bool hasWireEdge = false;
	for (const auto& att : node->attachments)
	{
		const RoadEdge* edge = network.getEdge(att.edgeId);
		if (!edge) { continue; }
		if (edge->edgeState == EdgeState::Planned)
		{
			hasWireEdge = true;
			break;
		}
	}
	if (!hasWireEdge) return;

	if (!m_nodeCapWireCache.contains(nodeId))
	{
		m_nodeCapWireCache[nodeId] = buildNodeCapWireLines(network, nodeId, world);
	}

	const ColorF white = ColorF{ 1.0 };
	for (const auto& [a, b] : m_nodeCapWireCache[nodeId])
	{
		Line3D{ a, b }.draw(white);
	}
}

void RoadRenderer::renderWireframes(const RoadNetwork& network, const World& world,
                                     const ViewFrustum& frustum, Vec3 cameraPos)
{
	synchronizeSpatialIndex(network, &world);
	// Only planned edges and their junctions draw a wireframe; most frames have none.
	if (!m_plannedNearby)
	{
		return;
	}
	Array<int> edgeCandidates, nodeCandidates;
	if (m_spatialQuery)
	{
		edgeCandidates = querySpatial(cameraPos, frustum, false); nodeCandidates = querySpatial(cameraPos, frustum, true);
	}
	else
	{
		for (const auto& edge : network.edges()) { if (edge.id >= 0) { edgeCandidates << edge.id; } }
		for (const auto& node : network.nodes()) { if (node.id >= 0) { nodeCandidates << node.id; } }
	}
	const float camX = static_cast<float>(cameraPos.x);
	const float camZ = static_cast<float>(cameraPos.z);
	constexpr float kDrawMaxDistSqF = static_cast<float>(kDrawMaxDistSq);

	const ColorF wirePlanned        = ColorF{ 1.0, 1.0, 1.0, 1.0 };
	const ColorF wireUnderConstruct = ColorF{ 1.0, 0.8, 0.2, 1.0 };

	for (int id : edgeCandidates)
	{
		const auto* source = network.getEdge(id); if (!source) { continue; } const RoadEdge& edge = *source;
		if (edge.id < 0) continue;
		if (edge.edgeState != EdgeState::Planned) continue;

		// 距離チェック
		auto boundsIt = m_boundsCache.find(edge.id);
		if (boundsIt == m_boundsCache.end())
		{
			boundsIt = m_boundsCache.emplace(edge.id, edgeBounds(network,edge.id)).first;
		}
		const auto& bounds = boundsIt->second;
		const float dx = bounds.center.x - camX;
		const float dz = bounds.center.z - camZ;
		if (dx * dx + dz * dz > kDrawMaxDistSqF) continue;

		const float radius = Math::Sqrt(bounds.radiusSq);
		if (!frustum.intersects(Sphere{ Vec3{ bounds.center }, static_cast<double>(radius) })) continue;

		const ColorF wireColor = (edge.edgeState == EdgeState::Planned)
			? wirePlanned : wireUnderConstruct;
		drawEdgeWireframe(edge, network, world, wireColor);
	}

	// ワイヤーノードキャップ（交差点）
	for (int id : nodeCandidates)
	{
		const auto* source = network.getNode(id); if (!source) { continue; } const RoadNode& node = *source;
		if (node.id < 0) continue;
		const float ndx = static_cast<float>(node.position.x) - camX;
		const float ndz = static_cast<float>(node.position.z) - camZ;
		const double capRadius = RoadNodeBounds::radius(network, node);
		const double drawDistance = kDrawMaxDist + capRadius;
		if (ndx * ndx + ndz * ndz > drawDistance * drawDistance) { continue; }
		if (!frustum.intersects(Sphere{ node.position, capRadius })) { continue; }
		drawNodeCapWireframe(network, node.id, world);
	}
}

/// @brief A continuous, inexpensive surface remains visible while exact roadside parts are built.
RoadRenderer::FallbackEdgeData RoadRenderer::buildFallbackEdgeData(const RoadEdge& edge, const RoadNetwork& network, const World& world) const
{
	FallbackEdgeData result;
	result.nodeA = edge.nodeA; result.nodeB = edge.nodeB;
	if (const auto bezier = network.getBezier(edge.id))
	{
		const Vec3 middle = bezier->positionAt(bezier->totalLength * .5f);
		result.chunk = chunkCoordToKey({static_cast<int>(Floor(middle.x / CHUNK_SIZE)), static_cast<int>(Floor(middle.z / CHUNK_SIZE))});
		result.cell = clusterKey(middle);
		StripRange range;
		if (calcStripRange(bezier->totalLength, edge.cutoffA, edge.cutoffB, range))
		{
			const auto crossing = CrosswalkSurface::sample(CrosswalkSurface::build(network, edge, *bezier),
				edge, *bezier, world, RoadGeometry::pavementGrid(range.sStart, range.sEnd, .25f));
			for (const auto& part : edge.parts)
			{
				if (part.build != BuildState::Built || part.placement != RoadPartPlacement::Strip) { continue; }
				const auto [color, height, texture] = getPartVisual(part);
				auto top = crossingTop(crossing, part);
				auto data = top ? std::move(*top) : buildStripMeshTapered(*bezier, world, part.offsetA_L, part.offsetA_R,
					part.offsetB_L, part.offsetB_R, height, range.sStart, range.sEnd, .25f, 0, edge.usesDesignHeight());
				if (data.indices.isEmpty()) { continue; }
				orientRoadFaces(data);
				result.parts << FallbackPartData{std::move(data), color, texture, part.type, part.asphalt()};
			}
		}
	}
	return result;
}

RoadRenderer::FallbackEdgeEntries RoadRenderer::makeFallbackEdgeEntries(FallbackEdgeData&& data) const
{
	FallbackEdgeEntries result;
	result.overview.nodeA = data.nodeA; result.overview.nodeB = data.nodeB; result.overview.chunk = data.chunk; result.overview.cell = data.cell;
	for (auto& part : data.parts)
	{
		const PartMeshEntry visual{{}, part.color, part.texture, part.type, part.asphalt};
		result.entries << visual;
		result.overview.parts << OverviewPart{std::make_shared<const MeshData>(std::move(part.data)), visual};
	}
	return result;
}

void RoadRenderer::commitFallbackEdge(int edgeId, FallbackEdgeEntries&& data, bool createMeshes)
{
	Array<std::shared_ptr<const MeshData>> pending;
	for (size_t i = 0; i < data.entries.size(); ++i)
	{
		if (!createMeshes) { pending << data.overview.parts[i].data; continue; }
		const Mesh mesh{*data.overview.parts[i].data};
		data.entries[i].meshPair = {mesh, mesh};
	}
	if (!pending.isEmpty()) { m_pendingFallbackEdges[edgeId] = std::move(pending); }
	const int64 owner = static_cast<int64>(edgeId) * 2;
	m_overviewDirty.insert(data.overview.chunk);
	m_farCells.erase(data.overview.cell);
	m_overviewOwners[data.overview.chunk].insert(owner);
	m_overviewSources[owner] = std::move(data.overview);
	m_fallbackEdges.emplace(edgeId, std::move(data.entries));
	++m_geometryRevision;
}

void RoadRenderer::prepareFallbackEdge(const RoadEdge& edge, const RoadNetwork& network, const World& world)
{
	if (!m_fallbackEdges.contains(edge.id))
	{
		const Stopwatch timer{StartImmediately::Yes};
		commitFallbackEdge(edge.id, makeFallbackEdgeEntries(buildFallbackEdgeData(edge, network, world)));
		m_cacheBuildStats.fallbackMs += timer.msF();
	}
}

void RoadRenderer::materializeFallbackEdge(int edgeId)
{
	const auto pending = m_pendingFallbackEdges.find(edgeId);
	if (pending == m_pendingFallbackEdges.end()) { return; }
	if (const auto entries = m_fallbackEdges.find(edgeId); entries != m_fallbackEdges.end())
	{
		for (size_t i = 0; i < entries->second.size() && i < pending->second.size(); ++i)
		{
			const Mesh mesh{*pending->second[i]};
			entries->second[i].meshPair = {mesh, mesh};
		}
	}
	m_pendingFallbackEdges.erase(pending);
}

void RoadRenderer::materializeFallbackNode(int nodeId)
{
	const auto pending = m_pendingFallbackNodes.find(nodeId);
	if (pending == m_pendingFallbackNodes.end()) { return; }
	if (const auto entry = m_fallbackNodes.find(nodeId); entry != m_fallbackNodes.end())
	{
		const Mesh mesh{*pending->second};
		entry->second.meshPair = {mesh, mesh};
	}
	m_pendingFallbackNodes.erase(pending);
}

void RoadRenderer::drawFallbackEdge(const RoadEdge& edge,const RoadNetwork& network,const World& world)
{
	prepareFallbackEdge(edge,network,world);
	materializeFallbackEdge(edge.id);
	m_drawnFallbackEdges.emplace(edge.id);
	for (const auto& entry : m_fallbackEdges.at(edge.id)) { drawSurface(entry, entry.meshPair.detail); }
}

RoadRenderer::FallbackNodeData RoadRenderer::buildFallbackNodeData(int nodeId, const RoadNetwork& network, const World& world) const
{
	FallbackNodeData result;
	const auto layout = JunctionGeometry::build(network, nodeId, true, &world);
	result.data = JunctionGeometry::terrainFootprint(layout);
	for (auto& vertex : result.data.vertices)
	{
		if (!layout.elevated) { vertex.pos.y = static_cast<float>(world.sampleHeight(vertex.pos.x, vertex.pos.z) + kRoadSurfaceLift); }
		vertex.tex = Float2{vertex.pos.x * kWorldUV, vertex.pos.z * kWorldUV};
	}
	orientRoadFaces(result.data);
	result.roadbed = RoadRenderDetail::junctionRoadbed(network, nodeId);
	result.asphaltColor = RoadRenderDetail::junctionAsphaltColor(network, nodeId, m_partRegistry.get(result.roadbed).color);
	if (const auto* node = network.getNode(nodeId))
	{
		result.valid = true;
		result.chunk = chunkCoordToKey({static_cast<int>(Floor(node->position.x / CHUNK_SIZE)), static_cast<int>(Floor(node->position.z / CHUNK_SIZE))});
		result.cell = clusterKey(node->position);
	}
	return result;
}

RoadRenderer::FallbackNodeEntry RoadRenderer::makeFallbackNodeEntry(FallbackNodeData&& data) const
{
	const auto& definition = m_partRegistry.get(data.roadbed);
	FallbackNodeEntry result;
	result.valid = data.valid; result.chunk = data.chunk; result.cell = data.cell;
	result.entry = PartMeshEntry{{}, data.roadbed == U"roadbed_asphalt" ? data.asphaltColor : definition.color.removeSRGBCurve(),
		definition.texture ? &*definition.texture : nullptr, RoadPartType::Roadbed};
	result.data = std::make_shared<const MeshData>(std::move(data.data));
	return result;
}

void RoadRenderer::commitFallbackNode(int nodeId, FallbackNodeEntry&& data, bool createMeshes)
{
	const bool drawable = !data.data->indices.isEmpty();
	if (data.valid)
	{
		const int64 owner = static_cast<int64>(nodeId) * 2 + 1;
		m_overviewDirty.insert(data.chunk);
		m_farCells.erase(data.cell);
		m_overviewSources[owner] = OverviewSource{data.chunk, {OverviewPart{data.data, data.entry}}, -1, -1, data.cell};
		m_overviewOwners[data.chunk].insert(owner);
	}
	if (drawable && createMeshes) { const Mesh mesh{*data.data}; data.entry.meshPair = {mesh, mesh}; }
	else if (drawable) { m_pendingFallbackNodes[nodeId] = std::move(data.data); }
	m_fallbackNodes.emplace(nodeId, std::move(data.entry));
}

void RoadRenderer::prepareFallbackNode(int nodeId, const RoadNetwork& network, const World& world)
{
	if (!m_fallbackNodes.contains(nodeId))
	{
		const Stopwatch timer{StartImmediately::Yes};
		commitFallbackNode(nodeId, makeFallbackNodeEntry(buildFallbackNodeData(nodeId, network, world)));
		m_cacheBuildStats.fallbackMs += timer.msF();
	}
}

void RoadRenderer::drawFallbackNode(int nodeId,const RoadNetwork& network,const World& world)
{
	prepareFallbackNode(nodeId,network,world);
	materializeFallbackNode(nodeId);
	const auto& entry = m_fallbackNodes.at(nodeId);
	if (entry.meshPair.detail) { drawSurface(entry, entry.meshPair.detail); }
}

Array<RoadRenderer::OverviewGroup> RoadRenderer::mergeOverview(int64 chunk) const
{
	Array<OverviewPart> parts;
	if (const auto owners = m_overviewOwners.find(chunk); owners != m_overviewOwners.end())
	{
		for (int64 owner : owners->second)
		{
			if (const auto found = m_overviewSources.find(owner); found != m_overviewSources.end()) { parts.append(found->second.parts); }
		}
	}
	return mergeParts(parts);
}

Array<RoadRenderer::OverviewGroup> RoadRenderer::mergeParts(const Array<OverviewPart>& parts)
{
	Array<OverviewGroup> groups;
	for (const auto& part : parts)
	{
		auto group = std::find_if(groups.begin(), groups.end(), [&](const OverviewGroup& candidate)
		{
			return candidate.visual.materialType == part.visual.materialType && candidate.visual.asphalt == part.visual.asphalt
				&& candidate.visual.texture == part.visual.texture && candidate.visual.color == part.visual.color;
		});
		if (group == groups.end()) { groups << OverviewGroup{{}, part.visual}; group = groups.end() - 1; }
		MeshGeometry::appendMeshData(group->data, *part.data);
	}
	return groups;
}

void RoadRenderer::uploadOverview(int64 chunk, const Array<OverviewGroup>& groups)
{
	Array<PartMeshEntry> batches;
	for (const auto& group : groups)
	{
		if (group.data.indices.isEmpty()) { continue; }
		batches << group.visual.entry(Mesh{group.data});
	}
	m_overviewBatches[chunk] = std::move(batches);
	m_overviewDirty.erase(chunk);
}

void RoadRenderer::rebuildOverview(int64 chunk) { uploadOverview(chunk, mergeOverview(chunk)); }

void RoadRenderer::invalidateOverview(int64 owner)
{
	if (const auto source = m_overviewSources.find(owner); source != m_overviewSources.end())
	{
		m_overviewOwners[source->second.chunk].erase(owner);
		m_overviewDirty.insert(source->second.chunk);
		m_overviewBatches.erase(source->second.chunk);
		m_farCells.erase(source->second.cell);
		m_overviewSources.erase(source);
	}
}

void RoadRenderer::drawOverview(const ViewFrustum& frustum, Vec3 cameraPos)
{
	m_overviewDrawn.clear();
	m_overviewDrawCalls = 0;
	if (!m_overviewEnabled) { return; }
	if (!m_overviewDirty.empty()) { rebuildOverview(*m_overviewDirty.begin()); }
	for (const auto& [key, batches] : m_overviewBatches)
	{
		if (m_overviewDirty.contains(key)) { continue; }
		bool distant = !batches.isEmpty();
		for (const auto& entry : batches)
		{
			const auto sphere = entry.meshPair.detail.boundingSphere();
			if (cameraPos.distanceFrom(sphere.center) - sphere.r < 1600) { distant = false; break; }
		}
		if (!distant) { continue; }
		m_overviewDrawn.insert(key);
		for (const auto& entry : batches)
		{
			const auto sphere = entry.meshPair.detail.boundingSphere();
			if (cameraPos.distanceFrom(sphere.center) - sphere.r <= kDrawMaxDist && frustum.intersects(sphere))
			{
				drawSurface(entry, entry.meshPair.detail); ++m_overviewDrawCalls;
			}
		}
	}
}

/// @brief Query only an existing proximity candidate, without widening the normal selection area.
Optional<double> RoadRenderer::signalHitDistance(int nodeId, const RoadNetwork& network,
	const World& world, const Ray& ray, Vec3 eye)
{
	const RoadNode* node = network.getNode(nodeId);
	if (!node || !node->signalPlacement || node->position.distanceFromSq(eye) > 500.0 * 500.0) { return none; }
	const auto& id = node->signalPlacement->signalDefId;
	const SignalDef* definition = m_signalRegistry.getDef(id);
	const SignalModel* model = m_signalRegistry.getModel(id);
	if (!definition || !model || !model->texture) { return none; }
	const double distanceSquared = node->position.distanceFromSq(eye);
	const int lod = distanceSquared < 80 * 80 ? 0 : (distanceSquared < 200 * 200 ? 1 : 2);
	const auto& meshes = lod == 0 ? model->meshes : model->lodMeshes[lod - 1];
	auto& geometry = m_signalAttachGeomCache[nodeId];
	ensureSignalAttachGeomCache(*node, network, world, network.nodeUsesDesignHeight(nodeId), geometry);
	Optional<double> nearest;
	const auto consider = [&](const String& name, const Mat4x4& transform)
	{
		const auto mesh = meshes.find(name);
		if (mesh == meshes.end()) { return; }
		const auto hit = WorldSelection::meshDistance(ray, mesh->second.vertices, mesh->second.indices, transform);
		if (hit && (!nearest || *hit < *nearest)) { nearest = *hit; }
	};
	for (size_t index = 0; index < node->attachments.size(); ++index)
	{
		const auto& attachment = node->attachments[index];
		if (attachment.control != TrafficControl::Signal || index >= geometry.size() || !geometry[index].valid) { continue; }
		const Mat4x4& transform = geometry[index].baseMat;
		consider(definition->bodyMeshName, transform);
		for (const auto& lamp : definition->lamps) { consider(lamp.meshName, transform); }
		if (!definition->subLamp) { continue; }
		const auto summary = m_signalSummaryCache.find(nodeId);
		if (summary == m_signalSummaryCache.end()) { continue; }
		const auto edgeSummary = summary->second.summaries.find(attachment.edgeId);
		if (edgeSummary == summary->second.summaries.end()) { continue; }
		const auto& sub = *definition->subLamp;
		const auto& directions = edgeSummary->second;
		for (int slot = 0; slot < 3; ++slot)
		{
			const bool present = slot == 0 ? directions.hasLeft : (slot == 1 ? directions.hasStraight : directions.hasRight);
			if (!present || sub.cols <= 0) { continue; }
			const Float3 offset = sub.colStride * static_cast<float>(slot % sub.cols) + sub.rowStride * static_cast<float>(slot / sub.cols);
			const Mat4x4 subTransform = Mat4x4::Translate(offset) * transform;
			consider(sub.bodyMeshName, subTransform);
			consider(sub.meshName, subTransform);
		}
	}
	return nearest;
}

/// @brief Reuse the production guide-sign placement and CPU geometry for occlusion arbitration.
Optional<double> RoadRenderer::guideSignHitDistance(int signId, const RoadNetwork& network,
	const World& world, const Ray& ray) const
{
	for (const auto& sign : network.guideSigns())
	{
		if (sign.id != signId || sign.elements.isEmpty()) { continue; }
		const auto draw = buildGuideSignDraw(sign, network, world);
		if (!draw) { return none; }
		const MeshData pole = GuideSign::CreatePoleMesh();
		const auto* edge = network.getEdge(sign.parentEdgeId);
		if (!edge) { return none; }
		const auto size = GuideSign::mountedBoardSize(sign, *edge);
		const MeshData board = GuideSign::CreateBoardMesh(size.width, size.height);
		const auto poleHit = WorldSelection::meshDistance(ray, pole.vertices, pole.indices, draw->poleMat);
		const auto boardHit = WorldSelection::meshDistance(ray, board.vertices, board.indices, draw->boardMat);
		if (!poleHit) { return boardHit; }
		return boardHit ? Optional<double>{Min(*poleHit, *boardHit)} : poleHit;
	}
	return none;
}
