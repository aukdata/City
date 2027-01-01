#include "WorldRenderer.hpp"
#include "../road/PierLayout.hpp"
#include "TerrainSurfaceGeometry.hpp"
#include "BridgeStructure.hpp"
#include "TerrainMaterials.hpp"
#include "RegionalTerrain.hpp"
#include "../debug/DebugLog.hpp"
#include "../road/RoadGeometry.hpp"
#include "../road/JunctionGeometry.hpp"
#include "../sim/ParallelJobs.hpp"

using namespace TerrainSurfaceGeometry;

namespace
{
	constexpr float kRoadTerrainQuadStep  = 24.0f;
	constexpr float kRoadTerrainRelief    = 0.012f;
	constexpr float kChunkSizeF           = static_cast<float>(CHUNK_SIZE);
	constexpr float kApproachThickness = .25f; ///< 接続部の舗装側面の厚さ。RoadRenderer の fascia と同じ。

	/// @brief 橋の取り付けの切断面を元の地面から路床までコンクリートの擁壁で閉じる。
	/// @details 最後まで残った地面の辺だけを使い、隣の道路に削られた所には壁を立てない。
	void appendApproachWalls(const Array<Vec2>& rim, double baseY, const RoadbedGrade& grade,
		const Array<Array<TerrainClipVertex>>& pieces,
		HashTable<int, MeshData>& groups, const auto& onRoad)
	{
		for (size_t k = 0; k < rim.size(); ++k)
		{
			const Vec2 origin = rim[k], side = rim[(k+1) % rim.size()] - origin;
			const double length = side.length();
			if (length < .001) { continue; }
			const Vec2 axis = side / length, normal{-axis.y, axis.x};
			for (const auto& piece : pieces)
			{
				for (size_t i = 0; i < piece.size(); ++i)
				{
					const Vec3 a = piece[i].pos, b = piece[(i+1) % piece.size()].pos;
					if (Max(a.y,b.y) <= baseY+.003) { continue; }
					const Vec2 u = a.xz()-origin, v = b.xz()-origin;
					if (Abs(u.dot(normal)) > 1e-5 || Abs(v.dot(normal)) > 1e-5) { continue; }
					const double s = u.dot(axis), t = v.dot(axis);
					const double lo = Max(0.,Min(s,t)), hi = Min(length,Max(s,t));
					if (hi-lo < .001) { continue; }
					// 交差点と橋の幅員が接する横断方向の継ぎ目、および三角分割の内側を除く。
					if (onRoad(origin + axis*((lo+hi)*.5) - normal*.025)) { continue; }
					Vec3 from = a.lerp(b,(lo-s)/(t-s)), to = a.lerp(b,(hi-s)/(t-s));
					const double fromY = baseY + grade.offset(from.xz() - rim.front());
					const double toY = baseY + grade.offset(to.xz() - rim.front());
					if (Max(from.y - fromY, to.y - toY) <= .003) { continue; }
					from.y = Max(from.y, fromY + .001);
					to.y = Max(to.y, toY + .001);
					auto& wall = groups[TerrainMaterials::kUrbanPaving];
					BridgeStructure::quad(wall, from, Vec3{from.x,fromY,from.z}, Vec3{to.x,toY,to.z}, to);
				}
			}
		}
	}

	std::unordered_set<int64> chunkKeysAroundPoint(const Vec3& pos, float radius)
	{
		std::unordered_set<int64> keys;
		const float minX = static_cast<float>(pos.x) - radius;
		const float maxX = static_cast<float>(pos.x) + radius;
		const float minZ = static_cast<float>(pos.z) - radius;
		const float maxZ = static_cast<float>(pos.z) + radius;
		const int chunkX0 = Clamp(static_cast<int>(Math::Floor(minX / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		const int chunkX1 = Clamp(static_cast<int>(Math::Floor(maxX / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		const int chunkZ0 = Clamp(static_cast<int>(Math::Floor(minZ / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		const int chunkZ1 = Clamp(static_cast<int>(Math::Floor(maxZ / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		for (int cz = chunkZ0; cz <= chunkZ1; ++cz)
			for (int cx = chunkX0; cx <= chunkX1; ++cx)
				keys.insert(chunkCoordToKey(Point{ cx, cz }));
		return keys;
	}

	String formatChunkKeySet(const std::unordered_set<int64>& keys)
	{
		Array<String> parts;
		parts.reserve(keys.size());
		for (const int64 key : keys)
		{
			const Point chunk{
				static_cast<int>(key >> 32),
				static_cast<int>(static_cast<uint32>(key))
			};
			parts << U"({}, {})"_fmt(chunk.x, chunk.y);
		}
		parts.sort();
		return U"[{}]"_fmt(parts.join(U", "));
	}

	String formatChunkKeyArray(const Array<int64>& keys)
	{
		Array<String> parts;
		parts.reserve(keys.size());
		for (const int64 key : keys)
		{
			const Point chunk{
				static_cast<int>(key >> 32),
				static_cast<int>(static_cast<uint32>(key))
			};
			parts << U"({}, {})"_fmt(chunk.x, chunk.y);
		}
		parts.sort();
		return U"[{}]"_fmt(parts.join(U", "));
	}

	String formatIntArray(const Array<int>& values)
	{
		Array<String> parts;
		parts.reserve(values.size());
		for (const int value : values)
			parts << ToString(value);
		parts.sort();
		return U"[{}]"_fmt(parts.join(U", "));
	}

}

Array<WorldRenderer::TerrainMeshData> WorldRenderer::buildTerrainMeshData(const Chunk& chunk, const Array<TerrainSubtractionQuad>& quads,
	const Array<Polygon>& stationAprons)
{
	const Vec3 worldOrigin = chunk.worldOrigin();
	const Stopwatch buildTimer{ StartImmediately::Yes };
	// Bucket road footprints per terrain cell. Dense towns keep the same geometry as villages.
	Grid<Array<size_t>> cellQuads(HEIGHT_CELLS, HEIGHT_CELLS);
	Grid<uint8> hasSeat(HEIGHT_CELLS, HEIGHT_CELLS, 0);
	size_t candidateTests = 0;
	for (size_t index = 0; index < quads.size(); ++index)
	{
		const RectF& bounds = quads[index].bounds;
		if (quads[index].bridgeApproach)
		{
			const Vec2 p = bounds.center();
			const double cover = chunk.getHeight(static_cast<float>(p.x), static_cast<float>(p.y)) - quads[index].bedBottomY;
			if (cover >= RoadEnvironment::kRoadTunnelCrown + RoadEnvironment::kMinimumCover) { continue; }
		}
		const int minCol = Clamp(static_cast<int>(Floor((bounds.x - worldOrigin.x) / kTerrainCellSize)), 0, HEIGHT_CELLS - 1);
		const int maxCol = Clamp(static_cast<int>(Floor((bounds.x + bounds.w - worldOrigin.x) / kTerrainCellSize)), 0, HEIGHT_CELLS - 1);
		const int minRow = Clamp(static_cast<int>(Floor((bounds.y - worldOrigin.z) / kTerrainCellSize)), 0, HEIGHT_CELLS - 1);
		const int maxRow = Clamp(static_cast<int>(Floor((bounds.y + bounds.h - worldOrigin.z) / kTerrainCellSize)), 0, HEIGHT_CELLS - 1);
		for (int row = minRow; row <= maxRow; ++row)
		{
			for (int col = minCol; col <= maxCol; ++col)
			{
				cellQuads[{ col, row }] << index;
				if (quads[index].seat) { hasSeat[{col, row}] = 1; }
			}
		}
	}

	HashTable<int, MeshData> groups;

	const auto forest = VegetationProfile::ForestCover::current();
	auto makeGridVertex = [&](int col, int row)
	{
		const Vec3 pos = worldOrigin + Vec3{
			col * kTerrainCellSize,
			chunk.heightMap[{ col, row }],
			row * kTerrainCellSize
		};
		return TerrainClipVertex{ pos, Float2{ TerrainMaterials::forestCover(forest.get(), pos), 0 } };
	};

	auto processTriangle = [&](int materialKey, Point cell, const TerrainClipVertex& a, const TerrainClipVertex& b, const TerrainClipVertex& c)
	{
		const auto& candidates = cellQuads[cell];
		Array<const TerrainSubtractionQuad*> approachCuts;
		Array<Array<TerrainClipVertex>> pieces;
		pieces << Array<TerrainClipVertex>{ a, b, c };

		if (!candidates.isEmpty())
		{
			RectF triBounds = boundsOfPolygon({
				Vec2{ static_cast<float>(a.pos.x), static_cast<float>(a.pos.z) },
				Vec2{ static_cast<float>(b.pos.x), static_cast<float>(b.pos.z) },
				Vec2{ static_cast<float>(c.pos.x), static_cast<float>(c.pos.z) },
			});

			// 盛土後に下道・坑口も含めて切る。道路の登録順にかかわらず下の建築限界を空ける。
			if (hasSeat[cell])
			{
				const ApproachSeat* previous = nullptr;
				for (const size_t index : candidates)
				{
					const auto& quad = quads[index];
					if (!quad.seat || quad.seat.get() == previous || !rectIntersects(triBounds, quad.bounds)) { continue; }
					previous = quad.seat.get();
					fitApproachSeat(*previous, pieces);
				}
			}
			for (const size_t index : candidates)
			{
				++candidateTests;
				const auto& quad = quads[index];
				if (!rectIntersects(triBounds, quad.bounds)) continue;
				if (quad.bridgeApproach) { approachCuts << &quad; }
				if (!quad.cutPlanes.isEmpty())
				{
					Array<Array<TerrainClipVertex>> next;
					for (const auto& piece : pieces)
					{
						MeshBoolean::Face face;
						for (const auto& vertex : piece) { face<<Vertex3D{Float3{vertex.pos},Float3{0,1,0},vertex.tex}; }
						for (const auto& fragment : MeshBoolean::subtractFace(face,quad.cutPlanes))
						{
							Array<TerrainClipVertex> polygon;
							for (const auto& vertex : fragment) { polygon<<TerrainClipVertex{Vec3{vertex.pos},vertex.tex}; }
							next<<std::move(polygon);
						}
					}
					pieces=std::move(next);continue;
				}
				// 設計高の山道では、谷側の地面を三角形の最低点まで押し下げると路肩に穴が開く。
				// 地形追従の道路と交差点だけ、曲線と実際の地形の差を見込んで削る。
				const float floorY = quad.designGrade ? quad.bedBottomY : Min(quad.bedBottomY,
					static_cast<float>(Min(Min(a.pos.y, b.pos.y), c.pos.y)) - 0.04f);

				Array<Array<TerrainClipVertex>> nextPieces;
				for (const auto& piece : pieces)
				{
					// 先の道路で切り分けた土地の大半は次の道路敷の外にある。
					// 道路の辺を延ばしただけの線で分割を繰り返すと、密集した農道の間で破片が急増する。
					bool separated = false;
					for (size_t i = 0; i < quad.footprint.size(); ++i)
					{
						const Vec2 a2 = quad.footprint[i];
						const Vec2 edge = quad.footprint[(i+1) % quad.footprint.size()] - a2;
						if (edge.lengthSq() < 1e-12) { continue; }
						if (!piece.any([&](const TerrainClipVertex& vertex)
						{
							return edge.x * (vertex.pos.z - a2.y) - edge.y * (vertex.pos.x - a2.x) > kTerrainClipEpsilon;
						}))
						{
							separated = true;
							break;
						}
					}
					if (separated || piece.all([&](const TerrainClipVertex& v) { return v.pos.y <= floorY; }))
					{
						nextPieces << piece;
						continue;
					}
					if (quad.grade.rise != 0 || quad.grade.blendFrom || quad.grade.blendTo)
					{
						// 高さで先に分割せず、道路敷の内側だけを勾配に沿って下げる。
						for (auto& poly : subtractConvexPolygonXZ(piece, quad.footprint, floorY, nullptr, &quad.grade))
						{
							nextPieces << std::move(poly);
						}
						continue;
					}
					Array<TerrainClipVertex> below = clipPolygonByHeight(piece, floorY, true);
					if (below.size() >= 3) nextPieces << std::move(below);

					Array<TerrainClipVertex> above = clipPolygonByHeight(piece, floorY, false);
					if (above.size() >= 3)
					{
						Array<Array<TerrainClipVertex>> kept = subtractConvexPolygonXZ(above, quad.footprint, floorY);
						for (auto& poly : kept)
						{
							if (poly.size() >= 3) nextPieces << std::move(poly);
						}
					}
				}

				pieces = std::move(nextPieces);
				if (pieces.isEmpty()) break;
			}
		}

		const auto onRoad = [&](Vec2 point)
		{
			for (const size_t index : candidates)
			{
				const auto& other = quads[index];
				if (!other.bounds.intersects(point) || !other.cutPlanes.isEmpty()) { continue; }
				const auto& rim = other.footprint;
				bool inside = true;
				for (size_t k = 0; k < rim.size(); ++k)
				{
					const Vec2 edge = rim[(k+1) % rim.size()] - rim[k], delta = point - rim[k];
					if (edge.x * delta.y < edge.y * delta.x) { inside = false; break; }
				}
				if (inside) { return true; }
			}
			return false;
		};
		for (const auto* cut : approachCuts)
		{
			appendApproachWalls(cut->footprint, cut->bedBottomY-.002, cut->grade, pieces, groups, onRoad);
		}

		// 同じ三角形を内外に分ける。道路・点字ブロック・駐車枠に別の板を重ねない。
		if (!pieces.isEmpty() && !stationAprons.isEmpty())
		{
			const RectF bounds = boundsOfPolygon({a.pos.xz(), b.pos.xz(), c.pos.xz()});
			Array<Array<TerrainClipVertex>> paved;
			for (const auto& apron : stationAprons)
			{
				if (!rectIntersects(bounds,apron.boundingRect())) { continue; }
				Array<Array<TerrainClipVertex>> outside;
				for (const auto& piece : pieces)
				{
					for (auto& part : subtractConvexPolygonXZ(piece,apron.outer(),none,&paved)) { outside << std::move(part); }
				}
				pieces=std::move(outside);
				if (pieces.isEmpty()) { break; }
			}
			if (!paved.isEmpty())
			{
				auto& surface=groups[TerrainMaterials::kUrbanBlend];
				for (auto& part : paved)
				{
					for (auto& vertex : part) { vertex.tex=Float2{1,0}; }
					appendPolygonAsTriangles(part,surface.vertices,surface.indices);
				}
			}
		}

		MeshData& group = groups[materialKey];
		for (const auto& poly : pieces)
		{
			// 町なかの混合地表は UV に舗装・緑地の割合を持つ。テクスチャ座標はシェーダーが位置から求める。
			if (materialKey == TerrainMaterials::kUrbanBlend || TerrainMaterials::carriesForestCover(materialKey)) { appendPolygonAsTriangles(poly, group.vertices, group.indices); continue; }
			Array<TerrainClipVertex> materialPoly;
			materialPoly.reserve(poly.size());
			for (const TerrainClipVertex& v : poly) materialPoly << withMaterialUv(v, materialKey);
			appendPolygonAsTriangles(materialPoly, group.vertices, group.indices);
		}
	};
	const auto cellKeys = TerrainMaterials::groundKeys(chunk);
	for (int row = 0; row < HEIGHT_CELLS; ++row)
	{
		for (int col = 0; col < HEIGHT_CELLS; ++col)
		{
			const TerrainClipVertex v00 = makeGridVertex(col, row);
			const TerrainClipVertex v10 = makeGridVertex(col + 1, row);
			const TerrainClipVertex v01 = makeGridVertex(col, row + 1);
			const TerrainClipVertex v11 = makeGridVertex(col + 1, row + 1);

			const int cellKey = cellKeys[{ col, row }];
			if (TerrainMaterials::blendsInTown(cellKey))
			{
				const auto weighted = [&](TerrainClipVertex vertex, int c, int r) { vertex.tex = TerrainMaterials::urbanWeights(chunk, cellKeys, c, r); return vertex; };
				const TerrainClipVertex w00 = weighted(v00, col, row), w10 = weighted(v10, col + 1, row), w01 = weighted(v01, col, row + 1), w11 = weighted(v11, col + 1, row + 1);
				processTriangle(TerrainMaterials::kUrbanBlend, { col, row }, w00, w01, w10);
				processTriangle(TerrainMaterials::kUrbanBlend, { col, row }, w10, w01, w11);
				continue;
			}
			processTriangle(cellKey, { col, row }, v00, v01, v10);
			processTriangle(cellKey, { col, row }, v10, v01, v11);
		}
	}

	(void)candidateTests;
	(void)buildTimer;
	// 切土で分割された地面も元の斜面の法線を共有する。斜めの谷に16mごとの明暗を残さない。
	Grid<Float3> normals(HEIGHT_CELLS+1, HEIGHT_CELLS+1);
	for (int z = 0; z <= HEIGHT_CELLS; ++z) for (int x = 0; x <= HEIGHT_CELLS; ++x)
	{
		const int left = Max(0,x-1), right = Min(HEIGHT_CELLS,x+1);
		const int back = Max(0,z-1), front = Min(HEIGHT_CELLS,z+1);
		const auto& h = chunk.heightMap;
		const double dx = (h[{left,z}] - h[{right,z}]) / ((right-left)*kTerrainCellSize);
		const double dz = (h[{x,back}] - h[{x,front}]) / ((front-back)*kTerrainCellSize);
		normals[{x,z}] = Float3{Vec3{dx,1,dz}.normalized()};
	}
	Array<TerrainMeshData> result;
	result.reserve(groups.size());
	for (auto& [materialKey, meshData] : groups)
	{
		if (meshData.vertices.isEmpty()) continue;
		for (auto& vertex : meshData.vertices)
		{
			if (vertex.normal.y < .35f) { continue; } // 崖・垂直な擁壁の角は残す。
			const double u = Clamp((vertex.pos.x-worldOrigin.x)/kTerrainCellSize, 0., double(HEIGHT_CELLS));
			const double v = Clamp((vertex.pos.z-worldOrigin.z)/kTerrainCellSize, 0., double(HEIGHT_CELLS));
			const int x = Min(static_cast<int>(u), HEIGHT_CELLS-1), z = Min(static_cast<int>(v), HEIGHT_CELLS-1);
			const float tx = static_cast<float>(u-x), tz = static_cast<float>(v-z);
			const auto a = normals[{x,z}].lerp(normals[{x+1,z}],tx);
			const auto b = normals[{x,z+1}].lerp(normals[{x+1,z+1}],tx);
			vertex.normal = a.lerp(b,tz).normalized();
		}
		result << TerrainMeshData{ materialKey, std::move(meshData) };
	}
	return result;
}

Optional<WorldRenderer::TerrainBooleanSubtractor> WorldRenderer::makeTerrainSubtractor(
	const RoadNetwork& network, int edgeId)
{
	const RoadEdge* edge = network.getEdge(edgeId);
	if (!edge || (edge->edgeState != EdgeState::Open && edge->edgeState != EdgeState::Existing && edge->edgeState != EdgeState::UnderConstruction) || edge->parts.isEmpty())
		return none;

	const auto bezOpt = network.getBezier(edgeId);
	if (!bezOpt || bezOpt->totalLength <= 0.0f)
		return none;

	TerrainBooleanSubtractor subtractor;
	subtractor.edgeId = edgeId;
	std::unordered_set<Key> touchedChunkSet;
	const bool approach = RoadEnvironment::bridgeApproach(network, *edge);
	const bool greenway = RoadGeometry::isGreenway(*edge) && edge->edgeState != EdgeState::UnderConstruction;
	auto registerSubtractionFootprint = [&](Array<Vec2> footprint, float bedBottomY, bool pier = false, float rise = 0)
	{
		if (footprint.size() < 3) return;
		if (signedAreaXZ(footprint) < 0.0f)
			footprint.reverse();

		const RectF bounds = boundsOfPolygon(footprint);
		if (bounds.w <= kTerrainClipEpsilon || bounds.h <= kTerrainClipEpsilon)
			return;

		TerrainSubtractionQuad quad;
		quad.footprint = std::move(footprint);
		quad.bounds = bounds;
		quad.bedBottomY = bedBottomY;
		quad.bridgeApproach = approach && !pier;
		quad.greenway = greenway;
		quad.designGrade = quad.bridgeApproach || (edge->designGrade && !edge->useElevation && !edge->tunnel);
		if (quad.designGrade && !quad.bridgeApproach && rise != 0)
		{
			const auto& p = quad.footprint;
			// 輪郭を反転しても両端の断面は (0,3) と (1,2) の組のまま。
			quad.grade = RoadbedGrade::between(p[0], p[0], p[3] - p[0], p[1], p[2] - p[1], rise);
		}
		subtractor.quads << quad;

		const int chunkX0 = Clamp(static_cast<int>(Math::Floor(bounds.x / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		const int chunkX1 = Clamp(static_cast<int>(Math::Floor((bounds.x + bounds.w) / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		const int chunkZ0 = Clamp(static_cast<int>(Math::Floor(bounds.y / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		const int chunkZ1 = Clamp(static_cast<int>(Math::Floor((bounds.y + bounds.h) / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		for (int cz = chunkZ0; cz <= chunkZ1; ++cz)
			for (int cx = chunkX0; cx <= chunkX1; ++cx)
				touchedChunkSet.insert(chunkCoordToKey(Point{ cx, cz }));
	};

	if(edge->useElevation || edge->tunnel)
	{
		for(const auto& object:network.objects())
		{
			if(object.id<0 || object.parentEdgeId!=edgeId || object.type!=RoadObjectType::Pier) continue;
			const Vec3 right=tangentToRight(bezOpt->tangentAt(object.arcPos)),along{-right.z,0,right.x};
			for(const auto& column:PierLayout::columnsOf(*edge,*bezOpt,object))
			{
				const double halfWidth=column.footingHalf+(edge->edgeState==EdgeState::UnderConstruction ? .6 : 0);
				Array<Vec2> footprint;
				for(const Vec2 corner:{Vec2{-1,-1},Vec2{1,-1},Vec2{1,1},Vec2{-1,1}})
				{
					const Vec3 p=column.position+right*corner.x*halfWidth+along*corner.y*halfWidth;
					footprint << Vec2{p.x,p.z};
				}
				// Shallow foundation bed; the simulation heightfield remains unchanged.
				registerSubtractionFootprint(std::move(footprint),static_cast<float>(column.position.y)+100.0f,true);
			}
		}
		if (!approach)
		{
			if (subtractor.quads.isEmpty()) { return none; }
			for (const Key key : touchedChunkSet) { subtractor.touchedChunkKeys << key; }
			return subtractor;
		}
	}

	const CubicBezier& bez = *bezOpt;
	const float startArc = edge->edgeState == EdgeState::UnderConstruction ? 0.0f : Max(0.0f, edge->cutoffA - 0.1f);
	const float endArc = edge->edgeState == EdgeState::UnderConstruction ? bez.totalLength : Min(bez.totalLength, bez.totalLength - edge->cutoffB + 0.1f);
	const float visibleLength = Max(0.0f, endArc - startArc);
	const float step = approach ? 2.f : (edge->designGrade ? 6.f : kRoadTerrainQuadStep);
	const int sampleCount = Max(2, static_cast<int>(Math::Ceil(visibleLength / step)) + 1);

	struct EdgeSample
	{
		Vec2  left;
		Vec2  right;
		float bedBottomY = 0.0f;
	};

	Array<EdgeSample> samples;
	samples.reserve(sampleCount);

	for (int i = 0; i < sampleCount; ++i)
	{
		const float ft = (sampleCount <= 1) ? 0.0f : (i / static_cast<float>(sampleCount - 1));
		const float s = Math::Lerp(startArc, endArc, ft);
		const Vec3 center = bez.positionAt(s);
		const auto range = RoadGeometry::structuralRangeAt(*edge, s / bez.totalLength);
		if (!range.valid) { continue; }

		const Vec3 rightVec3 = tangentToRight(bez.tangentAt(s));
		const Vec2 rightVec{ static_cast<float>(rightVec3.x), static_cast<float>(rightVec3.z) };
		EdgeSample sample;
		sample.left = Vec2{
			static_cast<float>(center.x + rightVec.x * range.left),
			static_cast<float>(center.z + rightVec.y * range.left)
		};
		sample.right = Vec2{
			static_cast<float>(center.x + rightVec.x * range.right),
			static_cast<float>(center.z + rightVec.y * range.right)
		};
		sample.bedBottomY = static_cast<float>(center.y + kRoadSurfaceLift - (edge->edgeState==EdgeState::UnderConstruction ? .25 : kRoadTerrainRelief));
		samples << sample;
	}

	if (samples.size() < 2 && subtractor.quads.isEmpty())
		return none;

	const auto junction = [&](int nodeId)
	{
		const auto* node = network.getNode(nodeId);
		return node && node->attachments.size() >= 3 && edge->designGrade && !edge->useElevation
			&& !edge->tunnel && edge->edgeState != EdgeState::UnderConstruction;
	};
	for (size_t i = 0; i + 1 < samples.size(); ++i)
	{
		Array<Vec2> footprint = {
			samples[i].left,
			samples[i + 1].left,
			samples[i + 1].right,
			samples[i].right,
		};
		const size_t before = subtractor.quads.size();
		registerSubtractionFootprint(std::move(footprint),
			Min(samples[i].bedBottomY, samples[i + 1].bedBottomY), false, samples[i + 1].bedBottomY - samples[i].bedBottomY);
		if (subtractor.quads.size() > before)
		{
			auto& grade = subtractor.quads.back().grade;
			grade.blendFrom = i == 0 && junction(edge->nodeA);
			grade.blendTo = i + 2 == samples.size() && junction(edge->nodeB);
		}
	}

	if (subtractor.quads.isEmpty())
		return none;

	for (const Key key : touchedChunkSet)
		subtractor.touchedChunkKeys << key;
	return subtractor;
}

const WorldRenderer::TerrainBooleanSubtractor* WorldRenderer::getTerrainSubtractor(const RoadNetwork& network, int edgeId)
{
	if (const auto it = m_edgeSubtractorCache.find(edgeId); it != m_edgeSubtractorCache.end()) { return &it->second; }
	auto subtractor = makeTerrainSubtractor(network, edgeId);
	return subtractor ? &m_edgeSubtractorCache.emplace(edgeId, std::move(*subtractor)).first->second : nullptr;
}

Optional<WorldRenderer::TerrainNodeSubtractor> WorldRenderer::makeTerrainNodeSubtractor(
	const RoadNetwork& network, int nodeId)
{
	const RoadNode* node = network.getNode(nodeId);
	if (!node || node->attachments.size() < 2)
		return none;

	if (node->type != NodeType::Intersection && node->type != NodeType::Diverge && node->type != NodeType::Joint)
		return none;

	bool underground=true;
	for (const auto& attachment : node->attachments) { const auto* edge=network.getEdge(attachment.edgeId); underground &= edge && edge->tunnel; }
	if (underground) { return none; }
	const auto layout = JunctionGeometry::build(network, nodeId);
	if (layout.elevated && !layout.groundConnected) { return none; }
	const bool approach = layout.elevated && node->attachments.any([&](const auto& link)
	{
		const auto* road = network.getEdge(link.edgeId);
		return road && RoadEnvironment::bridgeApproach(network, *road);
	});
	// 坑口へ続く地上の継ぎ目では、トンネルの切削が始まる手前にも擁壁が必要。
	// 桁の支持地盤は作らず、地形に露出した切断面だけを閉じる。
	const bool mouth = layout.elevated && layout.groundConnected && node->attachments.any([&](const auto& link)
	{
		const auto* road = network.getEdge(link.edgeId);
		return road && road->tunnel;
	});
	// 一本道の継ぎ目では、両側の舗装が終わる横断面をそのまま路床にも使う。
	// 交差点や急な折れは従来どおり舗装の最低点と地形で切る。
	const auto* joint = [&]() -> const JunctionGeometry::Corner*
	{
		if (layout.repaired || layout.corners.size() != 2 || node->attachments.size() != 2) { return nullptr; }
		for (const auto& arm : node->attachments)
		{
			const auto* road = network.getEdge(arm.edgeId);
			if (!road || !road->usesDesignHeight() || (road->useElevation && !approach) || road->tunnel) { return nullptr; }
		}
		const auto& corner = layout.corners.front();
		if (corner.sections.size() < 2) { return nullptr; }
		const auto& a = corner.sections.front();
		const auto& b = corner.sections.back();
		if (a.outward.dot(b.outward) < .95 || (!approach && Abs(a.position.y - b.position.y) < 1e-6)) { return nullptr; }
		return &corner;
	}();
	// 橋と一本の取付道路を結ぶ場合だけ、地上側の路肩と端部の舗装厚を使う。
	std::shared_ptr<const ApproachSeat> seat;
	if (approach && joint
		&& layout.corners.all([](const JunctionGeometry::Corner& corner)
		{
			return corner.sections.size() >= 2 && corner.sections.front().outward.dot(corner.sections.back().outward) >= .95;
		}))
	{
		for (const auto& arm : node->attachments)
		{
			const auto* road = network.getEdge(arm.edgeId);
			if (!road || !road->designGrade || road->tunnel || road->useElevation || !road->isRoadbedBuilt()) { continue; }
			const auto path = network.getBezier(road->id);
			if (!path || path->totalLength < .1f) { continue; }
			const bool start = road->nodeA == nodeId;
			const float distance = Min(path->totalLength, (start ? road->cutoffA : road->cutoffB) - .1f);
			if (distance < .1f) { continue; }
			const float arc = start ? distance : path->totalLength - distance;
			const Vec3 delta = path->positionAt(arc) - node->position;
			const auto range = RoadGeometry::structuralRangeAt(*road, arc / path->totalLength);
			const double length = delta.xz().length();
			if (!range.valid || length < .1) { continue; }
			const Vec2 land = delta.xz() / length, across{-land.y, land.x};
			double left = start ? -range.right : range.left, right = start ? -range.left : range.right;
			// 取付部で幅員が変わる場合も、隅切りと同じ路肩端を含める。
			for (const auto& corner : layout.corners)
			{
				for (const auto& section : corner.sections)
				{
					double width = 0;
					for (const auto& band : corner.bands) { width = Max(width, JunctionGeometry::bandSpan(section, band).second); }
					const Vec2 offset = (section.position + section.outward * width - node->position).xz();
					left = Min(left, across.dot(offset));
					right = Max(right, across.dot(offset));
				}
			}
			// 橋の側面と地上の路床は厚さが異なる。両端の実際の高さを結び、段を残さない。
			const auto& a = joint->sections.front();
			const auto& b = joint->sections.back();
			const bool first = (a.position - node->position).xz().dot(land) > 0;
			const auto& ground = first ? a : b;
			const auto& bridge = first ? b : a;
			const double groundY = ground.position.y - kRoadTerrainRelief;
			const double bridgeY = bridge.position.y - kApproachThickness;
			const double span = (ground.position - bridge.position).xz().dot(land);
			if (span < .1) { continue; }
			const double slope = (groundY - bridgeY) / span;
			seat = std::make_shared<ApproachSeat>(ApproachSeat{node->position.xz(), land, left, right,
				length, groundY - length * slope, slope});
		}
	}
	TerrainNodeSubtractor subtractor;
	subtractor.nodeId = nodeId;
	std::unordered_set<Key> touchedChunkSet;
	auto registerSubtractionFootprint = [&](Array<Vec2> footprint, float bedBottomY)
	{
		if (footprint.size() < 3) return;
		if (signedAreaXZ(footprint) < 0.0f)
			footprint.reverse();

		const RectF bounds = boundsOfPolygon(footprint);
		if (bounds.w <= kTerrainClipEpsilon || bounds.h <= kTerrainClipEpsilon)
			return;

		TerrainSubtractionQuad quad;
		quad.footprint = std::move(footprint);
		quad.bounds = bounds;
		quad.bedBottomY = bedBottomY;
		// 歩道を含む外周と車道では三角形の分割が異なる。勾配のある交差点で
		// 路盤が舗装を突き抜けないよう、重なる車道の低い側も切り取りに含める。
		quad.designGrade = layout.elevated;
		if (joint && (!approach || seat))
		{
			const auto& a = joint->sections.front();
			const auto& b = joint->sections.back();
			const auto bed = [&](const Vec3& p)
			{
				const bool bridge = seat && (p.xz() - seat->center).dot(seat->land) < 0;
				return static_cast<float>(p.y) - (bridge ? kApproachThickness : kRoadTerrainRelief);
			};
			const float from = bed(a.position), to = bed(b.position);
			quad.bedBottomY = Min(from, to);
			quad.grade = RoadbedGrade::between(quad.footprint.front(), a.position.xz(), a.outward.xz(),
				b.position.xz(), b.outward.xz(), to - from);
		}
		else if (quad.designGrade && !approach)
		{
			for (const auto& triangle : layout.asphalt.indices)
			{
				const auto& a = layout.asphalt.vertices[triangle.i0].pos;
				const auto& b = layout.asphalt.vertices[triangle.i1].pos;
				const auto& c = layout.asphalt.vertices[triangle.i2].pos;
				const float bottom = Min(a.y, Min(b.y, c.y)) - kRoadTerrainRelief;
				if (bottom >= quad.bedBottomY || Max(a.x, Max(b.x, c.x)) < bounds.x || Min(a.x, Min(b.x, c.x)) > bounds.x + bounds.w
					|| Max(a.z, Max(b.z, c.z)) < bounds.y || Min(a.z, Min(b.z, c.z)) > bounds.y + bounds.h) { continue; }
				quad.bedBottomY = bottom;
			}
		}
		quad.bridgeApproach = approach || mouth;
		quad.seat = seat;
		subtractor.quads << quad;

		const int chunkX0 = Clamp(static_cast<int>(Math::Floor(bounds.x / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		const int chunkX1 = Clamp(static_cast<int>(Math::Floor((bounds.x + bounds.w) / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		const int chunkZ0 = Clamp(static_cast<int>(Math::Floor(bounds.y / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		const int chunkZ1 = Clamp(static_cast<int>(Math::Floor((bounds.y + bounds.h) / kChunkSizeF)), 0, WORLD_CHUNKS - 1);
		for (int cz = chunkZ0; cz <= chunkZ1; ++cz)
			for (int cx = chunkX0; cx <= chunkX1; ++cx)
				touchedChunkSet.insert(chunkCoordToKey(Point{ cx, cz }));
	};

	const MeshData footprint = JunctionGeometry::terrainFootprint(layout);
	// Merge only adjacent triangles whose union remains convex. This preserves the
	// concave kerb exactly while avoiding hundreds of repeated cuts in one terrain cell.
	Array<Array<uint32>> pieces;
	for (const auto& triangle : footprint.indices) { pieces << Array<uint32>{ triangle.i0, triangle.i1, triangle.i2 }; }
	for (size_t i = 0; i < pieces.size(); ++i)
	{
		bool merged = true;
		while (merged)
		{
			merged = false;
			for (size_t j = i + 1; j < pieces.size() && !merged; ++j)
			{
				const auto& a = pieces[i];
				const auto& b = pieces[j];
				if (a.size() + b.size() > 18) { continue; }
				for (size_t ia = 0; ia < a.size() && !merged; ++ia)
				{
					for (size_t ib = 0; ib < b.size() && !merged; ++ib)
					{
						if (a[ia] != b[(ib+1)%b.size()] || a[(ia+1)%a.size()] != b[ib]) { continue; }
						Array<uint32> joined;
						for (size_t offset = 1; offset <= a.size(); ++offset) { joined << a[(ia+offset)%a.size()]; }
						for (size_t offset = 2; offset < b.size(); ++offset) { joined << b[(ib+offset)%b.size()]; }
						double sign = 0.0;
						bool convex = true;
						for (size_t k = 0; k < joined.size(); ++k)
						{
							const auto p = footprint.vertices[joined[k]].pos;
							const auto q = footprint.vertices[joined[(k+1)%joined.size()]].pos;
							const auto r = footprint.vertices[joined[(k+2)%joined.size()]].pos;
							const double turn = (q.x-p.x)*(r.z-q.z) - (q.z-p.z)*(r.x-q.x);
							if (Abs(turn) < 1e-6) { continue; }
							if (sign * turn < 0.0) { convex = false; break; }
							sign = turn;
						}
						if (!convex) { continue; }
						pieces[i] = std::move(joined);
						pieces.erase(pieces.begin() + j);
						merged = true;
					}
				}
			}
		}
	}
	for (const auto& piece : pieces)
	{
		Array<Vec2> polygon;
		float floor = Math::InfF;
		for (const uint32 index : piece)
		{
			const auto& position = footprint.vertices[index].pos;
			polygon << Vec2{ position.x, position.z };
			floor = Min(floor, position.y);
		}
		// 接続する地上道路は中心線と路肩で地形に沿う高さが異なる。角の舗装下にも路盤の厚みを取る。
		registerSubtractionFootprint(std::move(polygon), floor - (approach ? kApproachThickness : kRoadTerrainRelief));
	}

	if (subtractor.quads.isEmpty())
		return none;

	for (const Key key : touchedChunkSet)
		subtractor.touchedChunkKeys << key;
	return subtractor;
}

const WorldRenderer::TerrainNodeSubtractor* WorldRenderer::getTerrainNodeSubtractor(const RoadNetwork& network, int nodeId)
{
	if (const auto it = m_nodeSubtractorCache.find(nodeId); it != m_nodeSubtractorCache.end()) { return &it->second; }
	auto subtractor = makeTerrainNodeSubtractor(network, nodeId);
	return subtractor ? &m_nodeSubtractorCache.emplace(nodeId, std::move(*subtractor)).first->second : nullptr;
}

WorldRenderer::TerrainSubtractionQuad WorldRenderer::tunnelCut(const TunnelGeometry::Opening& opening)
{
	TerrainSubtractionQuad cut;
	cut.footprint = opening.footprint;
	cut.bounds = opening.bounds;
	cut.bedBottomY = opening.floor;
	if (!opening.openRise || cut.footprint.size() != 4)
	{
		cut.cutPlanes = opening.planes;
		return cut;
	}
	if (signedAreaXZ(cut.footprint) < 0.f) { cut.footprint.reverse(); }
	const auto& p = cut.footprint;
	cut.designGrade = true;
	cut.grade = RoadbedGrade::between(p[0],p[0],p[3]-p[0],p[1],p[2]-p[1],*opening.openRise);
	return cut;
}

const Array<WorldRenderer::TerrainSubtractionQuad>& WorldRenderer::getChunkSubtractionQuads(
	const RoadNetwork& network, Point chunkCoord)
{
	const Key chunkKey = chunkCoordToKey(chunkCoord);
	if (const auto it = m_chunkSubtractorCache.find(chunkKey); it != m_chunkSubtractorCache.end())
		return it->second;

	const RectF chunkBounds{
		static_cast<float>(chunkCoord.x * CHUNK_SIZE),
		static_cast<float>(chunkCoord.y * CHUNK_SIZE),
		static_cast<float>(CHUNK_SIZE),
		static_cast<float>(CHUNK_SIZE)
	};

	if (!m_chunkSubtractorPrimed)
	{
		primeAllChunkSubtractorCaches(network);
		if (const auto it = m_chunkSubtractorCache.find(chunkKey); it != m_chunkSubtractorCache.end())
			return it->second;
	}

	Array<TerrainSubtractionQuad> assembled;
	for (const auto& opening : m_tunnelOpenings) { if (opening.bounds.intersects(chunkBounds)) { assembled << tunnelCut(opening); } }
	Array<int> edgeContributors;
	for (const auto& entry : m_edgeSubtractorCache)
	{
		const TerrainBooleanSubtractor& subtractor = entry.second;
		bool touchesChunk = false;
		for (const Key key : subtractor.touchedChunkKeys)
		{
			if (key == chunkKey)
			{
				touchesChunk = true;
				break;
			}
		}
		if (!touchesChunk) continue;

		for (const auto& quad : subtractor.quads)
		{
			if (rectIntersects(chunkBounds, quad.bounds))
			{
				assembled << quad;
				if (!edgeContributors.contains(entry.first))
					edgeContributors << entry.first;
			}
		}
	}

	Array<int> nodeContributors;
	for (const auto& entry : m_nodeSubtractorCache)
	{
		const TerrainNodeSubtractor& subtractor = entry.second;
		bool touchesChunk = false;
		for (const Key key : subtractor.touchedChunkKeys)
		{
			if (key == chunkKey)
			{
				touchesChunk = true;
				break;
			}
		}
		if (!touchesChunk) continue;

		for (const auto& quad : subtractor.quads)
		{
			if (rectIntersects(chunkBounds, quad.bounds))
			{
				assembled << quad;
				if (!nodeContributors.contains(entry.first))
					nodeContributors << entry.first;
			}
		}
	}

	if (!assembled.isEmpty())
	{
		DBG_LOG(U"[TerrainBool] chunkSources chunk=({}, {}) quads={} edges={} nodes={}"_fmt(
			chunkCoord.x, chunkCoord.y, assembled.size(),
			formatIntArray(edgeContributors), formatIntArray(nodeContributors)));
	}

	auto [it, inserted] = m_chunkSubtractorCache.emplace(chunkKey, std::move(assembled));
	return it->second;
}

void WorldRenderer::primeAllChunkSubtractorCaches(const RoadNetwork& network)
{
	m_chunkSubtractorCache.clear();

	// 1本・1交差点ごとの形は独立している。まだ無いものだけ並列に求め、登録は道路網の並び順に行う。
	Array<int> edgeIds, nodeIds;
	for (const auto& edge : network.edges()) { if (edge.id >= 0 && !m_edgeSubtractorCache.contains(edge.id)) { edgeIds << edge.id; } }
	for (const auto& node : network.nodes()) { if (node.id >= 0 && !m_nodeSubtractorCache.contains(node.id)) { nodeIds << node.id; } }
	Array<Optional<TerrainBooleanSubtractor>> edgeShapes(edgeIds.size());
	Array<Optional<TerrainNodeSubtractor>> nodeShapes(nodeIds.size());
	constexpr int kBatch = 256;
	const int edgeBatches = (static_cast<int>(edgeIds.size()) + kBatch - 1) / kBatch, nodeBatches = (static_cast<int>(nodeIds.size()) + kBatch - 1) / kBatch;
	ParallelJobs::run(edgeBatches + nodeBatches, [&](int batch)
	{
		const bool isEdge = batch < edgeBatches;
		const size_t first = static_cast<size_t>(isEdge ? batch : batch - edgeBatches) * kBatch;
		const size_t last = Min(first + kBatch, isEdge ? edgeIds.size() : nodeIds.size());
		for (size_t i = first; i < last; ++i)
		{
			if (isEdge) { edgeShapes[i] = makeTerrainSubtractor(network, edgeIds[i]); }
			else { nodeShapes[i] = makeTerrainNodeSubtractor(network, nodeIds[i]); }
		}
	});
	m_edgeSubtractorCache.reserve(m_edgeSubtractorCache.size() + edgeIds.size());
	m_nodeSubtractorCache.reserve(m_nodeSubtractorCache.size() + nodeIds.size());
	for (size_t i = 0; i < edgeIds.size(); ++i) { if (edgeShapes[i]) { m_edgeSubtractorCache.emplace(edgeIds[i], std::move(*edgeShapes[i])); } }
	for (size_t i = 0; i < nodeIds.size(); ++i) { if (nodeShapes[i]) { m_nodeSubtractorCache.emplace(nodeIds[i], std::move(*nodeShapes[i])); } }

	// チャンクごとに載せる形を先に数え上げ、形の複製はチャンク単位で並列に行う。並び順は1件ずつ足した場合と同じになる。
	HashTable<Key, Array<const Array<TerrainSubtractionQuad>*>> sources;
	const auto addToChunks = [&](const auto& cache)
	{
		for (const auto& [id, subtractor] : cache)
		{
			for (const Key key : subtractor.touchedChunkKeys) { sources[key] << &subtractor.quads; }
		}
	};
	addToChunks(m_edgeSubtractorCache);
	addToChunks(m_nodeSubtractorCache);
	for (const auto& [key, quads] : sources) { m_chunkSubtractorCache[key]; }
	Array<std::pair<Array<TerrainSubtractionQuad>*, const Array<const Array<TerrainSubtractionQuad>*>*>> buckets;
	for (const auto& [key, quads] : sources) { buckets.emplace_back(&m_chunkSubtractorCache.at(key), &quads); }
	ParallelJobs::run(static_cast<int>(buckets.size()), [&](int index)
	{
		auto& [bucket, quads] = buckets[index];
		size_t count = 0;
		for (const auto* source : *quads) { count += source->size(); }
		bucket->reserve(count);
		for (const auto* source : *quads) { for (const auto& quad : *source) { *bucket << quad; } }
	});

	for (const auto& opening : m_tunnelOpenings)
	{
		for (int z=Max(0,static_cast<int>(opening.bounds.y/CHUNK_SIZE));z<=Min(WORLD_CHUNKS-1,static_cast<int>(opening.bounds.br().y/CHUNK_SIZE));++z)
			for (int x=Max(0,static_cast<int>(opening.bounds.x/CHUNK_SIZE));x<=Min(WORLD_CHUNKS-1,static_cast<int>(opening.bounds.br().x/CHUNK_SIZE));++x)
				m_chunkSubtractorCache[chunkCoordToKey({x,z})] << tunnelCut(opening);
	}
	m_chunkSubtractorPrimed = true;
}

void WorldRenderer::invalidateTerrainChunkKeys(const std::unordered_set<Key>& chunkKeys, bool rebuildImmediately)
{
	m_regionalTerrain.clear();
	m_transportSitesDirty=true;
	if (chunkKeys.empty()) return;

	for (const Key key : chunkKeys)
	{
		++m_terrainRevisions[key];
		m_buildingMeshCache.erase(key);
		m_chunkSubtractorCache.erase(key);
		if (rebuildImmediately)
		{
			m_meshCache.erase(key);
			m_pendingTerrainRebuildKeys.erase(key);
		}
		else
		{
			m_pendingTerrainRebuildKeys.insert(key);
		}
	}
}

void WorldRenderer::invalidateTerrainForEdges(const RoadNetwork& network, const Array<int>& edgeIds)
{
	std::unordered_set<Key> dirtyChunkKeys;
	std::unordered_set<int> uniqueEdgeIds;
	for (const int edgeId : edgeIds)
	{
		if (edgeId >= 0)
			uniqueEdgeIds.insert(edgeId);
	}

	for (const int edgeId : uniqueEdgeIds)
	{
		if (const auto it = m_edgeSubtractorCache.find(edgeId); it != m_edgeSubtractorCache.end())
		{
			for (const Key key : it->second.touchedChunkKeys)
				dirtyChunkKeys.insert(key);
			m_edgeSubtractorCache.erase(it);
		}

		if (const TerrainBooleanSubtractor* updated = getTerrainSubtractor(network, edgeId))
		{
			for (const Key key : updated->touchedChunkKeys)
				dirtyChunkKeys.insert(key);
		}
	}

	invalidateTerrainChunkKeys(dirtyChunkKeys, true);
}

void WorldRenderer::invalidateTerrainNearDirtyNodes(const RoadNetwork& network, const Array<int>& nodeIds)
{
	std::unordered_set<Key> dirtyChunkKeys;
	std::unordered_set<int> dirtyEdgeIds;
	std::unordered_set<int> uniqueNodeIds;

	for (const int nodeId : nodeIds)
	{
		if (nodeId < 0 || uniqueNodeIds.contains(nodeId)) continue;
		uniqueNodeIds.insert(nodeId);

		const RoadNode* node = network.getNode(nodeId);
		if (!node) continue;

		const auto nodeKeys = chunkKeysAroundPoint(node->position, 96.0f);
		dirtyChunkKeys.insert(nodeKeys.begin(), nodeKeys.end());

		for (const auto& att : node->attachments)
		{
			dirtyEdgeIds.insert(att.edgeId);
			const RoadEdge* edge = network.getEdge(att.edgeId);
			if (!edge) continue;

			const RoadNode* nodeA = network.getNode(edge->nodeA);
			const RoadNode* nodeB = network.getNode(edge->nodeB);
			if (nodeA)
			{
				const auto keys = chunkKeysAroundPoint(nodeA->position, 96.0f);
				dirtyChunkKeys.insert(keys.begin(), keys.end());
			}
			if (nodeB)
			{
				const auto keys = chunkKeysAroundPoint(nodeB->position, 96.0f);
				dirtyChunkKeys.insert(keys.begin(), keys.end());
			}
		}
	}

	for (const int edgeId : dirtyEdgeIds)
		m_edgeSubtractorCache.erase(edgeId);
	for (const int nodeId : uniqueNodeIds)
		m_nodeSubtractorCache.erase(nodeId);

	for (const int edgeId : dirtyEdgeIds)
		(void)getTerrainSubtractor(network, edgeId);
	for (const int nodeId : uniqueNodeIds)
		(void)getTerrainNodeSubtractor(network, nodeId);

	invalidateTerrainChunkKeys(dirtyChunkKeys);
}

void WorldRenderer::invalidateTerrainNearMovedNode(const RoadNetwork& network, int nodeId, Vec3 oldNodePos)
{
	constexpr float InvalidationRadius = 96.0f;

	const RoadNode* node = network.getNode(nodeId);
	if (!node)
	{
		DBG_LOG(U"[TerrainBool] invalidateMoved node={} missing"_fmt(nodeId));
		invalidateTerrainForNode(nodeId);
		return;
	}

	DBG_LOG(U"[TerrainBool] invalidateMoved node={} old=({:.1f}, {:.1f}, {:.1f}) new=({:.1f}, {:.1f}, {:.1f})"_fmt(
		nodeId, oldNodePos.x, oldNodePos.y, oldNodePos.z, node->position.x, node->position.y, node->position.z));

	std::unordered_set<Key> dirtyChunkKeys;
	const auto oldNodeKeys = chunkKeysAroundPoint(oldNodePos, InvalidationRadius);
	dirtyChunkKeys.insert(oldNodeKeys.begin(), oldNodeKeys.end());

	const auto currentNodeKeys = chunkKeysAroundPoint(node->position, InvalidationRadius);
	dirtyChunkKeys.insert(currentNodeKeys.begin(), currentNodeKeys.end());

	std::unordered_set<int> dirtyEdgeIds;
	std::unordered_set<int> dirtyNodeIds;
	dirtyNodeIds.insert(nodeId);
	for (const auto& att : node->attachments)
	{
		dirtyEdgeIds.insert(att.edgeId);

		const RoadEdge* edge = network.getEdge(att.edgeId);
		if (!edge) continue;
		if (edge->nodeA >= 0) dirtyNodeIds.insert(edge->nodeA);
		if (edge->nodeB >= 0) dirtyNodeIds.insert(edge->nodeB);

		if (const RoadNode* nodeA = network.getNode(edge->nodeA))
		{
			const auto keys = chunkKeysAroundPoint(nodeA->position, InvalidationRadius);
			dirtyChunkKeys.insert(keys.begin(), keys.end());
		}
		if (const RoadNode* nodeB = network.getNode(edge->nodeB))
		{
			const auto keys = chunkKeysAroundPoint(nodeB->position, InvalidationRadius);
			dirtyChunkKeys.insert(keys.begin(), keys.end());
		}
	}

	Array<int> expandedEdgeIds;
	for (const int edgeId : dirtyEdgeIds)
		expandedEdgeIds << edgeId;
	Array<int> expandedNodeIds;
	for (const int dirtyNodeId : dirtyNodeIds)
		expandedNodeIds << dirtyNodeId;
	DBG_LOG(U"[TerrainBool] invalidateMoved expandedEdges={} expandedNodes={}"_fmt(
		formatIntArray(expandedEdgeIds), formatIntArray(expandedNodeIds)));

	for (const int edgeId : dirtyEdgeIds)
	{
		if (const auto it = m_edgeSubtractorCache.find(edgeId); it != m_edgeSubtractorCache.end())
		{
			for (const Key key : it->second.touchedChunkKeys)
				dirtyChunkKeys.insert(key);
			m_edgeSubtractorCache.erase(it);
		}
	}
	for (const int dirtyNodeId : dirtyNodeIds)
	{
		if (const auto it = m_nodeSubtractorCache.find(dirtyNodeId); it != m_nodeSubtractorCache.end())
		{
			for (const Key key : it->second.touchedChunkKeys)
				dirtyChunkKeys.insert(key);
			m_nodeSubtractorCache.erase(it);
		}
	}

	DBG_LOG(U"[TerrainBool] invalidateMoved node={} finalDirtyChunks={}"_fmt(
		nodeId, dirtyChunkKeys.size()));
	DBG_LOG(U"[TerrainBool] invalidateMoved finalChunks={}"_fmt(formatChunkKeySet(dirtyChunkKeys)));

	invalidateTerrainChunkKeys(dirtyChunkKeys);
}

void WorldRenderer::invalidateTerrainForNodes(const RoadNetwork& network, const Array<int>& nodeIds)
{
	std::unordered_set<Key> dirtyChunkKeys;
	std::unordered_set<int> uniqueNodeIds;
	for (const int nodeId : nodeIds)
	{
		if (nodeId >= 0)
			uniqueNodeIds.insert(nodeId);
	}

	for (const int nodeId : uniqueNodeIds)
	{
		if (const auto it = m_nodeSubtractorCache.find(nodeId); it != m_nodeSubtractorCache.end())
		{
			for (const Key key : it->second.touchedChunkKeys)
				dirtyChunkKeys.insert(key);
			m_nodeSubtractorCache.erase(it);
		}

		if (const TerrainNodeSubtractor* updated = getTerrainNodeSubtractor(network, nodeId))
		{
			for (const Key key : updated->touchedChunkKeys)
				dirtyChunkKeys.insert(key);
		}
	}

	invalidateTerrainChunkKeys(dirtyChunkKeys);
}

void WorldRenderer::invalidateTerrainForEdge(int edgeId)
{
	if (edgeId < 0) return;

	std::unordered_set<Key> dirtyChunkKeys;
	if (const auto it = m_edgeSubtractorCache.find(edgeId); it != m_edgeSubtractorCache.end())
	{
		for (const Key key : it->second.touchedChunkKeys)
			dirtyChunkKeys.insert(key);
		m_edgeSubtractorCache.erase(it);
	}

	invalidateTerrainChunkKeys(dirtyChunkKeys);
}

void WorldRenderer::invalidateTerrainForNode(int nodeId)
{
	if (nodeId < 0) return;

	std::unordered_set<Key> dirtyChunkKeys;
	if (const auto it = m_nodeSubtractorCache.find(nodeId); it != m_nodeSubtractorCache.end())
	{
		for (const Key key : it->second.touchedChunkKeys)
			dirtyChunkKeys.insert(key);
		m_nodeSubtractorCache.erase(it);
	}

	invalidateTerrainChunkKeys(dirtyChunkKeys);
}

void WorldRenderer::invalidateAllTerrain()
{
	m_regionalTerrain.clear();
	m_backdropSource = MeshData{};
	m_backdropTerrain.clear();
	m_backdropChunks.clear();
	m_transportSitesDirty=true;
	++m_terrainEpoch;
	m_treeCache.clear();
	// Lot trees have the same lifetime as m_buildingMeshCache; preserve both.
	m_treeHeightRanges.clear();
	m_meshCache.clear();
	m_chunkSubtractorCache.clear();
	m_edgeSubtractorCache.clear();
	m_nodeSubtractorCache.clear();
	m_pendingTerrainRebuildKeys.clear();
	m_chunkSubtractorPrimed = false;
}

void WorldRenderer::drawBackdropTerrain(const World& world, const Array<Chunk*>& activeChunks)
{
	Array<Point> chunks;
	for (const auto* chunk : activeChunks) { if (chunk) { chunks << chunk->coord; } }
	chunks.sort_by([](Point a, Point b) { return a.y != b.y ? a.y < b.y : a.x < b.x; });
	if (m_backdropSource.vertices.isEmpty())
	{
		m_backdropSource = RegionalTerrain::build(world);
		m_backdropChunks.clear();
	}
	if (chunks != m_backdropChunks)
	{
		const Stopwatch timer{ StartImmediately::Yes };
		HashSet<Point> excluded;
		for (const auto chunk : chunks) { excluded.emplace(chunk); }
		m_backdropTerrain.clear();
		for (const auto& batch : RegionalTerrain::backdrop(m_backdropSource, excluded))
		{
			if (!batch.data.indices.isEmpty()) { m_backdropTerrain << TerrainMeshBatch{ batch.materialKey, DynamicMesh{ batch.data } }; }
		}
		m_backdropChunks = std::move(chunks);
		DBG_LOG(U"[BackdropTerrain] excluded={} buildMs={:.2f}"_fmt(excluded.size(), timer.msF()));
	}
	const ScopedCustomShader3D shader{ m_terrainShader };
	Graphics3D::SetPSTexture(2, TextureAsset(Asset::CoastSand));
	for (const auto& batch : m_backdropTerrain) { batch.mesh.draw(TextureAsset(TerrainMaterials::texture(batch.materialKey)), TerrainMaterials::color(batch.materialKey)); }
}
