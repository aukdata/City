#include "../gen/GenerationSettings.hpp"
#include "WorldRenderer.hpp"
#include "../sim/ParallelJobs.hpp"
#include "MeshUploadSlices.hpp"
#include "MeshGeometry.hpp"
#include "TerrainSurfaceGeometry.hpp"
#include "LandscapeMaterials.hpp"
#include "ParcelAccessGeometry.hpp"
#include "../world/ParkingLayout.hpp"
#include "../world/HomeDriveway.hpp"
#include "TreeGeometry.hpp"
#include "BuildingLod.hpp"
#include "VegetationProfile.hpp"
#include "TransportLandscape.hpp"
#include "FrontageGeometry.hpp"
#include "ResidentialParcelAccess.hpp"
#include "../gen/ParcelGeometry.hpp"
#include "../road/RoadGeometry.hpp"
#include "../world/ZoneGrid.hpp"
#include "../gen/UrbanParcel.hpp"
#include "../asset/AssetRegistrar.hpp"
#include "../debug/DebugLog.hpp"
#include "RegionalTerrain.hpp"
#include <algorithm>

using namespace TerrainSurfaceGeometry;
using LandscapeMaterials::detailColorForKey;

void WorldRenderer::preloadBuildingModels()
{
	const Stopwatch timer{StartImmediately::Yes};
	TreeInstanceRenderer::preload();
	HashSet<uint32> loaded;
	for (int value = static_cast<int>(BuildingType::Detached); value < static_cast<int>(BuildingType::Count); ++value)
	{
		const auto type = static_cast<BuildingType>(value);
		if (!isObjBuildingType(type)) { continue; }
		for (int sample = 0; sample < 256; ++sample)
		{
			for (const auto& item : buildingModelLayout(type,sample,0))
			{
				const uint32 key = (static_cast<uint32>(type)<<8)|item.variant;
				if (loaded.insert(key).second) { getBuildingModelAsset(type,item.variant); }
			}
		}
	}
	auto cpuAssets = std::make_shared<HashTable<uint32, BuildingCpuAsset>>();
	HashTable<String,Image> proxyTextures;
	for (const auto& [key, asset] : m_buildingModels)
	{
		cpuAssets->emplace(key, BuildingCpuAsset{asset.model.boundingBox(), asset.scale, asset.farGeometry, BuildingLod::proxy(asset.model.boundingBox(),asset.farGeometry,proxyTextures), asset.ownEntrance, asset.model.isEmpty() ? none : asset.frontWall, asset.model.isEmpty() ? BuildingSignage::Mount{} : asset.signage});
	}
	m_cpuBuildingAssets = std::move(cpuAssets);
	DBG_LOG(U"[BuildingPreload] assets={} ms={:.2f}"_fmt(loaded.size(),timer.msF()));
}

using MeshGeometry::appendMeshData;
using MeshGeometry::rotateMeshY;

namespace
{
	/// @brief 景観の面と植栽を独立して収集し、配置だけのジョブでは面を作らない。
	struct LandscapeGeometry
	{
		HashTable<int, MeshData> meshes;
		Array<TreeInstance> trees;
		bool surfaces = true, planting = true;
		size_t excludedTrees = 0;
		MeshData& operator[](int material) { return meshes[material]; }
	};
	/// @brief Axis-aligned bounds of CPU geometry, equal to the uploaded Mesh::boundingBox().
	Box meshDataBounds(const MeshData& mesh)
	{
		if (mesh.vertices.isEmpty()) { return Box{Vec3{}, Vec3{}}; }
		Vec3 lower{Math::Inf, Math::Inf, Math::Inf}, upper{-Math::Inf, -Math::Inf, -Math::Inf};
		for (const auto& vertex : mesh.vertices)
		{
			lower = Vec3{Min<double>(lower.x, vertex.pos.x), Min<double>(lower.y, vertex.pos.y), Min<double>(lower.z, vertex.pos.z)};
			upper = Vec3{Max<double>(upper.x, vertex.pos.x), Max<double>(upper.y, vertex.pos.y), Max<double>(upper.z, vertex.pos.z)};
		}
		return Box{(lower + upper) * .5, upper - lower};
	}
	/// @brief Worker-owned immutable heights and neighboring buildings.
	struct BuildingHeightSnapshot
	{
		const Array<Chunk>& chunks;
		const RiverNetwork* rivers=nullptr; ///< Routed-channel levels captured with the snapshot.
		/// @brief Snapshot equivalent of World::waterSurfaceHeight for dry-access checks.
		double waterSurfaceHeight(double x, double z) const { return rivers ? rivers->waterLevel({x, z}) : 0.0; }
		const Chunk* getChunk(Point coord) const
		{
			for (const auto& chunk : chunks) { if (chunk.coord == coord) { return &chunk; } }
			return nullptr;
		}
		float sampleHeight(float x, float z) const
		{
			const auto* chunk = getChunk({static_cast<int>(Floor(x / CHUNK_SIZE)), static_cast<int>(Floor(z / CHUNK_SIZE))});
			return chunk ? chunk->getHeight(x, z) : 0.0f;
		}
	};
	template<class HeightSource>
	float buildingBaseHeight(const HeightSource& world,const Building& building,float x,float z)
	{
		float height=world.sampleHeight(x,z);
		if (building.type==BuildingType::Parking) { return height; }
		const Vec2 axis{Cos(building.angle),Sin(building.angle)};
		const Vec2 along=axis*(building.frontage()*.5),across=Vec2{-axis.y,axis.x}*(building.depth()*.5);
		for (const int side : {-1,1})
		{
			for (const int end : {-1,1})
			{
				const Vec2 point=Vec2{x,z}+along*side+across*end;
				height=Max(height,world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y)));
			}
		}
		return height+.04f;
	}

	/// @brief 非 OBJ 建物（Box 描画）の高さスケール。buildingHeight() はメートル基準。
	constexpr float kLegacyBoxHeightScale = 1.0f;
	/// @brief モデル TOML に scale が無い場合の既定値
	constexpr float kDefaultModelScale = 1.0f;

	String buildingAssetSubDir(BuildingType type)
	{
		return isResidentialBuildingType(type) ? U"residential" : U"commercial";
	}

	float parseModelScale(const TOMLReader& toml)
	{
		const double s = toml[U"scale"].getOr<double>(
			toml[U"render_scale"].getOr<double>(kDefaultModelScale));
		return static_cast<float>(Max(0.001, s));
	}

	uint32 cellVisualHash(Point chunkCoord, int col, int row, uint32 salt)
	{
		uint32 value = static_cast<uint32>(chunkCoord.x * 73856093)
			^ static_cast<uint32>(chunkCoord.y * 19349663)
			^ static_cast<uint32>(col * 83492791)
			^ static_cast<uint32>(row * 2654435761u)
			^ salt;
		value ^= value >> 16;
		value *= 0x7FEB352Du;
		value ^= value >> 15;
		value *= 0x846CA68Bu;
		value ^= value >> 16;
		return value;
	}

	void appendRotatedBox(MeshData& dst, float cx, float cy, float cz, float sx, float sy, float sz, float angle)
	{
		MeshData box = MeshData::Box(Float3{ cx, cy, cz }, Float3{ sx, sy, sz });
		rotateMeshY(box, cx, cz, angle);
		appendMeshData(dst, box);
	}

	/// @brief 住宅敷地の地表。Yard_PS が舗装と植栽の割合を拡散色のアルファで切り替える。
	constexpr int kGardenYardMaterial = 137;
	constexpr int kPavedYardMaterial = 139;
	/// @brief 田畑のUVに載せる区画番号の数と間隔。間隔は1区画の大きさより十分広い。
	constexpr uint32 kFieldVariants = 32;
	constexpr double kFieldVariantSpan = 1024;
	int landPatchMaterialKey(LandPatchType type, uint64 seed)
	{
		switch (type)
		{
		case LandPatchType::ParcelAsphalt: return 119;
		case LandPatchType::ServiceCourt: return seed%5==0 ? 120 : 119;
		case LandPatchType::CycleParking: return 120;
		case LandPatchType::OpenParking: return 119;
		case LandPatchType::ParcelGravel:  return 120;
		case LandPatchType::FarmTrack: return 120;
		case LandPatchType::IrrigationDitch: return 135;
		case LandPatchType::GardenSoil:    return 122;
		case LandPatchType::Beach:        return 111;
		case LandPatchType::PaddyField:   return 131;
		case LandPatchType::FarmField:    return 130;
		case LandPatchType::Seawall:      return 117;
		default:                    return 100;
		}
	}

	struct LandRoadMask
	{
		RectF bounds;
		Array<Vec2> footprint;
		Polygon shape;
		float roadHeight=0;
		bool facility=false;
		bool greenway=false;
	};

	/// @brief 区画ごとに一度だけ輪郭を作り、外接矩形が重なる道路とのみ交差を調べる。
	bool occupiedByRoad(const Array<Vec2>& outline, const Array<LandRoadMask>& roads)
	{
		const Polygon shape{outline};
		if (!shape) { return true; }
		const RectF bounds = shape.boundingRect();
		return roads.any([&](const LandRoadMask& road)
		{
			return rectIntersects(bounds,road.bounds) && shape.intersects(road.shape);
		});
	}

	/// @brief 道路を除いた岸を水際からの距離で分割し、粗い地形格子の間にも天端の両肩を通す。
	void appendBankSection(MeshData& mesh, const RiverNetwork& rivers, Array<TerrainClipVertex>& piece)
	{
		if (piece.isEmpty()) { return; }
		const auto emit = [&](Array<TerrainClipVertex>& part)
		{
			if (part.size()<3) { return; }
			for (auto& v : part)
			{
				const double bank = v.tex.x;
				if (v.tex.y<=22 || bank<6. || bank>=RiverNetwork::kLeveeOuterToe) { continue; }
				const auto river = rivers.nearest(v.pos.xz());
				if (river.reach<0) { continue; }
				const double fade = Clamp((v.tex.y-22.)/(RiverNetwork::kLeveeOuterToe-22.),0.,1.)
					* Clamp((RiverNetwork::kLeveeOuterToe-bank)/(RiverNetwork::kLeveeOuterToe-RiverNetwork::kLeveeCrestOuter),0.,1.);
				const double surface = river.surface + RiverNetwork::leveeHeightAt(bank) + .04;
				v.pos.y += Max(0.,surface-v.pos.y)*fade;
			}
			appendPolygonAsTriangles(part,mesh.vertices,mesh.indices);
		};
		if (piece.any([](const TerrainClipVertex& v) { return v.tex.y>22; }))
		{
			for (const double boundary : {6.,RiverNetwork::kBenchStart,RiverNetwork::kLeveeInnerToe,
				RiverNetwork::kLeveeCrestInner,RiverNetwork::kLeveeCrestOuter,RiverNetwork::kLeveeOuterToe})
			{
				if (piece.none([&](const TerrainClipVertex& v) { return v.tex.x>boundary; })) { break; }
				if (piece.none([&](const TerrainClipVertex& v) { return v.tex.x<boundary; })) { continue; }
				Array<TerrainClipVertex> inner, outer;
				auto prev=piece.back();
				for (const auto& v : piece)
				{
					if ((prev.tex.x-boundary)*(v.tex.x-boundary)<0)
					{
						const auto cross=lerpClipVertex(prev,v,(boundary-prev.tex.x)/(v.tex.x-prev.tex.x));
						inner << cross;
						outer << cross;
					}
					if (v.tex.x<=boundary) { inner << v; }
					if (v.tex.x>=boundary) { outer << v; }
					prev=v;
				}
				emit(inner);
				piece=std::move(outer);
			}
		}
		emit(piece);
	}

	/// @brief Cache terrain-aligned gravel beds and banks with a smooth fade into grass.
	void appendRiverBanks(LandscapeGeometry& groups, const Chunk& chunk, const RiverNetwork& rivers,
		const Array<LandRoadMask>& masks, size_t roadMaskCount)
	{
		if (!groups.surfaces || rivers.reaches.isEmpty() || chunk.heightMap.isEmpty()) { return; }
		const Vec3 origin = chunk.worldOrigin();
		Grid<bool> candidates(HEIGHT_CELLS, HEIGHT_CELLS, false);
		for (const auto& reach : rivers.reaches)
		{
			const double margin = Max(reach.halfWidth, reach.endHalfWidth)
				+ (RiverNetwork::leveed(reach) ? RiverNetwork::kLeveeOuterToe+8 : 30.);
			const double left = Min(reach.start.x, reach.end.x) - margin, right = Max(reach.start.x, reach.end.x) + margin;
			const double top = Min(reach.start.z, reach.end.z) - margin, bottom = Max(reach.start.z, reach.end.z) + margin;
			if (right < origin.x || left > origin.x + CHUNK_SIZE || bottom < origin.z || top > origin.z + CHUNK_SIZE) { continue; }
			const int firstCol = Clamp(static_cast<int>(Floor((left - origin.x) / kTerrainCellSize)), 0, HEIGHT_CELLS - 1);
			const int lastCol = Clamp(static_cast<int>(Floor((right - origin.x) / kTerrainCellSize)), 0, HEIGHT_CELLS - 1);
			const int firstRow = Clamp(static_cast<int>(Floor((top - origin.z) / kTerrainCellSize)), 0, HEIGHT_CELLS - 1);
			const int lastRow = Clamp(static_cast<int>(Floor((bottom - origin.z) / kTerrainCellSize)), 0, HEIGHT_CELLS - 1);
			for (int row = firstRow; row <= lastRow; ++row) for (int col = firstCol; col <= lastCol; ++col)
			{
				candidates[{col,row}] = true;
			}
		}
		Grid<Float2> banks(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, Float2{1e9f, 0});
		Grid<bool> sampled(HEIGHT_CELLS + 1, HEIGHT_CELLS + 1, false);
		const auto vertexAt = [&](int col, int row)
		{
			const Vec3 position = origin + Vec3{col * kTerrainCellSize, chunk.heightMap[{col,row}] + .006, row * kTerrainCellSize};
			if (!sampled[{col,row}])
			{
				const auto river = rivers.nearest(position.xz());
				if (river.reach >= 0)
				{
					banks[{col,row}] = Float2{static_cast<float>(river.distance - river.halfWidth),
						static_cast<float>(RiverNetwork::leveed(rivers.reaches[river.reach]) ? RiverNetwork::kLeveeOuterToe
						: Clamp(river.halfWidth * .24 + 7, 9.0, 22.0))};
				}
				sampled[{col,row}] = true;
			}
			return TerrainClipVertex{position,banks[{col,row}]};
		};
		for (int row = 0; row < HEIGHT_CELLS; ++row) for (int col = 0; col < HEIGHT_CELLS; ++col)
		{
			if (!candidates[{col,row}]) { continue; }
			const TerrainClipVertex a = vertexAt(col,row), b = vertexAt(col+1,row), c = vertexAt(col,row+1), d = vertexAt(col+1,row+1);
			const RectF bounds{origin.x + col * kTerrainCellSize,origin.z + row * kTerrainCellSize,kTerrainCellSize,kTerrainCellSize};
			Array<const LandRoadMask*> nearbyRoads;
			for (size_t mask = 0; mask < roadMaskCount; ++mask)
			{
				if (rectIntersects(bounds,masks[mask].bounds)) { nearbyRoads << &masks[mask]; }
			}
			for (const Array<TerrainClipVertex>& triangle : {Array<TerrainClipVertex>{a,c,b},Array<TerrainClipVertex>{b,c,d}})
			{
				bool outside = true;
				for (const auto& vertex : triangle) { outside &= vertex.tex.x > vertex.tex.y + 8; }
				if (outside) { continue; }
				Array<Array<TerrainClipVertex>> pieces{triangle};
				for (const auto* road : nearbyRoads)
				{
					Array<Array<TerrainClipVertex>> remainder;
					for (const auto& piece : pieces)
					{
						for (auto& fragment : subtractConvexPolygonXZ(piece,road->footprint)) { remainder << std::move(fragment); }
					}
					pieces = std::move(remainder);
				}
				MeshData& bank = groups[138];
				for (auto& piece : pieces) { appendBankSection(bank,rivers,piece); }
			}
		}
	}

	template<class HeightSource>
	void appendPublicGreen(LandscapeGeometry& groups, const HeightSource& world,
		const LandPatch& patch, const Array<LandRoadMask>& roadMasks);
	template<class HeightSource>
	void appendServiceCourt(LandscapeGeometry& groups,const HeightSource& world,const LandPatch& patch,
		const Array<LandRoadMask>& roadMasks);
	template<class HeightSource>
	void appendParcelLandscape(LandscapeGeometry& groups, const HeightSource& world,
		const Chunk& chunk, const LandPatch& patch, const Array<LandRoadMask>& roadMasks);
	/// @brief 玄関を原点とした敷地の座標系。横軸は駐車する側、奥行きは家の裏側が正。
	struct YardFrame { Vec2 facade, along, inward; };
	template<class HeightSource>
	void appendLandPatchSurface(MeshData& dst, const HeightSource& world, const LandPatch& patch,
		const Array<LandRoadMask>& roadMasks, const Optional<YardFrame>& yard = none)
	{
		if (patch.polygon.size() < 3)
		{
			return;
		}
		const RectF bounds = boundsOfPolygon(patch.polygon);
		Array<const LandRoadMask*> nearbyRoads;
		for (const auto& mask : roadMasks)
		{
			if (rectIntersects(bounds, mask.bounds))
			{
				nearbyRoads << &mask;
			}
		}
		const int materialKey = landPatchMaterialKey(patch.type, patch.materialVariant);
		// Align cultivation rows with the longest plot edge, not with world axes.
		Vec2 rowDirection{1,0};double longest=0;
		for (size_t i=0;i<patch.polygon.size();++i)
		{
			const Vec2 edge=patch.polygon[(i+1)%patch.polygon.size()]-patch.polygon[i];
			if (edge.lengthSq()>longest) { longest=edge.lengthSq();rowDirection=edge.normalized(); }
		}
		const Vec2 rowNormal{-rowDirection.y,rowDirection.x};
		const uint32 fieldVariant=(patch.materialVariant>>3)%kFieldVariants;
		Array<Vec2> outline = patch.polygon;
		UrbanParcel::normalize(outline);
		const Polygon shape{ outline };
		const int minCol = static_cast<int>(Floor(bounds.x / kTerrainCellSize));
		const int maxCol = static_cast<int>(Floor((bounds.x + bounds.w) / kTerrainCellSize));
		const int minRow = static_cast<int>(Floor(bounds.y / kTerrainCellSize));
		const int maxRow = static_cast<int>(Floor((bounds.y + bounds.h) / kTerrainCellSize));
		// Triangulate the parcel first so concave parcel outlines remain valid when clipped.
		for (const auto& triangle : shape.indices())
		{
			const auto& vertices = shape.vertices();
			Array<TerrainClipVertex> source;
			for (const auto index : { triangle.i0, triangle.i1, triangle.i2 })
			{
				const auto& vertex = vertices[index];
				source << TerrainClipVertex{ Vec3{ vertex.x, 0.0, vertex.y }, Float2{ 0, 0 } };
			}
			for (int row = minRow; row <= maxRow; ++row)
			{
				for (int col = minCol; col <= maxCol; ++col)
				{
					const Vec2 a{ col * kTerrainCellSize, row * kTerrainCellSize };
					const Vec2 b = a + Vec2{ kTerrainCellSize, 0 };
					const Vec2 c = a + Vec2{ 0, kTerrainCellSize };
					const Vec2 d = a + Vec2{ kTerrainCellSize, kTerrainCellSize };
					for (const Array<Vec2>& clip : { Array<Vec2>{ a, b, c }, Array<Vec2>{ b, d, c } })
					{
						auto piece = source;
						for (size_t side = 0; side < clip.size() && piece.size() >= 3; ++side)
						{
							piece = clipPolygonByHalfPlaneXZ(piece, clip[side], clip[(side + 1) % clip.size()], true);
						}
						for (auto& vertex : piece)
						{
							vertex.pos.y = world.sampleHeight(static_cast<float>(vertex.pos.x), static_cast<float>(vertex.pos.z)) + patch.elevationOffset;
							vertex.tex = terrainUvAt(vertex.pos, materialKey);
							if (yard)
							{
								const Vec2 local = vertex.pos.xz() - yard->facade;
								vertex.tex = Float2{static_cast<float>(local.dot(yard->along)),static_cast<float>(local.dot(yard->inward))};
							}
							if (materialKey==130 || materialKey==131)
							{
								// 区画ごとの作付けの違いを、行方向の座標に kFieldVariantSpan 単位の区画番号として載せる。
								const Vec2 local=Vec2{vertex.pos.x,vertex.pos.z}-patch.polygon.front();
								vertex.tex=Float2{static_cast<float>(local.dot(rowNormal)+kFieldVariantSpan*(fieldVariant+.5)),static_cast<float>(local.dot(rowDirection))};
							}
						}
						Array<Array<TerrainClipVertex>> pieces{ piece };
						const RectF cellBounds{ a.x, a.y, kTerrainCellSize, kTerrainCellSize };
						for (const auto* road : nearbyRoads)
						{
							if (!rectIntersects(cellBounds, road->bounds))
							{
								continue;
							}
							Array<Array<TerrainClipVertex>> remainder;
							for (const auto& candidate : pieces)
							{
								for (auto& fragment : subtractConvexPolygonXZ(candidate, road->footprint))
								{
									remainder << std::move(fragment);
								}
							}
							pieces = std::move(remainder);
						}
						for (const auto& fragment : pieces)
						{
							appendPolygonAsTriangles(fragment, dst.vertices, dst.indices);
						}
					}
				}
			}
		}
	}

	/// @brief 道路に面する短辺から奥へ車室を並べる。車路の入口だけ外周柵を切る。
	template<class HeightSource>
	void appendParkingStalls(LandscapeGeometry& groups, const HeightSource& world, const LandPatch& patch,
		const Array<LandRoadMask>& roadMasks, const ParkingLayout& layout)
	{
		const Vec2 along = layout.along, across = layout.across, mouth = layout.mouth;
		const double length = layout.length, width = layout.width;
		const int stalls = layout.count;
		const double fenceOffset = width * .5 - .15;
		const float angle = static_cast<float>(std::atan2(along.y, along.x));
		// 曲がり角の歩道や高架施設の保護範囲が隅に触れただけなら、干渉した部材だけを除く。
		// 車路中央が新たな道路で分断されたときは駐車場全体を閉じる。
		const auto outline=layout.outline();
		const RectF bounds=boundsOfPolygon(outline);
		const Polygon shape{outline};
		Array<const LandRoadMask*> overlaps;
		for (const auto& road : roadMasks)
		{
			if (!rectIntersects(bounds,road.bounds) || !shape.intersects(road.shape)) { continue; }
			const Vec2 aisle=mouth+across*layout.aisle;
			if (!layout.direct() && Line{aisle+along*.95,aisle+along*(length-.45)}.intersects(road.shape)) { return; }
			overlaps << &road;
		}
		const auto place = [&](int material, Vec2 position, float lift, float sizeX, float sizeY, float sizeZ)
		{
			if (!overlaps.isEmpty())
			{
				const Vec2 extent=(sizeX>sizeZ ? along : across)*(Max(sizeX,sizeZ)*.5);
				const Line axis{position-extent,position+extent};
				if (overlaps.any([&](const auto* mask){ return axis.intersects(mask->shape); })) { return; }
			}
			appendRotatedBox(groups[material], static_cast<float>(position.x),
				world.sampleHeight(static_cast<float>(position.x), static_cast<float>(position.y)) + lift, static_cast<float>(position.y), sizeX, sizeY, sizeZ, angle);
		};
		const auto fence = [&](Vec2 a, Vec2 b, bool lateral)
		{
			const int count = static_cast<int>(Ceil(a.distanceFrom(b) / 2.5));
			const float span = static_cast<float>(a.distanceFrom(b) / count);
			for (int i = 0; i <= count; ++i)
			{
				place(123, a.lerp(b, static_cast<double>(i) / count), .5f, .085f, 1.f, .085f);
				if (i == count) { break; }
				const Vec2 middle = a.lerp(b, (i + .5) / count);
				for (const float h : { .34f, .9f }) { place(123, middle, h, lateral ? .06f : span, .065f, lateral ? span : .06f); }
			}
		};
		if (layout.sideGate && layout.approach>0)
		{
			// L字の入口から車路を囲う。曲がる内側は車室の手前まで開けておく。
			const Vec2 entry=layout.entranceDirection();
			const Vec2 outer=layout.gate()-along*1.61;
			const Vec2 inner=layout.gate()+along*1.61;
			const double far=layout.approach+width-.12;
			fence(outer+entry*.28,outer+entry*far,true);
			fence(inner+entry*.28,inner+entry*layout.approach,true);
			fence(inner+entry*(layout.approach+.12),mouth+along*.35-entry*fenceOffset,false);
			fence(outer+entry*far,mouth+along*.35+entry*fenceOffset,false);
		}
		else if (layout.approach > 0)
		{
			for (const double side : {-1.,1.})
			{
				const Vec2 curb = layout.gate() + across * (side*1.6);
				fence(curb+along*.3,curb+along*layout.approach,false);
			}
		}
		const Vec2 back = mouth + along * (length - .12);
		fence(back - across * fenceOffset, back + across * fenceOffset, true);
		for (const double side : { -1., 1. })
		{
			const Vec2 outer = across * (side * fenceOffset);
			const Vec2 front = mouth + along * .35;
			fence(front + outer, back + outer, false);
			if (layout.direct()) { continue; }
			if (!layout.hasRow(side)) { continue; }
			if (!(layout.sideGate && layout.approach>0))
			{
				fence(front + outer, front + across * (side * (layout.rowOffset - 2.55)), true);
			}
			for (int i = 0; i <= stalls; ++i)
			{
				const Vec2 line = layout.line(i, side);
				place(102, line, .055f, .11f, .012f, 5.f);
				if (i == stalls) { break; }
				const Vec2 spot = layout.stall(i, side);
				place(123, spot + across * (side * 1.75), .125f, 1.5f, .16f, .16f);
			}
		}
		if (layout.direct())
		{
			for (int i = 0; i < stalls; ++i)
			{
				const Vec2 front = layout.bayMouth(i);
				const Vec2 line = front + along * (length * .5) - across * (layout.pitch * .5);
				place(102, line, .055f, static_cast<float>(length-.5), .012f, .09f);
				if (i+1 == stalls) { place(102, line + across * layout.pitch, .055f, static_cast<float>(length-.5), .012f, .09f); }
				place(123, front + along * (length - (layout.loading ? .36 : .85)), .125f, .16f, .16f, 1.5f);
			}
			return;
		}
		const Vec2 entry=layout.entranceDirection();
		const Vec2 sign = layout.sideGate ? layout.gate()+entry*.6-along*1.60 :
			layout.approach>0 ? layout.gate()+along*.4+across*1.55 : mouth + along * .4 + across * (layout.rowOffset - 2.35);
		BuildingSignage::parking(groups[BuildingSignage::kMaterial], patch.materialVariant,
			Float3{ static_cast<float>(sign.x), world.sampleHeight(static_cast<float>(sign.x), static_cast<float>(sign.y)), static_cast<float>(sign.y) },
			static_cast<float>(Atan2(entry.y,entry.x)));
	}

	/// @brief 駅の駐輪場の上屋・金属ラックと自転車を地形上に配置する。
	template<class HeightSource>
	void appendCycleShelters(LandscapeGeometry& groups, const HeightSource& world, const LandPatch& patch,
		const Array<LandRoadMask>& roads)
	{
		const auto& p=patch.polygon;
		if (p.size()!=4 || occupiedByRoad(p,roads)) { return; }
		const double length=p[3].distanceFrom(p[0]);
		const double frontage=p[0].distanceFrom(p[1]);
		if (length<7. || frontage<4.5) { return; }
		const Vec2 front=(p[0]+p[1])*.5, across=(p[1]-p[0]).normalized(), along=(p[3]-p[0])/length;
		// 丁字路の隅切りから上屋を引いた分だけ入口に舗装を足す。歩道端に沿って切り抜く。
		const auto apron=[&](Vec2 left,Vec2 right,Vec2 out)
		{
			const Vec2 middle=(left+right)*.5;
			const Line approach{middle,middle+out*2.1};
			if (!roads.any([&](const LandRoadMask& road)
				{ return !road.facility && approach.intersects(road.bounds) && approach.intersects(road.shape); })) { return; }
			LandPatch entrance=patch;
			entrance.polygon={left+out*2.1,right+out*2.1,right,left};
			appendLandPatchSurface(groups[120],world,entrance,roads);
		};
		apron(p[0],p[1],-along);
		apron(p[2],p[3],along);
		const float angle=static_cast<float>(Atan2(across.y,across.x));
		const auto ground=[&](Vec2 point){return world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y));};
		const auto box=[&](int material,Vec2 point,double y,double w,double h,double d)
		{
			appendRotatedBox(groups[material],static_cast<float>(point.x),static_cast<float>(y),static_cast<float>(point.y),
				static_cast<float>(w),static_cast<float>(h),static_cast<float>(d),angle);
		};
		const auto bike=[&](Vec2 center,double side,uint32 seed)
		{
			const int paint=(seed&4) ? 108 : ((seed&8) ? 112 : 107);
			// 材質追加による再配置が終わってからメッシュを参照する。
			for (const int key : {115,paint,123}) { groups.meshes.try_emplace(key); }
			auto& tires=groups[115];
			auto& frame=groups[paint];
			auto& chrome=groups[123];
			FrontageGeometry::bicycle(tires,frame,chrome,center,across*side,ground(center)+.055,seed,
				[&](bool metal,Vec2 point,double y,double w,double h,double d){ box(metal ? 123 : 115,point,y,w,h,d); });
		};
		const int spans=Max(1,static_cast<int>(Round((length-2.)/3.6)));
		const double pitch=(length-2.)/spans;
		for (const double side : {-1.,1.})
		{
			// 狭い帯は駅ビル側を全て通路にする。上屋の端を敷地境界から離す。
			if (frontage<7.5 && side<0) { continue; }
			const Vec2 row=front+across*(side*(frontage*.5-1.34))+along*1.5;
			const double roof=Max(ground(row),ground(row+along*(length-2.)))+2.49;
			box(102,row-across*(side*1.26)+along*((length-2.)*.5),ground(row)+.065,.08,.015,length-2.);
			for (int n=0;n<=spans;++n)
			{
				const Vec2 at=row+along*(n*pitch), post=at+across*(side*1.06);
				const double base=ground(post);
				box(115,post,(base+roof)*.5,.11,roof-base,.11);
				box(123,at,roof-.11,2.39,.13,.085);
				if (n==spans) { break; }
				const Vec2 mid=at+along*(pitch*.5);
				box(108,mid,roof,2.45,.08,pitch);
				for (int k=0;k<4;++k) { box(117,at+along*(k*pitch*.25),roof+.05,2.45,.045,.045); }
				box(116,mid-across*(side*1.2),roof-.015,.10,.16,pitch);
				box(123,mid+across*(side*.53),ground(mid)+.19,.12,.24,pitch);
				const int slots=Max(1,static_cast<int>(pitch/.61));
				for (int j=0;j<slots;++j)
				{
					const uint32 seed=cellVisualHash({n,j},n,j,patch.materialVariant^(side>0?513u:117u));
					if ((seed%10)<3) { continue; }
					bike(at+along*(pitch*((j+.5)/slots)),side,seed);
				}
			}
		}
	}

	/// @brief まわり 50m に店や事務所がほとんどない店か。駐車場を構える郊外の沿道店とみなす。
	bool isRoadsideShop(const BuildingHeightSnapshot& world, const Chunk& chunk, int col, int row)
	{
		constexpr int kReach = 3, kMostNeighbors = 3;
		int neighbors = 0;
		for (int dz = -kReach; dz <= kReach; ++dz) for (int dx = -kReach; dx <= kReach; ++dx)
		{
			const int x = col + dx, z = row + dz;
			const Point offset{ x < 0 ? -1 : x >= ZONE_CELLS ? 1 : 0, z < 0 ? -1 : z >= ZONE_CELLS ? 1 : 0 };
			const Chunk* owner = offset == Point{ 0, 0 } ? &chunk : world.getChunk(chunk.coord + offset);
			if (!owner || (dx == 0 && dz == 0)) { continue; }
			const BuildingType type = owner->buildingGrid[{ x - offset.x * ZONE_CELLS, z - offset.y * ZONE_CELLS }].type;
			neighbors += type == BuildingType::NarrowShop || type == BuildingType::Shop || type == BuildingType::Office || type == BuildingType::OfficeTower;
		}
		return neighbors <= kMostNeighbors;
	}

	template<class HeightSource>
	void appendLandPatchMesh(LandscapeGeometry& groups, const HeightSource& world, const Chunk& chunk, const LandPatch& patch,
		const Array<LandRoadMask>& roadMasks)
	{
		const bool drawSurface = (patch.type == LandPatchType::FarmField
			|| patch.type == LandPatchType::PaddyField
			|| patch.type == LandPatchType::FarmTrack || patch.type == LandPatchType::IrrigationDitch
			|| patch.type == LandPatchType::Seawall || patch.type == LandPatchType::ParcelAsphalt
			|| patch.type == LandPatchType::ParcelGravel || patch.type == LandPatchType::GardenSoil || patch.type == LandPatchType::OpenParking
			|| patch.type == LandPatchType::CycleParking || patch.type==LandPatchType::ServiceCourt);
		if (groups.surfaces && drawSurface)
		{
			int materialKey = landPatchMaterialKey(patch.type, patch.materialVariant);
			Optional<YardFrame> yard;
			if (patch.sourceParcelKey >= 0 && (patch.type == LandPatchType::ParcelGravel || patch.type == LandPatchType::GardenSoil))
			{
				// 住宅の敷地は茶色い裸地ではなく、駐車場の舗装・砂利と庭木・芝がまだらに混じる。
				const int col = static_cast<int>(patch.sourceParcelKey & 255), row = static_cast<int>((patch.sourceParcelKey >> 8) & 255);
				if (col < ZONE_CELLS && row < ZONE_CELLS && isResidentialBuildingType(chunk.buildingGrid[{ col, row }].type))
				{
					materialKey = patch.type == LandPatchType::GardenSoil ? kGardenYardMaterial : kPavedYardMaterial;
					const auto& house = chunk.buildingGrid[{col,row}];
					const Vec2 center = chunk.worldOrigin().xz() + Vec2{(col+.5)*16 + house.offsetX, (row+.5)*16 + house.offsetZ};
					const Vec2 inward{-Sin(house.angle), Cos(house.angle)};
					const double side = (patch.materialVariant & 1u) ? 1. : -1.;
					yard = YardFrame{center - inward * (buildingFootprintXZ(house.type)*.5), Vec2{inward.y,-inward.x}*side, inward};
				}
			}
			appendLandPatchSurface(groups[materialKey], world, patch, roadMasks, yard);
			if (patch.type==LandPatchType::CycleParking) { appendCycleShelters(groups,world,patch,roadMasks); }
			if (const auto layout = ParkingLayout::from(chunk, patch)) { appendParkingStalls(groups, world, patch, roadMasks, *layout); }
		}
		const RectF bounds = boundsOfPolygon(patch.polygon);
		const float cx = static_cast<float>(bounds.x + bounds.w * 0.5);
		const float cz = static_cast<float>(bounds.y + bounds.h * 0.5);
		const float baseY = static_cast<float>(world.sampleHeight(cx, cz)) + patch.elevationOffset;

		if (patch.type==LandPatchType::ServiceCourt) { appendServiceCourt(groups,world,patch,roadMasks); }
		if (groups.planting && patch.type==LandPatchType::GardenSoil && patch.sourceParcelKey<0 && patch.polygon.size()>=3)
		{
			appendPublicGreen(groups,world,patch,roadMasks);
		}
		if (patch.sourceParcelKey >= 0 && patch.polygon.size() >= 3
			&& (groups.surfaces || patch.type == LandPatchType::GardenSoil || patch.type == LandPatchType::ParcelGravel
				|| patch.type == LandPatchType::ParcelAsphalt))
		{
			appendParcelLandscape(groups, world, chunk, patch, roadMasks);
		}

		if (!groups.surfaces) { return; }

		if (patch.type == LandPatchType::FarmField || patch.type == LandPatchType::PaddyField)
		{
			// Leave a four-metre entrance in the bank facing the cultivation track.
			Array<Line> banks;
			for (size_t side=0;side<patch.polygon.size();++side)
			{
				const Vec2 a=patch.polygon[side],b=patch.polygon[(side+1)%patch.polygon.size()];
				if ((patch.materialVariant & 0x80000000u)!=0 && Abs(a.x-b.x)<.01 && Abs(a.x-bounds.x)<.01)
				{
					const Vec2 direction=(b-a).normalized(),middle=(a+b)*.5;
					banks << Line{a,middle-direction*2.0} << Line{middle+direction*2.0,b};
				}
				else { banks << Line{a,b}; }
			}
			for (const auto& bankLine : banks)
			{
				const Vec2 a=bankLine.begin,b=bankLine.end;
				const double length = a.distanceFrom(b);
				const int pieces = Max(1,static_cast<int>(Ceil(length/8)));
				for (int piece = 0; piece < pieces; ++piece)
				{
					const Vec2 point = a.lerp(b,(piece+.5)/pieces);
					const bool touchesRoad = std::any_of(roadMasks.begin(),roadMasks.end(),[&](const LandRoadMask& road)
					{ return road.bounds.stretched(5).contains(point) && Circle{point,length/pieces*.5+.4}.intersects(road.shape); });
					if (touchesRoad) { continue; }
					const Vec2 start=a.lerp(b,static_cast<double>(piece)/pieces),end=a.lerp(b,static_cast<double>(piece+1)/pieces);
					const Vec2 normal=Vec2{-(b-a).y,(b-a).x}.normalized();
					MeshData bank;
					for (const Vec2 p : {start,end}) for (const auto cross : {Vec2{-.48,.01},Vec2{-.20,.20},Vec2{.20,.20},Vec2{.48,.01}})
					{
						const Vec2 at=p+normal*cross.x;
						bank.vertices << Vertex3D{Float3{static_cast<float>(at.x),world.sampleHeight(static_cast<float>(at.x),static_cast<float>(at.y))+static_cast<float>(cross.y),static_cast<float>(at.y)},Float3{0,1,0},Float2{at*.5}};
					}
					for (uint32 face=0;face<3;++face) { bank.indices << TriangleIndex32{face,face+1,face+4} << TriangleIndex32{face+1,face+5,face+4}; }
					bank.computeNormals();appendMeshData(groups[127],bank);
				}
			}
		}
		if (patch.type == LandPatchType::IrrigationDitch)
		{
			// Concrete lips along both long sides; the strip may be rotated to follow the field grid.
			if (patch.polygon.size()==4)
			{
				const auto& q=patch.polygon;
				const bool firstLong=q[0].distanceFromSq(q[1])>=q[1].distanceFromSq(q[2]);
				const Vec2 a=firstLong ? q[0] : q[1],b=firstLong ? q[1] : q[2],c=firstLong ? q[2] : q[3],d=firstLong ? q[3] : q[0];
				const Vec2 inwardAB=(d-a).normalized()*.12,inwardCD=(b-c).normalized()*.12;
				for (const auto& [p0,p1,inward] : {std::tuple{a,b,inwardAB},std::tuple{c,d,inwardCD}})
				{
					LandPatch lip=patch;
					lip.polygon={p0,p1,p1+inward,p0+inward};
					lip.elevationOffset=.22f;
					appendLandPatchSurface(groups[117],world,lip,roadMasks);
				}
			}
		}
		if (patch.type == LandPatchType::Seawall)
		{
			appendRotatedBox(groups[117], cx, baseY + 0.70f, cz,
				static_cast<float>(Max(2.4, bounds.w * 1.02)), 1.40f,
				static_cast<float>(Max(1.8, bounds.h * 0.52)), 0.0f);
		}
	}

	void appendGableRoof(MeshData& dst, float cx, float baseY, float cz,
	                     float sx, float depth, float roofH, float angle, bool ridgeAlongX)
	{
		const float hx = sx * 0.5f;
		const float hz = depth * 0.5f;
		const float ridgeX = ridgeAlongX ? hx : 0.0f;
		const float ridgeZ = ridgeAlongX ? 0.0f : hz;
		Array<Float3> local;
		if (ridgeAlongX)
		{
			local = {
				Float3{ -hx, baseY, -hz }, Float3{ hx, baseY, -hz }, Float3{ hx, baseY, hz }, Float3{ -hx, baseY, hz },
				Float3{ -ridgeX, baseY + roofH, 0.0f }, Float3{ ridgeX, baseY + roofH, 0.0f }
			};
		}
		else
		{
			local = {
				Float3{ -hx, baseY, -hz }, Float3{ hx, baseY, -hz }, Float3{ hx, baseY, hz }, Float3{ -hx, baseY, hz },
				Float3{ 0.0f, baseY + roofH, -ridgeZ }, Float3{ 0.0f, baseY + roofH, ridgeZ }
			};
		}

		MeshData md;
		const float cosA = Math::Cos(angle);
		const float sinA = Math::Sin(angle);
		for (const Float3& p : local)
		{
			const float x = ridgeAlongX ? p.x : p.x;
			const float z = p.z;
			Vertex3D v;
			v.pos = Float3{ cx + x * cosA - z * sinA, p.y, cz + x * sinA + z * cosA };
			v.normal = Float3{ 0.0f, 1.0f, 0.0f };
			v.tex = Float2{ 0.0f, 0.0f };
			md.vertices << v;
		}
		md.indices << TriangleIndex32{ 0, 1, 4 };
		md.indices << TriangleIndex32{ 1, 5, 4 };
		md.indices << TriangleIndex32{ 1, 2, 5 };
		md.indices << TriangleIndex32{ 2, 3, 5 };
		md.indices << TriangleIndex32{ 3, 4, 5 };
		md.indices << TriangleIndex32{ 3, 0, 4 };
		appendMeshData(dst, md);
	}

	/// @brief 狭小住宅の2戸の前に、駐車と玄関アプローチのコンクリート土間を敷く。
	void appendUrbanHouseApron(LandscapeGeometry& groups, float baseY, const Building& building, float cx, float cz)
	{
		const float footprint = buildingFootprintXZ(building.type);
		const float lz = (FrontageGeometry::kPairedApronDepth - footprint) * 0.5f;
		appendRotatedBox(groups[100], cx - lz * Math::Sin(building.angle),
			baseY + FrontageGeometry::kPairedApronTop - FrontageGeometry::kPairedApronThickness * .5f, cz + lz * Math::Cos(building.angle),
			footprint - 0.2f, FrontageGeometry::kPairedApronThickness, FrontageGeometry::kPairedApronDepth, building.angle);
	}

	float targetBuildingModelFootprint(BuildingType type)
	{
		return buildingFootprintXZ(type);
	}

	/// @brief 模型を敷地の向きへ回す角度。OBJ の読み込みは左手系へ直すため Z を反転するので、
	/// 正面 -Z の模型は半回転させて道路へ向ける。
	double buildingModelYaw(double angle)
	{
		return Math::Pi - angle;
	}

	/// @brief 屋上の作業可能な範囲。塔屋の中心は OBJ の X を反転した座標（正面は -Z）。
	struct FlatRoof
	{
		Vec2 tower;
		bool compact=false;
	};

	/// @brief 同じ塔屋を使う原型とその反転・幅違いだけに設置。勾配屋根・既設機器のある型は除く。
	Optional<FlatRoof> flatRoof(BuildingType type,uint8 variant)
	{
		if (type==BuildingType::MidApartment || type==BuildingType::HighApartment)
		{
			if (InRange(variant,uint8{6},uint8{9})) { return FlatRoof{{1.46,-.67}}; }
			if (variant==15) { return FlatRoof{{-1.71,.05}}; }
		}
		if (type==BuildingType::Shop || type==BuildingType::NarrowShop)
		{
			if (variant==0 || variant==1) { return FlatRoof{{1.55,-.14}}; }
			if (variant==8 || variant==9) { return FlatRoof{{-.83,-.15},true}; }
		}
		if (type==BuildingType::Office)
		{
			if (variant==1 || variant==3) { return FlatRoof{{variant==1 ? -2.09 : 2.09,0}}; }
			if (variant==7 || variant==9) { return FlatRoof{{.77,.06},true}; }
			if (variant==10) { return FlatRoof{{-.83,-.16},true}; }
		}
		return none;
	}

	/// @brief 陸屋根の給水、空調、共同受信設備。屋根面はこれらの模型の最高点から2.78m下。
	void appendRoofEquipment(LandscapeGeometry& groups,const FlatRoof& roof,Float3 origin,Float3 scale,
		double top,float angle,uint32 seed)
	{
		const double deck=top-2.78;
		const double c=Cos(angle),s=Sin(angle);
		const auto location=[&](double x,double y,double z)
		{
			return Vec3{origin.x+x*scale.x*c-z*scale.z*s,origin.y+(deck+y)*scale.y,origin.z+x*scale.x*s+z*scale.z*c};
		};
		// 棟ごとの描画は増やさず、近景だけを地表の材質別バッチにまとめる。
		const auto batch=[&](int key) -> MeshData& { return groups[TreeGeometry::materialKey(key,{origin.x,origin.z})]; };
		constexpr int kSteel=108,kLight=141,kDark=115;
		const auto box=[&](int material,double x,double y,double z,double w,double h,double d)
		{
			const Float3 p{location(x,y,z)};
			appendRotatedBox(batch(material),p.x,p.y,p.z,static_cast<float>(w*scale.x),
				static_cast<float>(h*scale.y),static_cast<float>(d*scale.z),angle);
		};
		const auto drum=[&](int material,double x,double y,double z,double radius,double height)
		{
			MeshData part=MeshData::Cylinder(Float3{location(x,y,z)},radius*Min(scale.x,scale.z),height*scale.y,16);
			appendMeshData(batch(material),part);
		};
		const double x=roof.tower.x,z=roof.tower.y;
		const uint32 style=(seed>>6)%7;
		// 高置水槽。塔屋に架台を渡し、補強帯・点検口と給水管を取り付ける。
		if (!roof.compact && style<2)
		{
			for (const double sign : {-1.,1.}) { box(kSteel,x+sign*.64,2.84,z,.18,.41,1.87); }
			drum(style==0 ? kLight : kSteel,x,3.86,z,.91,1.68);
			for (const double y : {3.07,3.86,4.66}) { drum(kDark,x,y,z,.934,.052); }
			drum(kSteel,x,4.76,z,.27,.15);
			box(kSteel,x-1.17,3.36,z,.12,1.33,.12);
			box(kSteel,x-.99,3.98,z,.46,.12,.12);
		}
		// 共同アンテナは隣棟でも受信方向をそろえる。塔屋の角に支持金物を置く。
		if (style==1 || style==3 || style==5)
		{
			const double base=x+(roof.compact ? .64 : 1.15);
			const Vec3 head=location(base,5.63,z+.60);
			box(kSteel,base,2.86,z+.60,.38,.39,.38);
			TreeGeometry::branch(batch(kDark),location(base,2.91,z+.60),head,.067);
			const auto rod=[&](double dx,double dy,double length,double width)
			{
				appendMeshData(batch(kSteel),MeshData::Box(Float3{head+Vec3{dx,dy,0}},Float3{length,.037,width}));
			};
			rod(.22,0,1.86,.042);
			for (int i=0;i<8;++i) { rod(-.60+i*.235,.024,.036,i ? .57 : .82); }
		}
		if (style==1 || style==6) { return; }
		// 室外機は排気口を上向きに並べ、二本の基礎の間を配管が通る。
		const int count=(roof.compact ? 1 : 2)+static_cast<int>((seed>>17)%(roof.compact ? 2 : 3));
		const double mid=roof.compact ? 0. : x<0 ? 1.68 : -1.55;
		const double row=roof.compact ? 2.98 : 3.32;
		// 屋上広告の反対側に寄せ、塔屋側へ配管を折り返す。
		box(kSteel,mid,.10,(row+z)*.5,.19,.17,row-z);
		if (!roof.compact) { box(kSteel,(mid+x)*.5,.10,z,Abs(mid-x),.17,.19); }
		for (const double sign : {-1.,1.}) { box(kSteel,mid,.085,row+sign*.34,count*1.26,.29,.17); }
		box(kDark,mid,.12,row,count*1.22,.18,.18);
		for (int i=0;i<count;++i)
		{
			const double u=mid+(i-(count-1)*.5)*1.26;
			const double h=(style==4 ? 1.45 : .86);
			box(kLight,u,.22+h*.5,row,1.06,h,.9);
			drum(kDark,u,.24+h,row,.352,.055);
			drum(kSteel,u,.275+h,row,.092,.04);
			for (double side : {-1.,1.}) { box(kSteel,u,.22+h*.55,row+side*.456,.87,h*.65,.026); }
		}
	}

	/// @brief school_001 の敷地に合わせた校門、運動場、体育館と校舎の近景。正面は -Z、体育館は -X 側。
	void appendSchoolGrounds(LandscapeGeometry& groups, Float3 origin, Float3 scale, float angle, uint32 seed)
	{
		const Vec2 side{Cos(angle), Sin(angle)}, rear{-side.y, side.x};
		const Vec2 center{origin.x, origin.z};
		constexpr int kWall = 145, kSteel = 142, kDark = 123, kPane = 135, kWhite = 141, kGreen = 132;
		const auto box = [&](int material, double x, double y, double z, double w, double h, double d)
		{
			const Vec2 pos = center + side * (scale.x * x) + rear * (scale.z * z);
			appendRotatedBox(groups[TreeGeometry::materialKey(material, center)], static_cast<float>(pos.x),
				static_cast<float>(origin.y + y * scale.y), static_cast<float>(pos.y),
				static_cast<float>(w * scale.x), static_cast<float>(h * scale.y), static_cast<float>(d * scale.z), angle);
		};

		// 既設の車止めの外側に門柱を置き、引き戸は塀側に引いて中央を開ける。
		for (double sign : {-1., 1.})
		{
			box(kWall, sign * 3.96, 1.03, -24.4, .7, 2.05, .74);
			box(kDark, sign * 3.96, 2.09, -24.4, .81, .12, .83);
			box(kDark, sign * 3.96, 1.37, -24.79, .29, .85, .065);
			box(kWall, sign * 14, .34, -24.4, 19.55, .66, .26);
			for (int i = 0; i <= 10; ++i) { box(kDark, sign * (4.3 + i * 1.94), 1.17, -24.4, .068, 1.06, .068); }
			for (double y : {.82, 1.21, 1.67}) { box(kDark, sign * 14, y, -24.4, 19.45, .067, .067); }
			for (int i = 0; i < 16; ++i) { box(kDark, sign * (3.96 + i * .22), .9, -23.94, .062, 1.6, .07); }
			box(kDark, sign * 5.61, 1.69, -23.94, 3.4, .09, .09);
		}
		box(kWall, 0, .71, 24., 48, 1.4, .16);

		// 既設のゴールを結ぶミニコート。防球ネットはゴール裏に限り、校門から校舎へ抜ける通路を残す。
		for (double x : {-3., 6., 15.}) { box(kWhite, x, .069, -13.5, .095, .018, 9.6); }
		for (double z : {-18.3, -8.7}) { box(kWhite, 6., .069, z, 18.1, .018, .095); }
		for (double x : {-5.9, 17.9})
		{
			for (int i = 0; i <= 24; ++i)
			{
				const bool pole = i % 8 == 0;
				const double thickness = pole ? .126 : .018;
				box(pole ? kDark : kGreen, x, 3.11, -19.5 + .5 * i, thickness, 6.12, thickness);
			}
			for (int i = 0; i <= 12; ++i)
			{
				const double thickness = i == 12 ? .068 : .018;
				box(kGreen, x, .16 + .5 * i, -13.5, thickness, thickness, 12.);
			}
		}

		// 体育館の高窓、出入口と折板屋根。長辺の採光窓は柱の間に納める。
		const int trim = (seed & 1u) ? kGreen : kSteel;
		for (double x : {-23.03, -8.97})
		{
			for (int i = 0; i < 6; ++i)
			{
				const double z = -14.7 + i * 3.47;
				box(kPane, x, 5.86, z, .094, 1.74, 2.77);
				box(kWhite, x, 5.86, z, .14, 1.75, .075);
				box(trim, x, 4.93, z, .25, .16, 2.98);
			}
		}
		for (double x : {-20.8, -17.6, -14.4, -11.2}) { box(kPane, x, 5.87, -16.55, 2.71, 1.73, .11); }
		box(kPane, -16., 1.34, -16.57, 4.5, 2.63, .16);
		box(trim, -16., 2.81, -17.23, 5.7, .22, 1.65);
		for (int i = 0; i < 13; ++i) { box(kSteel, -23.2 + i * 1.2, 8.77, -6., .065, .088, 21.94); }

		// 校舎の昇降口と屋上の立ち上がり。階段室と室外機の位置は校舎ごとに振り分ける。
		box(kPane, -5., 1.48, 7.31, 5.95, 2.89, .26);
		box(kWall, -5., 3.04, 6.41, 6.8, .28, 2.4);
		for (double x : {-7.97, -2.03}) { box(kWall, x, 1.51, 5.62, .26, 2.95, .26); }
		for (double z : {7.65, 20.35}) { box(kWall, 0, 11.26, z, 42., .51, .21); }
		for (double x : {-20.89, 20.89}) { box(kWall, x, 11.26, 14., .21, .51, 12.62); }
		const double stair = (seed & 2u) ? 14. : -14.;
		box(kWall, stair, 12.47, 16., 5.4, 2.89, 4.4);
		box(trim, stair, 13.98, 16., 5.8, .2, 4.8);
		box(kDark, stair, 12.15, 13.76, 1.18, 2.19, .11);
		box(kSteel, 0, 11.19, 16., Abs(stair) * 2., .24, .29);
		for (int i = 0; i < 4; ++i)
		{
			const double x = -stair - 2.85 + 1.9 * i;
			box(kWhite, x, 11.61, 16., 1.43, 1.2, 1.28);
			box(kPane, x, 12.22, 16., .92, .046, .92);
			box(kSteel, x, 11.67, 15.35, 1.18, .64, .054);
		}
	}

	float targetBuildingModelHeight(BuildingType type)
	{
		// 2階建て住宅の階高と屋根を保つ。シミュレーション上の収容人数は変更しない。
		constexpr float kDetachedModelHeightLimit = 8.5f;
		if (type == BuildingType::Detached)
		{
			return kDetachedModelHeightLimit;
		}
		if (type == BuildingType::PublicFacility)
		{
			constexpr float kCivicModelHeightLimit = 15.0f;
			return kCivicModelHeightLimit;
		}
		if (type == BuildingType::Parking)
		{
			constexpr float kParkingModelHeightLimit = 4.5f;
			return kParkingModelHeightLimit;
		}
		if (type == BuildingType::Office) { return 64.0f; }
		if (type == BuildingType::Factory) { return 10.0f; }
		if (type == BuildingType::Shop) { return 36.0f; }
		return Max(1.0f, buildingHeight(type));
	}

	float normalizedObjScale(BuildingType type, const Box& localBounds, float assetScale)
	{
		float scale = assetScale;
		const float localFootprint = static_cast<float>(Max(localBounds.size.x, localBounds.size.z));
		if (localFootprint > 0.001f)
		{
			const float currentFootprint = localFootprint * scale;
			const float targetFootprint = targetBuildingModelFootprint(type);
			// 住宅も敷地幅まで拡大し、隣家との間が広すぎる疎な街並みにしない。
			if (currentFootprint > targetFootprint || type == BuildingType::Office || type == BuildingType::Shop
				|| type == BuildingType::MidApartment || type == BuildingType::HighApartment
				|| type == BuildingType::Detached || type == BuildingType::LowApartment || type == BuildingType::Factory)
			{
				scale *= targetFootprint / currentFootprint;
			}
		}

		const float localHeight = static_cast<float>(localBounds.size.y);
		if (localHeight > 0.001f)
		{
			const float currentHeight = localHeight * scale;
			const float targetHeight = targetBuildingModelHeight(type);
			if (currentHeight > targetHeight)
			{
				scale *= targetHeight / currentHeight;
			}
		}
		return scale;
	}

	/// @brief モデル座標の間口・高さ・奥行の倍率。狭い棟は間口を敷地の半分に縮め、奥行は敷地いっぱいまで伸ばす。
	Float3 buildingInstanceScale(BuildingType type, const Box& localBounds, float assetScale, bool narrow)
	{
		const float scale = normalizedObjScale(type, localBounds, assetScale);
		// 高さの制限で間口まで縮むと、配置上は隣接する店の間に空地が生じる。
		// 敷地内で間口と奥行を独立に合わせ、路面店の階高を保つ。
		if (!narrow && (type == BuildingType::Shop || type == BuildingType::Office || type == BuildingType::NarrowShop)
			&& localBounds.size.x > .001 && localBounds.size.z > .001)
		{
			const float width = buildingFootprintXZ(type);
			return Float3{width / static_cast<float>(localBounds.size.x),
				type == BuildingType::NarrowShop ? assetScale : scale, width / static_cast<float>(localBounds.size.z)};
		}
		if (!narrow || localBounds.size.x <= 0.001 || localBounds.size.z <= 0.001) { return Float3::All(scale); }
		if (type == BuildingType::UrbanHousePair)
		{
			// 狭小住宅の模型は実寸で作ってあるので、高さは変えずに間口と奥行だけを敷地へ合わせる。
			return Float3{ pairedBuildingFrontage(type) / static_cast<float>(localBounds.size.x), assetScale,
				(buildingFootprintXZ(type) - kUrbanHouseApronDepth) / static_cast<float>(localBounds.size.z) };
		}
		return Float3{ pairedBuildingFrontage(type) / static_cast<float>(localBounds.size.x),
			scale * GenerationSettings::get().buildings_pairedHeightRatio,
			buildingFootprintXZ(type) / static_cast<float>(localBounds.size.z) };
	}

	/// @brief 間口と奥行は町割りに合わせ、階高と看板の取り付け位置を維持する。
	Float3 buildingInstanceScale(const Building& building, const Box& bounds, float scale, bool narrow)
	{
		Float3 result = buildingInstanceScale(building.type, bounds, scale, narrow);
		if (building.widthDm && bounds.size.x > .001)
		{
			const float width = narrow ? (building.frontage() - pairedBuildingGap(building.type)) * .5f : building.frontage();
			result.x = width / static_cast<float>(bounds.size.x);
		}
		if (building.depthDm && bounds.size.z > .001) { result.z = building.depth() / static_cast<float>(bounds.size.z); }
		return result;
	}

	/// @brief 同じ敷地の2棟も、新しい間口の中心から左右へ振り分ける。
	BuildingModelLayout fittedLayout(const Building& building, int gx, int gz)
	{
		auto layout = buildingModelLayout(building.type, gx, gz);
		if (building.type==BuildingType::OfficeTower) { layout.items[0].variant=building.towerVariant(gx,gz); }
		if (building.widthDm && layout.paired())
		{
			const float shift = (building.frontage() + pairedBuildingGap(building.type)) * .25f;
			layout.items[0].lateral = -shift;
			layout.items[1].lateral = shift;
		}
		return layout;
	}

	/// @brief 敷地の中心から、道路に沿ってずらした棟の中心。
	Float3 placedModelPosition(const BuildingModelPlacement& item, float cx, float y, float cz, float angle)
	{
		const float along = Math::Cos(angle), across = Math::Sin(angle);
		return Float3{ cx + item.lateral * along - item.inward * across, y, cz + item.lateral * across + item.inward * along };
	}
	float boxBuildingFootprintScale(BuildingType type, int gx, int gz)
	{
		const uint32 hash = static_cast<uint32>(gx) * 73856093u ^ static_cast<uint32>(gz) * 19349663u;
		const float variation = 0.86f + static_cast<float>(hash % 29u) * (0.24f / 28.0f);
		switch (type)
		{
		case BuildingType::Factory:        return 1.28f * variation;
		case BuildingType::PublicFacility: return 1.16f * variation;
		case BuildingType::Parking:        return 1.05f * variation;
		case BuildingType::ParkBuilding:   return 0.92f * variation;
		default:                           return variation;
		}
	}

	/// @brief 屋根材・外壁の塗り分け番号。設置位置だけで決まり、近景と遠景で一致する。
	/// 1〜8 は控えめな塗り分け。9〜40 は中心街の外壁と日よけ。41〜48 は高層棟。49〜 は戸建ての模型と塗装。
	uint32 buildingTintVariant(BuildingType type, const Float3& position, uint8 model)
	{
		const uint32 hash = static_cast<uint32>(static_cast<int32>(Floor(position.x * 4))) * 73856093u
			^ static_cast<uint32>(static_cast<int32>(Floor(position.z * 4))) * 19349663u;
		if (type == BuildingType::Detached)
		{
			// 元模型の外壁と窓の材質を識別する。色の抽選は模型選択のセル座標とは独立させる。
			return 49u + model * 16u + (buildingLayoutHash(static_cast<int>(hash), 19) >> 14) % 16u;
		}
		if (type == BuildingType::OfficeTower) { return 41 + (buildingLayoutHash(static_cast<int>(hash),0) >> 12) % 8u; }
		const bool strong = type == BuildingType::NarrowShop || type == BuildingType::Shop || type == BuildingType::Office
			|| type == BuildingType::MidApartment || type == BuildingType::HighApartment;
		return strong ? 9 + buildingLayoutHash(static_cast<int>(hash), 0) % 32u : 1 + (hash >> 7) % 8u;
	}
	void appendLandscapeTree(LandscapeGeometry& groups, Vec2 position, float ground, uint32 variation,
		double width, double height, bool cedar, bool woodland = false)
	{
		const float angle = static_cast<float>((variation % 97) * .065);
		groups.trees << TreeInstance{{Float4{static_cast<float>(position.x), ground, static_cast<float>(position.y), static_cast<float>(width)},
			Float4{static_cast<float>(height), Cos(angle), Sin(angle), 0}},
			static_cast<uint8>((variation % 4) + (cedar ? 4 : 0) + (woodland ? 8 : 0)), static_cast<uint8>(variation & 1u)};
	}
	void appendParkTree(LandscapeGeometry& groups, Vec2 position, float groundY, uint32 variation, double heightScale = 1.0)
	{
		const double scale=GenerationSettings::get().vegetation_parkScaleMinimum+(variation%11)*GenerationSettings::get().vegetation_parkScaleVariationStep;
		appendLandscapeTree(groups,position,groundY,variation,4.8*scale,4.8*heightScale*scale,false);
	}
	/// @brief 住宅裏や街区内に残る小区画。畝に沿って植えるか、引き戸の物置と作業床を置く。
	template<class HeightSource>
	void appendKitchenGarden(LandscapeGeometry& groups,const HeightSource& world,Vec2 center,float angle,uint32 seed,bool shed)
	{
		const Vec2 along{Cos(angle),Sin(angle)},back{-along.y,along.x};
		const auto ground=[&](Vec2 p){return world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y));};
		const auto box=[&](int key,Vec2 p,double y,double w,double h,double d)
		{
			if (!groups.surfaces) { return; }
			appendRotatedBox(groups[key],static_cast<float>(p.x),static_cast<float>(y),static_cast<float>(p.y),
				static_cast<float>(w),static_cast<float>(h),static_cast<float>(d),angle);
		};
		if (shed)
		{
			if (!groups.surfaces) { return; }
			const float base=ground(center);
			const int wall=seed%3==0 ? 141 : seed%3==1 ? 140 : 108;
			box(117,center-back*.35,base+.05,2.82,.23,2.28);
			box(wall,center,base+1.15,2.46,2.02,1.55);
			box((seed>>5)%2 ? 142 : 145,center+back*.04,base+2.16,2.68,.14,1.83);
			for (int i=-3;i<=3;++i) { box(123,center+along*(i*.385),base+2.25,.04,.045,1.76); }
			for (const double side : {-1.,1.})
			{
				box(123,center+along*(side*.54)-back*.8,base+1.12,1.05,1.83,.052);
				box(115,center+along*(side*.145)-back*.852,base+1.04,.04,.28,.064);
			}
			return;
		}
		for (int i=-1;i<=1;++i)
		{
			const Vec2 row=center+along*(i*.93);
			const float base=ground(row);
			box(133,row,base+.082,.77,.19,3.11);
			for (const double side : {-1.,1.})
			{
				box(118,row+along*(side*.39),base+.12,.056,.21,3.17);
				box(118,row+back*(side*1.556),base+.12,.75,.21,.054);
			}
			if (!groups.planting || (seed+i*11u)%5==0) { continue; }
			for (int j=-2;j<=2;++j)
			{
				const uint32 v=seed+(i+1)*33u+(j+2)*73u;
				const Vec2 p=row+back*(j*.61)+along*(.018*static_cast<double>(v%5)-.04);
				const double width=.48+(v%12)*.015;
				appendLandscapeTree(groups,p,base+.11f,v,width,width*((seed+i)%2==0 ? .81 : 1.32),false);
			}
		}
	}

	/// @brief 道路側の余白に門柱と植え込みを配置。敷地に入る車路と玄関の幅を優先する。
	template<class HeightSource,class Fits>
	void appendHomeFront(LandscapeGeometry& groups,const HeightSource& world,const Building& house,
		const LandPatch& patch,Vec2 center,Vec2 across,Vec2 inward,uint32 seed,const Optional<HomeDriveway>& drive,const Fits& fits)
	{
		const auto ground=[&](Vec2 p){return world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y));};
		const auto block=[&](int material,Vec2 point,double y,double w,double h,double d)
		{
			if (!groups.surfaces) { return; }
			appendRotatedBox(groups[material],static_cast<float>(point.x),static_cast<float>(y),static_cast<float>(point.y),
				static_cast<float>(w),static_cast<float>(h),static_cast<float>(d),house.angle);
		};
		if (drive && groups.surfaces)
		{
			// 土間は勾配に沿って分割。端の一対の車止めと片持ち屋根は車体の進路を空ける。
			const int panels=static_cast<int>(Ceil(drive->length/1.4));
			for (int i=0;i<panels;++i)
			{
				const Vec2 p=drive->mouth+inward*((i+.5)*drive->length/panels);
				block(117,p,ground(p)+patch.elevationOffset-.025,2.74,.14,drive->length/panels-.016);
			}
			for (const double side : {-1.,1.})
			{
				const Vec2 p=drive->center+across*(side*.69)+inward*1.65;
				block(123,p,ground(p)+.146,.49,.16,.17);
			}
			if (drive->roof)
			{
				const double side=drive->x<0 ? -1. : 1.;
				const double roof=ground(drive->center)+2.57;
				const int frame=(seed>>8)%3 ? 115 : 141;
				for (const double dz : {-1.65,1.65})
				{
					const Vec2 axis=drive->center+inward*dz,p=axis+across*(side*1.25);
					const double bottom=ground(p);
					block(frame,p,(roof+bottom)*.5,.13,roof-bottom,.17);
					block(frame,axis,roof-.09,2.67,.17,.12);
				}
				block((seed>>9)%2 ? 108 : 145,drive->center,roof,2.69,.08,5.06);
				for (int i=-3;i<=3;++i) { block(frame,drive->center+inward*(i*.835),roof+.04,2.73,.065,.045); }
				for (const double x : {-1.34,1.34}) { block(frame,drive->center+across*x,roof,.064,.15,5.1); }
			}
		}
		const double half=house.depth()*.5;
		bool post=false;
		const double preferred=drive ? (drive->x>0 ? -1. : 1.) : ((seed&1) ? 1. : -1.);
		for (const double side : {preferred,-preferred})
		{
			if (drive && side*drive->x>0 && Abs(drive->x)<house.frontage()*.5) { continue; }
			if (side!=preferred && seed%3) { continue; }
			const double x=side*(2.82+(seed%8)*.095);
			const Vec2 facade=center+across*x-inward*half;
			// 臨街側に奥行の取れる家は主木、狭い前庭には低い生垣を入れる。
			for (double radius : {1.26,.91,.57})
			{
				if (drive && Abs(drive->x-x)<radius+1.5) { continue; }
				const Vec2 at=facade-inward*(radius+.28);
				if (!fits(at,radius)) { continue; }
				const float base=ground(at);
				block((seed>>4)%3 ? 117 : 141,at,base+.105,radius*1.65,.34,radius*1.04);
				block(106,at,base+.32,radius*1.55,.22,radius*.95);
				if (groups.planting && (radius>.6 || seed%3==0))
				{
					const auto variant=seed^(side>0 ? 13217u : 35287u);
					appendLandscapeTree(groups,at,base+.35f,variant,1.58*radius,radius*2.32+1.,variant%7==0);
				}
				if (!post && groups.surfaces)
				{
					const Vec2 pillar=at-across*(side*(radius*.86+.33));
					if (fits(pillar,.36))
					{
						const double y=ground(pillar);
						block((seed>>6)%2 ? 117 : 141,pillar,y+.64,.50,1.34,.26);
						block(115,pillar-inward*.17,y+.88,.435,.32,.19);
						block(107,pillar-inward*.15,y+1.17,.25,.095,.042);
						post=true;
					}
				}
				break;
			}
		}
	}

	/// @brief 車路を取れなかった商業地の裏。店側を開けて物置・空調設備・植込みを境界に寄せる。
	template<class HeightSource>
	void appendServiceCourt(LandscapeGeometry& groups,const HeightSource& world,const LandPatch& patch,
		const Array<LandRoadMask>& roadMasks)
	{
		const auto& p=patch.polygon;
		if (p.size()!=4 || occupiedByRoad(p,roadMasks)) { return; }
		const double width=p[0].distanceFrom(p[1]),depth=p[0].distanceFrom(p[3]);
		if (width<4.3 || depth<5.5) { return; }
		const uint32 seed=patch.materialVariant;
		const Vec2 axis=(p[1]-p[0])/width,along=(p[3]-p[0])/depth;
		const float angle=static_cast<float>(Atan2(axis.y,axis.x));
		const auto point=[&](double x,double z) { return p[0]+axis*((seed&1) ? width-x : x)+along*z; };
		const auto ground=[&](double x,double z)
		{
			const Vec2 q=point(x,z);
			return world.sampleHeight(static_cast<float>(q.x),static_cast<float>(q.y));
		};
		const auto box=[&](int key,double x,double z,double y,double w,double h,double d)
		{
			if (!groups.surfaces) { return; }
			const Vec2 q=point(x,z);
			appendRotatedBox(groups[key],static_cast<float>(q.x),static_cast<float>(y),static_cast<float>(q.y),
				static_cast<float>(w),static_cast<float>(h),static_cast<float>(d),angle);
		};
		const float a=ground(0,0),b=ground(width,0),c=ground(0,depth),d=ground(width,depth);
		if (Max({a,b,c,d})-Min({a,b,c,d})>1.01f)
		{
			// 斜面は低い方に擁壁を見せ、水平な植栽帯を階段状に並べる。脇に保守階段を残す。
			const bool across=Abs((a+c-b-d)/width)>Abs((a+b-c-d)/depth);
			const double run=across ? width : depth,span=across ? depth : width;
			const auto at=[&](double x,double z){ return across ? ground(z,x) : ground(x,z); };
			const auto block=[&](int key,double x,double z,double y,double w,double h,double length)
			{
				if (across) { box(key,z,x,y,length,h,w); }
				else { box(key,x,z,y,w,h,length); }
			};
			const int rows=Max(2,static_cast<int>(Ceil(run/3.4)));
			const int columns=Max(1,static_cast<int>(Ceil((span-1.2)/7.5)));
			const double pitch=run/rows,band=(span-1.2)/columns;
			for (int i=0;i<rows;++i) for (int j=0;j<columns;++j)
			{
				const double x=1.2+(j+.5)*band,z=(i+.5)*pitch;
				double bottom=Math::Inf,top=-Math::Inf;
				for (double dx : {-.5,0.,.5}) for (double dz : {-.5,0.,.5})
				{
					const double y=at(x+dx*band,z+dz*pitch);
					bottom=Min(bottom,y-.12); top=Max(top,y+.15);
				}
				block(117,x,z,(top+bottom)*.5,band-.02,top-bottom,pitch-.02);
				block(123,x,z,top+.035,band-.015,.07,pitch-.015);
				block(106,x,z,top+.09,band-.29,.08,pitch-.3);
				if (!groups.planting) { continue; }
				const auto hash=seed+static_cast<uint32>(i*173+j*73);
				// 高木の位置を互い違いに振り、株元に数株ずつ寄せ植えする。
				const double diameter=Min(band,pitch)*.9;
				const double treeX=x+((hash&1) ? 1. : -1.)*(band-diameter)*.32;
				if ((hash>>3)%4!=0)
				{
					appendLandscapeTree(groups,across ? point(z,treeX) : point(treeX,z),static_cast<float>(top+.12),
						hash,diameter,diameter*(1.24+.22*((hash>>5)%4)),false);
				}
				for (int shrub=0;shrub<4;++shrub)
				{
					const uint32 salt=hash+static_cast<uint32>(shrub*179);
					const double u=x+band*((shrub+.67)/4.35-.5),v=z+pitch*(static_cast<int>((salt>>3)%7)-3)*.075;
					const Vec2 base=across ? point(v,u) : point(u,v);
					const double size=.76+.085*(salt%6);
					groups.trees << TreeInstance{{Float4{static_cast<float>(base.x),static_cast<float>(top+.1),static_cast<float>(base.y),static_cast<float>(size)},
						Float4{static_cast<float>(size*.69),Cos(static_cast<float>(salt%11)),Sin(static_cast<float>(salt%11)),0}},
						TreeInstanceRenderer::kShrubModel,static_cast<uint8>(salt%2)};
				}
			}
			const int steps=Max(2,static_cast<int>(Ceil(run/.48)));
			const double tread=run/steps;
			for (int i=0;i<steps;++i)
			{
				const double z=(i+.5)*tread;
				block(117,.6,z,at(.6,z)-.04,1.16,.32,tread-.005);
			}
			return;
		}
		// 継ぎ目ごとに天端を段違いにし、傾斜のある裏道でもブロック塀の下が浮かないようにする。
		const auto wall=[&](bool back,double start,double run)
		{
			const int n=static_cast<int>(Ceil(run/2.2));
			const double pitch=run/n,height=.74+.17*((seed>>3)%4);
			for (int i=0;i<n;++i)
			{
				const double s=start+(i+.5)*pitch;
				const double x=back ? s : .14,z=back ? depth-.14 : s;
				const double top=ground(x,z)+height;
				box(117,x,z,top-(height+.24)*.5,back ? pitch-.014 : .16,height+.24,back ? .16 : pitch-.014);
				box(123,x,z,top+.04,back ? pitch : .22,.08,back ? .22 : pitch);
			}
		};
		wall(true,.05,width-.1);
		if (seed%3!=0) { wall(false,1.25,depth-1.5); }

		const bool garden=seed%5==0;
		const double bedRadius=Min({2.,depth*.22,width*.17});
		const double room=Min(width-(width>7. || garden ? bedRadius*2.+1.2 : 1.7),Min(width*.57+1.,6.8));
		const double length=Min(depth*.48,3.9);
		const double left=.55,front=depth-length-.58;
		const double cx=left+room*.5,cz=front+length*.5;
		if (!garden && groups.surfaces)
		{
			// 折板屋根の下に巻き上げ戸を収める。店舗によっては土間を開放した荷捌き用の庇。
			const double base=ground(cx,cz)+.08,roof=base+2.32+.16*((seed>>5)%4);
			const bool open=(seed>>4)%4==1;
			const int color=140+static_cast<int>((seed>>12)%2);
			if (!open)
			{
				box(color,cx,cz,(base+roof-.48)*.5,room,roof-base+.48,length);
				box(115,cx,front-.025,(base+roof-.23)*.5,room-.36,roof-base-.23,.09);
				box(117,cx,front-.08,(base+roof-.3)*.5,room-.5,roof-base-.36,.07);
				for (int i=1;i<7;++i) { box(123,cx,front-.13,base+i*.29,room-.5,.028,.04); }
			}
			else
			{
				for (double x : {left+.08,left+room-.08})
				for (double z : {front+.08,front+length-.08})
				{
					const double bottom=ground(x,z);
					box(115,x,z,(bottom+roof)*.5,.10,roof-bottom,.10);
				}
				box(141,cx,front+length,(base+roof-.3)*.5,room,roof-base+.3,.12);
			}
			const int metal=(seed>>11)%3==0 ? 142 : (seed>>11)%3==1 ? 108 : 145;
			box(metal,cx,cz,roof,room+.32,.16,length+.38);
			for (double x=left+.14;x<left+room;x+=.58) { box(123,x,cz,roof+.09,.055,.045,length+.35); }
			box(115,cx,front-.21,roof-.10,room+.32,.12,.12);
			box(123,left+.08,front-.21,(base+roof)*.5,.09,roof-base,.09);
		}
		// 室外機を架台に載せ、吸込グリルと天面のファンを分ける。
		const int count=Min(2+static_cast<int>((seed>>8)%3),static_cast<int>((width-1.1)/1.32));
		if (!garden && groups.surfaces)
		{
			for (int i=0;i<count;++i)
			{
				const double x=.98+i*1.32,z=1.14,base=ground(x,z)+.08;
				box(123,x,z,base,1.22,.25,.96);
				box(107,x,z,base+.73,1.08,1.22,.8);
				box(108,x,z-.409,base+.79,.95,.86,.04);
				for (int j=0;j<4;++j) { box(117,x,z-.435,base+.51+j*.18,1.,.036,.04); }
				box(115,x,z,base+1.35,.66,.04,.62);
				box(123,x,z,base+1.38,.44,.04,.41);
			}
		}
		// 奥行の深い土間には、荷受けの軒下と台車用の床、排水溝を続ける。
		if (!garden && groups.surfaces && depth>10. && width>7.5)
		{
			const double run=Min(4.1,front-2.6);
			const double apron=front-run*.5;
			const double roof=ground(cx,cz)+2.25;
			const double floor=ground(cx,apron);
			box(141,cx,apron,floor-.05,room+.25,.32,run+.15);
			box(108,cx,apron,roof,room+.21,.13,run+.06);
			for (double x : {left+.08,left+room-.08})
			{
				const double base=ground(x,front-run);
				box(115,x,front-run,(base+roof)*.5,.10,roof-base,.10);
			}
			for (double x=left+.2;x<left+room;x+=.99) { box(123,x,apron,roof+.085,.055,.055,run); }
			box(115,cx,front-run,roof-.09,room+.22,.15,.09);
			box(123,cx,front-run-.23,ground(cx,front-run-.23)+.045,room+.1,.07,.21);
			for (int i=0;i<2;++i)
			{
				const double x=left+.84+i*1.17,z=front-.86;
				box(116,x,z,floor+.65,.98,1.08,.88);
				box(123,x,z,floor+1.25,1.04,.13,.95);
			}
		}
		// 路地側の隅に植込みを寄せ、中央は通り抜けや荷運びのために空ける。
		const auto planter=[&](double x,double z,double radius,uint32 hash)
		{
			const float base=ground(x,z);
			box(117,x,z,base+.05,radius*1.75,.48,radius*1.75);
			box(106,x,z,base+.3,radius*1.66,.16,radius*1.66);
			if (groups.planting)
			{
				appendLandscapeTree(groups,point(x,z),base+.31f,hash,radius*1.85,radius*2.7+1.3,false);
			}
		};
		if (garden || width>7.)
		{
			planter(width-bedRadius-.34,depth-bedRadius-.42,bedRadius,seed);
		}
		if (garden)
		{
			planter(width*.31,depth*.42,Min(2.5,width*.24),seed+19);
			if (width>9.) { planter(width*.63,depth*.28,Min(1.6,depth*.19),seed+41); }
			box(105,cx,depth-.83,ground(cx,depth-.83)+.41,room-.45,.36,.47);
		}
	}

	/// @brief 住区公園・緑道に植樹する。歩道との離隔を確保し、既存の樹木 LOD を共有する。
	template<class HeightSource>
	void appendPublicGreen(LandscapeGeometry& groups, const HeightSource& world,
		const LandPatch& patch, const Array<LandRoadMask>& roadMasks)
	{
		const Polygon shape{patch.polygon};
		const RectF bounds=shape.boundingRect();
		// 狭い中庭は格子の間に落ちても中央に一本植える。壁と道路を越えない大きさに抑える。
		if (patch.polygon.size()==4 && shape.area()<160.)
		{
			const Vec2 center=(patch.polygon[0]+patch.polygon[2])*.5;
			const double width=Min({5.5,patch.polygon[0].distanceFrom(patch.polygon[1])*.72,
				patch.polygon[0].distanceFrom(patch.polygon[3])*.72});
			if (width>2.8 && shape.contains(center) && roadMasks.none([&](const auto& road)
				{ return Circle{center,width*.6}.intersects(road.shape); }))
			{
				const Vec2 axis=(patch.polygon[1]-patch.polygon[0]).normalized();
				const Vec2 side{-axis.y,axis.x};
				const auto plant=[&](Vec2 pos,double crown,uint32 seed)
				{
					appendLandscapeTree(groups,pos,world.sampleHeight(static_cast<float>(pos.x),static_cast<float>(pos.y)),
						seed,crown,crown*1.54,false);
				};
				const double sign=(patch.materialVariant&1) ? 1. : -1.;
				plant(center+axis*(width*.17*sign),width*.85,patch.materialVariant);
				if (width>4.5)
				{
					plant(center-axis*(width*.39*sign)+side*(width*.29),width*.58,patch.materialVariant+13);
					plant(center-axis*(width*.42*sign)-side*(width*.37),width*.46,patch.materialVariant+5);
				}
				return;
			}
		}
		const double step=GenerationSettings::get().urbanFabric_newTownParkTreeSpacing;
		const double clearance=GenerationSettings::get().urbanFabric_newTownParkTreeClearance;
		for (double z=Ceil(bounds.y/step)*step;z<bounds.y+bounds.h;z+=step)
		{
			for (double x=Ceil(bounds.x/step)*step;x<bounds.x+bounds.w;x+=step)
			{
				// 格子状に並べず、雑木林のように株の位置を不規則にずらす。
				const uint32 jitter=static_cast<uint32>(Floor(x/step))*2654435761u ^ static_cast<uint32>(Floor(z/step))*40503u;
				constexpr double kJitterRatio=.38;
				const Vec2 point{x+((jitter%1000)/1000.0-.5)*2*kJitterRatio*step,z+(((jitter/1000)%1000)/1000.0-.5)*2*kJitterRatio*step};
				if (!shape.contains(point)) { continue; }
				bool clear=true;
				for (size_t i=0;i<patch.polygon.size() && clear;++i)
				{
					const Vec2 a=patch.polygon[i],span=patch.polygon[(i+1)%patch.polygon.size()]-a;
					const double t=Clamp((point-a).dot(span)/Max(1.0,span.lengthSq()),0.0,1.0);
					clear=point.distanceFrom(a+span*t)>clearance;
				}
				for (const auto& road:roadMasks)
				{
					if (clear && Circle{point,clearance}.intersects(road.shape)) { clear=false; }
				}
				if (!clear) { continue; }
				const uint32 hash=static_cast<uint32>(x/step)*73856093u ^ static_cast<uint32>(z/step)*19349663u;
				// 住区公園と緑地帯は、多摩ニュータウンのように残した雑木林として高木を密に植える。
				const double height=9.0+(hash%9)*.7;
				appendLandscapeTree(groups,point,world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y)),hash,height*.72,height,(hash%5)==0);
			}
		}
	}
	/// @brief Deterministic woodland batches follow undeveloped slopes, excluding roads and plots.
	template<class HeightSource>
	void appendWoodland(LandscapeGeometry& groups, const Chunk& chunk,const HeightSource& world,
		const Array<LandRoadMask>& roadMasks,const RiverNetwork& rivers,size_t transportCount)
	{
		if (chunk.zoneMap.isEmpty() || chunk.heightMap.isEmpty()) { return; }
		Grid<bool> blocked(ZONE_CELLS,ZONE_CELLS,false);
		Grid<bool> nearTown(ZONE_CELLS,ZONE_CELLS,false);
		for (int row = 0; row < ZONE_CELLS; ++row) for (int col = 0; col < ZONE_CELLS; ++col)
		{
			// 農業地域でも作付けのない土地には木立を置く。田畑そのものは下の区画マスクで除く。
			const ZoneType zone=chunk.zoneMap[{col,row}];
			// 宅地近くの崖線。大きな山林の境界を決める64m格子からこぼれる細い斜面を拾う。
			if (zone==ZoneType::Residential || zone==ZoneType::LowResidential || zone==ZoneType::Commercial)
			{
				for (int dz=-5;dz<=5;++dz) for (int dx=-5;dx<=5;++dx)
				{
					const Point cell{col+dx,row+dz};
					if (dx*dx+dz*dz<=25 && nearTown.inBounds(cell)) { nearTown[cell]=true; }
				}
			}
			// 畑の外周は一律に16m空けず、河畔に限り実際の畦・用水路の輪郭で判定する。
			if (chunk.buildingGrid[{col,row}].type == BuildingType::Farmland && !rivers.reaches.isEmpty())
			{
				const Vec2 center = chunk.worldOrigin().xz() + Vec2{(col+.5)*16,(row+.5)*16};
				if (rivers.nearest(center,110.).reach >= 0) { blocked[{col,row}] = true; continue; }
			}
			if ((zone == ZoneType::Unzoned || zone == ZoneType::Agriculture || zone == ZoneType::UrbanControl) && chunk.buildingGrid[{col,row}].type == BuildingType::None) { continue; }
			for (int dz = -1; dz <= 1; ++dz) for (int dx = -1; dx <= 1; ++dx)
			{
				if (InRange(col+dx,0,ZONE_CELLS-1) && InRange(row+dz,0,ZONE_CELLS-1)) { blocked[{col+dx,row+dz}] = true; }
			}
		}
		Grid<Array<size_t>> nearbyRoads(ZONE_CELLS,ZONE_CELLS);
		for (size_t roadIndex=0;roadIndex<roadMasks.size();++roadIndex)
		{
			const auto& road=roadMasks[roadIndex];
			const RectF bounds=road.bounds.stretched(32);
			const int left=Clamp(static_cast<int>(Floor((bounds.x-chunk.coord.x*CHUNK_SIZE)/16)),0,ZONE_CELLS-1);
			const int right=Clamp(static_cast<int>(Floor((bounds.x+bounds.w-chunk.coord.x*CHUNK_SIZE)/16)),0,ZONE_CELLS-1);
			const int top=Clamp(static_cast<int>(Floor((bounds.y-chunk.coord.y*CHUNK_SIZE)/16)),0,ZONE_CELLS-1);
			const int bottom=Clamp(static_cast<int>(Floor((bounds.y+bounds.h-chunk.coord.y*CHUNK_SIZE)/16)),0,ZONE_CELLS-1);
			for (int row=top;row<=bottom;++row) for (int col=left;col<=right;++col) { nearbyRoads[{col,row}]<<roadIndex; }
		}
		const VegetationProfile::BoundaryField boundary{{chunk.coord.x*CHUNK_SIZE,chunk.coord.y*CHUNK_SIZE,CHUNK_SIZE,CHUNK_SIZE},[&](Vec2 point)
		{
			return VegetationProfile::forestHabitat(world,point);
		}};
		// 田畑・宅地の上には木立を置かない。4m格子へ一度だけ塗る。
		constexpr int kPatchCells=CHUNK_SIZE/4;
		Grid<bool> covered(kPatchCells,kPatchCells,false);
		const Vec2 chunkOrigin{chunk.coord.x*CHUNK_SIZE,chunk.coord.y*CHUNK_SIZE};
		const RectF chunkBounds{chunkOrigin, CHUNK_SIZE, CHUNK_SIZE};
		const auto markOccupied = [&](const LandPatch& patch)
		{
			// 市街化調整区域の公共緑地には木立を残す。
			if (patch.polygon.size()<3 || (patch.type==LandPatchType::GardenSoil && patch.sourceParcelKey<0)) { return; }
			const RectF bounds = Geometry2D::BoundingRect(patch.polygon).stretched(4);
			if (!bounds.intersects(chunkBounds)) { return; }
			const Polygon shape{patch.polygon};
			const int left=Clamp(static_cast<int>(Floor((bounds.x-chunkOrigin.x)/4)),0,kPatchCells-1),right=Clamp(static_cast<int>(Floor((bounds.x+bounds.w-chunkOrigin.x)/4)),0,kPatchCells-1);
			const int top=Clamp(static_cast<int>(Floor((bounds.y-chunkOrigin.y)/4)),0,kPatchCells-1),bottom=Clamp(static_cast<int>(Floor((bounds.y+bounds.h-chunkOrigin.y)/4)),0,kPatchCells-1);
			for (int z=top;z<=bottom;++z) for (int x=left;x<=right;++x)
			{
				if (covered[{x,z}]) { continue; }
				const Vec2 mid=chunkOrigin+Vec2{x*4+2.0,z*4+2.0};
				const Point cell{x/4,z/4};
				// 宅地脇では細い車路も避けるため、中心が外でも区画がかすめる格子は使わない。
				const bool fringe=blocked[cell] && (chunk.zoneMap[cell]==ZoneType::Agriculture
					|| (nearTown[cell] && chunk.zoneMap[cell]==ZoneType::Unzoned));
				if (fringe ? Circle{mid,2.84}.intersects(shape) : shape.contains(mid)) { covered[{x,z}]=true; }
			}
		};
		for (const auto& patch : chunk.landPatches) { markOccupied(patch); }
		for (const auto& neighbor : world.chunks)
		{
			if (neighbor.coord == chunk.coord) { continue; }
			for (const auto& patch : neighbor.landPatches) { markOccupied(patch); }
		}
		const auto clearOfPatches=[&](Vec2 point,double radius)
		{
			for (const Vec2 offset:{Vec2{0,0},Vec2{radius,0},Vec2{-radius,0},Vec2{0,radius},Vec2{0,-radius}})
			{
				const Vec2 local=(point+offset-chunkOrigin)/4;
				const int x=static_cast<int>(Floor(local.x)),z=static_cast<int>(Floor(local.y));
				if (InRange(x,0,kPatchCells-1) && InRange(z,0,kPatchCells-1) && covered[{x,z}]) { return false; }
			}
			return true;
		};
		// 緑道は左右の舗装端から離して並木を植える。地表ポリゴンの分割位置に左右されず間隔を揃える。
		for (const auto& path : roadMasks)
		{
			if (!path.greenway || path.footprint.size() != 4) { continue; }
			const auto& q = path.footprint;
			const Vec2 from = (q[0] + q[3]) * .5, to = (q[1] + q[2]) * .5;
			const double length = from.distanceFrom(to);
			if (length < 4.) { continue; }
			const int count = Max(1, static_cast<int>(std::round(length / 11.)));
			for (int i = 0; i < count; ++i)
			{
				const double t = (i + .5) / count;
				const Vec2 mid = from.lerp(to, t);
				const Vec2 offset = q[0].lerp(q[1], t) - mid;
				if (offset.lengthSq() < .25) { continue; }
				for (const double side : {-1., 1.})
				{
					const Vec2 p = mid + (offset + offset.normalized() * 3.2) * side;
					const Vec2 local = p - chunkOrigin;
					const Point cell{static_cast<int>(Floor(local.x / 16)),static_cast<int>(Floor(local.y / 16))};
					if (!InRange(cell.x,0,ZONE_CELLS-1) || !InRange(cell.y,0,ZONE_CELLS-1)
						|| chunk.zoneMap[cell] != ZoneType::UrbanControl || !clearOfPatches(p,2.)) { continue; }
					const uint32 salt = buildingLayoutHash(static_cast<int>(p.x),static_cast<int>(p.y));
					if (length < 8. && (salt & 1)) { continue; }
					const double width = 4.4 + (salt % 13) * .11;
					if (nearbyRoads[cell].any([&](size_t id)
						{ return Circle{p, width * .52}.intersects(roadMasks[id].shape); })) { continue; }
					appendLandscapeTree(groups,p,world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y)),
						salt,width,width * (1.23 + ((salt >> 8) % 9) * .033),false);
				}
			}
		}
		int excludedByFacilities=0;
		for (int row=0;row<ZONE_CELLS;++row) for (int col=0;col<ZONE_CELLS;++col)
		{
			const Vec2 cellCenter{chunk.coord.x*CHUNK_SIZE+(col+.5)*16,chunk.coord.y*CHUNK_SIZE+(row+.5)*16};
			const auto& h=chunk.heightMap;
			const double cellRelief=(Max({h[{col,row}],h[{col+1,row}],h[{col,row+1}],h[{col+1,row+1}]})-Min({h[{col,row}],h[{col+1,row}],h[{col,row+1}],h[{col+1,row+1}]}))/16;
			const Point cell{col,row};
			if (nearTown[cell] && chunk.zoneMap[cell]==ZoneType::Unzoned && chunk.buildingGrid[cell].type==BuildingType::None
				&& cellRelief>.075 && cellRelief<.6 && col>0 && row>0 && col+1<ZONE_CELLS && row+1<ZONE_CELLS)
			{
				// 上下の宅地の間に残る斜面林。低木の混じる林縁から高い落葉樹へ移行させる。
				const double cover=VegetationProfile::blend(cellRelief,.075,.19);
				const double density=(.36+.53*cover)*GenerationSettings::get().vegetation_forestDensityPercent/100.;
				for (uint32 n=0;n<6;++n)
				{
					const uint32 salt=cellVisualHash(chunk.coord,col,row,563u+n*197u);
					if ((salt%1000)*.001>density) { continue; }
					const Vec2 p=cellCenter+Vec2{(n%3)*5.3-7.3+((salt>>8)%50)*.08,(n/3)*8.-7.2+((salt>>16)%65)*.10};
					const float y=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y));
					if (y<2 || !rivers.vegetationAllowed(p,y,7) || std::isfinite(rivers.leveeRoadFloor(p))) { continue; }
					const double growth=((salt>>20)%101)*.01;
					const double width=(blocked[cell] ? 3.8 : 5.4)+growth*(blocked[cell] ? 3.8 : 7.);
					const double radius=TreeGeometry::horizontalClearance(width);
					if (!clearOfPatches(p,radius) || nearbyRoads[cell].any([&](size_t i)
					{
						const auto& road=roadMasks[i];
						return Circle{p,(!road.facility && y>road.roadHeight+2.5) ? 15.5 : radius+1.5}.intersects(road.shape);
					})) { continue; }
					const bool cedar=!blocked[cell] && salt%11==0;
					const double height=width*(cedar ? 1.63 : .71+.44*growth+((salt>>12)%13)*.021);
					appendLandscapeTree(groups,p,y,salt,width,height,cedar,true);
				}
				continue;
			}
			if (blocked[cell])
			{
				// 住宅が迫った農地で、田畑にも庭にもならなかった奥に低い木立を残す。
				// 区画の外周に沿って小さくまとまり、農道や宅地を越えて連続しないようにする。
				if (chunk.zoneMap[{col,row}]!=ZoneType::Agriculture || chunk.buildingGrid[{col,row}].type!=BuildingType::None
					|| col<1 || row<1 || col+1>=ZONE_CELLS || row+1>=ZONE_CELLS) { continue; }
				for (uint32 n=0;n<6;++n)
				{
					const uint32 salt=cellVisualHash(chunk.coord,col,row,927u+n*311u);
					const Vec2 p=cellCenter+Vec2{(n%3)*5.-7.+(salt%51)*.08,(n/3)*8.-7.+((salt>>8)%61)*.10};
					const double width=4.1+((salt>>14)%32)*.104;
					const double radius=width*.52+.68;
					if (!clearOfPatches(p,radius) || nearbyRoads[{col,row}].any([&](size_t i)
						{ return Circle{p,radius+1.5}.intersects(roadMasks[i].shape); })) { continue; }
					const float y=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y));
					if (!rivers.vegetationAllowed(p,y,7) || std::isfinite(rivers.leveeRoadFloor(p))) { continue; }
					appendLandscapeTree(groups,p,y,salt,width,width*(.83+((salt>>19)%12)*.063),false,true);
				}
				continue;
			}
			// 平地の木立は森の内部より密に植わり、樹冠がひとかたまりに見える。
			// 木立を平地に限る判定はこのチャンクの高さだけで行い、隣接チャンクの編集に左右されない。
			const bool groveGround=cellRelief<GenerationSettings::get().vegetation_flatClearingSlope;
			// 町の中に残る市街化調整区域の緑地は、草原ではなく雑木林の残る緑地になる。
			const double groveThreshold=chunk.zoneMap[{col,row}]==ZoneType::UrbanControl ? .5 : .66;
			// 平野では川に沿って河畔林が続く。河原と堤防を空け、木立と草地が交互に現れるようにする。
			double riverside = 0;
			if (!rivers.reaches.isEmpty() && cellRelief < .55)
			{
				const auto reach = rivers.nearest(cellCenter);
				if (reach.reach >= 0)
				{
					const bool managed=RiverNetwork::leveed(rivers.reaches[reach.reach]);
					const double setback=managed ? RiverNetwork::kLeveeOuterToe : 14.;
					// 河原は草の群落と砂礫の露出が交互に続く。堤防の法面と散策路は空ける。
					const double offset=reach.distance-reach.halfWidth;
					if (offset>=-9 && offset<=38 && VegetationProfile::copse(cellCenter,managed ? .27 : .18)>.04)
					{
						for (uint32 n=0;n<18;++n)
						{
							const uint32 salt=cellVisualHash(chunk.coord,col,row,2713u+n*131u);
							const Vec2 point=cellCenter+Vec2{(salt%1024u)*.015625-8,((salt>>10)%1024u)*.015625-8};
							const auto local=rivers.nearest(point,32.);
							if (local.reach<0 || RiverNetwork::leveed(rivers.reaches[local.reach])!=managed) { continue; }
							const double distance=local.distance-local.halfWidth;
							if (managed ? (distance<13.8 || distance>23.7 || Abs(distance-18.8)<2.45)
								: (distance<5.5 || distance>26.)) { continue; }
							const float px=static_cast<float>(point.x),pz=static_cast<float>(point.y);
							float ground=world.sampleHeight(px,pz);
							// 河口より海側で最終区間の端を囲む円弧に低木を植えない。
							if (ground<.48f) { continue; }
							if (managed) { ground=Max(ground,static_cast<float>(local.surface+RiverNetwork::leveeHeightAt(distance))); }
							// 渓流では16m格子の谷床が水面標高より低くても、河道の外側は乾いた河原になる。
							if (ground<local.surface+.10 && (managed || distance<Min(8.,local.halfWidth*.5)+1.5)) { continue; }
							if (ground>local.surface+(managed ? 5.5 : 10.)) { continue; }
							// 高水敷では低い株だけ。渓流は砂利地を抜けるとヤナギなどの若木が混じる。
							const bool sapling=!managed && distance>10. && ((salt>>20)%3)==0;
							const float size=.65f+.68f*((salt>>24)/255.f);
							const float width=(sapling ? 5.6f : managed ? 1.73f : 2.75f)*size;
							if (!clearOfPatches(point,width*.55)) { continue; }
							if (nearbyRoads[{col,row}].any([&](size_t id)
								{ return id<transportCount && Circle{point,width*.6+.45}.intersects(roadMasks[id].shape); })) { continue; }
							if (sapling) { appendLandscapeTree(groups,point,ground-.13f,salt,width,width*1.18,false); }
							else
							{
								const float angle=static_cast<float>(salt%57)*.11f;
								groups.trees << TreeInstance{{Float4{px,ground-.14f,pz,width},
									Float4{size*(managed ? .86f : 1.38f),Cos(angle),Sin(angle),0}},
									TreeInstanceRenderer::kShrubModel,static_cast<uint8>(salt&1u)};
							}
						}
					}
					const double bank = reach.distance - reach.halfWidth - setback;
					if (cellRelief<.3 && bank >= 0 && bank < 58)
					{
						riverside = VegetationProfile::copse(cellCenter, .37) * (1 - VegetationProfile::blend(bank, 14., 58.));
					}
				}
			}
			const bool denseGrove = riverside > .3 || (groveGround && VegetationProfile::copse(cellCenter, groveThreshold) > .3);
			const uint32 forestCandidates=nearbyRoads[{col,row}].isEmpty() ? GenerationSettings::get().vegetation_interiorCandidates : GenerationSettings::get().vegetation_roadsideCandidates;
			const uint32 candidateCount=denseGrove ? Max(forestCandidates,GenerationSettings::get().vegetation_roadsideCandidates) : forestCandidates;
			for (uint32 candidate=0;candidate<candidateCount;++candidate)
			{
				const uint32 hash=cellVisualHash(chunk.coord,col,row,179u+candidate*31u);
				// 林内では16m四方を四分し、各区画の中で幹をずらす。幹の重複と格子状の空白を防ぐ。
				const bool stratified=forestCandidates>=4 && candidate<4;
				const float dx=stratified ? (candidate%2)*8.f+1.f+((hash>>8)%61u)*.1f : 1.f+((hash>>8)%141u)*.1f;
				const float dz=stratified ? (candidate/2)*8.f+1.f+((hash>>16)%61u)*.1f : 1.f+((hash>>16)%141u)*.1f;
				const float x=chunk.coord.x*CHUNK_SIZE+col*16+dx;
				const float z=chunk.coord.y*CHUNK_SIZE+row*16+dz;
				const Vec2 position{x,z};const float ground=world.sampleHeight(x,z);
				if (!rivers.vegetationAllowed(position,ground,7)) { continue; }
				const double slope=Max(Abs(world.sampleHeight(x+8,z)-world.sampleHeight(x-8,z)),Abs(world.sampleHeight(x,z+8)-world.sampleHeight(x,z-8)))/16;
				const auto altitude=VegetationProfile::at(ground);
				// 木立は平地に置く。斜面の森は森林帯の境界に任せる。
				const double grove = Max(ground > 2 && groveGround ? VegetationProfile::copse(position, groveThreshold) : 0.,
					slope < .3 ? riverside : 0.);
				// 木立のために増やした候補は木立だけに使い、森の密度は変えない。
				const bool forestCandidate=candidate<forestCandidates;
				const double probability=altitude.trees*Max(forestCandidate ? VegetationProfile::canopyDensity(boundary,position) : 0.0,grove)*GenerationSettings::get().vegetation_forestDensityPercent/100.0;
				const double draw=(hash%10000u)/10000.0;
				const bool alpine=forestCandidate && draw>=probability && draw<probability+altitude.alpine
					&& slope<=GenerationSettings::get().vegetation_maximumForestSlope;
				if(draw>=probability && !alpine) { continue; }
				const double maturity = ((hash >> 13) % 101u) / 100.;
				const float scale = static_cast<float>((GenerationSettings::get().vegetation_treeScaleMinimum + .28 * maturity)
					* (alpine ? 1 : altitude.treeScale * (.78 + .27 * Sqrt(maturity))));
				// 樹種の境目に混交林を作り、同じ斜面でも若い木と成木が混じるようにする。
				const double mixture = ((hash >> 7) % 1024u) / 1023.0 - .5;
				// 小班ごとの樹齢差。生長している林と低い更新林が尾根や斜面で入り交じる。
				const double stand=VegetationProfile::copse(position,.46);
				const double age=1.04-.29*stand+.08*Sin(x*.027+z*.052);
				const bool cedar=mixture * 1.65 + Sin(x*GenerationSettings::get().vegetation_speciesFrequencyX)+Cos(z*GenerationSettings::get().vegetation_speciesFrequencyZ)+Sin((x-z)*GenerationSettings::get().vegetation_speciesFrequencyDiagonal) > GenerationSettings::get().vegetation_speciesThreshold;
				// 河畔の木立は低い広葉樹を中心にする。候補をずらした後も堤防の法尻と水際は空ける。
				const bool bankTree = riverside > draw && !alpine;
				if (!rivers.reaches.isEmpty())
				{
					const auto river = rivers.nearest(position);
					if (bankTree && (river.reach < 0 || ground <= river.surface + .2)) { continue; }
					if (river.reach >= 0)
					{
						// 河畔林以外の高木も堤防と管理用通路の外に置く。
						const bool levee=RiverNetwork::leveed(rivers.reaches[river.reach]);
						const double bank=river.distance-river.halfWidth;
						if ((levee && bank<RiverNetwork::kLeveeOuterToe+6.) || (bankTree && bank<19.)) { continue; }
					}
				}
				const double treeWidth = (bankTree ? 10. : alpine ? GenerationSettings::get().vegetation_alpineWidth
					: cedar ? GenerationSettings::get().vegetation_cedarWidth : GenerationSettings::get().vegetation_broadleafWidth) * scale;
				bool clear=true;
				for (const size_t roadIndex : nearbyRoads[{col,row}])
				{
					const auto& road=roadMasks[roadIndex];
					// 道路より上の急斜面では、法枠の中に幹が立たないようにする。
					if (!road.facility && ground>road.roadHeight+2.5 && Circle{position,15.5}.intersects(road.shape)) { clear=false; break; }
					if (!TreeGeometry::clearOfCorridor(position,treeWidth,road.shape)) { excludedByFacilities+=road.facility;clear=false;break; }
				}
				if (!clear || !clearOfPatches(position,treeWidth*.4 + (bankTree ? 2. : 0.))) { continue; }
				const double height = (bankTree ? 9. : alpine ? GenerationSettings::get().vegetation_alpineHeight
					: cedar ? GenerationSettings::get().vegetation_cedarHeight : GenerationSettings::get().vegetation_broadleafHeight) * scale
					* (bankTree || alpine || groveGround ? 1. : age);
				appendLandscapeTree(groups,position,ground,hash,treeWidth,height,cedar && !alpine && !bankTree,!bankTree);
				if (candidate==0 && !alpine)
				{
					// 足元の低木を高木と別の高さで重ねる。路肩へはみ出す株は上の離隔で除外する。
					const float angle = static_cast<float>(hash % 31);
					groups.trees << TreeInstance{{Float4{x, ground - .2f, z, 3.5f * scale},
						Float4{1.5f * scale, Cos(angle), Sin(angle), 0}}, TreeInstanceRenderer::kShrubModel, 1};
				}
			}
		}
		groups.excludedTrees += excludedByFacilities;
	}
	/// @brief 住宅に囲まれた空き地の家庭菜園。駐車場は接道を確かめた生成データだけを描画する。
	template<class HeightSource>
	void appendVacantGardens(LandscapeGeometry& groups, const Chunk& chunk, const HeightSource& world, const RiverNetwork& rivers,
		const Array<LandRoadMask>& roadMasks)
	{
		if (!groups.surfaces || chunk.zoneMap.isEmpty()) { return; }
		constexpr int kPatchCells=CHUNK_SIZE/4;
		constexpr double kLotHalf=6.2;
		const Vec2 chunkOrigin{chunk.coord.x*CHUNK_SIZE,chunk.coord.y*CHUNK_SIZE};
		Optional<Grid<bool>> covered;
		const auto clearOfPatches=[&](const Array<Vec2>& points)
		{
			if (!covered)
			{
				covered.emplace(kPatchCells,kPatchCells,false);
				for (const auto& patch:chunk.landPatches)
				{
					if (patch.polygon.size()<3) { continue; }
					const Polygon shape{patch.polygon};const RectF bounds=shape.boundingRect().stretched(4);
					const int left=Clamp(static_cast<int>(Floor((bounds.x-chunkOrigin.x)/4)),0,kPatchCells-1),right=Clamp(static_cast<int>(Floor((bounds.x+bounds.w-chunkOrigin.x)/4)),0,kPatchCells-1);
					const int top=Clamp(static_cast<int>(Floor((bounds.y-chunkOrigin.y)/4)),0,kPatchCells-1),bottom=Clamp(static_cast<int>(Floor((bounds.y+bounds.h-chunkOrigin.y)/4)),0,kPatchCells-1);
					for (int z=top;z<=bottom;++z) for (int x=left;x<=right;++x)
					{
						if (!(*covered)[{x,z}] && shape.contains(chunkOrigin+Vec2{x*4+2.0,z*4+2.0})) { (*covered)[{x,z}]=true; }
					}
				}
			}
			for (const Vec2 point:points)
			{
				const Vec2 local=(point-chunkOrigin)/4;
				const int x=static_cast<int>(Floor(local.x)),z=static_cast<int>(Floor(local.y));
				if (!InRange(x,0,kPatchCells-1) || !InRange(z,0,kPatchCells-1) || (*covered)[{x,z}]) { return false; }
			}
			return true;
		};
		for (int row=1;row<ZONE_CELLS-1;++row) for (int col=1;col<ZONE_CELLS-1;++col)
		{
			const ZoneType zone=chunk.zoneMap[{col,row}];
			if ((zone!=ZoneType::Residential && zone!=ZoneType::LowResidential)
				|| chunk.buildingGrid[{col,row}].type!=BuildingType::None) { continue; }
			const uint32 hash=cellVisualHash(chunk.coord,col,row,733u);
			if (hash%100u>=40u) { continue; }
			Optional<float> angle;int neighbors=0;
			for (int dz=-1;dz<=1;++dz) for (int dx=-1;dx<=1;++dx)
			{
				const Building& neighbor=chunk.buildingGrid[{col+dx,row+dz}];
				if (!isResidentialBuildingType(neighbor.type) && neighbor.type!=BuildingType::Shop && neighbor.type!=BuildingType::Office) { continue; }
				++neighbors;
				if (!angle) { angle=neighbor.angle; }
			}
			if (!angle || neighbors<3) { continue; }
			const Vec2 along{Cos(*angle),Sin(*angle)},across{-along.y,along.x};
			const Vec2 center=chunkOrigin+Vec2{(col+.5)*16,(row+.5)*16};
			const Vec2 u=along*kLotHalf,v=across*(kLotHalf*.72);
			LandPatch lot;
			lot.polygon={center-u-v,center+u-v,center+u+v,center-u+v};
			if (!clearOfPatches({lot.polygon[0],lot.polygon[1],lot.polygon[2],lot.polygon[3],center})) { continue; }
			if (lot.polygon.any([&](Vec2 p) { return std::isfinite(rivers.leveeRoadFloor(p)); })) { continue; }
			if (roadMasks.any([&](const auto& road) { return Circle{center,kLotHalf*.6}.intersects(road.shape); })) { continue; }
			lot.materialVariant=hash;lot.elevationOffset=.03f;
			lot.type=LandPatchType::FarmField;
			appendLandPatchSurface(groups[landPatchMaterialKey(lot.type,lot.materialVariant)],world,lot,roadMasks);
		}
	}

	template<class HeightSource>
	void appendParcelLandscape(LandscapeGeometry& groups, const HeightSource& world,
		const Chunk& chunk, const LandPatch& patch, const Array<LandRoadMask>& roadMasks)
	{
		const int col = static_cast<int>(patch.sourceParcelKey & 255);
		const int row = static_cast<int>((patch.sourceParcelKey >> 8) & 255);
		if (col >= ZONE_CELLS || row >= ZONE_CELLS) { return; }
		const Building& building = chunk.buildingGrid[{ col, row }];
		if (building.type == BuildingType::Parking) { return; }
		const Vec2 center{ chunk.coord.x * CHUNK_SIZE + (col + 0.5) * 16 + building.offsetX,
			chunk.coord.y * CHUNK_SIZE + (row + 0.5) * 16 + building.offsetZ };
		const Vec2 inward{ -Sin(building.angle), Cos(building.angle) };
		const Vec2 along{ inward.y, -inward.x };
		const double half = building.depth() * 0.5;
		const auto customerLots = ParkingLayout::customerLots(building,center,patch);
		Array<Vec2> outline = patch.polygon;
		UrbanParcel::normalize(outline);
		const Polygon shape{ outline };
		Array<const LandRoadMask*> adjacentRoads;
		const RectF parcelBounds = boundsOfPolygon(outline);
		for (const auto& road : roadMasks)
		{
			if (rectIntersects(parcelBounds.stretched(30), road.bounds)) { adjacentRoads << &road; }
		}
		auto clearOfRoad = [&](Vec2 position, double radius)
		{
			for (const auto* road : adjacentRoads)
			{
				if (Circle{ position, radius }.intersects(road->shape)) { return false; }
			}
			return true;
		};
		auto fits = [&](Vec2 position, double radius)
		{
			if (!shape.contains(position) || !clearOfRoad(position, radius)) { return false; }
			for (size_t side = 0; side < patch.polygon.size(); ++side)
			{
				const Vec2 a = patch.polygon[side], b = patch.polygon[(side + 1) % patch.polygon.size()];
				const Vec2 delta = b - a;
				const double fraction = Clamp((position - a).dot(delta) / Max(0.001, delta.lengthSq()), 0.0, 1.0);
				if (position.distanceFrom(a + delta * fraction) < radius) { return false; }
			}
			return true;
		};
		// A narrow concrete entrance joins the facade to the sidewalk, while the rear remains garden or service yard.
		if (groups.surfaces && building.type!=BuildingType::None && building.type!=BuildingType::Farmland
			&& building.type!=BuildingType::Parking && !isCompleteSiteBuilding(building.type))
		{
			const Vec2 facade=center-inward*(half-.05);
			Optional<ParcelAccessGeometry::Connection> connection;
			const bool pairedShops=buildingModelLayout(building.type,chunk.coord.x*ZONE_CELLS+col,chunk.coord.y*ZONE_CELLS+row).paired();
			// 2棟が並ぶ敷地は、両方の入口が道路へ届くよう前面をすべて舗装する。
			const double width=isResidentialBuildingType(building.type) || building.type==BuildingType::UrbanHousePair ? 1.4 : (pairedShops ? building.frontage()-.3 : 2.2);
			for (const auto* road : adjacentRoads)
			{
				if (road->facility || Abs(road->roadHeight-world.sampleHeight(static_cast<float>(facade.x),static_cast<float>(facade.y)))>4) { continue; }
				const auto candidate=ParcelAccessGeometry::connect(facade,-inward,width,road->footprint);
				if (!candidate || (connection && candidate->distance>=connection->distance)) { continue; }
				// 玄関からの舗装は自分の敷地内だけを通す。隣地や別の宅地を横切る長い通路は作らない。
				bool ownLot=true;
				for (double step=.5;step<candidate->distance-.3 && ownLot;step+=1.0)
				{
					const Vec2 point=facade-inward*step;
					ownLot=shape.contains(point) || !clearOfRoad(point,.3);
				}
				if (ownLot) { connection=candidate; }
			}
			// 旗竿地は敷地境界に確保した間口から玄関まで舗装し、庭と通路を区別する。
			bool paved = false;
			if (isResidentialBuildingType(building.type))
			{
				const Vec2 side = along * 1.1;
				for (size_t i = 0; i < outline.size(); ++i)
				{
					const Vec2 a = outline[i] - facade, b = outline[(i + 1) % outline.size()] - facade;
					const double depth = -Max(a.dot(inward), b.dot(inward));
					if (depth < 8. || a.dot(along) > -1.1 || b.dot(along) < 1.1) { continue; }
					const Vec2 mouth = facade - inward * (depth - .01);
					Array<Vec2> strip{ mouth - side, mouth + side, facade + side, facade - side };
					const Polygon path{ strip };
					if (!path || !Geometry2D::Subtract(path, shape).isEmpty()) { continue; }
					connection = ParcelAccessGeometry::Connection{ std::move(strip), depth };
					paved = true;
					break;
				}
			}
			if (connection)
			{
				LandPatch entrance=patch;entrance.type=LandPatchType::ParcelAsphalt;entrance.elevationOffset=Max(patch.elevationOffset+.012f,.035f);
				entrance.polygon=std::move(connection->polygon);
				appendLandPatchSurface(groups[paved ? 119 : 100],world,entrance,roadMasks);
			}
		}
		if (groups.planting && (building.type == BuildingType::MidApartment || building.type == BuildingType::LowApartment))
		{
			// 団地や集合住宅の敷地は、住棟の間と外周に植えた高木で囲まれる。
			constexpr double kCourtyardTreeSpacing = 7.0;
			constexpr double kCourtyardTreeInset = 2.4;
			constexpr double kCourtyardTreeClearance = 2.0;
			for (size_t side = 0; side < patch.polygon.size(); ++side)
			{
				const Vec2 a = patch.polygon[side], b = patch.polygon[(side + 1) % patch.polygon.size()];
				const Vec2 midpoint = (a + b) * 0.5;
				// 道路に面した辺は駐車場・出入口として空ける。
				if ((midpoint - center).dot(inward) < -half * 0.5) { continue; }
				const double length = a.distanceFrom(b);
				const Vec2 toCenter = (center - midpoint).normalized();
				for (double distance = kCourtyardTreeSpacing * 0.5; distance < length; distance += kCourtyardTreeSpacing)
				{
					const Vec2 position = a.lerp(b, distance / length) + toCenter * kCourtyardTreeInset;
					if (!fits(position, kCourtyardTreeClearance) || position.distanceFrom(center) < half + 2.5) { continue; }
					appendParkTree(groups, position, world.sampleHeight(static_cast<float>(position.x), static_cast<float>(position.y)),
						patch.materialVariant + static_cast<uint32>(side * 17 + distance), 1.6);
				}
			}
		}
		if (groups.planting && (building.type == BuildingType::RuralHouse || building.type == BuildingType::VillageHouse))
		{
			// 平野の農家は、裏と片側を杉・欅の屋敷林で囲み、田んぼの中で木立のかたまりに見える。
			constexpr double kWindbreakSpacing = 3.4;
			constexpr double kWindbreakOutset = 1.2;
			constexpr double kWindbreakRoadClearance = 2.6;
			const double sideSign = (patch.materialVariant & 1u) ? 1.0 : -1.0;
			for (size_t side = 0; side < patch.polygon.size(); ++side)
			{
				const Vec2 a = patch.polygon[side], b = patch.polygon[(side + 1) % patch.polygon.size()];
				const Vec2 midpoint = (a + b) * 0.5, offset = midpoint - center;
				const bool rear = offset.dot(inward) > half * 0.5;
				const bool flank = offset.dot(along) * sideSign > half * 0.5 && offset.dot(inward) > -half * 0.5;
				if (!rear && !flank) { continue; }
				const double length = a.distanceFrom(b);
				const Vec2 toCenter = (center - midpoint).normalized();
				for (double distance = kWindbreakSpacing * 0.5; distance < length; distance += kWindbreakSpacing)
				{
					// 屋敷林は敷地境界の生垣の外側に列植し、建物と道路には枝を掛けない。
					const Vec2 position = a.lerp(b, distance / length) - toCenter * kWindbreakOutset;
					if (!clearOfRoad(position, kWindbreakRoadClearance) || position.distanceFrom(center) < half + 2.0) { continue; }
					const uint32 variation = patch.materialVariant * 2654435761u + static_cast<uint32>(side * 31 + distance);
					const double height = 11.0 + (variation % 7) * 0.9;
					appendLandscapeTree(groups, position, world.sampleHeight(static_cast<float>(position.x), static_cast<float>(position.y)),
						variation, 5.0, height, (variation % 3) != 0);
				}
			}
		}
		// 畑の最初の辺は家の裏口に接する。畦の前に木戸一枚分の切れ目を残す。
		Optional<Vec2> fieldGate;
		if (building.type==BuildingType::Detached)
		{
			for (const auto& field : chunk.landPatches)
			{
				if (field.type!=LandPatchType::FarmField || field.materialVariant!=(patch.materialVariant&0x7fffffffu)
					|| field.polygon.size()!=4) { continue; }
				const auto& q=field.polygon;
				if (q[3].distanceFromSq(q[0])<1.) { continue; }
				const Vec2 gate=(q[0]+q[1])*.5-(q[3]-q[0]).normalized()*.85;
				if (gate.distanceFromSq(center)<Square(42.)) { fieldGate=gate; break; }
			}
		}
		// Side and rear boundaries leave the original model's street entrance unobstructed.
		const auto appendBoundary = [&](int materialKey, float height, float thickness)
		{
			for (size_t side = 0; groups.surfaces && side < patch.polygon.size(); ++side)
			{
				const Vec2 a = patch.polygon[side], b = patch.polygon[(side + 1) % patch.polygon.size()];
				const Vec2 midpoint = (a + b) * 0.5;
				if ((midpoint - center).dot(inward) < -half + 0.4) { continue; }
				const double length = a.distanceFrom(b);
				const bool gate=fieldGate && fieldGate->distanceFromSq(midpoint)<.01;
				const double run=gate ? length-1.26 : length;
				const int pieces=gate ? 2*Max(1,static_cast<int>(Ceil(run/6.))) : Max(1,static_cast<int>(Ceil(run/3.)));
				for (int segment = 0; segment < pieces; ++segment)
				{
					const double alongEdge=run*(segment+.5)/pieces+(gate && segment>=pieces/2 ? 1.26 : 0.);
					const Vec2 position = a.lerp(b,alongEdge/Max(.001,length));
					if (!clearOfRoad(position, run / pieces * 0.5 + 0.18)) { continue; }
					appendRotatedBox(groups[materialKey], static_cast<float>(position.x),
						world.sampleHeight(static_cast<float>(position.x), static_cast<float>(position.y)) + height * 0.5f,
						static_cast<float>(position.y), static_cast<float>(run / pieces), height, thickness,
						static_cast<float>(Atan2(b.y - a.y, b.x - a.x)));
				}
			}
		};
		// 戸建ての余白に合わせて主木から小さな庭木へ順に試す。玄関正面は空ける。
		if (building.type == BuildingType::Detached || building.type == BuildingType::UrbanHousePair)
		{
			const uint32 seed = cellVisualHash(chunk.coord, col, row, patch.materialVariant);
			const auto drive=HomeDriveway::from(building,center,patch);
			if (building.type==BuildingType::Detached)
			{
				appendHomeFront(groups,world,building,patch,center,along,inward,seed,drive,fits);
			}
			const bool hedge = patch.type == LandPatchType::GardenSoil || seed % 4u == 0;
			if (hedge) { appendBoundary(106, .92f, .42f); }
			else { appendBoundary(123, .60f, .12f); }
			const auto inPassage=[&](Vec2 point,double radius)
			{
				if (!fieldGate) { return false; }
				const Vec2 span=*fieldGate-center;
				const double t=Clamp((point-center).dot(span)/Max(span.lengthSq(),.001),0.,1.);
				return point.distanceFromSq(center+span*t)<Square(radius);
			};
			Array<Vec2> gardens;
			double rear=0;
			for (const Vec2 p : patch.polygon) { rear=Max(rear,(p-center).dot(inward)); }
			const double sideBias=(seed&1u) ? -1. : 1.;
			if (building.type==BuildingType::Detached && (seed>>7)%5!=0)
			{
				// 物置と畝を片側に寄せ、家から庭の奥へ抜ける余白をつくる。
				const double start=Min(half+17.5,rear-2.24);
				for (int i=0;i<3 && start>=half+2.6;++i)
				{
					const double x=sideBias*(i==0 ? 2.45 : i==1 ? -2.45 : 0.);
					for (double z=start;z>=half+2.6;z-=.65)
					{
						const Vec2 c=center+along*x+inward*z;
						if (inPassage(c,2.18)) { continue; }
						if (!fits(c,2.23) || gardens.any([&](Vec2 q){return q.distanceFromSq(c)<Square(4.6);})) { continue; }
						if (Abs(world.sampleHeight(static_cast<float>(c.x),static_cast<float>(c.y))
							-world.sampleHeight(static_cast<float>(c.x+inward.x*1.8),static_cast<float>(c.y+inward.y*1.8)))>.14) { continue; }
						appendKitchenGarden(groups,world,c,building.angle,seed+47*i,gardens.isEmpty() && (seed>>9)%5<2);
						gardens << c;
						break;
					}
					if (gardens.size()>=2 || (!gardens.isEmpty() && seed%4!=0)) { break; }
				}
			}
			// 裏庭の深い家には、軒先から畑や物置へ続く踏み石を並べる。
			if (groups.surfaces && rear-half>6. && (fieldGate || seed%3==0))
			{
				const Vec2 start=center+inward*(half+.64);
				const Vec2 end=fieldGate.value_or(center+inward*(rear-2.8));
				const int count=Max(1,static_cast<int>(Ceil(start.distanceFrom(end)/.71)));
				for (int i=0;i<count;++i)
				{
					const Vec2 pos=start.lerp(end,static_cast<double>(i)/count);
					if (!fits(pos,.46) || gardens.any([&](Vec2 q){return q.distanceFromSq(pos)<Square(2.25);})) { break; }
					const float x=static_cast<float>(pos.x),z=static_cast<float>(pos.y);
					appendRotatedBox(groups[117],x,world.sampleHeight(x,z)+patch.elevationOffset+.018f,z,.69f,.08f,.46f,building.angle);
				}
			}
			if (!groups.planting || (seed % 7u == 0 && rear-half<6.)) { return; }
			const int limit = 1 + static_cast<int>((seed >> 6) % (hedge ? 3u : 2u));
			std::array<Vec2,3> planted;
			int count = 0;
			for (const double width : {5.4, 3.6, 2.1})
			{
				// 用地内の樹冠は塀際まで使い、幹と枝は屋根や車路から離す。
				const double margin = width*.53+.24;
				for (int n = 0; n < 10; ++n)
				{
					const int i = n<4 ? n+6 : (n-4+static_cast<int>(seed%6u))%6;
					const uint32 variation = cellVisualHash(chunk.coord, col, row, seed + i);
					const double side = (i % 2 == 0) ? -1. : 1.;
					const double offset = half * (.58 + .30 * (variation % 101u) / 100.);
					const double z=rear-margin-.22-(i>=8 ? 3.65 : 0.);
					if (i>=6 && z<half+margin+.55) { continue; }
					const Vec2 position = i>=6 ? center+inward*z+along*(side*sideBias*(i<8 ? 2.06 : 1.4))
						: i < 2 ? center + inward * (half + margin) + along * (side * offset)
						: center + along * (side * (half + margin)) + inward * (i < 4 ? offset : -offset);
					if (!fits(position, margin) || inPassage(position,margin+.48)) { continue; }
					if (drive && Abs((position-drive->center).dot(along))<margin+1.5
						&& (position-drive->center).dot(inward)<margin+2.67) { continue; }
					bool crowded=gardens.any([&](Vec2 p){return p.distanceFromSq(position)<Square(margin+2.23);});
					for (int j = 0; j < count; ++j) { crowded |= position.distanceFrom(planted[j]) < margin+2.25; }
					if (crowded) { continue; }
					const double height = width * (1.04 + .065 * ((variation >> 8) % 10u));
					appendLandscapeTree(groups, position, world.sampleHeight(static_cast<float>(position.x),static_cast<float>(position.y)),
						variation, width, height, variation % 9u == 0);
					// 庭木の根元は数株の常緑低木を寄せる。踏み石と塀には枝を出さない。
					if (width>2.6 && (variation>>7)%5)
					{
						for (uint32 j=0;j<3;++j)
						{
							const uint32 salt=variation+j*131u;
							const float angle=(variation%17)*.37f+j*1.64f;
							const Vec2 pos=position+Vec2{Cos(angle),Sin(angle)}*(.74+(salt%7)*.075);
							const float size=.86f+((salt>>2)%9)*.113f;
							if (Abs((pos-center).dot(along))<size*.5+.47 || inPassage(pos,size*.5+.55) || !fits(pos,size*.55+.15)) { continue; }
							const float x=static_cast<float>(pos.x),z2=static_cast<float>(pos.y);
							groups.trees << TreeInstance{{Float4{x,world.sampleHeight(x,z2),z2,size},
								Float4{size*(.48f+(salt%5)*.086f),Cos(angle),Sin(angle),0}},
								TreeInstanceRenderer::kShrubModel,static_cast<uint8>(salt%2)};
						}
					}
					planted[count++] = position;
					if (count == limit) { return; }
				}
			}
		}
		else if (patch.type == LandPatchType::GardenSoil && customerLots.isEmpty())
		{
			appendBoundary(123, 0.60f, 0.12f);
			for (int index = 0; groups.planting && index < 4; ++index)
			{
				const Vec2 position = center + inward * (half + 4.0 + (index / 2) * 5.0)
					+ along * ((index % 2 == 0 ? -1 : 1) * (2.8 + (patch.materialVariant % 7) * 0.12));
				if (fits(position, TreeGeometry::horizontalClearance(4.8*1.06)) && ((patch.materialVariant >> index) & 3u) != 0)
				{
					appendParkTree(groups, position, world.sampleHeight(static_cast<float>(position.x), static_cast<float>(position.y)), patch.materialVariant + index, chunk.isUrbanizationArea ? 1.0 : 2.0);
				}
			}
		}
		else if (patch.type == LandPatchType::ParcelAsphalt && (building.type == BuildingType::LowApartment || building.type == BuildingType::MidApartment || building.type == BuildingType::HighApartment))
		{
			// 集合住宅の敷地は、隣地との境をブロック塀かフェンスで、玄関の両脇を低い植え込みで区切る。
			appendBoundary(123, 0.90f, 0.12f);
			for (const double side : { -1.0, 1.0 })
			{
				const Vec2 position = center - inward * (half + .55) + along * (side * half * .62);
				if (!groups.surfaces || !clearOfRoad(position, .5)) { continue; }
				appendRotatedBox(groups[106], static_cast<float>(position.x),
					world.sampleHeight(static_cast<float>(position.x), static_cast<float>(position.y)) + .35f,
					static_cast<float>(position.y), static_cast<float>(half * .62), .70f, .60f, building.angle);
			}
		}
		else if (groups.surfaces && building.type == BuildingType::Office)
		{
			// 事務所ビルの足元は、入口を空けて両脇に縁石付きの植え込みを置く。
			for (const double side : { -1.0, 1.0 })
			{
				const Vec2 position = center - inward * (half + .55) + along * (side * half * .66);
				if (!clearOfRoad(position, .5)) { continue; }
				const float ground = world.sampleHeight(static_cast<float>(position.x), static_cast<float>(position.y));
				const float length = static_cast<float>(half * .52);
				appendRotatedBox(groups[102], static_cast<float>(position.x), ground + .15f, static_cast<float>(position.y), length, .30f, .80f, building.angle);
				appendRotatedBox(groups[106], static_cast<float>(position.x), ground + .50f, static_cast<float>(position.y), length - .2f, .45f, .60f, building.angle);
			}
		}
		// 高層ビルの模型には前庭も含まれる。その奥に残る敷地だけを使う。
		const bool tower = building.type == BuildingType::OfficeTower;
		if (tower)
		{
			const auto& site=kOfficeTowerShapes[building.towerVariant(chunk.coord.x*ZONE_CELLS+col,chunk.coord.y*ZONE_CELLS+row)];
			const auto parking=ParkingLayout::from(chunk,patch);
			const bool drive=parking && parking->sideGate;
			// 高木・縁石・腰掛けをまとめた植栽帯。建物の実際の側面から測り、正面の出入口は塞がない。
			const auto planter=[&](Vec2 at,double room,bool lateral,uint32 variation)
			{
				const double width=Min(4.35,(room-2.15)/1.1);
				if (width<1.55 || !fits(at,TreeGeometry::horizontalClearance(width))) { return; }
				const float ground=world.sampleHeight(static_cast<float>(at.x),static_cast<float>(at.y));
				if (groups.planting) { appendLandscapeTree(groups,at,ground+.21f,variation,width,width*1.36+1.65,false); }
				if (!groups.surfaces) { return; }
				const auto piece=[&](int material,Vec2 pos,float y,float w,float h,float d)
				{
					appendRotatedBox(groups[material],static_cast<float>(pos.x),ground+y,static_cast<float>(pos.y),
						lateral?d:w,h,lateral?w:d,building.angle);
				};
				piece(117,at,.20f,3.65f,.38f,2.16f);
				piece(106,at,.45f,3.40f,.40f,1.95f);
				const Vec2 bench=at+(lateral ? along : -inward)*1.27;
				piece(108,bench,.25f,1.82f,.43f,.25f);
				piece(105,bench,.50f,2.70f,.10f,.48f);
			};
			const uint32 seed=cellVisualHash(chunk.coord,col,row,patch.materialVariant);
			const double rear=half-site.rearEdge;
			if (!drive && rear>4.5)
			{
				for (int i=-2; i<=2; ++i)
				{
					const Vec2 pos=center+along*(i*5.8)+inward*(site.rearEdge+rear*.5);
					planter(pos,rear,false,seed+static_cast<uint32>(i+2)*11);
				}
			}
			const double gap=half-site.siteHalfWidth;
			if (gap>3.6)
			{
				for (const double side : {-1.,1.})
				{
					if (drive && side>0) { continue; }
					const Vec2 rowCenter=center+along*(side*(site.siteHalfWidth+gap*.5));
					for (int i=0; i<5; ++i)
					{
						const double z=-half+3.5+i*6.25;
						if (z>site.rearEdge-2. || (side>0 && parking && i==0)) { continue; }
						planter(rowCenter+inward*z,gap,true,seed+static_cast<uint32>(i)*13+(side>0 ? 7u : 0u));
					}
				}
			}
			return;
		}
		// 乗降に使う車室だけを描く。砂利敷きの敷地では車路と駐車列だけを舗装する。
		if (groups.surfaces)
		{
			for (const auto& lot : customerLots)
			{
				if (patch.type != LandPatchType::ParcelAsphalt)
				{
					LandPatch pad = patch;
					pad.type = LandPatchType::ParcelAsphalt;
					pad.elevationOffset += .012f;
					pad.polygon = lot.outline();
					if (lot.sideGate)
					{
						const Vec2 gate = lot.gate(), offset = lot.along * ParkingLayout::kGateHalf;
						const Vec2 turn = gate + lot.entranceDirection() * lot.approach;
						const Vec2 far = lot.entranceDirection() * lot.width;
						const Vec2 end = lot.mouth + lot.along*lot.length - far*.5;
						pad.polygon = {gate-offset,gate+offset,turn+offset,end,end+far,turn-offset+far};
					}
					appendLandPatchSurface(groups[119],world,pad,roadMasks);
				}
				appendParkingStalls(groups,world,patch,roadMasks,lot);
			}
		}
		if (building.type == BuildingType::Shop || building.type == BuildingType::Office || building.type == BuildingType::Factory)
		{
			if (customerLots.any([](const ParkingLayout& lot){ return lot.loading; })) { return; }
			const bool through = customerLots.any([](const ParkingLayout& lot) { return !!lot.sideGate; });
			const uint32 seed = cellVisualHash(chunk.coord, col, row, patch.materialVariant);
			// 道路と反対側の敷地境界に植え込みを残す。駐車列のある店はその奥に限定する。
			if (!groups.planting || seed % 4u == 0) { return; }
			const double depth = through ? 13.5 : 5.;
			for (const double side : {-1.,1.})
			{
				const uint32 variation = seed + (side > 0 ? 31u : 0u);
				const double width = 3.3 + (variation % 9u) * .23;
				const Vec2 tree = center + inward * (half + depth) + along * (side * half * .65);
				if (!fits(tree, TreeGeometry::horizontalClearance(width))) { continue; }
				appendLandscapeTree(groups, tree, world.sampleHeight(static_cast<float>(tree.x),static_cast<float>(tree.y)),
					variation, width, width * 1.64, false);
			}
		}
	}
	/// @brief Build a bounded per-chunk index once; each entry path queries only intersecting32m cells.
	template<class HeightSource>
	struct ResidentialAccessIndex
	{
		struct Item { int64 owner=-1; RectF bounds; Array<Vec2> outline; };
		Array<Item> items;
		HashTable<Point,Array<size_t>> cells;
		HashTable<int64,Array<const LandPatch*>> parcels;
		ResidentialAccessIndex(const HeightSource& world,const Chunk& chunk,const Array<LandRoadMask>& masks)
		{
			const RectF region{chunk.coord.x*CHUNK_SIZE-32,chunk.coord.y*CHUNK_SIZE-32,CHUNK_SIZE+64,CHUNK_SIZE+64};
			const auto add=[&](int64 owner,Array<Vec2> outline)
			{
				if (outline.size()<3) { return; } const RectF bounds=boundsOfPolygon(outline);
				if (!bounds.intersects(region)) { return; }
				const size_t id=items.size(); items << Item{owner,bounds,std::move(outline)};
				const int x0=static_cast<int>(Floor(Max(bounds.x,region.x)/32)),x1=static_cast<int>(Floor(Min(bounds.x+bounds.w,region.x+region.w)/32));
				const int z0=static_cast<int>(Floor(Max(bounds.y,region.y)/32)),z1=static_cast<int>(Floor(Min(bounds.y+bounds.h,region.y+region.h)/32));
				for (int z=z0;z<=z1;++z) for (int x=x0;x<=x1;++x) { cells[{x,z}] << id; }
			};
			for (const auto& mask : masks) { add(-1,mask.footprint); }
			for (int z=Max(0,chunk.coord.y-1);z<=Min(WORLD_CHUNKS-1,chunk.coord.y+1);++z)
				for (int x=Max(0,chunk.coord.x-1);x<=Min(WORLD_CHUNKS-1,chunk.coord.x+1);++x)
				{
					const auto* source=world.getChunk({x,z}); if (!source) { continue; }
					for (const auto& patch : source->landPatches)
					{
						// Worker snapshots hold copies, so identify the resident chunk by coordinate.
						if (source->coord==chunk.coord && patch.sourceParcelKey>=0 && patch.polygon.size()>=3) { parcels[patch.sourceParcelKey] << &patch; }
						add(patch.sourceParcelKey,patch.polygon);
					}
					for (int row=0;row<ZONE_CELLS;++row) for (int col=0;col<ZONE_CELLS;++col)
					{
						const auto& building=source->buildingGrid[{col,row}];
						if (building.type==BuildingType::None || building.type==BuildingType::Farmland) { continue; }
						const Vec2 center{x*CHUNK_SIZE+(col+.5)*16+building.offsetX,z*CHUNK_SIZE+(row+.5)*16+building.offsetZ};
						const auto footprint=ParcelGeometry::rectangle(center,building.frontage()*.5+.1,building.depth()*.5+.1,building.angle);
						add(ZoneGrid::zoneCellKey({x,z},col,row),Array<Vec2>{footprint.begin(),footprint.end()});
					}
				}
		}
		Array<Array<Vec2>> query(RectF bounds,int64 owner) const
		{
			Array<Array<Vec2>> result; HashSet<size_t> seen;
			for (int z=static_cast<int>(Floor(bounds.y/32));z<=static_cast<int>(Floor((bounds.y+bounds.h)/32));++z)
				for (int x=static_cast<int>(Floor(bounds.x/32));x<=static_cast<int>(Floor((bounds.x+bounds.w)/32));++x)
				{
					const auto found=cells.find({x,z}); if (found==cells.end()) { continue; }
					for (const auto id : found->second)
					{
						if (!seen.insert(id).second) { continue; } const auto& item=items[id];
						if (item.owner!=owner && item.bounds.intersects(bounds)) { result << item.outline; }
					}
				}
			return result;
		}
	};

	/// @brief Join a verified residential doorway to its assigned street without changing ownership.
	template<class HeightSource,class RoadSource>
	int appendResidentialAccess(LandscapeGeometry& groups,const HeightSource& world,const RoadSource& roads,
		const Chunk& chunk,int col,int row,const Building& building,Vec2 center,
		const Array<ResidentialParcelAccess::Entry>& entrances,const ResidentialAccessIndex<HeightSource>& index,Array<WorldRenderer::ResidentialAccessRecord>& acceptedEntries)
	{
		const auto* edge=roads.getEdge(building.edgeId); const auto curve=roads.getBezier(building.edgeId);
		if (!edge || !curve || edge->tunnel || edge->useElevation || !edge->hasRoadLanes() || curve->totalLength<.1f) { return 0; }
		const int64 key=ZoneGrid::zoneCellKey(chunk.coord,col,row);
		const auto owned=index.parcels.find(key); if (owned==index.parcels.end()) { return 0; }
		const auto& own=owned->second;
		int built=0;
		const Vec2 outward{Sin(building.angle),-Cos(building.angle)};
		for (const auto& entry : entrances)
		{
			const Vec2 entrance=entry.point;
			// Search only the assigned edge; a nearby unrelated road is never an access substitute.
			const auto distance=[&](float arc) { const Vec3 p=curve->positionAt(arc); return entrance.distanceFromSq(Vec2{p.x,p.z}); };
			int best=0; double minimum=distance(0);
			for (int sample=1;sample<=32;++sample) { const double value=distance(curve->totalLength*sample/32); if (value<minimum) { minimum=value;best=sample; } }
			float low=curve->totalLength*Max(0,best-1)/32,high=curve->totalLength*Min(32,best+1)/32;
			for (int iteration=0;iteration<18;++iteration) { const float a=low+(high-low)/3,b=high-(high-low)/3; if (distance(a)<distance(b)) { high=b; } else { low=a; } }
			const float arc=(low+high)*.5f; const Vec3 point=curve->positionAt(arc);
			const Vec2 roadPoint{point.x,point.z}; const Vec3 tangent=curve->tangentAt(arc);
			const Vec2 right=Vec2{tangent.z,-tangent.x}.normalized();
			const auto range=RoadGeometry::structuralRangeAt(*edge,arc/curve->totalLength); if (!range.valid) { continue; }
			const bool onRight=(center-roadPoint).dot(right)>=0;
			bool covered=false;
			for (const auto& part : edge->parts)
			{
				if (!RoadGeometry::isStructuralStrip(part) || part.type!=RoadPartType::RoadsideGutter || part.defId!=U"roadside_gutter_covered_concrete") { continue; }
				const float outer=RoadGeometry::partOffsetAt(part,arc/curve->totalLength,!onRight);
				covered |= Abs(outer-(onRight ? range.right : range.left))<.001;
			}
			if (!covered) { continue; } // Proper raised sidewalks and unknown asset profiles keep their existing treatment.
			const double roadTop=RoadGeometry::surfaceY(*edge,point,world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.z)))+.010;
			const Vec2 roadEnd=roadPoint+right*(onRight ? range.right+.01 : range.left-.01);
			const Vec2 approach=roadEnd-entrance;
			if (approach.lengthSq()<.04 || approach.normalized().dot(outward)<Cos(35_deg)) { continue; }
			if (Abs(world.sampleHeight(static_cast<float>(roadEnd.x),static_cast<float>(roadEnd.y))-point.y)>.15) { continue; }
			const RectF bounds{Min(entrance.x,roadEnd.x)-1,Min(entrance.y,roadEnd.y)-1,Abs(entrance.x-roadEnd.x)+2,Abs(entrance.y-roadEnd.y)+2};
			if (!ResidentialParcelAccess::insideMaskDomain(bounds,RectF{chunk.coord.x*CHUNK_SIZE,chunk.coord.y*CHUNK_SIZE,CHUNK_SIZE,CHUNK_SIZE})) { continue; }
			const auto obstacles=index.query(bounds,key);
			// A continuous dry walking surface follows the same sampled terrain as the parcel.
			bool terrainSafe=true; std::array<float,3> previous{};
			const Vec2 lateral=Vec2{-approach.y,approach.x}.normalized();
			const int samples=Max(1,static_cast<int>(Ceil(approach.length()/.5)));
			for (int sample=0;sample<=samples && terrainSafe;++sample)
			{
				for (int side=0;side<3;++side)
				{
					const Vec2 p=entrance.lerp(roadEnd,static_cast<double>(sample)/samples)+lateral*((side-1)*ResidentialParcelAccess::kWidth*.5);
					const float height=world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y));
					terrainSafe &= height>=world.waterSurfaceHeight(p.x,p.y)+GenerationSettings::get().development_buildingFreeboard;
					if (sample>0 && Abs(height-previous[side])>approach.length()/samples*.12) { terrainSafe=false; }
					previous[side]=height;
				}
			}
			if (!terrainSafe) { continue; }
			for (const auto* parcel : own)
			{
				const auto outline=ResidentialParcelAccess::create(parcel->polygon,roadEnd,entrance,obstacles);
				if (!outline) { continue; }
				const auto mesh=ResidentialParcelAccess::ramp(roadEnd,entry,roadTop,[&](Vec2 point)
				{
					return static_cast<double>(world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y)));
				},parcel->elevationOffset,ResidentialParcelAccess::kWidth,parcel->polygon);
				if (!mesh) { continue; }
				appendMeshData(groups[117],*mesh);
				const size_t finalTop=mesh->vertices.size()-12;
				const Vec3 emittedRoad=(Vec3{mesh->vertices[0].pos}+Vec3{mesh->vertices[3].pos})*.5;
				const Vec3 emittedEntry=(Vec3{mesh->vertices[finalTop+1].pos}+Vec3{mesh->vertices[finalTop+2].pos})*.5;
				const Vec2 boundary=roadPoint+right*(onRight ? range.right : range.left);
				acceptedEntries << WorldRenderer::ResidentialAccessRecord{edge->id,key,building.type,
					{boundary.x,roadTop-.010,boundary.y},emittedRoad,emittedEntry,{entry.point.x,entry.height,entry.point.y}};
				++built;
				break;
			}
		}
		return built;
	}

	/// @brief 住宅地の小公園。表通りから入る通路の両脇に遊具と木陰を分ける。
	template<class HeightSource>
	void appendPocketPark(LandscapeGeometry& groups,const HeightSource& world,const Building& building,
		Vec2 center,uint32 seed,const Array<LandRoadMask>& roads)
	{
		const float angle=building.angle;
		const Vec2 along{Cos(angle),Sin(angle)},inward{-along.y,along.x};
		const double scale=Min(1.,Min(building.frontage(),building.depth())/10.);
		const double hand=(seed&4) ? 1. : -1.;
		const auto at=[&](double x,double z){return center+(along*(x*hand)+inward*z)*scale;};
		const auto ground=[&](Vec2 p){return world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y));};
		const auto paving=[&](int key,double x,double z,double w,double d,float lift)
		{
			LandPatch patch;
			patch.type=LandPatchType::ParcelGravel;
			patch.elevationOffset=lift;
			patch.polygon={at(x-w*.5,z-d*.5),at(x+w*.5,z-d*.5),at(x+w*.5,z+d*.5),at(x-w*.5,z+d*.5)};
			appendLandPatchSurface(groups[key],world,patch,roads);
		};
		const auto box=[&](int material,double x,double y,double z,double w,double h,double d)
		{
			const Vec2 p=at(x,z);
			appendRotatedBox(groups[material],static_cast<float>(p.x),ground(p)+static_cast<float>(y),
				static_cast<float>(p.y),static_cast<float>(w*scale),static_cast<float>(h),static_cast<float>(d*scale),angle);
		};
		// 表土も地形の三角形ごとに分割する。入口までの残りは敷地側の通路につなぐ。
		paving(114,0,-.46,8.35,6.42,.045f);
		paving(117,0,-4.04,2.,1.92,.06f);
		for (const double side : {-1.,1.})
		{
			for (const double x : {1.18,2.47,3.76}) { box(116,side*x,.38,-4.05,.09,.82,.09); }
			for (const double y : {.37,.76}) { box(116,side*2.47,y,-4.05,2.59,.065,.065); }
			// 奥は樹冠を重ねずに植え、横に細い低木の列を添える。
			const Vec2 tree=at(side*2.76,2.92);
			const double width=side<0 ? 4.12 : 3.42;
			if (roads.none([&](const auto& road){ return !TreeGeometry::clearOfCorridor(tree,width,road.shape); }))
			{
				appendLandscapeTree(groups,tree,ground(tree),seed+(side<0 ? 7u : 0u),width,
					(side<0 ? 5.9 : 4.3)+((seed>>8)%12)*.12,false);
			}
			for (int i=0;i<6;++i)
			{
				const Vec2 p=at(side*4.48,i*1.23-3.);
				appendLandscapeTree(groups,p,ground(p),seed+i,1.18,.91+(seed%5)*.06,false);
			}
		}
		const auto bench=[&](double x,double z)
		{
			for (const double leg : {-.67,.67})
			{
				box(116,x+leg,.27,z,.085,.45,.43);
				box(116,x+leg,.62,z+.18,.08,.64,.065);
			}
			for (const double dz : {-.15,0.,.15}) { box(105,x,.49,z+dz,1.94,.07,.13); }
			for (const double y : {.72,.88}) { box(105,x,y,z+.2,1.94,.13,.06); }
		};
		bench(1.79,1.92);
		if ((seed&1)==0) { bench(-1.83,1.92); }
		if (seed%3!=0)
		{
			// 左に砂場。四方に腰掛けられる縁を回す。
			paving(111,-2.12,-1.08,2.82,2.65,.109f);
			for (const double side : {-1.,1.})
			{
				box(102,-2.12,.14,-1.08+side*1.36,3.12,.23,.19);
				box(102,-2.12+side*1.46,.14,-1.08,.20,.23,2.52);
			}
		}
		if (seed%3!=1)
		{
			// 低い鉄棒と高い鉄棒。握り棒は支柱の頭を結ぶ。
			const double x=seed%3 ? 2.13 : -1.15;
			for (int i=0;i<3;++i)
			{
				const double h=i==0 ? 1.05 : 1.35;
				box(112,x+(i-1)*1.32,h*.5,-1.47,.083,h,.083);
				if (i<2) { box(107,x+(i-.5)*1.32,h-.05,-1.47,1.33,.045,.045); }
			}
		}
		// 入口脇の掲示板と小さな屋根。
		for (const double x : {2.54,3.49}) { box(105,x,.85,-3.68,.085,1.75,.085); }
		box(116,3.02,1.28,-3.68,1.05,.74,.092);
		box(107,3.02,1.26,-3.74,.86,.52,.022);
		box(105,3.02,1.72,-3.68,1.28,.075,.34);
	}

	template<class HeightSource>
	void appendUrbanLotDetails(LandscapeGeometry& groups, const Chunk& chunk, const HeightSource& world,
	                           int col, int row, const Building& building, float cx, float cz,
	                           float cellSize,const Array<LandRoadMask>& roadMasks)
	{
		// 駐車枠と外周柵は敷地側で描き、駐車車両は車両描画に任せる。
		if (building.type == BuildingType::Parking)
		{
			return;
		}
		const uint32 hash = cellVisualHash(chunk.coord, col, row, static_cast<uint32>(building.type));
		const float angle = building.angle;
		const float baseY = world.sampleHeight(cx, cz);
		const float lotSize = cellSize * (0.74f + static_cast<float>((hash >> 3) % 3u) * 0.010f);
		const bool commercialLike = (building.type == BuildingType::Shop || building.type == BuildingType::Office
			|| building.type == BuildingType::Factory || building.type == BuildingType::PublicFacility);
		if (commercialLike)
		{
			const float size = lotSize * .36f;
			appendRotatedBox(groups[120], cx, baseY + .020f, cz, size, .035f, size * .42f, angle);
		}

		const float cosA = Math::Cos(angle);
		const float sinA = Math::Sin(angle);
		auto worldOffset = [&](float lx, float lz)
		{
			return Vec2{ cx + lx * cosA - lz * sinA, cz + lx * sinA + lz * cosA };
		};

		if (building.type == BuildingType::ParkBuilding)
		{
			appendPocketPark(groups,world,building,{cx,cz},hash,roadMasks);
			return;
		}

		const float frontageZ = -lotSize * 0.43f;
		if (commercialLike)
		{
			appendRotatedBox(groups[119], cx, baseY + 0.040f, cz, lotSize * 0.52f, 0.025f, lotSize * 0.28f, angle);
			const Vec2 sign = worldOffset(lotSize * 0.34f, frontageZ);
			appendRotatedBox(groups[115], static_cast<float>(sign.x), baseY + 1.15f, static_cast<float>(sign.y), 0.16f, 2.30f, 0.16f, angle);
			appendRotatedBox(groups[112], static_cast<float>(sign.x), baseY + 2.45f, static_cast<float>(sign.y), 1.20f, 0.60f, 0.12f, angle);
		}
		else
		{
			if (((hash >> 9) % 100u) < 52u) appendRotatedBox(groups[101], cx, baseY + 0.030f, cz, lotSize * 0.34f, 0.018f, lotSize * 0.22f, angle);
			const Vec2 car = worldOffset(((hash >> 11) & 1u) ? lotSize * 0.25f : -lotSize * 0.25f, lotSize * 0.30f);
			if (((hash >> 6) % 100u) < 52u)
			{
				appendRotatedBox(groups[100], static_cast<float>(car.x), baseY + 0.08f, static_cast<float>(car.y), 2.15f, 0.05f, 4.05f, angle);
				appendRotatedBox(groups[((hash >> 14) & 1u) ? 107 : 108], static_cast<float>(car.x), baseY + 0.32f,
					static_cast<float>(car.y), 1.55f, 0.44f, 3.10f, angle);
			}
			const Vec2 approach = worldOffset(0.0f, frontageZ * 0.54f);
			appendRotatedBox(groups[120], static_cast<float>(approach.x), baseY + 0.036f, static_cast<float>(approach.y),
				lotSize * 0.16f, 0.020f, lotSize * 0.70f, angle);
			if (((hash >> 27) % 100u) < 34u)
			{
				const Vec2 bin = worldOffset(-lotSize * 0.35f, frontageZ + 0.12f);
				appendRotatedBox(groups[117], static_cast<float>(bin.x), baseY + 0.28f, static_cast<float>(bin.y), 0.70f, 0.56f, 0.42f, angle);
			}
		}

		if ((hash % 100u) < 92u)
		{
			const float side = ((hash >> 8) & 1u) ? 1.0f : -1.0f;
			const Vec2 fence = worldOffset(side * lotSize * 0.38f,
				(static_cast<float>((hash >> 12) % 7u) - 3.0f) * 0.65f);
			appendRotatedBox(groups[102], static_cast<float>(fence.x), baseY + 0.34f, static_cast<float>(fence.y),
				0.18f, 0.68f, lotSize * 0.46f, angle);
		}

		if (((hash >> 5) % 100u) < 58u)
		{
			const float side = ((hash >> 17) & 1u) ? 1.0f : -1.0f;
			const Vec2 tree = worldOffset(side * lotSize * 0.36f,
				lotSize * (0.20f + static_cast<float>((hash >> 21) % 18u) * 0.012f));
			for (const auto& road : roadMasks) { if (!TreeGeometry::clearOfCorridor(tree,3,road.shape)) { return; } }
			appendParkTree(groups, tree, world.sampleHeight(static_cast<float>(tree.x), static_cast<float>(tree.y)), hash, 0.6);
		}


	}
	template<class HeightSource>
	void appendFarmlandDetails(LandscapeGeometry& groups, const Chunk& chunk, const HeightSource& world,
	                           int col, int row, float cx, float cz, float cellSize)
	{
		const uint32 hash = cellVisualHash(chunk.coord, col, row, 0xA6B4C893u);
		const float angle = ((hash & 1u) ? 0.0f : static_cast<float>(90.0_deg))
			+ static_cast<float>((static_cast<int>((hash >> 8) % 7u) - 3) * 0.015f);
		const float baseY = world.sampleHeight(cx, cz);
		const float fieldW = cellSize * (0.78f + static_cast<float>(hash % 18u) * 0.010f);
		const float fieldD = cellSize * (0.56f + static_cast<float>((hash >> 16) % 24u) * 0.010f);
		const int fieldKey = ((hash >> 5) % 100u < 42u) ? 113 : (((hash >> 10) & 1u) ? 104 : 114);
		appendRotatedBox(groups[fieldKey], cx, baseY + 0.025f, cz, fieldW, 0.05f, fieldD, angle);

		const float cosA = Math::Cos(angle);
		const float sinA = Math::Sin(angle);
		for (int i = -3; i <= 3; ++i)
		{
			const float lx = static_cast<float>(i) * fieldW * 0.135f;
			const float px = cx + lx * cosA;
			const float pz = cz + lx * sinA;
			appendRotatedBox(groups[(i == 0 && ((hash >> 20) & 1u)) ? 110 : 101], px, baseY + 0.065f, pz,
				0.18f, 0.045f, fieldD * 0.98f, angle);
		}
		for (int i = -1; i <= 1; ++i)
		{
			const float lz = static_cast<float>(i) * fieldD * 0.29f;
			const float px = cx - lz * sinA;
			const float pz = cz + lz * cosA;
			appendRotatedBox(groups[114], px, baseY + 0.055f, pz, fieldW * 0.94f, 0.035f, 0.16f, angle);
		}

		if (((hash >> 24) % 100u) < 34u)
		{
			const float px = cx + fieldW * 0.48f * cosA;
			const float pz = cz + fieldW * 0.48f * sinA;
			appendRotatedBox(groups[110], px, baseY + 0.05f, pz, 0.42f, 0.04f, fieldD, angle);
		}
	}
	template<class HeightSource>
	void appendBoxBuildingDetails(LandscapeGeometry& groups, const Chunk& chunk, const HeightSource& world,
	                              int col, int row, BuildingType type, float cx, float cz,
	                              float footprint, float height, float angle)
	{
		const uint32 hash = cellVisualHash(chunk.coord, col, row, static_cast<uint32>(type) ^ 0x712A4C3Du);
		const float baseY = world.sampleHeight(cx, cz);
		const float cosA = Math::Cos(angle);
		const float sinA = Math::Sin(angle);
		auto worldOffset = [&](float lx, float lz)
		{
			return Vec2{ cx + lx * cosA - lz * sinA, cz + lx * sinA + lz * cosA };
		};

		if (!isObjBuildingType(type))
		{
			appendRotatedBox(groups[103], cx, baseY + height + 0.08f, cz,
			                 footprint * 0.82f, 0.16f, footprint * 0.82f, angle);
		}

		if (type == BuildingType::Parking || type == BuildingType::ParkBuilding)
		{
			return;
		}

		const bool residential = isResidentialBuildingType(type);
		const bool shop = (type == BuildingType::Shop);
		const bool officeLike = (type == BuildingType::Office || type == BuildingType::PublicFacility);
		const int floorCount = Max(1, static_cast<int>(Floor(height / (residential ? 2.8f : 3.2f))));
		const int visibleFloors = Min(floorCount, residential ? 4 : 7);
		const float frontZ = -footprint * 0.515f;
		const float backZ = footprint * 0.515f;
		const float sideX = footprint * 0.515f;

		for (int floor = 0; floor < visibleFloors; ++floor)
		{
			const float y = baseY + 1.15f + static_cast<float>(floor) * (residential ? 2.65f : 3.0f);
			if (y > baseY + height - 0.55f) break;
			const int windowKey = ((hash >> (floor + 3)) & 1u) ? 116 : 102;
			const float rowWidth = footprint * (residential ? 0.20f : 0.16f);
			for (int w = -1; w <= 1; ++w)
			{
				const float lx = static_cast<float>(w) * footprint * 0.23f;
				const Vec2 front = worldOffset(lx, frontZ);
				appendRotatedBox(groups[windowKey], static_cast<float>(front.x), y, static_cast<float>(front.y),
					rowWidth, residential ? 0.56f : 0.76f, 0.10f, angle);
			}
			if (residential && floor > 0)
			{
				const Vec2 balcony = worldOffset(0.0f, frontZ - 0.18f);
				appendRotatedBox(groups[117], static_cast<float>(balcony.x), y - 0.20f, static_cast<float>(balcony.y),
					footprint * 0.68f, 0.12f, 0.28f, angle);
			}
			if (!residential)
			{
				const Vec2 left = worldOffset(-sideX, 0.0f);
				appendRotatedBox(groups[windowKey], static_cast<float>(left.x), y, static_cast<float>(left.y),
					0.10f, 0.66f, footprint * 0.44f, angle);
				const Vec2 right = worldOffset(sideX, 0.0f);
				appendRotatedBox(groups[windowKey], static_cast<float>(right.x), y, static_cast<float>(right.y),
					0.10f, 0.66f, footprint * 0.44f, angle);
			}
		}

		if (residential)
		{
			const bool ridgeAlongX = ((hash >> 23) & 1u) != 0u;
			const float roofBase = baseY + Max(2.7f, height - (type == BuildingType::Detached ? 1.05f : 0.55f));
			appendGableRoof(groups[103], cx, roofBase, cz, footprint * 0.96f, footprint * 0.86f,
				(type == BuildingType::Detached ? 1.15f : 0.55f), angle, ridgeAlongX);
			const Vec2 eave = worldOffset(0.0f, frontZ - 0.12f);
			appendRotatedBox(groups[103], static_cast<float>(eave.x), baseY + Min(height, 4.8f), static_cast<float>(eave.y),
				footprint * 0.84f, 0.12f, 0.42f, angle);
			const Vec2 unit = worldOffset(sideX + 0.16f, footprint * 0.22f);
			appendRotatedBox(groups[117], static_cast<float>(unit.x), baseY + 1.20f, static_cast<float>(unit.y),
				0.42f, 0.42f, 0.22f, angle);

			if (type == BuildingType::Detached)
			{
				const float wingSide = ((hash >> 4) & 1u) ? 1.0f : -1.0f;
				const Vec2 wing = worldOffset(wingSide * footprint * 0.42f, footprint * 0.10f);
				appendRotatedBox(groups[static_cast<int>(type)], static_cast<float>(wing.x), baseY + 1.15f, static_cast<float>(wing.y),
					footprint * 0.34f, 2.30f, footprint * 0.54f, angle);
				appendGableRoof(groups[103], static_cast<float>(wing.x), baseY + 2.30f, static_cast<float>(wing.y),
					footprint * 0.40f, footprint * 0.62f, 0.62f, angle, !ridgeAlongX);
				const Vec2 shed = worldOffset(-wingSide * footprint * 0.46f, footprint * 0.38f);
				appendRotatedBox(groups[117], static_cast<float>(shed.x), baseY + 0.58f, static_cast<float>(shed.y),
					1.25f, 1.16f, 1.70f, angle);
				appendRotatedBox(groups[103], static_cast<float>(shed.x), baseY + 1.22f, static_cast<float>(shed.y),
					1.45f, 0.16f, 1.95f, angle);
			}
		}

		if (shop)
		{
			const Vec2 sign = worldOffset(0.0f, frontZ - 0.10f);
			appendRotatedBox(groups[112], static_cast<float>(sign.x), baseY + Min(height * 0.74f, 3.15f), static_cast<float>(sign.y),
				footprint * 0.72f, 0.55f, 0.12f, angle);
			const Vec2 awning = worldOffset(0.0f, frontZ - 0.32f);
			appendRotatedBox(groups[118], static_cast<float>(awning.x), baseY + 2.25f, static_cast<float>(awning.y),
				footprint * 0.78f, 0.16f, 0.62f, angle);
			for (int d = -1; d <= 1; ++d)
			{
				const Vec2 door = worldOffset(static_cast<float>(d) * footprint * 0.22f, frontZ - 0.07f);
				appendRotatedBox(groups[116], static_cast<float>(door.x), baseY + 1.10f, static_cast<float>(door.y),
					footprint * 0.16f, 1.35f, 0.10f, angle);
			}
		}

		if (officeLike || type == BuildingType::Factory)
		{
			const Vec2 rear = worldOffset(0.0f, backZ + 0.10f);
			appendRotatedBox(groups[117], static_cast<float>(rear.x), baseY + Max(1.5f, height * 0.42f), static_cast<float>(rear.y),
				footprint * 0.36f, 0.38f, 0.24f, angle);
		}
	}
	/// @brief 住宅 OBJ を全 part 単色で描画する（シルエット用）
	void drawModelSilhouette(Model& model, const Mat4x4& worldMat, const ColorF& color)
	{
		const Transformer3D transform{ worldMat };
		for (const auto& obj : model.objects())
		{
			for (const auto& part : obj.parts)
				part.mesh.draw(color);
		}
	}
}

WorldRenderer::BuildingModelAsset& WorldRenderer::getBuildingModelAsset(BuildingType type, uint8 variant)
{
	// 建物種別ごとの OBJ/TOML を遅延ロードし、以後はモデルとスケールを共有キャッシュで再利用する。
	const uint32 key = (static_cast<uint32>(type) << 8) | static_cast<uint32>(variant);
	auto it = m_buildingModels.find(key);
	if (it != m_buildingModels.end())
	{
		return it->second;
	}

	String stem;
	if (!tryGetBuildingModelStemForVariant(type, variant, stem))
	{
		auto [inserted, _] = m_buildingModels.emplace(key, BuildingModelAsset{});
		return inserted->second;
	}
	const String subDir = buildingAssetSubDir(type);
	const String path = U"assets/buildings/{}/{}.obj"_fmt(subDir, stem);
	const String tomlPath = U"assets/buildings/{}/{}.toml"_fmt(subDir, stem);

	BuildingModelAsset asset;
	const TOMLReader toml{ tomlPath };
	if (toml)
	{
		asset.scale = parseModelScale(toml);
		asset.frontWall = toml[U"front_wall_z_m"].getOpt<float>();
		asset.ownEntrance = toml[U"own_entrance"].getOr<bool>(false);
		asset.signage = BuildingSignage::Mount::read(toml);
	}
	else
	{
		DebugLog::print(Format(U"[WorldRenderer] building TOML load failed: ", tomlPath, U" (scale fallback=", kDefaultModelScale, U")"));
	}

	const String distantPath = modelLodPath(path, 1);
	if (FileSystem::IsFile(distantPath))
	{
		asset.distantModel = Model{ distantPath };
		preloadModelTextures(asset.distantModel);
	}
	const String farPath = modelLodPath(path, 2);
	if (FileSystem::IsFile(farPath))
	{
		const Model farModel{farPath};
		preloadModelTextures(farModel);
		asset.farGeometry = loadModelMeshSource(farPath, farModel);
	}
	asset.path = path;
	asset.model = Model{ path };
	if (!asset.model.isEmpty())
	{
		preloadModelTextures(asset.model);
		const bool industrial = type == BuildingType::Factory || type == BuildingType::IndustrialWarehouse || type == BuildingType::FactoryHall;
		const bool commercialFront = type == BuildingType::Shop || type == BuildingType::NarrowShop || type == BuildingType::Office;
		if (type != BuildingType::Parking && !industrial && !isCompleteSiteBuilding(type) && (commercialFront || !asset.ownEntrance))
		{
			const auto& bounds = asset.model.boundingBox();
			const bool commercial = commercialFront;
			for (const bool narrow : {false,true})
			{
				if (narrow && !commercial) { continue; }
				const Float3 modelScale = buildingInstanceScale(type,bounds,asset.scale,narrow);
				const double width = bounds.size.x * modelScale.x;
				const double front = asset.frontWall.value_or(static_cast<float>(bounds.center.z-bounds.size.z*.5)) * modelScale.z;
				auto& frontages = narrow ? asset.narrowFrontages : asset.frontages;
				for (uint32 variation=0;variation<frontages.size();++variation)
				{
					HashTable<int,MeshData> materials;
					for (const auto& part : FrontageGeometry::build(width,front,commercial,variation,!asset.ownEntrance))
					{
						appendMeshData(materials[part.material],part.mesh);
					}
					for (const auto& [material,mesh] : materials)
					{
						frontages[variation] << BuildingBatch{material,detailColorForKey(material),Mesh{mesh}};
					}
				}
			}
		}
	}
	else
	{
		DebugLog::print(Format(U"[WorldRenderer] building model load failed: ", path));
	}

	auto [inserted, _] = m_buildingModels.emplace(key, std::move(asset));
	return inserted->second;
}

Optional<OrientedBox> WorldRenderer::buildingHitBox(const Chunk& chunk, const World& world,
                                                     int col, int row)
{
	if (col < 0 || col >= ZONE_CELLS || row < 0 || row >= ZONE_CELLS) return none;
	const Building& b = chunk.buildingGrid[{ col, row }];
	if (b.type == BuildingType::None || b.type == BuildingType::Farmland) return none;

	constexpr float cellSize  = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;
	const float footprint = buildingFootprintXZ(b.type);
	const Vec3 origin = chunk.worldOrigin();
	const float cx = static_cast<float>(origin.x + (col + 0.5) * cellSize) + b.offsetX;
	const float cz = static_cast<float>(origin.z + (row + 0.5) * cellSize) + b.offsetZ;

	if (isObjBuildingType(b.type))
	{
		const float gy = buildingBaseHeight(world,b,cx,cz);
		const int gx = chunk.coord.x * ZONE_CELLS + col;
		const int gz = chunk.coord.y * ZONE_CELLS + row;
		const auto layout = fittedLayout(b, gx, gz);
		const float yaw = -b.angle;
		if (layout.paired() || b.widthDm || b.depthDm)
		{
			// 2棟をまとめて1つの建物として選択できるよう、敷地幅と高い方の棟で囲む。
			double height = 0;
			for (const auto& item : layout)
			{
				const BuildingModelAsset& asset = getBuildingModelAsset(b.type, item.variant);
				const Box& lb = asset.model.boundingBox();
				height = Max(height, lb.size.y * buildingInstanceScale(b, lb, asset.scale, item.narrow).y);
			}
			if (height <= 0.0) return none;
			return OrientedBox{ Vec3{ cx, gy + height * 0.5, cz }, Vec3{ b.frontage(), height, b.depth() }, Quaternion::RotateY(yaw) };
		}
		BuildingModelAsset& asset = getBuildingModelAsset(b.type, layout.items[0].variant);
		if (asset.model.isEmpty()) return none;

		const Box& lb = asset.model.boundingBox();
		const float modelScale = normalizedObjScale(b.type, lb, asset.scale);
		return RenderDistance::transformBox(lb, modelScale, buildingModelYaw(b.angle), Vec3{cx,gy,cz});
	}

	if (b.type == BuildingType::Parking || b.type == BuildingType::ParkBuilding)
	{
		return none;
	}

	const float height = buildingHeight(b.type) * kLegacyBoxHeightScale;
	if (height <= 0.0f) return none;
	const int gx = chunk.coord.x * ZONE_CELLS + col;
	const int gz = chunk.coord.y * ZONE_CELLS + row;
	const float visualFootprint = footprint * boxBuildingFootprintScale(b.type, gx, gz);
	const float cy = world.sampleHeight(cx, cz) + height * 0.5f;
	return OrientedBox{ Vec3{ cx, cy, cz }, Vec3{ visualFootprint, height, visualFootprint },
	                   Quaternion::RotateY(-b.angle) };
}

void WorldRenderer::drawBuildingSilhouette(const Chunk& chunk, const World& world,
                                            int col, int row, const ColorF& color)
{
	if (col < 0 || col >= ZONE_CELLS || row < 0 || row >= ZONE_CELLS) return;
	if (m_renderDistance != RenderDistance::kDefault)
	{
		const auto bounds = buildingHitBox(chunk,world,col,row);
		if (!bounds || !buildingWithinRenderDistance(chunk,col,row,*bounds,m_buildingEye)) { return; }
	}
	const Building& b = chunk.buildingGrid[{ col, row }];
	if (b.type == BuildingType::None || b.type == BuildingType::Farmland) return;

	constexpr float cellSize  = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;
	const float footprint = buildingFootprintXZ(b.type);
	const Vec3 origin = chunk.worldOrigin();
	const float cx = static_cast<float>(origin.x + (col + 0.5) * cellSize) + b.offsetX;
	const float cz = static_cast<float>(origin.z + (row + 0.5) * cellSize) + b.offsetZ;

	if (isObjBuildingType(b.type))
	{
		const float gy = buildingBaseHeight(world,b,cx,cz);
		const int gx = chunk.coord.x * ZONE_CELLS + col;
		const int gz = chunk.coord.y * ZONE_CELLS + row;
		for (const auto& item : fittedLayout(b, gx, gz))
		{
			BuildingModelAsset& asset = getBuildingModelAsset(b.type, item.variant);
			if (asset.model.isEmpty()) { continue; }
			drawModelSilhouette(asset.model,
			                    (Mat4x4::Scale(buildingInstanceScale(b, asset.model.boundingBox(), asset.scale, item.narrow))
			                   * Mat4x4::RotateY(buildingModelYaw(b.angle))).translated(placedModelPosition(item, cx, gy, cz, b.angle)),
			                    color);
		}
		return;
	}

	if (b.type == BuildingType::Parking || b.type == BuildingType::ParkBuilding)
	{
		return;
	}

	const float height = buildingHeight(b.type) * kLegacyBoxHeightScale;
	if (height <= 0.0f) return;
	const int gx = chunk.coord.x * ZONE_CELLS + col;
	const int gz = chunk.coord.y * ZONE_CELLS + row;
	const float visualFootprint = footprint * boxBuildingFootprintScale(b.type, gx, gz);
	const float cy = world.sampleHeight(cx, cz) + height * 0.5f;

	// rebuildBuildingMeshes と同じパイプライン（MeshData::Box + 頂点手動回転）で描画する
	MeshData box = MeshData::Box(
		Float3{ cx, cy, cz },
		Float3{ visualFootprint, height, visualFootprint });
	rotateMeshY(box, cx, cz, b.angle);
	Mesh{ box }.draw(color);
}

Array<WorldRenderer::TerrainMeshData> WorldRenderer::buildLandscapeMeshData(const Chunk& chunk,
	const Array<TerrainSubtractionQuad>& quads, const Array<Chunk>& heightSnapshots,
	const RiverNetwork& rivers, const Array<Polygon>& sites, LandscapeBuildStats& stats,
	Array<TreeInstance>& trees, bool treesOnly, bool woodland, bool sourceWater)
{
	const Stopwatch timer{StartImmediately::Yes};
	struct HeightSnapshot
	{
		const Array<Chunk>& chunks;
		const Chunk* getChunk(Point coord) const
		{
			for(const auto& chunk:chunks) { if(chunk.coord==coord) { return &chunk; } }return nullptr;
		}
		float sampleHeight(float x, float z) const
		{
			const Point coord{static_cast<int>(Floor(x/CHUNK_SIZE)),static_cast<int>(Floor(z/CHUNK_SIZE))};
			for (const auto& snapshot : chunks)
			{
				if (snapshot.coord == coord) { return snapshot.getHeight(x,z); }
			}
			return 0.0f;
		}
	} heights{heightSnapshots};
	Array<LandRoadMask> masks;
	for (const auto& quad : quads)
	{
		const Vec2 center=quad.bounds.center();
		const Vec3 ground{center.x,heights.sampleHeight(static_cast<float>(center.x),static_cast<float>(center.y)),center.y};
		bool above=false;
		for (const auto& plane : quad.cutPlanes) { above|=plane.normal.y>.01 && plane.normal.dot(ground)>plane.offset+.01; }
		if (above) { continue; }
		Array<Vec2> outline = quad.footprint;
		UrbanParcel::normalize(outline);
		masks << LandRoadMask{quad.bounds,quad.footprint,Polygon{outline},quad.bedBottomY,false,quad.greenway};
	}
	for (const auto& site : sites) { masks << LandRoadMask{site.boundingRect(),site.outer(),site,0,true}; }
	const size_t roadMaskCount = masks.size();
	for (const auto& reach : rivers.reaches)
	{
		const Vec2 a{reach.start.x,reach.start.z},b{reach.end.x,reach.end.z},direction=(b-a).normalized(),right{direction.y,-direction.x};
		const double width=Max(reach.halfWidth,reach.endHalfWidth)+12;
		Array<Vec2> outline{a-direction*12-right*width,b+direction*12-right*width,b+direction*12+right*width,a-direction*12+right*width};
		UrbanParcel::normalize(outline); masks<<LandRoadMask{reach.bounds,outline,Polygon{outline}};
	}
	stats.masksMilliseconds = timer.msF();
	LandscapeGeometry groups;
	groups.surfaces = !treesOnly; groups.planting = treesOnly;
	for (const auto& patch : chunk.landPatches) { appendLandPatchMesh(groups,heights,chunk,patch,masks); }
	appendVacantGardens(groups,chunk,heights,rivers,masks);
	if (sourceWater) { appendRiverBanks(groups,chunk,rivers,masks,roadMaskCount); }
	stats.patchesMilliseconds = timer.msF() - stats.masksMilliseconds;
	if (woodland && treesOnly)
	{
		appendWoodland(groups, chunk, heights, masks, rivers,roadMaskCount);
	}
	stats.woodlandMilliseconds = timer.msF() - stats.masksMilliseconds - stats.patchesMilliseconds;
	trees = std::move(groups.trees);
	stats.excludedTrees = groups.excludedTrees;
	Array<TerrainMeshData> result;
	for (auto& [key,mesh] : groups.meshes)
	{
		stats.vertices += mesh.vertices.size();
		stats.triangles += mesh.indices.size();
		result << TerrainMeshData{key,std::move(mesh)};
	}
	return result;
}

MeshData WorldRenderer::landPatchSurface(const World& world,const RoadNetwork& network,Point coord,const LandPatch& patch)
{
	Array<LandRoadMask> masks;
	for (const auto& quad : getChunkSubtractionQuads(network,coord))
	{
		Array<Vec2> outline=quad.footprint;UrbanParcel::normalize(outline);
		masks << LandRoadMask{quad.bounds,quad.footprint,Polygon{outline},quad.bedBottomY};
	}
	MeshData surface;
	appendLandPatchSurface(surface,world,patch,masks);
	return surface;
}

WorldRenderer::BuildingJobResult WorldRenderer::buildBuildingMeshData(const LandscapeSnapshot& input,
	const HashTable<uint32, BuildingCpuAsset>& models, bool includeLandscape)
{
	const Stopwatch timer{StartImmediately::Yes};
	const auto& chunk = input.chunk;
	const BuildingHeightSnapshot world{input.heights, &input.rivers};
	BuildingJobResult result;
	constexpr float cellSize  = static_cast<float>(CHUNK_SIZE) / ZONE_CELLS;
	const float footprint = buildingFootprintXZ();

	const Vec3 origin = chunk.worldOrigin();

	// 建物種別ごとに MeshData を積み上げる（Box 描画用）
	LandscapeGeometry groups;
	// 住宅 OBJ インスタンス
	Array<BuildingModelInstance> modelInstances;


	Array<LandRoadMask> roadMasks;
	for (const auto& mask : input.quads)
	{
		Array<Vec2> outline = mask.footprint;
		UrbanParcel::normalize(outline);
		roadMasks << LandRoadMask{mask.bounds, mask.footprint, Polygon{outline}, mask.bedBottomY, false, mask.greenway};
	}
	for (const auto& site : input.sites) { roadMasks << LandRoadMask{site.boundingRect(), site.outer(), site, 0, true}; }
	// Covered-gutter streets alone receive the bounded residential entry ramps.
	Optional<ResidentialAccessIndex<BuildingHeightSnapshot>> accessIndex;
	if (!input.accessRoads.edges.empty()) { accessIndex.emplace(world,chunk,roadMasks); }
	if (includeLandscape)
	{
		for (const LandPatch& patch : chunk.landPatches) { appendLandPatchMesh(groups, world, chunk, patch, roadMasks); }
		appendVacantGardens(groups, chunk, world, input.rivers, roadMasks);
		if (input.sourceWater) { appendRiverBanks(groups,chunk,input.rivers,roadMasks,roadMasks.size()); }
		if (input.woodland)
		{
			appendWoodland(groups, chunk, world, roadMasks, input.rivers,roadMasks.size());
		}
	}

	for (int row = 0; row < ZONE_CELLS; ++row)
	{
		for (int col = 0; col < ZONE_CELLS; ++col)
		{
			const Building& b = chunk.buildingGrid[{ col, row }];
			const float cellCenterX = static_cast<float>(origin.x + (col + 0.5) * cellSize);
			const float cellCenterZ = static_cast<float>(origin.z + (row + 0.5) * cellSize);
			if (b.type == BuildingType::None)
			{
				continue;
			}

			const float cx = cellCenterX + b.offsetX;
			const float cz = cellCenterZ + b.offsetZ;

			if (b.type == BuildingType::Farmland)
			{
				continue;
			}

			if (b.type==BuildingType::UrbanHousePair)
			{
				appendUrbanHouseApron(groups,buildingBaseHeight(world,b,cx,cz),b,cx,cz);
				Array<ResidentialParcelAccess::Entry> entries; const Vec2 along{Cos(b.angle),Sin(b.angle)},inward{-along.y,along.x};
				for (const auto local : FrontageGeometry::pairedGroundEntries(buildingFootprintXZ(b.type))) { entries << ResidentialParcelAccess::Entry{Vec2{cx,cz}+along*local.x+inward*local.y,buildingBaseHeight(world,b,cx,cz)+FrontageGeometry::kPairedApronTop}; }
				if (accessIndex) { (void)appendResidentialAccess(groups,world,input.accessRoads,chunk,col,row,b,{cx,cz},entries,*accessIndex,result.accessRecords); }
			}

			// 駐車車両を焼き込んだ固定模型は重ねない。
			if (b.type == BuildingType::Parking) { continue; }
			// 住宅系は OBJ で描画する（地表位置に Y 軸回転のみ適用）
			if (isObjBuildingType(b.type))
			{
				const float gy = buildingBaseHeight(world,b,cx,cz);
				const float ground=world.sampleHeight(cx,cz);
				if (b.type==BuildingType::OfficeTower)
				{
					// 段差を受ける基礎は前庭込みの模型の下だけに設ける。
					// 傾斜地でも外周の車路・白線・植栽は地形と同じ高さのまま残す。
					const auto& site=kOfficeTowerShapes[b.towerVariant(chunk.coord.x*ZONE_CELLS+col,chunk.coord.y*ZONE_CELLS+row)];
					const Vec2 side{Cos(b.angle),Sin(b.angle)},inward{-side.y,side.x};
					const double front=-17.9;
					const Vec2 base=Vec2{cx,cz}+inward*((front+site.rearEdge)*.5);
					float low=ground;
					for (const double x : {-site.siteHalfWidth,site.siteHalfWidth})
					for (const double z : {front,site.rearEdge})
					{
						const Vec2 p=Vec2{cx,cz}+side*x+inward*z;
						low=Min(low,world.sampleHeight(static_cast<float>(p.x),static_cast<float>(p.y)));
					}
					const float h=Max(.12f,gy-low+.12f);
					appendRotatedBox(groups[117],static_cast<float>(base.x),gy-h*.5f,static_cast<float>(base.y),
						static_cast<float>(site.siteHalfWidth*2.),h,static_cast<float>(site.rearEdge-front),b.angle);
				}
				else if (gy-ground>.07f)
				{
					const float width=b.frontage()+.12f,height=(gy-ground)*2+.12f;
					appendRotatedBox(groups[117],cx,gy-height*.5f,cz,width,height,b.depth()+.12f,b.angle);
				}
				const int gx = chunk.coord.x * ZONE_CELLS + col;
				const int gz = chunk.coord.y * ZONE_CELLS + row;
				const auto layout = fittedLayout(b, gx, gz);
				const uint8 variant = layout.items[0].variant;
				const auto& asset = models.at((static_cast<uint32>(b.type) << 8) | variant);
				const float modelScale = normalizedObjScale(b.type, asset.bounds, asset.scale);
				if ((b.type==BuildingType::Detached || b.type==BuildingType::LowApartment || b.type==BuildingType::VillageHouse) && asset.frontWall && accessIndex)
				{
					const Vec2 local=asset.ownEntrance ? Vec2{0,*asset.frontWall*modelScale} : FrontageGeometry::groundEntry(*asset.frontWall*modelScale);
					const Vec2 along{Cos(b.angle),Sin(b.angle)},inward{-along.y,along.x};
					const Vec2 entrance=Vec2{cx,cz}+along*local.x+inward*local.y;
					(void)appendResidentialAccess(groups,world,input.accessRoads,chunk,col,row,b,{cx,cz},{{entrance,gy+(asset.ownEntrance ? .03f : static_cast<float>(FrontageGeometry::kStepHeight))}},*accessIndex,result.accessRecords);
				}
				const uint32 frontageHash = cellVisualHash(chunk.coord,col,row,7231);
				if (b.type == BuildingType::School && variant == 0)
				{
					appendSchoolGrounds(groups, {cx, gy, cz}, buildingInstanceScale(b, asset.bounds, asset.scale, false), b.angle, frontageHash);
				}
				const bool roadside = b.type == BuildingType::Shop && !layout.paired() && isRoadsideShop(world, chunk, col, row);
				for (const auto& item : layout)
				{
					const auto& itemAsset = models.at((static_cast<uint32>(b.type) << 8) | item.variant);
					const uint32 side = item.lateral > 0.0f ? 1u : 0u;
					if (itemAsset.signage.any())
					{
						BuildingSignage::Site site;
						site.type = b.type == BuildingType::NarrowShop ? BuildingType::Shop : b.type;
						site.scale = buildingInstanceScale(b, itemAsset.bounds, itemAsset.scale, item.narrow);
						site.width = static_cast<float>(itemAsset.bounds.size.x) * site.scale.x;
						site.front = itemAsset.frontWall.value_or(0.0f) * site.scale.z;
						site.hash = buildingLayoutHash(gx * 2 + static_cast<int>(side), gz);
						site.roadside = roadside;
						// HashTable は要素の追加で既存の参照が無効になる。両方の看板用メッシュを用意してから参照を渡す。
						groups.meshes.try_emplace(BuildingSignage::kMaterial);
						groups.meshes.try_emplace(BuildingSignage::kStreetMaterial);
						BuildingSignage::append(groups.meshes.at(BuildingSignage::kMaterial), groups.meshes.at(BuildingSignage::kStreetMaterial),
							itemAsset.signage, site, placedModelPosition(item, cx, gy, cz, b.angle), b.angle);
					}
					if (const auto roof=flatRoof(b.type,item.variant))
					{
						appendRoofEquipment(groups,*roof,placedModelPosition(item,cx,gy,cz,b.angle),
							buildingInstanceScale(b,itemAsset.bounds,itemAsset.scale,item.narrow),
							itemAsset.bounds.center.y+itemAsset.bounds.size.y*.5,b.angle,frontageHash^(side*0x85ebca6bu));
					}
					modelInstances.push_back({
						b.type,
						item.variant,
						placedModelPosition(item, cx, gy, cz, b.angle),
						b.angle,
						buildingInstanceScale(b, itemAsset.bounds, itemAsset.scale, item.narrow),
						static_cast<uint8>((frontageHash + side * (1u + (frontageHash >> 8) % 5u)) % 6u),
						item.narrow
					});
				}
				continue;
			}

			appendUrbanLotDetails(groups, chunk, world, col, row, b, cx, cz, cellSize,roadMasks);
			if (b.type == BuildingType::Parking || b.type == BuildingType::ParkBuilding)
			{
				continue;
			}

			const float height = buildingHeight(b.type) * kLegacyBoxHeightScale;
			if (height <= 0.0f) continue;
			const int gx = chunk.coord.x * ZONE_CELLS + col;
			const int gz = chunk.coord.y * ZONE_CELLS + row;
			const float visualFootprint = footprint * boxBuildingFootprintScale(b.type, gx, gz);
			const float cy = world.sampleHeight(cx, cz) + height * 0.5f;

			MeshData box = MeshData::Box(
				Float3{ cx, cy, cz },
				Float3{ visualFootprint, height, visualFootprint });

			// 最近傍道路の向きに合わせてY軸回転
			rotateMeshY(box, cx, cz, b.angle);

			auto& dst = groups[static_cast<int>(b.type)];
			const uint32 offset = static_cast<uint32>(dst.vertices.size());
			dst.vertices.append(box.vertices);
			for (const auto& tri : box.indices)
			{
				dst.indices << TriangleIndex32{
					tri.i0 + offset, tri.i1 + offset, tri.i2 + offset };
			}
			appendBoxBuildingDetails(groups, chunk, world, col, row, b.type, cx, cz,
			                         visualFootprint, height, b.angle);
		}
	}

	result.excludedTrees = groups.excludedTrees;
	result.trees = std::move(groups.trees);
	auto& batches = result.batches;
	for (auto& [typeInt, meshData] : groups.meshes)
	{
		if (meshData.vertices.isEmpty()) continue;
		if (RenderDistance::limitedMaterial(typeInt))
		{
			const Box bounds = meshDataBounds(meshData);
			result.detailBounds = result.detailBounds ? RenderDistance::merge(*result.detailBounds, bounds) : bounds;
		}
		for(auto& mesh:MeshUploadSlices::split(std::move(meshData))) { batches << TerrainMeshData{typeInt,std::move(mesh)}; }
	}


	// The far tier is baked once per edited chunk. Assets that share a picture share a batch.
	HashTable<String, uint64> sharedMaterials;
	auto& far = result;
	HashTable<uint64, MeshData> merged;
	HashTable<uint64, Material> materials;
	float highest = chunk.heightMax;
	double largestDimension = 0;
	for (auto& instance : modelInstances)
	{
		const auto& asset = models.at((static_cast<uint32>(instance.type) << 8) | instance.modelVariant);
		instance.distanceBounds = RenderDistance::buildingSphere(RenderDistance::transformBox(
			asset.bounds, Vec3{instance.scale}, buildingModelYaw(instance.angle), Vec3{instance.pos}));
		highest = Max(highest, instance.pos.y + static_cast<float>(asset.bounds.size.y * instance.scale.y));
		largestDimension = Max(largestDimension, Max({asset.bounds.size.x * instance.scale.x,asset.bounds.size.y * instance.scale.y,asset.bounds.size.z * instance.scale.z}));
		const uint32 assetId = (static_cast<uint32>(instance.type) << 8) | instance.modelVariant;
		for (size_t part = 0; part < asset.farGeometry.size(); ++part)
		{
			const auto& source = asset.farGeometry[part];
			uint64 materialId = (static_cast<uint64>(assetId) << 32) | part;
			if (!source.material.diffuseTextureName.isEmpty())
			{
				materialId = sharedMaterials.emplace(source.material.diffuseTextureName, materialId).first->second;
			}
			auto geometry = source.geometry;
			geometry.scale(instance.scale).rotate(Quaternion::RotateY(buildingModelYaw(instance.angle))).translate(instance.pos);
			// 統合後も個体の塗り分けが残るよう、UV（0〜1）の整数部に番号を載せる。
			const float tint = static_cast<float>(buildingTintVariant(instance.type, instance.pos, instance.modelVariant));
			for (auto& vertex : geometry.vertices) { vertex.tex.x += tint; }
			appendMeshData(merged[materialId], geometry);
			materials[materialId] = source.material;
		}
		if (!asset.farGeometry.isEmpty()) { ++far.farCount; }
	}
	far.largestDimension = largestDimension;
	far.bounds = Box{Vec3{origin.x + CHUNK_SIZE * .5, (chunk.heightMin + highest) * .5, origin.z + CHUNK_SIZE * .5},
		Vec3{CHUNK_SIZE + 100, Max(1.0f, highest - chunk.heightMin), CHUNK_SIZE + 100}};
	for (auto& [materialId, geometry] : merged)
	{
		const Box bounds = meshDataBounds(geometry);
		far.farDistanceBounds = far.farDistanceBounds ? RenderDistance::merge(*far.farDistanceBounds,bounds) : bounds;
		for(auto& mesh:MeshUploadSlices::split(std::move(geometry))) { far.farBatches << FarBuildingMeshData{std::move(mesh),materials[materialId]}; }
	}
	result.instances = std::move(modelInstances);
	result.milliseconds = timer.msF();
	return result;
}

bool WorldRenderer::drawLandscapeBatch(int materialKey,Key key) const
{
	const Point coord{static_cast<int>(key>>32),static_cast<int>(static_cast<uint32>(key))};
	const auto range=m_treeHeightRanges.find(key);
	const Vec2 heights=range==m_treeHeightRanges.end() ? Vec2{} : range->second;
	const bool closeChunk=TreeGeometry::nearChunk(coord,m_buildingEye,heights);
	if (materialKey==128 || materialKey==129) { return !closeChunk; }
	if (materialKey<1000) { return materialKey!=124; }
	if (!closeChunk) { return false; }
	const bool near=TreeGeometry::nearTile(materialKey,coord,m_buildingEye,heights);
	const int material=materialKey%1000;
	return (material==128 || material==129) ? !near : near;
}

bool WorldRenderer::useFarBuildings(Key key, Vec3 eye) const
{
	const auto cached = m_farBuildings.find(key);
	const auto instances = m_buildingModelCache.find(key);
	if (cached == m_farBuildings.end() || instances == m_buildingModelCache.end()) { return false; }
	const auto& far = cached->second;
	return !RenderDistance::contains(eye, far.bounds, BuildingLod::farDistance(far.largestDimension)) && !far.batches.isEmpty()
		&& far.count == instances->second.size();
}

bool WorldRenderer::detailWithinRenderDistance(Key key, Vec3 eye) const
{
	const auto bounds = m_buildingDetailBounds.find(key);
	return bounds == m_buildingDetailBounds.end() || RenderDistance::contains(eye, bounds->second, m_renderDistance);
}

bool WorldRenderer::buildingWithinRenderDistance(const Chunk& chunk, int col, int row, const OrientedBox& bounds, Vec3 eye) const
{
	if (m_renderDistance == RenderDistance::kDefault) { return true; }
	if (col < 0 || row < 0 || col >= ZONE_CELLS || row >= ZONE_CELLS) { return false; }
	const Key key = chunkCoordToKey(chunk.coord);
	if (!isObjBuildingType(chunk.buildingGrid[{col,row}].type)) { return detailWithinRenderDistance(key,eye); }
	if (useFarBuildings(key,eye)) { return RenderDistance::contains(eye,m_farBuildings.at(key).distanceBounds,m_renderDistance); }
	return RenderDistance::contains(eye,RenderDistance::buildingSphere(bounds),m_renderDistance);
}

void WorldRenderer::drawBuildingInstances()
{
	// 夜の窓を基礎・軒・屋根から識別するため、近景の一括描画では模型内座標も渡す。
	static const PixelShader instanced = []
	{
		const PixelShader shader=ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"BuildingInstance_PS");
		DBG_LOG(U"[BuildingLights] shader={} path=shaders/hlsl/city_forward.hlsl entry=BuildingInstance_PS"_fmt(static_cast<bool>(shader)));
		return shader;
	}();
	const ScopedCustomShader3D shader{instanced ? instanced : m_buildingShader};
	const ScopedRenderStates3D cullNone{RasterizerState::SolidCullNone};
	m_buildingTint->variant = Float4{0, 0, 0, 0};
	Graphics3D::SetPSConstantBuffer(6, m_buildingTint);
	m_buildingDrawCalls += m_buildingInstances.draw(m_buildingTriangles);
}

void WorldRenderer::drawCachedBuildings(Key key)
{
	const bool proxy = m_regionalView || !m_buildingMeshCache.contains(key);
	if (proxy) { drawBuildingProxy(key); }
	if (!m_regionalView) { submitCachedTrees(key); }
	bool farDrawn = proxy;
	if (const auto cached = m_farBuildings.find(key); !proxy && cached != m_farBuildings.end())
	{
		const auto& far = cached->second;
		if (useFarBuildings(key,m_buildingEye))
		{
			m_buildingsConsidered += far.count;
			farDrawn = true;
			if (RenderDistance::contains(m_buildingEye,far.distanceBounds,m_renderDistance))
			{
				const ScopedCustomShader3D shader{m_buildingShader};
				m_buildingTint->variant = Float4{0, 0, 0, 0};
				Graphics3D::SetPSConstantBuffer(6, m_buildingTint);
				for (const auto& batch : far.batches)
				{
					if (m_buildingFrustum && !m_buildingFrustum->intersects(batch.mesh.boundingSphere())) { continue; }
					batch.draw(); ++m_buildingDrawCalls; m_buildingTriangles += batch.triangles;
				}
				m_buildingsSubmitted += far.count;
			}
		}
	}
	if (const auto it = m_buildingModelCache.find(key); !farDrawn && it != m_buildingModelCache.end())
	{
		const ScopedCustomShader3D buildingShader{m_buildingShader};
		for (const auto& inst : it->second)
		{
			++m_buildingsConsidered;
			if (!RenderDistance::contains(m_buildingEye,inst.distanceBounds,m_renderDistance)) { continue; }
			BuildingModelAsset& asset = getBuildingModelAsset(inst.type, inst.modelVariant);
			const double modelHeight = asset.model.boundingBox().size.y * inst.scale.y;
			const Vec3 center = Vec3{ inst.pos } + Vec3{ 0, modelHeight * 0.5, 0 };
			const double radius = Max(12.0, modelHeight * 0.55);
			const Sphere frustumBounds = m_renderDistance == RenderDistance::kDefault ? Sphere{center,radius} : inst.distanceBounds;
			if (m_buildingFrustum && !m_buildingFrustum->intersects(frustumBounds))
			{
				continue;
			}
			++m_buildingsSubmitted;
			if (asset.model.isEmpty()) continue;

			const Mat4x4 worldMat = (Mat4x4::Scale(inst.scale)
			                       * Mat4x4::RotateY(buildingModelYaw(inst.angle)))
				.translated(inst.pos.x, inst.pos.y, inst.pos.z);
			const auto& bounds = asset.model.boundingBox();
			const double dimension = Max({bounds.size.x * inst.scale.x,bounds.size.y * inst.scale.y,bounds.size.z * inst.scale.z});
			const double detailDistance = BuildingLod::detailDistance(dimension);
			const bool distantModel = m_buildingEye.distanceFromSq(center) > detailDistance * detailDistance && !asset.distantModel.isEmpty();
			const Model& model = distantModel ? asset.distantModel : asset.model;
			ModelTextureCache& textures = distantModel ? asset.distantTextures : asset.modelTextures;
			const uint64 batchKey = (static_cast<uint64>(inst.type) << 9) | (static_cast<uint64>(inst.modelVariant) << 1) | (distantModel ? 1 : 0);
			if (m_buildingInstances.submit(batchKey, asset.path, distantModel ? 1 : 0, model, worldMat, buildingTintVariant(inst.type, inst.pos, inst.modelVariant)))
			{
				drawFrontage(asset,inst,false);
				continue;
			}
			const auto& materials = model.materials();
			m_buildingTint->variant = Float4{static_cast<float>(buildingTintVariant(inst.type, inst.pos, inst.modelVariant)), 0, 0, 0};
			Graphics3D::SetPSConstantBuffer(6, m_buildingTint);
			for (const auto& obj : model.objects())
			{
				const Transformer3D transform{ worldMat };
				textures.draw(obj, materials);
				m_buildingDrawCalls += obj.parts.size();
			}
			drawFrontage(asset,inst,false);
		}
	}

	for (const auto* cache : { &m_buildingMeshCache, &m_landscapeMeshCache })
	{
		if (proxy && cache == &m_buildingMeshCache) { continue; }
		const auto it = cache->find(key);
		if (it == cache->end()) { continue; }
		for (const auto& batch : it->second)
		{
			if (!drawLandscapeBatch(batch.materialKey,key)) { continue; }
			if (RenderDistance::limitedMaterial(batch.materialKey)
				&& (cache == &m_buildingMeshCache ? !detailWithinRenderDistance(key,m_buildingEye)
					: !RenderDistance::contains(m_buildingEye,batch.mesh.boundingBox(),m_renderDistance))) { continue; }
			const int material=batch.materialKey%1000;
			const bool distant=m_distantDetailChunks.contains(key);
			if (distant && (material==BuildingSignage::kStreetMaterial || material==123 || material==112 || material==114 || material==116 || material==118)) { continue; }
			if (material == 138)
			{
				static const PixelShader shader=[]
				{
					const PixelShader result{ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"RiverBank_PS")};
					DBG_LOG(U"[RiverBankRender] shader={} path=shaders/hlsl/city_forward.hlsl entry=RiverBank_PS"_fmt(static_cast<bool>(result)));
					return result;
				}();
				if (shader)
				{
					const ScopedCustomShader3D bankShader{shader};
					const ScopedRenderStates3D state{BlendState::NonPremultiplied,RasterizerState::SolidCullNone,DepthStencilState::DepthTest};
					batch.mesh.draw(TextureAsset(Asset::Gravel),ColorF{1});
				}
				continue;
			}
			if (material==kGardenYardMaterial || material==kPavedYardMaterial)
			{
				static const PixelShader shader=[]
				{
					const PixelShader result{ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"Yard_PS")};
					DBG_LOG(U"[YardRender] shader={} path=shaders/hlsl/city_forward.hlsl entry=Yard_PS"_fmt(static_cast<bool>(result)));
					return result;
				}();
				Optional<ScopedCustomShader3D> yardShader;
				if (shader) { yardShader.emplace(shader); }
				batch.mesh.draw(TextureAsset(Asset::Gravel),ColorF{1,material==kPavedYardMaterial ? 1.0 : 0.5});
				continue;
			}
			if ((material==130 && m_fieldShader) || (material==131 && m_paddyShader))
			{
				const ScopedCustomShader3D shader{material==131 ? m_paddyShader : m_fieldShader};
				batch.mesh.draw(TextureAsset(Asset::Sand),ColorF{1});
				continue;
			}
			if ((material==125 || material==126 || material==128 || material==129) && m_foliageShader)
			{
				const ScopedCustomShader3D shader{m_foliageShader};
				batch.mesh.draw(batch.color);
				continue;
			}
			if (material == BuildingSignage::kMaterial || material == BuildingSignage::kStreetMaterial)
			{
				static const Texture signs{ U"assets/buildings/commercial/sign_atlas.png", TextureDesc::MippedSRGB };
				static const PixelShader illuminated=ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"Illuminated_PS");
				Optional<ScopedCustomShader3D> lit;
				if (illuminated) { lit.emplace(illuminated); }
				batch.mesh.draw(signs, ColorF{ 1 });
			}
			else if (material == 100)
			{
				batch.mesh.draw(TextureAsset(Asset::Concrete), batch.color);
			}
			else if (material == 119)
			{
				batch.mesh.draw(TextureAsset(Asset::Asphalt), batch.color);
			}
			else if (material == 120)
			{
				batch.mesh.draw(TextureAsset(Asset::Gravel), batch.color);
			}
			else if (material == 101 || material == 113)
			{
				batch.mesh.draw(TextureAsset(Asset::SparseGrass), batch.color);
			}
			else if (material == 127 || material == 106 || material == 110 || material == 122 || material == 124 || material == 125 || material == 126)
			{
				batch.mesh.draw(TextureAsset(Asset::Grass), batch.color);
			}
			else if (material == 111)
			{
				batch.mesh.draw(TextureAsset(Asset::CoastSand), batch.color);
			}
			else if (material == 114)
			{
				batch.mesh.draw(TextureAsset(Asset::Sand), batch.color);
			}
			else if (material == 117)
			{
				batch.mesh.draw(TextureAsset(Asset::Concrete), batch.color);
			}
			else
			{
				batch.mesh.draw(batch.color);
			}
		}
	}
}

void WorldRenderer::renderShadowCasters(Vec3 focus, double radius) const
{
	m_treeRenderer.clear();
	const double radiusSq = radius * radius;
	// 建物が読み込まれない遠景の林も、表示と同じ木で影を落とす。
	for (const auto& [key, trees] : m_treeCache)
	{
		if (m_buildingMeshCache.contains(key) || trees.instances.isEmpty()) { continue; }
		const Vec2 center{ ((key >> 32) + .5) * CHUNK_SIZE, (static_cast<uint32>(key) + .5) * CHUNK_SIZE };
		if (center.distanceFromSq(focus.xz()) <= Square(radius + CHUNK_SIZE)) { submitCachedTrees(key); }
	}
	// 詳細モデルの届いていない街区でも、現在見えている遠景の建物で影を落とす。
	for (const auto& [key, proxy] : m_buildingProxyCache)
	{
		if (m_buildingMeshCache.contains(key) || proxy.count == 0) { continue; }
		const Vec2 center{ ((key >> 32) + .5) * CHUNK_SIZE, (static_cast<uint32>(key) + .5) * CHUNK_SIZE };
		if (center.distanceFromSq(focus.xz()) > Square(radius + CHUNK_SIZE)) { continue; }
		for (const auto& batch : proxy.solids) { batch.mesh.draw(); }
		for (const auto& batch : proxy.landmarks) { batch.mesh.draw(); }
	}
	for (const auto& [key, instances] : m_buildingModelCache)
	{
		const bool farTier = useFarBuildings(key,m_buildingEye);
		const bool modelsVisible = !farTier || RenderDistance::contains(m_buildingEye,m_farBuildings.at(key).distanceBounds,m_renderDistance);
		for (const auto& instance : instances)
		{
			if (!modelsVisible || (!farTier && !RenderDistance::contains(m_buildingEye,instance.distanceBounds,m_renderDistance))) { continue; }
			const double dx = instance.pos.x - focus.x;
			const double dz = instance.pos.z - focus.z;
			if (dx * dx + dz * dz > radiusSq)
			{
				continue;
			}
			const uint32 assetKey = (static_cast<uint32>(instance.type) << 8) | instance.modelVariant;
			const auto asset = m_buildingModels.find(assetKey);
			if (asset == m_buildingModels.end())
			{
				continue;
			}
			const Mat4x4 transform = (Mat4x4::Scale(instance.scale) * Mat4x4::RotateY(buildingModelYaw(instance.angle)))
				.translated(instance.pos.x, instance.pos.y, instance.pos.z);
			// 影には色が要らないので、材質を引かずに形だけを描く。遠い棟は遠景用の形で足りる。
			const auto& bounds = asset->second.model.boundingBox();
			const double dimension = Max({ bounds.size.x * instance.scale.x, bounds.size.y * instance.scale.y, bounds.size.z * instance.scale.z });
			const bool distantModel = !asset->second.distantModel.isEmpty()
				&& m_buildingEye.distanceFromSq(Vec3{ instance.pos }) > Square(BuildingLod::detailDistance(dimension));
			const Model& model = distantModel ? asset->second.distantModel : asset->second.model;
			const uint64 batchKey = (static_cast<uint64>(instance.type) << 9) | (static_cast<uint64>(instance.modelVariant) << 1) | (distantModel ? 1 : 0);
			if (!m_buildingInstances.submit(batchKey, asset->second.path, distantModel ? 1 : 0, model, transform, 0))
			{
				const Transformer3D worldTransform{ transform };
				for (const auto& object : model.objects())
				{
					for (const auto& part : object.parts) { part.mesh.draw(); }
				}
			}
			drawFrontage(asset->second,instance,true);
		}
		if (const auto landscape = m_landscapeMeshCache.find(key); landscape != m_landscapeMeshCache.end())
		{
			const Point coord{static_cast<int>(key>>32),static_cast<int>(static_cast<uint32>(key))};
			if (Vec2{(coord.x+.5)*CHUNK_SIZE,(coord.y+.5)*CHUNK_SIZE}.distanceFrom(Vec2{focus.x,focus.z}) < radius+CHUNK_SIZE)
			{
				for (const auto& batch : landscape->second)
				{
					if (batch.materialKey == 138) { continue; }
					if (RenderDistance::limitedMaterial(batch.materialKey)
						&& !RenderDistance::contains(m_buildingEye,batch.mesh.boundingBox(),m_renderDistance)) { continue; }
					if (drawLandscapeBatch(batch.materialKey,key)) { batch.mesh.draw(ColorF{1.0}); }
				}
			}
		}
		const auto batches = m_buildingMeshCache.find(key);
		if (batches == m_buildingMeshCache.end())
		{
			continue;
		}
		const Point coord{ static_cast<int>(key >> 32), static_cast<int>(static_cast<uint32>(key)) };
		const Vec2 chunkCenter{ (coord.x + 0.5) * CHUNK_SIZE, (coord.y + 0.5) * CHUNK_SIZE };
		if (chunkCenter.distanceFrom(Vec2{ focus.x, focus.z }) > radius + CHUNK_SIZE)
		{
			continue;
		}
		submitCachedTrees(key);
		for (const auto& batch : batches->second)
		{
			if (RenderDistance::limitedMaterial(batch.materialKey) && !detailWithinRenderDistance(key,m_buildingEye)) { continue; }
			if (batch.materialKey != 138 && drawLandscapeBatch(batch.materialKey,key)) { batch.mesh.draw(ColorF{ 1.0 }); }
		}
	}
	size_t triangles = 0;
	(void)m_buildingInstances.draw(triangles);
	m_treeRenderer.draw({}, true);
}

void WorldRenderer::drawFrontage(const BuildingModelAsset& asset, const BuildingModelInstance& instance, bool shadowPass) const
{
	// Reuse uploaded model-local meshes. Creating a complete town's props inside
	// rebuildBuildingMeshes caused measured 100+ ms streaming stalls.
	constexpr double kFrontageDistance = 110.0;
	if (m_buildingEye.distanceFromSq(Vec3{instance.pos}) > Square(kFrontageDistance)) { return; }
	const Mat4x4 transform=Mat4x4::RotateY(-instance.angle).translated(instance.pos.x,instance.pos.y,instance.pos.z);
	const Transformer3D worldTransform{transform};
	for (const auto& part : (instance.narrow ? asset.narrowFrontages : asset.frontages)[instance.frontageVariant])
	{
		if (shadowPass) { part.mesh.draw(ColorF{1}); }
		else if (part.materialKey==134)
		{
			static const Texture signs{U"assets/buildings/commercial/japan_street_atlas.png",TextureDesc::MippedSRGB};
			part.mesh.draw(signs,ColorF{1});
		}
		else if (part.materialKey==125 && m_foliageShader)
		{
			const ScopedCustomShader3D foliage{m_foliageShader};part.mesh.draw(part.color);
		}
		else { part.mesh.draw(part.color); }
	}
}

void WorldRenderer::setTransportSites(const TrainNetwork& network,const RoadNetwork& roads,const World& world)
{
	if (!m_transportSitesDirty && m_railwayNodeCount==network.nodes().size() && m_railwayEdgeCount==network.edges().size()
		&& m_railwayDepotCount==network.depots().size()) { return; }
	m_railwayNodeCount=network.nodes().size(); m_railwayEdgeCount=network.edges().size(); m_railwayDepotCount=network.depots().size();
	std::unordered_set<Key> changed;
	for (const auto& entry : m_transportSites) { changed.insert(entry.first); }
	for (const auto& entry : m_stationAprons) { changed.insert(entry.first); }
	m_transportSites.clear();
	m_stationAprons.clear();
	const auto registerSite = [&](auto& index, const ParcelGeometry::Quad& footprint, double margin)
	{
		Array<Vec2> outline{footprint.begin(),footprint.end()}; UrbanParcel::normalize(outline);
		const Polygon site{outline}; const RectF bounds=site.boundingRect().stretched(margin);
		const int left=static_cast<int>(Floor(bounds.x/CHUNK_SIZE)),right=static_cast<int>(Floor((bounds.x+bounds.w)/CHUNK_SIZE));
		const int top=static_cast<int>(Floor(bounds.y/CHUNK_SIZE)),bottom=static_cast<int>(Floor((bounds.y+bounds.h)/CHUNK_SIZE));
		for (int z=top;z<=bottom;++z) for (int x=left;x<=right;++x)
		{
			const Key key=chunkCoordToKey({x,z}); index[key]<<site; changed.insert(key);
		}
	};
	for (const auto& footprint : TransportLandscape::footprints(network,roads,world)) { registerSite(m_transportSites,footprint,32); }
	for (const auto& station : network.nodes())
	{
		if (!station.concourse || station.concourse->spans.isEmpty()) { continue; }
		const auto frame=RailwaySite::stationFrame(network,station.id);
		if (!frame) { continue; }
		// 店舗の切れ目や高架下の交差道路の前後にも歩道と荷さばきの舗装をつなぐ。
		const auto& site=*station.concourse;
		double first=site.spans.front().x,last=site.spans.back().y;
		for (const auto& yard : site.yards)
		{
			first=Min(first,yard.start); last=Max(last,yard.end);
			registerSite(m_stationAprons,RailwaySite::rectangle(*frame,yard.left-2,yard.right+2,yard.start-2,yard.end+2),0);
		}
		constexpr double kWalk=6;
		// 駅舎脇の歩道と直角駐車列の端数も、前後の舗装へつなげる。
		const double apron=2.5+ParkingLayout::kBayDepth+GenerationSettings::get().parcels_roadMargin+1.2;
		registerSite(m_stationAprons,RailwaySite::rectangle(*frame,site.left-apron,site.right+apron,first-3,last+3),0);
		if (station.forecourt)
		{
			const auto& plaza=*station.forecourt;
			const RailwaySite::Frame axes{plaza.origin,frame->along,frame->right};
			registerSite(m_stationAprons,RailwaySite::rectangle(axes,4-plaza.size.x-kWalk,4+kWalk,-kWalk,plaza.size.y+kWalk),0);
		}
	}
	for (const Key key : changed) { m_landscapeMeshCache.erase(key); m_buildingMeshCache.erase(key); m_residentialAccessEntries.erase(key); }
	invalidateTerrainChunkKeys(changed);
	m_transportSitesDirty=false;
}

WorldRenderer::LandscapeSnapshot WorldRenderer::buildingSnapshot(Key key, const Chunk& chunk, const World& world, const RoadNetwork& roads) const
{
	LandscapeSnapshot input;
	input.chunk = chunk;
	input.woodland = m_woodlandEnabled;
	input.sourceWater = world.sourceWater() != nullptr;
	input.rivers = world.rivers().subset(RectF{chunk.coord.x * CHUNK_SIZE - 64, chunk.coord.y * CHUNK_SIZE - 64, CHUNK_SIZE + 128, CHUNK_SIZE + 128});
	if (const auto masks = m_chunkSubtractorCache.find(key); masks != m_chunkSubtractorCache.end()) { input.quads = masks->second; }
	if (const auto sites = m_transportSites.find(key); sites != m_transportSites.end()) { input.sites = sites->second; }
	for (int dz = -1; dz <= 1; ++dz) for (int dx = -1; dx <= 1; ++dx)
	{
		if (const auto* neighbor = world.getChunk(chunk.coord + Point{dx, dz}))
		{
			Chunk copy;
			copy.coord = neighbor->coord;
			copy.heightMap = neighbor->heightMap;
			copy.zoneMap = neighbor->zoneMap;
			copy.buildingGrid = neighbor->buildingGrid;
			input.heights << std::move(copy);
		}
	}
	// Covered-gutter streets keep their bounded entry ramps; capture only those edges for the worker.
	for (const auto& building : chunk.buildingGrid)
	{
		if (building.type == BuildingType::None || input.accessRoads.edges.contains(building.edgeId)) { continue; }
		const auto* assigned = roads.getEdge(building.edgeId);
		const auto curve = roads.getBezier(building.edgeId);
		if (!assigned || !curve || !assigned->parts.any([](const RoadPart& part) { return part.defId == U"roadside_gutter_covered_concrete"; })) { continue; }
		input.accessRoads.edges.emplace(building.edgeId, *assigned);
		input.accessRoads.curves.emplace(building.edgeId, *curve);
	}
	if (!input.accessRoads.edges.empty() || (!m_asyncTerrain && input.woodland))
	{
		// 同期描画時の植栽も、住宅の進入路と同様に隣接する敷地を避ける。
		for (auto& copy : input.heights)
		{
			if (const auto* neighbor = world.getChunk(copy.coord)) { copy.landPatches = neighbor->landPatches; }
		}
	}
	return input;
}

void WorldRenderer::startBuildingJob(Key key, const Chunk& chunk, const World& world, const RoadNetwork& roads)
{
	if (m_buildingJobs.size() >= 2 || !m_cpuBuildingAssets
		|| std::any_of(m_buildingJobs.begin(), m_buildingJobs.end(), [key](const BuildingJob& job) { return job.key == key; })) { return; }
	(void)getChunkSubtractionQuads(roads, chunk.coord);
	auto input = buildingSnapshot(key, chunk, world, roads);
	BuildingJob job{key, m_terrainEpoch, m_terrainRevisions[key], {}};
	job.future = std::async(std::launch::async, [input = std::move(input), models = m_cpuBuildingAssets]
	{
		return buildBuildingMeshData(input, *models, false);
	});
	m_buildingJobs << std::move(job);
}

void WorldRenderer::uploadCompletedBuildings()
{
	const Stopwatch upload{StartImmediately::Yes};
	for (size_t i = 0; i < m_buildingJobs.size();)
	{
		auto& job = m_buildingJobs[i];
		if (!job.result)
		{
			if (job.future.wait_for(std::chrono::seconds{0}) != std::future_status::ready) { ++i; continue; }
			job.result = job.future.get();
		}
		if (job.epoch != m_terrainEpoch || job.revision != m_terrainRevisions[job.key])
		{
			m_buildingJobs.erase(m_buildingJobs.begin() + i);
			continue;
		}
		auto& result = *job.result;
		while (job.index < result.batches.size() && upload.msF() < 2.0)
		{
			auto& batch = result.batches[job.index++];
			const auto color = batch.materialKey >= 100 ? detailColorForKey(batch.materialKey) : buildingColor(static_cast<BuildingType>(batch.materialKey));
			job.uploaded << BuildingBatch{batch.materialKey, color, Mesh{batch.meshData}};
			batch.meshData = {};
		}
		while (job.index == result.batches.size() && job.farIndex < result.farBatches.size() && upload.msF() < 2.0)
		{
			auto& batch = result.farBatches[job.farIndex++];
			job.uploadedFar << StaticModelBatch{Mesh{batch.geometry}, batch.material, static_cast<uint32>(batch.geometry.indices.size())};
			batch.geometry = {};
		}
		if (job.index == result.batches.size() && job.farIndex == result.farBatches.size())
		{
			m_buildingMeshCache[job.key] = std::move(job.uploaded);
			m_farBuildings[job.key] = FarBuildings{std::move(job.uploadedFar), result.bounds, result.farCount, result.largestDimension,
				result.farDistanceBounds.value_or(result.bounds)};
			if (result.detailBounds) { m_buildingDetailBounds[job.key] = *result.detailBounds; }
			else { m_buildingDetailBounds.erase(job.key); }
			if (!result.accessRecords.isEmpty()) { DBG_LOG(U"[ResidentialAccess] key={} paths={}"_fmt(job.key, result.accessRecords.size())); }
			m_residentialAccessEntries[job.key] = std::move(result.accessRecords);
			m_buildingModelCache[job.key] = std::move(result.instances);
			m_lotTreeCache[job.key] = std::move(result.trees);
			++m_geometryRevision;
			DBG_LOG(U"[BuildingStreaming] key={} workerMs={:.2f} uploadMs={:.2f} excludedTrees={}"_fmt(job.key, result.milliseconds, upload.msF(), result.excludedTrees));
			m_buildingJobs.erase(m_buildingJobs.begin() + i);
		}
		break;
	}
}

void WorldRenderer::rebuildBuildingMeshes(Key key, const Chunk& chunk, const World& world, const RoadNetwork& roads)
{
	if (!m_cpuBuildingAssets) { preloadBuildingModels(); }
	BuildingJob job{key, m_terrainEpoch, m_terrainRevisions[key], {}};
	job.result = buildBuildingMeshData(buildingSnapshot(key, chunk, world, roads), *m_cpuBuildingAssets, !m_asyncTerrain);
	m_buildingJobs << std::move(job);
	while (!m_buildingJobs.isEmpty()) { uploadCompletedBuildings(); }
}

void WorldRenderer::rebuildBuildingProxy(Key key, const Chunk& chunk, const World& world)
{
	uploadBuildingProxy(key, chunk, buildProxyGeometry(chunk, world));
}

WorldRenderer::ProxyGeometry WorldRenderer::buildProxyGeometry(const Chunk& chunk, const World& world) const
{
	ProxyGeometry result;
	LandscapeGeometry groups;
	auto& [solids, colors, landmarkGeometry, landmarkMaterials, count] = result;
	const auto origin = chunk.worldOrigin();
	if (!chunk.buildingGrid.isEmpty()) for (int row = 0; row < ZONE_CELLS; ++row) for (int col = 0; col < ZONE_CELLS; ++col)
	{
		const auto& b = chunk.buildingGrid[{col, row}];
		if (b.type == BuildingType::None || b.type == BuildingType::Farmland || b.type == BuildingType::Parking || b.type == BuildingType::ParkBuilding) { continue; }
		++count;
		const float x = static_cast<float>(origin.x + (col + .5) * CHUNK_SIZE / ZONE_CELLS) + b.offsetX;
		const float z = static_cast<float>(origin.z + (row + .5) * CHUNK_SIZE / ZONE_CELLS) + b.offsetZ;
		const float ground = buildingBaseHeight(world,b,x,z);
		if (isObjBuildingType(b.type))
		{
			const auto layout = fittedLayout(b,chunk.coord.x * ZONE_CELLS + col,chunk.coord.y * ZONE_CELLS + row);
			const bool landmark = b.type == BuildingType::OfficeTower || b.type == BuildingType::CityHall
				|| b.type == BuildingType::ShoppingMall || b.type == BuildingType::Hospital || b.type == BuildingType::School;
			for (const auto& item : layout)
			{
				const uint32 itemId = (static_cast<uint32>(b.type) << 8) | item.variant;
				const auto& itemAsset = m_cpuBuildingAssets->at(itemId);
				const Float3 itemScale = buildingInstanceScale(b,itemAsset.bounds,itemAsset.scale,item.narrow);
				const Float3 position = placedModelPosition(item,x,ground,z,b.angle);
				const float tint = static_cast<float>(buildingTintVariant(b.type, position, item.variant));
				// 駅前で目立つ中高層は遠景用の窓・屋上を残す。間口の狭い棟も本体と同じ配置にする。
				if ((landmark || itemAsset.bounds.size.y * itemScale.y >= 15) && !itemAsset.farGeometry.isEmpty())
				{
					for (size_t part = 0; part < itemAsset.farGeometry.size(); ++part)
					{
						const uint64 materialId = (static_cast<uint64>(itemId) << 32) | part;
						auto geometry = itemAsset.farGeometry[part].geometry;
						geometry.scale(itemScale).rotate(Quaternion::RotateY(buildingModelYaw(b.angle))).translate(position);
						for (auto& vertex : geometry.vertices) { vertex.tex.x += tint; }
						appendMeshData(landmarkGeometry[materialId], geometry);
						landmarkMaterials[materialId] = itemAsset.farGeometry[part].material;
					}
					continue;
				}
				for (int part = 0; part < 2; ++part)
				{
					const int materialId = 10000 + static_cast<int>(itemId) * 2 + part;
					auto geometry = part == 0 ? itemAsset.proxy.wall : itemAsset.proxy.roof;
					geometry.scale(itemScale).rotate(Quaternion::RotateY(buildingModelYaw(b.angle))).translate(position);
					for (auto& vertex : geometry.vertices) { vertex.tex.x = tint; }
					appendMeshData(groups[materialId],geometry);
					colors[materialId] = part == 0 ? itemAsset.proxy.wallColor : itemAsset.proxy.roofColor;
				}
			}
			continue;
		}
		const float width = buildingFootprintXZ(b.type), height = buildingHeight(b.type);
		if (height > 0 && width > 0)
		{
			appendRotatedBox(groups[static_cast<int>(b.type)],x,ground + height * .5f,z,width,height,width,b.angle);
		}
	}
	solids = std::move(groups.meshes);
	return result;
}

void WorldRenderer::uploadBuildingProxy(Key key, const Chunk& chunk, ProxyGeometry&& source)
{
	auto& [solids, colors, landmarkGeometry, landmarkMaterials, count] = source;
	BuildingProxyChunk proxy;
	proxy.count = count;
	for (auto& [material,geometry] : solids)
	{
		const ColorF color = material >= 10000 ? colors.at(material)
			: material >= 100 ? detailColorForKey(material) : buildingColor(static_cast<BuildingType>(material));
		proxy.triangles += geometry.indices.size();
		for (auto& slice : MeshUploadSlices::split(std::move(geometry))) { proxy.solids << BuildingBatch{material,color,Mesh{slice}}; }
	}
	for (auto& [materialId,geometry] : landmarkGeometry)
	{
		proxy.triangles += geometry.indices.size();
		for (auto& slice : MeshUploadSlices::split(std::move(geometry)))
		{
			proxy.landmarks << StaticModelBatch{Mesh{slice},landmarkMaterials[materialId],static_cast<uint32>(slice.indices.size())};
		}
	}
	m_buildingProxyCache[key] = std::move(proxy);
	m_proxyRevisions[key] = chunk.contentRevision;
}

void WorldRenderer::drawBuildingProxy(Key key)
{
	if (const auto found = m_buildingProxyCache.find(key); found != m_buildingProxyCache.end())
	{
		const ScopedCustomShader3D shader{m_buildingShader};
		m_buildingTint->variant = Float4{0, 0, 0, 0};
		Graphics3D::SetPSConstantBuffer(6, m_buildingTint);
		const auto& proxy = found->second;
		m_buildingsConsidered += proxy.count;
		for (const auto& batch : proxy.solids)
		{
			if (m_buildingFrustum && !m_buildingFrustum->intersects(batch.mesh.boundingSphere())) { continue; }
			batch.mesh.draw(batch.color); ++m_buildingDrawCalls;
		}
		for (const auto& batch : proxy.landmarks)
		{
			if (m_buildingFrustum && !m_buildingFrustum->intersects(batch.mesh.boundingSphere())) { continue; }
			batch.draw(); ++m_buildingDrawCalls;
		}
		m_buildingsSubmitted += proxy.count;
		m_buildingTriangles += proxy.triangles;
	}
}

void WorldRenderer::prepareWorld(const World& world, const RoadNetwork& roads)
{
	const Stopwatch timer{StartImmediately::Yes};
	primeAllChunkSubtractorCaches(roads);
	m_buildingProxyCache.clear();
	Array<const Chunk*> chunks;
	for (int z = 0; z < WORLD_CHUNKS; ++z) for (int x = 0; x < WORLD_CHUNKS; ++x)
	{
		if (const auto* chunk = world.getChunk({x, z})) { chunks << chunk; }
	}
	// 頂点計算は並列に行い、GPU への転送だけを描画スレッドで順に行う。
	Array<ProxyGeometry> geometry(chunks.size());
	ParallelJobs::run(static_cast<int>(chunks.size()), [&](int i) { geometry[i] = buildProxyGeometry(*chunks[i], world); });
	for (size_t i = 0; i < chunks.size(); ++i) { uploadBuildingProxy(chunkCoordToKey(chunks[i]->coord), *chunks[i], std::move(geometry[i])); }
	m_regionalTerrain.clear();
	for (const auto& batch : RegionalTerrain::batches(RegionalTerrain::build(world)))
	{
		if (!batch.data.indices.isEmpty()) { m_regionalTerrain << TerrainMeshBatch{batch.materialKey, DynamicMesh{batch.data}}; }
	}
	DBG_LOG(U"[WorldPreload] proxies={} totalMs={:.2f}"_fmt(m_buildingProxyCache.size(), timer.msF()));
}
