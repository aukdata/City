#include "RoadConstruction.hpp"
#include "PierLayout.hpp"
#include "RoadGeometry.hpp"

namespace RoadConstruction
{
	String Progress::name() const
	{
		if (tunnel)
		{
			if (stage==Stage::Clearance) { return U"坑口工・準備工"; }
			if (stage==Stage::Earthwork) { return U"掘削・支保工"; }
			if (stage==Stage::BaseCourse) { return U"防水・覆工・インバート工"; }
			if (stage==Stage::Paving) { return U"路盤・舗装工"; }
		}
		switch (stage)
		{
		case Stage::Clearance: return U"既設物撤去工";
		case Stage::Earthwork: return elevated ? U"下部工（基礎・橋脚）" : U"土工・路床工";
		case Stage::BaseCourse: return elevated ? U"上部工（桁・床版）" : U"路盤工";
		case Stage::Paving: return elevated ? U"橋面舗装工" : U"舗装工（基層・表層）";
		case Stage::Marking: return U"区画線工";
		default: return U"供用開始";
		}
	}
	Progress progress(double elapsed, double duration, bool elevated)
	{
		Progress result;
		result.elevated = elevated;
		result.total = Clamp(elapsed / Max(1.0, duration), 0.0, 1.0);
		// Gameplay proportions, not estimates of real-world construction schedules.
		const std::array<double, 6> ends = elevated
			? std::array<double, 6>{0.10, 0.40, 0.70, 0.90, 1.0, 1.0}
			: std::array<double, 6>{0.12, 0.36, 0.56, 0.88, 1.0, 1.0};
		double start = 0;
		for (int i = 0; i < 5; ++i)
		{
			if (result.total < ends[i])
			{
				result.stage = static_cast<Stage>(i);
				result.fraction = (result.total - start) / (ends[i] - start);
				return result;
			}
			start = ends[i];
		}
		result.stage = Stage::Complete;
		result.fraction = 1;
		return result;
	}
	Progress progress(const RoadNetwork& network, const RoadEdge& edge, GameTime now)
	{
		double start = edge.constructionStartTime, duration = 60;
		if (const auto* plan = network.getPlan(edge.planId); plan && plan->constructionStart)
		{
			start = *plan->constructionStart;
			duration = plan->completionDate ? *plan->completionDate - start : plan->constructionDuration;
		}
		auto result=progress(now - start, duration, edge.useElevation); result.tunnel=edge.tunnel; return result;
	}

	namespace
	{
		struct Volume { ParcelGeometry::Quad footprint; double bottom, top; };
		/// @brief 約2 mの掃引区間内で最も深い主桁を採る。支点の両側と中央の一定断面を含める。
		double girderDepth(const BridgeLayout::Edge& layout, double start, double end)
		{
			double depth = 0;
			for (const auto& span : layout.spans)
			{
				const double a = Max(start, span.start), b = Min(end, span.end);
				if (a >= b) { continue; }
				const double middle = Clamp((span.start + span.end) * .5, a, b);
				depth = Max({ depth, span.depthAt(a), span.depthAt(middle), span.depthAt(b) });
			}
			// 通常の桁を持たない補剛桁・地下区間などは従来の撤去範囲を保つ。
			return depth > 0 ? depth : 1.5;
		}

		/// @brief 支点の真下だけに上梁と沓座の厚みを加える。門型の左右非対称な張出しも含む。
		Volume capVolume(Vec3 centre, Vec3 right, const PierLayout::Cap& cap)
		{
			const Vec2 a = (centre + right * cap.left).xz(), b = (centre + right * cap.right).xz();
			const Vec2 along = Vec2{ -right.z, right.x } * cap.halfLength;
			return { { a - along, b - along, b + along, a + along }, cap.bottom, centre.y };
		}

		/// @brief 支点の寸法は工事中・完成時のメッシュと共通。柱脚は従来どおり地表から確保する。
		void addSupports(Array<Volume>& volumes, const RoadNetwork& network, const RoadEdge& edge,
			const CubicBezier& curve, const BridgeLayout::Edge& layout, const World& world)
		{
			const auto ground = [&](Vec3 p) { return world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z)); };
			const auto widthAt = [&](float arc)
			{
				const auto [a, b] = edge.structuralSpanAt(curve.totalLength > 0 ? arc / curve.totalLength : 0.f);
				return b - a;
			};
			for (const auto& frame : layout.frames)
			{
				if (!frame.abutment) { continue; }
				const float arc = static_cast<float>(frame.arc);
				const Vec3 centre = PierLayout::deckCentre(edge, curve, arc);
				const double seat = centre.y + kRoadSurfaceLift - layout.seatDepth(frame.arc);
				volumes << capVolume(centre, tangentToRight(curve.tangentAt(arc)),
					PierLayout::abutmentCap(widthAt(arc), seat, frame.minimumSoffit));
			}
			for (const int id : layout.piers)
			{
				const auto* pier = network.getObject(id);
				if (!pier) { continue; }
				for (const auto& column : PierLayout::columnsOf(edge, curve, *pier))
				{
					volumes << Volume{ ParcelGeometry::footprint(column.position.xz(), column.footingHalf + .6, 0), -10000, column.position.y };
				}
				const float arc = Clamp(pier->arcPos, 0.f, curve.totalLength);
				const Vec3 centre = PierLayout::deckCentre(edge, curve, arc), right = tangentToRight(curve.tangentAt(arc));
				const double seat = centre.y + kRoadSurfaceLift - layout.seatDepth(arc);
				const double minimum = layout.minimumSoffit(arc);
				const auto head = PierLayout::isPortal(*pier)
					? PierLayout::portalCap(widthAt(arc) * .5 - .5, pier->columnLeft, pier->columnRight, pier->scale,
						ground(centre), pier->heightOverride, seat, minimum)
					: PierLayout::singleCap(widthAt(arc), ground(centre + right * pier->columnLeft), seat, minimum);
				volumes << capVolume(centre, right, head);
			}
		}

		uint64 cellKey(const Cell& cell)
		{
			return (static_cast<uint64>(cell.chunk.y * WORLD_CHUNKS + cell.chunk.x) << 12)
				| static_cast<uint64>(cell.cell.y * ZONE_CELLS + cell.cell.x);
		}
		void eraseCell(World& world, const Cell& cell)
		{
			if (auto* chunk = world.getChunk(cell.chunk))
			{
				chunk->buildingGrid[cell.cell] = Building{};
				chunk->zoneMap[cell.cell] = ZoneType::Unzoned;
				const int64 parcelKey = (chunkCoordToKey(cell.chunk) << 16) ^ (static_cast<int64>(cell.cell.y) << 8) ^ cell.cell.x;
				chunk->landPatches.remove_if([&](const LandPatch& patch) { return patch.sourceParcelKey == parcelKey; });
				chunk->markMeshDirty();
			}
		}
	}
	Array<Cell> affectedCells(const RoadNetwork& network, const Array<int>& edges,
		const World& world, const BoundsResolver& resolver)
	{
		Array<Cell> result;
		HashSet<uint64> found;
		const auto bridges = BridgeLayout::buildIndex(network, &world, &edges);
		for (const int edgeId : edges)
		{
			const auto* edge = network.getEdge(edgeId);
			const auto curve = network.getBezier(edgeId);
			if (!edge || !curve) continue;
			const auto& layout = BridgeLayout::at(bridges, edgeId);
			Array<Volume> volumes;
			const int segments = Max(1, static_cast<int>(Ceil(curve->totalLength / 2.0)));
			for (int i = 0; i < segments; ++i)
			{
				const float a = curve->totalLength * i / segments, b = curve->totalLength * (i + 1) / segments;
				const Vec3 p = curve->positionAt(a), q = curve->positionAt(b);
				const auto ra = RoadGeometry::structuralRangeAt(*edge, static_cast<float>(i) / segments);
				const auto rb = RoadGeometry::structuralRangeAt(*edge, static_cast<float>(i + 1) / segments);
				const Vec3 rightA = tangentToRight(curve->tangentAt(a)), rightB = tangentToRight(curve->tangentAt(b));
				auto xz = [](Vec3 v) { return Vec2{v.x, v.z}; };
				Volume volume;
				volume.footprint = { xz(p + rightA * (ra.left - 0.5)), xz(q + rightB * (rb.left - 0.5)),
					xz(q + rightB * (rb.right + 0.5)), xz(p + rightA * (ra.right + 0.5)) };
				volume.bottom = edge->useElevation ? Min(p.y, q.y) - girderDepth(layout, a, b) : -10000;
				volume.top = edge->useElevation ? Max(p.y, q.y) + 5.0 : 10000;
				volumes << volume;
			}
			if (edge->useElevation) { addSupports(volumes, network, *edge, *curve, layout, world); }
			// Bucket the short swept quads by chunk; no full-world scan when a road starts.
			HashTable<Point, Array<size_t>> buckets;
			for (size_t i = 0; i < volumes.size(); ++i)
			{
				double left = Math::Inf, right = -Math::Inf, top = Math::Inf, bottom = -Math::Inf;
				for (Vec2 p : volumes[i].footprint) { left=Min(left,p.x); right=Max(right,p.x); top=Min(top,p.y); bottom=Max(bottom,p.y); }
				for (int y = Max(0,static_cast<int>(Floor((top-32)/CHUNK_SIZE))); y <= Min(WORLD_CHUNKS-1,static_cast<int>(Floor((bottom+32)/CHUNK_SIZE))); ++y)
					for (int x = Max(0,static_cast<int>(Floor((left-32)/CHUNK_SIZE))); x <= Min(WORLD_CHUNKS-1,static_cast<int>(Floor((right+32)/CHUNK_SIZE))); ++x)
						buckets[Point{x,y}] << i;
			}
			for (const auto& [coord, indices] : buckets)
			{
				const Chunk* chunk = world.getChunk(coord);
				if (!chunk) continue;
				for (int row = 0; row < ZONE_CELLS; ++row)
					for (int col = 0; col < ZONE_CELLS; ++col)
					{
						const Building& building = chunk->buildingGrid[{col,row}];
						if (building.type == BuildingType::None && chunk->zoneMap[{col,row}] == ZoneType::Unzoned) continue;
						const Cell cell{coord,{col,row},building.type != BuildingType::None};
						if (found.contains(cellKey(cell))) continue;
						const double x = coord.x * CHUNK_SIZE + (col+.5)*16 + building.offsetX;
						const double z = coord.y * CHUNK_SIZE + (row+.5)*16 + building.offsetZ;
						const double height = cell.building ? Max(1.0f,buildingHeight(building.type)) : 50.0;
						Bounds bounds{{x,world.sampleHeight(static_cast<float>(x),static_cast<float>(z))+height*.5,z},
							{buildingFootprintXZ(building.type),height,buildingFootprintXZ(building.type)},building.angle};
						if (resolver && cell.building) { if (auto exact = resolver(*chunk,col,row)) bounds = *exact; }
						const Vec2 along{Cos(bounds.angle)*bounds.size.x*.5,Sin(bounds.angle)*bounds.size.x*.5};
						const Vec2 across{-Sin(bounds.angle)*bounds.size.z*.5,Cos(bounds.angle)*bounds.size.z*.5};
						const Vec2 center{bounds.center.x,bounds.center.z};
						const ParcelGeometry::Quad footprint{center-along-across,center+along-across,center+along+across,center-along+across};
						for (size_t index : indices)
						{
							const auto& v = volumes[index];
							if (bounds.center.y+bounds.size.y*.5 < v.bottom || bounds.center.y-bounds.size.y*.5 > v.top) continue;
							if (ParcelGeometry::overlaps(footprint,v.footprint)) { found.insert(cellKey(cell)); result << cell; break; }
						}
					}
			}
		}
		return result;
	}
	int ClearanceLedger::clear(World& world, const Array<Cell>& cells)
	{
		int removed = 0;
		for (const Cell& cell : cells)
		{
			if (auto* chunk = world.getChunk(cell.chunk); chunk && chunk->buildingGrid[cell.cell].type != BuildingType::None) ++removed;
			if (m_keys.insert(cellKey(cell)).second) m_cells << cell;
			eraseCell(world,cell);
		}
		return removed;
	}
	void ClearanceLedger::apply(World& world) const { for (const auto& cell : m_cells) eraseCell(world,cell); }
	bool ClearanceLedger::save(FilePathView path) const
	{
		JSON json;
		json[U"count"] = m_cells.size();
		for (size_t i = 0; i < m_cells.size(); ++i)
		{
			auto entry = json[U"cell_{}"_fmt(i)];
			entry[U"x"] = m_cells[i].chunk.x; entry[U"y"] = m_cells[i].chunk.y;
			entry[U"col"] = m_cells[i].cell.x; entry[U"row"] = m_cells[i].cell.y;
		}
		return json.save(path);
	}
	bool ClearanceLedger::load(FilePathView path)
	{
		const JSON json = JSON::Load(path);
		if (!json || !json.hasElement(U"count")) return false;
		const int count = json[U"count"].getOr<int>(-1);
		if (count < 0 || count > WORLD_CHUNKS*WORLD_CHUNKS*ZONE_CELLS*ZONE_CELLS) return false;
		ClearanceLedger loaded;
		for (int i=0; i<count; ++i)
		{
			const String key=U"cell_{}"_fmt(i);
			if(!json.hasElement(key)) return false;
			const auto entry = json[key];
			for(StringView field:{U"x",U"y",U"col",U"row"}) if(!entry.hasElement(field)) return false;
			Cell cell{{entry[U"x"].getOr<int>(-1),entry[U"y"].getOr<int>(-1)},
				{entry[U"col"].getOr<int>(-1),entry[U"row"].getOr<int>(-1)}};
			if (cell.chunk.x<0 || cell.chunk.y<0 || cell.chunk.x>=WORLD_CHUNKS || cell.chunk.y>=WORLD_CHUNKS
				|| cell.cell.x<0 || cell.cell.y<0 || cell.cell.x>=ZONE_CELLS || cell.cell.y>=ZONE_CELLS) return false;
			if (loaded.m_keys.insert(cellKey(cell)).second) loaded.m_cells << cell;
		}
		*this = std::move(loaded);
		return true;
	}
}
