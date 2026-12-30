#include "TerrainSurfaceGeometry.hpp"

namespace TerrainSurfaceGeometry
{
	constexpr float kTerrainTileSize      = 8.0f;
	constexpr float kTerrainUvCosA        = 0.97237f;
	constexpr float kTerrainUvSinA        = 0.23345f;

	float terrainTextureTileSize(int materialKey)
	{
		switch (materialKey)
		{
		case 100: return 18.0f;
		case 101: return 30.0f;
		case 110: return 22.0f;
		case 111: return 28.0f;
		case 113: return 34.0f;
		case 114: return 24.0f;
		case 117: return 10.0f;
		case 118: return 12.0f;
		case 119: return 10.0f;
		case 120: return 11.0f;
		case 4: return 10.0f;
		case 5: return 10.0f;
		default: return kTerrainTileSize;
		}
	}

	RoadbedGrade RoadbedGrade::between(Vec2 origin, Vec2 a, Vec2 lateralA, Vec2 b, Vec2 lateralB, float rise)
	{
		if (Abs(rise) < 1e-6f || lateralA.lengthSq() < 1e-10 || lateralB.lengthSq() < 1e-10) { return {}; }
		const auto section = [&](Vec2 point, Vec2 side, Vec2 other)
		{
			Vec2 axis = Vec2{side.y, -side.x}.normalized();
			if (axis.dot(other - point) < 0) { axis = -axis; }
			return Float3{static_cast<float>(axis.x), static_cast<float>(axis.y), static_cast<float>(axis.dot(origin - point))};
		};
		return {section(a, lateralA, b), section(b, lateralB, a), rise};
	}

	double RoadbedGrade::offset(Vec2 relative) const
	{
		const auto distance = [&](Float3 plane)
		{
			return Max(0., relative.x * plane.x + relative.y * plane.y + plane.z);
		};
		const double a = distance(from), b = distance(to);
		return (rise > 0 ? a : b) * Abs(rise) / Max(1e-8, a + b);
	}

	/// @brief 取付道路の下だけを法尻と路肩で切り分け、その内側の地面を路床まで上げる。
	void fitApproachSeat(const ApproachSeat& seat, Array<Array<TerrainClipVertex>>& pieces)
	{
		const Vec2 across{-seat.land.y, seat.land.x};
		const auto point = [&](double along, double lateral) { return seat.center + seat.land * along + across * lateral; };
		// 外側の地形を大きな三角形ごと動かさない。法尻は元の地面の高さに残す。
		constexpr double toe = 1.5;
		const Array<Vec2> apron{point(-toe, seat.left - toe), point(seat.length + toe, seat.left - toe),
			point(seat.length + toe, seat.right + toe), point(-toe, seat.right + toe)};
		Array<Array<TerrainClipVertex>> outside, inside;
		for (const auto& piece : pieces)
		{
			for (auto& part : subtractConvexPolygonXZ(piece, apron, none, &inside)) { outside << std::move(part); }
		}
		// 隣の三角形と同じ交点を使うため、内側・外側とも同じ線で割る。
		const auto split = [&](Vec2 p, Vec2 direction)
		{
			Array<Array<TerrainClipVertex>> next;
			for (const auto& piece : inside)
			{
				for (bool keep : {false, true})
				{
					auto part = clipPolygonByHalfPlaneXZ(piece, p, p + direction, keep);
					if (part.size() >= 3) { next << std::move(part); }
				}
			}
			inside = std::move(next);
		};
		split(seat.center, across);
		split(point(seat.length, 0), across);
		split(point(0, seat.left), seat.land);
		split(point(0, seat.right), seat.land);
		for (auto& piece : inside)
		{
			for (auto& vertex : piece)
			{
				const Vec2 delta = vertex.pos.xz() - seat.center;
				const double along = delta.dot(seat.land), lateral = delta.dot(across);
				const double reach = Max({-along, along - seat.length, seat.left - lateral, lateral - seat.right});
				if (reach <= kTerrainClipEpsilon) { vertex.pos.y = Max(vertex.pos.y, seat.height + along * seat.slope); }
			}
			outside << std::move(piece);
		}
		pieces = std::move(outside);
	}

	Float2 terrainUvAt(const Vec3& pos, int materialKey)
	{
		const float tileSize = Max(1.0f, terrainTextureTileSize(materialKey));
		const float u = static_cast<float>(pos.x) / tileSize;
		const float v = static_cast<float>(pos.z) / tileSize;
		return Float2{ kTerrainUvCosA * u - kTerrainUvSinA * v, kTerrainUvSinA * u + kTerrainUvCosA * v };
	}

	TerrainClipVertex withMaterialUv(const TerrainClipVertex& src, int materialKey)
	{
		TerrainClipVertex out = src;
		out.tex = terrainUvAt(src.pos, materialKey);
		return out;
	}

	TerrainClipVertex lerpClipVertex(const TerrainClipVertex& a, const TerrainClipVertex& b, double t)
	{
		TerrainClipVertex out;
		out.pos = a.pos + (b.pos - a.pos) * t;
		out.tex = a.tex + (b.tex - a.tex) * static_cast<float>(t);
		return out;
	}

	float signedAreaXZ(const Array<Vec2>& polygon)
	{
		// 原点から離れた小さな道路片でも頂点の巻き順を失わない。
		if (polygon.size() < 3) { return 0; }
		double area = 0;
		for (size_t i = 1; i + 1 < polygon.size(); ++i)
		{
			const Vec2 a = polygon[i] - polygon.front(), b = polygon[i + 1] - polygon.front();
			area += a.x * b.y - b.x * a.y;
		}
		return static_cast<float>(area * .5);
	}

	RectF boundsOfPolygon(const Array<Vec2>& polygon)
	{
		if (polygon.isEmpty()) return RectF{};
		float minX = static_cast<float>(polygon[0].x);
		float maxX = static_cast<float>(polygon[0].x);
		float minY = static_cast<float>(polygon[0].y);
		float maxY = static_cast<float>(polygon[0].y);
		for (const auto& p : polygon)
		{
			minX = Min(minX, static_cast<float>(p.x));
			maxX = Max(maxX, static_cast<float>(p.x));
			minY = Min(minY, static_cast<float>(p.y));
			maxY = Max(maxY, static_cast<float>(p.y));
		}
		return RectF{ minX, minY, Max(0.0f, maxX - minX), Max(0.0f, maxY - minY) };
	}

	bool rectIntersects(const RectF& a, const RectF& b)
	{
		return (a.x < (b.x + b.w))
		    && (b.x < (a.x + a.w))
		    && (a.y < (b.y + b.h))
		    && (b.y < (a.y + a.h));
	}

	/// @brief Drop zero-area fragments at shared clipping edges before they can multiply.
	void removeDegenerateClip(Array<TerrainClipVertex>& polygon)
	{
		if (polygon.size() < 3) { polygon.clear(); return; }
		Array<TerrainClipVertex> unique;
		for (const auto& vertex : polygon)
		{
			if (unique.isEmpty() || unique.back().pos.distanceFromSq(vertex.pos) > 1e-12) { unique << vertex; }
		}
		if (unique.size() > 1 && unique.front().pos.distanceFromSq(unique.back().pos) <= 1e-12) { unique.pop_back(); }
		double area = 0.0;
		if (unique.size() >= 3)
		{
			const Vec3 origin = unique.front().pos;
			for (size_t i = 1; i + 1 < unique.size(); ++i)
			{
				const Vec3 a = unique[i].pos - origin, b = unique[i+1].pos - origin;
				area += a.x*b.z - a.z*b.x;
			}
		}
		if (Abs(area) < 1e-8) { polygon.clear(); }
		else { polygon = std::move(unique); }
	}

	/// @brief 境界をまたぐ辺だけ交点を作り、両側で同じ位置を共有する。許容幅を両側に足すと細い面が倍々に増える。
	template<class Side>
	static Array<TerrainClipVertex> clipPolygon(const Array<TerrainClipVertex>& polygon,const Side& side)
	{
		Array<TerrainClipVertex> out;
		if (polygon.size() < 3) { return out; }
		const TerrainClipVertex* previous = &polygon.back();
		double from = side(*previous);
		out.reserve(polygon.size() + 1);
		for (const auto& vertex : polygon)
		{
			const double to = side(vertex);
			if ((from < 0 && to > 0) || (from > 0 && to < 0))
			{
				out << lerpClipVertex(*previous, vertex, from / (from - to));
			}
			if (to >= 0) { out << vertex; }
			previous = &vertex;
			from = to;
		}
		removeDegenerateClip(out);
		return out;
	}

	Array<TerrainClipVertex> clipPolygonByHeight(const Array<TerrainClipVertex>& polygon,
	                                             float planeY, bool keepBelow)
	{
		return clipPolygon(polygon,[&](const TerrainClipVertex& v)
		{
			return keepBelow ? planeY - v.pos.y : v.pos.y - planeY;
		});
	}

	Array<TerrainClipVertex> clipPolygonByHalfPlaneXZ(const Array<TerrainClipVertex>& polygon,
	                                                  const Vec2& edgeA, const Vec2& edgeB,
	                                                  bool keepInside)
	{
		const Vec2 edge = edgeB - edgeA;
		return clipPolygon(polygon,[&](const TerrainClipVertex& v)
		{
			const double d = edge.x * (v.pos.z - edgeA.y) - edge.y * (v.pos.x - edgeA.x);
			return keepInside ? d : -d;
		});
	}

	Array<Array<TerrainClipVertex>> subtractConvexPolygonXZ(const Array<TerrainClipVertex>& subject,
	                                                        const Array<Vec2>& clipPolygon, Optional<float> roadbedY,
	                                                        Array<Array<TerrainClipVertex>>* interior, const RoadbedGrade* grade)
	{
		Array<Array<TerrainClipVertex>> kept;
		if (subject.size() < 3) { return kept; }
		if (clipPolygon.size() < 3) { return { subject }; }

		// 凸な切り抜きでは次の辺へ渡す内側は常に一つ。道路と交わらない場合は
		// 延長線だけで生じた分割を全部捨て、元の地面をそのまま返す。
		auto pending = subject;
		for (size_t i = 0; i < clipPolygon.size(); ++i)
		{
			const Vec2 a = clipPolygon[i], b = clipPolygon[(i + 1) % clipPolygon.size()];
			const Vec2 edge = b - a;
			if (edge.lengthSq() < 1e-16) { continue; }
			bool inside = false, outside = false;
			for (const auto& v : pending)
			{
				const double side = edge.x * (v.pos.z - a.y) - edge.y * (v.pos.x - a.x);
				inside |= side > 0;
				outside |= side < 0;
			}
			if (!inside) { return { subject }; }
			if (!outside) { continue; }
			auto part = clipPolygonByHalfPlaneXZ(pending, a, b, false);
			if (part.size() >= 3) { kept << std::move(part); }
			pending = clipPolygonByHalfPlaneXZ(pending, a, b, true);
			if (pending.size() < 3) { return { subject }; }
		}
		if (interior)
		{
			*interior << std::move(pending);
		}
		else if (roadbedY)
		{
			// 路肩から穴が見えないように舗装の下にも地面を残す。
			for (auto& vertex : pending)
			{
				const double rise = grade ? grade->offset(vertex.pos.xz() - clipPolygon.front()) : 0;
				const double floor = *roadbedY + rise - .001;
				// 勾配面の下に残る谷側の地形や先に切り下げた下道を持ち上げない。
				vertex.pos.y = grade ? Min(vertex.pos.y, floor) : floor;
			}
			if (grade && clipPolygon.size() == 4 && (grade->blendFrom || grade->blendTo))
			{
				// 分岐で隅切りが路肩の幅まで届かないとき、浅い切土の端だけを外の地形と共有する。
				const auto blend = [&](Vec2 a, Vec2 b, double height)
				{
					const Vec2 side = b - a;
					const double lengthSq = side.lengthSq();
					if (lengthSq < 1e-10) { return; }
					for (auto& piece : kept)
					{
						for (auto& vertex : piece)
						{
							const double drop = vertex.pos.y - height;
							if (drop <= 0 || drop >= kWallRelief) { continue; }
							const Vec2 relative = vertex.pos.xz() - a;
							const double fraction = Clamp(relative.dot(side) / lengthSq, 0., 1.);
							if ((relative - side * fraction).lengthSq() < 1e-10) { vertex.pos.y = height; }
						}
					}
				};
				if (grade->blendFrom) { blend(clipPolygon[0], clipPolygon[3], *roadbedY + Max(0.f, -grade->rise) - .001); }
				if (grade->blendTo) { blend(clipPolygon[1], clipPolygon[2], *roadbedY + Max(0.f, grade->rise) - .001); }
			}
			kept << std::move(pending);
		}
		return kept;
	}

	Float3 polygonNormal(const Array<TerrainClipVertex>& polygon)
	{
		if (polygon.size() < 3) return Float3{ 0.0f, 1.0f, 0.0f };
		const Vec3 a = polygon[1].pos - polygon[0].pos;
		const Vec3 b = polygon[2].pos - polygon[0].pos;
		const Vec3 n = a.cross(b);
		if (n.lengthSq() <= 1e-10) return Float3{ 0.0f, 1.0f, 0.0f };
		const Vec3 normalized = (n.y < 0.0 ? -n : n).normalized();
		return Float3{ static_cast<float>(normalized.x), static_cast<float>(normalized.y), static_cast<float>(normalized.z) };
	}

	void appendPolygonAsTriangles(const Array<TerrainClipVertex>& polygon,
	                              Array<Vertex3D>& vertices,
	                              Array<TriangleIndex32>& indices)
	{
		if (polygon.size() < 3) return;
		const Float3 normal = polygonNormal(polygon);

		for (size_t i = 1; i + 1 < polygon.size(); ++i)
		{
			const uint32 base = static_cast<uint32>(vertices.size());
			const TerrainClipVertex tri[3] = { polygon[0], polygon[i], polygon[i + 1] };
			for (const auto& v : tri)
			{
				Vertex3D vert;
				vert.pos = Float3{ static_cast<float>(v.pos.x), static_cast<float>(v.pos.y), static_cast<float>(v.pos.z) };
				vert.normal = normal;
				vert.tex = v.tex;
				vertices << vert;
			}
			const bool upward=(tri[1].pos-tri[0].pos).cross(tri[2].pos-tri[0].pos).y>=0;
			indices << (upward ? TriangleIndex32{base,base+1,base+2} : TriangleIndex32{base,base+2,base+1});
		}
	}

}
