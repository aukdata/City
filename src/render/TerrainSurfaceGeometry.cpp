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

	Array<TerrainClipVertex> clipPolygonByHeight(const Array<TerrainClipVertex>& polygon,
	                                             float planeY, bool keepBelow)
	{
		Array<TerrainClipVertex> out;
		if (polygon.size() < 3) return out;

		auto isInside = [&](const TerrainClipVertex& v)
		{
			return keepBelow
				? (v.pos.y <= planeY + kTerrainClipEpsilon)
				: (v.pos.y >= planeY - kTerrainClipEpsilon);
		};

		for (size_t i = 0; i < polygon.size(); ++i)
		{
			const TerrainClipVertex& curr = polygon[i];
			const TerrainClipVertex& next = polygon[(i + 1) % polygon.size()];
			const bool currInside = isInside(curr);
			const bool nextInside = isInside(next);

			if (currInside && nextInside)
			{
				out << next;
				continue;
			}

			const float dy = static_cast<float>(next.pos.y - curr.pos.y);
			if (Abs(dy) <= kTerrainClipEpsilon)
			{
				if (currInside && !nextInside)
					out << curr;
				continue;
			}

			const float t = Clamp(static_cast<float>((planeY - curr.pos.y) / dy), 0.0f, 1.0f);
			const TerrainClipVertex hit = lerpClipVertex(curr, next, t);

			if (currInside && !nextInside)
			{
				out << curr;
				out << hit;
			}
			else if (!currInside && nextInside)
			{
				out << hit;
				out << next;
			}
		}

		removeDegenerateClip(out);
		return out;
	}

	Array<TerrainClipVertex> clipPolygonByHalfPlaneXZ(const Array<TerrainClipVertex>& polygon,
	                                                  const Vec2& edgeA, const Vec2& edgeB,
	                                                  bool keepInside)
	{
		Array<TerrainClipVertex> out;
		if (polygon.size() < 3) return out;

		// 両側に許容幅を持たせると、細い断片が両方へ丸ごと複製され続ける。
		// 判定と交点を同じ倍精度の外積で求め、境界上の頂点だけを共有する。
		const Vec2 edge = edgeB - edgeA;
		const auto side = [&](const TerrainClipVertex& v)
		{
			const double d = edge.x * (v.pos.z - edgeA.y) - edge.y * (v.pos.x - edgeA.x);
			return keepInside ? d : -d;
		};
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

	Array<Array<TerrainClipVertex>> subtractConvexPolygonXZ(const Array<TerrainClipVertex>& subject,
	                                                        const Array<Vec2>& clipPolygon, Optional<float> roadbedY,
	                                                        Array<Array<TerrainClipVertex>>* interior)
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
			for (auto& vertex : pending) { vertex.pos.y = *roadbedY - 0.001f; }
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
