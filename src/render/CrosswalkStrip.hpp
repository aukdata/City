#pragma once
#include "../road/CrosswalkSurface.hpp"

namespace RoadRenderDetail
{
	/// @brief 一時表示の簡易帯でも歩道を車道と同じ高さに潰さない。側面は詳細メッシュで描く。
	[[nodiscard]] inline Optional<MeshData> crossingTop(const CrosswalkSurface::Surface& surface, const RoadPart& part)
	{
		const int side = CrosswalkSurface::sideOf(part);
		if (surface.rows.isEmpty() || !surface.profile.sides[side].built || !CrosswalkSurface::raised(part)) { return none; }
		const auto& arcs = surface.arcs[side];
		MeshData mesh;
		mesh.vertices.reserve(arcs.size() * 2);
		mesh.indices.reserve(arcs.size() * 2);
		for (const float arc : arcs)
		{
			const uint32 base = static_cast<uint32>(mesh.vertices.size());
			for (const Vec2 offsets : {Vec2{part.offsetA_L, part.offsetB_L}, Vec2{part.offsetA_R, part.offsetB_R}})
			{
				Vec3 p = surface.point(arc, offsets);
				p.y += surface.profile.height(side, arc);
				mesh.vertices << Vertex3D{Float3{p}, Float3{0,1,0}, Float2{p.xz() * .5}};
			}
			if (base > 0)
			{
				mesh.indices << TriangleIndex32{base - 2, base, base - 1} << TriangleIndex32{base - 1, base, base + 1};
			}
		}
		return mesh;
	}

	/// @brief 路盤と同じ横断列で歩道、縁石、側溝、路肩を作る。追加列は路盤の弦上に置く。
	/// @details 平坦部・すりつけの端を近景と遠景の双方に残す。モデルの垂直面は底を固定して縮める。
	[[nodiscard]] inline Optional<MeshData> crossingStrip(const CrosswalkSurface::Surface& surface, const RoadPart& part,
		const RoadPartDef& def, const PartModelData& model)
	{
		const int side = CrosswalkSurface::sideOf(part);
		if (surface.rows.isEmpty() || !surface.profile.sides[side].built ||
			(!CrosswalkSurface::raised(part) && part.type != RoadPartType::Shoulder) ||
			model.isEmpty() || model.indices.isEmpty()) { return none; }

		const auto& arcs = surface.arcs[side];
		const float unitWidth = Max(.001f, def.modelUnitWidth);
		const float unitLength = Max(.1f, def.modelUnitLen);
		MeshData mesh;
		mesh.vertices.reserve(model.vertices.size() * arcs.size());
		mesh.indices.reserve(model.indices.size() * arcs.size());
		const bool tiles = part.type == RoadPartType::Curb || part.type == RoadPartType::Sidewalk;
		float start = arcs.front();
		for (const float end : arcs)
		{
			if (end <= start) { continue; }
			const uint32 base = static_cast<uint32>(mesh.vertices.size());
			const auto point = [&](float s, const Vertex3D& src)
			{
				const float across = Clamp(src.pos.x / unitWidth, 0.f, 1.f);
				const Vec2 offsets{Math::Lerp(part.offsetA_L, part.offsetA_R, across), Math::Lerp(part.offsetB_L, part.offsetB_R, across)};
				Vec3 p = surface.point(s, offsets);
				const double lift = src.pos.y + def.heightOffset;
				p.y += part.type == RoadPartType::Shoulder ? lift : lift * surface.profile.height(side, s) / CrosswalkSurface::kWalkHeight;
				return p;
			};
			for (const auto& src : model.vertices)
			{
				const float along = Clamp(src.pos.z / unitLength, 0.f, 1.f);
				const float s = Math::Lerp(start, end, along);
				const Vec3 a = point(start, src), b = point(end, src);
				const Vec3 forward = b - a;
				const Vec3 right = tangentToRight(forward);
				const Vec3 up = forward.lengthSq() > 1e-12 ? forward.normalized().cross(right) : Vec3{0,1,0};
				auto vertex = src;
				vertex.pos = Float3{a.lerp(b, along)};
				vertex.normal = Float3{right * src.normal.x + up * src.normal.y + right.cross(up) * src.normal.z};
				const float lateral = Math::Lerp(RoadGeometry::partOffsetAt(part, s / surface.length, true),
					RoadGeometry::partOffsetAt(part, s / surface.length, false), Clamp(src.pos.x / unitWidth, 0.f, 1.f));
				vertex.tex = tiles ? Float2{lateral, s} : Float2{s / unitLength, src.tex.y};
				mesh.vertices << vertex;
			}
			for (const auto& face : model.indices)
			{
				mesh.indices << TriangleIndex32{base + face.i0, base + face.i1, base + face.i2};
			}
			start = end;
		}
		return mesh;
	}
}
