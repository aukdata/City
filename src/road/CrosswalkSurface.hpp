#pragma once
#include "RoadMarkingGenerator.hpp"
#include "../world/World.hpp"

/// @brief 横断歩道に接続する歩道の高さと、路盤の分割位置を共有する。
namespace CrosswalkSurface
{
	constexpr float kWalkHeight = .15f; ///< 標準の歩道・縁石・立体側溝のモデル天端。
	constexpr float kLip = .02f;        ///< 横断接続部での車道からの段差。
	constexpr float kRamp = (kWalkHeight - kLip) / .05f;
	constexpr float kMinimumLanding = .75f;

	/// @brief 道路中心線の弧長で表した片側のすりつけ。切り口では必ず通常高へ戻す。
	struct Landing
	{
		float begin, low, center, high, end;

		[[nodiscard]] float height(float arc) const
		{
			if (arc <= begin || arc >= end) { return kWalkHeight; }
			if (arc < low) { return Math::Lerp(kWalkHeight, kLip, (arc - begin) / (low - begin)); }
			if (arc > high) { return Math::Lerp(kLip, kWalkHeight, (arc - high) / (end - high)); }
			return kLip;
		}
	};

	/// @brief 横断中心の弧長は交通判定用。両側の歩道中心との交点は斜め横断時に異なる。
	struct Crossing
	{
		int node;
		float arc;
		std::array<Landing, 2> sides;
	};

	/// @brief 左右の歩道中心。テーパーの両端を持つ。
	struct Side
	{
		Vec2 walk{0,0};
		bool built = false;
		[[nodiscard]] double center(double t) const { return Math::Lerp(walk.x, walk.y, t); }
	};

	/// @brief 標準部品の全高を変える。地面と同じ高さの蓋付き農道側溝は除く。
	inline bool raised(const RoadPart& part)
	{
		return part.type == RoadPartType::Sidewalk || part.type == RoadPartType::Curb ||
			(part.type == RoadPartType::RoadsideGutter && part.defId != U"roadside_gutter_covered_concrete");
	}

	inline int sideOf(const RoadPart& part) { return part.offsetL() + part.offsetR() < 0 ? 0 : 1; }

	struct Profile
	{
		std::array<Side, 2> sides;
		Array<Crossing> crossings;

		[[nodiscard]] float height(int side, float arc) const
		{
			float top = kWalkHeight;
			for (const auto& crossing : crossings) { top = Min(top, crossing.sides[side].height(arc)); }
			return top;
		}

		/// @brief 切下げが接近する場合は重なるすりつけの交点も分割する。
		[[nodiscard]] Array<float> breaks(int side) const
		{
			Array<float> result;
			for (const auto& crossing : crossings)
			{
				const auto& a = crossing.sides[side];
				result << a.begin << a.low << a.center << a.high << a.end;
				for (const auto& other : crossings)
				{
					const auto& b = other.sides[side];
					if (a.high < b.low && a.end > b.begin)
					{
						const float r = a.end - a.high;
						result << Math::Lerp(a.high, b.low, r / (r + b.low - b.begin));
					}
				}
			}
			return result;
		}
	};

	/// @brief 白帯の中心を通る直線と歩道中心線を平面で交差させる。曲線の内外・勾配・幅変化を含む。
	inline Landing landing(const CubicBezier& curve, const Side& side, float arc, float first, float last,
		double skew, double offset, float depth)
	{
		const Vec2 origin = curve.positionAt(arc).xz();
		const Vec2 right = tangentToRight(curve.tangentAt(arc)).xz();
		const Vec2 along{-right.y, right.x};
		const auto projected = [&](float s)
		{
			const Vec2 delta = curve.positionAt(s).xz() - origin +
				tangentToRight(curve.tangentAt(s)).xz() * side.center(s / curve.totalLength);
			return delta.dot(along) - (delta.dot(right) - offset) * skew;
		};
		// 端ぎりぎりに置かれた手動標示でも、交差点の巻込みに段差を作らない。
		const float reserve = Min({(last - first) * .25f, kMinimumLanding + (kWalkHeight - kLip) / .08f, arc - first, last - arc});
		const auto solve = [&](double target)
		{
			float s = arc;
			constexpr float kProbe = .1f;
			for (int i = 0; i < 4; ++i)
			{
				const double delta = projected(s) - target;
				if (Abs(delta) < .001) { break; }
				const float a = Max(first, s - kProbe), b = Min(last, s + kProbe);
				const double derivative = (projected(b) - projected(a)) / (b - a);
				if (derivative < .1) { break; }
				s = Clamp(s - static_cast<float>(delta / derivative), first, last);
			}
			return s;
		};
		// 斜めの横断線を先に優先し、余裕がない側だけ水平区間を短くする。
		const float center = Clamp(solve(0), first + reserve, last - reserve);
		const float half = Min(kMinimumLanding, reserve * .5f);
		const float low = Min(center - half, Max(first + kRamp, solve(-depth * .5)));
		const float high = Max(center + half, Min(last - kRamp, solve(depth * .5)));
		return {Max(first, low - kRamp), low, center, high, Min(last, high + kRamp)};
	}

	/// @brief 描画対象の横断歩道だけを集める。手動の追加、置換、抑制も標示生成に従う。
	inline Profile build(const RoadNetwork& roads, const RoadEdge& edge, const CubicBezier& curve)
	{
		Profile result;
		if ((edge.edgeState != EdgeState::Open && edge.edgeState != EdgeState::Existing) ||
			!edge.isRoadbedBuilt() || (edge.roadType != RoadType::Arterial && roads.manualMarkings().isEmpty())) { return result; }
		const auto grid = RoadGeometry::pavementGrid(edge, curve.totalLength);
		const float first = grid.start, last = grid.end;
		if (last - first <= .1f) { return result; }
		for (const auto& part : edge.parts)
		{
			if (!RoadGeometry::isRenderableStrip(part) || part.type != RoadPartType::Sidewalk || part.width() < .7f) { continue; }
			auto& side = result.sides[sideOf(part)];
			if (side.built) { continue; }
			side.built = true;
			side.walk = {(part.offsetA_L + part.offsetA_R) * .5, (part.offsetB_L + part.offsetB_R) * .5};
		}
		if (!result.sides[0].built && !result.sides[1].built) { return result; }
		auto placements = RoadMarkingGenerator::collectEdge(roads, edge, {false, true, false});
		// ノード指定の手動標示も edgeId に従って同じ路盤へ投影される。
		for (const auto& manual : roads.manualMarkings())
		{
			if (manual.scope != RoadMarkingScope::Node || manual.edgeId != edge.id || manual.kind != RoadMarkingKind::Crosswalk ||
				manual.overrideMode == RoadMarkingOverrideMode::Suppress || !roads.getNode(manual.nodeId)) { continue; }
			placements << manual;
			placements.back().nodeEndId = -1;
		}
		for (const auto& marking : placements)
		{
			if (marking.kind != RoadMarkingKind::Crosswalk || marking.arcOffset <= first || marking.arcOffset >= last) { continue; }
			const auto fitted = RoadMarkingGenerator::fitCrosswalk(marking, edge, curve.totalLength);
			const auto range = RoadGeometry::roadbedRangeAt(edge, fitted.arcOffset / curve.totalLength);
			if (!range.valid) { continue; }
			const float center = RoadMarkingGenerator::crosswalkSpan(fitted, range).second;
			Crossing crossing{fitted.overrideMode == RoadMarkingOverrideMode::Add && !fitted.autoGenerated ? -1 : fitted.nodeEndId,
				fitted.arcOffset, {}};
			for (int i = 0; i < 2; ++i)
			{
				crossing.sides[i] = landing(curve, result.sides[i], fitted.arcOffset, first, last,
					Math::Tan(fitted.angleOffset), center, fitted.length);
			}
			result.crossings << crossing;
		}
		return result;
	}

	/// @brief 排水桝が浮いたり横断口を塞いだりしないよう、すりつけを含めて予約する。
	inline Array<Vec2> drainExclusions(const RoadNetwork& roads, const RoadEdge& edge, const CubicBezier& curve)
	{
		Array<Vec2> result;
		constexpr double kHalfDrain = .35;
		const auto profile = build(roads, edge, curve);
		for (const auto& crossing : profile.crossings)
		{
			for (int i = 0; i < 2; ++i)
			{
				if (!profile.sides[i].built) { continue; }
				const auto& side = crossing.sides[i];
				result << Vec2{side.begin - kHalfDrain, side.end + kHalfDrain};
			}
		}
		return result;
	}

	/// @brief 路盤の実際の頂点列を再利用。長い道路でも横断部だけ分割を追加し、隣の帯との境界は弦上に置く。
	struct Row
	{
		float arc;
		Vec3 center, right;
		[[nodiscard]] Vec3 at(double offset) const { return center + right * offset; }
	};

	struct Surface
	{
		Profile profile;
		Array<Row> rows;
		float length = 0;
		std::array<Array<float>, 2> arcs; ///< 同じ側の全ての部品で共通の分割位置。

		/// @brief 曲線とテーパーを区間ごとの直線でつなぐ。路盤の横端に T 字の隙間を作らない。
		[[nodiscard]] Vec3 point(float arc, Vec2 offsets) const
		{
			const auto it = std::lower_bound(rows.begin(), rows.end(), arc, [](const Row& a, float s){ return a.arc < s; });
			const auto at = [&](const Row& row){ return row.at(Math::Lerp(offsets.x, offsets.y, double(row.arc / length))); };
			if (it == rows.begin()) { return at(rows.front()); }
			if (it == rows.end()) { return at(rows.back()); }
			const auto& a = *(it - 1);
			return at(a).lerp(at(*it), (arc - a.arc) / (it->arc - a.arc));
		}

		/// @brief 延長舗装があっても歩道は交差点の切り口で止める。
		[[nodiscard]] Vec3 sidewalk(int side, float arc) const
		{
			return point(arc, profile.sides[side].walk) + Vec3{0, profile.height(side, arc), 0};
		}
	};

	/// @brief 横断線と路盤三角形の辺との交点を、経路の進捗率と高さの折れ線にする。
	/// @details 斜交では両端の弧長の線形補間と実際の路盤高がずれる。グラフ再構築時だけ求める。
	inline Array<Vec2> walkSection(Vec3 from, Vec3 to, const MeshData& roadbed)
	{
		Array<Vec2> section{{0, from.y}, {1, to.y}};
		const Vec2 line = (to - from).xz();
		const auto intersect = [&](uint32 first, uint32 last)
		{
			const Vec3 a{roadbed.vertices[first].pos}, b{roadbed.vertices[last].pos};
			const Vec2 side = (b - a).xz(), delta = (a - from).xz();
			const double determinant = line.cross(side);
			if (Abs(determinant) < 1e-10) { return; }
			const double t = delta.cross(side) / determinant, u = delta.cross(line) / determinant;
			if (t <= 0 || t >= 1 || u < 0 || u > 1) { return; }
			// 白帯の上面を通る。縞ごとに足元を上下させず、路肩から縁端にも連続させる。
			section << Vec2{t, Math::Lerp(a.y, b.y, u) + kRoadLineLift - kRoadSurfaceLift};
		};
		for (const auto& face : roadbed.indices)
		{
			intersect(face.i0, face.i1);
			intersect(face.i1, face.i2);
			intersect(face.i2, face.i0);
		}
		section.sort_by([](Vec2 a, Vec2 b){ return a.x < b.x; });
		return section;
	}

	/// @brief 横断リンク上の高さ。共有辺や頂点で重複した折点は読み飛ばす。
	inline double walkHeight(const Array<Vec2>& section, double t)
	{
		Vec2 a = section.front();
		for (const Vec2 b : section)
		{
			if (b.x <= a.x) { continue; }
			if (t <= b.x) { return Math::Lerp(a.y, b.y, (t - a.x) / (b.x - a.x)); }
			a = b;
		}
		return section.back().y;
	}

	/// @brief 歩行グラフの再構築と路面生成時に一度作る。高さスナップショットは横断のある道路だけ保持。
	inline Surface sample(Profile profile, const RoadEdge& edge, const CubicBezier& curve, const World& world,
		const RoadGeometry::PavementGrid& grid)
	{
		Surface result{std::move(profile), {}, curve.totalLength, {}};
		if (result.profile.crossings.isEmpty()) { return result; }
		result.rows.reserve(grid.count + 1);
		for (int i = 0; i <= grid.count; ++i)
		{
			const float arc = grid.arc(i);
			Vec3 center = curve.positionAt(arc);
			const double terrain = edge.usesDesignHeight() ? center.y : world.sampleHeight(static_cast<float>(center.x), static_cast<float>(center.z));
			center.y = RoadGeometry::surfaceY(edge, center, terrain);
			result.rows << Row{arc, center, tangentToRight(curve.tangentAt(arc))};
		}
		for (int side = 0; side < 2; ++side)
		{
			if (!result.profile.sides[side].built) { continue; }
			auto& arcs = result.arcs[side];
			for (const auto& row : result.rows) { arcs << row.arc; }
			// 既存の路盤の列は動かさず、必要な位置にだけ折点を追加する。
			for (const float arc : result.profile.breaks(side))
			{
				const auto it = std::lower_bound(arcs.begin(), arcs.end(), arc);
				if (it == arcs.begin() || it == arcs.end() || *it - arc < .001f || arc - *(it - 1) < .001f) { continue; }
				arcs.insert(it, arc);
			}
		}
		return result;
	}
}
