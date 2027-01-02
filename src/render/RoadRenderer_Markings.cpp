#include "RoadRenderer.hpp"
#include "RoadRenderDetail.hpp"
#include "CrossingPaint.hpp"
#include "MeshGeometry.hpp"
#include "../road/RoadArrow.hpp"
#include "../road/JunctionGuidance.hpp"
#include "../road/RoadMarkingGenerator.hpp"
#include "../road/NodeMarkings.hpp"
#include "../road/LaneTaper.hpp"

using namespace RoadRenderDetail;

static std::function<Vec3(const Vec3&, const Vec3&)> sharedEndLineAdjust(const RoadNetwork& network, const RoadEdge& edge, float lateral, bool atA);

/// @file
/// @brief 車線・横断歩道・停止線・矢印の構築。

namespace
{
	struct LineStyle { ColorF color; float lineWidth; float dashLen; float gapLen; };
	struct EdgeLineInfo { Vec3 pos; Vec3 tangent; };
	/// @brief ベジェに沿った破線（または実線）ポリゴン帯を追記する
	/// @param sStart  描画開始弧長 [m]
	/// @param sEnd    描画終了弧長 [m]
	void appendDashedStrip(
		Array<Vertex3D>&        vertices,
		Array<TriangleIndex32>& indices,
		const CubicBezier&      bez,
		const World&            world,
		float offsetA, float offsetB, float halfLW,
		float dashLength, float gapLength,
		float sStart, float sEnd,
		float terrainLift = static_cast<float>(kRoadLineLift),
		bool useElevation = false,
		const std::function<Vec3(const Vec3&, const Vec3&)>& adjust = {})
	{
		const float spanLen  = sEnd - sStart;
		if (spanLen <= 0.0f) return;

		const bool  solid    = (dashLength <= 0.0f || gapLength <= 0.0f);
		const float cycleLen = dashLength + gapLength;
		const int   N        = Clamp(static_cast<int>(spanLen / 2.0f) + 1, 5, 200);
		const float totalLen = bez.totalLength;

		for (int i = 0; i < N; ++i)
		{
			const float s0   = sStart + (i       / static_cast<float>(N)) * spanLen;
			const float s1   = sStart + ((i + 1) / static_cast<float>(N)) * spanLen;
			const float sMid = (s0 + s1) * 0.5f;

			if (!solid && (Math::Fmod(sMid - sStart, cycleLen) >= dashLength))
				continue;

			const uint32 base = static_cast<uint32>(vertices.size());

			for (int j = 0; j <= 1; ++j)
			{
				const float   s  = (j == 0) ? s0 : s1;
				const auto    sl = makeSlice(bez, world, s, terrainLift, useElevation);
				// A端→B端のオフセット線形補間でテーパーを表現
				const float   t  = (totalLen > 0.0f) ? (s / totalLen) : 0.0f;
				const float   offset = offsetA * (1.0f - t) + offsetB * t;
				Vec3          lc = sl.center + sl.right * offset;
				if (adjust) { lc = adjust(lc, sl.right); }
				vertices << makeVert(lc - sl.right * halfLW, 0.0f, s / totalLen);
				vertices << makeVert(lc + sl.right * halfLW, 1.0f, s / totalLen);
			}

			appendQuad(indices, base, base + 1, base + 2, base + 3);
		}
	}

	/// @brief 2 点間をつなぐ平たい帯（路面塗り用の短冊）を追記する
	void appendBar(Array<Vertex3D>& vertices, Array<TriangleIndex32>& indices,
	               const Vec3& p0, const Vec3& p1, float halfLW)
	{
		const Vec3 dir = p1 - p0;
		const double lenXZ = Math::Sqrt(dir.x * dir.x + dir.z * dir.z);
		if (lenXZ < 1e-6) return;
		const Vec3 perp{ dir.z / lenXZ, 0.0, -dir.x / lenXZ };
		const uint32 base = static_cast<uint32>(vertices.size());
		vertices << makeVert(p0 - perp * halfLW, 0.0f, 0.0f);
		vertices << makeVert(p0 + perp * halfLW, 1.0f, 0.0f);
		vertices << makeVert(p1 - perp * halfLW, 0.0f, 1.0f);
		vertices << makeVert(p1 + perp * halfLW, 1.0f, 1.0f);
		appendQuad(indices, base, base + 1, base + 2, base + 3);
	}

	/// @brief レーン領域内に縞塗り（ゼブラ/導流帯）を敷き詰める
	/// @param chevron true: 「く」の字（導流帯） / false: 斜線（立入り禁止部分）
	void appendLaneStripes(
		Array<Vertex3D>&        vertices,
		Array<TriangleIndex32>& indices,
		const CubicBezier&      bez,
		const World&            world,
		float offA_L, float offA_R, float offB_L, float offB_R,
		float sStart, float sEnd,
		bool  chevron,
		float terrainLift = static_cast<float>(kRoadLineLift),
		bool  useElevation = false)
	{
		const float totalLen = bez.totalLength;
		if (totalLen <= 0.0f || sEnd <= sStart) return;

		constexpr float kSpacing = 3.2f;
		constexpr float kHalfLW  = 0.24f;

		auto offsetsAt = [&](float s, float& oL, float& oR)
		{
			const float t = Clamp(s / totalLen, 0.0f, 1.0f);
			oL = offA_L * (1.0f - t) + offB_L * t;
			oR = offA_R * (1.0f - t) + offB_R * t;
		};

		for (float s = sStart+kHalfLW; s < sEnd-kHalfLW; s += kSpacing)
		{
			float oL0, oR0;
			offsetsAt(s, oL0, oR0);
			const float width = Abs(oR0 - oL0);
			if (width < 1.0f || s+width*.5f+kHalfLW>sEnd) { continue; }

			const auto sl0 = makeSlice(bez, world, s, terrainLift, useElevation);
			const Vec3 pL  = sl0.center + sl0.right * oL0;
			const Vec3 pR  = sl0.center + sl0.right * oR0;

			if (chevron)
			{
				const float sApex = Min(s + width * 0.5f, totalLen);
				float oLa, oRa;
				offsetsAt(sApex, oLa, oRa);
				const auto slA = makeSlice(bez, world, sApex, terrainLift, useElevation);
				const Vec3 pC = slA.center + slA.right * ((oLa + oRa) * 0.5f);
				appendBar(vertices, indices, pL, pC, kHalfLW);
				appendBar(vertices, indices, pC, pR, kHalfLW);
			}
			else
			{
				const float sR = Min(s + width * 0.5f, totalLen);
				float oLb, oRb;
				offsetsAt(sR, oLb, oRb);
				const auto slR = makeSlice(bez, world, sR, terrainLift, useElevation);
				const Vec3 pRr = slR.center + slR.right * oRb;
				appendBar(vertices, indices, pL, pRr, kHalfLW);
			}
		}
	}

	LineStyle lineStyleFor(LineType lt)
	{
		switch (lt)
		{
		case LineType::SolidWhite:   return { ColorF{1,1,1}, 0.15f, 0, 0 };
		case LineType::DashedWhite:  return { ColorF{1,1,1}, 0.15f, 8, 12 };
		// 本線と変速車線の境界は、通常の車線境界線より太く短い周期の破線（幅 45cm、線 3m・間隔 3m）。
		case LineType::DashedWhiteThick: return { ColorF{1,1,1}, 0.45f, 3, 3 };
		// 日本の黄色の区画線は橙に近い（写真の実測で sRGB 0.95, 0.65, 0.15 付近）。
		case LineType::SolidYellow:  return { ColorF{ 0.95, 0.64, 0.13 }, 0.16f, 0, 0 };
		case LineType::DoubleYellow: return { ColorF{ 0.95, 0.64, 0.13 }, 0.16f, 0, 0 };
		default: return {};
		}
	}

	/// @brief 外側線を舗装の端から内側へ寄せた横位置 [m]。
	/// @details 舗装の端に中心を置くと、線の外側の半分が路盤の外へ切り落とされる。区間とつなぎ目で同じ位置を使い、線を途切れさせない。
	float insidePavement(const RoadEdge& edge, float offset, float t)
	{
		constexpr float kInset = 0.1f;
		const auto range = RoadGeometry::roadbedRangeAt(edge, t);
		return range.valid && range.width() > kInset * 4 ? Clamp(offset, range.left + kInset, range.right - kInset) : offset;
	}

	EdgeLineInfo calcEdgeLineAt(const RoadNetwork& network, int nodeId, const World& world,
	                            const RoadEdge& edge, float offset)
	{
		const RoadNode* node = network.getNode(nodeId);
		const auto bez = network.getBezier(edge.id);
		if (!node || !bez) return { node ? node->position : Vec3{}, Vec3{0, 0, 1} };
		const bool isNodeA = (edge.nodeA == nodeId);
		const float capRad = isNodeA ? edge.cutoffA : edge.cutoffB;
		const float s = isNodeA
			? Clamp(capRad - 0.1f, 0.0f, bez->totalLength * 0.45f)
			: Clamp(bez->totalLength - capRad + 0.1f, bez->totalLength * 0.55f, bez->totalLength);
		offset = insidePavement(edge, offset, s / Max(0.01f, bez->totalLength));
		const Vec3 pos = bez->positionAt(s);
		const Vec3 rawTan = bez->tangentAt(s);
		const Vec3 right = tangentToRight(rawTan);
		const Vec3 tan = isNodeA ? -rawTan : rawTan;
		const double lineY = edge.usesDesignHeight()
			? pos.y + kRoadLineLift
			: world.sampleHeight(static_cast<float>(pos.x), static_cast<float>(pos.z)) + kRoadLineLift;
		return { Vec3{ pos.x, lineY, pos.z } + right * static_cast<double>(offset), tan };
	}

	/// @brief 2点間をベジェ曲線で結ぶ車線ライン
	/// @param tanFrom from 地点の進行方向（外向き）
	/// @param tanTo   to 地点の進行方向（外向き）
	void appendBezierLine(Array<RoadRenderer::LaneLineBatch>& out,
	                      const Vec3& from, const Vec3& to,
	                      const Vec3& tanFrom, const Vec3& tanTo,
	                      float lineWidth, const ColorF& color, [[maybe_unused]] const World& world, const MeshData* surface = nullptr, bool roundBend = false, float dash = 0, float gap = 0)
	{
		const Vec3 diff = to - from;
		if (diff.lengthSq() < 0.01) return;
		const double dist = diff.length();
		double ctrlLen = dist * 0.4;
		if (roundBend)
		{
			const Vec2 a{tanFrom.x,tanFrom.z}, b{tanTo.x,tanTo.z};
			if (a.lengthSq() > 1e-8 && b.lengthSq() > 1e-8)
			{
				const double cosine = Clamp(a.normalized().dot(b.normalized()),-1.0,1.0);
				// Circular-arc cubic handles match the two tangent-fitted road boundaries.
				ctrlLen = dist * (2.0 / 3.0) / (1.0 + Sqrt((1.0-cosine)*0.5));
			}
		}

		// XZ 平面でベジェ曲線を構築（Y は線形補間）
		// tanFrom = from の出発方向（ノード内向き）
		// tanTo   = to の出発方向（ノード内向き）
		const Vec3 cp1{ from.x + tanFrom.x * ctrlLen, 0.0, from.z + tanFrom.z * ctrlLen };
		const Vec3 cp2{ to.x   + tanTo.x   * ctrlLen, 0.0, to.z   + tanTo.z   * ctrlLen };

		const int divisions = Clamp(static_cast<int>(Ceil(dist / 1.5)),12,64);
		const double hw = static_cast<double>(lineWidth * 0.5f);
		// 短い継ぎ目には破線の周期が収まるときだけ、整数本を均等に割り付ける。
		const int cycles=gap>0 ? static_cast<int>(Round(dist/(dash+gap))) : 0;
		const double phaseScale=cycles*(dash+gap)/divisions;
		MeshData md;

		for (int k = 0; k <= divisions; ++k)
		{
			const double t = k / static_cast<double>(divisions);
			const double u = 1.0 - t;
			// cubic bezier: B(t) = (1-t)^3*P0 + 3(1-t)^2*t*P1 + 3(1-t)*t^2*P2 + t^3*P3
			const Vec3 pos = from * (u * u * u) + cp1 * (3 * u * u * t)
			               + cp2 * (3 * u * t * t) + to * (t * t * t);
			// tangent: B'(t)
			const Vec3 tan = (cp1 - from) * (3 * u * u) + (cp2 - cp1) * (6 * u * t)
			               + (to - cp2) * (3 * t * t);
			const Vec3 right = tangentToRight(tan.lengthSq() > 0.001 ? tan.normalized() : diff.normalized());
			// Y は from → to の線形補間（路面高さを維持）
			const Vec3 p{ pos.x, from.y + (to.y - from.y) * t, pos.z };
			const uint32 base = static_cast<uint32>(md.vertices.size());
			md.vertices << makeVert(p - right * hw, 0, static_cast<float>(t));
			md.vertices << makeVert(p + right * hw, 1, static_cast<float>(t));

			// 次の区間は破線の先頭から描き始めるので、手前は空白で終える。
			if (k>0 && (gap<=0 || Math::Fmod((divisions-k+.5)*phaseScale,static_cast<double>(dash+gap))>=gap))
			{
				appendQuad(md.indices,base-2,base-1,base,base+1);
			}
		}
		if (md.indices.isEmpty()) { return; }
		if (surface) { md = RoadGeometry::projectMarking(md,*surface); }
		if (!md.vertices.isEmpty())
			out << RoadRenderer::LaneLineBatch{ color.removeSRGBCurve(), md };
	}

	/// @brief ノード内の区画線の曲線。両端の切り口から、道路の向きに沿って出る 3 次ベジェ（高さは線形補間）。
	/// @brief 節点の端の横位置を、切り口（calcEdgeLineAt が測る位置）での同じ車線境界の横位置に直す。
	/// 端で車線を寄せる道路（ランプなど）は、切り口が長いと端の値のままでは舗装の外へずれる。
	float lateralAtCut(const RoadNetwork& network, int nodeId, const RoadEdge& edge, float lateral)
	{
		const auto bez = network.getBezier(edge.id);
		if (!bez || bez->totalLength <= 0) { return lateral; }
		const bool isNodeA = edge.nodeA == nodeId;
		const float capRad = isNodeA ? edge.cutoffA : edge.cutoffB;
		const float s = isNodeA
			? Clamp(capRad - 0.1f, 0.0f, bez->totalLength * 0.45f)
			: Clamp(bez->totalLength - capRad + 0.1f, bez->totalLength * 0.55f, bez->totalLength);
		const float ft = s / bez->totalLength;
		for (const auto& lane : edge.lanes)
		{
			const float endL = isNodeA ? lane.offsetA_L : lane.offsetB_L, endR = isNodeA ? lane.offsetA_R : lane.offsetB_R;
			if (Abs(endL - lateral) < .05f) { return Math::Lerp(lane.offsetA_L, lane.offsetB_L, ft); }
			if (Abs(endR - lateral) < .05f) { return Math::Lerp(lane.offsetA_R, lane.offsetB_R, ft); }
		}
		return lateral;
	}

	Optional<CubicBezier> nodeLineCurve(const RoadNetwork& network, int nodeId, const World& world, const NodeMarkingLine& line)
	{
		const RoadEdge* from = network.getEdge(line.from.edgeId);
		const RoadEdge* to = network.getEdge(line.to.edgeId);
		if (!from || !to) { return none; }
		const auto a = calcEdgeLineAt(network, nodeId, world, *from, lateralAtCut(network, nodeId, *from, line.from.lateral));
		const auto b = calcEdgeLineAt(network, nodeId, world, *to, lateralAtCut(network, nodeId, *to, line.to.lateral));
		const double distance = (b.pos - a.pos).length();
		if (distance < .1) { return none; }
		const double handle = distance * .4;
		const Vec3 c1 = a.pos + Vec3{ a.tangent.x, 0, a.tangent.z } * handle, c2 = b.pos + Vec3{ b.tangent.x, 0, b.tangent.z } * handle;
		return CubicBezier{ a.pos, Vec3{ c1.x, Math::Lerp(a.pos.y, b.pos.y, 1.0 / 3), c1.z }, Vec3{ c2.x, Math::Lerp(a.pos.y, b.pos.y, 2.0 / 3), c2.z }, b.pos };
	}

	/// @brief 優先交差点の中心を破線一本の中央に合わせ、切り口をまたぐ線を同じ位置で分割する。
	template<class Paint>
	void throughStrokes(const LineStyle& style, float begin, float end, float origin, Paint paint)
	{
		if (style.dashLen <= 0 || style.gapLen <= 0) { paint(begin,end); return; }
		const float period = style.dashLen + style.gapLen;
		const float half = style.dashLen * .5f;
		for (float center = origin + Floor((begin - origin) / period) * period; center < end + half; center += period)
		{
			const float left = Max(begin,center-half), right = Min(end,center+half);
			if (right-left > .01f) { paint(left,right); }
		}
	}

	/// @brief 一般道の中央破線は 5 m / 5 m、同方向の車線境界は 6 m / 9 m。
	LineStyle arterialStyle(bool center)
	{
		return center ? LineStyle{ ColorF{ 1 }, .15f, 5, 5 } : LineStyle{ ColorF{ 1 }, .15f, 6, 9 };
	}

	/// @brief 交差点側から正確な弧長で破線を割り付ける。両端に制約があれば周期の端数を均等に配分する。
	template<class Paint>
	void approachStrokes(const LineStyle& style, float begin, float end, float length,
		bool priorityA, bool priorityB, bool junctionA, bool junctionB, Paint paint)
	{
		if ((priorityA || priorityB) && (!junctionA || !junctionB))
		{
			throughStrokes(style, begin, end, priorityA ? 0.f : length, paint);
			return;
		}
		const float dash = style.dashLen;
		const float period = dash + style.gapLen;
		const bool reverse = !junctionA && junctionB;
		if (!junctionA || !junctionB)
		{
			for (float offset = 0; offset < end - begin; offset += period)
			{
				const float from = reverse ? Max(begin, end - offset - dash) : begin + offset;
				const float to = reverse ? end - offset : Min(end, from + dash);
				if (to - from > .01f) { paint(from, to); }
			}
			return;
		}

		// 優先交差点の切り口に最も近い破線は、交差点内の throughStrokes と同じ中心に固定する。
		// 端数はその内側の区間だけに配分し、切り口をまたぐ一本が二つの短い線に割れるのを防ぐ。
		const float first = priorityA ? Round(begin / period) * period : begin + dash * .5f;
		const float last = priorityB ? length - Round((length - end) / period) * period : end - dash * .5f;
		const float span = last - first;
		if (span < dash)
		{
			paint(begin, end);
			return;
		}
		const int cycles = Max(1, static_cast<int>(Round(span / period)));
		const float pitch = span / cycles;
		const float half = Min(dash, pitch * .5f) * .5f;
		for (int i = 0; i <= cycles; ++i)
		{
			const float center = first + i * pitch;
			const float radius = ((i == 0 && priorityA) || (i == cycles && priorityB)) ? dash * .5f : half;
			const float from = i == 0 && !priorityA ? begin : Max(begin, center - radius);
			const float to = i == cycles && !priorityB ? end : Min(end, center + radius);
			if (to - from > .01f) { paint(from, to); }
		}
	}

	/// @brief 優先道路の内側の境界だけを、交差点の舗装面に沿ってつなぐ。外側線は脇道の口を塞がない。
	Array<RoadRenderer::LaneLineBatch> throughLines(const RoadNetwork& network,const RoadNode& node,
		const RoadPriority::Through& main,const World& world)
	{
		const auto& first = *main.first;
		const auto& second = *main.second;
		auto a = NodeMarkings::boundaries(first,node.id);
		auto b = NodeMarkings::boundaries(second,node.id);
		if (a.size() != b.size() || a.size() < 3) { return {}; }
		const bool atA = first.nodeA == node.id, atB = second.nodeA == node.id;
		if (atA == atB) { b.reverse(); }
		const auto cap = JunctionGeometry::build(network,node.id,false,&world);
		const float before = atA ? first.cutoffA : first.cutoffB;
		const float after = atB ? second.cutoffA : second.cutoffB;
		if (before + after < .1f) { return {}; }
		Array<RoadRenderer::LaneLineBatch> result;
		for (size_t i = 1; i+1 < a.size(); ++i)
		{
			if (a[i].second == LineType::None || b[i].second == LineType::None) { continue; }
			const auto type = NodeMarkings::stronger(a[i].second,b[i].second);
			const NodeMarkingLine line{{first.id,a[i].first},{second.id,b[i].first},type};
			const auto path = nodeLineCurve(network,node.id,world,line);
			if (!path) { continue; }
			const bool center = first.lanes.any([&](const Lane& lane)
			{
				return lane.dir == LaneDir::Forward && Abs((atA ? lane.offsetA_R : lane.offsetB_R) - a[i].first) < .01f;
			}) && first.lanes.any([&](const Lane& lane)
			{
				return lane.dir == LaneDir::Backward && Abs((atA ? lane.offsetA_L : lane.offsetB_L) - a[i].first) < .01f;
			});
			const LineStyle style = type == LineType::DashedWhite ? arterialStyle(center) : lineStyleFor(type);
			MeshData paint;
			const float scale = path->totalLength / (before + after);
			throughStrokes(style,-before,after,0.f,[&](float from,float to)
			{
				appendDashedStrip(paint.vertices,paint.indices,*path,world,0,0,style.lineWidth*.5f,
					0,0,(before+from)*scale,(before+to)*scale,0.f,true);
			});
			MeshData projected = RoadGeometry::projectMarking(paint,cap.asphalt);
			if (!projected.indices.isEmpty()) { result << RoadRenderer::LaneLineBatch{style.color.removeSRGBCurve(),projected}; }
		}
		return result;
	}

	/// @brief 節点の区画線を、つながる 2 本の道路に沿う点列で作る。切り口 → 節点 → 切り口の順。
	/// @details 各道路の上では、その車線境界の横位置（A 端と B 端の間を線形に移る）に沿う。2 本の道路が重なる区間で
	///   相手の車線へ食い込む線は、向かい合う線と中点の 1 本にそろえる（sharedEndLineAdjust）。
	Array<Vec3> nodeLinePath(const RoadNetwork& network, int nodeId, const World& world, const NodeMarkingLine& line)
	{
		Array<Vec3> points;
		for (const bool incoming : { true, false })
		{
			const NodeLineEnd& end = incoming ? line.from : line.to;
			const RoadEdge* edge = network.getEdge(end.edgeId);
			const auto bez = network.getBezier(end.edgeId);
			if (!edge || !bez || bez->totalLength <= 0) { return {}; }
			const bool atA = edge->nodeA == nodeId;
			const float length = bez->totalLength;
			const float cut = Clamp(atA ? edge->cutoffA : edge->cutoffB, 0.0f, length);
			// 境界の A 端・B 端の横位置。
			Optional<std::pair<float, float>> offsets;
			for (const auto& lane : edge->lanes)
			{
				if (Abs((atA ? lane.offsetA_L : lane.offsetB_L) - end.lateral) < .05f) { offsets = std::pair{ lane.offsetA_L, lane.offsetB_L }; break; }
				if (Abs((atA ? lane.offsetA_R : lane.offsetB_R) - end.lateral) < .05f) { offsets = std::pair{ lane.offsetA_R, lane.offsetB_R }; break; }
			}
			if (!offsets) { offsets = std::pair{ end.lateral, end.lateral }; }
			const auto adjust = sharedEndLineAdjust(network, *edge, end.lateral, atA);
			const int count = Max(2, static_cast<int>(Ceil(cut / 1.5f)));
			for (int i = 0; i <= count; ++i)
			{
				// 流入側は切り口から節点へ、流出側は節点から切り口へ。
				const float fromNode = cut * (incoming ? 1.0f - i / static_cast<float>(count) : i / static_cast<float>(count));
				if (!incoming && i == 0 && !points.isEmpty()) { continue; }
				const float s = atA ? fromNode : length - fromNode;
				const auto slice = makeSlice(*bez, world, s, kRoadLineLift, edge->usesDesignHeight());
				Vec3 p = slice.center + slice.right * static_cast<double>(Math::Lerp(offsets->first, offsets->second, s / length));
				if (adjust) { p = adjust(p, slice.right); }
				points << p;
			}
		}
		return points;
	}

	/// @brief 点列に沿う帯（実線・破線）。
	void appendPolylineStrip(MeshData& md, const Array<Vec3>& points, float halfWidth, float dashLength, float gapLength)
	{
		const bool solid = dashLength <= 0 || gapLength <= 0;
		double arc = 0;
		for (size_t i = 0; i + 1 < points.size(); ++i)
		{
			const Vec3 a = points[i], b = points[i + 1];
			const Vec3 d{ b.x - a.x, 0, b.z - a.z };
			const double length = d.length();
			if (length < 1e-4) { continue; }
			const double mid = arc + length * .5;
			arc += length;
			if (!solid && Math::Fmod(mid, static_cast<double>(dashLength + gapLength)) >= dashLength) { continue; }
			// 継ぎ目で隙間が出ないよう、両端の向きは前後の区間との平均にする。
			const auto rightAt = [&](size_t k) -> Vec3
			{
				const Vec3 before = points[k > 0 ? k - 1 : k], after = points[Min(k + 1, points.size() - 1)];
				Vec3 t{ after.x - before.x, 0, after.z - before.z };
				if (t.lengthSq() < 1e-8) { t = d; }
				return tangentToRight(t.normalized());
			};
			const Vec3 ra = rightAt(i) * static_cast<double>(halfWidth), rb = rightAt(i + 1) * static_cast<double>(halfWidth);
			const uint32 base = static_cast<uint32>(md.vertices.size());
			md.vertices << makeVert(a - ra, 0, 0) << makeVert(a + ra, 1, 0) << makeVert(b - rb, 0, 1) << makeVert(b + rb, 1, 1);
			appendQuad(md.indices, base, base + 1, base + 2, base + 3);
		}
	}

	/// @brief ノード内の区画線と導流帯（縞）を描く。
	void appendNodeMarkings(Array<RoadRenderer::LaneLineBatch>& out, const RoadNetwork& network, int nodeId, const World& world, const NodeMarkings::Set& set)
	{
		// 線と縞を、つながる道路の舗装（節点の中まで延ばした帯）の上へ載せる。切り口どうしを結ぶ曲線の高さは
		// 両端の線形補間なので、地形に沿う舗装の下へ潜って縞が消えることがある。
		struct Footprint { CubicBezier curve; float low, high; bool elevated; };
		Array<Footprint> footprints;
		if (const RoadNode* node = network.getNode(nodeId))
		{
			// 料金所側の鼻は上り・下りの 2 つの節点が 10m ほどで並び、両方の舗装が重なる。近くの分合流の節点の道路も含める。
			Array<int> edgeIds;
			for (const auto& attachment : node->attachments) { edgeIds << attachment.edgeId; }
			for (const auto& other : network.nodes())
			{
				if (other.id < 0 || other.id == nodeId || other.position.xz().distanceFromSq(node->position.xz()) > Square(40.0)
					|| !NodeMarkings::automaticApplies(network, other)) { continue; }
				for (const auto& attachment : other.attachments) { if (!edgeIds.contains(attachment.edgeId)) { edgeIds << attachment.edgeId; } }
			}
			for (const int edgeId : edgeIds)
			{
				const RoadEdge* edge = network.getEdge(edgeId);
				const auto bez = network.getBezier(edgeId);
				if (!edge || !bez) { continue; }
				float low = Math::Inf, high = -Math::Inf;
				for (const auto& part : edge->parts)
				{
					if (!part.asphalt()) { continue; }
					low = Min({ low, part.offsetA_L, part.offsetB_L }); high = Max({ high, part.offsetA_R, part.offsetB_R });
				}
				if (low < high) { footprints << Footprint{ *bez, low, high, edge->usesDesignHeight() }; }
			}
		}
		// 節点の舗装（切り口どうしを結ぶ多角形）。長い節点ではつながる道路の路面より高くなる所があり、線を覆う。
		const auto cap = JunctionGeometry::build(network, nodeId, false, &world);
		const auto capHeight = [&](const Vec3& p) -> Optional<double>
		{
			const Vec2 q{ p.x, p.z };
			for (const auto& triangle : cap.asphalt.indices)
			{
				const Vec3 a{ cap.asphalt.vertices[triangle.i0].pos }, b{ cap.asphalt.vertices[triangle.i1].pos }, c{ cap.asphalt.vertices[triangle.i2].pos };
				const Vec2 v0{ b.x - a.x, b.z - a.z }, v1{ c.x - a.x, c.z - a.z }, v2{ q.x - a.x, q.y - a.z };
				const double denominator = v0.x * v1.y - v1.x * v0.y;
				if (Abs(denominator) < 1e-9) { continue; }
				const double u = (v2.x * v1.y - v1.x * v2.y) / denominator, v = (v0.x * v2.y - v2.x * v0.y) / denominator;
				if (u < -1e-6 || v < -1e-6 || u + v > 1 + 1e-6) { continue; }
				if (!cap.elevated) { return world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z)) + kRoadSurfaceLift + kRoadLineLift; }
				return a.y + (b.y - a.y) * u + (c.y - a.y) * v + kRoadLineLift;
			}
			return none;
		};
		const auto seatHeight = [&](const Vec3& p) -> double
		{
			double best = p.y;
			if (const auto h = capHeight(p)) { best = Max(best, *h); }
			for (const auto& footprint : footprints)
			{
				const double length = footprint.curve.totalLength;
				double nearestS = 0, nearestDistance = Math::Inf;
				for (double s = 0; s <= length; s += 1.0)
				{
					const Vec3 c = footprint.curve.positionAt(static_cast<float>(s));
					const double d = Vec2{ c.x - p.x, c.z - p.z }.lengthSq();
					if (d < nearestDistance) { nearestDistance = d; nearestS = s; }
				}
				if (nearestDistance > Square(Max(Abs(footprint.low), Abs(footprint.high)) + 1.0)) { continue; }
				const auto slice = makeSlice(footprint.curve, world, static_cast<float>(nearestS), kRoadLineLift, footprint.elevated);
				const double lateral = (p - slice.center).dot(slice.right);
				if (lateral < footprint.low - .2 || lateral > footprint.high + .2) { continue; }
				best = Max(best, slice.center.y);
			}
			return best;
		};
		// 高さだけを合わせると、舗装から外れた線の端が草地に残る。
		// 路肩を含む実際の舗装三角形で、線幅を付けた後の塗装を切り抜く。
		const auto approachSurface=[&](const RoadEdge& road,const CubicBezier& curve)
		{
			RoadEdge pavement=road;
			if (pavement.nodeA==nodeId) { pavement.cutoffA=0; }
			if (pavement.nodeB==nodeId) { pavement.cutoffB=0; }
			for (auto& part : pavement.parts)
			{
				if (part.asphalt()) { part.type=RoadPartType::Roadbed; }
			}
			return RoadGeometry::roadbedSurface(pavement,curve,world);
		};
		// 標示のある道路が一本だけなら、切り口から場内舗装の始まる節点まで外側線を通す。
		const auto* junction=network.getNode(nodeId);
		if (junction && !junction->customMarkings && set.lines.isEmpty())
		{
			const RoadEdge* ramp=nullptr;
			for (const auto& arm : junction->attachments)
			{
				const auto* road=network.getEdge(arm.edgeId);
				if (!road || !road->lanes.any([](const Lane& lane) { return lane.lineLeft!=LineType::None || lane.lineRight!=LineType::None; })) { continue; }
				if (ramp || road->lanes.size()!=1) { return; }
				ramp=road;
			}
			if (!ramp || !ramp->isRoadbedBuilt()) { return; }
			const auto curve=network.getBezier(ramp->id);
			if (!curve) { return; }
			const bool start=ramp->nodeA==nodeId;
			MeshData paint;
			const auto& lane=ramp->lanes.front();
			const auto outline=[&](LineType type,float a,float b)
			{
				if (type!=LineType::SolidWhite) { return; }
				appendDashedStrip(paint.vertices,paint.indices,*curve,world,insidePavement(*ramp,a,0),insidePavement(*ramp,b,1),
					lineStyleFor(type).lineWidth*.5f,0,0,
					start ? 0.f : curve->totalLength-ramp->cutoffB,start ? ramp->cutoffA : curve->totalLength,
					static_cast<float>(kRoadLineLift),ramp->usesDesignHeight());
			};
			outline(lane.lineLeft,lane.offsetA_L,lane.offsetB_L);
			outline(lane.lineRight,lane.offsetA_R,lane.offsetB_R);
			paint=RoadGeometry::projectMarking(paint,approachSurface(*ramp,*curve));
			if (!paint.indices.isEmpty()) { out << RoadRenderer::LaneLineBatch{ColorF{1},paint}; }
			return;
		}
		MeshData surface=cap.asphalt;
		if (!cap.elevated)
		{
			for (auto& vertex : surface.vertices)
			{
				vertex.pos.y=static_cast<float>(world.sampleHeight(vertex.pos.x,vertex.pos.z)+kRoadSurfaceLift);
			}
		}
		if (junction && NodeMarkings::automaticApplies(network,*junction))
		{
			for (const auto& arm : junction->attachments)
			{
				const auto* road=network.getEdge(arm.edgeId);
				const auto curve=network.getBezier(arm.edgeId);
				if (road && curve && road->isRoadbedBuilt()) { appendMeshData(surface,approachSurface(*road,*curve)); }
			}
		}
		Array<Optional<CubicBezier>> curves;
		// 導流帯のない分合流（料金所側の鼻）は、2 本のランプが長く重なって切り口が節点から遠い（90m 以上）。
		// 切り口どうしを 1 本の 3 次曲線で結ぶと路面からずれて扇状に広がるので、線をつながる道路の形に沿わせる。
		const bool followRoads = set.zones.isEmpty();
		for (const auto& line : set.lines)
		{
			curves << nodeLineCurve(network, nodeId, world, line);
			if (!curves.back() || line.type == LineType::None) { continue; }
			const LineStyle style = lineStyleFor(line.type);
			MeshData md;
			const Array<Vec3> path = followRoads ? nodeLinePath(network, nodeId, world, line) : Array<Vec3>{};
			if (path.size() >= 2) { appendPolylineStrip(md, path, style.lineWidth * .5f, style.dashLen, style.gapLen); }
			else { appendDashedStrip(md.vertices, md.indices, *curves.back(), world, 0, 0, style.lineWidth * .5f, style.dashLen, style.gapLen, 0, curves.back()->totalLength, 0.0f, true); }
			md=RoadGeometry::projectMarking(md,surface);
			if (!md.vertices.isEmpty()) { out << RoadRenderer::LaneLineBatch{ style.color.removeSRGBCurve(), md }; }
		}
		MeshData zones;
		constexpr float kStripeSpacing = 4.5f, kStripeHalfWidth = .30f;
		// 高速道路の分合流の鼻の路上施設: 導流帯の中のポストコーン（緑の柱・白の反射帯）と、鼻の先の衝撃緩和装置。
		const RoadNode* markingNode = network.getNode(nodeId);
		const bool expresswayNose = markingNode && NodeMarkings::automaticApplies(network, *markingNode);
		MeshData coneBodies, coneBands, cushionYellow, cushionBlack;
		const auto addCylinder = [](MeshData& mesh, const Vec3& base, double radius, double height)
		{
			MeshGeometry::appendMeshData(mesh, MeshData::Cylinder(Float3{ base + Vec3{ 0, height * .5, 0 } }, static_cast<float>(radius), static_cast<float>(height), 10));
		};
		const auto addPostCone = [&](const Vec3& point)
		{
			const Vec3 ground{ point.x, seatHeight(point) - kRoadLineLift, point.z };
			addCylinder(coneBodies, ground, .11, .05);   // 台座
			addCylinder(coneBodies, ground, .04, .80);   // 柱
			addCylinder(coneBands, ground + Vec3{ 0, .50, 0 }, .046, .07);
			addCylinder(coneBands, ground + Vec3{ 0, .66, 0 }, .046, .07);
		};
		for (const auto& zone : set.zones)
		{
			if (zone.leftLine < 0 || zone.rightLine < 0 || zone.leftLine >= static_cast<int>(curves.size()) || zone.rightLine >= static_cast<int>(curves.size())) { continue; }
			const auto& left = curves[zone.leftLine];
			const auto& right = curves[zone.rightLine];
			if (!left || !right) { continue; }
			const auto at = [](const CubicBezier& curve, double u) { return curve.positionAt(static_cast<float>(Clamp(u, 0.0, 1.0) * curve.totalLength)); };
			// 左の縁の点に向かい合う右の縁の点（最も近い点）。長さの違う 2 本を同じ割合で取ると縞が斜めにずれる。
			const auto across = [&](const Vec3& p) -> double
			{
				double best = 0, bestDistance = Math::Inf;
				constexpr int kSamples = 64;
				for (int k = 0; k <= kSamples; ++k)
				{
					const double v = k / static_cast<double>(kSamples);
					const double d = at(*right, v).distanceFromSq(p);
					if (d < bestDistance) { bestDistance = d; best = v; }
				}
				for (double step = .5 / kSamples; step > 1e-5; step *= .5)
				{
					for (const double v : { best - step, best + step })
					{
						const double d = at(*right, v).distanceFromSq(p);
						if (v >= 0 && v <= 1 && d < bestDistance) { bestDistance = d; best = v; }
					}
				}
				return best;
			};
			// V の先は 2 本が近づく側（分流の鼻・合流の先）へ向ける。
			const double towardNose = at(*left, 0).distanceFrom(at(*right, 0)) <= at(*left, 1).distanceFrom(at(*right, 1)) ? -1.0 : 1.0;
			const double length = Max(1.0, static_cast<double>(left->totalLength));
			// 太い縞の端が外周の曲線を突き抜けないよう、導流帯の内側に限定する。
			MeshData stripes,zoneSurface;
			const int steps=Clamp(static_cast<int>(Ceil(Max(left->totalLength,right->totalLength))),4,256);
			for (int i=0;i<=steps;++i)
			{
				const double u=static_cast<double>(i)/steps;
				const auto base=static_cast<uint32>(zoneSurface.vertices.size());
				zoneSurface.vertices << makeVert(at(*left,u),0,0) << makeVert(at(*right,u),0,0);
				if (i>0) { appendQuad(zoneSurface.indices,base-2,base-1,base,base+1); }
			}
			for (double s = kStripeSpacing * .5; s < length; s += kStripeSpacing)
			{
				const double u = s / length;
				const Vec3 pl = at(*left, u);
				const double v = across(pl);
				const Vec3 pr = at(*right, v);
				const double width = pl.distanceFrom(pr);
				// 2 本の縁が開き始めた細い区間には縞を描かない（実際の導流帯も幅 1m 程度から縞が入る）。
				if (width < 1.0) { continue; }
				// 縞の向き: 2 本の縁の接線の平均（流れの向き）。
				const Vec3 tangentL = left->tangentAt(static_cast<float>(u * left->totalLength)), tangentR = right->tangentAt(static_cast<float>(v * right->totalLength));
				const Vec3 ahead{ tangentL.x + tangentR.x, 0, tangentL.z + tangentR.z };
				const Vec3 along = ahead.lengthSq() > 1e-8 ? ahead.normalized() : Vec3{ 1, 0, 0 };
				if (zone.pattern == NodeZonePattern::Chevron)
				{
					const Vec3 apex = (pl + pr) * .5 + along * (towardNose * width * .5);
					appendBar(stripes.vertices, stripes.indices, pl, apex, kStripeHalfWidth);
					appendBar(stripes.vertices, stripes.indices, apex, pr, kStripeHalfWidth);
				}
				else
				{
					// 斜線は流れに対して約 60 度（実景のランプの分岐の縞）。細い区間は縞が線に重なって潰れるので描かない。
					if (width < 1.6) { continue; }
					appendBar(stripes.vertices, stripes.indices, pl, at(*right, v + width * .55 / Max(1.0, static_cast<double>(right->totalLength))), kStripeHalfWidth);
				}
			}
			appendMeshData(zones,RoadGeometry::projectMarking(stripes,zoneSurface));
			if (!expresswayNose) { continue; }
			// 開いた側（鼻）の端: 2 本の縁の中点。ポストコーンは分流（出口）の導流帯だけ、中心線上の幅 1.2m 以上の区間に 6m 間隔。
			// （出口の直前で本線から割り込むのを防ぐ。合流部には立てない。）
			const double openU = towardNose < 0 ? 1.0 : 0.0;
			const Vec3 noseLeft = at(*left, openU), noseRight = at(*right, across(noseLeft));
			const double noseWidth = noseLeft.distanceFrom(noseRight);
			const bool diverge = NodeMarkings::sameEnd(set.lines[zone.leftLine].from, set.lines[zone.rightLine].from);
			for (double s = 3.0; diverge && s < length; s += 6.0)
			{
				const double u = towardNose < 0 ? s / length : 1.0 - s / length;
				const Vec3 pl = at(*left, u), pr = at(*right, across(pl));
				if (pl.distanceFrom(pr) < 1.2) { continue; }
				addPostCone((pl + pr) * .5);
			}
			if (noseWidth >= 1.5)
			{
				// 衝撃緩和装置: 黄色の円筒（黒の帯）を鼻の先に 2 本並べる。
				const Vec3 ahead = (noseLeft + noseRight) * .5 - (at(*left, Abs(openU - .9)) + at(*right, across(at(*left, Abs(openU - .9))))) * .5;
				const Vec3 direction = Vec3{ ahead.x, 0, ahead.z }.lengthSq() > 1e-6 ? Vec3{ ahead.x, 0, ahead.z }.normalized() : Vec3{ 1, 0, 0 };
				Vec3 nose = (noseLeft + noseRight) * .5 + direction * .6;
				nose.y = seatHeight(nose) - kRoadLineLift;
				for (int drum = 0; drum < 2; ++drum)
				{
					const Vec3 base = nose + direction * (drum * .95);
					addCylinder(cushionYellow, base, .45, .35);
					addCylinder(cushionBlack, base + Vec3{ 0, .35, 0 }, .452, .18);
					addCylinder(cushionYellow, base + Vec3{ 0, .53, 0 }, .45, .37);
				}
			}
		}
		const auto stripes=RoadGeometry::projectMarking(zones,surface);
		if (!stripes.vertices.isEmpty()) { out << RoadRenderer::LaneLineBatch{ ColorF{ 1, 1, 1 }.removeSRGBCurve(), stripes }; }
		if (!coneBodies.vertices.isEmpty()) { out << RoadRenderer::LaneLineBatch{ ColorF{ 0.20, 0.62, 0.36 }.removeSRGBCurve(), coneBodies }; }
		if (!coneBands.vertices.isEmpty()) { out << RoadRenderer::LaneLineBatch{ ColorF{ 0.95, 0.95, 0.93 }.removeSRGBCurve(), coneBands }; }
		if (!cushionYellow.vertices.isEmpty()) { out << RoadRenderer::LaneLineBatch{ ColorF{ 0.98, 0.78, 0.08 }.removeSRGBCurve(), cushionYellow }; }
		if (!cushionBlack.vertices.isEmpty()) { out << RoadRenderer::LaneLineBatch{ ColorF{ 0.06, 0.06, 0.06 }.removeSRGBCurve(), cushionBlack }; }
	}


}

Array<RoadRenderer::LaneLineBatch> RoadRenderer::buildLaneStripeBatches(
	const RoadEdge& edge, const CubicBezier& bezier,
	const World& world,
	float marginA, float marginB) const
{
	if (edge.lanes.empty()) return {};
	StripRange range;
	if (!calcStripRange(bezier.totalLength, marginA, marginB, range)) return {};
	const float sStart = range.sStart;
	const float sEnd   = range.sEnd;

	Array<LaneLineBatch> batches;

	for (int i = 0; i < static_cast<int>(edge.lanes.size()); ++i)
	{
		const auto& lane = edge.lanes[i];

		// 区画線は laneLineMeshes で一度だけ構築する。導流帯などの指定で全長の線を重ねない。
		// 路面縞塗り（立入り禁止部分=斜線 / 導流帯=くの字）
		if (lane.type == LaneType::KeepOut || lane.type == LaneType::TrafficIsland)
		{
			MeshData md;
			appendLaneStripes(md.vertices, md.indices,
			                  bezier, world,
			                  lane.offsetA_L, lane.offsetA_R,
			                  lane.offsetB_L, lane.offsetB_R,
			                  sStart, sEnd,
			                  lane.type == LaneType::TrafficIsland,
			                  static_cast<float>(kRoadLineLift), edge.usesDesignHeight());
			md=RoadGeometry::projectMarking(md,RoadGeometry::roadbedSurface(edge,bezier,world));
			if (!md.vertices.isEmpty())
			{
				batches << LaneLineBatch{ ColorF{ 1, 1, 1 }.removeSRGBCurve(), md };
			}
		}
	}

	return batches;
}


namespace
{
	struct RoadMarkingRenderPlan
	{
		Array<RoadMarkingPlacement> laneLines;
		Array<RoadMarkingPlacement> stopLines;
		Array<RoadMarkingPlacement> crosswalks;
		Array<RoadMarkingPlacement> directionArrows;
		Array<RoadMarkingPlacement> keepOuts;
		Array<RoadMarkingPlacement> zebraZones;
	};

	RoadMarkingRenderPlan makeRoadMarkingRenderPlan(const Array<RoadMarkingPlacement>& placements)
	{
		RoadMarkingRenderPlan plan;
		for (const RoadMarkingPlacement& marking : placements)
		{
			if (marking.overrideMode == RoadMarkingOverrideMode::Suppress) continue;
			switch (marking.kind)
			{
			case RoadMarkingKind::LaneLine:
				plan.laneLines << marking;
				break;
			case RoadMarkingKind::StopLine:
				plan.stopLines << marking;
				break;
			case RoadMarkingKind::Crosswalk:
				plan.crosswalks << marking;
				break;
			case RoadMarkingKind::DirectionArrow:
				plan.directionArrows << marking;
				break;
			case RoadMarkingKind::KeepOut:
				plan.keepOuts << marking;
				break;
			case RoadMarkingKind::ZebraZone:
				plan.zebraZones << marking;
				break;
			}
		}
		return plan;
	}
}

/// @brief 投影済みの頂点だけを GPU とクラスタ描画用に共用する。
static void appendPaintBatches(Array<RoadRenderer::LaneLineBatch>& batches, const PaintMeshes& meshes)
{
	for (const auto& paint : meshes)
	{
		if (!paint.mesh.indices.isEmpty()) { batches.emplace_back(paint.color, paint.mesh); }
	}
}

/// @brief 同じ節点から同じ向きへ分かれる（または同じ向きから集まる）2 本の道路の、向かい合う車線境界の線を合わせる。
/// @details 料金所側の鼻では、1 本の路面から分かれる 2 本のランプの端を左右へ寄せ、その寄せを道路の全長で戻す。
///   2 本の中心線は鼻の近くではゆっくり離れるので、その間は相手の車線へ食い込み、向かい合う 2 本の線が X 字に交差する。
///   食い込んでいる間は 2 本の線を中点の 1 本にそろえ、離れたところから導流帯の V 字に開くようにする。
static std::function<Vec3(const Vec3&, const Vec3&)> sharedEndLineAdjust(const RoadNetwork& network, const RoadEdge& edge, float lateral, bool atA)
{
	if (edge.lanes.isEmpty() || edge.roadType != RoadType::Expressway) { return {}; }
	const auto bezier = network.getBezier(edge.id);
	if (!bezier || bezier->totalLength <= 1.0f) { return {}; }
	float laneMin = Math::Inf, laneMax = -Math::Inf;
	for (const auto& lane : edge.lanes) { laneMin = Min(laneMin, atA ? lane.offsetA_L : lane.offsetB_L); laneMax = Max(laneMax, atA ? lane.offsetA_R : lane.offsetB_R); }
	const bool onLeft = Abs(lateral - laneMin) < .05f, onRight = Abs(lateral - laneMax) < .05f;
	if (!onLeft && !onRight) { return {}; }
	struct Sample { Vec2 position; Vec2 boundary; };
	struct Facing { Array<Sample> samples; double side; };
	Array<Facing> facings;
	for (const int nodeId : { edge.nodeA, edge.nodeB })
	{
		const RoadNode* node = network.getNode(nodeId);
		if (!node || !NodeMarkings::automaticApplies(network, *node)) { continue; }
		const bool atStart = edge.nodeA == nodeId;
		const float cut = atStart ? edge.cutoffA : bezier->totalLength - edge.cutoffB;
		Vec3 direction = bezier->tangentAt(cut) * (atStart ? 1.0 : -1.0); direction.y = 0;
		if (direction.lengthSq() < 1e-8) { continue; }
		direction.normalize();
		for (const auto& attachment : node->attachments)
		{
			const RoadEdge* other = network.getEdge(attachment.edgeId);
			if (!other || other->id == edge.id || other->lanes.isEmpty()) { continue; }
			const auto otherBezier = network.getBezier(other->id);
			if (!otherBezier || otherBezier->totalLength <= 1.0f) { continue; }
			const bool otherStart = other->nodeA == nodeId;
			const float otherCut = otherStart ? other->cutoffA : otherBezier->totalLength - other->cutoffB;
			Vec3 otherDirection = otherBezier->tangentAt(otherCut) * (otherStart ? 1.0 : -1.0); otherDirection.y = 0;
			if (otherDirection.lengthSq() < 1e-8 || direction.dot(otherDirection.normalized()) < 0.80) { continue; }
			// 相手が左右どちらにあるか: 節点から少し離れた所の相手の車線の中心を、こちらの横方向へ投影する。
			const float probe = Min(20.0f, Min(bezier->totalLength, otherBezier->totalLength) * .5f);
			const float sHere = atStart ? probe : bezier->totalLength - probe, sThere = otherStart ? probe : otherBezier->totalLength - probe;
			float otherMid = 0;
			{
				const float t = sThere / otherBezier->totalLength;
				float lo = Math::Inf, hi = -Math::Inf;
				for (const auto& lane : other->lanes) { lo = Min(lo, Math::Lerp(lane.offsetA_L, lane.offsetB_L, t)); hi = Max(hi, Math::Lerp(lane.offsetA_R, lane.offsetB_R, t)); }
				otherMid = (lo + hi) * .5f;
			}
			float hereMid = 0;
			{
				const float t = sHere / bezier->totalLength;
				float lo = Math::Inf, hi = -Math::Inf;
				for (const auto& lane : edge.lanes) { lo = Min(lo, Math::Lerp(lane.offsetA_L, lane.offsetB_L, t)); hi = Max(hi, Math::Lerp(lane.offsetA_R, lane.offsetB_R, t)); }
				hereMid = (lo + hi) * .5f;
			}
			const Vec3 there = otherBezier->positionAt(sThere) + tangentToRight(otherBezier->tangentAt(sThere)) * static_cast<double>(otherMid);
			const Vec3 here = bezier->positionAt(sHere) + tangentToRight(bezier->tangentAt(sHere)) * static_cast<double>(hereMid);
			const double side = (there - here).dot(tangentToRight(bezier->tangentAt(sHere)));
			// 向かい合う境界だけ: 相手が右なら自分の右端の線、左なら左端の線。
			if ((side > 0) != onRight) { continue; }
			Facing facing{ {}, side > 0 ? 1.0 : -1.0 };
			for (double s = 0; s <= otherBezier->totalLength; s += 1.0)
			{
				const float t = static_cast<float>(s / otherBezier->totalLength);
				float boundary = side > 0 ? Math::InfF : -Math::InfF;
				for (const auto& lane : other->lanes)
				{
					boundary = side > 0 ? Min(boundary, Math::Lerp(lane.offsetA_L, lane.offsetB_L, t)) : Max(boundary, Math::Lerp(lane.offsetA_R, lane.offsetB_R, t));
				}
				const Vec3 c = otherBezier->positionAt(static_cast<float>(s));
				const Vec3 q = c + tangentToRight(otherBezier->tangentAt(static_cast<float>(s))) * static_cast<double>(boundary);
				facing.samples << Sample{ Vec2{ c.x, c.z }, Vec2{ q.x, q.z } };
			}
			facings << std::move(facing);
		}
	}
	if (facings.isEmpty()) { return {}; }
	return [facings = std::move(facings)](const Vec3& p, const Vec3& right) -> Vec3
	{
		Vec3 result = p;
		for (const auto& facing : facings)
		{
			// 相手の中心線上で最も近い点の境界と比べる。
			const Vec2 flat{ p.x, p.z };
			double best = Math::Inf; Vec2 q{};
			for (const auto& sample : facing.samples)
			{
				const double d = (sample.position - flat).lengthSq();
				if (d < best) { best = d; q = sample.boundary; }
			}
			if (best > Square(12.0)) { continue; }
			const Vec2 r{ right.x, right.z };
			const double depth = (flat - q).dot(r) * facing.side;
			// こちらの線が相手の境界を越えている（相手の車線に入っている）間は中点へ。
			if (depth > 0 && depth < 4.0)
			{
				const Vec2 mid = (flat + q) * .5;
				result = Vec3{ mid.x, p.y, mid.y };
			}
		}
		return result;
	};
}
/// @brief 絞り始めを起点に、まだ十分な幅のある車線へ合流矢印を最大3本描く。
static MeshData mergeArrows(const RoadNetwork& network,const RoadEdge& edge,const CubicBezier& curve,float begin,float end)
{
	MeshData mesh;
	if (edge.lanes.size()<2 || (edge.roadType!=RoadType::Expressway && edge.roadType!=RoadType::Arterial)) { return mesh; }
	for (int i=0;i<static_cast<int>(edge.lanes.size());++i)
	{
		const auto merge=LaneTaper::ahead(network,edge,i);
		if (!merge) { continue; }
		const Lane& lane=edge.lanes[i];
		const bool forward=lane.dir==LaneDir::Forward;
		const float sign=forward ? 1.f : -1.f;
		const float pitch=Clamp(edge.speedLimit*.25f,13.f,25.f);
		const float origin=forward ? curve.totalLength-edge.cutoffB : edge.cutoffA;
		for (int k=0;k<3;++k)
		{
			const float center=origin-sign*((k+.5f)*pitch-merge->distance);
			if (center-3.f<begin || center+3.f>end) { continue; }
			// 軸と矢じりを一体で合流先に傾ける。曲線道路でも一本の矢印の中では向きを変えない。
			const Vec3 right=tangentToRight(curve.tangentAt(center));
			const Vec3 middle=curve.positionAt(center)+right*lane.centerAt(center/curve.totalLength);
			const Vec3 along{-right.z,0,right.x};
			const Vec3 axis=(along+right*(merge->side*.4)).normalized()*sign;
			const Vec3 wing=tangentToRight(axis)*.62;
			const Vec3 base=middle+axis*1.05;
			appendBar(mesh.vertices,mesh.indices,middle-axis*2.55,base,.16f);
			const auto first=static_cast<uint32>(mesh.vertices.size());
			for (const Vec3 p : {base-wing,middle+axis*2.55,base+wing}) { mesh.vertices << makeVert(p,0,0); }
			mesh.indices << TriangleIndex32{first,first+1,first+2};
		}
	}
	return mesh;
}

PaintMeshes RoadRenderDetail::laneLineMeshes(
	const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& bezier, const World& world,
	float marginA, float marginB, const Array<RoadMarkingPlacement>& placements)
{
	StripRange edgeRange;
	if (!calcStripRange(bezier.totalLength, marginA, marginB, edgeRange)) return {};

	PaintMeshes batches;
	const MeshData surface = RoadGeometry::roadbedSurface(edge, bezier, world);
	const MeshData overlap = adjacentPavement(network,edge,world,true);
	const auto priorityAt = [&](int id)
	{
		const auto* node = network.getNode(id);
		return node && !node->customMarkings && edge.roadType == RoadType::Arterial && RoadPriority::through(network,*node).has_value();
	};
	const bool priorityA = priorityAt(edge.nodeA), priorityB = priorityAt(edge.nodeB);
	for (const RoadMarkingPlacement& marking : placements)
	{
		if (marking.kind != RoadMarkingKind::LaneLine || marking.scope != RoadMarkingScope::Edge) continue;
		float sStart = Max(edgeRange.sStart, marking.arcOffset);
		float sEnd = Min(edgeRange.sEnd, marking.arcOffset + marking.length);
		// 幅1m未満の先端は外側線だけを残し、境界の破線と重ねない。
		if (marking.autoGenerated && !marking.opposingTraffic
			&& (marking.boundaryType==LineType::DashedWhite || marking.boundaryType==LineType::DashedWhiteThick))
		{
			for (const auto& lane : edge.lanes)
			{
				const float a=LaneTaper::width(lane,true),b=LaneTaper::width(lane,false);
				if (Min(a,b)>=1.f) { continue; }
				const auto same=[&](float x,float y) { return Abs(marking.lateralCenter-x)<.01f && Abs(marking.lateralEnd-y)<.01f; };
				if (!same(lane.offsetA_L,lane.offsetB_L) && !same(lane.offsetA_R,lane.offsetB_R)) { continue; }
				if (Max(a,b)<=1.f) { sEnd=sStart; break; }
				const float limit=bezier.totalLength*(1.f-a)/(b-a);
				if (a<b) { sStart=Max(sStart,limit); }
				else { sEnd=Min(sEnd,limit); }
			}
		}
		if (sEnd - sStart <= 0.1f) continue;

		const float tStart = Clamp(sStart / Max(1.0f, bezier.totalLength), 0.0f, 1.0f);
		const float tEnd = Clamp(sEnd / Max(1.0f, bezier.totalLength), 0.0f, 1.0f);
		const RoadGeometry::LateralRange startRange = RoadGeometry::roadbedRangeAt(edge, tStart);
		const RoadGeometry::LateralRange endRange = RoadGeometry::roadbedRangeAt(edge, tEnd);
		if (!startRange.valid || !endRange.valid) continue;

		const float lineWidth = Clamp(marking.width, 0.12f, 0.32f);
		const float halfLineWidth = (marking.autoGenerated && marking.boundaryType==LineType::DashedWhiteThick
			? lineStyleFor(marking.boundaryType).lineWidth : lineWidth) * .5f;
		const float startMin = startRange.left + halfLineWidth + 0.45f;
		const float startMax = startRange.right - halfLineWidth - 0.45f;
		const float endMin = endRange.left + halfLineWidth + 0.45f;
		const float endMax = endRange.right - halfLineWidth - 0.45f;
		if (startMin > startMax || endMin > endMax) continue;

		MeshData md;
		// 自動生成の線は両端の横位置と線種を保持する。手描きだけ既存の境界へ合わせる。
		bool onBoundary = marking.boundaryType != LineType::None;
		LineType type = onBoundary ? marking.boundaryType : LineType::SolidWhite;
		const float lateralA = marking.lateralCenter;
		float lateralB = onBoundary ? marking.lateralEnd : lateralA;
		if (!onBoundary)
		{
			float nearest = Math::InfF;
			for (const auto& lane : edge.lanes)
			{
				for (const auto& [start, end, line] : { std::tuple{ lane.offsetA_L, lane.offsetB_L, lane.lineLeft },
					std::tuple{ lane.offsetA_R, lane.offsetB_R, lane.lineRight } })
				{
					const float distance = Abs(lateralA - start);
					if (distance >= nearest || line == LineType::None) { continue; }
					nearest = distance;
					type = line;
					if (distance < .05f) { lateralB = lateralA + end - start; onBoundary = true; }
				}
			}
		}
		// appendDashedStrip の横位置は道路の A 端（s=0）と B 端（s=全長）の値で、その間を線形に移る。
		// 車線境界の線はその境界の両端の値をそのまま使う（節点の区画線の端とずれないように）。
		const float offsetA = onBoundary ? insidePavement(edge, lateralA, 0) : Clamp(marking.lateralCenter, startMin, startMax);
		const float offsetB = onBoundary ? insidePavement(edge, lateralB, 1) : Clamp(marking.lateralCenter, endMin, endMax);
		const auto style = lineStyleFor(type);
		if (marking.autoGenerated && type == LineType::DashedWhite && edge.roadType == RoadType::Arterial)
		{
			const auto paint = [&](float from, float to)
			{
				appendDashedStrip(md.vertices, md.indices, bezier, world, offsetA, offsetB, halfLineWidth,
					0, 0, from, to, static_cast<float>(kRoadLineLift), edge.usesDesignHeight());
			};
			const auto atJunction = [&](int id)
			{
				const auto* node = network.getNode(id);
				return node && node->attachments.size() >= 3 && !node->customMarkings;
			};
			approachStrokes(arterialStyle(marking.opposingTraffic), sStart, sEnd, bezier.totalLength,
				priorityA, priorityB, atJunction(edge.nodeA), atJunction(edge.nodeB), paint);
		}
		else if (marking.autoGenerated && type==LineType::DashedWhiteThick)
		{
			// 2mの路面分割に丸めると3mの破線が2mと4mで交互になる。弧長で端点を決める。
			const auto adjust=sharedEndLineAdjust(network,edge,lateralA,true);
			const float span=sEnd-sStart;
			const int count=Max(1,static_cast<int>(Round(span/(style.dashLen+style.gapLen))));
			const float pitch=span/count;
			for (int i=0;i<count;++i)
			{
				const float start=sStart+i*pitch;
				appendDashedStrip(md.vertices,md.indices,bezier,world,offsetA,offsetB,halfLineWidth,0,0,
					start,start+Min(style.dashLen,pitch*.6f),static_cast<float>(kRoadLineLift),edge.usesDesignHeight(),adjust);
			}
		}
		else
		{
			appendDashedStrip(md.vertices, md.indices, bezier, world, offsetA, offsetB, halfLineWidth,
				style.dashLen, style.gapLen, sStart, sEnd, static_cast<float>(kRoadLineLift), edge.usesDesignHeight(),
				sharedEndLineAdjust(network, edge, lateralA, true));
		}
		md = RoadGeometry::projectMarking(md, surface);
		if (!overlap.indices.isEmpty()) { md = RoadGeometry::excludeSurface(md,overlap); }
		if (!md.vertices.isEmpty())
		{
			const ColorF lineColor = style.color.removeSRGBCurve();
			batches << RoadRenderer::LaneLineMeshData{ lineColor, std::move(md) };
		}
	}
	if (placements.any([](const auto& line) { return line.autoGenerated && line.kind==RoadMarkingKind::LaneLine; }))
	{
		auto arrows=mergeArrows(network,edge,bezier,edgeRange.sStart,edgeRange.sEnd);
		if (!arrows.indices.isEmpty())
		{
			arrows=RoadGeometry::projectMarking(arrows,surface);
			if (!overlap.indices.isEmpty()) { arrows=RoadGeometry::excludeSurface(arrows,overlap); }
			if (!arrows.indices.isEmpty()) { batches << RoadRenderer::LaneLineMeshData{ColorF{1},std::move(arrows)}; }
		}
	}
	return batches;
}
Array<RoadMarkingPlacement> RoadRenderer::collectEdgeRoadMarkings(const RoadNetwork& network, const RoadEdge& edge) const
{
	return RoadMarkingGenerator::collectEdge(network, edge);
}

Array<RoadMarkingPlacement> RoadRenderer::collectNodeRoadMarkings(const RoadNetwork& network, int nodeId, bool isClose) const
{
	return RoadMarkingGenerator::collectNode(network, nodeId, isClose);
}

Array<RoadRenderer::LaneLineBatch> RoadRenderer::buildEdgeRoadMarkingsFromPlacements(
	const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& bezier,
	const World& world, float marginA, float marginB,
	const Array<RoadMarkingPlacement>& placements) const
{
	const RoadMarkingRenderPlan plan = makeRoadMarkingRenderPlan(placements);
	Array<LaneLineBatch> batches;
	if (!plan.laneLines.isEmpty())
	{
		appendPaintBatches(batches, laneLineMeshes(network, edge, bezier, world, marginA, marginB, plan.laneLines));
	}
	if (!plan.keepOuts.isEmpty() || !plan.zebraZones.isEmpty())
	{
		batches.append(buildLaneStripeBatches(edge, bezier, world, marginA, marginB));
	}
	if (!plan.crosswalks.isEmpty())
	{
		appendPaintBatches(batches, crosswalkMeshes(network, plan.crosswalks, world));
	}
	return batches;
}

Array<RoadRenderer::LaneLineBatch> RoadRenderer::buildNodeRoadMarkingsFromPlacements(
	const RoadNetwork& network, int nodeId, const World& world,
	const Array<RoadMarkingPlacement>& placements) const
{
	const RoadMarkingRenderPlan plan = makeRoadMarkingRenderPlan(placements);
	Array<LaneLineBatch> batches;
	if (!plan.laneLines.isEmpty())
	{
		batches.append(buildNodeCapLaneLines(network, nodeId, world));
	}
	if (!plan.stopLines.isEmpty())
	{
		appendPaintBatches(batches, stopLineMeshes(network, plan.stopLines, world));
	}
	if (!plan.crosswalks.isEmpty())
	{
		appendPaintBatches(batches, crosswalkMeshes(network, plan.crosswalks, world));
	}
	if (const auto* node = network.getNode(nodeId); node && node->signalPlacement
		&& node->signalPlacement->pedestrianControl >= PedestrianControl::DiagonalA)
	{
		auto paint = JunctionCrossings::diagonalPaint(network, *node, world, appendBar);
		if (!paint.indices.isEmpty()) { appendPaintBatches(batches, { LaneLineMeshData{ ColorF{ 1 }, std::move(paint) } }); }
	}
	if (!plan.directionArrows.isEmpty())
	{
		appendPaintBatches(batches, arrowMeshes(network, plan.directionArrows, world, m_arrowMarkingRegistry));
	}
	return batches;
}

Array<RoadRenderer::LaneLineBatch> RoadRenderer::buildEdgeRoadMarkingBatches(
	const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& bezier,
	const World& world, float marginA, float marginB) const
{
	const Array<RoadMarkingPlacement> placements = collectEdgeRoadMarkings(network, edge);
	return buildEdgeRoadMarkingsFromPlacements(network, edge, bezier, world, marginA, marginB, placements);
}

Array<RoadRenderer::LaneLineBatch> RoadRenderer::buildNodeRoadMarkingBatches(
	const RoadNetwork& network, int nodeId, const World& world, bool isClose) const
{
	const Array<RoadMarkingPlacement> placements = collectNodeRoadMarkings(network, nodeId, isClose);
	return buildNodeRoadMarkingsFromPlacements(network, nodeId, world, placements);
}

namespace
{
	/// @brief 凸多角形を塗る。導流帯では輪郭の内側で切った部分だけを三角形化する。
	void fillGuidance(MeshData& mesh, const Array<Vec2>& polygon)
	{
		if (polygon.size() < 3) { return; }
		const uint32 base = static_cast<uint32>(mesh.vertices.size());
		for (const auto& p : polygon) { mesh.vertices << makeVert({ p.x, 0, p.y }, 0, 0); }
		for (uint32 i = 2; i < polygon.size(); ++i) { mesh.indices << TriangleIndex32{ base, base+i-1, base+i }; }
	}

	/// @brief 導流帯の縁は内側に取り、斜線・山形をその内周で正確に切る。
	void paintIsland(MeshData& mesh, const JunctionGuidance::Island& zone)
	{
		using namespace JunctionGuidance::Detail;
		constexpr double kStripe = .52, kSpacing = 2.5;
		Array<Vec2> inner = zone.rim;
		double length = 0;
		const Vec2 origin = zone.base;
		for (size_t i = 0; i < zone.rim.size(); ++i)
		{
			const Vec2 a = zone.rim[i], b = zone.rim[(i+1)%zone.rim.size()];
			if (a.distanceFromSq(b) < 1e-10) { continue; }
			const Vec2 normal = -right((b-a).normalized());
			const Vec2 inset = a + normal * kOutline;
			auto strip = inner;
			clip(strip, -normal, inset);
			fillGuidance(mesh, strip);
			clip(inner, normal, inset);
			length = Max(length, (a-origin).dot(zone.axis));
		}
		if (inner.size() < 3) { return; }
		const bool chevron = zone.pattern == NodeZonePattern::Chevron;
		const Vec2 side = right(zone.axis);
		const int count = static_cast<int>(Ceil(length / kSpacing));
		for (const double sign : { -1., 1. })
		{
			if (sign > 0 && !chevron) { break; }
			const Vec2 normal = (zone.axis + side * sign).normalized();
			auto half = inner;
			if (chevron) { clip(half, side * sign, origin); }
			for (int i = -count; i <= 2 * count; ++i)
			{
				const Vec2 center = origin + zone.axis * ((i + .5) * kSpacing);
				Array<Vec2> stripe = half;
				clip(stripe, normal, center - normal * (kStripe*.5));
				clip(stripe, -normal, center + normal * (kStripe*.5));
				fillGuidance(mesh, stripe);
			}
		}
	}

	/// @brief 標示111の四つの弧と斜線。内向きに反る外周を扇形に分け、縞を各面内で切り抜く。
	void paintCenter(JunctionGuidance::Paint& paint, const JunctionGuidance::Center& center)
	{
		using namespace JunctionGuidance::Detail;
		const Vec2 p = center.point;
		const Vec2 a = center.a.normalized(), b = center.b.normalized();
		const Vec2 normal = (a + b * .45).normalized();
		const double pitch = Min(.76, (Abs(normal.dot(center.a)) + Abs(normal.dot(center.b))) * .42);
		constexpr int kSteps = 10;
		constexpr double kBow = .36, kRim = .81;
		const std::array<Vec2, 4> tips{ center.a, -center.b, -center.a, center.b };
		for (size_t i = 0; i < tips.size(); ++i)
		{
			const Vec2 x = tips[i], y = tips[(i + 1) % tips.size()];
			Vec2 last = x;
			for (int step = 1; step <= kSteps; ++step)
			{
				const double t = static_cast<double>(step) / kSteps;
				const Vec2 next = x.lerp(y, t) * (1 - kBow * t * (1 - t));
				fillGuidance(paint.diamond, { p + last, p + next, p + next * kRim, p + last * kRim });
				for (int j = -3; j <= 3; ++j)
				{
					Array<Vec2> slice{ p, p + last * kRim, p + next * kRim };
					clip(slice, normal, p + normal * (pitch * (j - .19)));
					clip(slice, -normal, p + normal * (pitch * (j + .19)));
					fillGuidance(paint.diamond, slice);
				}
				last = next;
			}

		}
	}
}

/// @brief 通常の路面と同じ高さの三角形へ投影する。中央の標示は白の一つの描画バッチにまとめる。
JunctionGuidance::Paint JunctionGuidance::meshes(const RoadNetwork& network, const RoadNode& node, const World& world)
{
	if (!NodeMarkings::streetApplies(network, node)) { return {}; }
	auto layout = JunctionGeometry::build(network, node.id, true, &world);
	if (layout.asphalt.indices.isEmpty()) { return {}; }
	const auto plan = build(network, node, layout);
	if (plan.dashes.isEmpty() && plan.waits.isEmpty() && plan.islands.isEmpty() && plan.outlines.isEmpty() && !plan.center) { return {}; }
	if (!layout.elevated)
	{
		for (auto& vertex : layout.asphalt.vertices)
		{
			vertex.pos.y = static_cast<float>(world.sampleHeight(vertex.pos.x, vertex.pos.z) + kRoadSurfaceLift);
		}
	}
	const auto position = [](Vec2 p) { return Vec3{ p.x, 0, p.y }; };
	Paint paint;
	for (const auto& outline : plan.outlines)
	{
		Array<Vec3> points;
		for (const auto& point : outline) { points << position(point); }
		appendPolylineStrip(paint.outlines, points, static_cast<float>(Detail::kOutline * .5), 0, 0);
	}
	const auto bars = [&](MeshData& mesh, const Array<Line>& lines, float width)
	{
		for (const auto& line : lines)
		{
			appendBar(mesh.vertices, mesh.indices, position(line.begin), position(line.end), width * .5f);
		}
	};
	constexpr float kGuideWidth = .16f, kWaitWidth = .32f;
	bars(paint.dashes, plan.dashes, kGuideWidth);
	bars(paint.waits, plan.waits, kWaitWidth);
	for (const auto& zone : plan.islands) { paintIsland(paint.islands, zone); }
	if (plan.center) { paintCenter(paint, *plan.center); }
	appendExtensions(layout.asphalt, network, node, world);
	for (auto* mesh : { &paint.outlines, &paint.dashes, &paint.waits, &paint.islands, &paint.diamond })
	{
		*mesh = RoadGeometry::projectMarking(*mesh, layout.asphalt);
	}
	return paint;
}

Array<RoadRenderer::LaneLineBatch> RoadRenderer::buildNodeCapLaneLines(
	const RoadNetwork& network, int nodeId, const World& world) const
{
	const RoadNode* node = network.getNode(nodeId);
	if (!node || node->attachments.size() < 2) return {};

	// 分合流部・手で設定したノード — 切り口どうしを結ぶ区画線と導流帯
	if (NodeMarkings::applies(network, *node))
	{
		Array<LaneLineBatch> custom;
		appendNodeMarkings(custom, network, nodeId, world, NodeMarkings::effective(network, nodeId));
		return custom;
	}

	if (const auto main = RoadPriority::through(network,*node))
	{
		return throughLines(network,*node,*main,world);
	}

	if (node->type == NodeType::Intersection && node->attachments.size() > 2)
	{
		auto paint = JunctionGuidance::meshes(network, *node, world);
		appendMeshData(paint.outlines, paint.dashes);
		appendMeshData(paint.outlines, paint.waits);
		appendMeshData(paint.outlines, paint.islands);
		appendMeshData(paint.outlines, paint.diamond);
		if (paint.outlines.indices.isEmpty()) { return {}; }
		return { LaneLineBatch{ ColorF{ 1 }, paint.outlines } };
	}

	Array<LaneLineBatch> batches;

	// === Joint (Blend) — 別メソッドで処理 ===
	if (node->attachments.size() == 2 && node->transition == NodeTransition::Blend)
	{
		return buildJointBlendLaneLines(network, nodeId, *node, world);
	}

	// calcEdgeLine ヘルパー（Diverge パスで使用）
	auto calcEdgeLine = [&](const RoadEdge& edge, float offset) -> EdgeLineInfo
	{
		return calcEdgeLineAt(network, nodeId, world, edge, offset);
	};

	// === Diverge — 各エッジの車線境界からノード中心へベジェ曲線 ===
	const bool anyElev = network.nodeUsesDesignHeight(nodeId);
	const double ctrY = anyElev
		? node->position.y + kRoadLineLift
		: world.sampleHeight(static_cast<float>(node->position.x),
		                      static_cast<float>(node->position.z)) + kRoadLineLift;
	const Vec3 centerPos{ node->position.x, ctrY, node->position.z };

	for (const auto& att : node->attachments)
	{
		const RoadEdge* edge = network.getEdge(att.edgeId);
		if (!edge) continue;

		for (size_t i = 0; i < edge->lanes.size(); ++i)
		{
			const auto& lane = edge->lanes[i];

			// lineRight
			if (lane.lineRight != LineType::None)
			{
				const auto lineStyle = lineStyleFor(lane.lineRight);
				const auto info = calcEdgeLine(*edge, lane.offsetA_R);
				appendBezierLine(batches, info.pos, centerPos,
				                 info.tangent, info.tangent, lineStyle.lineWidth, lineStyle.color, world);
			}

			// lineLeft
			if (lane.lineLeft != LineType::None)
			{
				const auto lineStyle = lineStyleFor(lane.lineLeft);
				const auto info = calcEdgeLine(*edge, lane.offsetA_L);
				appendBezierLine(batches, info.pos, centerPos,
				                 info.tangent, info.tangent, lineStyle.lineWidth, lineStyle.color, world);
			}
		}
	}

	return batches;
}

/// @brief 一時停止の流入車線にだけ縦書きで「止まれ」と白く塗る。奥が「止」、運転者の手前が「れ」。
static void appendStopNotice(MeshData& paint,const RoadEdge& edge,const CubicBezier& curve,
	const RoadMarkingPlacement& line)
{
	const bool atA=edge.nodeA==line.nodeEndId;
	const float sign=atA ? -1.f : 1.f;
	const float available=atA ? curve.totalLength-edge.cutoffB-line.arcOffset : line.arcOffset-edge.cutoffA;
	if (line.width<2.1f || line.width>4.6f || available<14.f) { return; }
	// 閉鎖車線で停止線が分かれた多車線道路でも、「止まれ」と進行方向矢印を重ねない。
	if (edge.lanes.count_if([&](const Lane& lane) { return RoadMarkingGenerator::enters(lane, atA); }) > 1) { return; }
	const double width=Min(1.25,line.width*.42);
	const double pitch=available>=20.f ? 2.25 : 1.85;
	const auto point=[&](int index,Vec2 p)
	{
		const float arc=line.arcOffset-sign*static_cast<float>(1.15+(index+p.y*.81)*pitch);
		return curve.positionAt(arc)+tangentToRight(curve.tangentAt(arc))*(line.lateralCenter+sign*(p.x-.5)*width);
	};
	const auto stroke=[&](int index,std::initializer_list<Vec2> points)
	{
		Vec3 from=point(index,*points.begin());
		for (auto it=points.begin()+1;it!=points.end();++it)
		{
			const Vec3 to=point(index,*it);
			const Vec3 overlap=(to-from).normalized()*.022;
			appendBar(paint.vertices,paint.indices,from-overlap,to+overlap,.067f);
			from=to;
		}
	};
	stroke(0,{{.54,.03},{.54,.94}});
	stroke(0,{{.55,.36},{.93,.36}});
	stroke(0,{{.20,.34},{.20,.94}});
	stroke(0,{{.02,.94},{.99,.94}});
	stroke(1,{{.05,.23},{.92,.20}});
	stroke(1,{{.14,.46},{.85,.43}});
	stroke(1,{{.55,.03},{.55,.57},{.59,.82},{.52,.92},{.33,.95},{.16,.88},{.17,.77},{.30,.70},{.53,.71},{.76,.78},{.96,.90}});
	stroke(2,{{.03,.30},{.36,.25},{.04,.75}});
	stroke(2,{{.30,.03},{.27,.55},{.28,.98}});
	stroke(2,{{.22,.56},{.53,.31},{.69,.22},{.82,.25},{.85,.34},{.78,.78},{.81,.87},{.90,.86},{.99,.78}});
}

/// @brief 流入路ごとの停止線を、路面に沿った 1 本の帯として作る。
PaintMeshes RoadRenderDetail::stopLineMeshes(
	const RoadNetwork& network, const Array<RoadMarkingPlacement>& placements, const World& world)
{
	PaintMeshes batches;
	for (const RoadMarkingPlacement& marking : placements)
	{
		const RoadEdge* edge = network.getEdge(marking.edgeId);
		const auto bezier = network.getBezier(marking.edgeId);
		if (!edge || !bezier || !edge->isRoadbedBuilt()) { continue; }
		MeshData md;
		for (const float sign : { -1.f, 1.f })
		{
			const float arc = marking.arcOffset + sign * marking.length * .5f;
			const Vec3 center = bezier->positionAt(arc);
			const Vec3 right = tangentToRight(bezier->tangentAt(arc));
			md.vertices << makeVert(center + right * (marking.lateralCenter - marking.width * .5f), 0, 0)
				<< makeVert(center + right * (marking.lateralCenter + marking.width * .5f), 1, 0);
		}
		appendQuad(md.indices, 0, 1, 2, 3);
		const auto* node=network.getNode(marking.nodeEndId);
		const auto* side=node ? node->getAttachment(edge->id) : nullptr;
		if (marking.autoGenerated && side && side->control==TrafficControl::Stop)
		{
			appendStopNotice(md,*edge,*bezier,marking);
		}
		md = RoadGeometry::projectMarking(md, RoadGeometry::roadbedSurface(*edge, *bezier, world));
		if (!md.vertices.isEmpty()) { batches << RoadRenderer::LaneLineMeshData{ ColorF{ 1 }, std::move(md) }; }
	}
	return batches;
}

/// @brief 進行方向別矢印を路面へ貼る。同じ道路の矢印は 1 つのメッシュにまとめる。
PaintMeshes RoadRenderDetail::arrowMeshes(
	const RoadNetwork& network, const Array<RoadMarkingPlacement>& placements, const World& world, const ArrowMarkingRegistry& registry)
{
	HashTable<int, MeshData> paintByEdge;
	for (const RoadMarkingPlacement& marking : placements)
	{
		const RoadEdge* edge = network.getEdge(marking.edgeId);
		const auto bezier = network.getBezier(marking.edgeId);
		if (!edge || !bezier || !edge->isRoadbedBuilt()) { continue; }
		const bool isNodeA = edge->nodeA == marking.nodeEndId;
		const float t = marking.arcOffset / Max(1.f, bezier->totalLength);
		int laneIndex = marking.laneIndex;
		if (laneIndex < 0)
		{
			// 手動配置に限り、指定された横位置に最も近い流入車線を使う。
			float nearest = Math::InfF;
			for (int i = 0; i < static_cast<int>(edge->lanes.size()); ++i)
			{
				const Lane& lane = edge->lanes[i];
				if (lane.dir != (isNodeA ? LaneDir::Backward : LaneDir::Forward)) { continue; }
				const float distance = Abs(lane.centerAt(t) - marking.lateralCenter);
				if (distance < nearest) { nearest = distance; laneIndex = i; }
			}
		}
		if (laneIndex < 0 || laneIndex >= static_cast<int>(edge->lanes.size())) { continue; }
		const MeshData* source = registry.getMesh(RoadArrow::InferType(network, edge->id, laneIndex, marking.nodeEndId));
		if (!source || source->vertices.isEmpty()) { continue; }

		// 軸と矢じりは各頂点の弧長で車線中心に合わせる。B→A では前後・左右をともに反転。
		const float sign = isNodeA ? -1.f : 1.f;
		MeshData& paint = paintByEdge[edge->id];
		const uint32 base = static_cast<uint32>(paint.vertices.size());
		for (Vertex3D vertex : source->vertices)
		{
			const float arc = marking.arcOffset + sign * vertex.pos.x;
			const float center = marking.autoGenerated ? edge->lanes[laneIndex].centerAt(arc / bezier->totalLength) : marking.lateralCenter;
			const Vec3 right = tangentToRight(bezier->tangentAt(arc));
			vertex.pos = Float3{ bezier->positionAt(arc) + right * (center + sign * vertex.pos.z) };
			paint.vertices << vertex;
		}
		for (const auto& triangle : source->indices)
		{
			paint.indices << TriangleIndex32{ base + triangle.i0, base + triangle.i1, base + triangle.i2 };
		}
	}
	PaintMeshes batches;
	for (const auto& [edgeId, paint] : paintByEdge)
	{
		const RoadEdge& edge = *network.getEdge(edgeId);
		MeshData projected = RoadGeometry::projectMarking(paint, RoadGeometry::roadbedSurface(edge, *network.getBezier(edgeId), world));
		if (!projected.vertices.isEmpty()) { batches << RoadRenderer::LaneLineMeshData{ ColorF{ 1 }, std::move(projected) }; }
	}
	return batches;
}

PaintMeshes RoadRenderDetail::crosswalkMeshes(
	const RoadNetwork& network, const Array<RoadMarkingPlacement>& placements, const World& world)
{
	PaintMeshes batches;
	for (const RoadMarkingPlacement& marking : placements)
	{
		if (marking.kind != RoadMarkingKind::Crosswalk || marking.edgeId < 0) continue;
		const RoadEdge* edge = network.getEdge(marking.edgeId);
		if (!edge || !edge->isRoadbedBuilt()) continue;
		const auto bezier = network.getBezier(marking.edgeId);
		if (!bezier || bezier->totalLength <= 1.0f) continue;
		const float arc = Clamp(marking.arcOffset, 0.0f, bezier->totalLength);
		const Vec3 pos = bezier->positionAt(arc);
		Vec3 tan = bezier->tangentAt(arc);
		Vec2 tangent{ static_cast<float>(tan.x), static_cast<float>(tan.z) };
		// 手動の斜め横断は白帯を回さず、帯ごとの中心位置をずらす。
		if (tangent.lengthSq() <= 1e-8f) { continue; }
		const Vec2 stripeDirection = tangent.normalized();
		const Vec2 right{ stripeDirection.y, -stripeDirection.x };
		const auto fitted = RoadMarkingGenerator::fitCrosswalk(marking, *edge, bezier->totalLength);
		const float skew = Math::Tan(fitted.angleOffset);
		const RoadGeometry::LateralRange roadbedRange = RoadGeometry::roadbedRangeAt(*edge, arc / Max(1.0f, bezier->totalLength));
		if (!roadbedRange.valid) continue;
		const auto [halfWidth, centerOffset] = RoadMarkingGenerator::crosswalkSpan(fitted, roadbedRange);
		const float zebraDepth = fitted.length;
		// Zebra bars run along traffic, repeating across the road.
		constexpr float stripeWidth = 0.45f;
		constexpr float stripePitch = 0.90f;
		const int stripeCount = Max(1, static_cast<int>(Floor((halfWidth * 2.0f + stripePitch - stripeWidth) / stripePitch)));
		MeshData md;
		for (int stripe = 0; stripe < stripeCount; ++stripe)
		{
			const double offset = (stripe - (stripeCount - 1) * 0.5) * stripePitch;
			const Vec2 delta = right * (centerOffset + offset) + stripeDirection * (offset * skew);
			const Vec3 center{ pos.x + delta.x, pos.y, pos.z + delta.y };
			const Vec3 p0{ center.x - stripeDirection.x * zebraDepth * 0.5, center.y, center.z - stripeDirection.y * zebraDepth * 0.5 };
			const Vec3 p1{ center.x + stripeDirection.x * zebraDepth * 0.5, center.y, center.z + stripeDirection.y * zebraDepth * 0.5 };
			appendBar(md.vertices, md.indices, p0, p1, stripeWidth * 0.5f);
		}
		md = RoadGeometry::projectMarking(md, RoadGeometry::roadbedSurface(*edge, *bezier, world));
		if (!md.indices.isEmpty()) { batches << RoadRenderer::LaneLineMeshData{ ColorF{ 1 }, std::move(md) }; }
	}
	return batches;
}
// ─────────────────────────────────────────────────────────────────────────────
// ─────────────────────────────────────────────────────────────────────────────
// Joint (Blend) ノードの車線区画線
// ─────────────────────────────────────────────────────────────────────────────

Array<RoadRenderer::LaneLineBatch> RoadRenderer::buildJointBlendLaneLines(
	const RoadNetwork& network, int nodeId, const RoadNode& node, const World& world) const
{
	const RoadEdge* edgeA = network.getEdge(node.attachments[0].edgeId);
	const RoadEdge* edgeB = network.getEdge(node.attachments[1].edgeId);
	if (!edgeA || !edgeB) return {};

	const auto layout = JunctionGeometry::build(network,nodeId,true,&world);
	MeshData surface = layout.asphalt;
	for (auto& vertex : surface.vertices)
	{
		if (!layout.elevated) { vertex.pos.y = world.sampleHeight(vertex.pos.x,vertex.pos.z) + static_cast<float>(kRoadSurfaceLift); }
	}
	Array<LaneLineBatch> batches;

	// 同じ境界を隣り合う車線ごとに二度描かない。増減部では外周だけを結び、
	// 消える車線の内側の破線を外側線へ向けて斜めに接続しない。
	struct End { EdgeLineInfo line; LineType type; };
	const auto endAt=[&](const RoadEdge& edge,const Lane& lane,bool driverLeft)
	{
		const auto curve=network.getBezier(edge.id);
		const bool atA=edge.nodeA==nodeId;
		const bool left=driverLeft==(lane.dir==LaneDir::Forward);
		const float cut=atA ? edge.cutoffA : edge.cutoffB;
		const float fraction=curve ? Clamp((cut-.1f)/Max(.01f,curve->totalLength),0.f,.45f) : 0.f;
		const float t=atA ? fraction : 1.f-fraction;
		const float offset=left ? Math::Lerp(lane.offsetA_L,lane.offsetB_L,t) : Math::Lerp(lane.offsetA_R,lane.offsetB_R,t);
		return End{calcEdgeLineAt(network,nodeId,world,edge,offset),left ? lane.lineLeft : lane.lineRight};
	};
	Array<std::pair<Vec3,Vec3>> painted;
	const auto join=[&](const End& a,const End& b)
	{
		if (a.type==LineType::None || b.type==LineType::None) { return; }
		const auto& p=a.line.pos;
		const auto& q=b.line.pos;
		for (const auto& [x,y] : painted)
		{
			if ((p.distanceFromSq(x)<.001 && q.distanceFromSq(y)<.001) || (p.distanceFromSq(y)<.001 && q.distanceFromSq(x)<.001)) { return; }
		}
		painted << std::pair{p,q};
		const auto style=lineStyleFor(NodeMarkings::stronger(a.type,b.type));
		appendBezierLine(batches,p,q,a.line.tangent,b.line.tangent,style.lineWidth,style.color,world,&surface,true,style.dashLen,style.gapLen);
	};
	const auto flow=[&](const RoadEdge& from,const RoadEdge& to)
	{
		const auto in=LaneTaper::ordered(from,nodeId,true),out=LaneTaper::ordered(to,nodeId,false);
		if (in.isEmpty() || out.isEmpty()) { return; }
		join(endAt(from,from.lanes[in.front()],true),endAt(to,to.lanes[out.front()],true));
		join(endAt(from,from.lanes[in.back()],false),endAt(to,to.lanes[out.back()],false));
		const size_t n=Min(in.size(),out.size());
		const bool extraLeft=in.size()!=out.size() && LaneTaper::extraLeft(node,from,in,to,out);
		const auto divider=[&](const RoadEdge& edge,const Array<int>& ids,size_t i)
		{
			const auto& left=edge.lanes[ids[i-1]];
			const auto& right=edge.lanes[ids[i]];
			const bool atA=edge.nodeA==nodeId;
			auto result=endAt(edge,left,false);
			result.type=NodeMarkings::stronger(result.type,endAt(edge,right,true).type);
			if (Min(LaneTaper::width(left,atA),LaneTaper::width(right,atA))<1.f) { result.type=LineType::None; }
			return result;
		};
		for (size_t i=1;i<n;++i)
		{
			join(divider(from,in,i+(extraLeft ? in.size()-n : 0)),divider(to,out,i+(extraLeft ? out.size()-n : 0)));
		}
	};
	flow(*edgeA,*edgeB);
	flow(*edgeB,*edgeA);

	return batches;
}
