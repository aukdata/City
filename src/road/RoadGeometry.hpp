#pragma once
#include "RoadTypes.hpp"

class World;
class RoadNetwork;
struct CubicBezier;

namespace RoadGeometry
{
	/// @brief 交差点を除いた区間に均等配分する電柱の位置。両端に半径間を残す。
	struct PoleSpacing
	{
		int count;
		float start,interval;
		[[nodiscard]] float arc(int index) const { return start+(index+.5f)*interval; }
	};

	inline PoleSpacing poleSpacing(float start,float end,float pitch)
	{
		const float length=end-start;
		if (length<Max(9.f,pitch*.40f)) { return {}; }
		const int count=Max(1,static_cast<int>(Ceil((length-7.f)/Max(pitch,4.f))));
		return {count,start,length/count};
	}

	/// @brief 拡幅で車線中心が横へ移る分も車体と接続曲線の向きに反映する。
	[[nodiscard]] inline Vec3 laneTangent(const Vec3& tangent,const Lane& lane,float length)
	{
		const float shift=lane.centerAt(1)-lane.centerAt(0);
		if (Abs(shift)<.001f || length<.1f || tangent.isZero()) { return tangent; }
		return (tangent.normalized()+tangentToRight(tangent)*(shift/length)).normalized();
	}

	/// @brief 信号柱の道路上の配置。高さを地形へ合わせる処理は描画側が受け持つ。
	struct SignalAnchor
	{
		Vec3 roadPosition;
		Vec3 position;
		float yaw = 0.0f;
	};

	/// @brief ノードに進入する車から見た路肩位置と向き。接続していない端点は none。
	/// @param network 指定時は隣の流入路も含む車道を避け、柱を立てられない場合は none。
	[[nodiscard]] Optional<SignalAnchor> signalAnchor(const RoadEdge& edge, const CubicBezier& bezier, int nodeId, const RoadNetwork* network = nullptr);

	/// @brief 曲線沿いに指定位置から最寄りの車道外の標識位置を探す。交差点端から inset だけ離す。
	[[nodiscard]] Optional<float> roadsideSignArc(const RoadNetwork& network, const RoadEdge& edge, const CubicBezier& curve,
		float desired, float lateral, float inset, float maxShift);

	struct LateralRange
	{
		float left = 0.0f;
		float right = 0.0f;
		bool valid = false;

		[[nodiscard]] float width() const { return valid ? (right - left) : 0.0f; }
	};

	/// @brief 車線や線路を持たず、歩道だけで地上を通る緑道か。
	[[nodiscard]] inline bool isGreenway(const RoadEdge& edge)
	{
		return !edge.hasRoadLanes() && !edge.hasRailLanes() && !edge.useElevation && !edge.tunnel && edge.isRoadbedBuilt()
			&& edge.parts.any([](const RoadPart& part) { return part.build == BuildState::Built && part.type == RoadPartType::Sidewalk; });
	}

	[[nodiscard]] bool isStructuralStrip(const RoadPart& part);
	[[nodiscard]] bool isRenderableStrip(const RoadPart& part);
	[[nodiscard]] bool isRoadOwnedObject(const RoadPart& part);
	[[nodiscard]] float partOffsetAt(const RoadPart& part, float t, bool leftSide);
	[[nodiscard]] LateralRange structuralRangeAt(const RoadEdge& edge, float t);
	[[nodiscard]] LateralRange roadbedRangeAt(const RoadEdge& edge, float t);
	[[nodiscard]] float structuralWidth(const RoadEdge& edge);
	[[nodiscard]] double surfaceY(const RoadEdge& edge, const Vec3& roadPosition, double terrainHeight);
	[[nodiscard]] double markingY(const RoadEdge& edge, const Vec3& roadPosition, double terrainHeight);
	[[nodiscard]] double furnitureBaseY(const RoadEdge& edge, const Vec3& roadPosition, double terrainHeight);
	/// @brief 路盤・塗装・隣接部品が同じ断面を参照するための等分割。
	struct PavementGrid
	{
		float start, end;
		int count;
		[[nodiscard]] float arc(int i) const { return start + (i / static_cast<float>(count)) * (end - start); }
	};
	[[nodiscard]] inline PavementGrid pavementGrid(float start, float end, float lod = 1.f)
	{
		return {start, end, Clamp(static_cast<int>((end - start) / 2.f * lod) + 1, 3, static_cast<int>(100 * lod))};
	}
	/// @brief 交差点の巻込みに重ねる既存の 10 cm を路面投影と歩道で共有する。
	[[nodiscard]] inline PavementGrid pavementGrid(const RoadEdge& edge, float length, float lod = 1.f)
	{
		constexpr float kSeam = .1f;
		return pavementGrid(Max(0.f, edge.cutoffA - kSeam), Min(length, length - edge.cutoffB + kSeam), lod);
	}
	/// @brief Roadbed triangles used to drape markings on the actual rendered surface.
	[[nodiscard]] MeshData roadbedSurface(const RoadEdge& edge, const CubicBezier& bezier, const World& world);
	/// @brief Clip paint to pavement triangles and interpolate their height, including cross-slope.
	[[nodiscard]] MeshData projectMarking(const MeshData& paint, const MeshData& surface);
	/// @brief Remove roadside faces inside a repaired, overlapping junction pavement.
	[[nodiscard]] MeshData excludeSurface(const MeshData& strips, const MeshData& pavement);
}
