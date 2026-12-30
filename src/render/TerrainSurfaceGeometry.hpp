#pragma once
#include "../world/Chunk.hpp"

/// @brief 地形と敷地に共通のクリッピング・三角形化。GPU や描画キャッシュに依存しない。
namespace TerrainSurfaceGeometry
{
	inline constexpr float kTerrainCellSize = static_cast<float>(CHUNK_SIZE) / HEIGHT_CELLS;
	inline constexpr float kTerrainClipEpsilon = 1e-4f;
	inline constexpr double kWallRelief = .4; ///< 擁壁を置かない浅い切土の上限 [m]。
	struct TerrainClipVertex
	{
		Vec3 pos;
		Float2 tex;
	};

	/// @brief 路床の両端の断面までの距離から勾配を求める。距離の原点は切削輪郭の先頭頂点。
	/// @details 横断方向が左右で変わる曲線でも、同じ断面上なら幅員のどこでも同じ高さになる。
	struct RoadbedGrade
	{
		Float3 from{0,0,0}, to{0,0,0};
		float rise = 0;
		bool blendFrom = false, blendTo = false; ///< 分合流口で舗装外に残る浅い切土端をすり付ける。

		[[nodiscard]] static RoadbedGrade between(Vec2 origin, Vec2 a, Vec2 lateralA, Vec2 b, Vec2 lateralB, float rise);
		/// @brief 低い側の路床からの高差。切削面をまたぐ地形の頂点にも外挿しない。
		[[nodiscard]] double offset(Vec2 relative) const;
	};

	/// @brief 橋へ入る取付道路の路床。節点から陸側のみに盛土をすり付ける。
	struct ApproachSeat
	{
		Vec2 center, land;
		double left, right, length, height, slope;
	};

	/// @brief 地上の取付部だけに盛土する。道路・坑口を切る前に呼ぶ。
	void fitApproachSeat(const ApproachSeat& seat, Array<Array<TerrainClipVertex>>& pieces);

	/// @brief 境界で位置とテクスチャ座標を同じ比率で補間する。
	TerrainClipVertex lerpClipVertex(const TerrainClipVertex& a, const TerrainClipVertex& b, double t);
	Float2 terrainUvAt(const Vec3& pos, int materialKey = 0);
	TerrainClipVertex withMaterialUv(const TerrainClipVertex& src, int materialKey);
	float signedAreaXZ(const Array<Vec2>& polygon);
	RectF boundsOfPolygon(const Array<Vec2>& polygon);
	bool rectIntersects(const RectF& a, const RectF& b);
	Array<TerrainClipVertex> clipPolygonByHeight(const Array<TerrainClipVertex>& polygon, float planeY, bool keepBelow);
	Array<TerrainClipVertex> clipPolygonByHalfPlaneXZ(const Array<TerrainClipVertex>& polygon,
		const Vec2& edgeA, const Vec2& edgeB, bool keepInside);
	Array<Array<TerrainClipVertex>> subtractConvexPolygonXZ(const Array<TerrainClipVertex>& subject,
		const Array<Vec2>& clipPolygon, Optional<float> roadbedY = none,
		Array<Array<TerrainClipVertex>>* interior = nullptr, const RoadbedGrade* grade = nullptr);
	void appendPolygonAsTriangles(const Array<TerrainClipVertex>& polygon,
		Array<Vertex3D>& vertices, Array<TriangleIndex32>& indices);
}
