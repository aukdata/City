#pragma once
#include "../traffic/Vehicle.hpp"
#include "VehicleInstanceBatch.hpp"

/// @brief 車両の描画クラス
class VehicleRenderer
{
public:
	/// @brief 全車両を描画する
	/// @brief Load model tiers and immutable far-instance meshes before traffic starts.
	void preload();
	/// @brief 近くの走行車・入出庫車の光軸を夜間の道路描画用に渡す。
	void prepareHeadlights(const Array<Vehicle>& vehicles,Float4 night);
	void render(const Array<Vehicle>& vehicles, Vec3 cameraPos, const BasicCamera3D* camera = nullptr);
	[[nodiscard]] size_t drawCalls() const { return m_drawCalls; }
	[[nodiscard]] size_t submitted() const { return m_submitted; }
	/// @brief Moving vehicles share the visible model pose in the dynamic sun-depth pass.
	void renderShadowCasters(const Array<Vehicle>& vehicles, Vec3 focus, double radius);

	/// @brief 選択アウトライン用: 単一車両を単色で描画する
	void drawVehicleSilhouette(const Vehicle& v, Vec3 cameraPos, const ColorF& color);

private:
	/// @brief 単一車両を描画する（isClose で Model / Box を切り替え）
	void drawVehicle(const Vehicle& v, int level);

	/// @brief 車種に対応するOBJを遅延ロードして返す
	Model& ensureVehicleModel(const Vehicle& v, int level = 0);
	static String modelStem(const Vehicle& vehicle);

	/// @brief 車両のワールド変換行列（Model 用: car.obj の X=前方, Y=上, Z=横）を計算する
	static Mat4x4 carModelWorldMatrix(const Vehicle& v);

	/// @brief 近距離の乗用車・軽・バス・緊急車両をOBJで描くか
	static bool usesCarModel(const Vehicle& v, bool isClose);

	/// @brief 車種別3Dモデルの共有キャッシュ
	HashTable<String, ModelLod> m_vehicleModels;
	struct FarAsset { Array<ModelMeshSource> parts; Array<VehicleInstanceBatch> batches; };
	std::array<FarAsset, 9> m_farAssets;
	size_t m_drawCalls = 0, m_submitted = 0;
	struct PaintConstants { Float4 color; };
	ConstantBuffer<PaintConstants> m_paint;
	VehicleInstanceBatch m_lenses;
	DynamicTexture m_headlights;
	bool m_lightsOn=false;
};
