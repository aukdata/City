#pragma once
#include "VehicleInstanceBatch.hpp"
#include "../pedestrian/PedestrianManager.hpp"

/// @brief 人体の共有メッシュと距離別LOD。近景の歩行姿勢も少数のバッチへまとめる。
class PedestrianRenderer
{
public:
	struct Stats
	{
		int submitted = 0, detailed = 0;
		uint32 drawCalls = 0;
		size_t triangles = 0;
	};
	/// @brief Prepare instance geometry and shaders while the loading screen is active.
	void preload();
	void render(const Array<Pedestrian>& people, double now, const BasicCamera3D& camera,
		const std::function<bool(Vec3)>& visible = {},const Array<PedestrianManager::BusSign>& signs = {});
	[[nodiscard]] const Stats& stats() const { return m_stats; }

private:
	static constexpr size_t kPoses = 8, kParts = 3;
	struct Part
	{
		ModelMeshSource source;
		VehicleInstanceBatch batch;
	};
	std::array<std::array<Part, kParts>, kPoses + 1> m_near; ///< 最後の1組は腰掛け用。
	Part m_far, m_bag, m_coat;
	std::array<Part,3> m_sign;
	bool m_ready = false;
	Stats m_stats;
	void prepare();
};
