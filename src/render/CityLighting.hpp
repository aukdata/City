#pragma once
#include <Siv3D.hpp>
#include <functional>

/// @brief Cached directional shadows and aerial perspective for the city renderer.
class CityLighting
{
public:
	/// @brief Select shadow allocation once per instance; replace the instance to switch quality safely.
	bool initialize(FilePathView shaderPath = U"shaders/hlsl/city_forward.hlsl", bool shadowsEnabled = true);
	void update(const BasicCamera3D& camera, Vec3 focus, Vec3 sunDirection,
		double daylight, uint64 geometryRevision, const std::function<void(Vec3, double)>& drawCasters,
		const std::function<void(Vec3, double)>& drawDynamicCasters = {});
	/// @brief 夜間、表示中心付近の照明を街路・駅の実際の灯具から収集する。
	void updateLamps(Vec3 focus, double hour, double daylight, uint64 revision,
		const std::function<void(Array<Float4>&)>& collect);
	/// @brief 車両の光軸を固定照明と同じ地図に合わせる。
	[[nodiscard]] Float4 nightLighting() const { return m_parameters->night; }
	/// @brief 近景の屋根・ひさし・樹冠を真上から記録し、空から届く光を見積もる。
	void updateCover(Vec3 focus,double distance,uint64 revision,const std::function<void(Vec3,double)>& draw);
	[[nodiscard]] const Texture& coverMap() const { return m_coverMap; }
	void bind() const;
	/// @brief 霧と同じ地平線を使う空と水平線。シェーダーを使えない場合は標準の空へ戻す。
	[[nodiscard]] bool drawSky(Vec3 eye) const;
	/// @brief 紅葉の進み（0: 緑〜1: 盛り）。広葉樹の樹冠と遠景の森の色に使う。
	void setAutumn(double amount) { m_parameters->terrainVariation.y = static_cast<float>(Clamp(amount, 0.0, 1.0)); }
	/// @brief 曇天の度合い（0: 晴れ〜1: 厚い雲）。影を弱め、霞を濃く灰色にする。
	void setOvercast(double amount) { m_overcast = Clamp(amount, 0.0, 1.0); }
	[[nodiscard]] const PixelShader& shader() const { return m_forwardShader; }
	[[nodiscard]] const PixelShader& buildingShader() const { return m_buildingShader; }
	[[nodiscard]] const PixelShader& terrainShader() const { return m_terrainShader; }
	[[nodiscard]] const PixelShader& fieldShader() const { return m_fieldShader; }
	[[nodiscard]] const PixelShader& paddyShader() const { return m_paddyShader; }
	[[nodiscard]] const PixelShader& foliageShader() const { return m_foliageShader; }
	[[nodiscard]] double shadowMilliseconds() const { return m_shadowMilliseconds; }
	/// @brief 診断用: キャッシュ済みの実シャドウ深度を読み戻す。通常描画では呼ばない。
	void readStaticShadowDepth(Grid<float>& depth) const { m_shadowMap.read(depth); }
	[[nodiscard]] bool ready() const { return static_cast<bool>(m_forwardShader); }

private:
	struct Parameters
	{
		Mat4x4 worldToShadow = Mat4x4::Identity();
		Float4 shadowParameters{ 0, 0, 0, 0 };
		Float4 fogColorDensity{ 0, 0, 0, 0 };
		Float4 dynamicShadow{ 0, 0, 0, 0 };
		Float4 altitudeBands{ 850, 1700, 1900, 2200 };
		Float4 terrainVariation{ 35, 0, 0, 0 };
		Float4 cover{0,0,0,0}; ///< 遮蔽物の高さ地図の中心 x,z,y と一辺 [m]。0なら低負荷・遠景。
		Float4 night{0,0,0,0}; ///< 照明地図の原点 x,z、点灯率、夜間の営業・在宅率
		Float4 atmosphere{0,0,0,0}; ///< 太陽の時角・日中の明るさ・雲量・雲の移動量
	};
	DynamicTexture m_lampGrid;
	uint64 m_lampRevision=0;
	PixelShader m_skyShader;
	PixelShader m_buildingShader;
	PixelShader m_depthShader, m_forwardShader, m_terrainShader,m_fieldShader,m_paddyShader,m_foliageShader;
	RenderTexture m_shadowMap, m_dynamicShadowMap, m_coverMap;
	uint64 m_coverRevision=0;
	Stopwatch m_sinceCover;
	ConstantBuffer<Parameters> m_parameters;
	Vec3 m_previousFocus{ Math::Inf, 0, 0 };
	double m_overcast = 0.0;
	Vec3 m_previousSun{ 0, 0, 0 };
	double m_previousExtent = 0.0;
	uint64 m_previousRevision = 0;
	Stopwatch m_sinceRefill;
	double m_geometryRefreshes = 0.0; ///< 形の変化だけを理由に、いま続けて作り直せる回数
	double m_shadowMilliseconds = 0.0;
	bool m_attempted = false;
	bool m_shadowsEnabled = true;
};
