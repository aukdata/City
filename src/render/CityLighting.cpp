#include "CityLighting.hpp"
#include "ShaderAsset.hpp"
#include "../debug/DebugLog.hpp"
#include "../gen/GenerationSettings.hpp"

bool CityLighting::initialize(FilePathView shaderPath, bool shadowsEnabled)
{
	if (m_attempted)
	{
		return ready();
	}
	const auto& settings = GenerationSettings::get();
	m_parameters->altitudeBands = Float4{static_cast<float>(settings.vegetation_maximumForestAltitude),
		static_cast<float>(settings.vegetation_treeLine),static_cast<float>(settings.vegetation_snowStart),static_cast<float>(settings.vegetation_snowFull)};
	m_parameters->terrainVariation = Float4{settings.vegetation_snowVariation,0,0,0};
	m_attempted = true;
	m_shadowsEnabled = shadowsEnabled;
	m_depthShader = ShaderAsset::pixel(shaderPath, U"Depth_PS");
	m_forwardShader = ShaderAsset::pixel(shaderPath, U"Shading_PS");
	m_skyShader=ShaderAsset::pixel(shaderPath,U"Sky_PS");
	m_buildingShader = ShaderAsset::pixel(shaderPath, U"Building_PS");
	m_terrainShader = ShaderAsset::pixel(shaderPath, U"Terrain_PS");
	m_fieldShader=ShaderAsset::pixel(shaderPath,U"Field_PS");
	m_paddyShader=ShaderAsset::pixel(shaderPath,U"Paddy_PS");
	m_foliageShader=ShaderAsset::pixel(shaderPath,U"Foliage_PS");
	if (!m_buildingShader || !m_depthShader || !m_forwardShader || !m_terrainShader || !m_fieldShader || !m_paddyShader || !m_foliageShader)
	{
		DebugLog::print(Format(U"[CityLighting] Failed to compile ", shaderPath));
		m_forwardShader = PixelShader{};
		return false;
	}
	// 影の範囲は段階的に選ぶので、必要な広さより最大で約1.27倍広くなる。その分だけ細かくして、影の輪郭の粗さを保つ。
	constexpr int kShadowResolution = 2560;
	// Valid tiny bindings keep all material shaders usable without allocating full depth maps.
	const int shadowResolution = m_shadowsEnabled ? kShadowResolution : 1;
	m_shadowMap = RenderTexture{ Size{ shadowResolution, shadowResolution }, TextureFormat::R32_Float, HasDepth::Yes };
	m_dynamicShadowMap = RenderTexture{ m_shadowMap.size(), TextureFormat::R32_Float, HasDepth::Yes };
	if (!m_shadowMap || !m_dynamicShadowMap)
	{
		m_forwardShader = PixelShader{};
		return false;
	}
	return true;
}

void CityLighting::update(const BasicCamera3D& camera, Vec3 focus, Vec3 sunDirection,
	double daylight, uint64 geometryRevision, const std::function<void(Vec3, double)>& drawCasters,
	const std::function<void(Vec3, double)>& drawDynamicCasters)
{
	m_shadowMilliseconds = 0.0;
	if (!ready())
	{
		return;
	}
	constexpr double kMinExtent = 180.0;
	constexpr double kMaxExtent = 4200.0;
	// 影の地図は毎フレーム作り直すと重い。範囲・中心・太陽の向きを段階的に選び、少しの移動では作り直さない。
	// どれも今の視点だけから決まるので、同じ視点へ戻れば同じ影になる。
	constexpr double kExtentStep = 1.15;
	constexpr double kCenterStep = 0.1; ///< 範囲に対する、中心を置く格子の間隔。余白もこの分だけ取る。
	constexpr double kSunStep = 0.006;
	const double eyeDistance = camera.getEyePosition().distanceFrom(focus);
	const double wantedExtent = eyeDistance * 1.8 * (1.0 + kCenterStep);
	const double extent = Clamp(std::pow(kExtentStep, Ceil(std::log(Max(1.0, wantedExtent)) / std::log(kExtentStep))), kMinExtent, kMaxExtent);
	const double texelWorld = extent / m_shadowMap.width();
	const double centerStep = Max(1.0, Round(extent * kCenterStep / texelWorld)) * texelWorld;
	focus = Vec3{ Round(focus.x / centerStep), Round(focus.y / centerStep), Round(focus.z / centerStep) } * centerStep;
	sunDirection = Vec3{ Round(sunDirection.x / kSunStep), Round(sunDirection.y / kSunStep), Round(sunDirection.z / kSunStep) }.normalized();
	// 読み込み中は建物や道路が毎フレーム増え続ける。形の変化による作り直しは、続けて数回までは即座に、その後は間を空けて行う。
	constexpr double kGeometryRefreshSeconds = 0.3;
	constexpr double kGeometryRefreshBurst = 8.0;
	m_geometryRefreshes = m_sinceRefill.isStarted() ? Min(kGeometryRefreshBurst, m_geometryRefreshes + m_sinceRefill.sF() / kGeometryRefreshSeconds) : kGeometryRefreshBurst;
	m_sinceRefill.restart();
	const bool viewChanged = focus != m_previousFocus || sunDirection != m_previousSun || extent != m_previousExtent;
	const bool changed = viewChanged || (geometryRevision != m_previousRevision && m_geometryRefreshes >= 1.0);
	const float day = static_cast<float>(Clamp(daylight, 0.0, 1.0));
	m_parameters->shadowParameters.w = day * static_cast<float>(1.0 - .75 * m_overcast);
	// 太陽が沈んだ後も上空は明るい。遠い山や沖の色を昼・残照・夜の空に連続させる。
	const double altitude = Math::Sin(m_parameters->atmosphere.x);
	const double twilight = Clamp((altitude + .24) / .32, 0., 1.);
	const double light = twilight * twilight * (3. - 2. * twilight);
	const double blue = Clamp(altitude / .40, 0., 1.);
	const ColorF horizon = ColorF{ .86, .59, .43 }.lerp(ColorF{ .68, .79, .89 }, blue);
	const ColorF fog = ColorF{ .025, .035, .065 }.lerp(horizon.lerp(ColorF{ .73, .75, .78 }, m_overcast), light).removeSRGBCurve();
	const float fogDensity = static_cast<float>((.000060 + .000056 * light) * (1. + 1.5 * m_overcast));
	m_parameters->fogColorDensity = Float4{ static_cast<float>(fog.r), static_cast<float>(fog.g), static_cast<float>(fog.b), fogDensity };
	if (!m_shadowsEnabled || eyeDistance > 4400)
	{
		// Preserve the daylight-dependent fog and direct lighting; skip only cast shadows.
		// shadowVisibility already returns fully lit before reading either depth texture.
		m_parameters->shadowParameters.w = 0.0f;
		m_parameters->dynamicShadow.x = 0.0f;
		return;
	}
	if (changed)
	{
		const Stopwatch timer{ StartImmediately::Yes };
		const Vec3 sunPosition = focus + sunDirection * (extent * 2.0);
		const BasicCamera3D lightCamera{ m_shadowMap.size(), 30_deg, sunPosition, focus };
		// Reverse Z: depth clear is zero, and the test is GreaterEqual in Siv3D.
		const Mat4x4 projection{ DirectX::XMMatrixOrthographicLH(static_cast<float>(extent),
			static_cast<float>(extent), static_cast<float>(extent * 4.0), 1.0f) };
		m_parameters->worldToShadow = lightCamera.getView() * projection;
		const float texel = 1.0f / m_shadowMap.width();
		const float bias = static_cast<float>((texelWorld * 1.15 + 0.03) / (extent * 4.0));
		m_parameters->shadowParameters = Float4{ texel, texel, bias, m_parameters->shadowParameters.w };
		const Mat4x4 oldCamera = Graphics3D::GetCameraTransform();
		const Float3 oldEye = Graphics3D::GetEyePosition();
		Graphics3D::SetPSTexture(1, none);
		{
			const ScopedRenderTarget3D target{ m_shadowMap.clear(ColorF{ 0.0 }) };
			const ScopedRenderStates3D states{ BlendState::Opaque, RasterizerState::SolidCullNone, DepthStencilState::DepthTestWrite };
			const ScopedCustomShader3D shader{ m_depthShader };
			Graphics3D::SetCameraTransform(m_parameters->worldToShadow, Float3{ sunPosition });
			drawCasters(focus, extent * 0.8);
		}
		Graphics3D::Flush();
		Graphics3D::SetCameraTransform(oldCamera, oldEye);
		m_previousFocus = focus;
		m_previousSun = sunDirection;
		m_previousExtent = extent;
		m_previousRevision = geometryRevision;
		if (!viewChanged) { m_geometryRefreshes -= 1.0; }
		m_shadowMilliseconds = timer.msF();
	}
	m_parameters->dynamicShadow.x = drawDynamicCasters ? 1.0f : 0.0f;
	if (drawDynamicCasters)
	{
		const Stopwatch timer{ StartImmediately::Yes };
		const Mat4x4 oldCamera = Graphics3D::GetCameraTransform();
		const Float3 oldEye = Graphics3D::GetEyePosition();
		Graphics3D::SetPSTexture(3, none);
		{
			const ScopedRenderTarget3D target{ m_dynamicShadowMap.clear(ColorF{ 0 }) };
			const ScopedRenderStates3D state{ BlendState::Opaque, RasterizerState::SolidCullNone, DepthStencilState::DepthTestWrite };
			const ScopedCustomShader3D shader{ m_depthShader };
			Graphics3D::SetCameraTransform(m_parameters->worldToShadow, Float3{ focus + sunDirection * (extent * 2) });
			drawDynamicCasters(focus, extent * 0.8);
		}
		Graphics3D::Flush();
		Graphics3D::SetCameraTransform(oldCamera, oldEye);
		m_shadowMilliseconds += timer.msF();
	}
}

/// @brief 8m 四方ごとに最寄りの照明を最大6灯格納。位置は水平方向 1/6m、標高は 1/4m 単位。
void CityLighting::updateLamps(Vec3 focus, double hour, double daylight, uint64 revision,
	const std::function<void(Array<Float4>&)>& collect)
{
	m_parameters->atmosphere=Float4{static_cast<float>((hour-6.)*Math::Pi/12.),static_cast<float>(daylight),
		static_cast<float>(m_overcast),static_cast<float>(Scene::Time()*.0035)};
	auto& night=m_parameters->night;
	night.z=static_cast<float>(Clamp(1. - daylight*2.,0.,1.));
	const double evening=hour<12 ? hour+24 : hour;
	night.w=static_cast<float>(Clamp((25.-evening)/3.5,.14,1.));
	if (night.z<=0) { return; }
	constexpr int cells=128, slots=6, step=8;
	const Vec2 origin{Floor(focus.x/step)*step-cells*step*.5,Floor(focus.z/step)*step-cells*step*.5};
	if (m_lampGrid && m_lampRevision==revision && Abs(night.x-origin.x)<48 && Abs(night.y-origin.y)<48) { return; }
	Image grid{Size{cells*slots,cells},Color{0,0,0,0}};
	Array<float> scores(cells*cells*slots,1e9f);
	Array<Float4> lamps;
	collect(lamps);
	for (const auto& light : lamps)
	{
		const double x=Round((light.x-origin.x)*6)/6.,z=Round((light.z-origin.y)*6)/6.;
		const int cx=static_cast<int>(Floor(x/step)), cz=static_cast<int>(Floor(z/step));
		const int y=Clamp(static_cast<int>(Round(light.y*4))+256,0,16383);
		const int kind=static_cast<int>(light.w);
		const double reach=kind==3 ? 15. : kind==2 ? 12. : 8.;
		for (int j=Max(cz-2,0);j<=Min(cz+2,cells-1);++j)
		for (int i=Max(cx-2,0);i<=Min(cx+2,cells-1);++i)
		{
			const double dx=x-(i+.5)*step,dz=z-(j+.5)*step;
			if (Square(Max(0.,Abs(dx)-4.))+Square(Max(0.,Abs(dz)-4.))>Square(reach)) { continue; }
			const float score=static_cast<float>(dx*dx+dz*dz);
			const int start=(j*cells+i)*slots;
			int slot=slots;
			while (slot>0 && scores[start+slot-1]>score) { --slot; }
			if (slot==slots) { continue; }
			for (int k=slots-1;k>slot;--k)
			{
				scores[start+k]=scores[start+k-1];
				grid[j][i*slots+k]=grid[j][i*slots+k-1];
			}
			scores[start+slot]=score;
			grid[j][i*slots+slot]=Color{static_cast<uint8>(128+Round(dx*6)),static_cast<uint8>(128+Round(dz*6)),
				static_cast<uint8>(y&255),static_cast<uint8>((kind<<6)|(y>>8))};
		}
	}
	if (!m_lampGrid || !m_lampGrid.fill(grid)) { m_lampGrid=DynamicTexture{grid}; }
	m_lampRevision=revision;
	night.x=static_cast<float>(origin.x);
	night.y=static_cast<float>(origin.y);
}

void CityLighting::updateCover(Vec3 focus,double distance,uint64 revision,const std::function<void(Vec3,double)>& draw)
{
	auto& map=m_parameters->cover;
	if (!ready() || !m_shadowsEnabled || distance>550.)
	{
		map.w=0;
		return;
	}
	// 真上からの逆Z。太陽と独立して16cm～50cm間隔に固定し、視点が移っても画素の位相は保つ。
	const float span=distance<110. ? 256.f : distance<235. ? 512.f : 768.f;
	const double stepSize=span*.125;
	const Float4 bounds{static_cast<float>(Round(focus.x/stepSize)*stepSize),static_cast<float>(Round(focus.z/stepSize)*stepSize),
		static_cast<float>(Round(focus.y/64.)*64.),span};
	if (map==bounds && (m_coverRevision==revision || m_sinceCover.sF()<.5)) { return; }
	if (!m_coverMap)
	{
		m_coverMap=RenderTexture{Size{1536,1536},TextureFormat::R32_Float,HasDepth::Yes};
		if (!m_coverMap) { map.w=0; return; }
	}
	const Stopwatch timer{StartImmediately::Yes};
	const Mat4x4 oldCamera=Graphics3D::GetCameraTransform();
	const Float3 oldEye=Graphics3D::GetEyePosition();
	const float scale=2.f/span;
	const Mat4x4 above{DirectX::XMMatrixSet(scale,0,0,0, 0,0,1.f/1024.f,0, 0,scale,0,0,
		-bounds.x*scale,-bounds.y*scale,.5f-bounds.z/1024.f,1)};
	const Vec3 center{bounds.x,bounds.z,bounds.y};
	Graphics3D::SetPSTexture(5,none);
	{
		const ScopedRenderTarget3D target{m_coverMap.clear(ColorF{0.})};
		const ScopedRenderStates3D states{BlendState::Opaque,RasterizerState::SolidCullNone,DepthStencilState::DepthTestWrite};
		const ScopedCustomShader3D shader{m_depthShader};
		Graphics3D::SetCameraTransform(above,Float3{center+Vec3{0,512,0}});
		draw(center,span*.76+30.);
	}
	Graphics3D::Flush();
	Graphics3D::SetCameraTransform(oldCamera,oldEye);
	map=bounds;
	m_coverRevision=revision;
	m_sinceCover.restart();
	m_shadowMilliseconds+=timer.msF();
}

bool CityLighting::drawSky(Vec3 eye) const
{
	if (!ready() || !m_skyShader) { return false; }
	Graphics3D::SetPSConstantBuffer(4,m_parameters);
	const ScopedRenderStates3D states{BlendState::Opaque,RasterizerState::SolidCullNone,DepthStencilState::DepthTest};
	const ScopedCustomShader3D sky{m_skyShader};
	Sphere{eye,800.}.draw();
	return true;
}

void CityLighting::bind() const
{
	Graphics3D::SetPSConstantBuffer(4, m_parameters);
	if (m_parameters->cover.w>0) { Graphics3D::SetPSTexture(5,m_coverMap); }
	if (m_lampGrid && m_parameters->night.z>0) { Graphics3D::SetPSTexture(6,m_lampGrid); }
	Graphics3D::SetPSTexture(1, m_shadowMap);
	Graphics3D::SetPSTexture(3, m_dynamicShadowMap);
}
