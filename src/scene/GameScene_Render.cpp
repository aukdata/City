#include "GameScene.hpp"
#include "../ui/ModalLayer.hpp"
#include "../render/RenderQuality.hpp"
#include "../ui/LocationTooltip.hpp"
#include "../gen/SettlementNames.hpp"
#include "../gen/StreetProfile.hpp"
#include "EdgeSectionState.hpp"
#include "../traffic/VehiclePose.hpp"
#include "../ui/DrivingHud.hpp"
#include "../ui/PanelWidget.hpp"
#include "../asset/AssetRegistrar.hpp"
#include <Siv3D/ViewFrustum.hpp>
#include <fstream>

namespace
{
	// ===== 選択アウトライン描画パラメータ =====

	/// @brief アウトライン色（ゴールド寄りの黄色）
	constexpr Float4 kSelectionOutlineColor{ 1.0f, 0.85f, 0.1f, 1.0f };
	/// @brief アウトラインの幅（ピクセル単位、シェーダ内で texelSize と乗算される）
	constexpr float  kSelectionOutlineWidthPx = 6.0f;

	constexpr int    kHudStatsRefreshFrames      = 60;
	constexpr double kTrafficVehicleHeadwayMeters = 25.0;
	constexpr double kCongestedEdgeThreshold      = 0.65;


	void collectTrafficStats(const RoadNetwork& network, const Array<Vehicle>& vehicles,
	                         CityHudStats& stats)
	{
		HashTable<int, int> vehiclesByEdge;
		double speedKmhTotal = 0.0;
		double speedRatioTotal = 0.0;

		for (const auto& vehicle : vehicles)
		{
			if (vehicle.currentEdge >= 0)
			{
				++vehiclesByEdge[vehicle.currentEdge];
			}

			if (vehicle.mode != VehicleMode::Active)
			{
				continue;
			}
			const RoadEdge* edge = network.getEdge(vehicle.currentEdge);
			if (!edge || edge->speedLimit <= 1.0f)
			{
				continue;
			}

			const double speedKmh = Max(0.0, static_cast<double>(vehicle.speed) * 3.6);
			const double speedRatio = Clamp(speedKmh / static_cast<double>(edge->speedLimit), 0.0, 1.5);
			speedKmhTotal += speedKmh;
			speedRatioTotal += speedRatio;
			++stats.observedVehicleCount;
			if (speedRatio < 0.35)
			{
				++stats.slowVehicleCount;
			}
		}

		if (stats.observedVehicleCount > 0)
		{
			stats.averageSpeedKmh = speedKmhTotal / stats.observedVehicleCount;
			stats.averageSpeedRatio = speedRatioTotal / stats.observedVehicleCount;
		}

		double congestionTotal = 0.0;
		for (const auto& edge : network.edges())
		{
			if (edge.id < 0 || !edge.isRoadbedBuilt())
			{
				continue;
			}

			const int laneCount = Max(1, static_cast<int>(edge.lanes.size()));
			const double capacityVehicles = Max(1.0,
				static_cast<double>(laneCount) * Max(1.0, static_cast<double>(edge.length))
				/ kTrafficVehicleHeadwayMeters);
			const int vehicleCountOnEdge = vehiclesByEdge.contains(edge.id) ? vehiclesByEdge[edge.id] : 0;
			const double densityCongestion = Clamp(
				static_cast<double>(vehicleCountOnEdge) / capacityVehicles, 0.0, 1.0);
			const double storedCongestion = Clamp(static_cast<double>(edge.congestion), 0.0, 1.0);
			const double congestion = Max(densityCongestion, storedCongestion);

			congestionTotal += congestion;
			stats.maxCongestion = Max(stats.maxCongestion, congestion);
			if (congestion >= kCongestedEdgeThreshold)
			{
				++stats.congestedEdgeCount;
			}
			++stats.roadEdgeCount;
		}

		if (stats.roadEdgeCount > 0)
		{
			stats.averageCongestion = congestionTotal / stats.roadEdgeCount;
		}
	}

	void collectEventStats(const EventSystem& eventSystem, const Array<GameEvent>& notifications,
	                       CityHudStats& stats)
	{
		for (const auto& event : eventSystem.activeEvents())
		{
			stats.activeEventSummaries << U"{} (速度 {:.0f}%)"_fmt(
				event.title, static_cast<double>(event.speedMultiplier) * 100.0);
			if (stats.activeEventSummaries.size() >= 3)
			{
				break;
			}
		}

		for (int i = static_cast<int>(notifications.size()) - 1;
		     i >= 0 && stats.notificationSummaries.size() < 2; --i)
		{
			const auto& notification = notifications[i];
			if (notification.description.isEmpty())
			{
				stats.notificationSummaries << notification.title;
			}
			else
			{
				stats.notificationSummaries << U"{} - {}"_fmt(notification.title, notification.description);
			}
		}
	}

	CityHudStats buildCityHudStats(const Economy& economy, const RoadNetwork& network,
	                               int64 housingCapacity, const VehicleManager& vehicleManager,
	                               const EventSystem& eventSystem,
	                               const Array<GameEvent>& notifications)
	{
		CityHudStats stats;
		stats.monthlyIncome = economy.monthlyGrant();
		stats.monthlyExpense = economy.roadMaintenanceCost(network);
		stats.monthlyBalance = stats.monthlyIncome - stats.monthlyExpense;
		stats.housingCapacity = housingCapacity;
		stats.housingFulfillment = economy.population > 0 ? static_cast<double>(housingCapacity)/economy.population : 0.0;
		collectTrafficStats(network, vehicleManager.vehicles(), stats);
		collectEventStats(eventSystem, notifications, stats);
		return stats;
	}
}

// =============================================================================
// 空・太陽パラメータ計算
// =============================================================================

GameScene::SkyParams GameScene::calcSkyParams() const
{
	SkyParams p;
	const float hour = m_clock.hour;
	p.timeAngle  = (hour - 6.0f) * static_cast<float>(Math::Pi / 12.0);
	p.sinTime    = static_cast<float>(Math::Sin(p.timeAngle));
	// 日の出から1時間あまりで昼の明るさになる。太陽の高さに比例させると、朝8時でも夕方の暗さに見える。
	constexpr float kFullDaylight = 0.3f;
	const float rise = Clamp(p.sinTime / kFullDaylight, 0.0f, 1.0f);
	p.dayFactor  = rise * rise * (3.0f - 2.0f * rise);
	p.dawnFactor = Clamp(1.0f - Abs(p.sinTime) * 2.5f, 0.0f, 1.0f);
	p.exposure   = 0.15 + 0.85 * p.dayFactor + 0.30 * p.dawnFactor;
	return p;
}

// =============================================================================
// パフォーマンス統計記録
// =============================================================================

void GameScene::pushPerfStats()
{
	MainFrameStats stats;
	stats.lockWait = m_lockWaitMs;
	stats.sky      = m_renderTimings.sky;
	stats.terrain  = m_renderTimings.terrain;
	stats.road     = m_renderTimings.road;
	stats.zone     = m_renderTimings.zone;
	stats.vehicle  = m_renderTimings.vehicle + m_renderTimings.pedestrian;
	stats.train    = m_renderTimings.train;
	stats.debugUI  = m_renderTimings.debug + m_renderTimings.ui;
	m_mainPerfHistory.push(stats);
}

// =============================================================================
// メイン描画エントリポイント
// =============================================================================

void GameScene::renderWorld()
{
	m_renderTimings={};
	if (m_minimapRenderer.fullScreen())
	{
		const Stopwatch mapTimer{StartImmediately::Yes};
		m_renderTimings = {};
		m_minimapRenderer.drawFullScreen(m_camera);
		m_commandPalette.draw(Scene::Size(),FontAsset(Asset::CJK14));
		if(!m_commandPalette.visible) { m_frameRateGraph.draw(FontAsset(Asset::CJK14),Scene::Size()); }
		if (!m_commandPalette.visible) { m_saveStatusNotice.draw(FontAsset(Asset::CJK14), Scene::Size()); }
		m_renderTimings.total=mapTimer.msF();
		return;
	}
	// 3D 本体、選択エフェクト、2D UI、性能計測を 1 フレームの決まった順序で積み上げる。
	Stopwatch swStep{ StartImmediately::Yes };
	const Stopwatch swTotal{ StartImmediately::Yes };
	auto lap = [&](double& out) { out = swStep.msF(); swStep.restart(); };

	const SkyParams sky = calcSkyParams();

	double dbgRouteSign = 0, dbgGuideSign = 0, dbgRtSetup = 0;

	// 国道標識テクスチャ合成（3D シーン前・2D パイプライン有効時）
	m_roadRenderer.prepareSignTextures();
	m_trainRenderer.prepareFacilityTextures();
	lap(dbgRouteSign);
	// 案内標識テクスチャ合成（同上）
	m_roadRenderer.prepareGuideSignTextures(m_network);
	lap(dbgGuideSign);

	prepareVehicleRenderData();
	m_worldRenderer.prepareView(m_camera.eyePosition());
	const Vec3 sunDir = Vec3{ Math::Cos(sky.timeAngle), Max(0.18, sky.sinTime * 0.72), 0.45 }.normalized();
	if (m_cityLighting.initialize(U"shaders/hlsl/city_forward.hlsl", !getData().lowSpec))
	{
		std::function<void(Vec3, double)> dynamicCasters;
		if (!m_renderVehicles.isEmpty())
		{
			dynamicCasters = [this](Vec3 focus, double radius)
			{
				m_vehicleRenderer.renderShadowCasters(m_renderVehicles, focus, radius);
			};
		}
		if (getData().captureCityRenders && Scene::FrameCount() % 60 == 0)
		{
			DebugLog::print(U"[GeometryRevision] world={} roads={}"_fmt(m_worldRenderer.geometryRevision(), m_roadRenderer.geometryRevision()));
		}
		// 紅葉は 10 月に色づき始め、11 月上旬に盛り、11 月末までに散る。
		const double autumn = m_clock.month == 10 ? .25 + .65 * m_clock.day / 30.0 : m_clock.month == 11 ? .9 - .7 * m_clock.day / 30.0 : 0.0;
		m_cityLighting.setAutumn(m_autumnOverride.value_or(autumn));
		m_cityLighting.setOvercast(m_overcast);
		m_cityLighting.updateLamps(m_camera.focusPoint(),m_clock.hour,sky.dayFactor,
			m_roadRenderer.geometryRevision()+m_trainRenderer.geometryRevision(),[&](Array<Float4>& lamps)
		{
			m_trainRenderer.appendLamps(lamps);
			m_roadRenderer.appendLamps(lamps);
		});
		m_cityLighting.update(m_camera.camera3D(), m_camera.focusPoint(), sunDir, sky.dayFactor,
			m_worldRenderer.shadowRevision() + m_roadRenderer.geometryRevision() + m_trainRenderer.geometryRevision(), [this](Vec3 focus, double radius)
		{
			if (m_underground)
			{
				return;
			}
			m_worldRenderer.renderShadowCasters(focus, radius);
			m_roadRenderer.renderShadowCasters(focus, radius);
			m_trainRenderer.renderShadowCasters(m_trainNetwork,m_world,focus,radius);
			m_roadRenderer.drawSignals(
				m_network, *m_simGraph, m_world, m_vehicleManager.trafficLights(), m_clock.now, focus);
		}, dynamicCasters);
		m_trainRenderer.setStationShaders(m_cityLighting.foliageShader(),m_roadRenderer.pavementShader());
		m_worldRenderer.setBuildingShader(m_cityLighting.buildingShader());
		m_cityLighting.updateCover(m_camera.focusPoint(),m_underground ? Math::Inf : m_camera.eyePosition().distanceFrom(m_camera.focusPoint()),
			m_worldRenderer.shadowRevision()+m_trainRenderer.geometryRevision(),[this](Vec3 center,double radius)
		{
			m_worldRenderer.renderShadowCasters(center,radius);
			m_trainRenderer.renderShadowCasters(m_trainNetwork,m_world,center,radius);
		});
		m_worldRenderer.setTerrainShader(m_cityLighting.terrainShader(),m_cityLighting.coverMap());
		m_worldRenderer.setLandscapeShaders(m_cityLighting.fieldShader(),m_cityLighting.paddyShader(),m_cityLighting.foliageShader());
	}
	// Keep the camera and UI in native coordinates; only the 3D raster target changes.
	RenderTexture& sceneTarget = getData().lowSpec ? m_lowSpecRenderTexture : static_cast<RenderTexture&>(m_renderTexture);
	m_renderTimings.pre3D=swTotal.msF();
	// 3D シーン描画
	{
		const ScopedRenderTarget3D target{ sceneTarget.clear(ColorF{ 0.2, 0.3, 0.4 }.removeSRGBCurve()) };
		const ScopedRenderStates3D depthState{ DepthStencilState::DepthTestWrite };
		lap(dbgRtSetup);

		Graphics3D::SetCameraTransform(m_camera.camera3D());

		Graphics3D::SetSunDirection(sunDir);
		// 曇天は直射を弱めて天空光を強める（影が淡く、色の差が小さい）。
		// 低い太陽ほど水平な面に届く光が減る。カメラが露出を合わせるように、その分だけ天空光と直射を少し強める。
		const double lowSun = (1.0 - Clamp(static_cast<double>(sky.sinTime), 0.0, 1.0)) * sky.dayFactor;
		// 空から回り込む青い光と、日没前に斜めに差す暖色の光を分ける。
		const double warmth = sky.dawnFactor * (1. - m_overcast);
		const double skyLight = .08 + (.34 + .15 * lowSun + .16 * m_overcast) * sky.dayFactor + .12 * sky.dawnFactor;
		Graphics3D::SetGlobalAmbientColor(ColorF{ .93, .99, 1.11 } * skyLight);
		const double sunlight = .12 + (.95 + .42 * lowSun) * (1. - .60 * m_overcast) * sky.dayFactor;
		Graphics3D::SetSunColor(ColorF{ 1., .985 - .34 * warmth, .94 - .54 * warmth } * sunlight);

		const ColorF dayZenith  { 0.28, 0.52, 0.88 };
		const ColorF dawnZenith { 0.22, 0.18, 0.38 };
		const ColorF nightZenith{ 0.01, 0.02, 0.07 };
		m_sky.zenithColor = nightZenith.lerp(dawnZenith, sky.dawnFactor).lerp(dayZenith, sky.dayFactor);

		const ColorF dayHorizon  { 0.72, 0.86, 0.98 };
		const ColorF dawnHorizon { 0.85, 0.42, 0.15 };
		const ColorF nightHorizon{ 0.02, 0.03, 0.10 };
		m_sky.horizonColor = nightHorizon.lerp(dawnHorizon, sky.dawnFactor).lerp(dayHorizon, sky.dayFactor);

		m_sky.starBrightness = Clamp(1.0 - sky.dayFactor * 3.0 - sky.dawnFactor * 2.0, 0.0, 1.0);
		m_sky.cloudTime = Scene::Time() * 0.015;
		m_sky.cloudsEnabled = m_overcast > 0;
		if (m_overcast > 0)
		{
			m_sky.zenithColor = m_sky.zenithColor.lerp(ColorF{ 0.50, 0.55, 0.62 }, m_overcast);
			m_sky.horizonColor = m_sky.horizonColor.lerp(ColorF{ 0.80, 0.82, 0.84 }, m_overcast);
			m_sky.cloudiness = .55 + .4 * m_overcast; m_sky.cloudColor = ColorF{ .86, .87, .88 }; m_sky.sunEnabled = false;
		}
		if (!m_underground)
		{
			if (!m_cityLighting.drawSky(m_camera.camera3D().getEyePosition())) { m_sky.draw(sky.exposure); }
		}
		else
		{
			Graphics3D::SetGlobalAmbientColor(ColorF{.65});
			Graphics3D::SetSunColor(ColorF{.45});
		}
		lap(m_renderTimings.sky);

		m_cityLighting.bind();
		m_vehicleRenderer.prepareHeadlights(m_renderVehicles,m_cityLighting.nightLighting());
		const ScopedRenderStates3D shadowSampler{ ScopedRenderStates3D::SamplerStateInfo{
			ShaderStage::Pixel, 1, SamplerState::ClampNearest } };
		const ScopedCustomShader3D cityShader{ m_cityLighting.shader() };
		renderScene3D();
		lap(m_renderTimings.terrain);

		if (!getData().captureCityRenders)
		{
			renderSelectionHighlights();
		}
		lap(m_renderTimings.road);

		if (!getData().captureCityRenders && !m_underground)
		{
			m_zoneManager.renderOverlay(m_world);
		}
		lap(m_renderTimings.zone);

		renderVehicles();
		lap(m_renderTimings.vehicle);

		if (!m_underground)
		{
			m_riverRenderer.draw(m_camera.eyePosition());
			m_tunnelRenderer.draw(m_camera.eyePosition());
			m_trainRenderer.renderTracks(m_trainNetwork, m_world, m_camera.eyePosition(), m_network);
		}
		m_trainRenderer.renderTrains(m_trainManager.trains(), m_trainNetwork, m_camera.camera3D().getEyePosition(),
			[&](Vec3 position) { return !m_underground || SubsurfaceView::below(position, m_world); });
		lap(m_renderTimings.train);
		m_pedestrianRenderer.render(m_pedestrianManager.people(), m_pedestrianManager.now(), m_camera.camera3D(),
			[&](Vec3 position) { return !m_underground || SubsurfaceView::below(position, m_world); },m_pedestrianManager.busSigns(),m_pedestrianManager.visitors());
		lap(m_renderTimings.pedestrian);

		if (!getData().captureCityRenders)
		{
			renderEditModeOverlays();
			if (!m_underground)
			{
				m_debugRenderer.render(m_network, m_renderVehicles, m_world, m_camera);
			}
		}
		lap(m_renderTimings.debug);
	}

	m_gpuTimer.begin(sceneTarget);
	Graphics3D::Flush();
	lap(m_renderTimings.flush);
	if (!getData().lowSpec) { m_renderTexture.resolve(); }
	lap(m_renderTimings.resolve);
	m_gpuTimer.end();
	RenderQuality::present(sceneTarget, Scene::Size());
	lap(m_renderTimings.screen);

	if (!getData().captureCityRenders && !getData().capturePhotos)
	{
		renderSelectionOutline();
		render2DUI();
	}
	else if (getData().captureCityRenders && System::GetCommandLineArgs().contains(U"--inspector-preview"))
	{
		if (selectedNodeId()) { m_panelManager.drawBackground(U"node_info"); drawNodePanel(); }
		if (selectedEdgeId()) { m_panelManager.drawBackground(U"edge_info"); drawEdgePanel(); }
	}
	lap(m_renderTimings.ui);
	m_renderTimings.total = swTotal.msF();
	if(m_renderTimings.total>40) { DBG_LOG(U"[RenderCost] total={:.2f} pre3D={:.2f} train={:.2f} vehicle={:.2f} pedestrian={:.2f} debug={:.2f} zone={:.2f} flush={:.2f} resolve={:.2f} screen={:.2f} ui={:.2f} place={:.2f} hudStats={:.2f} hudDraw={:.2f} minimap={:.2f} panels={:.2f}"_fmt(m_renderTimings.total,m_renderTimings.pre3D,m_renderTimings.train,m_renderTimings.vehicle,m_renderTimings.pedestrian,m_renderTimings.debug,m_renderTimings.zone,m_renderTimings.flush,m_renderTimings.resolve,m_renderTimings.screen,m_renderTimings.ui,m_renderTimings.uiPlaceNames,m_renderTimings.hudStats,m_renderTimings.hudDraw,m_renderTimings.uiMinimap,m_renderTimings.uiPanels)); }

	if (getData().captureCityRenders)
	{
		return;
	}

	pushPerfStats();

	ModalLayer::draw([&]
	{
		m_debugRenderer.renderProfiler(m_renderTimings.total, m_logicMs,
		                               m_renderTimings.sky, m_renderTimings.terrain,
		                               m_renderTimings.road, m_renderTimings.zone,
		                               m_renderTimings.vehicle, m_renderTimings.train,
		                               m_renderTimings.debug, m_renderTimings.ui, m_network);
		m_debugRenderer.renderPerfGraph(m_mainPerfHistory, m_simPerfHistory);
		if (!m_commandPalette.visible) { m_frameRateGraph.draw(FontAsset(Asset::CJK14), Scene::Size()); }
	}, [&]
	{
		if (m_showPauseMenu)
		{
			const Stopwatch modalTimer{StartImmediately::Yes};
			drawPauseMenu();
			m_renderTimings.uiPanels += modalTimer.msF();
		}
	});
	if (!m_settings.visible && !m_commandPalette.visible)
	{
		m_saveStatusNotice.draw(FontAsset(Asset::CJK14), Scene::Size(), m_showPauseMenu, m_driving.active());
	}

	// perf.log に 120 フレームごとの各フェーズ計測値を追記する（std::flush で即反映）
	constexpr int kPerfLogIntervalFrames = 120;
	static int           s_perfFrameCount = 0;
	static std::ofstream s_perfLog{ "perf.log", std::ios::app };
	if (++s_perfFrameCount >= kPerfLogIntervalFrames)
	{
		s_perfFrameCount = 0;
		const double fps = 1.0 / Max(Scene::DeltaTime(), 0.000001);
		s_perfLog
			<< "[PERF] FPS=" << fps << " cpuRenderMs=" << m_renderTimings.total << " gpuForwardMs=" << m_gpuTimer.milliseconds() << "\n"
			<< "  shadow="   << m_cityLighting.shadowMilliseconds()
			<< " sky="       << m_renderTimings.sky
			<< " terrain="   << m_renderTimings.terrain
			<< " road="      << m_renderTimings.road
			<< " zone="      << m_renderTimings.zone
			<< " vehicle="   << m_renderTimings.vehicle
			<< " train="     << m_renderTimings.train
			<< " ui="        << m_renderTimings.ui << "\n"
			<< "  [scene3D] terrainOnly=" << m_renderTimings.terrainOnly
			<< " roadMesh="   << m_renderTimings.roadMesh
			<< " signals="    << m_renderTimings.signals
			<< " routeSigns=" << m_renderTimings.routeSigns << "\n"
			<< "  logic=" << m_logicMs << "ms\n"
			<< "  [pre3D] routeSignPrep=" << dbgRouteSign
			<< " guideSignPrep=" << dbgGuideSign
			<< " rtSetup="       << dbgRtSetup << "\n"
			<< "  [ui] placeNames="  << m_renderTimings.uiPlaceNames
			<< " routeSigns="        << m_renderTimings.uiRouteSigns
			<< " uiRenderer="        << m_renderTimings.uiRenderer
			<< " minimap="           << m_renderTimings.uiMinimap
			<< " edgeHandles="       << m_renderTimings.uiEdgeHandles
			<< " panels="            << m_renderTimings.uiPanels << "\n"
			<< std::flush;
	}
}

// =============================================================================
// 3D シーン描画
// =============================================================================

void GameScene::renderScene3D()
{
	// 地形、道路、信号、路線標識を描画順に分け、主要サブシステムごとの時間も個別に測る。
	Stopwatch sw{ StartImmediately::Yes };
	auto lap = [&](double& out) { out = sw.msF(); sw.restart(); };

	if (m_underground)
	{
		m_subsurface.prepare(m_world, m_network, m_trainNetwork);
		m_subsurface.draw(m_camera.eyePosition());
		return;
	}
	const ViewFrustum frustum{ m_camera.camera3D(), Max(24000.0,m_camera.distance()*2.0) };
	m_roadRenderer.synchronizeTerrainChanges(m_world, m_network);
	if (m_tunnelRenderer.dirty)
	{
		m_tunnelRenderer.build(m_world,m_network,m_trainNetwork);
		m_worldRenderer.setTunnelOpenings(m_tunnelRenderer.openings);
	}
	m_worldRenderer.setTransportSites(m_trainNetwork,m_network,m_world);
	m_worldRenderer.render(m_world, m_network, m_camera.camera3D());
	lap(m_renderTimings.terrainOnly);

	m_roadRenderer.setConstructionTime(m_clock.now);
	m_roadRenderer.render(m_network, m_world, frustum,
	                     m_camera.camera3D().getEyePosition());

	// Planned / UnderConstruction エッジのワイヤーフレーム
	if (!getData().captureCityRenders)
	{
		m_roadRenderer.renderWireframes(m_network, m_world, frustum,
		                                m_camera.camera3D().getEyePosition());
	}
	lap(m_renderTimings.roadMesh);

	m_roadRenderer.drawSignals(m_network, *m_simGraph, m_world,
	                           m_vehicleManager.trafficLights(),
	                           m_clock.now,
	                           m_camera.camera3D().getEyePosition());
	lap(m_renderTimings.signals);

	m_roadRenderer.drawRouteSigns(m_network, m_world,
	                              m_camera.camera3D().getEyePosition());
	lap(m_renderTimings.routeSigns);
}

// =============================================================================
// 選択ハイライト描画
// =============================================================================

void GameScene::renderSelectionHighlights()
{
	// 現在の選択対象に応じて、編集や確認に必要な 3D ガイドだけを追加描画する。
	// エッジ選択時の中央線ハイライトは廃止（3D ハンドルで可視化する）

	// 選択中のノードをハイライト
	if (selectedNodeId())
	{
		if (const auto* node = m_network.getNode(*selectedNodeId()))
		{
			// 接続車線の端点を球で表示
			const int nodeId = *selectedNodeId();
			for (const auto& att : node->attachments)
			{
				const RoadEdge* edge = m_network.getEdge(att.edgeId);
				if (!edge || !edge->isRoadbedBuilt()) continue;
				const auto bez = m_network.getBezier(att.edgeId);
				if (!bez) continue;

				const bool isNodeA = (edge->nodeA == nodeId);
				const float cutoff = isNodeA ? edge->cutoffA : edge->cutoffB;
				const float cutoffArc = isNodeA
					? cutoff
					: (bez->totalLength - cutoff);

				for (int li = 0; li < static_cast<int>(edge->lanes.size()); ++li)
				{
					const Lane& lane = edge->lanes[li];
					if (lane.op != OpState::Open && lane.op != OpState::Provisional) continue;

					const bool exits =
						(lane.dir == LaneDir::Forward  && edge->nodeB == nodeId) ||
						(lane.dir == LaneDir::Backward && edge->nodeA == nodeId);
					const bool enters =
						(lane.dir == LaneDir::Forward  && edge->nodeA == nodeId) ||
						(lane.dir == LaneDir::Backward && edge->nodeB == nodeId);
					if (!exits && !enters) continue;

					const Vec3 pos = bez->positionAt(cutoffArc);
					const Vec3 tan = bez->tangentAt(cutoffArc);
					const float ft = (bez->totalLength > 0.0f) ? (cutoffArc / bez->totalLength) : 0.0f;
					const float off = lane.centerAt(ft);
					const Vec3 perp = tangentToRight(tan);
					Vec3 world = pos + perp * static_cast<double>(off);
					world.y = edge->usesDesignHeight()
						? pos.y + 4.0
						: m_world.sampleHeight(static_cast<float>(world.x), static_cast<float>(world.z)) + 4.0;

					Sphere{ world, 0.5 }.draw(ColorF{ 1.0, 1.0, 0.0, 0.8 }.removeSRGBCurve());
				}
			}

			// LaneConnection のベジェ曲線を描画（信号状態で色分け）
			constexpr int kSegments = 16;
			const TrafficLight* tl = m_vehicleManager.getTrafficLight(node->id);
			for (const auto& conn : node->laneConnections)
			{
				if (conn.path.totalLength < 0.01f) continue;
				const bool green = tl ? tl->isGreen(conn.id) : true;
				const ColorF connColor = green
					? ColorF{ 0.2, 0.95, 0.3, 0.7 }.removeSRGBCurve()
					: ColorF{ 0.95, 0.2, 0.15, 0.7 }.removeSRGBCurve();
				constexpr double kArrowLen = 1.5;
				constexpr double kArrowRadius = 0.4;

				// 接続元・接続先いずれかのエッジが useElevation の場合は高架扱い
				const RoadEdge* fromEdge = m_network.getEdge(conn.fromEdgeId);
				const RoadEdge* toEdge   = m_network.getEdge(conn.toEdgeId);
				const bool connElev = (fromEdge && fromEdge->usesDesignHeight())
				                   || (toEdge   && toEdge->usesDesignHeight());

				for (int i = 0; i < kSegments; ++i)
				{
					const float s0 = conn.path.totalLength * static_cast<float>(i) / kSegments;
					const float s1 = conn.path.totalLength * static_cast<float>(i + 1) / kSegments;
					Vec3 p0 = conn.path.positionAt(s0);
					Vec3 p1 = conn.path.positionAt(s1);
					if (connElev)
					{
						p0.y += 4.0;
						p1.y += 4.0;
					}
					else
					{
						p0.y = m_world.sampleHeight(static_cast<float>(p0.x), static_cast<float>(p0.z)) + 4.0;
						p1.y = m_world.sampleHeight(static_cast<float>(p1.x), static_cast<float>(p1.z)) + 4.0;
					}
					Cylinder{ p0, p1, 0.125 }.draw(connColor);

					// 4セグメントごとに矢印（コーン）を描画
					if ((i + 1) % 4 == 0)
					{
						const Vec3 dir = (p1 - p0).normalized();
						Cone{ p1, p1 + dir * kArrowLen, kArrowRadius }.draw(connColor);
					}
				}
			}
		}
	}

	// 建物選択時: 保持している接道位置(edgeId, edgeT)を 3D マーカーで表示
	if (m_selectedBuilding)
	{
		const Chunk* chunk = m_world.getChunk(Point{ m_selectedBuilding->chunkX, m_selectedBuilding->chunkZ });
		if (chunk)
		{
			const Building& b = chunk->buildingGrid[{ m_selectedBuilding->col, m_selectedBuilding->row }];
			if (b.type != BuildingType::None && b.edgeId >= 0)
			{
				const RoadEdge* edge = m_network.getEdge(b.edgeId);
				const auto bez = m_network.getBezier(b.edgeId);
				if (edge && bez)
				{
					const float t = Clamp(b.edgeT, 0.0f, 1.0f);
					const float arc = bez->totalLength * t;
					Vec3 anchor = bez->positionAt(arc);
					const Vec3 tan = bez->tangentAt(arc);

					if (edge->usesDesignHeight())
						anchor.y += 4.0;
					else
						anchor.y = m_world.sampleHeight(static_cast<float>(anchor.x), static_cast<float>(anchor.z)) + 3.0;

					Vec3 dir = Vec3{ tan.x, 0.0, tan.z };
					if (dir.lengthSq() < 1e-8) dir = Vec3{ 1.0, 0.0, 0.0 };
					dir = dir.normalized();
					Vec3 right = Vec3{ -dir.z, 0.0, dir.x };

					const ColorF mainC = ColorF{ 1.0, 0.45, 0.15, 0.95 }.removeSRGBCurve();
					const ColorF subC  = ColorF{ 1.0, 0.95, 0.2, 0.9 }.removeSRGBCurve();
					Line3D{ anchor - dir * 6.0, anchor + dir * 6.0 }.draw(mainC);
					Line3D{ anchor - right * 4.0, anchor + right * 4.0 }.draw(subC);
					Sphere{ anchor, 1.6 }.draw(mainC);
				}
			}
		}
	}

	// 建物本体の選択表示はアウトラインシェーダ (renderSelectionOutline) で行う
}

// =============================================================================
// 選択オブジェクト アウトライン描画
// =============================================================================

void GameScene::renderSelectionOutline()
{
	if (not m_outlineMask) return;
	if (not m_outlinePS) return;

	// 選択対象が無ければ何もしない
	const bool hasSelection = m_selectedBuilding || m_selectedVehicleId
		|| m_selection.kind != SelectionKind::None;
	if (!hasSelection) return;

	const ColorF maskColor{ 1.0, 1.0, 1.0, 1.0 };

	// --- 1) マスクテクスチャに選択オブジェクトを単色で描画（書き込み先を差し替えるだけ） ---
	{
		const ScopedRenderTarget3D target{ m_outlineMask.clear(ColorF{ 0, 0, 0, 0 }) };
		const ScopedRenderStates3D depthState{ DepthStencilState::Default3D };

		Graphics3D::SetCameraTransform(m_camera.camera3D());

		// 建物
		if (m_selectedBuilding)
		{
			if (const Chunk* chunk = m_world.getChunk(Point{ m_selectedBuilding->chunkX, m_selectedBuilding->chunkZ }))
				m_worldRenderer.drawBuildingSilhouette(*chunk, m_world,
					m_selectedBuilding->col, m_selectedBuilding->row, maskColor);
		}

		if (m_selection.kind==SelectionKind::LandParcel && m_landParcelOutline) { m_landParcelOutline.draw(maskColor); }

		// 車両
		if (m_selectedVehicleId)
		{
			for (const auto& v : m_renderVehicles)
			{
				if (v.id == *m_selectedVehicleId)
				{
					m_vehicleRenderer.drawVehicleSilhouette(v, m_camera.camera3D().getEyePosition(), maskColor);
					break;
				}
			}
		}

		if (m_selection.kind==SelectionKind::Train)
		{
			for (const auto& train:m_trainManager.trains())
			{
				if (train.id == m_selection.id)
				{
					m_trainRenderer.drawTrainSilhouette(train, m_trainNetwork, m_camera.camera3D().getEyePosition(),
						maskColor, [&](Vec3 point) { return !m_underground || SubsurfaceView::below(point, m_world); });
					break;
				}
			}
		}

		if (m_selection.kind == SelectionKind::Station)
		{
			for (const auto& mesh : m_stationSelectionMeshes)
			{
				mesh.draw(maskColor);
			}
		}

		// 道路系（Edge/Node/Signal/GuideSign）
		switch (m_selection.kind)
		{
		case SelectionKind::Edge:
			if (m_underground)
			{
				m_subsurface.drawSelection(m_selection.id, false, maskColor);
			}
			else
			{
				m_roadRenderer.drawEdgeSilhouette(m_selection.id, m_network, m_world, maskColor);
			}
			break;
		case SelectionKind::Node:
			m_roadRenderer.drawNodeSilhouette(m_selection.id, m_network, m_world, maskColor);
			break;
		case SelectionKind::Signal:
			m_roadRenderer.drawSignalSilhouette(m_selection.id, m_network, m_world, maskColor);
			break;
		case SelectionKind::GuideSign:
			m_roadRenderer.drawGuideSignSilhouette(m_selection.id, m_network, m_world, maskColor);
			break;
		default:
			break;
		}

		Graphics3D::Flush();
	}

	// --- 2) 2D: アウトライン抽出シェーダでスクリーンに加算合成 ---
	{
		m_outlineCB->texelSize    = Float4{ 1.0f / m_outlineMask.width(), 1.0f / m_outlineMask.height(), 0, 0 };
		m_outlineCB->outlineColor = kSelectionOutlineColor;
		m_outlineCB->outlineScale = Float4{ kSelectionOutlineWidthPx, 0, 0, 0 };

		Graphics2D::SetPSConstantBuffer(1, m_outlineCB);
		const ScopedCustomShader2D shader{ m_outlinePS };
		const ScopedRenderStates2D blend{ BlendState::Additive };
		m_outlineMask.draw();
	}
}

// =============================================================================
// 車両ワールド座標計算 + 描画
// =============================================================================

void GameScene::prepareVehicleRenderData()
{
	m_renderVehicles.clear();
	m_pedestrianManager.appendParkingCars(m_renderVehicles);
	m_busSystem.appendStationBuses(m_renderVehicles);
	m_vehicleCurves.trim(m_network.edges().size());
	for (const auto& vehicle : m_vehicleManager.vehicles())
	{
		if (vehicle.mode!=VehicleMode::Active) { continue; }
		if (const auto pose=VehiclePose::resolve(vehicle,m_network,&m_world,m_vehicleCurves)) { m_renderVehicles<<*pose; }
	}
}

void GameScene::renderVehicles()
{
	if (m_underground)
	{
		Array<Vehicle> visible;
		for (const auto& vehicle : m_renderVehicles)
		{
			if (SubsurfaceView::below(vehicle.position, m_world))
			{
				visible << vehicle;
			}
		}
		m_vehicleRenderer.render(visible, m_camera.eyePosition(), &m_camera.camera3D());
	}
	else
	{
		m_vehicleRenderer.render(m_renderVehicles, m_camera.camera3D().getEyePosition(), &m_camera.camera3D());
	}
}

// =============================================================================
// 編集モードオーバーレイ
// =============================================================================

void GameScene::renderEditModeOverlays()
{
	if (m_mode == EditMode::RoadPlan && m_panelManager.isVisible(U"draw_template"))
	{
		const auto& draft = m_draftRoadPlan.editor;
		const ColorF cyan = ColorF{0.22,0.85,1.0}.removeSRGBCurve();
		const auto raised = [&](Vec3 p)
		{
			p.y = (m_underground ? p.y
								 : Max(p.y, static_cast<double>(m_world.sampleHeight(
												static_cast<float>(p.x), static_cast<float>(p.z))))) +
				  kRoadSurfaceLift + 0.35;
			return p;
		};
		const double halfWidth = m_drawTemplate.totalWidth()*0.5;
		for (const auto& edge : draft.preview().edges())
		{
			if (edge.id < 0) { continue; }
			const auto curve = draft.preview().getBezier(edge.id);
			if (!curve) { continue; }
			const int samples = Clamp(static_cast<int>(Ceil(curve->totalLength/8.0)),2,256);
			Vec3 left, right, center;
			for (int i=0;i<=samples;++i)
			{
				const float arc=curve->totalLength*i/samples;
				const Vec3 p=raised(curve->positionAt(arc));
				const Vec3 side=tangentToRight(curve->tangentAt(arc))*halfWidth;
				if (i>0)
				{
					Line3D{left,p-side}.draw(cyan);
					Line3D{right,p+side}.draw(cyan);
					if (i%2) { Line3D{center,p}.draw(cyan); }
				}
				left=p-side; right=p+side; center=p;
			}
		}
		const auto& displayedPoints = m_draftRoadPlan.draggedPoint ? m_draftRoadPlan.dragPoints : draft.points();
		for (size_t i=0;i<displayedPoints.size();++i)
		{
			Sphere{raised(displayedPoints[i]),1.5}.draw(i == 0 ? ColorF{0.25,1.0,0.55}.removeSRGBCurve() : cyan);
			if (i>0 && (!draft.generated() || m_draftRoadPlan.draggedPoint)) { Line3D{raised(displayedPoints[i-1]),raised(displayedPoints[i])}.draw(cyan); }
		}
		if (m_roadPlanCursor)
		{
			const Vec3 to=raised(m_roadPlanCursor->position);
			const ColorF guideColor = m_roadPlanCursor->connected ? ColorF{0.3,1.0,0.5}.removeSRGBCurve() : ColorF{0.95}.removeSRGBCurve();
			Sphere{to,1.7}.draw(guideColor);
			if (!draft.points().isEmpty() && !m_draftRoadPlan.draggedPoint && !draft.generated())
			{
				const auto& points=draft.points();
				const Vec3 from=raised(points.back());
				const Vec3 side=tangentToRight(to-from)*halfWidth;
				const int samples=Clamp(static_cast<int>(Ceil(from.distanceFrom(to)/8.0)),2,128);
				for (int i=0;i<samples;i+=2)
				{
					const Vec3 a=raised(from+(to-from)*(static_cast<double>(i)/samples));
					const Vec3 b=raised(from+(to-from)*(static_cast<double>(i+1)/samples));
					Line3D{a-side,b-side}.draw(guideColor);
					Line3D{a+side,b+side}.draw(guideColor);
				}
			}
		}
	}

	if (m_mode == EditMode::TrainDraw && m_cursorGroundPos)
		Sphere{ *m_cursorGroundPos, 6.0f }.draw(ColorF{ 0.9, 0.85, 0.2, 0.8 }.removeSRGBCurve());

	if (m_mode == EditMode::BusRouteDraw && m_cursorGroundPos)
		Sphere{ *m_cursorGroundPos, 4.0f }.draw(ColorF{ 0.2, 0.5, 0.9, 0.8 }.removeSRGBCurve());

	if (m_mode == EditMode::RoadDraw && m_cursorGroundPos)
	{
		Sphere{ *m_cursorGroundPos, 5.0f }.draw(ColorF{ 1, 1, 0, 0.8 }.removeSRGBCurve());

		// スタート/ゴール指定モードのプレビュー描画
		if (m_autoPlaceMode)
		{
			if (m_autoPlaceStart)
			{
				// スタートマーカー（赤球）
				Sphere{ *m_autoPlaceStart + Vec3{0, 2, 0}, 6.0f }
					.draw(ColorF{ 1.0, 0.2, 0.2, 0.9 }.removeSRGBCurve());

				// スタート → カーソルの点線（短線分連続描画）
				const Vec3 from = *m_autoPlaceStart;
				const Vec3 to   = *m_cursorGroundPos;
				const double totalDist = from.distanceFrom(to);
				if (totalDist > 5.0)
				{
					constexpr double kSegLen  = 15.0;  // 実線区間 [m]
					constexpr double kGapLen  = 8.0;   // 空白区間 [m]
					constexpr double kPeriod  = kSegLen + kGapLen;
					const ColorF dotCol = ColorF{ 1.0, 0.4, 0.4, 0.7 }.removeSRGBCurve();
					const Vec3 dir = (to - from) / totalDist;
					double d = 0.0;
					while (d < totalDist)
					{
						const double segEnd = Min(d + kSegLen, totalDist);
						Line3D{ from + dir * d, from + dir * segEnd }.draw(dotCol);
						d += kPeriod;
					}
				}
			}
			else
			{
				// スタート未指定: カーソル地点に白球（既存黄色球の上に重ねない）
				Sphere{ *m_cursorGroundPos + Vec3{0, 2, 0}, 5.0f }
					.draw(ColorF{ 1.0, 0.5, 0.5, 0.7 }.removeSRGBCurve());
			}
		}

		// 始点が設定済みならプレビュー描画
		if (m_drawStartNode)
		{
			const RoadNode* startNode = m_network.getNode(*m_drawStartNode);
			if (startNode)
			{
				// 始点ノードを強調
				Sphere{ startNode->position + Vec3{0, 2, 0}, 5.0f }
					.draw(ColorF{ 1, 1, 0, 0.5 }.removeSRGBCurve());

				const Vec3 pA = startNode->position;
				const Vec3 pB = *m_cursorGroundPos;
				if (pA.distanceFrom(pB) > 5.0)
				{
					const auto [ctrlA, ctrlB] = calcRoadDrawControlPoints(*m_drawStartNode, pB);
					CubicBezier preview{ pA, ctrlA, ctrlB, pB };
					const float halfW = m_debugDrawTemplate.totalWidth() * 0.5f;
					const ColorF previewCol = ColorF{ 1, 1, 1, 0.3 }.removeSRGBCurve();
					constexpr int N = 20;

					Vec3 prevL, prevR;
					for (int i = 0; i <= N; ++i)
					{
						const float s = preview.totalLength * (static_cast<float>(i) / N);
						const Vec3 center = preview.positionAt(s);
						const Vec3 tan = preview.tangentAt(s);
						Vec3 right = tan.cross(Vec3::Up());
						const double rLen = right.length();
						right = (rLen > 1e-6) ? right / rLen : Vec3::Right();

						const double yOff = m_world.sampleHeight(
							static_cast<float>(center.x), static_cast<float>(center.z)) + kRoadSurfaceLift;
						const Vec3 c = Vec3{ center.x, yOff, center.z };
						const Vec3 L = c - right * halfW;
						const Vec3 R = c + right * halfW;

						if (i > 0)
						{
							Line3D{ prevL, L }.draw(previewCol);
							Line3D{ prevR, R }.draw(previewCol);
						}
						prevL = L;
						prevR = R;
					}
				}
			}
		}
	}

	if (m_mode == EditMode::ZonePaint && m_rectStart && m_cursorGroundPos)
	{
		const double minX = Min(m_rectStart->x, m_cursorGroundPos->x);
		const double maxX = Max(m_rectStart->x, m_cursorGroundPos->x);
		const double minZ = Min(m_rectStart->z, m_cursorGroundPos->z);
		const double maxZ = Max(m_rectStart->z, m_cursorGroundPos->z);
		const double cx = (minX + maxX) * 0.5;
		const double cz = (minZ + maxZ) * 0.5;
		const double sx = Max(maxX - minX, 1.0);
		const double sz = Max(maxZ - minZ, 1.0);
		const ColorF zc = zoneColor(m_paintZone);
		Box{ cx, 0.5, cz, sx, 1.0, sz }.draw(ColorF{ zc.r, zc.g, zc.b, 0.3 }.removeSRGBCurve());
	}

	if (m_mode == EditMode::TerrainEdit && m_cursorGroundPos)
	{
		Cylinder{ *m_cursorGroundPos + Vec3{0, -1, 0},
		          *m_cursorGroundPos + Vec3{0, 2, 0},
		          static_cast<double>(m_terrainBrushRadius) }
			.draw(ColorF{ 0.9, 0.6, 0.2, 0.25 }.removeSRGBCurve());
	}

	if (m_mode == EditMode::SandboxEdit)
	{
		const Vec2 cur2D = m_cursorGroundPos
			? Vec2{ m_cursorGroundPos->x, m_cursorGroundPos->z } : Vec2{ 0, 0 };

		for (const auto& edge : m_network.edges())
		{
			if (edge.id < 0) continue;
			const RoadNode* nA = m_network.getNode(edge.nodeA);
			const RoadNode* nB = m_network.getNode(edge.nodeB);
			if (!nA || !nB) continue;

			// 制御点の描画ラムダ
			const auto drawCtrlPoint = [&](Vec3 nodePos, Vec3 cp, bool isDragging) {
				const bool hov = m_cursorGroundPos &&
					Vec2{ cp.x, cp.z }.distanceFrom(cur2D) < 18.0f;
				const ColorF col = isDragging
					? ColorF{ 1.0, 0.5, 0.0, 1.0 }
					: (hov ? ColorF{ 1.0, 1.0, 0.3, 0.9 }
					       : ColorF{ 0.2, 0.9, 0.4, 0.7 });
				Line3D{ nodePos + Vec3{0,2,0}, cp + Vec3{0,2,0} }
					.draw(ColorF{ 0.5, 0.5, 0.5, 0.5 }.removeSRGBCurve());
				Sphere{ cp + Vec3{0,2,0}, isDragging ? 6.0 : 4.0 }
					.draw(col.removeSRGBCurve());
			};

			const bool dragA = m_sandboxDragCtrl &&
			    m_sandboxDragCtrl->edgeId == edge.id && m_sandboxDragCtrl->isControlPointA;
			const bool dragB = m_sandboxDragCtrl &&
			    m_sandboxDragCtrl->edgeId == edge.id && !m_sandboxDragCtrl->isControlPointA;
			drawCtrlPoint(nA->position, edge.ctrlA, dragA);
			drawCtrlPoint(nB->position, edge.ctrlB, dragB);
		}

		for (const auto& node : m_network.nodes())
		{
			if (node.id < 0) continue;
			const bool dragging = m_sandboxDragNode && (*m_sandboxDragNode == node.id);
			const bool hovered  = m_cursorGroundPos &&
			    Vec2{ node.position.x, node.position.z }.distanceFrom(cur2D) < 20.0f;
			const ColorF col = dragging
			    ? ColorF{ 1.0, 0.4, 0.1, 0.95 }
			    : (hovered ? ColorF{ 1.0, 1.0, 0.2, 0.9 }
			               : ColorF{ 0.3, 0.8, 1.0, 0.7 });
			Sphere{ node.position + Vec3{0, 2, 0}, dragging ? 7.0 : 5.0 }
				.draw(col.removeSRGBCurve());
		}
	}
}

// =============================================================================
// 2D UI 描画
// =============================================================================

void GameScene::render2DUI()
{
	StartScreenControls::drawLayerButton(
		Scene::Size(), m_underground, FontAsset(Asset::CJK14), m_frameRateGraph.visible);
	Stopwatch sw{ StartImmediately::Yes };
	auto lap = [&](double& out) { out = sw.msF(); sw.restart(); };

	if (!m_underground)
	{
		m_placeNameRenderer.render(m_districts, m_camera, m_world, m_uiRenderer.panelBounds());
	}
	lap(m_renderTimings.uiPlaceNames);

	m_routeSignRenderer.render(m_network, m_camera);
	if(m_camera.mode()==CameraMode::Overview && m_cursorGroundPos && !m_commandPalette.visible
		&& !m_showPauseMenu && !m_panelManager.blocksMouseInput() && !m_uiRenderer.isMouseOnHud())
	{
		if(m_locationIndexDirty) { m_locationIndex.rebuild(m_network);m_locationIndexDirty=false; }
		LocationTooltip::Content content;double nearest=Math::Inf;const Vec2 point{m_cursorGroundPos->x,m_cursorGroundPos->z};
		for(const auto& town:m_districts)
		{
			const double distance=town.center.distanceFromSq(point);
			if(distance<nearest) { nearest=distance;content.place=SettlementNames::name(town);content.reading=SettlementNames::reading(town); }
		}
		const auto hit=m_locationIndex.find(m_network,*m_cursorGroundPos,Clamp(m_camera.distance()*.008,12.0,80.0),Math::Inf,false);
		if(hit.edgeId)
		{
			const auto* edge=m_network.getEdge(*hit.edgeId);
			for(int id:edge->routeIds)
			{
				const auto* route=m_network.getRoute(id);if(!route) { continue; }
				if(content.road.isEmpty() || route->kind==RoadRouteKind::Named) { content.road=route->name; }
				if(route->kind==RoadRouteKind::NationalRoute) { content.nationalNumber=route->number; }
			}
			if(content.road.isEmpty()) { content.road=GeneratedStreet::isAzemichi(*edge) ? U"畦道" : edge->farmAccess ? U"農道" : edge->roadType==RoadType::Arterial ? U"幹線道路" : U"生活道路"; }
		}
		const double bottomInset=m_frameRateGraph.visible ? Scene::Height()-m_frameRateGraph.bounds(Scene::Size()).y+12 : 12;
		LocationTooltip::draw(Scene::Size(),content,FontAsset(Asset::CJK14),TextureAsset(Asset::NationalRoadSign),bottomInset);
		if(getData().playtest && m_playtestFrame%60==0) { DBG_LOG(U"[LocationHover] world={} place={} road={}"_fmt(point,content.place,content.road)); }
	}

	lap(m_renderTimings.uiRouteSigns);

	const Stopwatch housingTimer{StartImmediately::Yes};
	m_housingCapacity.update(m_world, m_housingCapacity.initialized() ? 32 : WORLD_CHUNKS*WORLD_CHUNKS);
	if (m_hudStatsRefreshCountdown <= 0)
	{
		m_hudStats = buildCityHudStats(m_economy, m_network, m_housingCapacity.capacity(), m_vehicleManager,
		                               m_eventSystem, m_notifications);
		DBG_LOG(U"[HudStats] updateMs={:.2f} housing={}"_fmt(housingTimer.msF(),m_housingCapacity.capacity()));
		m_hudStatsRefreshCountdown = kHudStatsRefreshFrames;
	}
	--m_hudStatsRefreshCountdown;

	m_renderTimings.hudStats = housingTimer.msF();
	const Stopwatch hudTimer{StartImmediately::Yes};
	m_uiRenderer.render(m_clock, m_vehicleManager.vehicleCount(), modeString(), m_economy, m_hudStats, m_camera.mode() == CameraMode::FirstPerson, m_driving.active());
	if (m_driving.active())
	{
		DrivingHud::draw(FontAsset(Asset::CJK14),Scene::Size(),{m_driving.vehicle().speed,m_driving.steering(),m_driving.distance(),
			m_driving.speedLimit(),m_clock.speed==TimeSpeed::Paused,m_driving.blocked()});
	}
	m_renderTimings.hudDraw = hudTimer.msF();
	lap(m_renderTimings.uiRenderer);

	// ミニマップ（小）をパネルより先に描画 → パネルが上に重なる

	m_minimapRenderer.setSmallBounds(m_uiRenderer.minimapBounds());
	m_minimapRenderer.render(m_camera, m_districts);
	lap(m_renderTimings.uiMinimap);

	// Modal controls own every pointer click; background inspectors must not process it.
	if (m_showPauseMenu)
	{
		lap(m_renderTimings.uiPanels);
		return;
	}

	// 選択中エッジの 3D 編集ハンドル（パネルより後ろに描画）
	renderEdgeHandles();
	renderLandParcelEditHandles();
	lap(m_renderTimings.uiEdgeHandles);

	if (m_mode == EditMode::RoadPlan && m_panelManager.isVisible(U"draw_template"))
	{
		const auto& points = m_draftRoadPlan.draggedPoint ? m_draftRoadPlan.dragPoints : m_draftRoadPlan.editor.points();
		const Font font=FontAsset(Asset::Panel14);
		for (size_t index=0; index<points.size(); ++index)
		{
			const Vec3 projected=m_camera.camera3D().worldToScreenPoint(points[index]+Vec3{0,1,0});
			if (projected.z <= 0 || projected.z >= 1) { continue; }
			const Vec2 position=projected.xy();
			const ColorF color=index==0 ? ColorF{.3,1,.6} : index+1==points.size() ? ColorF{1,.8,.3} : ColorF{.3,.85,1};
			Circle{position,7}.draw(ColorF{.05,.1,.15}).drawFrame(2,color);
			if (index==0 || index+1==points.size()) { font(index==0 ? U"始点" : U"終点").draw(position+Vec2{11,-8},color); }
		}
	}
	if (m_mode == EditMode::RoadPlan && m_roadPlanCursor && m_panelManager.isVisible(U"draw_template"))
	{
		const Font font=FontAsset(Asset::Panel14);
		const auto& points = m_draftRoadPlan.editor.points();
		const bool dragging = m_draftRoadPlan.draggedPoint.has_value();
		const bool snapped = m_roadPlanCursor->connected;
		String label = dragging ? U"離して位置を確定" : points.isEmpty() ? U"始点をクリック" : U"終点をクリック";
		if (!dragging && !points.isEmpty())
		{
			if (points.size() >= 2) { label = U"終点を延長"; }
			const Vec3 delta = m_roadPlanCursor->position - points.back();
			const double run = delta.xz().length();
			label += U"  {:.0f} m"_fmt(run);
			if (run >= RoadPlanDraft::kMinimumSegment) { label += U"  {:+.1f}%"_fmt(100.0 * delta.y / run); }
		}
		const String detail = snapped ? (m_roadPlanCursor->node ? U"交差点・端点に吸着" : U"道路の途中に吸着")
			: U"高さ {:+.0f} m   PgUp / PgDn"_fmt(m_drawElevation);
		const double width=Max(font(label).region().w,font(detail).region().w)+16;
		const Vec2 position{Clamp(Cursor::PosF().x+20,8.0,Max(8.0,Scene::Width()-width-8)),Clamp(Cursor::PosF().y+22,8.0,Max(8.0,Scene::Height()-60.0))};
		RectF{position,width,48}.draw(ColorF{0.06,0.09,0.12,0.95});
		font(label).draw(position+Vec2{8,4},snapped ? ColorF{0.5,1.0,0.65} : ColorF{0.95});
		font(detail).draw(position+Vec2{8,25},ColorF{0.7});
	}

	if (m_mode != EditMode::TrainDraw && m_panelManager.isVisible(U"rail_profile"))
	{
		m_panelManager.hide(U"rail_profile");
	}

	// パネル（ミニマップより上）— zOrder 昇順で背景+コンテンツを描画
	for (const auto& panelId : m_panelManager.sortedPanelIds())
	{
		m_panelManager.drawBackground(panelId);

		if (panelId == U"name_list")         { drawNameListPanel(); }
		else if (panelId == U"edge_info")    { drawEdgePanel(); }
		else if (panelId == U"rail_profile")
		{
			if (auto area = m_panelManager.beginContent(panelId))
			{
				const auto& railFont = FontAsset(Asset::Panel14);
				const int speed = m_railProfile.bed == RailBed::Pavement ? 40 : 80;
				railFont(U"新設区間   幅員 {:.1f} m    {} km/h"_fmt(
					2 * TransportCrossSection::halfWidth(m_railProfile), speed)).draw(8, 5, ColorF{.81,.94,.98});
				const auto choice = RoadPlanToolbar::drawRailOptions(railFont, RoadPlanToolbar::kRailWidth, m_railProfile);
				if (RoadPlanToolbar::selectRail(choice, m_railProfile) && m_draftRoadPlan.preset >= 4)
				{
					m_draftRoadPlan.preset = RoadPlanToolbar::railPreset(m_railProfile);
				}
			}
		}
		else if (panelId == U"draw_template")
		{
			if (m_mode == EditMode::RoadPlan) drawRoadPlanPanel();
			else                              drawDrawTemplatePanel();
		}
		else if (panelId == U"node_info")    { drawNodePanel(); }
		else if (panelId == U"signal_edit")  { drawSignalEditPanel(); }
		else if (panelId == U"guide_sign_edit") { drawGuideSignEditPanel(); }
		else if (panelId == U"guide_sign_editor") { drawGuideSignEditorPanel(); }
		else if (panelId == U"vehicle_info") { drawVehiclePanel(); }
		else if (panelId == U"rail_info")
		{
			drawRailInfoPanel();
		}
		else if (panelId == U"building_info"){ drawBuildingPanel(); }
		else if (panelId == U"land_info") { drawLandParcelPanel(); }
		else if (panelId == U"zone_palette") { drawZonePalette(); }
		else if (panelId == U"rail_timetable") { drawRailTimetable(); }
		else if (panelId == U"route_info")   { drawRoutePanel(); }

	}

	m_commandPalette.draw(Scene::Size(),FontAsset(Asset::CJK14));
	lap(m_renderTimings.uiPanels);
}

/// @brief Draw editable parcel vertices and insertion points over the world.
void GameScene::renderLandParcelEditHandles()
{
	if (!m_landParcelEditing || !m_selectedLandParcel) { return; }
	const Chunk* chunk=m_world.getChunk(m_selectedLandParcel->chunkCoord);
	if (!chunk) { return; }
	const LandPatch* patch=nullptr;
	for (const LandPatch& candidate:chunk->landPatches)
	{
		if (candidate.id==m_selectedLandParcel->id) { patch=&candidate; break; }
	}
	if (!patch) { return; }
	const auto screenPoint=[&](Vec2 point)
	{
		return m_camera.camera3D().worldToScreenPoint(Vec3{point.x,
			m_world.sampleHeight(static_cast<float>(point.x),static_cast<float>(point.y))+.2,point.y});
	};
	for (size_t index=0;index<patch->polygon.size();++index)
	{
		const Vec3 a=screenPoint(patch->polygon[index]);
		const Vec3 b=screenPoint(patch->polygon[(index+1)%patch->polygon.size()]);
		if (a.z>0 && a.z<1 && b.z>0 && b.z<1)
		{
			Line{a.xy(),b.xy()}.draw(2.0,ColorF{1,.75,.15});
			Circle{(a.xy()+b.xy())*.5,5}.draw(ColorF{.15,.75,1}).drawFrame(1,Palette::Black);
		}
		if (a.z>0 && a.z<1)
		{
			Circle{a.xy(),8}.draw(index==static_cast<size_t>(m_landParcelDragVertex)
				? ColorF{1,.45,.2} : ColorF{1,.85,.25}).drawFrame(2,Palette::Black);
		}
	}
}

// =============================================================================
// 3D エッジ編集ハンドル描画
// =============================================================================

namespace
{
	/// @brief Part 種別→基本色（GameScene_Panels.cpp 側と同じ対応）
	ColorF handlePartColor(RoadPartType type)
	{
		switch (type)
		{
		case RoadPartType::Roadbed:   return ColorF{0.45, 0.45, 0.48};
		case RoadPartType::Shoulder:  return ColorF{0.55, 0.53, 0.48};
		case RoadPartType::Median:    return ColorF{0.65, 0.75, 0.45};
		case RoadPartType::Sidewalk:  return ColorF{0.80, 0.78, 0.75};
		case RoadPartType::Gutter:    return ColorF{0.40, 0.40, 0.42};
		case RoadPartType::Guardrail: return ColorF{0.75, 0.75, 0.75};
		case RoadPartType::Wall:      return ColorF{0.65, 0.62, 0.58};
		case RoadPartType::Curb:      return ColorF{0.70, 0.68, 0.64};
		case RoadPartType::Slope:     return ColorF{0.60, 0.72, 0.50};
		case RoadPartType::BikeLane:  return ColorF{0.50, 0.65, 0.75};
		default:                      return ColorF{0.5};
		}
	}

	/// @brief 道路端 A/B / L/R 向けのティント（A=暖色赤、B=寒色緑、L=明、R=暗）
	ColorF sideTint(bool atA, bool isRight)
	{
		const ColorF base = atA ? ColorF{1.0, 0.55, 0.45} : ColorF{0.45, 1.0, 0.55};
		return isRight ? (base * 0.7 + ColorF{0.15}) : base;
	}
}

void GameScene::renderEdgeHandles()
{
	if (m_selection.kind != SelectionKind::Edge) return;
	const RoadEdge* edge = m_network.getEdge(m_selection.id);
	if (!edge) return;
	const auto bezOpt = m_network.getBezier(edge->id);
	if (!bezOpt) return;
	const CubicBezier& bez = *bezOpt;
	const auto& cam = m_camera.camera3D();
	const Vec2 cur = Cursor::PosF();
	constexpr double kR = 7.0;
	static const Font& tipFontRef = FontAsset(Asset::Panel14);

	enum class Shape { Circle, Square };
	auto drawHandle = [&](Vec3 wp, ColorF baseCol, StringView tip, bool active, Shape shape)
	{
		const Vec2 sp = cam.worldToScreenPoint(wp).xy();
		const bool hover = (sp.distanceFrom(cur) <= kR + 2.0);
		const ColorF col = (active || hover) ? ColorF{1.0, 1.0, 0.4} : baseCol;
		if (shape == Shape::Circle)
		{
			Circle{ sp, kR }.draw(col).drawFrame(1.5, ColorF{0.1});
		}
		else
		{
			// 幅（サイズ変更）ハンドルは四角
			RectF{ sp.x - kR, sp.y - kR, kR * 2, kR * 2 }.draw(col).drawFrame(1.5, ColorF{0.1});
		}
		if (hover)
		{
			Cursor::RequestStyle(CursorStyle::Hand);
			PanelWidget::tipFont = &tipFontRef;
			PanelWidget::tipText = String{ tip };
			PanelWidget::tipPos  = Vec2{ sp.x + 10, sp.y + 10 };
			PanelWidget::tipActive = true;
			PanelWidget::flushTooltip();
		}
	};

	// Cutoff A/B（移動＝円）
	drawHandle(bez.positionAt(edge->cutoffA), sideTint(true, false),
		U"A端カットオフ {:.1f}m / ドラッグで調整"_fmt(edge->cutoffA),
		m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::CutoffA, Shape::Circle);
	{
		const float sB = Max(0.0f, bez.totalLength - edge->cutoffB);
		drawHandle(bez.positionAt(sB), sideTint(false, false),
			U"B端カットオフ {:.1f}m / ドラッグで調整"_fmt(edge->cutoffB),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::CutoffB, Shape::Circle);
	}

	// Part と Lane は排他表示。Lane が選択されていれば Lane のみ、それ以外で Part が選択されていれば Part のみ
	const int partIdxSel = EdgeSectionState::selectedPart;
	const int laneIdxSel = EdgeSectionState::selectedLane;
	const bool showLane = (laneIdxSel >= 0 && laneIdxSel < static_cast<int>(edge->lanes.size()));
	const bool showPart = (!showLane) && (partIdxSel >= 0 && partIdxSel < static_cast<int>(edge->parts.size()));

	// Part: 中央=円（一律移動）, 左右=四角（A/B 両端一律）, 四隅=四角（個別）
	if (showPart)
	{
		const float sA   = edge->cutoffA;
		const float sB   = Max(0.0f, bez.totalLength - edge->cutoffB);
		const float sMid = (sA + sB) * 0.5f;
		const Vec3 pA    = bez.positionAt(sA);
		const Vec3 pB    = bez.positionAt(sB);
		const Vec3 pM    = bez.positionAt(sMid);
		const Vec3 rA    = tangentToRight(bez.tangentAt(sA));
		const Vec3 rB    = tangentToRight(bez.tangentAt(sB));
		const Vec3 rM    = tangentToRight(bez.tangentAt(sMid));

		const int i = partIdxSel;
		const auto& p = edge->parts[i];
		const ColorF pc = handlePartColor(p.type);

		// 一律操作ハンドル（代表中央/左/右）
		drawHandle(pM + rM * ((p.offsetL() + p.offsetR()) * 0.5f), pc,
			U"部品[{}] 一律移動 (代表 {:.2f}m)"_fmt(i, p.offsetL()),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::PartCenter && m_edgeHandleDrag.idx == i,
			Shape::Circle);
		drawHandle(pM + rM * p.offsetL(), pc * 0.85f,
			U"部品[{}] 左端（A/B 一律）"_fmt(i),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::PartLeft && m_edgeHandleDrag.idx == i,
			Shape::Square);
		drawHandle(pM + rM * p.offsetR(), pc * 0.85f,
			U"部品[{}] 右端（A/B 一律）"_fmt(i),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::PartRight && m_edgeHandleDrag.idx == i,
			Shape::Square);

		// 四隅ハンドル: A 側=暖色, B 側=寒色
		drawHandle(pA + rA * p.offsetA_L, sideTint(true,  false),
			U"部品[{}] A端左 {:.2f}m / 個別調整"_fmt(i, p.offsetA_L),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::PartAL && m_edgeHandleDrag.idx == i,
			Shape::Square);
		drawHandle(pA + rA * p.offsetA_R, sideTint(true,  true),
			U"部品[{}] A端右 {:.2f}m / 個別調整"_fmt(i, p.offsetA_R),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::PartAR && m_edgeHandleDrag.idx == i,
			Shape::Square);
		drawHandle(pB + rB * p.offsetB_L, sideTint(false, false),
			U"部品[{}] B端左 {:.2f}m / 個別調整"_fmt(i, p.offsetB_L),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::PartBL && m_edgeHandleDrag.idx == i,
			Shape::Square);
		drawHandle(pB + rB * p.offsetB_R, sideTint(false, true),
			U"部品[{}] B端右 {:.2f}m / 個別調整"_fmt(i, p.offsetB_R),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::PartBR && m_edgeHandleDrag.idx == i,
			Shape::Square);
	}

	// Lane: 中央=円(移動), L/R side=四角(両端幅), 四隅=四角(個別幅)
	if (showLane)
	{
		const auto& L = edge->lanes[laneIdxSel];
		const float sA = edge->cutoffA;
		const float sB = Max(0.0f, bez.totalLength - edge->cutoffB);
		const float sMid = (sA + sB) * 0.5f;
		const Vec3 pA = bez.positionAt(sA);
		const Vec3 pB = bez.positionAt(sB);
		const Vec3 pM = bez.positionAt(sMid);
		const Vec3 rA = tangentToRight(bez.tangentAt(sA));
		const Vec3 rB = tangentToRight(bez.tangentAt(sB));
		const Vec3 rM = tangentToRight(bez.tangentAt(sMid));

		// 中央（位置移動）
		const float midL = (L.offsetA_L + L.offsetB_L) * 0.5f;
		const float midR = (L.offsetA_R + L.offsetB_R) * 0.5f;
		drawHandle(pM + rM * ((midL + midR) * 0.5f), ColorF{0.9, 0.9, 1.0},
			U"車線位置 / ドラッグで左右移動"_fmt,
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::LaneCenter, Shape::Circle);
		// L/R side（両端同時幅）
		drawHandle(pM + rM * midL, ColorF{1.0, 0.85, 0.3},
			U"車線左端（両端同時） / ドラッグで幅変更"_fmt,
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::LaneLeftSide, Shape::Square);
		drawHandle(pM + rM * midR, ColorF{0.3, 0.85, 1.0},
			U"車線右端（両端同時） / ドラッグで幅変更"_fmt,
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::LaneRightSide, Shape::Square);

		// 四隅: A 側=暖色、B 側=寒色
		drawHandle(pA + rA * L.offsetA_L, sideTint(true,  false),
			U"A端左 {:.2f}m / ドラッグで幅変更"_fmt(L.offsetA_L),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::LaneAL, Shape::Square);
		drawHandle(pA + rA * L.offsetA_R, sideTint(true,  true),
			U"A端右 {:.2f}m / ドラッグで幅変更"_fmt(L.offsetA_R),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::LaneAR, Shape::Square);
		drawHandle(pB + rB * L.offsetB_L, sideTint(false, false),
			U"B端左 {:.2f}m / ドラッグで幅変更"_fmt(L.offsetB_L),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::LaneBL, Shape::Square);
		drawHandle(pB + rB * L.offsetB_R, sideTint(false, true),
			U"B端右 {:.2f}m / ドラッグで幅変更"_fmt(L.offsetB_R),
			m_edgeHandleDrag.kind == EdgeHandleDrag::Kind::LaneBR, Shape::Square);
	}
}
