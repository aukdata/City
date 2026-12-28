#include "RoadRenderer.hpp"
#include "../road/LocationSigns.hpp"
#include "../road/SignArtwork.hpp"
#include "../road/RoadSign.hpp"
#include "../road/RoadGeometry.hpp"
#include "../road/RoadEnvironment.hpp"
#include "../asset/AssetRegistrar.hpp"
#include "MeshGeometry.hpp"

template<class Heights>
static bool signTransforms(const CubicBezier& bezier, const Heights& world,
	float arcLen, float lateralOffset, bool boardFacesTan,
	float boardOffsetX, float boardOffsetY, float boardOffsetZ,
	const RoadEdge& edge, Mat4x4& outPole, Mat4x4& outBoard, Vec3& outPoleTop)
{
	if (arcLen < 0.0f || arcLen > bezier.totalLength) { return false; }

	const Vec3 roadPos = bezier.positionAt(arcLen);
	if (RoadEnvironment::coveredAt(world,roadPos,edge.useElevation || edge.tunnel)) { return false; }
	const Vec3 rawTan  = bezier.tangentAt(arcLen);
	const Vec3 right   = tangentToRight(rawTan);

	const double anchorX = roadPos.x + right.x * static_cast<double>(lateralOffset);
	const double anchorZ = roadPos.z + right.z * static_cast<double>(lateralOffset);
	// 標識の接地 Y は Roadbed の高さに合わせる（路面リフト込み）
	// 高架: bezier Y / 非高架: 地形 Y
	const double baseY = edge.usesDesignHeight()
		? roadPos.y
		: static_cast<double>(world.sampleHeight(static_cast<float>(anchorX), static_cast<float>(anchorZ)));
	const double groundY = baseY + kRoadSurfaceLift;

	const Vec3   frontDir = boardFacesTan ? rawTan : -rawTan;
	const double dLen = Math::Sqrt(frontDir.x * frontDir.x + frontDir.z * frontDir.z);
	if (dLen < 1e-6) { return false; }
	const float yaw = static_cast<float>(Math::Atan2(frontDir.x / dLen, frontDir.z / dLen));

	// ポール: OBJ 実寸で配置（スケール無し）、yaw のみ適用
	outPole = Mat4x4::RotateY(yaw)
		* Mat4x4::Translate(Float3{
			static_cast<float>(anchorX),
			static_cast<float>(groundY),
			static_cast<float>(anchorZ) });

	// 看板: local (offsetX, offsetY, offsetZ) → world
	// 行ベクトル規約 (v' = v * M) で以下の順に適用:
	//   1) 支柱より手前（local -Z）へ板を出し、柱が文字を遮らないようにする
	//   2) RotateY(rotated) — yaw+π で local +Z を driver 反対方向（= -frontDir）に向け、
	//      看板正面（local -Z）が driver 方向を向くようにする
	//   3) anchor へ平行移動
	// 軸: X=driver から見た横方向, Y=垂直, Z=道路の長手方向（driver 逆向き）
	const float rotated = yaw + static_cast<float>(Math::Pi);
	outBoard = Mat4x4::Translate(Float3{ boardOffsetX, boardOffsetY, -boardOffsetZ })
		* Mat4x4::RotateY(rotated)
		* Mat4x4::Translate(Float3{
			static_cast<float>(anchorX),
			static_cast<float>(groundY),
			static_cast<float>(anchorZ) });
	outPoleTop = Vec3{ anchorX, groundY + boardOffsetY, anchorZ };
	return true;
}

namespace
{
	/// @brief 共通の柱を板の高さまで伸ばす。板の中心から 0.25m 上で終わらせ、板の裏に隠す。
	Mat4x4 stretchedPole(const Mat4x4& pole, float boardCenter)
	{
		return Mat4x4::Scale(Float3{ 1, (boardCenter + .25f) / RoadSign::kDefaultPoleHeight_m, 1 }) * pole;
	}

	constexpr float kGantryClearance = 5.2f;  ///< 門型標識の板の下端の路面からの高さ [m]（建築限界 4.5m に余裕）

	/// @brief 案内標識の板の中心（柱からの相対位置 [m]）と、共通の柱に掛ける変換。
	struct GuideMount { float x, y, z; Mat4x4 pole; };

	/// @brief 案内標識の取付位置。
	/// @details 片持ちは板の下端を設置基準の標準 5.0m に揃え、柱をその高さへ伸ばす。門型は梁に掛ける。
	///   柱は進行方向の左の路側に立つので、模型を半回転して腕を運転者から見て右（車道の上）へ出す。
	///   車間確認などの小さな板は車線の上へ張り出さないため、路側式の標準 1.8m を下端にする。
	GuideMount guideMount(const GuideSignPlacement& sign, const SizeF& size, const GuideSign::PoleMetadata& meta)
	{
		const float half = static_cast<float>(size.y) * .5f;
		if (sign.overhead) { return { 0, kGantryClearance + half + sign.lift, .35f, Mat4x4::Identity() }; }
		const bool small = size.x < 3.0 && size.y < 2.0;
		const float y = (small ? 1.8f : 5.0f) + half;
		const float across = small ? .3f : 1.0f;
		// 小さい板は柱に寄せ、板の端が柱のすぐ脇に来るようにする。
		const float x = Min(meta.offsetX, static_cast<float>(size.x) * .5f + .4f);
		return { small ? meta.offsetX * across : x, y, meta.offsetZ, Mat4x4::Scale(Float3{ across, y / meta.offsetY, 1 }) * Mat4x4::RotateY(Math::PiF) };
	}

	/// @brief 門型の柱と梁（トラス）をワールド座標で作る。柱は路側の外、梁は板の裏。
	template<class Heights>
	MeshData gantryMesh(const CubicBezier& bezier, const Heights& world, float arc, const RoadEdge& edge,
		float left, float right, float beamBottom, float beamTop)
	{
		MeshData mesh;
		if (arc < 0.0f || arc > bezier.totalLength || Abs(right - left) < 1.0f) { return mesh; }
		const Vec3 roadPos = bezier.positionAt(arc);
		const Vec3 side = tangentToRight(bezier.tangentAt(arc));
		const Vec2 across = Vec2{ side.x, side.z }.lengthSq() > 1e-12 ? Vec2{ side.x, side.z }.normalized() : Vec2{ 1, 0 };
		const float angle = static_cast<float>(Atan2(across.y, across.x));
		const auto groundAt = [&](const Vec3& p)
		{
			return (edge.usesDesignHeight() ? roadPos.y : static_cast<double>(world.sampleHeight(static_cast<float>(p.x), static_cast<float>(p.z)))) + kRoadSurfaceLift;
		};
		const double road = groundAt(roadPos);
		const auto at = [&](float lateral) { return Vec3{ roadPos.x + across.x * lateral, 0.0, roadPos.z + across.y * lateral }; };
		const double top = road + beamTop + .3;
		for (const float lateral : { left, right })
		{
			Vec3 base = at(lateral);
			const double ground = groundAt(base);
			base.y = (ground + top) * .5;
			MeshGeometry::appendOrientedBox(mesh, base, Float3{ .45f, static_cast<float>(top - ground), .45f }, angle);
		}
		const float span = Abs(right - left);
		const Vec3 middle = at((left + right) * .5f);
		// 上下の弦材と、3m ごとの束材。
		for (const double height : { road + beamBottom + .15, road + beamTop - .15 })
		{
			MeshGeometry::appendOrientedBox(mesh, Vec3{ middle.x, height, middle.z }, Float3{ span, .28f, .28f }, angle);
		}
		const int verticals = Max(1, static_cast<int>(span / 3.0f));
		for (int i = 0; i <= verticals; ++i)
		{
			const Vec3 p = at(Math::Lerp(left, right, i / static_cast<float>(verticals)));
			MeshGeometry::appendOrientedBox(mesh, Vec3{ p.x, road + (beamBottom + beamTop) * .5, p.z }, Float3{ .12f, static_cast<float>(beamTop - beamBottom), .12f }, angle);
		}
		return mesh;
	}
}

bool RoadRenderer::computeSignTransforms(const CubicBezier& bezier, const World& world,
	float arcLen, float lateralOffset, bool boardFacesTan,
	float boardOffsetX, float boardOffsetY, float boardOffsetZ,
	const RoadEdge& edge, Mat4x4& outPole, Mat4x4& outBoard, Vec3& outPoleTop)
{
	return signTransforms(bezier,world,arcLen,lateralOffset,boardFacesTan,boardOffsetX,boardOffsetY,boardOffsetZ,edge,outPole,outBoard,outPoleTop);
}

Array<RoadRenderer::SignDraw> RoadRenderer::buildEdgeSignMeshes(
	const RoadNetwork& network, int edgeId, const World& world) const
{
	const RoadEdge* edge = network.getEdge(edgeId);
	if (!edge || !edge->isRoadbedBuilt()) return {};
	const auto bez = network.getBezier(edgeId);
	if (!bez) return {};

	Array<SignDraw> batches;

	for (const auto& sp : edge->signs)
	{
		if (sp.type == RoadSignType::None) { continue; }

		const bool atA = (sp.nodeEndId == edge->nodeA);
		const bool atB = (sp.nodeEndId == edge->nodeB);
		if (!atA && !atB) { continue; }

		// 弧長位置: cutoff + arcOffset を内側方向に
		const float cutoff = atA ? edge->cutoffA : edge->cutoffB;
		const float arc = atA
			? (cutoff + sp.arcOffset)
			: (bez->totalLength - cutoff - sp.arcOffset);

		// 看板は driver に向ける: nodeA 側 → driver は B→A → 看板正面は +tan
		//                          nodeB 側 → driver は A→B → 看板正面は -tan
		const bool entering=sp.type==RoadSignType::NoEntry || sp.type==RoadSignType::OneWay;
		const bool boardFacesTan = entering ? !atA : atA;

		Mat4x4 poleMat, boardMat;
		Vec3   poleTop;
		const auto& meta = RoadSign::poleMetadata();
		if (!computeSignTransforms(*bez, world, arc, sp.lateralOffset, boardFacesTan,
		                           meta.offsetX, RoadSign::boardCenterHeight(sp.type,*edge), meta.offsetZ,
		                           *edge, poleMat, boardMat, poleTop))
		{
			continue;
		}

		SignDraw signDraw;
		signDraw.poleMat  = stretchedPole(poleMat, RoadSign::boardCenterHeight(sp.type,*edge));
		signDraw.boardMat = boardMat;
		signDraw.poleTop  = poleTop;
		signDraw.type     = sp.type;
		signDraw.auxNumber = sp.auxValue;
		batches << signDraw;
	}

	for (const auto& boundary:LocationSigns::boundaries(*bez,m_municipalityLookup))
	{
		const auto ext=RoadSign::roadbedExtentsOf(*edge);
		const auto& meta=RoadSign::poleMetadata();
		for (bool forward:{true,false})
		{
			if (!edge->lanes.any([&](const Lane& lane) { return lane.dir==(forward ? LaneDir::Forward : LaneDir::Backward); })) { continue; }
			SignDraw sign; sign.type=RoadSignType::Municipality; sign.label=forward ? boundary.after : boundary.before;
			const float lateral=forward ? ext.left-1.0f : ext.right+1.0f;
			if (computeSignTransforms(*bez,world,boundary.arc,lateral,!forward,meta.offsetX,RoadSign::boardCenterHeight(sign.type,*edge),meta.offsetZ,
				*edge,sign.poleMat,sign.boardMat,sign.poleTop))
			{ sign.poleMat=stretchedPole(sign.poleMat,RoadSign::boardCenterHeight(sign.type,*edge)); batches << sign; }
		}
	}
	return batches;
}

Array<RoadRenderer::SignDraw> RoadRenderer::buildSnapshotSigns(const DetailInput& input)
{
	const RoadEdge* edge=&input.edge;const CubicBezier* bez=&input.curve;const auto& world=input.heights;

	Array<SignDraw> batches;

	for (const auto& sp : edge->signs)
	{
		if (sp.type == RoadSignType::None) { continue; }

		const bool atA = (sp.nodeEndId == edge->nodeA);
		const bool atB = (sp.nodeEndId == edge->nodeB);
		if (!atA && !atB) { continue; }

		// 弧長位置: cutoff + arcOffset を内側方向に
		const float cutoff = atA ? edge->cutoffA : edge->cutoffB;
		const float arc = atA
			? (cutoff + sp.arcOffset)
			: (bez->totalLength - cutoff - sp.arcOffset);

		// 看板は driver に向ける: nodeA 側 → driver は B→A → 看板正面は +tan
		//                          nodeB 側 → driver は A→B → 看板正面は -tan
		const bool entering=sp.type==RoadSignType::NoEntry || sp.type==RoadSignType::OneWay;
		const bool boardFacesTan = entering ? !atA : atA;

		Mat4x4 poleMat, boardMat;
		Vec3   poleTop;
		const auto& meta = input.signMeta;
		if (!signTransforms(*bez, world, arc, sp.lateralOffset, boardFacesTan,
		                           meta.offsetX, RoadSign::boardCenterHeight(sp.type,*edge), meta.offsetZ,
		                           *edge, poleMat, boardMat, poleTop))
		{
			continue;
		}

		SignDraw signDraw;
		signDraw.poleMat  = stretchedPole(poleMat, RoadSign::boardCenterHeight(sp.type,*edge));
		signDraw.boardMat = boardMat;
		signDraw.poleTop  = poleTop;
		signDraw.type     = sp.type;
		signDraw.auxNumber = sp.auxValue;
		batches << signDraw;
	}

	for (const auto& boundary:input.boundaries)
	{
		const auto ext=RoadSign::roadbedExtentsOf(*edge);
		const auto& meta=input.signMeta;
		for (bool forward:{true,false})
		{
			if (!edge->lanes.any([&](const Lane& lane) { return lane.dir==(forward ? LaneDir::Forward : LaneDir::Backward); })) { continue; }
			SignDraw sign; sign.type=RoadSignType::Municipality; sign.label=forward ? boundary.after : boundary.before;
			const float lateral=forward ? ext.left-1.0f : ext.right+1.0f;
			if (signTransforms(*bez,world,boundary.arc,lateral,!forward,meta.offsetX,RoadSign::boardCenterHeight(sign.type,*edge),meta.offsetZ,
				*edge,sign.poleMat,sign.boardMat,sign.poleTop))
			{ sign.poleMat=stretchedPole(sign.poleMat,RoadSign::boardCenterHeight(sign.type,*edge)); batches << sign; }
		}
	}
	return batches;
}

Array<RoadRenderer::SignDraw> RoadRenderer::buildRouteSignDraws(
	const RoadRoute& route,const RoadNetwork& network,const World& world) const
{
	Array<SignDraw> out;
	Array<std::pair<int,float>> anchors=network.routeSignAnchors(route);
	if (anchors.isEmpty())
	{
		float interval=1000;
		for (int id:route.edgeIds)
		{
			const auto* edge=network.getEdge(id);
			if (!edge || !edge->isRoadbedBuilt()) { continue; }
			interval+=edge->length;
			if (interval>=1000 && edge->length>70) { anchors.emplace_back(id,edge->length*.5f); interval=0; }
		}
	}
	const auto& meta=RoadSign::poleMetadata();
	for (const auto& [id,arc]:anchors)
	{
		const auto curve=network.getBezier(id); const auto* edge=network.getEdge(id);
		if (!curve || !edge) { continue; }
		const auto ext=RoadSign::roadbedExtentsOf(*edge);
		for (bool forward:{true,false})
		{
			if (!edge->lanes.any([&](const Lane& lane) { return lane.dir==(forward ? LaneDir::Forward : LaneDir::Backward); })) { continue; }
			const auto add=[&](RoadSignType type,String label,float offset)
			{
				SignDraw sign;sign.type=type;sign.auxNumber=route.number;sign.label=std::move(label);
				const float margin=static_cast<float>(SignArtwork::boardSize(type).x*.5+.3);
				const float lateral=forward ? ext.left-margin : ext.right+margin;
				if (computeSignTransforms(*curve,world,Clamp(arc+offset,5.0f,curve->totalLength-5),lateral,!forward,
					meta.offsetX,RoadSign::boardCenterHeight(type,*edge),meta.offsetZ,*edge,sign.poleMat,sign.boardMat,sign.poleTop))
				{ sign.poleMat=stretchedPole(sign.poleMat,RoadSign::boardCenterHeight(type,*edge)); out << sign; }
			};
			const bool numbered=route.number>0 && (route.kind==RoadRouteKind::NationalRoute || route.kind==RoadRouteKind::PrefectureRoute);
			if (numbered) { add(route.kind==RoadRouteKind::NationalRoute ? RoadSignType::NationalRoute : RoadSignType::PrefectureRoute,U"",0); }
			if (!route.name.isEmpty()) { add(RoadSignType::RoadName,route.name,numbered ? 8.0f : 0.0f); }
		}
	}
	return out;
}

const Mesh* RoadRenderer::getSignBoardMesh(RoadSignType type)
{
	if (type == RoadSignType::None) { return nullptr; }
	const auto& vis = RoadSign::visualOf(type);

	const String key=vis.shapeObjPath.isEmpty() ? U"generated:{}"_fmt(static_cast<int>(type)) : String{vis.shapeObjPath};
	if (auto it = m_signBoardMeshes.find(key); it != m_signBoardMeshes.end())
	{
		return &it->second;
	}

	const MeshData md = RoadSign::CreateBoardMesh(type);
	if (md.vertices.isEmpty()) { return nullptr; }
	m_signBoardBacks.emplace(key,Mesh{RoadSign::CreateBoardBackingMesh(md)});
	return &m_signBoardMeshes.emplace(key, Mesh{ md }).first->second;
}

void RoadRenderer::drawSigns(const Array<SignDraw>& draws)
{
	if (draws.isEmpty()) { return; }

	if (!m_signPoleMesh) { m_signPoleMesh=Mesh{RoadSign::CreatePoleMesh(RoadSign::kDefaultPoleHeight_m)}; }

	// ポール
	for (const auto& signDraw : draws)
	{
		const double distance = signDraw.poleTop.distanceFromSq(Vec3{Graphics3D::GetEyePosition()});
		const int lod = distance < 80*80 ? 0 : (distance < 200*200 ? 1 : 2);
		if (lod > 0 && !m_signPoleLods[lod-1]) { m_signPoleLods[lod-1] = Mesh{RoadSign::CreatePoleMesh(RoadSign::kDefaultPoleHeight_m, lod)}; }
		const auto& mesh = lod == 0 ? m_signPoleMesh : m_signPoleLods[lod-1];
		if (mesh) { mesh->draw(signDraw.poleMat, RoadSign::kPoleColor.removeSRGBCurve()); }
	}

	// 裏板と縁は無地の金属。表面用テクスチャを共有しない。
	{
		const ScopedRenderStates3D states{ RasterizerState::SolidCullBack };
		for (const auto& signDraw : draws)
		{
			const Mesh* boardMesh = getSignBoardMesh(signDraw.type);
			if (!boardMesh) { continue; }
			const auto& visual=RoadSign::visualOf(signDraw.type);
			const String key=visual.shapeObjPath.isEmpty() ? U"generated:{}"_fmt(static_cast<int>(signDraw.type)) : String{visual.shapeObjPath};
			if (const auto found=m_signBoardBacks.find(key);found!=m_signBoardBacks.end()) { found->second.draw(signDraw.boardMat,ColorF{.55}.removeSRGBCurve()); }
		}
	}

	// 看板前面: テクスチャ（裏面ポリゴンをカリングして前面のみ表示）
	{
		const ScopedRenderStates3D states{ BlendState::Default2D, RasterizerState::SolidCullBack };
		for (const auto& signDraw : draws)
		{
			const Mesh* boardMesh = getSignBoardMesh(signDraw.type);
			if (!boardMesh) { continue; }

			const auto& vis = RoadSign::visualOf(signDraw.type);
			if (!vis.textureAssetName.isEmpty())
			{
				boardMesh->draw(signDraw.boardMat, TextureAsset(vis.textureAssetName));
				continue;
			}
			if (SignArtwork::dynamic(signDraw.type))
			{
				const String key=SignArtwork::textureKey(signDraw.type,signDraw.auxNumber,signDraw.label);
				if (auto found=m_signTextures.find(key);found!=m_signTextures.end()) { boardMesh->draw(signDraw.boardMat,found->second); }
				else { m_pendingSignTextures[key] = SignTextureContent{ signDraw.type, signDraw.auxNumber, signDraw.label }; }
			}
		}
	}
}

namespace
{
	/// @brief 国道標識を生成・描画する対象となる route かどうか
	bool isDrawableNamedRoute(const RoadRoute& route)
	{
		return route.id >= 0
			&& (!route.name.isEmpty() || route.number > 0);
	}
}

void RoadRenderer::prepareSignTextures()
{
	// 実際に画面へ出た看板だけを合成する。文字・番号・種別で共有する。
	for (const auto& [key, sign] : m_pendingSignTextures)
	{
		RenderTexture texture{ SignArtwork::textureSize(sign.type),
			ColorF{0, 0}, TextureFormat::R8G8B8A8_Unorm_SRGB, HasDepth::No, HasMipMap::Yes };
		{
			const ScopedRenderTarget2D target{ texture };
			const ScopedRenderStates2D blend{ BlendState::Opaque };
			SignArtwork::draw(sign.type, sign.auxNumber, FontAsset(Asset::CJK14), sign.label, true);
			Graphics2D::Flush();
		}
		texture.generateMips();
		m_signTextures.emplace(key, std::move(texture));
	}
	m_pendingSignTextures.clear();
}

void RoadRenderer::drawRouteSigns(const RoadNetwork& network, const World& world, Vec3 cameraPos)
{
	constexpr double kSignDistanceSquared = 800.0 * 800.0;
	for (const auto& route : network.routes())
	{
		if (!isDrawableNamedRoute(route)) { continue; }
		if (!m_routeSignCache.contains(route.id))
		{
			m_routeSignCache[route.id] = buildRouteSignDraws(route, network, world);
		}
		Array<SignDraw> visible;
		for (const auto& sign : m_routeSignCache[route.id])
		{
			if (sign.poleTop.distanceFromSq(cameraPos) < kSignDistanceSquared) { visible << sign; }
		}
		drawSigns(visible);
	}
}

// =============================================================================
// 案内標識（GuideSign）
// =============================================================================

namespace
{
	/// @brief GuideSignPlacement の内容からテクスチャキャッシュキーを計算
	uint64 guideSignTexKey(const GuideSignPlacement& g)
	{
		// FNV-1a 64bit
		uint64 h = 14695981039346656037ull;
		auto mix = [&](uint64 v) {
			h ^= v;
			h *= 1099511628211ull;
		};
		auto mixStr = [&](const String& s) {
			for (char32_t c : s) { mix(static_cast<uint64>(c)); }
			mix(0xff);  // 区切り
		};
		auto mixFloat = [&](float f) {
			mix(static_cast<uint64>(static_cast<int64>(f * 1000.0f + (f >= 0 ? 0.5f : -0.5f))));
		};
		mix(static_cast<uint64>(g.kind));
		mixFloat(g.widthOverride);
		mixFloat(g.heightOverride);
		mixFloat(static_cast<float>(g.bgColor.r));
		mixFloat(static_cast<float>(g.bgColor.g));
		mixFloat(static_cast<float>(g.bgColor.b));
		mixFloat(static_cast<float>(g.bgColor.a));
		mix(g.showReading ? 1 : 0);
		mix(static_cast<uint64>(g.elements.size()));
		for (const auto& el : g.elements)
		{
			mix(static_cast<uint64>(el.kind));
			mixFloat(el.posX);
			mixFloat(el.posY);
			mixFloat(el.scale);
			mixFloat(el.arrowAngle);
			mixFloat(el.arrowLength);
			mixFloat(el.value);
			mixFloat(el.boxW);
			mixFloat(el.boxH);
			mixFloat(el.align);
			for (const double channel : { el.ink.r, el.ink.g, el.ink.b, el.ink.a, el.fill.r, el.fill.g, el.fill.b, el.fill.a }) { mixFloat(static_cast<float>(channel)); }
			mixStr(el.text);
			mixStr(el.reading);
		}
		return h;
	}

}

namespace
{
	/// @brief 1基分の案内標識テクスチャを合成する
	/// @details SRGB format でサンプリング時に線形空間へ自動変換させる（ルート看板と色合いを合わせる）
	///   HasMipMap なし（Test 検証: HasMipMap::Yes だと描画内容がキャプチャ先に反映されない）
	RenderTexture buildGuideSignTexture(const GuideSignPlacement& g, const Font& fontJa, const Font& fontNum)
	{
		const auto   bs      = GuideSign::computeBoardSizeFor(g);
		const Size   texSize = GuideSign::guideSignTexSize(bs.width, bs.height);
		// SRGB フォーマットへの描画色は線形値として符号化される。標識の色は sRGB で持っているため、
		// 線形へ戻して渡す（戻さないと濃い青 (21,87,161) が水色 (94,193,230) に見える）。
		const ColorF bg      = GuideSign::resolveBgColor(g.bgColor).removeSRGBCurve();
		RenderTexture rt{ static_cast<uint32>(texSize.x), static_cast<uint32>(texSize.y), bg,
		                  TextureFormat::R8G8B8A8_Unorm_SRGB };
		{
			const ScopedRenderTarget2D target{ rt };
			const ScopedRenderStates2D blend{ BlendState::Default2D };
			GuideSign::renderContents(g, texSize, fontJa, fontNum, true);
			Graphics2D::Flush();
		}
		rt.generateMips();
		return rt;
	}
}

void RoadRenderer::prepareGuideSignTextures(const RoadNetwork& network)
{
	// 全テクスチャ準備済みなら即リターン（毎フレーム 5000 件を走査するコストを回避）
	if (m_guideSignTexAllReady) { return; }

	// 地名は太字で表示（現物に合わせる）
	const Font& fontJa  = FontAsset(Asset::CJK32Bold);
	const Font& fontNum = FontAsset(Asset::Arial24);
	if (!fontJa || !fontNum) { return; }

	int missCount = 0;

	for (const auto& g : network.guideSigns())
	{
		if (g.id < 0) { continue; }
		if (g.elements.isEmpty()) { continue; }

		// 板面内容のハッシュ単位でテクスチャ化し、同一内容の標識はエッジをまたいで共有する。
		const uint64 key = guideSignTexKey(g);
		if (m_guideSignTexCache.contains(key)) { continue; }
		++missCount;

		m_guideSignTexCache[key] = buildGuideSignTexture(g, fontJa, fontNum);
	}

	// キャッシュミスがなくなったら準備完了フラグをセット
	if (missCount == 0)
	{
		m_guideSignTexAllReady = true;
	}
}

Optional<RoadRenderer::GuideSignDraw> RoadRenderer::buildGuideSignDraw(
	const GuideSignPlacement& sign, const RoadNetwork& network, const World& world) const
{
	const auto* edge = network.getEdge(sign.parentEdgeId);
	if (!edge || !edge->isRoadbedBuilt()) { return none; }
	const auto curve = network.getBezier(sign.parentEdgeId);
	if (!curve) { return none; }
	const bool atA = sign.nodeEndId == edge->nodeA;
	if (!atA && sign.nodeEndId != edge->nodeB) { return none; }
	const float cutoff = atA ? edge->cutoffA : edge->cutoffB;
	const float arc = atA ? cutoff + sign.arcOffset : curve->totalLength - cutoff - sign.arcOffset;
	const auto& meta = GuideSign::poleMetadata();
	GuideSignDraw draw;
	const auto size = GuideSign::mountedBoardSize(sign, *edge);
	// 門型は板の中心を車線の上に置き、下端を建築限界より上へ。柱は板ごとの左右の位置に立てる。
	const GuideMount mount = guideMount(sign, SizeF{ size.width, size.height }, meta);
	if (!computeSignTransforms(*curve, world, arc, sign.lateralOffset, !atA,
		mount.x, mount.y, mount.z, *edge,
		draw.poleMat, draw.boardMat, draw.poleTop)) { return none; }
	draw.poleMat = mount.pole * draw.poleMat;
	draw.overhead = sign.overhead;
	if (sign.overhead)
	{
		// 柱の横位置は板の lateralOffset と同じくエッジの A→B 向きに対する左右。
		const MeshData gantry = gantryMesh(*curve, world, arc, *edge, sign.gantryLeft, sign.gantryRight,
			kGantryClearance - .3f, kGantryClearance + static_cast<float>(size.height) + .1f);
		if (!gantry.indices.isEmpty()) { draw.gantryMesh = Mesh{ gantry }; }
	}
	const MeshData mesh = GuideSign::CreateBoardMesh(size.width, size.height);
	if (!mesh.vertices.isEmpty()) { draw.boardMesh=Mesh{mesh};draw.backMesh=Mesh{RoadSign::CreateBoardBackingMesh(mesh)}; }
	draw.texKey = guideSignTexKey(sign);
	return draw;
}

Array<RoadRenderer::GuideSignMeshData> RoadRenderer::buildSnapshotGuides(const DetailInput& input)
{
	Array<GuideSignMeshData> draws;const auto* edge=&input.edge;const auto* curve=&input.curve;const auto& world=input.heights;
	for(const auto& sign:input.guides)
	{
		const bool atA = sign.nodeEndId == edge->nodeA;
		if (!atA && sign.nodeEndId != edge->nodeB) { continue; }
		const float cutoff = atA ? edge->cutoffA : edge->cutoffB;
		const float arc = atA ? cutoff + sign.arcOffset : curve->totalLength - cutoff - sign.arcOffset;
		const auto& meta = input.guideMeta;
		GuideSignMeshData draw;
		const auto size = GuideSign::mountedBoardSize(sign, *edge);
		const GuideMount mount = guideMount(sign, SizeF{ size.width, size.height }, meta);
		if (!signTransforms(*curve, world, arc, sign.lateralOffset, !atA,
			mount.x, mount.y, mount.z, *edge,
			draw.poleMat, draw.boardMat, draw.poleTop)) { continue; }
		draw.poleMat = mount.pole * draw.poleMat;
		draw.overhead = sign.overhead;
		if (sign.overhead)
		{
			draw.gantry = gantryMesh(*curve, world, arc, *edge, sign.gantryLeft, sign.gantryRight,
				kGantryClearance - .3f, kGantryClearance + static_cast<float>(size.height) + .1f);
		}
		const MeshData mesh = GuideSign::CreateBoardMesh(size.width, size.height);
		if (!mesh.vertices.isEmpty()) { draw.board=mesh;draw.back=RoadSign::CreateBoardBackingMesh(mesh); }
		draw.texKey = guideSignTexKey(sign);
		if(!draw.board.indices.isEmpty()) { draws << std::move(draw); }
	}
	return draws;
}

Array<RoadRenderer::GuideSignDraw> RoadRenderer::buildEdgeGuideSignDraws(
	const RoadNetwork& network, int edgeId, const World& world) const
{
	const auto* edge = network.getEdge(edgeId);
	if (!edge || !edge->isRoadbedBuilt()) { return {}; }
	Array<GuideSignDraw> draws;
	for (const auto& sign : network.guideSigns())
	{
		if (sign.id < 0 || sign.parentEdgeId != edgeId || sign.elements.isEmpty()) { continue; }
		if (auto draw = buildGuideSignDraw(sign, network, world); draw && !draw->boardMesh.isEmpty())
		{
			draws << std::move(*draw);
		}
	}
	return draws;
}

bool RoadRenderer::ensureGuidePoleMesh()
{
	if (!m_guidePoleMesh)
	{
		const MeshData mesh = GuideSign::CreatePoleMesh();
		if (!mesh.vertices.isEmpty()) { m_guidePoleMesh = Mesh{ mesh }; }
	}
	return m_guidePoleMesh.has_value();
}

const Texture* RoadRenderer::getGuideSignCachedTexture(const GuideSignPlacement& g) const
{
	const uint64 key = guideSignTexKey(g);
	if (auto it = m_guideSignTexCache.find(key); it != m_guideSignTexCache.end())
	{
		return &it->second;
	}
	return nullptr;
}

// =============================================================================
// 選択アウトライン用シルエット描画（書き込み先を差し替え、通常パスと同じメッシュ・変換で描画）
// =============================================================================

void RoadRenderer::drawGuideSignSilhouette(int signId, const RoadNetwork& network,
	const World& world, const ColorF& color)
{
	for (const auto& sign : network.guideSigns())
	{
		if (sign.id != signId) { continue; }
		const auto draw = buildGuideSignDraw(sign, network, world);
		if (!draw) { return; }
		const ScopedRenderStates3D states{ RasterizerState::SolidCullNone };
		if (draw->overhead) { if (!draw->gantryMesh.isEmpty()) { draw->gantryMesh.draw(color); } }
		else if (ensureGuidePoleMesh()) { m_guidePoleMesh->draw(draw->poleMat, color); }
		if (!draw->boardMesh.isEmpty()) { draw->boardMesh.draw(draw->boardMat, color); }
		return;
	}
}

void RoadRenderer::drawGuideSigns(const Array<GuideSignDraw>& draws)
{
	if (draws.isEmpty()) { return; }

	if (!ensureGuidePoleMesh()) { return; }

	// ポール
	{
		const ScopedRenderStates3D states{ RasterizerState::SolidCullNone };
		for (const auto& d : draws)
		{
			if (d.overhead)
			{
				if (!d.gantryMesh.isEmpty()) { d.gantryMesh.draw(RoadSign::kPoleColor.removeSRGBCurve()); }
				continue;
			}
			const Vec3 position{d.poleMat.transformPoint(Float3{0,0,0})};
			const double distance = position.distanceFromSq(Vec3{Graphics3D::GetEyePosition()});
			const int lod = distance < 120*120 ? 0 : (distance < 300*300 ? 1 : 2);
			if (lod > 0 && !m_guidePoleLods[lod-1]) { m_guidePoleLods[lod-1] = Mesh{GuideSign::CreatePoleMesh(lod)}; }
			const auto& mesh = lod == 0 ? m_guidePoleMesh : m_guidePoleLods[lod-1];
			mesh->draw(d.poleMat, RoadSign::kPoleColor.removeSRGBCurve());
		}
	}

	// 裏板と縁は無地の金属。表面用テクスチャを共有しない。
	{
		const ScopedRenderStates3D states{ RasterizerState::SolidCullBack };
		for (const auto& d : draws)
			d.backMesh.draw(d.boardMat, ColorF{ 0.55 }.removeSRGBCurve());
	}

	// 看板前面: テクスチャ（裏面ポリゴンをカリングして前面のみ表示）
	{
		const ScopedRenderStates3D states{ BlendState::Default2D, RasterizerState::SolidCullBack };
		for (const auto& d : draws)
		{
			if (auto itRt = m_guideSignTexCache.find(d.texKey); itRt != m_guideSignTexCache.end())
			{
				d.boardMesh.draw(d.boardMat, itRt->second);
			}
		}
	}
}

