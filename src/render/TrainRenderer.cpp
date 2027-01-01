#include "TrainRenderer.hpp"
#include "../railway/TrainConsist.hpp"
#include "BridgeStructure.hpp"
#include "RailStructure.hpp"
#include "ShaderAsset.hpp"
#include "../debug/DebugLog.hpp"
#include <Siv3D/Profiler.hpp>

namespace
{
	constexpr float kTrackWidth    = 1.067f;   // 軌間 [m]（狭軌）
	constexpr float kRailHalfW     = 0.07f;    // レール底部の半幅 [m]
	constexpr float kRailHeadHalfW = .0325f;   // 頭部の半幅。軌間は左右の頭部の内側で測る。
	constexpr float kRailOffset    = kTrackWidth * .5f + kRailHeadHalfW;
	constexpr float kSleeperY      = 0.10f;    // 枕木天面の高さ [m]
	constexpr float kSleeperHalfL  = 1.f;    // PCまくらぎの半長 [m]
	constexpr float kSleeperHalfW  = .105f;  // 上面の半幅（進行方向）[m]
	constexpr int   kSegments      = 50;

	/// @brief Track_PS と共通。負の V の整数部に状態・木材・枕木ごとの濃淡を格納する。
	float trackTag(const Lane& lane, uint32 variation = 0)
	{
		constexpr int kVariations = 8;
		const int style = 2 * static_cast<int>(lane.railCondition) + (lane.sleeper == SleeperMaterial::Timber ? 1 : 0);
		return static_cast<float>(style * kVariations + variation % kVariations);
	}

	/// @brief 位置に固定した枕木ごとのばらつき。区間 ID や再構築の順序に依存しない。
	uint32 sleeperVariation(const Vec3& point)
	{
		const auto cell = [](double metres) { return static_cast<uint32>(static_cast<int32>(Floor(metres * 4))); };
		uint32 value = (cell(point.x) * 0x9e3779b9u) ^ (cell(point.z) * 0x85ebca6bu);
		value ^= value >> 16;
		value *= 0x7feb352du;
		return value ^ (value >> 15);
	}

	/// @brief U は横方向の実距離。V の小数部はレール頭部半幅、または枕木の奥行き方向。
	void addTrackQuad(MeshData& mesh, const Float3& leftA, const Float3& leftB,
		const Float3& rightA, const Float3& rightB, float halfWidth, float detail, float halfDepth = 0)
	{
		const uint32 base = static_cast<uint32>(mesh.vertices.size());
		const Float3 up{0,1,0};
		mesh.vertices << Vertex3D{leftA,up,{-halfWidth,-detail+halfDepth}} << Vertex3D{leftB,up,{-halfWidth,-detail-halfDepth}}
			<< Vertex3D{rightA,up,{halfWidth,-detail+halfDepth}} << Vertex3D{rightB,up,{halfWidth,-detail-halfDepth}};
		mesh.indices << TriangleIndex32{base,base+1,base+2} << TriangleIndex32{base+2,base+1,base+3};
	}

	/// @brief 線路の端からホームが何 m 続くか。分岐で打ち切り、隣の線路の駅を拾わない。
	double platformLength(const TrainNetwork& network,const TrackEdge& first,int at)
	{
		if (first.depotTrack) { return 0; }
		int previous=first.id;
		double left=RailwaySite::kPlatformLength;
		while (left>0)
		{
			const auto* node=network.getNode(at);
			if (!node) { break; }
			if (node->isPassengerStation()) { return left; }
			if (node->edgeIds.size()!=2) { break; }
			const auto* next=network.getEdge(node->edgeIds[0]==previous ? node->edgeIds[1] : node->edgeIds[0]);
			if (!next || next->depotTrack || next->length<.01f || next->id==first.id) { break; }
			left-=next->length;
			previous=next->id;
			at=next->nodeA==at ? next->nodeB : next->nodeA;
		}
		return 0;
	}

	/// @brief 高架の両外側に厚みを持つコンクリート高欄を立てる。ホームと分岐部を塞がない。
	void parapets(MeshData& mesh,const TrainNetwork& network,const TrackEdge& edge,const CubicBezier& bez,bool distant)
	{
		if (!edge.useElevation || edge.tunnel || edge.hasRoadLanes() || edge.depotTrack) { return; }
		const auto margin=[&](int at)
		{
			const auto* node=network.getNode(at);
			return Max(platformLength(network,edge,at),node && node->edgeIds.size()>2 ? 12. : 0.);
		};
		const double start=margin(edge.nodeA),end=bez.totalLength-margin(edge.nodeB);
		if (start+.1>=end) { return; }
		const double half=edge.totalWidth()*.5;
		const int count=Max(1,static_cast<int>(Ceil((end-start)/(distant ? 14. : 4.5))));
		const auto arc=[&](int i) { return static_cast<float>(Math::Lerp(start,end,static_cast<double>(i)/count)); };
		for (int i=0;i<count;++i)
		{
			const float a=arc(i),b=arc(i+1);
			const Vec3 p=bez.positionAt(a),q=bez.positionAt(b);
			const Vec3 r=tangentToRight(bez.tangentAt(a)),s=tangentToRight(bez.tangentAt(b));
			for (const double side : {-1.,1.})
			{
				RailStructure::prism(mesh,p,q,r,s,side*(half-.065),.125,1.23,-.39);
				if (distant) { continue; }
				RailStructure::prism(mesh,p,q,r,s,side*(half-.065),.164,1.30,1.23);
				RailStructure::prism(mesh,p,q,r,s,side*(half-.16),.29,.16,-.09);
				const Vec3 t=(q-p).normalized()*.11;
				RailStructure::prism(mesh,p,p+t,r,r,side*(half-.05),.17,1.23,.16);
			}
		}
	}

	/// @brief 電化区間の門形架線柱、吊架線、ハンガー、トロリ線。全体を線路ごとにバッチ化する。
	Mesh contactSystem(const TrainNetwork& network,const TrackEdge& edge,const CubicBezier& curve)
	{
		MeshData mesh;
		const Vec3 up{0,1,0};
		// 細い鋼材は四角断面で連結部に端を埋める。ハンガーのような短い部材にも同じ断面を使う。
		const auto beam=[&](Vec3 start,Vec3 end,double radius)
		{
			if (start.distanceFromSq(end)<1.e-6) { return; }
			const Vec3 axis=(end-start).normalized();
			const Vec3 x=(Abs(axis.y)<.97 ? up : Vec3{1,0,0}).cross(axis).normalized()*radius;
			const Vec3 y=axis.cross(x);
			const std::array<Vec3,4> corners{y-x,-y-x,x-y,x+y};
			for (size_t i=0;i<4;++i)
			{
				const Vec3 p=corners[i],q=corners[(i+1)%4];
				BridgeStructure::quad(mesh,start+p,start+q,end+q,end+p);
			}
		};
		const double length=curve.totalLength;
		const double fromA=platformLength(network,edge,edge.nodeA),fromB=platformLength(network,edge,edge.nodeB);
		const int spans=Max(1,static_cast<int>(Round(length/46.)));
		const Vec3 contact=up*(TransportCrossSection::railTop(edge)+5.1);
		const auto position=[&](double t) { return curve.positionAt(static_cast<float>(length*t)); };
		const auto right=[&](double t) { return tangentToRight(curve.tangentAt(static_cast<float>(length*t))); };
		for (int span=0;span<spans;++span)
		{
			const double mid=(span+.5)/spans;
			const Vec3 center=position(mid),across=right(mid);
			// 短い接続片や分岐の中央には柱を増設しない。ホーム上の柱は点字ブロックの外へ寄せる。
			const bool support=length>=18 && !edge.depotTrack
				&& network.infrastructure().levelCrossings.none([&](const LevelCrossing& gate)
				{
					return gate.rail==edge.id && Abs(length*mid-gate.railArc)<gate.halfWidth+2.;
				});
			if (support)
			{
				const bool platform=length*mid<fromA || length*(1.-mid)<fromB;
				const double half=platform ? edge.totalWidth()*.5+2.87 : edge.totalWidth()*.5-.16;
				for (const double side : {-1.,1.})
				{
					const Vec3 foot=center+across*(side*half);
					beam(foot-up*.12,foot+up*7.43,.118);
					beam(foot,foot+up*.52,.20);
					beam(foot+up*6.08,foot+up*7.13-across*(side*1.14),.058);
				}
				for (const double height : {7.08,7.42})
				{
					beam(center+up*height-across*(half+.18),center+up*height+across*(half+.18),.066);
				}
				const int braces=Max(4,static_cast<int>(Round(half*2/.64)));
				const auto joint=[&](int k){return center+up*(k%2 ? 7.42 : 7.08)+across*(half*(2.*k/braces-1));};
				for (int k=0;k<braces;++k) { beam(joint(k),joint(k+1),.026); }
			}
			// 支持点で吊架線を上げ、次の柱との中間ではたるませる。辺境界の端点は両側で一致させる。
			const int halfSteps=Max(1,static_cast<int>(Ceil(length/spans/10.)));
			for (const auto& lane : edge.lanes)
			{
				if (lane.type!=LaneType::Rail) { continue; }
				Vec3 lastWire{},lastCable{};
				for (int k=-halfSteps;k<=halfSteps;++k)
				{
					const double u=static_cast<double>(k)/halfSteps;
					const double t=mid+u*.5/spans;
					const Vec3 wire=position(t)+right(t)*TransportCrossSection::railCenter(edge,lane,static_cast<float>(t))+contact;
					const Vec3 cable=wire+up*(.68+.54*Square(1.-Abs(u)));
					if (k>-halfSteps)
					{
						beam(lastWire,wire,.021);
						beam(lastCable,cable,.017);
					}
					if (k<halfSteps && length/spans>10) { beam(wire,cable,.014); }
					if (k==0 && support)
					{
						beam(cable,wire-contact+up*7.1,.036);
						for (int disk=0;disk<4;++disk) { beam(cable+up*(.16+.10*disk),cable+up*(.21+.10*disk),.103); }
						const double side=TransportCrossSection::railCenter(edge,lane,static_cast<float>(t))<0 ? -1. : 1.;
						beam(wire,wire+across*(side*.91)+up*.21,.035);
						beam(wire+across*(side*.91)+up*.21,wire-contact+across*(side*.91)+up*7.1,.039);
					}
					lastWire=wire;
					lastCable=cable;
				}
			}
		}
		return mesh.indices.isEmpty() ? Mesh{} : Mesh{mesh};
	}
}

// ─────────────────────────────────────────────────────────────────────────────

MeshData TrainRenderer::trackGeometry(const TrackEdge& edge, const CubicBezier& bez, bool distant)
{
	// 線路 1 本をレール 2 本と枕木列へ分解し、静的メッシュとしてまとめて構築する。
	MeshData mesh;
	const int segments = distant ? Max(4, kSegments / 5) : kSegments;
	constexpr float kPitch = .65f;
	const bool embedded = edge.hasRoadLanes();
	const int sleepers = (distant || embedded) ? 0 : Max(1, static_cast<int>(Round(bez.totalLength / kPitch)));
	const size_t tracks = edge.lanes.count_if([](const Lane& lane) { return lane.type == LaneType::Rail; });
	const size_t quads = tracks * (segments * 2 + sleepers);
	mesh.vertices.reserve(quads * 4);
	mesh.indices.reserve(quads * 2);
	const float top = TransportCrossSection::railTop(edge);

	for (const auto& lane : edge.lanes)
	{
		if (lane.type != LaneType::Rail) { continue; }
		// ---- レール（左右 2本のリボン） ----
		for (int side = 0; side < 2; ++side)
		{
			const float sideSign = (side == 0) ? -1.0f : 1.0f;

			Array<Float3> edgeL, edgeR;
			edgeL.reserve(segments + 1);
			edgeR.reserve(segments + 1);

			for (int i = 0; i <= segments; ++i)
			{
				const float fraction = static_cast<float>(i) / segments;
				const float t = bez.tFromArcLength(bez.totalLength * fraction);
				const Vec3  pos    = bez.evaluate(t) + tangentToRight(bez.tangent(t)) * TransportCrossSection::railCenter(edge,lane,fraction);
				const Vec3  tan    = bez.tangent(t).normalized();
				const Vec3  right  = tangentToRight(tan);

				// レール中心（左右どちらか）
				const Vec3  center = pos + right * (sideSign * kRailOffset)
				                         + Vec3{ 0, top, 0 };

				edgeL << Float3{
					static_cast<float>((center - right * kRailHalfW).x),
					static_cast<float>((center - right * kRailHalfW).y),
					static_cast<float>((center - right * kRailHalfW).z) };
				edgeR << Float3{
					static_cast<float>((center + right * kRailHalfW).x),
					static_cast<float>((center + right * kRailHalfW).y),
					static_cast<float>((center + right * kRailHalfW).z) };
			}

			for (int i = 0; i < segments; ++i)
			{
				// 上面（CW = Siv3D 表面）: edgeL[i], edgeL[i+1], edgeR[i], edgeR[i+1]
				addTrackQuad(mesh,edgeL[i],edgeL[i+1],edgeR[i],edgeR[i+1],kRailHalfW,trackTag(lane)+kRailHeadHalfW);
			}
		}

		const bool timber = lane.sleeper == SleeperMaterial::Timber;
		const bool aged = lane.railCondition == RailCondition::Weathered;
		constexpr float kTimberHalfLength = 1.05f, kTimberHalfWidth = .115f;
		for (int si = 0; si < sleepers; ++si)
		{
			// 継ぎ目に半ピッチずつ空ける。レール中心・軌間は動かさず古い枕木にわずかなずれを付ける。
			const float fraction = (si + .5f) / sleepers;
			const float t = bez.tFromArcLength(bez.totalLength * fraction);
			const Vec3 tangent = bez.tangent(t).normalized();
			const Vec3 right = tangentToRight(tangent);
			const Vec3 center = bez.evaluate(t) + right * TransportCrossSection::railCenter(edge,lane,fraction);
			const uint32 variation = sleeperVariation(center);
			const float scatter = static_cast<float>((variation >> 3) & 255u) / 255.0f - .5f;
			const float halfLength = timber ? kTimberHalfLength + scatter * .04f : kSleeperHalfL;
			const float halfWidth = timber ? kTimberHalfWidth + scatter * .018f : kSleeperHalfW;
			const Vec3 base = center + Vec3{0, kSleeperY, 0} + tangent * (aged ? scatter * .056f : 0);
			const Vec3 side = right * halfLength + tangent * (aged ? scatter * .032f : 0);
			const Vec3 depth = tangent * halfWidth;
			addTrackQuad(mesh, Float3{base-side-depth}, Float3{base-side+depth},
				Float3{base+side-depth}, Float3{base+side+depth}, halfLength, trackTag(lane, variation) + .5f, halfWidth);
		}
	}

	return mesh;
}

Mesh TrainRenderer::buildTrackMesh(const TrainNetwork& network,const TrackEdge& edge, const CubicBezier& bez, bool distant)
{
	MeshData mesh=trackGeometry(edge,bez,distant);
	parapets(mesh,network,edge,bez,distant);
	return Mesh{mesh};
}

// ─────────────────────────────────────────────────────────────────────────────

namespace
{
	/// @brief 道路の両端に警報機と遮断機を置き、非常ボタンの正面を進入側へ向ける。
	void drawLevelCrossing(const LevelCrossing& gate, const World& world)
	{
		const Vec3 up{0,1,0};
		const ColorF black{.025}, yellow{1.,.63,.015}, red{.95,.015,.005};
		const auto deckYaw = Quaternion::RotateY(Math::Atan2(gate.along.x,gate.along.z));
		const double width = gate.halfWidth*2.;
		OrientedBox{gate.center+up*.07,Vec3{width,.16,.88},deckYaw}.draw(ColorF{.135});
		for (double side : {-1.,1.})
		{
			const Vec3 front = gate.along*side, across = tangentToRight(front);
			OrientedBox{gate.center+front*1.56+up*.07,Vec3{width,.16,1.76},deckYaw}.draw(ColorF{.135});
			const auto slope = Quaternion::RotateX(side*Math::Atan2(.14,2.6))*deckYaw;
			OrientedBox{gate.center+front*3.74+up*.04,Vec3{width,.08,2.61},slope}.draw(ColorF{.105});
			OrientedBox{gate.center+front*5.4+up*.025,Vec3{width-.8,.025,.28},deckYaw}.draw(ColorF{.85});
			const auto yaw = Quaternion::RotateY(Math::Atan2(front.x,front.z));
			Vec3 base = gate.center+front*4.3-across*(gate.halfWidth+.38);
			base.y = world.sampleHeight(static_cast<float>(base.x),static_cast<float>(base.z));
			const auto box = [&](Vec3 offset, Vec3 size, ColorF color)
			{
				OrientedBox{base+across*offset.x+up*offset.y+front*offset.z,size,yaw}.draw(color);
			};
			box({0,.12,0},{.54,.24,.55},ColorF{.4});
			for (int i=0;i<16;++i)
			{
				Cylinder{base+up*(.2*i),base+up*(.2*i+.2),.073}.draw(i%2 ? yellow : black);
			}
			for (double sign : {-1.,1.})
			{
				const Vec3 center = base+up*3.+front*(.09+.03*sign);
				const Vec3 bar = across*.5+up*(sign*.44);
				Cylinder{center-bar,center+bar,.086}.draw(yellow);
				Cylinder{center-bar*.76,center-bar*.48,.09}.draw(black);
				Cylinder{center+bar*.48,center+bar*.76,.09}.draw(black);
				const Vec3 lamp = base+up*2.31+across*(.2*sign);
				Cylinder{lamp,lamp+front*.24,.176}.draw(black);
				const bool flash = gate.closed() && ((static_cast<int>(Scene::Time()*2.5)%2==0)==(sign>0));
				Cylinder{lamp+front*.24,lamp+front*.265,.133}.draw(flash ? red : ColorF{.12,.006,.003});
			}
			box({0,1.18,.17},{.33,.46,.21},yellow);
			box({0,1.18,.28},{.26,.31,.025},black);
			Cylinder{base+up*1.18+front*.29,base+up*1.18+front*.35,.098}.draw(red);
			box({0,1.78,.14},{.54,.32,.055},red);
			constexpr int letters[]{7,4,7,1,7, 7,5,5,5,7, 7,4,7,1,7};
			for (int i=0;i<15;++i)
			for (int j=0;j<3;++j)
			{
				if (letters[i] & (4>>j)) { box({(5-i/5*4-j)*.041,1.78+(2-i%5)*.043,.173},{.042,.044,.012},ColorF{1.}); }
			}
			box({0,.66,-.41},{.46,.86,.44},ColorF{.35});
			const Vec3 hinge = base+up*.92-front*.43+across*.2;
			const double angle=(1.-gate.arm())*85_deg;
			const Vec3 boom=(across*Cos(angle)+up*Sin(angle))*(gate.halfWidth*2.+.24);
			const int sections=static_cast<int>(Ceil(boom.length()/.42));
			for (int i=0;i<sections;++i)
			{
				Cylinder{hinge+boom*(double(i)/sections),hinge+boom*(double(i+1)/sections),.055}.draw(i%2 ? black : yellow);
			}
		}
	}
}

void TrainRenderer::renderTracks(const TrainNetwork& network,const World& world,Vec3 eye,[[maybe_unused]] const RoadNetwork& roads)
{
	drawInfrastructure(network,world,eye,0);
	for (const auto& gate : roads.levelCrossings)
	{
		if (gate.center.distanceFromSq(eye)<Square(230.)) { drawLevelCrossing(gate,world); }
	}
	renderTrains(m_parkedTrains,network,eye);
}

void TrainRenderer::renderShadowCasters(const TrainNetwork& network,const World& world,Vec3 focus,double radius)
{
	drawInfrastructure(network,world,focus,radius);
}

void TrainRenderer::drawInfrastructure(const TrainNetwork& network,const World& world,Vec3 eye,double shadowRadius)
{
	const bool shadow=shadowRadius>0;
	const double trackRange=shadow ? shadowRadius+32 : 5000;
	const double stationRange=shadow ? shadowRadius+180 : 2500;
	m_stationTrees.clear();
	// 線路はエッジ単位でメッシュキャッシュし、未構築分だけ初回描画時に生成する。
	Profiler::EnableAssetCreationWarning(false);

	const ColorF railColor = ColorF{ 0.55, 0.55, 0.60 }.removeSRGBCurve();

	for (const auto& edge : network.edges())
	{
		if (!edge.isValid() || !edge.isRoadbedBuilt() || (edge.edgeState != EdgeState::Open && edge.edgeState != EdgeState::Existing)) continue;
		const Vec3 center=(network.getNode(edge.nodeA)->position+network.getNode(edge.nodeB)->position)*.5;
		if (Vec2{center.x-eye.x,center.z-eye.z}.length()>trackRange+edge.length*.5) { continue; }
		const auto bez = network.getBezier(edge.id);
		if (!bez) continue;

		// キャッシュになければ構築する
		const bool distant = center.distanceFromSq(eye) > Square(650.0 + edge.length * .5);
		auto& trackCache = distant ? m_distantTracks : m_trackMeshCache;
		if (!trackCache.contains(edge.id)) { trackCache.emplace(edge.id, buildTrackMesh(network,edge, *bez, distant)); }

		{
			Optional<ScopedCustomShader3D> track;
			if (!shadow && !distant && m_trackSurface) { track.emplace(m_trackSurface); }
			trackCache[edge.id].draw(railColor);
		}
		if (!distant && edge.electrified && !edge.tunnel && !edge.hasRoadLanes() && bez->totalLength>.01f)
		{
			if (!m_catenaries.contains(edge.id)) { m_catenaries.emplace(edge.id,contactSystem(network,edge,*bez)); }
			if (const auto& wires=m_catenaries[edge.id]) { wires.draw(ColorF{.36,.38,.37}.removeSRGBCurve()); }
		}
	}

	if (m_facilityEdgeCount != network.edges().size())
	{
		++m_geometryRevision;
		m_stations.clear(); m_depots.clear(); m_facilityEdgeCount = network.edges().size();
		m_parkedTrains = RailFacilities::parkedTrains(network);
	}
	for (const auto& node : network.nodes())
	{
		if (!node.isPassengerStation() || node.position.distanceFromSq(eye) > Square(stationRange)) { continue; }
		if (!m_stations.contains(node.id)) { m_stations.emplace(node.id,buildFacility(RailFacilities::station(network,world,node.id))); }
		drawFacility(m_stations[node.id],eye,node.position.distanceFromSq(eye),shadow);
	}
	for (const auto& depot : network.depots())
	{
		const auto* node = network.getNode(depot.throatNodeId);
		if (!node || node->position.distanceFromSq(eye) > Square(stationRange)) { continue; }
		if (!m_depots.contains(depot.stationNodeId)) { m_depots.emplace(depot.stationNodeId,buildFacility(RailFacilities::depot(network,world,depot))); }
		drawFacility(m_depots[depot.stationNodeId],eye,node->position.distanceFromSq(eye),shadow);
	}
	m_stationTrees.draw(m_foliageShader,shadow);
}

void TrainRenderer::renderTrains(const Array<Train>& trains, const TrainNetwork& network, Optional<Vec3> eye,
	const std::function<bool(Vec3)>& visible)
{
	for (const auto& train:trains)
	{
		if (train.currentEdge<0) { continue; }
		if (eye && train.position.distanceFromSq(*eye) > 6000 * 6000 && train.state != TrainState::OutOfService) { continue; }
		const auto profile=TrainConsist::profile(train.type);
		for (int car=0;car<profile.cars;++car)
		{
			const auto pose=TrainConsist::carPose(train,network,car);
			if (!pose || (visible && !visible(pose->position)))
			{
				continue;
			}
			const double distanceSq=eye ? pose->position.distanceFromSq(*eye) : 0;
			if (distanceSq>6000*6000) { continue; }
			const int level=distanceSq<180*180 ? 0 : (distanceSq<700*700 ? 1 : 2);
			Model& model=ensureModel(pose->model,level);
			const Transformer3D scope{pose->transform};
			for (const auto& object:model.objects()) { object.draw(model.materials()); }
		}
	}
}

void TrainRenderer::invalidateTrackCache(int edgeId)
{
	++m_geometryRevision;
	m_trackMeshCache.erase(edgeId);
	m_distantTracks.erase(edgeId);
	m_catenaries.erase(edgeId);
}

Model& TrainRenderer::ensureModel(const String& stem, int level)
{
	auto [it, inserted] = m_models.try_emplace(stem, U"assets/railway/{}.obj"_fmt(stem));
	return it->second.at(level);
}

void TrainRenderer::appendLamps(Array<Float4>& lamps) const
{
	for (const auto& [id,station] : m_stations) { lamps.append(station.lamps); }
}

TrainRenderer::FacilityDraw TrainRenderer::buildFacility(const RailFacilities::Geometry& geometry)
{
	FacilityDraw result;
	result.trees=geometry.trees;
	result.lamps=geometry.lamps;
	for (size_t material = 0; material < RailFacilities::Count; ++material)
	{
		if (!geometry.parts[material].indices.isEmpty())
		{
			result.parts[material] = Mesh{geometry.parts[material]};
			// 金網を簡略化すると不透明な板になるので、遠景では支柱・胴縁と基礎だけを残す。
			if (material==RailFacilities::FenceMesh || material==RailFacilities::ShopSign || material==RailFacilities::Interior) { continue; }
			const auto distant = simplifyMesh(geometry.parts[material], 1.2f);
			if (!distant.indices.isEmpty()) { result.distant[material] = Mesh{distant}; }
		}
	}
	for (const auto& sign : geometry.signs)
	{
		const Vec3 along = sign.along * (sign.width*.5), up{0,.4,0};
		MeshData board;
		const Vec3 offset=sign.along.cross(Vec3{0,-1,0})*.012;
		const Vec3 front=sign.center+offset, back=sign.center-offset;
		BridgeStructure::quad(board,front-along+up,front+along+up,front+along-up,front-along-up);
		BridgeStructure::quad(board,back+along+up,back-along+up,back-along-up,back+along-up);
		const std::array<Float2,4> uv={Float2{0,0},Float2{1,0},Float2{1,1},Float2{0,1}};
		for (size_t vertex = 0; vertex < board.vertices.size(); ++vertex) { board.vertices[vertex].tex=uv[vertex%4]; }
		result.signs << std::pair<Mesh,String>{Mesh{board},sign.text};
	}
	return result;
}
void TrainRenderer::drawFacility(const FacilityDraw& draw,Vec3 eye,double distanceSq,bool shadow)
{
	const bool distant=distanceSq>Square(500.);
	m_stationTrees.append(draw.trees,eye);
	for (size_t material = 0; material < RailFacilities::Count; ++material)
	{
		const auto& mesh = distant ? draw.distant[material] : draw.parts[material];
		if (mesh.isEmpty()) { continue; }
		if (shadow && (material==RailFacilities::Paving || material==RailFacilities::WhiteLine
			|| material==RailFacilities::Asphalt || material==RailFacilities::Tactile)) { continue; }
		const bool rooms=distanceSq<Square(185.) && m_interior && m_showcase;
		if (material==RailFacilities::Interior)
		{
			if (!shadow && rooms)
			{
				const ScopedCustomShader3D shader{m_interior};
				mesh.draw(ColorF{1});
			}
			continue;
		}
		if (material==RailFacilities::Showcase)
		{
			if (shadow) { continue; }
			if (rooms)
			{
				const ScopedRenderStates3D state{BlendState::Default2D,RasterizerState::SolidCullNone,DepthStencilState::DepthTest};
				const ScopedCustomShader3D shader{m_showcase};
				mesh.draw(ColorF{1});
			}
			else
			{
				const ScopedRenderStates3D state{RasterizerState::SolidCullNone};
				Optional<ScopedCustomShader3D> lit;
				if (m_illuminated) { lit.emplace(m_illuminated); }
				mesh.draw(RailFacilities::color(RailFacilities::Glass));
			}
			continue;
		}
		if (material==RailFacilities::ShopSign)
		{
			if (!shadow)
			{
				static const Texture signs{U"assets/buildings/commercial/sign_atlas.png",TextureDesc::MippedSRGB};
				const ScopedRenderStates3D twoSided{RasterizerState::SolidCullNone};
				Optional<ScopedCustomShader3D> lit;
				if (m_illuminated) { lit.emplace(m_illuminated); }
				mesh.draw(signs,ColorF{1});
			}
			continue;
		}
		Optional<ScopedCustomShader3D> shader;
		if (!shadow && (material==RailFacilities::Paving || material==RailFacilities::Concrete) && m_pavementShader) { shader.emplace(m_pavementShader); }
		if (!shadow && material==RailFacilities::Asphalt && m_stationAsphalt) { shader.emplace(m_stationAsphalt); }
		if (!shadow && material==RailFacilities::Greenery && m_foliageShader) { shader.emplace(m_foliageShader); }
		if (!shadow && (material==RailFacilities::Light || material==RailFacilities::Glass) && m_illuminated) { shader.emplace(m_illuminated); }
		mesh.draw(RailFacilities::color(material));
	}
	if (distant || shadow) { return; }
	const ScopedRenderStates3D twoSided{RasterizerState::SolidCullNone};
	Optional<ScopedCustomShader3D> lit;
	if (m_illuminated) { lit.emplace(m_illuminated); }
	for (const auto& [board,name] : draw.signs)
	{
		if (const auto texture=m_facilityTextures.find(name); texture!=m_facilityTextures.end()) { board.draw(Mat4x4::Identity(),texture->second); }
		else { m_pendingFacilityNames.insert(name); board.draw(ColorF{.92}); }
	}
}
void TrainRenderer::prepareFacilityTextures()
{
	if (m_pendingFacilityNames.empty()) { return; }
	Profiler::EnableAssetCreationWarning(false);
	const Font font{FontMethod::MSDF,72,Typeface::Bold};
	for (const auto& name : m_pendingFacilityNames)
	{
		RenderTexture texture{512,128,ColorF{.94,.95,.90},TextureFormat::R8G8B8A8_Unorm_SRGB,HasDepth::No,HasMipMap::Yes};
		{
			const ScopedRenderTarget2D target{texture};
			// MSDFの透明部は白地を残す。上書きすると一字ずつ黒い矩形になってしまう。
			const ScopedRenderStates2D blend{BlendState::Default2D};
			Rect{0,103,512,18}.draw(ColorF{.10,.44,.32});
			const double fontSize=Min(74.0,72.0*480/Max(1.0,font(name).region().w));
			font(name).draw(fontSize,Arg::center=Vec2{256,52},ColorF{.08,.13,.15});
			Graphics2D::Flush();
		}
		texture.generateMips(); m_facilityTextures.emplace(name,std::move(texture));
	}
	m_pendingFacilityNames.clear();
}

void TrainRenderer::drawTrainSilhouette(const Train& train, const TrainNetwork& network, Vec3 eye, const ColorF& color,
	const std::function<bool(Vec3)>& visible)
{
	for (int car=0;car<TrainConsist::profile(train.type).cars;++car)
	{
		const auto pose = TrainConsist::carPose(train, network, car);
		if (!pose || (visible && !visible(pose->position)))
		{
			continue;
		}
		const double distance=pose->position.distanceFromSq(eye);
		const int level=distance<180*180 ? 0 : (distance<700*700 ? 1 : 2);
		Model& model=ensureModel(pose->model,level);
		const Transformer3D scope{pose->transform};
		for (const auto& object:model.objects()) { for (const auto& part:object.parts) { part.mesh.draw(color); } }
	}
}

void TrainRenderer::preloadModels()
{
	m_illuminated=ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"Illuminated_PS");
	m_interior=ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"Interior_PS");
	m_showcase=ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"Showcase_PS");
	DBG_LOG(U"[StationShops] interior={} showcase={} signs={}"_fmt(
		static_cast<bool>(m_interior),static_cast<bool>(m_showcase),static_cast<bool>(m_illuminated)));
	m_trackSurface=ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"Track_PS");
	m_stationAsphalt=ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"StationAsphalt_PS");
	for(const auto stem:{U"regional_cab",U"regional_trailer",U"urban_cab",U"urban_trailer"}) for(int level=0;level<3;++level)
	{
		const auto& model=ensureModel(stem,level);
		for(const auto& material:model.materials()) { if(!material.diffuseTextureName.isEmpty()) { (void)TextureAsset{material.diffuseTextureName}.size(); } }
	}
}

void TrainRenderer::preloadGeometry(const TrainNetwork& network,const World& world)
{
	m_catenaries.clear();
	for(const auto& edge:network.edges())
	{
		if(!edge.isValid() || !edge.isRoadbedBuilt() || (edge.edgeState!=EdgeState::Open && edge.edgeState!=EdgeState::Existing)) { continue; }
		if(const auto curve=network.getBezier(edge.id)) { m_trackMeshCache[edge.id]=buildTrackMesh(network,edge,*curve,false);m_distantTracks[edge.id]=buildTrackMesh(network,edge,*curve,true); }
	}
	m_facilityEdgeCount=network.edges().size();m_parkedTrains=RailFacilities::parkedTrains(network);
	for(const auto& node:network.nodes()) { if(node.isPassengerStation()) { m_stations[node.id]=buildFacility(RailFacilities::station(network,world,node.id)); } }
	for(const auto& depot:network.depots()) { m_depots[depot.stationNodeId]=buildFacility(RailFacilities::depot(network,world,depot)); }
	for(const auto& [id,facility]:m_stations) { for(const auto& [board,name]:facility.signs) { m_pendingFacilityNames.insert(name); } }
	for(const auto& [id,facility]:m_depots) { for(const auto& [board,name]:facility.signs) { m_pendingFacilityNames.insert(name); } }
	preloadModels();
	prepareFacilityTextures();
}
