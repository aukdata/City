#include "PedestrianRenderer.hpp"
#include "RailStructure.hpp"
#include "../gen/GenerationSettings.hpp"

namespace
{
/// @brief 閉じた箱を人体の部位として追加する。メッシュの生成は初回だけ。
void box(MeshData& mesh, Vec3 center, Vec3 size, double swing = 0)
{
	MeshData part;
	RailStructure::prism(part, {0, 0, -size.z * .5}, {0, 0, size.z * .5}, {1, 0, 0}, {1, 0, 0}, 0, size.x * .5,
		size.y * .5, -size.y * .5);
	for (auto& vertex : part.vertices)
	{
		const double y = vertex.pos.y, z = vertex.pos.z;
		vertex.pos =
			Float3{Vec3{vertex.pos.x, y * Cos(swing) - z * Sin(swing), y * Sin(swing) + z * Cos(swing)} + center};
		const double ny = vertex.normal.y, nz = vertex.normal.z;
		vertex.normal = Float3{vertex.normal.x, static_cast<float>(ny * Cos(swing) - nz * Sin(swing)),
			static_cast<float>(ny * Sin(swing) + nz * Cos(swing))};
	}
	BridgeStructure::append(mesh, part);
}
/// @brief 肩・腰・頭の断面を楕円でつなぐ。法線の異なる面と上下の蓋を一度だけ生成する。
void oval(MeshData& mesh,Vec3 center,Vec3 size,double lower=1.,double upper=1.,bool upright=false)
{
	const int steps=upright ? 24 : 8;
	const auto edge=[&](int i,double t)
	{
		const double phase=Math::TwoPi*i/steps;
		const double r=.5*Math::Lerp(lower,upper,t);
		const Vec3 q{size.x*r*Cos(phase),size.y*(t-.5),size.z*r*Sin(phase)};
		return center+(upright ? Vec3{q.x,-q.z,q.y} : q);
	};
	for (int i=0;i<steps;++i)
	{
		BridgeStructure::quad(mesh,edge(i,0),edge(i,1),edge(i+1,1),edge(i+1,0));
		if (i%2) { continue; }
		BridgeStructure::quad(mesh,edge(i,.0),edge(i+1,.0),edge(i+2,.0),center-(upright ? Vec3{0,0,size.y*.5} : Vec3{0,size.y*.5,0}));
		BridgeStructure::quad(mesh,edge(i,1.),center+(upright ? Vec3{0,0,size.y*.5} : Vec3{0,size.y*.5,0}),edge(i+2,1.),edge(i+1,1.));
	}
}

/// @brief 膝、肘で曲がる衣服。関節間の軸に沿って裾と袖口へ向けて絞り込む。
void limb(MeshData& mesh,Vec3 top,Vec3 end,double width,double cuff)
{
	const Vec3 axis=(top-end).normalized();
	const Vec3 forward=Vec3{0,-axis.z,axis.y}.normalized();
	const Vec3 side=axis.cross(forward);
	const auto first=mesh.vertices.size();
	const double length=top.distanceFrom(end);
	oval(mesh,{0,0,0},{width,length+.025,width*1.06},cuff,1.);
	const auto orient=[&](Float3 p){return side*p.x+axis*p.y+forward*p.z;};
	const Vec3 center=top.lerp(end,.5);
	for (size_t i=first;i<mesh.vertices.size();++i)
	{
		auto& v=mesh.vertices[i];
		v.pos=Float3{center+orient(v.pos)};
		v.normal=Float3{orient(v.normal)};
	}
}

/// @brief 赤帯の丸い停留所標識と、両面の時刻表・系統色。ポールと一体の共通メッシュを用いる。
void stopPost(MeshData& frame,MeshData& face,MeshData& accent)
{
	oval(frame,{0,.095,0},{.46,.19,.46},1.,.81);
	oval(frame,{0,1.12,0},{.068,2.06,.068});
	oval(accent,{0,2.28,0},{.68,.072,.68},1.,1.,true);
	oval(face,{0,2.28,0},{.59,.080,.59},1.,1.,true);
	box(frame,{0,1.32,0},{.47,.91,.095});
	for (const int side : {-1,1})
	{
		box(face,{0,1.32,side*.051},{.415,.85,.012});
		box(accent,{0,1.69,side*.060},{.414,.107,.011});
		for (int row=0;row<10;++row)
		{
			box(frame,{0,1.59-row*.067,side*.060},{.36,.013,.010});
		}
		box(accent,{0,2.16,side*.044},{.48,.09,.012});
		box(frame,{0,2.37,side*.044},{.35,.18,.012});
		box(face,{0,2.394,side*.053},{.29,.075,.010});
		for (double x : {-.112,.112}) { box(frame,{x,2.268,side*.048},{.07,.06,.014}); }
	}
}
Float4 tint(ColorF color)
{
	color = color.removeSRGBCurve();
	return {static_cast<float>(color.r), static_cast<float>(color.g), static_cast<float>(color.b), 1};
}
} // namespace
void PedestrianRenderer::prepare()
{
	if (m_ready)
	{
		return;
	}
	m_ready = true;
	for (size_t pose = 0; pose < m_near.size(); ++pose)
	{
		const bool idle=pose==kPoses+1;
		const double phase=idle ? 0. : pose*Math::TwoPi/kPoses;
		auto& shirt = m_near[pose][0].source.geometry;
		auto& skin = m_near[pose][1].source.geometry;
		auto& trousers = m_near[pose][2].source.geometry;
		// 胴の裾・腰・胸・肩と、顎・頬・髪を別の断面でつなぐ。
		oval(shirt,{0,.946,0},{.392,.183,.29},1.,.91);
		oval(shirt,{0,1.174,0},{.427,.276,.292},.84,1.);
		oval(shirt,{0,1.364,0},{.427,.108,.292},1.,.82);
		oval(shirt,{0,1.43,0},{.35,.052,.24},1.,.49);
		oval(skin,{0,1.476,0},{.129,.082,.138});
		oval(skin,{0,1.547,.023},{.197,.088,.202},.60,1.);
		oval(skin,{0,1.624,.018},{.207,.095,.221},.95,1.);
		oval(skin,{0,1.589,.125},{.033,.043,.036},1.,.46);
		oval(trousers,{0,1.689,0},{.228,.072,.249},1.,.91);
		oval(trousers,{0,1.744,0},{.208,.041,.226},1.,.49);
		oval(trousers,{0,1.625,-.061},{.205,.129,.15},.75,1.06);
		for (const int side : {-1,1})
		{
			oval(skin,{side*.102,1.59,-.006},{.028,.055,.042});
			box(trousers,{side*.043,1.618,.119},{.023,.012,.011});
		}
		// ベンチでは上体を腰掛けの高さまで下げ、膝を曲げて足先を地面に置く。
		const bool seated=pose==kPoses;
		if (seated)
		{
			for (auto* part : {&shirt,&skin,&trousers}) { part->translate(Float3{0,-.404f,0}); }
		}
		for (const int side : {-1, 1})
		{
			if (seated)
			{
				box(shirt,{side*.211,.764,.025},{.107,.285,.134},-.12);
				box(shirt,{side*.201,.611,.145},{.106,.274,.105},-1.24);
				box(skin,{side*.193,.558,.312},{.09,.09,.135});
				box(trousers,{side*.104,.49,.145},{.176,.175,.495});
				box(trousers,{side*.104,.266,.32},{.142,.404,.15});
				box(trousers,{side*.104,.062,.417},{.161,.12,.279});
				continue;
			}
			// 振り出す足だけを上げ、足首と股関節の距離から膝の前方への張り出しを求める。
			const double x=side*.098;
			const double step=side*Sin(phase),lift=idle ? 0. : Max(0.,side*Cos(phase));
			const Vec3 hip{x,.892,0},ankle{x,.087+lift*.106,.306*step};
			const Vec3 mid=hip.lerp(ankle,.5);
			const double bend=idle ? .008 : Sqrt(Max(.0,Square(.432)-.25*hip.distanceFromSq(ankle)));
			const Vec3 knee=mid+Vec3{0,ankle.z,hip.y-ankle.y}.normalized()*bend;
			limb(trousers,hip,knee,.178,.79);
			limb(trousers,knee,ankle,.142,.74);
			oval(trousers,ankle+Vec3{0,-.033,.06},{.136,.105,.263},1.,.83);
			const Vec3 shoulder{side*.20,1.353,.0};
			const Vec3 elbow{side*.23,1.065,-.102*step-.035};
			const Vec3 wrist{side*.248,.846+.044*Abs(step),-.186*step+.026};
			limb(shirt,shoulder,elbow,.133,.78);
			limb(shirt,elbow,wrist,.106,.78);
			oval(skin,wrist+Vec3{0,-.053,0},{.076,.12,.089},.76,1.);
		}
		for (auto& part : m_near[pose])
		{
			part.source.material.diffuse = ColorF{1};
		}
	}
	auto& bag=m_bag.source.geometry;
	oval(bag,{0,1.145,-.208},{.337,.397,.189},1.,.90);
	oval(bag,{0,1.085,-.294},{.27,.20,.094});
	for (const int side : {-1,1}) { box(bag,{side*.144,1.31,0},{.037,.205,.29}); }
	oval(m_coat.source.geometry,{0,.833,0},{.49,.47,.391},1.,.78);
	oval(m_bob.source.geometry,{0,1.555,-.067},{.248,.249,.173},1.,.89);
	oval(m_bob.source.geometry,{0,1.69,-.018},{.245,.092,.257},1.,.72);
	auto& satchel=m_satchel.source.geometry;
	oval(satchel,{.242,.853,-.045},{.151,.247,.304},.87,1.);
	box(satchel,{.25,.873,.091},{.106,.037,.055});
	for (double z : {-.106,.067}) { box(satchel,{.23,1.164,z},{.037,.462,.034}); }
	// ワイシャツの襟と前立て。
	box(m_collar.source.geometry,{0,1.22,.146},{.046,.353,.025});
	for (const double side : {-1.,1.})
	{
		box(m_collar.source.geometry,{side*.063,1.407,.119},{.092,.066,.046});
	}
	stopPost(m_sign[0].source.geometry,m_sign[1].source.geometry,m_sign[2].source.geometry);
	for (auto* part : {&m_bag,&m_coat,&m_bob,&m_satchel,&m_collar,&m_sign[0],&m_sign[1],&m_sign[2]}) { part->source.material.diffuse=ColorF{1}; }
	// 遠景の群衆は三色の共通メッシュ。上着の裾で脚を分け、歩道のボラードと区別できるようにする。
	box(m_far[0].source.geometry,{0,1.15,0},{.43,.66,.26});
	for (const double side : {-1.,1.})
	{
		box(m_far[1].source.geometry,{side*.098,.42,side*.052},{.157,.84,.181},side*.12);
	}
	box(m_far[1].source.geometry,{0,1.675,-.016},{.212,.141,.225});
	box(m_far[2].source.geometry,{0,1.555,.018},{.184,.181,.19});
	for (auto& part : m_far) { part.source.material.diffuse=ColorF{1}; }
}
void PedestrianRenderer::render(
	const Array<Pedestrian>& people, double now, const BasicCamera3D& camera, const std::function<bool(Vec3)>& visible,const Array<PedestrianManager::BusSign>& signs,
	const Array<Pedestrian>& visitors)
{
	prepare();
	m_stats = {};
	for (auto& part : m_far) { part.batch.clear(); }
	for (auto* part : {&m_bag,&m_coat,&m_bob,&m_satchel,&m_collar}) { part->batch.clear(); }
	for (auto& part : m_sign) { part.batch.clear(); }
	for (auto& pose : m_near)
	{
		for (auto& part : pose)
		{
			part.batch.clear();
		}
	}
	const double maximum = GenerationSettings::get().pedestrians_drawDistance,
				 detail = GenerationSettings::get().pedestrians_detailedDrawDistance;
	const ViewFrustum frustum{camera, maximum};
	const Vec3 eye = camera.getEyePosition();
	for (const auto& sign : signs)
	{
		const Vec3 p=sign.point;
		if ((visible && !visible(p)) || !frustum.intersects(Sphere{p+Vec3{0,1.25,0},1.5})) { continue; }
		const Mat4x4 matrix=Mat4x4::RotateY(Atan2(sign.back.x,sign.back.z)).translated(
			static_cast<float>(p.x),static_cast<float>(p.y),static_cast<float>(p.z));
		m_sign[0].batch.append(m_sign[0].source,matrix,tint(ColorF{.24,.29,.32}));
		m_sign[1].batch.append(m_sign[1].source,matrix,tint(ColorF{.96,.96,.91}));
		m_sign[2].batch.append(m_sign[2].source,matrix,tint(ColorF{.86,.17,.115}));
	}
	const std::array<ColorF, 10> clothes{ColorF{.25, .42, .59}, ColorF{.76, .35, .26}, ColorF{.33, .52, .34},
		ColorF{.80, .70, .43}, ColorF{.39, .30, .48}, ColorF{.70, .73, .72}, ColorF{.17, .22, .27},
		ColorF{.50, .61, .64}, ColorF{.71, .51, .59}, ColorF{.49, .40, .28}};
	for (const auto* group : {&people,&visitors})
	for (const auto& person : *group)
	{
		if (person.state==PedestrianState::Resting && group==&visitors) { continue; }
		const bool walking = person.state == PedestrianState::Walking;
		const bool visiting=person.state==PedestrianState::Resting;
		const bool seated=visiting && person.visit.seatHeight>0;
		if (!walking && !visiting && person.state != PedestrianState::WaitingCar && person.state != PedestrianState::WaitingTrain &&
			person.state != PedestrianState::Planning && person.state != PedestrianState::WaitingBus)
		{
			continue;
		}
		Vec3 position = person.position;
		if (visible && !visible(position))
		{
			continue;
		}
		const double distance = position.distanceFromSq(eye);
		if (distance > maximum * maximum || !frustum.intersects(Sphere{position + Vec3{0, .9, 0}, 1.1}))
		{
			continue;
		}
		// 個体ごとの小さな横ずれだけを描画に加え、共通の移動経路は変えない。
		const Vec3 right{Cos(person.heading), 0, -Sin(person.heading)};
		if (walking) { position += right * ((person.id % 7 - 3) * .07); }
		else if (!visiting && person.state!=PedestrianState::WaitingTrain && person.state!=PedestrianState::WaitingBus)
		{
			position += Vec3{(person.id % 7 - 3) * .32, 0, ((person.id / 7) % 7 - 3) * .32};
		}
		const float scale = static_cast<float>(.868 + (person.id % 17) * .011);
		const float width=static_cast<float>(.91+((person.id/13)%11)*.019);
		const float height=seated && distance>detail*detail ? scale*.74f : scale;
		if (seated) { position.y+=person.visit.seatHeight-.398*scale; }
		const Mat4x4 transform = (Mat4x4::Scale(Float3{width,height,width}) * Mat4x4::RotateY(person.heading))
									 .translated(static_cast<float>(position.x), static_cast<float>(position.y),
										 static_cast<float>(position.z));
		const Float4 paint=tint(person.id%5<2 ? (person.id%2 ? ColorF{.208,.23,.27} : ColorF{.68,.67,.63})
			: clothes[person.id % clothes.size()]);
		const auto dark=tint(person.id%3 ? ColorF{.16,.17,.196} : ColorF{.285,.224,.189});
		++m_stats.submitted;
		if (distance > detail * detail)
		{
			m_far[0].batch.append(m_far[0].source,transform,paint);
			m_far[1].batch.append(m_far[1].source,transform,dark);
			m_far[2].batch.append(m_far[2].source,transform,tint(ColorF{.83,.64,.51}));
			continue;
		}
		++m_stats.detailed;
		const size_t pose = seated ? kPoses : walking ? static_cast<size_t>(now * person.speed * 6 + person.id) % kPoses : (kPoses+1);
		m_near[pose][0].batch.append(m_near[pose][0].source, transform, paint);
		m_near[pose][1].batch.append(m_near[pose][1].source, transform,
			tint(ColorF{.80 + (person.id % 5) * .018, .61 + (person.id % 3) * .035, .46 + (person.id % 4) * .025}));
		m_near[pose][2].batch.append(m_near[pose][2].source,transform,dark);
		const uint32 style=static_cast<uint32>(person.id)*2654435761u;
		if (!seated)
		{
			if ((style>>7)%7<2) { m_bag.batch.append(m_bag.source,transform,dark); }
			else if ((style>>9)%5==0) { m_satchel.batch.append(m_satchel.source,transform,tint(ColorF{.32,.214,.15})); }
			if ((style>>2)%4==1) { m_coat.batch.append(m_coat.source,transform,paint); }
			if ((style>>15)%4==0) { m_collar.batch.append(m_collar.source,transform,tint(ColorF{.84,.84,.78})); }
		}
		if ((style>>12)%3==0)
		{
			const auto hair=seated ? Mat4x4::Translate(0.f,-.404f,0.f)*transform : transform;
			m_bob.batch.append(m_bob.source,hair,dark);
		}
	}
	for (auto& pose : m_near)
	{
		for (auto& part : pose)
		{
			m_stats.triangles += part.batch.triangles();
			m_stats.drawCalls += part.batch.draw();
		}
	}
	for (auto* part : {&m_bag,&m_coat,&m_bob,&m_satchel,&m_collar,&m_sign[0],&m_sign[1],&m_sign[2]})
	{
		if (!part->batch.triangles()) { continue; }
		m_stats.triangles+=part->batch.triangles();
		m_stats.drawCalls+=part->batch.draw();
	}
	for (auto& part : m_far)
	{
		m_stats.triangles+=part.batch.triangles();
		m_stats.drawCalls+=part.batch.draw();
	}
}

void PedestrianRenderer::preload()
{
	prepare();
	VehicleInstanceBatch::preloadShaders();
	CrowdInstanceBatch::preloadShaders();
	for(auto& pose:m_near) for(auto& part:pose) { part.batch.append(part.source,Mat4x4::Identity());part.batch.clear(); }
	for (auto& part : m_far) { part.batch.append(part.source,Mat4x4::Identity()); part.batch.clear(); }
}
