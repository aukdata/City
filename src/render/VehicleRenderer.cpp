#include "VehicleRenderer.hpp"
#include "ShaderAsset.hpp"
#include "VehiclePaint.hpp"
#include "MeshGeometry.hpp"
#include "RoadRenderer.hpp"   // kLodDistSq

namespace
{
	/// @brief 車種ごとの描画属性（色とサイズを一元管理）
	struct VehicleVisual
	{
		ColorF color;
		Vec3   size;   ///< (width, height, length)
	};

	VehicleVisual getVehicleVisual(VehicleType type)
	{
		switch (type)
		{
		case VehicleType::PassengerCar: return { ColorF{ 0.8, 0.2, 0.2 }, { 1.8, 1.4, 4.5 } };
		case VehicleType::KeiCar:       return { ColorF{ 0.2, 0.6, 0.8 }, { 1.5, 1.6, 3.4 } };
		case VehicleType::Bus:          return { ColorF{ 0.9, 0.7, 0.1 }, { 2.5, 3.0, 12.0 } };
		case VehicleType::SmallTruck:   return { ColorF{ 0.5, 0.5, 0.4 }, { 2.0, 2.5, 7.0 } };
		case VehicleType::LargeTruck:   return { ColorF{ 0.5, 0.4, 0.3 }, { 2.5, 3.5, 10.0 } };
		case VehicleType::Emergency:    return { ColorF{ 1.0, 0.0, 0.0 }, { 2.0, 2.0, 5.0 } };
		default:                        return { ColorF{ 0.6, 0.6, 0.6 }, { 1.8, 1.5, 4.0 } };
		}
	}

	/// @brief 車体モデル原点から前後の灯具までの距離・取付高・左右間隔の半分 [m]。
	struct LampMount
	{
		float front,back,frontY,backY,side;
	};
	LampMount lampMount(const Vehicle& v)
	{
		switch (v.type)
		{
		case VehicleType::KeiCar: return {1.74f,1.74f,.74f,.83f,.57f};
		case VehicleType::Bus: return {5.30f,5.30f,.82f,.89f,.99f};
		case VehicleType::SmallTruck: return {3.04f,3.01f,.71f,.60f,.78f};
		case VehicleType::LargeTruck: return {6.0f,5.96f,.72f,.63f,1.02f};
		case VehicleType::Emergency:
			if (v.id&1) { return {3.30f,3.30f,.80f,.79f,.91f}; }
			[[fallthrough]];
		default: return {2.29f,2.30f,.71f,.81f,.70f};
		}
	}
	/// @brief 1組のレンズを前後・全車種で共有し、車体と同じ座標変換で傾ける。
	void appendLenses(VehicleInstanceBatch& lights,const Vehicle& v,const Mat4x4& pose)
	{
		static const ModelMeshSource lenses=[]
		{
			ModelMeshSource source;
			for (double side : {-1.,1.})
			{
				MeshGeometry::appendOrientedBox(source.geometry,{0.,0.,side},{.10f,.16f,.40f},0.f);
			}
			return source;
		}();
		const auto m=lampMount(v);
		const auto base=Mat4x4::Scale(Float3{1.f,1.f,m.side});
		lights.append(lenses,base.translated(m.front,m.frontY,0.f)*pose,{2.6f,2.5f,2.12f,1});
		const bool brake=v.speed<.8f;
		lights.append(lenses,base.translated(-m.back,m.backY,0.f)*pose,{brake ? 2.1f : .92f,.024f,.009f,1});
	}

	/// @brief OrientedBox 用のワールド変換 Quaternion（Z=前方）
	Quaternion boxWorldRotation(const Vehicle& v)
	{
		return Quaternion::RotateX(-v.pitch) * Quaternion::RotateY(v.heading);
	}
}

Mat4x4 VehicleRenderer::carModelWorldMatrix(const Vehicle& v)
{
	// car.obj: X=前方, Y=上, Z=横 → RotateZ で pitch, RotateY で yaw
	return (Mat4x4::RotateZ(v.pitch)
		* Mat4x4::RotateY(v.heading - static_cast<float>(Math::HalfPi)))
		.translated(
			static_cast<float>(v.position.x),
			static_cast<float>(v.position.y),
			static_cast<float>(v.position.z));
}

bool VehicleRenderer::usesCarModel(const Vehicle& v, bool isClose)
{
	return isClose && (v.type == VehicleType::PassengerCar || v.type == VehicleType::KeiCar
		|| v.type == VehicleType::Bus || v.type == VehicleType::Emergency
		|| v.type == VehicleType::SmallTruck || v.type == VehicleType::LargeTruck);
}

String VehicleRenderer::modelStem(const Vehicle& v)
{
	String stem = U"sedan";
	if (v.type == VehicleType::KeiCar)
	{
		stem = U"kei_wagon";
	}
	else if (v.type == VehicleType::Bus)
	{
		stem = U"city_bus";
	}
	else if (v.type == VehicleType::SmallTruck)
	{
		stem = U"delivery_truck";
	}
	else if (v.type == VehicleType::LargeTruck)
	{
		stem = U"cargo_truck";
	}
	else if (v.type == VehicleType::Emergency)
	{
		stem = ((v.id & 1) == 0) ? U"patrol_car" : U"fire_engine";
	}
	return stem;
}

Model& VehicleRenderer::ensureVehicleModel(const Vehicle& v, int level)
{
	const String stem = modelStem(v);
	auto [it, inserted] = m_vehicleModels.try_emplace(stem, U"assets/vehicles/{}.obj"_fmt(stem));
	return it->second.at(level);
}

void VehicleRenderer::prepareHeadlights(const Array<Vehicle>& vehicles, Float4 night)
{
	m_lightsOn=night.z>0;
	if (!m_lightsOn) { return; }
	// 道路メッシュへ投影。地上と高架が重なる時にも車体と同じ高さだけを照らす。
	constexpr int cells=64, slots=4;
	const Vec2 origin{night.x+256.,night.y+256.};
	Image grid{Size{cells*slots*2,cells},Color{0,0,0,0}};
	for (const auto& v : vehicles)
	{
		if (v.state==VehicleState::Parking || !usesCarModel(v,true)) { continue; }
		const Vec2 local=v.position.xz()-origin;
		if (local.x< -24. || local.y< -24. || local.x>cells*8+24. || local.y>cells*8+24.) { continue; }
		const auto m=lampMount(v);
		const Vec2 aim{Sin(v.heading),Cos(v.heading)};
		const Vec2 nose=local+aim*(m.front*Cos(v.pitch)-m.frontY*Sin(v.pitch));
		const double height=v.position.y+m.front*Sin(v.pitch)+m.frontY*Cos(v.pitch);
		const int y=Clamp(static_cast<int>(Round(height*16))+1024,0,65535);
		const int x=static_cast<int>(Floor(nose.x/8)),z=static_cast<int>(Floor(nose.y/8));
		const auto encode=[](double value) { return static_cast<uint8>(128+Round(Clamp(value,-127.,127.))); };
		const Color direction{encode(aim.x*127),encode(aim.y*127),encode(Tan(v.pitch)*256),255};
		for (int j=Max(0,z-2);j<=Min(cells-1,z+2);++j)
		for (int i=Max(0,x-2);i<=Min(cells-1,x+2);++i)
		{
			const Vec2 delta=nose-Vec2{i*8+4.,j*8+4.};
			const double depth=-delta.dot(aim);
			if (depth< -5.7 || depth>19.7 || Abs(delta.cross(aim))>9.8) { continue; }
			for (int slot=i*slots*2;slot<(i+1)*slots*2;slot+=2)
			{
				if (grid[j][slot+1].a) { continue; }
				grid[j][slot]=Color{encode(delta.x*6),encode(delta.y*6),static_cast<uint8>(y&255),static_cast<uint8>(y>>8)};
				grid[j][slot+1]=direction;
				break;
			}
		}
	}
	if (!m_headlights || !m_headlights.fill(grid)) { m_headlights=DynamicTexture{grid}; }
	Graphics3D::SetPSTexture(7,m_headlights);
}

void VehicleRenderer::render(const Array<Vehicle>& vehicles, Vec3 cameraPos, const BasicCamera3D* camera)
{
	m_drawCalls = m_submitted = 0;
	m_lenses.clear();
	for (auto& asset : m_farAssets) { for (auto& batch : asset.batches) { batch.clear(); } }
	Optional<ViewFrustum> frustum;
	if (camera) { frustum = ViewFrustum{*camera, 6000}; }
	constexpr double kClose = 100, kMedium = 350, kMaximum = 5000;
	for (const auto& vehicle : vehicles)
	{
		const double distanceSq = vehicle.position.distanceFromSq(cameraPos);
		if (distanceSq > kMaximum * kMaximum) { continue; }
		if (frustum && !frustum->intersects(Sphere{vehicle.position + Vec3{0,2,0}, 8})) { continue; }
		++m_submitted;
		if (m_lightsOn && distanceSq<Square(1100.) && vehicle.state!=VehicleState::Parking && usesCarModel(vehicle,true))
		{
			appendLenses(m_lenses,vehicle,carModelWorldMatrix(vehicle));
		}
		const int level = distanceSq < kClose * kClose ? 0 : (distanceSq < kMedium * kMedium ? 1 : 2);
		if (level < 2 || !usesCarModel(vehicle, true)) { drawVehicle(vehicle, level); continue; }
		const size_t index = vehicle.type == VehicleType::Emergency ? (vehicle.id & 1 ? 8 : 7) : static_cast<size_t>(vehicle.type);
		auto& asset = m_farAssets[index];
		if (asset.parts.isEmpty())
		{
			const auto path = modelLodPath(U"assets/vehicles/{}.obj"_fmt(modelStem(vehicle)), 2);
			asset.parts = loadModelMeshSource(path, ensureVehicleModel(vehicle, 2));
			asset.batches.resize(asset.parts.size());
		}
		const auto transform = carModelWorldMatrix(vehicle);
		for (size_t part=0;part<asset.parts.size();++part)
		{
			Float4 tint{1,1,1,1};
			if ((vehicle.type==VehicleType::PassengerCar || vehicle.type==VehicleType::KeiCar) && asset.parts[part].material.name.starts_with(U"body"))
			{
				const auto paint=VehiclePaint::color(vehicle);const auto base=asset.parts[part].material.diffuse;
				tint=Float4{static_cast<float>(paint.r/Max(.001,base.r)),static_cast<float>(paint.g/Max(.001,base.g)),static_cast<float>(paint.b/Max(.001,base.b)),1};
			}
			asset.batches[part].append(asset.parts[part],transform,tint);
		}
	}
	for (auto& asset : m_farAssets)
	{
		for (auto& batch : asset.batches)
		{
			if (batch.triangles() == 0) { continue; }
			m_drawCalls += batch.draw();
		}
	}
	if (m_lenses.triangles())
	{
		static const PixelShader lens=ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl",U"VehicleLamp_PS");
		if (lens) { m_drawCalls+=m_lenses.draw(lens); }
	}
}

void VehicleRenderer::renderShadowCasters(const Array<Vehicle>& vehicles, Vec3 focus, double radius)
{
	for (const Vehicle& vehicle : vehicles)
	{
		const Vec2 delta{ vehicle.position.x - focus.x, vehicle.position.z - focus.z };
		if (delta.lengthSq() <= radius * radius)
		{
			drawVehicleSilhouette(vehicle, focus, ColorF{ 1 });
		}
	}
}

void VehicleRenderer::drawVehicleSilhouette(const Vehicle& v, Vec3 cameraPos, const ColorF& color)
{
	// シルエット描画でも通常描画と同じ LOD 判定を使い、選択アウトラインの見え方を揃える。
	const int level = v.position.distanceFromSq(cameraPos) < 100 * 100 ? 0 : 1;

	if (usesCarModel(v, true))
	{
		Model& model = ensureVehicleModel(v, level);
		const Transformer3D transform{ carModelWorldMatrix(v) };
		for (const auto& obj : model.objects())
		{
			for (const auto& part : obj.parts)
				part.mesh.draw(color);
		}
		return;
	}

	const auto vis = getVehicleVisual(v.type);
	const Vec3 center = v.position + Vec3{ 0, vis.size.y / 2, 0 };
	OrientedBox{ center, vis.size, boxWorldRotation(v) }.draw(color);
}

void VehicleRenderer::drawVehicle(const Vehicle& v, int level)
{
	// 対応車種は近距離で詳細モデルを描画し、遠景では既存の簡易表示を使う。
	if (usesCarModel(v, true))
	{
		Model& model = ensureVehicleModel(v, level);
		const auto& materials = model.materials();
		Optional<ScopedCustomShader3D> paintScope;
		if (v.type==VehicleType::PassengerCar || v.type==VehicleType::KeiCar)
		{
			static const PixelShader shader{ShaderAsset::pixel(U"shaders/hlsl/city_forward.hlsl", U"VehiclePaint_PS")};
			m_paint->color=VehiclePaint::color(v).toFloat4();
			Graphics3D::SetPSConstantBuffer(5,m_paint);paintScope.emplace(shader);
		}
		for (const auto& obj : model.objects())
		{
			const Transformer3D transform{ carModelWorldMatrix(v) };
			obj.draw(materials);
			m_drawCalls += obj.parts.size();
		}
		return;
	}

	const auto vis = getVehicleVisual(v.type);
	const Vec3 center = v.position + Vec3{ 0, vis.size.y / 2, 0 };
	// OrientedBox: Z=前方 → RotateX(-pitch) で傾斜, RotateY で yaw
	OrientedBox{ center, vis.size, boxWorldRotation(v) }.draw(vis.color.removeSRGBCurve());
	++m_drawCalls;
}

void VehicleRenderer::preload()
{
	VehicleInstanceBatch::preloadShaders();
	for(int index=0;index<9;++index)
	{
		Vehicle vehicle;vehicle.type=index>=7 ? VehicleType::Emergency : static_cast<VehicleType>(index);vehicle.id=index==8 ? 1 : 0;
		if(!usesCarModel(vehicle,true)) { continue; }
		for(int level=0;level<3;++level)
		{
			const auto& model=ensureVehicleModel(vehicle,level);
			for(const auto& material:model.materials()) { if(!material.diffuseTextureName.isEmpty()) { (void)TextureAsset{material.diffuseTextureName}.size(); } }
		}
		auto& asset=m_farAssets[index];
		if(asset.parts.isEmpty()) { asset.parts=loadModelMeshSource(modelLodPath(U"assets/vehicles/{}.obj"_fmt(modelStem(vehicle)),2),ensureVehicleModel(vehicle,2));asset.batches.resize(asset.parts.size()); }
		for(size_t part=0;part<asset.parts.size();++part) { asset.batches[part].append(asset.parts[part],Mat4x4::Identity());asset.batches[part].clear(); }
	}
}
