#pragma once
#include <Siv3D.hpp>

/// @brief Deterministic branching trees with a separate low-cost distant crown.
namespace TreeGeometry
{
	struct Geometry { MeshData wood,leaves,distant; };
	/// @brief 全LODの枝葉と風の揺れを含む水平離隔。幹だけの判定にしない。
	inline double horizontalClearance(double width) { return width*.55+1.0; }
	inline bool clearOfCorridor(Vec2 position,double width,const Polygon& corridor)
	{
		return !Circle{position,horizontalClearance(width)}.intersects(corridor);
	}
	inline void append(MeshData& target,const MeshData& source)
	{
		const uint32 offset=static_cast<uint32>(target.vertices.size());
		target.vertices.append(source.vertices);
		for (const auto triangle : source.indices) { target.indices << TriangleIndex32{triangle.i0+offset,triangle.i1+offset,triangle.i2+offset}; }
	}
	inline void branch(MeshData& mesh,Vec3 start,Vec3 end,double radius)
	{
		const Vec3 direction=(end-start).normalized();
		const Vec3 side=(Abs(direction.y)<.98 ? Vec3{0,1,0} : Vec3{1,0,0}).cross(direction).normalized();
		const Vec3 other=direction.cross(side);
		const uint32 offset=static_cast<uint32>(mesh.vertices.size());
		for (int ring=0;ring<2;++ring) for (int i=0;i<6;++i)
		{
			const double angle=i*Math::TwoPi/6;
			const Vec3 normal=side*Cos(angle)+other*Sin(angle);
			mesh.vertices << Vertex3D{Float3{(ring ? end : start)+normal*radius*(ring ? .36 : 1.0)},Float3{normal},Float2{static_cast<float>(i)/6,static_cast<float>(ring)}};
		}
		for (uint32 i=0;i<6;++i)
		{
			const uint32 next=(i+1)%6;
			mesh.indices << TriangleIndex32{offset+i,offset+next,offset+6+i} << TriangleIndex32{offset+next,offset+6+next,offset+6+i};
		}
	}
	/// @brief 遠景の樹冠。杉は枝の張り出す段、広葉樹は上下にずれた枝先で輪郭を作る。
	inline MeshData distantCrown(uint32 seed, bool cedar, bool woodland)
	{
		constexpr uint32 sides = 8;
		// 下から順に、樹冠内の高さと半径。幹下の空間は近景と揃える。
		constexpr std::array<Vec2, 5> conifer = {{{.08,.31},{.30,.21},{.34,.28},{.55,.13},{.60,.19}}};
		constexpr std::array<Vec2, 5> broadleaf = {{{.13,.22},{.33,.33},{.57,.36},{.75,.32},{.90,.22}}};
		const auto& rings = cedar ? conifer : broadleaf;
		const double base = cedar ? (woodland ? .47 : .20) : (woodland ? .39 : .30);
		MeshData mesh;
		mesh.vertices << Vertex3D{Float3{0,static_cast<float>(base),0},Float3{0,-1,0},Float2{0,0}};
		const uint32 top = 1 + sides * static_cast<uint32>(rings.size());
		for (uint32 ring = 0; ring < rings.size(); ++ring)
		{
			for (uint32 i = 0; i < sides; ++i)
			{
				const double angle = i * Math::TwoPi / sides + ring * .24;
				const double lobe = Sin(i * 3.83 + seed * .7);
				const double radius = rings[ring].y * (1 + .15 * lobe + .12 * Cos(i * 13.8 + ring * 4.3 + seed));
				const double y = base + (1 - base) * (rings[ring].x + .06 * lobe + .03 * Sin(i * 1.3 + ring * 3.1));
				const Vec3 tip{radius * Cos(angle),y,radius * Sin(angle)};
				mesh.vertices << Vertex3D{Float3{tip},Float3{0,1,0},Float2{0,0}};
				const uint32 a = 1 + ring * sides + i;
				const uint32 b = 1 + ring * sides + (i + 1) % sides;
				if (ring == 0) { mesh.indices << TriangleIndex32{0,a,b}; }
				if (ring + 1 == rings.size()) { mesh.indices << TriangleIndex32{a,top,b}; }
				else { mesh.indices << TriangleIndex32{a,a+sides,b} << TriangleIndex32{b,a+sides,b+sides}; }
			}
		}
		mesh.vertices << Vertex3D{Float3{.018f,1,.012f},Float3{0,1,0},Float2{0,0}};
		mesh.computeNormals();
		// 林縁の一本木を遠くから見ても樹冠が浮かないよう、同じ描画バッチに幹を含める。
		const size_t trunk = mesh.vertices.size();
		branch(mesh,{0,-.012,0},{.012,base+.15,.008}, woodland ? (cedar ? .018 : .025) : .045);
		for (size_t i = trunk; i < mesh.vertices.size(); ++i) { mesh.vertices[i].tex.y = -1; }
		return mesh;
	}
	inline Geometry build(uint32 seed,bool cedar,bool woodland=false)
	{
		Geometry result;
		const double trunkRadius=woodland ? (cedar ? .018 : .025) : .045;
		const Vec3 trunkTop=woodland ? Vec3{.018,cedar ? .98 : .75,.012} : Vec3{.035,cedar ? .94 : .69,.025};
		branch(result.wood,{0,woodland ? -.012 : 0,0},trunkTop,trunkRadius);
		result.distant = distantCrown(seed, cedar, woodland);
		const int clusters=cedar ? 60 : 84;
		for (int i=0;i<clusters;++i)
		{
			const double angle=i*2.399963+(seed%97)*.064;
			const double level=cedar ? static_cast<double>(i)/clusters : Fmod(i*.754877+seed*.136,1.0);
			const double spread=cedar ? .28*(1-level)+.035 : (.12+.18*Sqrt(1-Pow(level*2-1,2)))*Sqrt(.20+.80*Fmod(i*.5698+seed*.042,1.0));
			const double y=woodland ? (cedar ? .52+level*.45 : .49+level*.40) : (cedar ? .25+level*.69 : .40+level*.49);
			const Vec3 radial{Cos(angle),0,Sin(angle)};
			const Vec3 end = Vec3{0,y,0} + radial * spread;
			if (!cedar && i%6==0) { branch(result.wood,{0,y*(woodland ? .94 : .7),0},end,(woodland ? .008 : .015)*(1-level*.65)); }
			MeshData cluster=MeshData::Sphere(1,3);
			for (auto& vertex : cluster.vertices)
			{
				const double irregular=.88+.17*Sin(vertex.pos.x*9+vertex.pos.y*13+i+seed%13);
				vertex.pos*=static_cast<float>(irregular);
			}
			if (cedar)
			{
				// 杉は幹から枝先までを一続きの葉群にし、外側ほど細く下へ垂らす。
				const Vec3 tangent{-radial.z,0,radial.x};
				const double length = (spread + .042) * (1 + .13 * Sin(angle*3.1));
				const double width = .037 + .071 * (1 - level);
				for (auto& vertex : cluster.vertices)
				{
					const double t = .5 + vertex.pos.x * .52;
					const double side = vertex.pos.z * width * (1.2 - .62*t);
					const double tip = y + (.5-t)*length*.22 + vertex.pos.y*(.023+.018*(1-level));
					vertex.pos = Float3{Vec3{0,tip,0} + radial * (length*t) + tangent*side};
				}
			}
			else
			{
				cluster.scale(.106,.096,.097);
				cluster.translate(Float3{end});
			}
			cluster.computeNormals();
			append(result.leaves,cluster);
		}
		return result;
	}
	/// @brief A 256 m tile prevents one nearby tree from enabling detailed trees in an entire 1 km chunk.
	inline int materialKey(int material,Vec2 position)
	{
		const int x=(static_cast<int>(Floor(position.x/256))%4+4)%4;
		const int z=(static_cast<int>(Floor(position.y/256))%4+4)%4;
		return material+1000*(1+x+z*4);
	}
	static constexpr double kDetailDistance = 600;
	/// @brief 遠景は林床の色へ徐々に引き継ぐ。建物や地形の読み込み距離には依存させない。
	inline constexpr double kForestDistance = 3600;
	/// @brief 標高ではなく、地表の範囲までの距離で詳細度を決める。
	inline double distanceSquared(Point coord, Vec3 eye, Vec2 heights, int tile = -1)
	{
		const double side = tile < 0 ? 1024 : 256;
		const Vec2 start{coord.x*1024.0+(tile<0 ? 0 : tile%4*256),coord.y*1024.0+(tile<0 ? 0 : tile/4*256)};
		const Vec3 nearest{Clamp(eye.x,start.x,start.x+side),Clamp(eye.y,heights.x,heights.y+32),Clamp(eye.z,start.y,start.y+side)};
		return eye.distanceFromSq(nearest);
	}
	inline bool nearChunk(Point coord, Vec3 eye, Vec2 heights = {0,0}, double distance = kDetailDistance)
	{
		return distanceSquared(coord,eye,heights) < distance*distance;
	}
	inline bool nearTile(int encoded, Point coord, Vec3 eye, Vec2 heights = {0,0})
	{
		return distanceSquared(coord,eye,heights,encoded/1000-1) < kDetailDistance*kDetailDistance;
	}
}
