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
	inline MeshData distantCrown(uint32 seed, bool cedar, bool woodland, bool withTrunk=true)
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
				const double radius = rings[ring].y * (1 + .21 * lobe + .19 * Cos(i * 13.8 + ring * 4.3 + seed));
				const double y = base + (1 - base) * (rings[ring].x + .065 * lobe + .049 * Sin(i * 1.3 + ring * 3.1));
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
		if (!withTrunk) { return mesh; }
		const size_t trunk = mesh.vertices.size();
		branch(mesh,{0,-.012,0},{.012,base+.15,.008}, woodland ? (cedar ? .018 : .025) : .045);
		for (size_t i = trunk; i < mesh.vertices.size(); ++i) { mesh.vertices[i].tex.y = -1; }
		return mesh;
	}
	/// @brief 枝先を立体の房にする。中心の葉脈から左右交互に葉を伸ばし、先を少し垂らす。
	inline void spray(MeshData& mesh,Vec3 root,Vec3 tip,double width,double phase,int steps)
	{
		const Vec3 axis=tip-root, side=axis.cross(Vec3{0,1,0}).normalized();
		const Vec3 up{0,1,0};
		const uint32 first=static_cast<uint32>(mesh.vertices.size());
		for (int i=0;i<=steps;++i)
		{
			const double t=static_cast<double>(i)/steps;
			const Vec3 mid=root+axis*t+up*(width*.35*Sin(t*Math::Pi));
			const double span=width*(.45+.60*Sin(t*Math::Pi))*(1.-.74*t);
			const double tooth=(i%2==0 ? .48 : 1.16);
			const Vec3 normal=(up+axis.normalized()*(.28+t*.65)).normalized();
			const auto point=[&](Vec3 p,Vec3 n)
			{
				mesh.vertices << Vertex3D{Float3{p},Float3{n.normalized()},Float2{0,static_cast<float>(t)}};
			};
			point(mid,normal);
			for (const double sign : {-1.,1.})
			{
				const double reach=span*tooth*(1.+.28*Sin(phase+i*3.6+sign*1.8));
				const Vec3 end=mid+side*(sign*reach)+axis*(.12*(1.-t))-up*(reach*(.36+.26*Sin(phase+i)));
				point(end,normal*.55+side*(sign*.85));
			}
			if (i==0) { continue; }
			const uint32 a=first+(i-1)*3;
			mesh.indices << TriangleIndex32{a,a+1,a+3} << TriangleIndex32{a+1,a+4,a+3}
				<< TriangleIndex32{a,a+3,a+2} << TriangleIndex32{a+2,a+3,a+5};
		}
	}

	/// @brief 近くの広葉樹は小枝ごとに左右交互の葉と頂葉を作る。葉先を傾け、樹冠の輪郭に隙間を残す。
	inline void broadSprig(MeshData& mesh,Vec3 base,Vec3 tip,double size,double phase)
	{
		const Vec3 up{0,1,0},axis=(tip-base).normalized(),side=axis.cross(up).normalized();
		for (int i=0;i<7;++i)
		{
			const double t=.18+.125*i,sign=i==6 ? 0. : i%2 ? 1. : -1.;
			const double twist=Sin(phase*1.37+i*4.91);
			const Vec3 root=base.lerp(tip,t);
			const Vec3 direction=(axis*(.59+.45*t)+side*(sign*(.88+.25*twist))+up*(.31*twist-.18)).normalized();
			const Vec3 across=(direction.cross(up)+up*(.57*Sin(phase+i*1.79))).normalized();
			const Vec3 normal=(across.cross(direction)+up*.31).normalized();
			const double length=size*(.49+.10*twist);
			const Vec3 half=across*length*.31,center=root+direction*(length*.48)+up*(length*.12);
			const uint32 index=static_cast<uint32>(mesh.vertices.size());
			const auto vertex=[&](Vec3 point,Vec3 n,double light)
			{
				mesh.vertices << Vertex3D{Float3{point},Float3{n.normalized()},Float2{0,static_cast<float>(light)}};
			};
			vertex(root,normal,.05);
			vertex(center-half,normal-across*.28,.61);
			vertex(center+half,normal+across*.28,.61);
			vertex(root+direction*length,normal+direction*.27,1.);
			mesh.indices << TriangleIndex32{index,index+1,index+2} << TriangleIndex32{index+2,index+1,index+3};
		}
	}

	/// @brief 広葉樹の枝先。上下にずらした二段の凹凸を、枝の外側へ向く法線でつなぐ。
	inline void leafMass(MeshData& mesh,Vec3 center,Vec3 radial,double size,double phase,bool close)
	{
		const uint32 n=close ? 9 : 6, start=static_cast<uint32>(mesh.vertices.size());
		const Vec3 up{0,1,0};
		const Vec3 tangent{-radial.z,0,radial.x};
		mesh.vertices << Vertex3D{Float3{center-up*(size*.69)},Float3{0,-1,0},Float2{0,0}};
		for (int level=0;level<2;++level) for (uint32 i=0;i<n;++i)
		{
			const double angle=i*Math::TwoPi/n+level*.33+phase;
			const double radius=.84+.24*Sin(angle*4.3+phase*2)+.13*Cos(i*7.7+level);
			const double y=(level ? .45 : -.25)+.23*Sin(angle*2.7+phase);
			const Vec3 direction=radial*Cos(angle)+tangent*(.85*Sin(angle));
			const Vec3 p=center+(direction*radius+up*y+radial*(level*.18))*size;
			const Vec3 normal=(direction+up*(y+.28)+radial*.25).normalized();
			mesh.vertices << Vertex3D{Float3{p},Float3{normal},Float2{0,0}};
		}
		const uint32 top=start+1+2*n;
		mesh.vertices << Vertex3D{Float3{center+(up*.93+radial*.15)*size},Float3{0,1,0},Float2{0,0}};
		for (uint32 i=0;i<n;++i)
		{
			const uint32 a=start+1+i,b=start+1+(i+1)%n;
			mesh.indices << TriangleIndex32{start,a,b} << TriangleIndex32{a,a+n,b}
				<< TriangleIndex32{b,a+n,b+n} << TriangleIndex32{a+n,top,b+n};
		}
	}

	/// @brief 杉は輪生に近い側枝と細い枝葉、広葉樹は斜上する主枝と二又の小枝を持つ。
	/// @details 中景でも同じ乱数と枝の骨格を使い、細枝と葉先だけを間引く。
	inline Geometry build(uint32 seed,bool cedar,bool woodland=false,bool close=true)
	{
		Geometry result;
		const auto wave=[&](double n) { return Sin(n*13.73+seed*2.137); };
		const double base=(cedar ? (woodland ? .455 : .21) : (woodland ? .42 : .30))+.042*wave(14);
		const double girth=woodland ? (cedar ? .017 : .021) : .029;
		const Vec3 up{0,1,0},lean{.035*wave(2),0,.033*wave(7)};
		const auto trunk=[&](double y) { return up*y+lean*Square(y); };
		const auto direction=[](double a) { return Vec3{Cos(a),0,Sin(a)}; };
		const double top=cedar ? .973 : .73;
		branch(result.wood,trunk(-.024),trunk(top),girth);
		if (close)
		{
			result.distant=distantCrown(seed,cedar,woodland);
			for (int root=0;root<5;++root)
			{
				const Vec3 foot=direction(seed+root*2.4)*girth;
				branch(result.wood,foot*.38+up*.067,foot*1.27-up*.018,girth*.47);
			}
		}
		if (cedar)
		{
			// 葉の密な芯を内側に残し、横から見たときの透けと遠景との明度差を抑える。
			auto core=distantCrown(seed,true,woodland,false);
			for (auto& vertex : core.vertices)
			{
				const double y=base+(vertex.pos.y-(woodland ? .47 : .20))*(1-base)/(woodland ? .53 : .80);
				const double taper=close ? .61 : .77;
				vertex.pos=Float3{trunk(y)+Vec3{vertex.pos.x,0,vertex.pos.z}*taper};
			}
			append(result.leaves,core);
			constexpr int count=48;
			for (int i=0;i<count;++i)
			{
				const double t=(i+.5)/count, f=1.-t;
				const double angle=i*2.399963+seed+.23*wave(i);
				const Vec3 radial=direction(angle);
				const double phase=i+seed*.17;
				const double y=base+(.979-base)*t+.014*wave(i+2);
				const double length=(.035+.285*Pow(f,.76))*(1.+.16*wave(i+8));
				const Vec3 root=trunk(y);
				const Vec3 tip=root+radial*length+up*(.034*t-length*(.11+.09*wave(i+15)));
				const double width=.034+.093*f;
				if (close)
				{
					const Vec3 fork=root.lerp(tip,.63)-up*(length*.048);
					branch(result.wood,root,fork,.0017+f*.003);
					for (int j=0;j<4;++j)
					{
						const double sign=j%2 ? 1. : -1.;
						const double s=.20+j*.15;
						const Vec3 offshoot=direction(angle+sign*(.73+.19*wave(i+j)));
						const Vec3 start=root.lerp(fork,s);
						const Vec3 end=start+offshoot*(length*(.51-.21*s))+up*((.02+.036*wave(i+j))*t-.025*f);
						spray(result.leaves,start,end,width*.79,phase+j,4);
					}
				}
				spray(result.leaves,root,tip,width*(close ? .94 : 1.45),phase,close ? 6 : 3);
			}
		}
		else
		{
			for (int i=0;i<13;++i)
			{
				const double t=(i+.5)/13.,angle=i*2.399963+seed*.08+.28*wave(i);
				const Vec3 radial=direction(angle);
				const double reach=(.14+.15*Sin(.53+t*3.06))*(1.+.2*wave(i+4));
				const double y=base+.097+(.82-base)*t+.036*wave(i+1);
				const Vec3 root=trunk(base*.76+t*.25),knee=root.lerp(trunk(y),.63)+radial*(reach*.34);
				const Vec3 crown=trunk(y)+radial*reach;
				const double size=.114+.020*wave(i+8);
				branch(result.wood,root,knee,girth*(.56-t*.23));
				branch(result.wood,knee,crown,girth*.29);
				if (!close) { leafMass(result.leaves,crown,radial,size*1.39,i+seed,false); continue; }
				for (int j=0;j<3;++j)
				{
					const Vec3 out=direction(angle+(j-1)*.92);
					const Vec3 end=crown+out*(size*.67)-radial*.042+up*(j==1 ? .036 : .039*wave(i+j));
					branch(result.wood,knee.lerp(crown,.62),end,girth*.14);
					leafMass(result.leaves,end,out,size*.81,i*3+j+seed,true);
					for (int k=0;k<4;++k)
					{
						const double phase=angle+j*1.79+k*2.399963+.35*wave(i+k);
						const Vec3 twig=direction(phase);
						const Vec3 point=end+(twig*(1.04+.19*wave(i+k))+up*(.27+.62*wave(i+j+k)))*size;
						broadSprig(result.leaves,end+twig*(size*.21),point,size,phase+i*3.);
					}
				}
			}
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
