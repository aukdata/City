#pragma once
#include "../gen/GenerationSettings.hpp"
#include "../world/Chunk.hpp"
#include <Siv3D.hpp>
#include <memory>
#include <mutex>

/// @brief 高度帯と地形に沿った森林境界。確率場を連続にし、木の候補自体は固定する。
namespace VegetationProfile
{
	inline double blend(double value,double from,double to)
	{
		const double t=Clamp((value-from)/Max(.001,to-from),0.0,1.0);return t*t*(3-2*t);
	}
	struct Altitude { double trees,alpine,snow,treeScale; };
	inline Altitude at(double height)
	{
		const auto& config=GenerationSettings::get();
		const double transition=blend(height,config.vegetation_maximumForestAltitude,config.vegetation_treeLine);
		const double snow=blend(height,config.vegetation_snowStart,config.vegetation_snowFull);
		return {1-transition,transition*(1-snow)*config.vegetation_alpineDensity,snow,Math::Lerp(1.0,.32,transition)};
	}
	inline bool habitat(double height,double slope)
	{
		const auto& config=GenerationSettings::get();
		return height>=config.vegetation_minimumForestAltitude && height<=config.vegetation_treeLine && slope<=config.vegetation_maximumForestSlope
			&& !(height<config.vegetation_flatClearingAltitude && slope<config.vegetation_flatClearingSlope);
	}
	/// @brief 平野に点在する屋敷林・社寺林・平地林の濃さ。森林帯から外れた平地にも小さな木立を残す。
	/// @param threshold 木立になる確率場の下限。市街化調整区域の緑地では下げて雑木林を広く残す。
	inline double copse(Vec2 point,double threshold=.66)
	{
		const auto noise=[](Vec2 p)
		{
			const auto hash=[](double x,double y)
			{
				uint32 h=static_cast<uint32>(static_cast<int32>(x))*374761393u+static_cast<uint32>(static_cast<int32>(y))*668265263u;
				h=(h^(h>>13))*1274126177u;return ((h^(h>>16))&0xFFFFu)/65535.0;
			};
			const double x=Floor(p.x),y=Floor(p.y),fx=p.x-x,fy=p.y-y;
			const double u=fx*fx*(3-2*fx),v=fy*fy*(3-2*fy);
			return Math::Lerp(Math::Lerp(hash(x,y),hash(x+1,y),u),Math::Lerp(hash(x,y+1),hash(x+1,y+1),u),v);
		};
		return blend(noise(point/190)*.65+noise(point/55+Vec2{17.3,4.1})*.35,threshold,threshold+.08);
	}
	/// @brief グローバル格子上の境界距離を2パスで求める。500mの余白を含め、隣のチャンクと連続する。
	class BoundaryField
	{
		Vec2 m_origin;
		double m_step,m_fade;
		Grid<double> m_distance;
	public:
		BoundaryField(RectF area,const std::function<bool(Vec2)>& suitable)
			: m_step(GenerationSettings::get().vegetation_boundarySampleSpacing)
			, m_fade(GenerationSettings::get().vegetation_boundaryFadeDistance)
		{
			m_origin={Floor((area.x-m_fade-m_step)/m_step)*m_step,Floor((area.y-m_fade-m_step)/m_step)*m_step};
			const int width=static_cast<int>(Ceil((area.rightX()+m_fade+m_step-m_origin.x)/m_step))+1;
			const int height=static_cast<int>(Ceil((area.bottomY()+m_fade+m_step-m_origin.y)/m_step))+1;
			m_distance=Grid<double>(width,height,m_fade+m_step*2);
			for(int y=0;y<height;++y) { for(int x=0;x<width;++x) { if(!suitable(m_origin+Vec2{x*m_step,y*m_step})) { m_distance[y][x]=0; } } }
			for(int pass=0;pass<2;++pass)
			{
				const int step=pass==0 ? 1 : -1;
				for(int yi=0;yi<height;++yi) { for(int xi=0;xi<width;++xi)
				{
					const int x=pass==0 ? xi : width-1-xi,y=pass==0 ? yi : height-1-yi;
					for(const Point offset:{Point{-step,0},Point{0,-step},Point{-step,-step},Point{step,-step}})
					{
						const int nx=x+offset.x,ny=y+offset.y;if(!InRange(nx,0,width-1) || !InRange(ny,0,height-1)) { continue; }
						m_distance[y][x]=Min(m_distance[y][x],m_distance[ny][nx]+m_step*(offset.x!=0 && offset.y!=0 ? Sqrt(2.0) : 1));
					}
				} }
			}
		}
		[[nodiscard]] double density(Vec2 point) const
		{
			const Vec2 local=(point-m_origin)/m_step;const int x=Clamp(static_cast<int>(Floor(local.x)),0,static_cast<int>(m_distance.width())-2),y=Clamp(static_cast<int>(Floor(local.y)),0,static_cast<int>(m_distance.height())-2);
			const double fx=Clamp(local.x-x,0.0,1.0),fy=Clamp(local.y-y,0.0,1.0);
			const double distance=Math::Lerp(Math::Lerp(m_distance[y][x],m_distance[y][x+1],fx),Math::Lerp(m_distance[y+1][x],m_distance[y+1][x+1],fx),fy);
			return blend(distance,0,m_fade);
		}
	};
	/// @brief 林縁の間伐された範囲を過ぎると樹冠が重なる。狭い尾根にも連続した林を残す。
	inline double canopyDensity(const BoundaryField& field, Vec2 point)
	{
		const double open = 1. - field.density(point);
		return 1. - open * open * open * open;
	}
	/// @brief 森が広がる土地か。用途地域のない土地と、農業地域の斜面だけが森になる。詳細LODの木と遠景の林床が共有する。
	template<class Source>
	bool forestHabitat(const Source& world,Vec2 point)
	{
		const auto* source=world.getChunk({static_cast<int>(Floor(point.x/CHUNK_SIZE)),static_cast<int>(Floor(point.y/CHUNK_SIZE))});
		if(!source) { return false; }
		const int col=Clamp(static_cast<int>((point.x-source->coord.x*CHUNK_SIZE)/16),0,ZONE_CELLS-1),row=Clamp(static_cast<int>((point.y-source->coord.y*CHUNK_SIZE)/16),0,ZONE_CELLS-1);
		const ZoneType zone=source->zoneMap.isEmpty() ? ZoneType::Unzoned : source->zoneMap[{col,row}];
		if(zone!=ZoneType::Unzoned && zone!=ZoneType::Agriculture) { return false; }
		const float x=static_cast<float>(point.x),z=static_cast<float>(point.y);
		const double slope=Max(Abs(world.sampleHeight(x+8,z)-world.sampleHeight(x-8,z)),Abs(world.sampleHeight(x,z+8)-world.sampleHeight(x,z-8)))/16;
		// 農業地域の平地は耕作地・草地として残し、森は斜面にだけ広げる。
		if(zone==ZoneType::Agriculture && slope<GenerationSettings::get().vegetation_flatClearingSlope) { return false; }
		const double height = world.sampleHeight(x,z);
		if (zone!=ZoneType::Unzoned || slope>=GenerationSettings::get().vegetation_flatClearingSlope)
		{
			return habitat(height,slope);
		}
		// 尾根や谷底の小さな平場を広い平野と取り違えると、周囲500mまで森が薄くなる。
		// 局所的に平らな無指定地だけ、森林境界の格子一つ先までの起伏を調べる。
		const float step = static_cast<float>(GenerationSettings::get().vegetation_boundarySampleSpacing);
		const double relief = Max({Abs(world.sampleHeight(x+step,z)-height), Abs(world.sampleHeight(x-step,z)-height),
			Abs(world.sampleHeight(x,z+step)-height), Abs(world.sampleHeight(x,z-step)-height)}) / step;
		return habitat(height, Min(relief, GenerationSettings::get().vegetation_maximumForestSlope));
	}
	/// @brief ワールド全体の森林境界。全LODの地表が同じ値から林床の濃さを決め、遠景で森が消えないようにする。
	/// 生成・ロード完了時に作り直して公開し、描画スレッドとストリーミングの作業スレッドが読み取りだけで共有する。
	class ForestCover
	{
		BoundaryField m_field;
	public:
		template<class Source>
		explicit ForestCover(const Source& world)
			: m_field({0,0,WORLD_SIZE,WORLD_SIZE},[&](Vec2 point){ return forestHabitat(world,point); }) {}
		/// @brief 詳細LODの森の候補が木になる確率と同じ値（0〜1）。
		[[nodiscard]] double at(Vec2 point,double height) const
		{
			if (height<2) { return 0; }
			return VegetationProfile::at(height).trees*canopyDensity(m_field,point)*GenerationSettings::get().vegetation_forestDensityPercent/100.0;
		}
		static std::shared_ptr<const ForestCover> current()
		{
			const std::lock_guard lock{mutex()};
			return instance();
		}
		static void publish(std::shared_ptr<const ForestCover> cover)
		{
			const std::lock_guard lock{mutex()};
			instance()=std::move(cover);
		}
	private:
		static std::mutex& mutex() { static std::mutex value; return value; }
		static std::shared_ptr<const ForestCover>& instance() { static std::shared_ptr<const ForestCover> value; return value; }
	};
}
