#pragma once
#include "../world/World.hpp"

/// @brief 道路の切り抜きと詳細な地物を待つ間も、実際の区画を地表に表示する。
namespace DistantLand
{
	constexpr int kSide = 512;
	constexpr double kStep = static_cast<double>(CHUNK_SIZE) / kSide;

	/// @brief チャンクをまたぐ土地も同じ2m格子の画素中心で判定する。凹形状は偶奇規則で塗る。
	class Tile
	{
	public:
		explicit Tile(Point coord) : m_origin{coord.x * CHUNK_SIZE, coord.y * CHUNK_SIZE} {}

		void paint(const Array<Vec2>& polygon, Color color)
		{
			if (polygon.size() < 3) { return; }
			Vec2 lo = polygon.front(), hi = lo;
			for (const auto& p : polygon)
			{
				lo.x = Min(lo.x, p.x); lo.y = Min(lo.y, p.y);
				hi.x = Max(hi.x, p.x); hi.y = Max(hi.y, p.y);
			}
			if (hi.x <= m_origin.x || lo.x >= m_origin.x + CHUNK_SIZE
				|| hi.y <= m_origin.y || lo.y >= m_origin.y + CHUNK_SIZE) { return; }
			const auto pixel = [](double value) { return Clamp(static_cast<int>(Ceil(value / kStep - .5)), 0, kSide); };
			const int bottom = pixel(hi.y - m_origin.y);
			for (int y = pixel(lo.y - m_origin.y); y < bottom; ++y)
			{
				const double z = m_origin.y + (y + .5) * kStep;
				m_crossings.clear();
				Vec2 a = polygon.back();
				for (const Vec2& b : polygon)
				{
					if ((a.y > z) != (b.y > z))
					{
						m_crossings << pixel(a.x + (z - a.y) * (b.x - a.x) / (b.y - a.y) - m_origin.x);
					}
					a = b;
				}
				m_crossings.sort();
				for (size_t i = 1; i < m_crossings.size(); i += 2)
				{
					if (m_crossings[i] <= m_crossings[i-1]) { continue; }
					if (!image) { image = Image{kSide, kSide, Color{0,0,0,0}}; }
					std::fill(image[y] + m_crossings[i-1], image[y] + m_crossings[i], color);
				}
			}
		}

		/// @brief 水田、畑、敷地と農道を線形色で記録する。透明部分には元の地表が残る。
		void add(const LandPatch& patch)
		{
			// cultivatedSurface と同じ区画番号と成長度で、畝を解像できない距離の平均色を求める。
			const uint32 seed = ((patch.materialVariant >> 3) % 32u) * 2654435761u + 1013904223u;
			const double growth = (seed >> 24) / 255.;
			const double variety = ((seed >> 12) & 255u) / 255.;
			ColorF color;
			switch (patch.type)
			{
			case LandPatchType::PaddyField:
			{
				const auto rice = ColorF{.074,.150,.020}.lerp(ColorF{.122,.205,.028}, growth)
					.lerp(ColorF{.165,.190,.040}, .8 * Clamp((variety - .75) / .20, 0., 1.));
				color = ColorF{.045,.068,.052}.lerp(rice, variety >= .9 ? .55 : .82);
				break;
			}
			case LandPatchType::FarmField:
			{
				const auto crop = variety < .6 ? ColorF{.085,.1325,.0275} : ColorF{.055,.095,.023};
				color = ColorF{.132,.088,.051}.lerp(crop, .3 + .65 * growth);
				break;
			}
			case LandPatchType::FarmTrack: color = ColorF{.157,.138,.094}; break;
			case LandPatchType::IrrigationDitch: color = ColorF{.036,.065,.061}; break;
			case LandPatchType::GardenSoil: color = ColorF{.053,.094,.027}; break;
			case LandPatchType::ParcelGravel: color = ColorF{.14,.136,.123}; break;
			case LandPatchType::ParcelAsphalt:
			case LandPatchType::ServiceCourt:
			case LandPatchType::CycleParking: color = ColorF{.107,.105,.102}; break;
			case LandPatchType::OpenParking: color = ColorF{.092,.094,.096}; break;
			default: return;
			}
			paint(patch.polygon, color.toColor());
		}

		Image image;
	private:
		Vec2 m_origin;
		Array<int> m_crossings;
	};

	/// @brief 土地の登録先は重心のあるチャンク。隣に登録された境界付近の田畑も拾う。
	template<class Quads>
	Texture build(const World& world, Point coord, const Quads& quads, const Array<Polygon>* stationAprons = nullptr)
	{
		Tile tile{coord};
		for (int z = -1; z <= 1; ++z) for (int x = -1; x <= 1; ++x)
		{
			if (const auto* source = world.getChunk(coord + Point{x,z}))
			{
				for (const auto& patch : source->landPatches) { tile.add(patch); }
			}
		}
		if (stationAprons)
		{
			for (const auto& apron : *stationAprons) { tile.paint(apron.outer(), Color{23,24,25}); }
		}
		for (const auto& quad : quads) { tile.paint(quad.footprint, Color{15,15,16}); }
		return tile.image ? Texture{tile.image, TextureDesc::Mipped} : Texture{};
	}
}
