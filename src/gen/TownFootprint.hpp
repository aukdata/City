#pragma once
#include <Siv3D.hpp>

namespace UrbanMorphology
{
	/// @brief 町割の矩形のうち、実際に市街地にする範囲。地形に沿った外形と、郊外に残る田畑を地区座標の格子で持つ。
	/// @remark 空なら矩形全体を市街地とみなす。
	struct Footprint
	{
		enum class Use : uint8 { Outside, Built, Farm };
		static constexpr double kCell = 40;
		static constexpr double kFar = 560; ///< これより遠い距離は区別しない。

		Grid<uint8> cells;
		Vec2 origin{ 0, 0 }; ///< 格子の角の地区座標。

		bool empty() const { return cells.isEmpty(); }
		Vec2 center(Point cell) const { return origin + Vec2{ cell.x + .5, cell.y + .5 } * kCell; }
		Use at(Point cell) const { return cells.inBounds(cell) ? static_cast<Use>(cells[cell]) : Use::Outside; }
		Use at(Vec2 point) const
		{
			return at(Point{ static_cast<int>(Floor((point.x - origin.x) / kCell)), static_cast<int>(Floor((point.y - origin.y) / kCell)) });
		}
		void resize(Vec2 halfExtent)
		{
			const Size size{ Max(1, static_cast<int>(Ceil(2 * halfExtent.x / kCell))), Max(1, static_cast<int>(Ceil(2 * halfExtent.y / kCell))) };
			cells.assign(size, static_cast<uint8>(Use::Outside));
			origin = Vec2{ size } * (-.5 * kCell);
		}
		/// @brief 格子の内容から境界までの距離を求め直す。cells を変えたら呼ぶ。
		void rebuildDistances()
		{
			m_built = distances([](Use use) { return use == Use::Built; });
			m_outline = distances([](Use use) { return use != Use::Outside; });
		}
		/// @brief 市街地の境界までの距離。内側が正、田畑と外側が負。
		double builtDistance(Vec2 point) const { return sampleDistance(m_built, point); }
		/// @brief 田畑も含めた街の外形までの距離。内側が正。
		double outlineDistance(Vec2 point) const { return sampleDistance(m_outline, point); }
		double builtShare() const
		{
			size_t built = 0;
			for (const uint8 cell : cells) { built += static_cast<Use>(cell) == Use::Built; }
			return cells.isEmpty() ? 1.0 : static_cast<double>(built) / cells.num_elements();
		}

	private:
		Grid<float> m_built, m_outline;

		template <class Predicate>
		Grid<float> distances(Predicate inside) const
		{
			constexpr int kReach = static_cast<int>(kFar / kCell);
			Grid<float> result(cells.size(), static_cast<float>(kFar));
			for (const Point cell : step(cells.size()))
			{
				const bool own = inside(at(cell));
				int best = kReach * kReach;
				for (int dy = -kReach; dy <= kReach; ++dy)
				{
					if (dy * dy >= best) { continue; }
					for (int dx = -kReach; dx <= kReach; ++dx)
					{
						const int square = dx * dx + dy * dy;
						const Point other = cell + Point{ dx, dy };
						// 矩形の外は、矩形そのものの判定に任せる。
						if (square < best && cells.inBounds(other) && inside(at(other)) != own) { best = square; }
					}
				}
				const double distance = best >= kReach * kReach ? kFar : (Math::Sqrt(static_cast<double>(best)) - .5) * kCell;
				result[cell] = static_cast<float>(own ? distance : -distance);
			}
			return result;
		}

		double sampleDistance(const Grid<float>& field, Vec2 point) const
		{
			if (field.isEmpty()) { return kFar; }
			const double x = Clamp((point.x - origin.x) / kCell - .5, 0.0, field.width() - 1.0), y = Clamp((point.y - origin.y) / kCell - .5, 0.0, field.height() - 1.0);
			const int x0 = static_cast<int>(x), y0 = static_cast<int>(y), x1 = Min<int>(x0 + 1, static_cast<int>(field.width()) - 1), y1 = Min<int>(y0 + 1, static_cast<int>(field.height()) - 1);
			const double u = x - x0, v = y - y0;
			return (field[y0][x0] * (1 - u) + field[y0][x1] * u) * (1 - v) + (field[y1][x0] * (1 - u) + field[y1][x1] * u) * v;
		}
	};
}
