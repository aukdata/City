#pragma once
#include <Siv3D.hpp>
#include "GenerationSettings.hpp"

/// @brief 建物の前面から道路までの距離。地方の市街地で実測した四分位の間を直線で補う。
namespace FrontSetback
{
	/// @param hash 位置ごとの乱数。同じ位置では常に同じ距離になる。
	[[nodiscard]] inline double sample(uint32 hash)
	{
		const auto& settings = GenerationSettings::get();
		const std::array<double, 5> quartiles{ settings.urbanFabric_localSetbackMinimum, settings.urbanFabric_localSetbackLowerQuartile,
			settings.urbanFabric_localSetbackMedian, settings.urbanFabric_localSetbackUpperQuartile, settings.urbanFabric_localSetbackMaximum };
		const double position = (hash % 10000u) / 10000.0 * (quartiles.size() - 1);
		const size_t index = static_cast<size_t>(position);
		return Math::Lerp(quartiles[index], quartiles[index + 1], position - index);
	}
}
