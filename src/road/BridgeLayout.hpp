#pragma once
#include "RoadNetwork.hpp"

/// @brief 実際の橋脚列から復元する、エッジ境界で切り分けた橋の部材。保存するのは既存の道路オブジェクトだけ。
namespace BridgeLayout
{
	inline constexpr double kBearingDepth = 1.15; ///< 路面から沓座まで [m]
	inline constexpr double kFootingHalf = 1.1;   ///< 標準の門型橋脚の基礎半幅 [m]

	/// @brief 架設順。主塔は下部工の後半、主索は床版に先行し、残りは架設中の床版に合わせる。
	enum class Lift : uint8 { Tower, Cable, Deck };

	/// @brief 部材の端。arc は所属エッジの A 端からの弧長 [m]。
	struct Joint
	{
		Vec3 position;
		double arc;
		bool operator==(const Joint&) const = default;
	};

	/// @brief 桁、横梁、斜材、塔柱、索を共通の断面で扱う。幅とせいは m。
	struct Member
	{
		Joint from, to;
		double width, depth;
		Lift lift;
		bool operator==(const Member&) const = default;
	};

	/// @brief このエッジが受け持つコンクリート橋脚と鋼部材。通常の主桁は補剛桁の区間だけ抜く。
	struct Edge
	{
		Array<int> piers;
		Array<std::pair<double, double>> reinforced;
		Array<Member> members;
		double progressA = 0, progressB = 1; ///< 橋軸全体で各端に床版が届く進捗率

		/// @brief 道路が逆向きでも橋の同じ岸から架設を進める。
		[[nodiscard]] std::pair<double, double> builtRange(double start, double end, double fraction) const
		{
			const double t = Clamp((fraction - progressA) / (progressB - progressA), 0., 1.);
			const double front = Math::Lerp(start, end, t);
			return progressA < progressB ? std::pair{ start, front } : std::pair{ front, end };
		}

		bool operator==(const Edge&) const = default;
	};

	using Index = HashTable<int, Edge>;

	/// @brief 配置・復元・道路分割後に一度作る。工事段階やカメラには依存しない。
	[[nodiscard]] Index buildIndex(const RoadNetwork& network);

	/// @brief 橋脚も部材もない区間は空の共通値を返す。
	[[nodiscard]] inline const Edge& at(const Index& index, int id)
	{
		static const Edge empty;
		const auto found = index.find(id);
		return found == index.end() ? empty : found->second;
	}
}
