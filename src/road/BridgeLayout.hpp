#pragma once
#include "RoadNetwork.hpp"

class World;

/// @brief 実際の橋脚列から復元する、エッジ境界で切り分けた橋の部材。保存するのは既存の道路オブジェクトだけ。
namespace BridgeLayout
{
	inline constexpr double kBearingDepth = 1.15; ///< 補剛桁・梁と一体の支点の路面から沓座まで [m]
	inline constexpr double kAbutmentDepth = .65; ///< 盛土から張り出す沓座の厚み [m]
	inline constexpr double kPadHeight = .18; ///< 通常桁下面から沓座まで [m]
	inline constexpr double kSlabBottom = .32; ///< 設計線から床版下面まで [m]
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

	/// @brief 支点間の主桁。弧長は分割後も支点まで延長し、継ぎ目で支間や横桁の割付を変えない。
	struct GirderSpan
	{
		double start, end;
		double depth, depthA, depthB; ///< 設計線から下面までの深さ [m]。支点は隣の桁と下端をそろえる。

		[[nodiscard]] double depthAt(double arc) const
		{
			const double t = Clamp((arc - start) / (end - start), 0., 1.);
			return Math::Lerp(t < .5 ? depthA : depthB, depth, Min(1., 4 * Min(t, 1 - t)));
		}
		bool operator==(const GirderSpan&) const = default;
	};

	/// @brief 支点の端横桁と中間の対傾構を一つのエッジだけが受け持つ。
	struct Frame
	{
		double arc;
		bool support;
		bool pads;
		double minimumSoffit = -Math::Inf; ///< 下道の上に必要な梁下面の標高 [m]
		bool abutment = false; ///< 背面は接続する盛土の端。橋側は沓座のみを受け持つ。
		bool operator==(const Frame&) const = default;
	};

	/// @brief 直進する取付道路の路面切り口。交差点の舗装の下をここまで閉じる。
	struct Approach
	{
		Vec3 left, right;
		bool operator==(const Approach&) const = default;
	};

	/// @brief 橋台と地上路が一続きの節点。分岐・急な折れでは交差点の切り口を越えない。
	[[nodiscard]] inline const RoadEdge* continuation(const RoadNetwork& network, const RoadEdge& edge, bool atB)
	{
		const auto* node = network.getNode(atB ? edge.nodeB : edge.nodeA);
		if (!node || node->attachments.size() != 2 || edge.tunnel || !edge.hasRoadLanes()) { return nullptr; }
		for (const auto& link : node->attachments)
		{
			if (link.edgeId == edge.id) { continue; }
			const auto* road = network.getEdge(link.edgeId);
			if (!road || road->useElevation || road->tunnel || !road->hasRoadLanes()) { return nullptr; }
			const Vec2 a = ((atB ? edge.ctrlB : edge.ctrlA) - node->position).xz();
			const Vec2 b = ((road->nodeA == node->id ? road->ctrlA : road->ctrlB) - node->position).xz();
			if (a.dot(b) < -.85 * a.length() * b.length()) { return road; }
		}
		return nullptr;
	}

	/// @brief 有効幅の両側に床版の張出しを残し、桁中心間隔を約 3 m に取る。
	[[nodiscard]] inline int girderCount(double width)
	{
		return Clamp(static_cast<int>(Round(width / 3.)), 2, 10);
	}

	/// @brief このエッジが受け持つコンクリート橋脚と鋼部材。通常の主桁は補剛桁の区間だけ抜く。
	struct Edge
	{
		Array<int> piers;
		Array<std::pair<double, double>> reinforced;
		Array<Member> members;
		Array<GirderSpan> spans;
		Array<Frame> frames;
		Optional<Approach> approachA, approachB;
		int count = 0; ///< 同じ連続区間で共通の主桁本数
		bool terminalA = false, terminalB = false; ///< 分割点を除く床版の端
		double progressA = 0, progressB = 1; ///< 橋軸全体で各端に床版が届く進捗率

		/// @brief 桁下端と支承厚から橋脚天端を決める。補剛桁は既存の下弦材の高さ。
		[[nodiscard]] double seatDepth(double arc) const
		{
			for (const auto& span : spans)
			{
				if (span.start - .001 <= arc && arc <= span.end + .001)
				{
					return span.depthAt(arc) + kPadHeight + kRoadSurfaceLift;
				}
			}
			return kBearingDepth;
		}

		/// @brief 柱から外れた梁の張出し部も含む下限。交差がなければ制約しない。
		[[nodiscard]] double minimumSoffit(double arc) const
		{
			for (const auto& frame : frames)
			{
				if (frame.support && Abs(frame.arc - arc) < .01) { return frame.minimumSoffit; }
			}
			return -Math::Inf;
		}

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
	/// @param targets 着工時は対象の橋に連なる区間だけを復元する。省略時は全橋。
	[[nodiscard]] Index buildIndex(const RoadNetwork& network, const World* world = nullptr, const Array<int>* targets = nullptr);

	/// @brief 橋脚も部材もない区間は空の共通値を返す。
	[[nodiscard]] inline const Edge& at(const Index& index, int id)
	{
		static const Edge empty;
		const auto found = index.find(id);
		return found == index.end() ? empty : found->second;
	}
}
