#pragma once
#include "BridgeLayout.hpp"

/// @brief 道路網の向きにかかわらず橋軸に沿って測点を取り、支点間の節点を結ぶ。
namespace BridgeLayout::Detail
{
	/// @brief 橋の寸法と結線の設定。側径間比は全長に対する片側の割合、高さは中央径間に対する割合。
	struct Design
	{
		double minimum;
		double side;
		double pitch;
		double trussHeight;
		double towerHeight;
		double stayFan;        ///< 斜材の定着に使う塔上部の割合
		double sag;            ///< 主索の中央の垂下量 / 主塔高さ
		float bearingScale;    ///< 端支点の柱・基礎の寸法倍率
		float towerScale;      ///< 塔直下の柱・基礎の寸法倍率
	};

	// ゲーム用の標準割付。上から順に、通行空間を囲う三角格子、扇状の斜材、放物線の主索と吊材。
	inline constexpr Design kDesigns[] = {
		{ 88, 0,    9, .085, 0,   0,   0,   1.25f, 0 },
		{ 220, .22, 12, 0,   .23, .38, 0,   1.4f,  1.9f },
		{ 620, .20, 14, 0,   .16, 0,   .86, 1.8f,  2.4f }
	};
	inline constexpr double kMaximumUnit = 2300;
	inline constexpr double kBeamHeight = .90;
	inline constexpr double kChordY = kBeamHeight * .5 - kBearingDepth + kRoadSurfaceLift;
	inline constexpr double kMinimumWidth = 6.0;

	/// @brief 一方向ずつ別床版を持つ場合、中央帯の柱は隣の車道へ張り出させない。
	[[nodiscard]] inline double planeOffset(const RoadEdge& edge, double halfWidth, double side)
	{
		constexpr double kOutside = 1.0, kInset = .85;
		const auto [left, right] = edge.structuralSpanAt(.5f);
		for (const auto& part : edge.parts)
		{
			if (part.type != RoadPartType::Median) { continue; }
			if (side < 0 ? part.offsetL() <= left : part.offsetR() >= right) { return side * (halfWidth - kInset); }
		}
		return side * (halfWidth + kOutside);
	}

	/// @brief 橋軸の向きと道路の A→B の向きを相互変換する。
	struct Piece
	{
		const RoadEdge* edge;
		CubicBezier curve;
		double start;
		bool reverse;
		[[nodiscard]] double end() const { return start + curve.totalLength; }
		[[nodiscard]] double local(double station) const { return reverse ? end() - station : station - start; }
		[[nodiscard]] double stationOf(double arc) const { return reverse ? end() - arc : start + arc; }
	};

	struct Section
	{
		Vec3 centre, right;
		double halfWidth;
		double left, rightEdge; ///< 橋軸に対する左右の構面位置 [m]
		[[nodiscard]] Vec3 point(int side, double height) const
		{
			return centre + right * (side ? rightEdge : left) + Vec3{ 0, height, 0 };
		}
	};

	[[nodiscard]] inline bool roadDeck(const RoadEdge& edge)
	{
		return edge.useElevation && !edge.tunnel && edge.hasRoadLanes() && !edge.hasRailLanes();
	}

	[[nodiscard]] inline bool eligible(const RoadEdge& edge)
	{
		return roadDeck(edge) && edge.lanes.size() >= 2 && edge.totalWidth() >= kMinimumWidth;
	}

	/// @brief 交差点、トンネル、急な折れ、施工対象の境界で止める。閉路には両岸がない。
	struct Alignment
	{
		Array<Piece> pieces;
		double length = 0;

		Alignment(const RoadNetwork& network, const RoadEdge& seed, HashSet<int>& visited)
		{
			visited.insert(seed.id);
			const auto extend = [&](int nodeId)
			{
				Array<const RoadEdge*> result;
				const RoadEdge* current = &seed;
				while (const auto* node = network.getNode(nodeId))
				{
					if (node->attachments.size() != 2) { break; }
					const auto& links = node->attachments;
					const auto* next = network.getEdge(links[links.front().edgeId == current->id ? 1 : 0].edgeId);
					if (!next || !roadDeck(*next) || eligible(*next) != eligible(seed) || visited.contains(next->id)) { break; }
					const auto active = [](const RoadEdge& edge)
					{
						return edge.edgeState == EdgeState::UnderConstruction || edge.edgeState == EdgeState::Planned;
					};
					if ((active(*next) || active(seed)) && (seed.edgeState != next->edgeState || seed.planId != next->planId)) { break; }
					const auto direction = [&](const RoadEdge& edge)
					{
						return tangentToRight((edge.nodeA == nodeId ? edge.ctrlA : edge.ctrlB) - node->position);
					};
					constexpr double kMinimumCosine = .992;
					if (direction(*current).dot(direction(*next)) > -kMinimumCosine) { break; }
					visited.insert(next->id);
					result << next;
					nodeId = next->nodeA == nodeId ? next->nodeB : next->nodeA;
					current = next;
				}
				return std::pair{ nodeId, std::move(result) };
			};
			auto [first, before] = extend(seed.nodeA);
			auto [last, after] = extend(seed.nodeB);
			if (first == last) { return; }
			before.reverse();
			before << &seed;
			before.append(after);
			// 同じ道路を逆順で選択しても、同じ岸から測る。
			const Vec3 a = network.getNode(first)->position, b = network.getNode(last)->position;
			if (a.x > b.x || (a.x == b.x && a.z > b.z))
			{
				before.reverse();
				first = last;
			}
			for (const auto* edge : before)
			{
				const auto curve = network.getBezier(edge->id);
				if (!curve || curve->totalLength <= 0) { pieces.clear(); length = 0; return; }
				pieces << Piece{ edge, *curve, length, edge->nodeB == first };
				length += curve->totalLength;
				first = edge->nodeA == first ? edge->nodeB : edge->nodeA;
			}
		}

		[[nodiscard]] size_t pieceAt(double station) const
		{
			const auto it = std::upper_bound(pieces.begin(), pieces.end(), station,
				[](double value, const Piece& piece) { return value < piece.start; });
			return it == pieces.begin() ? 0 : static_cast<size_t>(it - pieces.begin() - 1);
		}

		[[nodiscard]] Section section(double station) const
		{
			const auto& piece = pieces[pieceAt(station)];
			const float arc = Clamp(static_cast<float>(piece.local(station)), 0.f, piece.curve.totalLength);
			const auto [left, right] = piece.edge->structuralSpanAt(arc / piece.curve.totalLength);
			const Vec3 lateral = tangentToRight(piece.curve.tangentAt(arc));
			const double sign = piece.reverse ? -1.0 : 1.0, half = (right - left) * .5;
			return { piece.curve.positionAt(arc) + lateral * ((left + right) * .5), lateral * sign, half,
				sign * planeOffset(*piece.edge, half, -sign), sign * planeOffset(*piece.edge, half, sign) };
		}
	};

	/// @brief 分割後の局所弧長をつないだ測点と、その位置での左右の柱の構面からのずれ [m]。
	struct Bearing
	{
		double station;
		Vec2 offset;
		bool supportsSides;
		const RoadObject* pier;
	};

	/// @brief 弦・横梁・斜材が共有する左右の節点。異なる高さの列も同じ接続規則で結ぶ。
	using Pair = std::array<Joint, 2>;

	/// @brief 径間を道路に沿って組み立てる。部材は直線で結んでから各エッジへ切り分ける。
	class Assembly
	{
	public:
		Assembly(const Alignment& path, Index& index, const Array<Bearing>& bearings)
			: m_path{ path }, m_index{ index }, m_bearings{ bearings } {}

		/// @brief 端支点と、その間にあるすべての塔の位置は保存・分割された橋脚に合わせる。
		void build(const Design& design)
		{
			const auto& supports = m_bearings;
			const double start = supports.front().station, end = supports.back().station;
			for (size_t i = m_path.pieceAt(start); i < m_path.pieces.size(); ++i)
			{
				const Piece& piece = m_path.pieces[i];
				if (piece.start >= end) { break; }
				const double a = piece.local(Max(start, piece.start)), b = piece.local(Min(end, piece.end()));
				m_index[piece.edge->id].reinforced << std::pair{ Min(a, b), Max(a, b) };
			}

			const size_t middle = (supports.size() - 1) / 2;
			const double span = supports[middle + 1].station - supports[middle].station;
			constexpr double kMinimumHeadroom = 7.2, kMaximumDepth = 15, kMaximumTower = 190;
			const double tower = Min(kMaximumTower, span * design.towerHeight);
			const double top = Clamp(span * design.trussHeight, kMinimumHeadroom, kMaximumDepth);
			const bool lattice = design.trussHeight > 0;
			for (size_t i = 1; i + 1 < supports.size(); ++i)
			{
				const double station = supports[i].station;
				constexpr double kTowerWidth = 1.45;
				const double depth = Clamp(tower * .052, 1.9, 5.5);
				connect(nodes(station, kChordY), nodes(station, tower + 1), kTowerWidth, depth, Lift::Tower);
				for (const double height : { Max(kMinimumHeadroom, tower * .36), tower - 1.2 })
				{
					cross(nodes(station, height), depth * .72, kTowerWidth, Lift::Tower);
				}
			}

			for (size_t i = 1; i < supports.size(); ++i)
			{
				const double a = supports[i - 1].station, b = supports[i].station;
				const int panels = 2 * Max(2, static_cast<int>(Round((b - a) / (2 * design.pitch))));
				const bool leftTower = i > 1, rightTower = i + 1 < supports.size();
				Pair lastChord{}, lastTop{}, lastCable{};
				for (int j = 0; j <= panels; ++j)
				{
					const double t = static_cast<double>(j) / panels;
					const double station = Math::Lerp(a, b, t);
					const Pair chord = nodes(station, kChordY);
					const bool newJoint = i == 1 || j > 0;
					if (newJoint) { cross(chord, .52, kBeamHeight); }
					if (j > 0) { connect(lastChord, chord, .78, kBeamHeight); }
					if (lattice)
					{
						const Pair upper = nodes(station, top);
						connect(chord, upper, .34, .36);
						cross(upper, .34, .42);
						if (j > 0)
						{
							connect(lastTop, upper, .46, .48);
							connect(j % 2 ? lastChord : lastTop, j % 2 ? upper : chord, .30, .30);
							// 上横構は平面内でたすき掛けにする。
							connect(lastTop, { upper[1], upper[0] }, .18, .18);
						}
						lastTop = upper;
					}
					if (design.stayFan > 0)
					{
						// 径間の片側または両側の塔へ接続。中央では両塔から同じ節点へ引く。
						for (const bool left : { true, false })
						{
							if (left ? !leftTower : !rightTower) { continue; }
							const double distance = (left ? t : 1 - t) * (leftTower && rightTower ? 2 : 1);
							if (distance <= 0 || distance > 1) { continue; }
							const double height = tower * (1 - design.stayFan * (1 - distance));
							connect(nodes(left ? a : b, height), chord, .16, .16);
						}
					}
					if (design.sag > 0)
					{
						constexpr double kAnchor = 1.5, kSideSag = .12;
						const double sag = leftTower && rightTower ? design.sag : kSideSag;
						const double height = Math::Lerp(leftTower ? tower : kAnchor, rightTower ? tower : kAnchor, t)
							- 4 * sag * tower * t * (1 - t);
						const Pair cable = nodes(station, height);
						if (j > 0) { connect(lastCable, cable, .48, .48, Lift::Cable); }
						if (j > 0 && j < panels) { connect(chord, cable, .14, .14); }
						if ((!leftTower && !j) || (!rightTower && j == panels))
						{
							connect(chord, cable, 1.55, 3.6, Lift::Tower);
						}
						lastCable = cable;
					}
					lastChord = chord;
				}
			}
		}

	private:
		[[nodiscard]] Pair nodes(double station, double height) const
		{
			Section section = m_path.section(station);
			// 製作寸法や左右の柱位置が調整されても、各支点上に節点を置き、途中は幅員に追従させる。
			for (size_t i = 1; i < m_bearings.size(); ++i)
			{
				const auto& a = m_bearings[i - 1];
				const auto& b = m_bearings[i];
				if (station > b.station) { continue; }
				const Vec2 offset = a.offset.lerp(b.offset, (station - a.station) / (b.station - a.station));
				section.left += offset.x;
				section.rightEdge += offset.y;
				break;
			}
			return { Joint{ section.point(0, height), station }, Joint{ section.point(1, height), station } };
		}

		void cross(const Pair& pair, double width, double depth, Lift lift = Lift::Deck)
		{
			add(pair[0], pair[1], width, depth, lift);
		}

		void connect(const Pair& a, const Pair& b, double width, double depth, Lift lift = Lift::Deck)
		{
			for (size_t i = 0; i < a.size(); ++i) { add(a[i], b[i], width, depth, lift); }
		}

		void add(Joint a, Joint b, double width, double depth, Lift lift)
		{
			if (b.arc < a.arc) { std::swap(a, b); }
			// 測点が等しい横梁・鉛直材は境界でも片方だけが所有する。
			for (size_t i = m_path.pieceAt(a.arc); i < m_path.pieces.size(); ++i)
			{
				const Piece& piece = m_path.pieces[i];
				const double start = Max(a.arc, piece.start), end = Min(b.arc, piece.end());
				const auto point = [&](double station, const Vec3& fallback)
				{
					const Vec3 p = a.arc == b.arc ? fallback : a.position.lerp(b.position, (station - a.arc) / (b.arc - a.arc));
					return Joint{ p, piece.local(station) };
				};
				m_index[piece.edge->id].members << Member{ point(start, a.position), point(end, b.position), width, depth, lift };
				if (b.arc <= piece.end()) { break; }
			}
		}

		const Alignment& m_path;
		Index& m_index;
		const Array<Bearing>& m_bearings;
	};
}
