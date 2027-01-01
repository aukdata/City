#pragma once
#include "RoadTypes.hpp"

/// @brief 共通路盤上の交通断面。材質は部品、走行資格・方向は車線が所有する。
namespace TransportCrossSection
{
	inline constexpr float kTrackSpacing = 3.6f;
	inline constexpr float kRailTop = .17f;

	inline constexpr float kRailLaneWidth = 3.2f;
	inline constexpr float kShoulder = 2.4f; ///< 最外軌道の中心から路盤端まで [m]

	inline constexpr float kIslandOffset = 5.8f; ///< 中央島の両側を通る軌道の中心。
	inline float islandShift(const RailProfile& profile)
	{
		return profile.island && profile.tracks == RailTracks::Quadruple && profile.bed != RailBed::Pavement
			? kIslandOffset - kTrackSpacing * .5f : 0.f;
	}

	/// @brief 普通車線を併設する場合も外側へ等間隔で並べる。
	[[nodiscard]] inline float halfWidth(const RailProfile& profile)
	{
		return kShoulder + islandShift(profile) + (static_cast<int>(profile.tracks) - 1) * kTrackSpacing * .5f
			+ (profile.bed == RailBed::Pavement ? kRailLaneWidth : 0.0f);
	}

	/// @brief 新設する共通断面。単線は共用、複々線は方向別で左側を走る。
	inline void railway(RoadEdge& edge, const RailProfile& profile)
	{
		edge.parts.clear();
		edge.lanes.clear();
		edge.occupiedBy = -1;
		const bool street = profile.bed == RailBed::Pavement;
		const float half = halfWidth(profile);
		RoadPart bed;
		bed.type = RoadPartType::Roadbed;
		bed.defId = street ? U"roadbed_asphalt" : profile.bed == RailBed::Slab ? U"roadbed_slab" : U"roadbed_ballast";
		bed.offsetA_L = bed.offsetB_L = -half;
		bed.offsetA_R = bed.offsetB_R = half;
		edge.parts << bed;

		const auto append = [&](float center, LaneDir direction, LaneType type)
		{
			Lane lane;
			lane.type = type;
			lane.dir = direction;
			lane.nominalWidth = kRailLaneWidth;
			lane.offsetA_L = lane.offsetB_L = center - kRailLaneWidth * .5f;
			lane.offsetA_R = lane.offsetB_R = center + kRailLaneWidth * .5f;
			if (type == LaneType::Rail)
			{
				lane.bidirectional = profile.tracks == RailTracks::Single;
				lane.sleeper = profile.sleeper;
				lane.railCondition = profile.condition;
			}
			edge.lanes << lane;
		};
		const int count = static_cast<int>(profile.tracks);
		const float streetCenter = (count + 1) * kTrackSpacing * .5f;
		if (street) { append(-streetCenter, LaneDir::Forward, LaneType::Normal); }
		for (int i = 0; i < count; ++i)
		{
			const float center = (i - (count - 1) * .5f) * kTrackSpacing + (i < 2 ? -1.f : 1.f) * islandShift(profile);
			append(center, center <= 0 ? LaneDir::Forward : LaneDir::Backward, LaneType::Rail);
		}
		if (street) { append(streetCenter, LaneDir::Backward, LaneType::Normal); }
		edge.laneVehicles = Array<Array<int>>(edge.lanes.size());
	}

	/// @brief 既存の自動生成・留置線・標準プリセットの指定を維持する。
	inline void railway(RoadEdge& edge, bool doubleTrack = true, bool slab = false, bool street = false)
	{
		railway(edge, RailProfile{doubleTrack ? RailTracks::Double : RailTracks::Single,
			street ? RailBed::Pavement : slab ? RailBed::Slab : RailBed::Ballast});
	}

	/// @brief 併用道路ではレール頭部を舗装面に埋め込む。
	inline float railTop(const RoadEdge& edge) { return edge.hasRoadLanes() ? .012f : kRailTop; }

	/// @brief 走行可能な軌道。予約の有無は経路探索には影響させない。
	[[nodiscard]] inline bool openRail(const RoadEdge& edge, int index, bool forward)
	{
		return edge.laneOpenFor(index, forward ? LaneDir::Forward : LaneDir::Backward, 0, TransportMode::Rail);
	}

	/// @brief 経路・施設の代表軌道は進行方向から見て最も左の線。運行中はこの値を位置に使わない。
	inline int railLane(const RoadEdge& edge, bool forward)
	{
		const auto open = edge.openLanes(forward ? LaneDir::Forward : LaneDir::Backward, 0, TransportMode::Rail);
		return open.isEmpty() ? -1 : forward ? open.front() : open.back();
	}

	/// @brief 列車が確保している開通軌道。閉鎖時は隣の軌道へ移さない。
	[[nodiscard]] inline Optional<int> reservedRailLane(const RoadEdge& edge, bool forward, int trainId)
	{
		if (trainId < 0) { return none; }
		for (int i = 0; i < static_cast<int>(edge.lanes.size()); ++i)
		{
			if (edge.lanes[i].reservedBy == trainId && openRail(edge, i, forward)) { return i; }
		}
		return none;
	}

	/// @brief 進行方向を基準とした入口・出口の横位置。逆向きに作図した隣接区間も同じ線をたどる。
	[[nodiscard]] inline float travelOffset(const Lane& lane, bool forward, bool exit)
	{
		return lane.centerAt(forward == exit ? 1.0f : 0.0f) * (forward ? 1.0f : -1.0f);
	}

	/// @brief 複線側では同方向の二つの進路が同じ本線に重なる。両端の断面から復元する。
	inline bool stationFan(const RoadEdge& edge)
	{
		if (edge.lanes.size()!=4 || edge.hasRoadLanes()) { return false; }
		const float wide = Abs(edge.lanes.front().centerAt(0))>kTrackSpacing ? 0.f : 1.f;
		for (const auto& lane : edge.lanes)
		{
			const float a = lane.centerAt(wide), b = lane.centerAt(1.f-wide);
			if (lane.type!=LaneType::Rail || a*b<=0 || Abs(Abs(b)-kTrackSpacing*.5f)>.01f
				|| (Abs(Abs(a)-kIslandOffset)>.01f && Abs(Abs(a)-kIslandOffset-kTrackSpacing)>.01f)) { return false; }
		}
		return true;
	}

	inline constexpr float kStationStraight = 95.f;
	inline constexpr float kFanLength = 150.f;

	/// @brief ホーム区間は平行に保ち、両端で本線の接線と一致する三次曲線で開く。
	inline float railCenter(const RoadEdge& edge, const Lane& lane, float fraction)
	{
		if (!stationFan(edge)) { return lane.centerAt(fraction); }
		const float a = lane.centerAt(0), b = lane.centerAt(1);
		const bool wideA = Abs(a)>Abs(b);
		const float distance = (wideA ? fraction : 1.f-fraction)*edge.length;
		const float t = Clamp((distance-kStationStraight)/kFanLength,0.f,1.f);
		return Math::Lerp(wideA ? a : b,wideA ? b : a,t*t*(3.f-2.f*t));
	}

	/// @brief 路盤中心の弧長から実際の軌道中心へ投影する。描画と列車姿勢で共用する。
	inline Vec3 lanePosition(const RoadEdge& edge, const CubicBezier& curve, float arc, int index)
	{
		const float fraction = curve.totalLength > 0 ? Clamp(arc / curve.totalLength, 0.0f, 1.0f) : 0;
		return curve.positionAt(arc) + tangentToRight(curve.tangentAt(arc)) * railCenter(edge,edge.lanes[index],fraction);
	}
}
