#pragma once
#include "GenerationSettings.hpp"
#include "TerrainType.hpp"
#include <Siv3D.hpp>
#include <functional>
#include "../sim/ParallelJobs.hpp"
#include "../debug/DebugLog.hpp"

/// @brief 流域の集水・合流・下流への河床低下を共有する河川網。単位はm。
class RiverNetwork
{
public:
	struct Reach { Vec3 start,end; double halfWidth=20; double endHalfWidth=20; double barSide=0; double catchment=0; double incision=0; double alluvium=0; double bankExtent=65; RectF bounds; };
	struct Sample { Vec2 center; double distance=1e30; double surface=0; double halfWidth=0; int reach=-1; };
	/// @brief Generation diagnostics for unresolved outlets and escape routes.
	struct Statistics { int sources=0, spillways=0, unresolved=0, selfIntersections=0, exhausted=0; };
	struct WaterSource { Vec2 position; double rate = 64.0; }; ///< Source-only inlet, m³/s.
	Array<WaterSource> waterSources;
	Array<Reach> reaches;
	const Statistics& statistics() const { return m_statistics; }
	/// @brief 集水から水源を選び、連続地形の -grad f を追跡して河道と合流を形成する。
	void generate(double width, double depth, const std::function<double(double, double)>& height,
		const std::function<bool(double, double)>& marine = {}, bool sourcesOnly = false,bool seaOnly = true,
		TerrainVersion version = TerrainVersion::RiverTerraces, const Array<Headwater>& headwaters = {});
	/// @brief 水際から margin [m] 以内の最寄りの河道を返す。
	Sample nearest(Vec2 point, double margin = Math::Inf) const
	{
		Sample result;
		if (const int cell=fineCell(point); cell>=0)
		{
			if (m_fineClearance[cell] > margin) { return result; }
			for (uint32 i=m_fineOffsets[cell]; i<m_fineOffsets[cell+1]; ++i) { consider(m_fineIds[i],point,result,margin); }
			return result;
		}
		const auto found=m_index.find(key(static_cast<int>(point.x/512),static_cast<int>(point.y/512))); if (found==m_index.end()) { return result; }
		for (const int id : found->second) { consider(id,point,result,margin); }
		return result;
	}
	/// @brief 樹冠・根元とも水面と河岸の余裕幅に侵入させない。
	bool vegetationAllowed(Vec2 point,double ground,double radius=10) const
	{
		const auto sample=nearest(point);
		return ground>GenerationSettings::get().rivers_vegetationMinimumAltitude && (sample.reach<0 || sample.distance>sample.halfWidth+radius+GenerationSettings::get().rivers_vegetationBankMargin);
	}
	/// @brief 非同期景観生成へ渡す読み取り専用の局所水系。
	RiverNetwork subset(const RectF& bounds) const
	{
		RiverNetwork result;
		for (const auto& reach : reaches)
		{
			if (!reach.bounds.intersects(bounds)) { continue; }
			const int index=static_cast<int>(result.reaches.size()); result.reaches<<reach;
			for (int z=static_cast<int>(Floor(reach.bounds.y/512));z<=static_cast<int>(Floor(reach.bounds.br().y/512));++z)
				for (int x=static_cast<int>(Floor(reach.bounds.x/512));x<=static_cast<int>(Floor(reach.bounds.br().x/512));++x) { result.m_index[key(x,z)]<<index; }
		}
		return result;
	}
	double waterLevel(Vec2 point) const
	{
		// 川から離れた升では、最寄りの川を調べるまでもなく水面の外にある。
		if (const int cell=fineCell(point); cell>=0)
		{
			const double margin=GenerationSettings::get().rivers_waterEdgeMargin;
			if (m_fineClearance[cell]>margin) { return 0; }
			// 水際の余裕幅より遠い川は答えを変えないので、平方根を取る前に除く。
			Sample sample;
			for (uint32 i=m_fineOffsets[cell]; i<m_fineOffsets[cell+1]; ++i) { consider(m_fineIds[i],point,sample,margin); }
			return sample.distance<=sample.halfWidth+margin ? sample.surface : 0;
		}
		const auto sample=nearest(point); return sample.distance<=sample.halfWidth+GenerationSettings::get().rivers_waterEdgeMargin ? sample.surface : 0;
	}
	double carveHeight(Vec2 point,double original) const
	{
		const auto sample=nearest(point); if (sample.reach<0) { return original; }
		const auto& reach=reaches[sample.reach];
		const double extent=reach.bankExtent;
		if (sample.distance>sample.halfWidth+extent) { return original; }
		const double bank=Max(0.0,sample.distance-sample.halfWidth);
		// 谷底でも平野でも、緩流の大河川は同じ低水護岸・高水敷・堤防の断面で整地する。
		// 川底の掘り下げは護岸で解消し、川裏は元の地盤高へなじませる。
		const auto bankHeight = [&](double natural)
		{
			if (bank <= 0 || bank >= kLeveeOuterToe || !leveed(reach)) { return natural; }
			// 格子の補間で護岸の肩が水面へ食い込まないよう、低水路の底を護岸の下まで延ばす。
			if (bank < kBenchStart)
			{
				return Math::Lerp(Min(natural,sample.surface-.75),sample.surface+.2,
					Clamp((bank-8.)/(kBenchStart-8.),0.,1.));
			}
			const double mix = Clamp((kLeveeOuterToe-bank)/(kLeveeOuterToe-kLeveeCrestOuter),0.,1.);
			if (bank < kLeveeInnerToe)
			{
				return sample.surface+Math::Lerp(.2,1.35,Clamp((bank-kBenchStart)/5.,0.,1.));
			}
			return Math::Lerp(natural, sample.surface+leveeHeightAt(Min(bank,kLeveeCrestOuter)),mix);
		};
		const double target=sample.surface-GenerationSettings::get().rivers_bedDepth-reach.incision+bank*GenerationSettings::get().rivers_bankSlope;
		if (extent>GenerationSettings::get().rivers_carveExtent)
		{
			// 谷に挟まれた川: 水際から `gravelBarWidth` の河原を緩く上げ、その先は谷壁の勾配 `valleySideSlope` で元の斜面と交わる。
			// 地形より低い所だけを削るので、削り残しの段差や垂直の崖を作らない。
			const auto& config=GenerationSettings::get();
			// 16m格子を斜めに横切る沢は三角形の対岸の高さが水際まで補間される。
			// 河原の内側を低く平らに保つ。川幅は流量で決め、河原の外側で元の谷壁へ戻す。
			const double shelf=Min(bank,config.rivers_gravelBarWidth);
			const double narrow=Clamp((24.-sample.halfWidth)/12.,0.,1.);
			const double apron=Min(12.,config.rivers_gravelBarWidth*.6)*narrow;
			const double rise=(shelf-Min(apron,shelf)*.9)*config.rivers_bankSlope;
			const double envelope=sample.surface-config.rivers_bedDepth-reach.incision+rise+Max(0.0,bank-config.rivers_gravelBarWidth)*config.rivers_valleySideSlope;
			// 支谷同士の中間で遠い沢が尾根を切り落とさないよう、谷壁の外側で元の斜面へ戻す。
			const double reachOut = Min(extent, 105. + sample.halfWidth * 9.);
			const double t = Clamp((bank / reachOut - .35) / .65, 0., 1.);
			return bankHeight(Math::Lerp(Min(original,envelope), original, t*t*(3-2*t)));
		}
		const double blendStart=Min(GenerationSettings::get().rivers_bankBlendStart,extent*.3);
		const double blend=Clamp((bank-blendStart)/Max(1.0,extent-blendStart),0.0,1.0);
		const double cut=Math::Lerp(Min(original,target),original,blend*blend*(3-2*blend));
		const double lowland=Clamp((sample.surface+5-original)/5.0,0.0,1.0);
		const double fan=Sin(Math::Pi*Clamp(bank/extent,0.0,1.0));
		const double carved=cut+reach.alluvium*fan*lowland;
		return bankHeight(carved);
	}
	/// @brief 平野の広い緩流は両岸に堤防を持つ。
	static bool leveed(const Reach& reach)
	{
		const Vec3 delta=reach.end-reach.start;
		// 潮位に達した末端で堤防が河口を弧状に塞がないようにする。
		return reach.end.y > .1 && Min(reach.halfWidth,reach.endHalfWidth)>=32 && Abs(delta.y)/Max(.01,Vec2{delta.x,delta.z}.length())<.025 && Max(reach.start.y,reach.end.y)<180;
	}
	/// @brief 堤防の法尻から法尻までの範囲で、道路が下回ってはならない高さ（天端＋余裕）。範囲外は -∞。
	/// @details 川を渡る道路は堤防を切り通さず、前後の堤防の天端に載って橋へ入る。
	double leveeRoadFloor(Vec2 point) const
	{
		const auto sample=nearest(point); if (sample.reach<0 || !leveed(reaches[sample.reach])) { return -Math::Inf; }
		const double bank=sample.distance-sample.halfWidth;
		if (bank>kLeveeOuterToe) { return -Math::Inf; }
		return sample.surface+.25+GenerationSettings::get().rivers_leveeHeight+GenerationSettings::get().rivers_leveeBridgeMargin;
	}
	/// 水際から測った堤防の位置（m）。川表の法尻・天端の川側・天端の川裏側・川裏の法尻。
	static constexpr double kBenchStart=13,kLeveeInnerToe=25,kLeveeCrestInner=35,kLeveeCrestOuter=41,kLeveeOuterToe=52;
	static constexpr double kLeveeCenter=(kLeveeCrestInner+kLeveeCrestOuter)*.5;
	/// @brief 高水敷から天端までの、水面を基準とした高さ [m]。
	static double leveeHeightAt(double bank)
	{
		if (bank<kBenchStart) { return Math::Lerp(-.35,1.35,Clamp((bank-6.)/(kBenchStart-6.),0.,1.)); }
		const double ramp=Clamp((bank-kLeveeInnerToe)/(kLeveeCrestInner-kLeveeInnerToe),0.,1.);
		return Math::Lerp(1.35,.25+GenerationSettings::get().rivers_leveeHeight,ramp);
	}
private:
	static int64 key(int x,int z) { return static_cast<int64>(x)*0x100000000LL+static_cast<uint32>(z); }
	/// @brief 川1本と点の関係を求め、水際までの距離が最も近ければ結果を差し替える。
	/// @param limit 水際からこれより遠い川を除く [m]。
	void consider(int id,Vec2 point,Sample& result,double limit=Math::Inf) const
	{
		const auto& reach=reaches[id]; const Vec2 a{reach.start.x,reach.start.z},b{reach.end.x,reach.end.z},delta=b-a;
		const double t=Clamp((point-a).dot(delta)/Max(.01,delta.lengthSq()),0.0,1.0); const Vec2 center=a+delta*t;
		const double width=Math::Lerp(reach.halfWidth,reach.endHalfWidth,t);
		if (const double outer=width+Min(limit,result.distance-result.halfWidth)+1e-6; outer>=0 && point.distanceFromSq(center)>outer*outer) { return; }
		const double distance=point.distanceFrom(center);
		if (distance-width<result.distance-result.halfWidth) { result={center,distance,Math::Lerp(reach.start.y,reach.end.y,t),width,id}; }
	}
	static constexpr double kFineCell=64;
	/// @brief 細かい升の番号。索引の範囲外なら -1。
	int fineCell(Vec2 point) const
	{
		if (m_fineColumns==0 || !(point.x>=0 && point.y>=0 && point.x<m_fineColumns*kFineCell && point.y<m_fineRows*kFineCell)) { return -1; }
		return static_cast<int>(point.y/kFineCell)*m_fineColumns+static_cast<int>(point.x/kFineCell);
	}
	/// @brief 512m の升に入る川のうち、64m の升の中で最寄りになり得るものだけを残す。
	/// @details 水際までの距離は、点が r 動いても r＋川幅の変化より大きくは変わらない。升の中心での値から候補を安全側に絞るので、
	///   nearest() の結果は絞り込む前と一致する。候補の順序も変えない。
	void buildFineIndex(double width,double depth)
	{
		constexpr int kSplit=static_cast<int>(512/kFineCell);
		const int bucketColumns=Max(1,static_cast<int>(Ceil(width/512))),bucketRows=Max(1,static_cast<int>(Ceil(depth/512)));
		const int columns=bucketColumns*kSplit,rows=bucketRows*kSplit;
		Array<Array<int>> cells(static_cast<size_t>(columns)*rows);
		m_fineClearance.assign(cells.size(),std::numeric_limits<float>::max());
		ParallelJobs::run(bucketColumns*bucketRows,[&](int bucket)
		{
			const int bx=bucket%bucketColumns,bz=bucket/bucketColumns;
			const auto found=m_index.find(key(bx,bz)); if (found==m_index.end()) { return; }
			const double reachOut=kFineCell*.5*Math::Sqrt2+1e-3;
			Array<double> clearance(found->second.size());
			for (int row=0;row<kSplit;++row) { for (int column=0;column<kSplit;++column)
			{
				const int cell=(bz*kSplit+row)*columns+bx*kSplit+column;
				const Vec2 center{(bx*kSplit+column+.5)*kFineCell,(bz*kSplit+row+.5)*kFineCell};
				double upper=Math::Inf,lower=Math::Inf;
				for (size_t i=0;i<clearance.size();++i)
				{
					const auto& reach=reaches[found->second[i]]; Sample sample; consider(found->second[i],center,sample);
					const double slack=reachOut+Abs(reach.endHalfWidth-reach.halfWidth);
					clearance[i]=sample.distance-sample.halfWidth-slack; lower=Min(lower,clearance[i]); upper=Min(upper,clearance[i]+slack*2);
				}
				for (size_t i=0;i<clearance.size();++i) { if (clearance[i]<=upper) { cells[cell] << found->second[i]; } }
				m_fineClearance[cell]=static_cast<float>(lower-.01);
			} }
		});
		m_fineOffsets.assign(cells.size()+1,0);
		for (size_t i=0;i<cells.size();++i) { m_fineOffsets[i+1]=m_fineOffsets[i]+static_cast<uint32>(cells[i].size()); }
		m_fineIds.resize(m_fineOffsets.back());
		for (size_t i=0;i<cells.size();++i) { std::copy(cells[i].begin(),cells[i].end(),m_fineIds.begin()+m_fineOffsets[i]); }
		m_fineColumns=columns;m_fineRows=rows;
	}
	int m_fineColumns=0,m_fineRows=0;
	Array<uint32> m_fineOffsets; Array<int> m_fineIds; Array<float> m_fineClearance;
	HashTable<int64,Array<int>> m_index;
	Statistics m_statistics;
};
