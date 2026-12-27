#pragma once
#include "GenerationSettings.hpp"
#include <Siv3D.hpp>
#include "../debug/DebugLog.hpp"

/// @brief 縦断を地上・切土・盛土・高架の相対費用で選ぶ。費用は通貨ではなく比較用の単位。
namespace RailCostProfile
{
	struct Sample { Vec2 position; double ground=0,minimum=0,maximum=0,roadClearance=-1e9,underpass=1e9; };
	struct Result { Array<double> heights; double cost=Math::Inf; bool feasible=false; };
	/// @param tunnelScale トンネル区間の費用倍率（道路は断面が広いほど大きい）
	/// @param viaductScale 高架区間の費用倍率（道路は床版が広いほど大きい）
	inline double unitCost(double difference,double tunnelScale=1.0,double viaductScale=1.0)
	{
		if (difference < -GenerationSettings::get().railway_maximumCut) { return (GenerationSettings::get().railway_tunnelCost+Abs(difference)*GenerationSettings::get().railway_tunnelDepthCost)*tunnelScale; }
		if (difference<0) { return 1.0+Square(difference)*GenerationSettings::get().railway_cutCostSquared; }
		if (difference<=GenerationSettings::get().railway_maximumFill) { return 1.0+Square(difference)*GenerationSettings::get().railway_fillCostSquared; }
		return (GenerationSettings::get().railway_viaductBaseCost+difference*GenerationSettings::get().railway_viaductHeightCost+Square(difference)*GenerationSettings::get().railway_viaductHeightSquaredCost)*viaductScale;
	}
	/// @brief 始点（駅）の高さごとに、その先の縦断で最も安い費用を一度に求める。
	/// @param levelCount 始点と同じ高さに保つ先頭の標本数（ホームの区間）
	/// @param end 終点の高さ。none なら終点の高さも自由に選ぶ
	/// @return 成立する始点の高さと費用の組
	inline Array<std::pair<double,double>> costsByStartHeight(const Array<Sample>& samples,size_t levelCount,const Optional<double>& end,double grade)
	{
		Array<std::pair<double,double>> result; if (samples.size()<2) { return result; }
		constexpr double kSearchDepth=40;
		const double step=GenerationSettings::get().railway_profileHeightStep*.5,gradeCost=GenerationSettings::get().railway_gradeCost;
		double low=end.value_or(Math::Inf),high=end.value_or(-Math::Inf);
		for (const auto& sample : samples) { low=Min(low,Max(sample.minimum,sample.ground-kSearchDepth)); high=Max(high,sample.maximum); }
		const int origin=static_cast<int>(std::floor(low/step)),count=static_cast<int>(std::ceil(high/step))-origin+1;
		const auto allowed=[&](const Sample& sample,double height) { return height>=sample.minimum && height<=sample.maximum && (height>=sample.roadClearance || height<=sample.underpass); };
		Array<double> next(count,Math::Inf),current(count,Math::Inf);
		if (end) { next[Clamp(static_cast<int>(std::round(*end/step))-origin,0,count-1)]=0; }
		else { for (int level=0;level<count;++level) { if (allowed(samples.back(),(origin+level)*step)) { next[level]=0; } } }
		for (size_t i=samples.size()-1;i-->0;)
		{
			current.fill(Math::Inf); const double run=Max(.01,samples[i].position.distanceFrom(samples[i+1].position));
			const int delta=i+1<levelCount ? 0 : static_cast<int>(std::floor(run*grade/step+1e-6));
			for (int level=0;level<count;++level)
			{
				const double height=(origin+level)*step; if (!allowed(samples[i],height)) { continue; }
				double best=Math::Inf;
				for (int to=Max(0,level-delta);to<=Min(count-1,level+delta);++to) { best=Min(best,next[to]+run*gradeCost*Square((to-level)*step/run/grade)); }
				if (std::isfinite(best)) { current[level]=best+run*unitCost(height-samples[i].ground); }
			}
			current.swap(next);
		}
		for (int level=0;level<count;++level) { if (std::isfinite(next[level])) { result << std::pair{(origin+level)*step,next[level]}; } }
		return result;
	}
	using ConstructionCost = std::function<double(const Sample&, double)>;
	inline Result solve(const Array<Sample>& samples,double start,double end,double grade=GenerationSettings::get().railway_maximumGrade,
		const ConstructionCost& constructionCost = {},double tunnelScale=1.0,double viaductScale=1.0)
	{
		Result result; if (samples.size()<2) { return result; }
		const double step=GenerationSettings::get().railway_profileHeightStep;
		double low=Min(start,end),high=Max(start,end);
		for (const auto& sample : samples) { low=Min(low,sample.minimum); high=Max(high,sample.maximum); }
		const int origin=static_cast<int>(std::floor(low/step)),count=static_cast<int>(std::ceil(high/step))-origin+1;
		if (count>5000) { return result; }
		Array<double> previous(count,Math::Inf),next(count,Math::Inf);
		Array<int> parents(samples.size()*count,-1);
		const int first=static_cast<int>(std::round(start/step))-origin,last=static_cast<int>(std::round(end/step))-origin;
		previous[first]=0;
		for (size_t i=1;i<samples.size();++i)
		{
			next.fill(Math::Inf); const double run=samples[i].position.distanceFrom(samples[i-1].position);
			const int delta=static_cast<int>(std::ceil(run*grade/step))+1;
			int lower=Max(0,static_cast<int>(std::ceil(samples[i].minimum/step))-origin),upper=Min(count-1,static_cast<int>(std::floor(samples[i].maximum/step))-origin);
			if (i+1==samples.size()) { lower=upper=last; }
			for (int level=lower;level<=upper;++level)
			{
				if (i+1==samples.size() && level!=last) { continue; }
				const double elevation=i+1==samples.size() ? end : (origin+level)*step;
				if (elevation<samples[i].roadClearance && elevation>samples[i].underpass) { continue; }
				for (int from=Max(0,level-delta);from<=Min(count-1,level+delta);++from)
				{
					if (!std::isfinite(previous[from])) { continue; }
					const double previousHeight=i==1 ? start : (origin+from)*step;
					const double slope=(elevation-previousHeight)/Max(.01,run);
					if (Abs(slope)>grade+1e-8) { continue; }
					const double cost = previous[from] + run * (constructionCost
						? (constructionCost(samples[i-1], previousHeight) + constructionCost(samples[i], elevation)) * .5
						: unitCost(elevation-samples[i].ground,tunnelScale,viaductScale)+Square(slope/grade)*GenerationSettings::get().railway_gradeCost);
					if (cost<next[level]) { next[level]=cost; parents[i*count+level]=from; }
				}
			}
			previous.swap(next);
			bool any=false; for (const double value : previous) { any|=std::isfinite(value); }
			if (!any) { DBG_LOG(U"[RailProfileBlocked] sample={} run={} lower={} upper={} road={} start={} end={}"_fmt(i,run,samples[i].minimum,samples[i].maximum,samples[i].roadClearance,start,end)); return result; }
		}
		if (!std::isfinite(previous[last])) { return result; }
		result.feasible=true; result.cost=previous[last]; result.heights.resize(samples.size());
		int level=last;
		for (size_t i=samples.size();i-->0;) { result.heights[i]=(origin+level)*step; if (i>0) { level=parents[i*count+level]; } }
		result.heights.front()=start; result.heights.back()=end;
		// Remove quantisation ripples inside the feasible envelope without changing terminal levels.
		for (int pass=0;pass<40;++pass)
		{
			for (size_t i=1;i+1<samples.size();++i)
			{
				const double before=samples[i].position.distanceFrom(samples[i-1].position),after=samples[i].position.distanceFrom(samples[i+1].position);
				const double minimum=Max(samples[i].minimum,Max(result.heights[i-1]-before*grade,result.heights[i+1]-after*grade));
				const double maximum=Min(samples[i].maximum,Min(result.heights[i-1]+before*grade,result.heights[i+1]+after*grade));
				if (minimum<=maximum) { const double proposed=Clamp(result.heights[i]*.6+(result.heights[i-1]*after+result.heights[i+1]*before)/Max(1.0,before+after)*.4,minimum,maximum); if ((proposed>=samples[i].roadClearance || proposed<=samples[i].underpass)
						&& (!constructionCost || constructionCost(samples[i], proposed) <= constructionCost(samples[i], result.heights[i]))) { result.heights[i]=proposed; } }
			}
		}
		if (constructionCost)
		{
			result.cost = 0;
			for (size_t i = 1; i < samples.size(); ++i)
			{
				result.cost += samples[i].position.distanceFrom(samples[i-1].position) * .5
					* (constructionCost(samples[i-1], result.heights[i-1]) + constructionCost(samples[i], result.heights[i]));
			}
		}
		return result;
	}
}
