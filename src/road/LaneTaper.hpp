#pragma once
#include "RoadNetwork.hpp"

/// @brief 車線増減のある継ぎ目を、道路の登録方向に依存せず運転者の左から右へ並べる。
namespace LaneTaper
{
	inline float width(const Lane& lane,bool atA)
	{
		return atA ? lane.offsetA_R-lane.offsetA_L : lane.offsetB_R-lane.offsetB_L;
	}

	inline float lateral(const Lane& lane,bool atA)
	{
		return lane.centerAt(atA ? 0.f : 1.f)*(lane.dir==LaneDir::Forward ? 1.f : -1.f);
	}

	inline Array<int> ordered(const RoadEdge& edge,int nodeId,bool incoming)
	{
		const bool atA=edge.nodeA==nodeId;
		Array<int> ids;
		for (int i=0;i<static_cast<int>(edge.lanes.size());++i)
		{
			const auto& lane=edge.lanes[i];
			if (lane.allows(TransportMode::Road) && ((lane.dir==LaneDir::Forward)!=atA)==incoming) { ids << i; }
		}
		ids.sort_by([&](int a,int b) { return lateral(edge.lanes[a],atA)<lateral(edge.lanes[b],atA); });
		return ids;
	}

	/// @brief 片側の端を取り除いたとき、実際の通過接続が多く、横ずれの小さい列を残す。
	inline bool extraLeft(const RoadNode& node,const RoadEdge& from,const Array<int>& in,const RoadEdge& to,const Array<int>& out)
	{
		const auto cost=[&](bool left)
		{
			float sum=0;
			const size_t n=Min(in.size(),out.size());
			for (size_t i=0;i<n;++i)
			{
				const int a=in[i+(left ? in.size()-n : 0)], b=out[i+(left ? out.size()-n : 0)];
				const bool linked=node.laneConnections.any([&](const LaneConnection& link)
				{
					return link.fromEdgeId==from.id && link.toEdgeId==to.id && link.fromLaneIndex==a && link.toLaneIndex==b;
				});
				sum+=(linked ? 0.f : 100.f)+Abs(lateral(from.lanes[a],from.nodeA==node.id)-lateral(to.lanes[b],to.nodeA==node.id));
			}
			return sum;
		};
		return cost(true)<=cost(false);
	}

	/// @brief 通常車線が減る向き（運転者から見て右が正）と絞り始めまでの距離。
	struct LaneDrop { int side; float distance; };

	inline Optional<LaneDrop> ahead(const RoadNetwork& roads,const RoadEdge& edge,int index)
	{
		const auto& lane=edge.lanes[index];
		const bool forward=lane.dir==LaneDir::Forward;
		if (width(lane,!forward)<2.6f || Abs(width(lane,forward)-width(lane,!forward))>.05f) { return none; }
		const auto ids=ordered(edge,forward ? edge.nodeB : edge.nodeA,true);
		if (ids.size()<2 || (ids.front()!=index && ids.back()!=index)) { return none; }
		const int side=ids.front()==index ? 1 : -1;
		// 本線脇の変速車線は同じく幅ゼロで終わるが、境界は太破線で、減少予告の対象外。
		const auto ordinary=[&](const Lane& l)
		{
			return ((side>0)==(l.dir==LaneDir::Forward) ? l.lineRight : l.lineLeft)==LineType::DashedWhite;
		};
		if (!ordinary(lane)) { return none; }
		const auto* current=&edge;
		float distance=forward ? edge.cutoffB : edge.cutoffA;
		Optional<float> narrowing;
		for (int step=0;step<16 && distance<220.f;++step)
		{
			const auto& here=current->lanes[index];
			const auto* node=roads.getNode(here.dir==LaneDir::Forward ? current->nodeB : current->nodeA);
			if (!node || node->customMarkings || node->attachments.size()!=2 || node->transition!=NodeTransition::Blend) { break; }
			const auto* next=roads.getEdge(node->attachments[0].edgeId==current->id ? node->attachments[1].edgeId : node->attachments[0].edgeId);
			if (!next || !next->isRoadbedBuilt() || next->id==edge.id) { break; }
			const auto in=ordered(*current,node->id,true),out=ordered(*next,node->id,false);
			if (in.size()<2 || out.isEmpty() || (side>0 ? in.front() : in.back())!=index) { break; }
			if (in.size()>out.size())
			{
				if (in.size()!=out.size()+1 || extraLeft(*node,*current,in,*next,out)!=(side>0)) { break; }
				return LaneDrop{side,narrowing.value_or(distance-(current->nodeA==node->id ? current->cutoffA : current->cutoffB))};
			}
			if (in.size()!=out.size()) { break; }
			index=side>0 ? out.front() : out.back();
			const auto& candidate=next->lanes[index];
			if (!ordinary(candidate)) { break; }
			const bool atA=next->nodeA==node->id;
			const float change=width(candidate,!atA)-width(candidate,atA);
			if (change>.05f) { break; }
			if (change<-.05f && !narrowing) { narrowing=distance; }
			if (narrowing && width(candidate,!atA)<.1f) { return LaneDrop{side,*narrowing}; }
			distance+=next->length;
			if (!narrowing && distance>80.f) { break; }
			current=next;
		}
		return none;
	}
}
