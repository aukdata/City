#pragma once
#include "../road/RoadTypes.hpp"
#include "../road/RoadNetwork.hpp"
#include "../road/RoadMarkingGenerator.hpp"

/// @brief シミュレーション用の軽量道路グラフ（位置情報を持たない）
/// @details RoadNetwork からエッジ長・速度制限・車線構造のみを抽出する。
///   バックグラウンドの Sim スレッドが経路探索・車両物理に使用する。
///   メインスレッドで RoadNetwork を編集した後、rebuild() で再構築し shared_ptr でスワップする。
struct SimGraph
{
	// RoadNetwork から走行・探索に必要な最小情報だけを切り出し、SimThread で安全に共有できる形にする。
	/// @brief エッジのシミュレーション用データ
	struct Edge
	{
		int      id       = -1;
		int      nodeA    = -1;
		int      nodeB    = -1;
		float    length   = 0.0f;      ///< 弧長 [m]
		float    speedLimit = 60.0f;   ///< 制限速度 [km/h]
		float    congestion = 0.0f;    ///< 渋滞度 [0,1]
		RoadType roadType = RoadType::LocalRoad;
		EdgeState edgeState = EdgeState::Open;
		Array<RoadPart> parts;         ///< 道路部品（走行可否判定に使用）
		Array<Lane> lanes;             ///< 車線構造（走行可否・方向判定に使用）
		float    tangentAngleA = 0.0f; ///< nodeA 端のベジェ接線角 [rad] (atan2(tz,tx))
		float    tangentAngleB = 0.0f; ///< nodeB 端のベジェ接線角 [rad]

		Optional<float> stopLineA; ///< nodeA 側の路盤の切り口から停止線までの距離 [m]（停止線がなければ none）
		Optional<float> stopLineB; ///< nodeB 側の路盤の切り口から停止線までの距離 [m]

		/// @brief 路盤パーツが建設済みかどうか
		[[nodiscard]] bool isRoadbedBuilt() const
		{
			if (edgeState != EdgeState::Open && edgeState != EdgeState::Existing) return false;
			for (const auto& p : parts)
				if (p.type == RoadPartType::Roadbed && p.build == BuildState::Built) return true;
			return false;
		}
	};

	/// @brief ノードのシミュレーション用データ
	struct Node
	{
		int        id = -1;
		Array<int> edgeIds;   ///< 接続エッジ ID リスト
		HashTable<int, TrafficControl> edgeControl;  ///< edgeId → 交通規制
		Array<LaneConnection> laneConnections;  ///< 交差点内の車線接続（旋回パス）
	};

	IdTable<Edge> edges;
	IdTable<Node> nodes;

	/// @brief RoadNetwork から SimGraph を構築する
	static SimGraph build(const RoadNetwork& network)
	{
		// 全件再構築ではエッジとノードを最初から作り直し、接線角も含めて完全なスナップショットを作る。
		SimGraph g;

		for (const auto& edge : network.edges())
		{
			if (edge.id < 0) continue;
			g.edges[edge.id] = snapshotEdge(edge, network);
		}

		for (const auto& node : network.nodes())
		{
			if (node.id < 0) continue;
			g.nodes[node.id] = snapshotNode(node);
		}

		g.indexRestAreas(network);
		return g;
	}

	/// @brief 指定ノード周辺のエッジ・ノードだけ差分更新する
	void updateAround(const Array<int>& dirtyNodeIds, const RoadNetwork& network)
	{
		// 局所編集時は影響ノードと隣接エッジだけ更新し、全体再構築より軽く同期を取り直す。
		// 変更ノードに接続するエッジを収集
		HashSet<int> edgeIds;
		HashSet<int> nodeIds;
		for (const int nid : dirtyNodeIds)
		{
			nodeIds.insert(nid);
			if (const auto* previous = getNode(nid))
			{
				for (const int id : previous->edgeIds)
				{
					edgeIds.insert(id);
					if (const auto* edge = getEdge(id))
					{
						nodeIds.insert(edge->nodeA);
						nodeIds.insert(edge->nodeB);
					}
				}
			}
			const RoadNode* rn = network.getNode(nid);
			if (rn)
			{
				for (const auto& att : rn->attachments)
				{
					edgeIds.insert(att.edgeId);
					const RoadEdge* re = network.getEdge(att.edgeId);
					if (re)
					{
						nodeIds.insert(re->nodeA);
						nodeIds.insert(re->nodeB);
					}
				}
			}
			else
			{
				// 削除されたノード
				nodes.erase(nid);
			}
		}

		// エッジを更新
		for (const int eid : edgeIds)
		{
			const RoadEdge* re = network.getEdge(eid);
			if (!re) { edges.erase(eid); continue; }
			nodeIds.insert(re->nodeA);
			nodeIds.insert(re->nodeB);
			edges[eid] = snapshotEdge(*re, network);
		}

		// ノードを更新
		for (const int nid : nodeIds)
		{
			const RoadNode* rn = network.getNode(nid);
			if (!rn) { nodes.erase(nid); continue; }
			nodes[nid] = snapshotNode(*rn);
		}
		indexRestAreas(network);
	}

	/// @brief 駐車目的のない一般経路が本線渋滞時に休憩施設へ流れ込むのを防ぐ。
	HashSet<int> restEntrances, restAisles;
	HashTable<int,int> restFreight; ///< 店舗側の通路から、同じ分流・合流を持つ大型車通路を引く。
	void indexRestAreas(const RoadNetwork& network)
	{
		restEntrances.clear(); restAisles.clear(); restFreight.clear();
		// 分岐間の通路は片方向。IDの連番や地点名に頼らず、保存後も接続から組を復元する。
		const auto adjacent=[&](const Edge* edge,bool before)
		{
			const auto* node=edge ? getNode(before ? edge->nodeA : edge->nodeB) : nullptr;
			if (!node) { return static_cast<const Edge*>(nullptr); }
			for (int id : node->edgeIds)
			{
				const auto* e=getEdge(id);
				if (e && e->id!=edge->id && e->roadType==RoadType::Expressway && e->lanes.size()==1
					&& (before ? e->nodeB : e->nodeA)==node->id) { return e; }
			}
			return static_cast<const Edge*>(nullptr);
		};
		for (const auto& object : network.objects())
		{
			if (object.id<0 || object.type!=RoadObjectType::ServiceArea) { continue; }
			const auto* shop=getEdge(object.parentEdgeId);
			const auto* in=adjacent(shop,true);
			const auto* out=adjacent(shop,false);
			if (!in || !out) { continue; }
			const auto* split=getNode(in->nodeA);
			const auto* ramp=adjacent(in,true);
			if (!split || !ramp) { continue; }
			restEntrances.insert(ramp->id);
			restAisles.insert(shop->id);
			for (int id : split->edgeIds)
			{
				const auto* fork=getEdge(id);
				if (!fork || fork==in || fork->nodeA!=split->id) { continue; }
				const auto* truck=adjacent(fork,false);
				const auto* merge=adjacent(truck,false);
				if (!merge || merge->nodeB!=out->nodeB) { continue; }
				restFreight[shop->id]=truck->id;
				restAisles.insert(truck->id);
			}
		}
	}

	/// @brief 全エッジ ID リストを返す
	Array<int> edgeIds() const
	{
		Array<int> ids;
		for (const auto& [id, e] : edges) ids << id;
		return ids;
	}

	/// @brief エッジを取得する（存在しなければ nullptr）
	const Edge* getEdge(int id) const
	{
		const auto it = edges.find(id);
		return (it != edges.end()) ? &it->second : nullptr;
	}

	/// @brief ノードを取得する（存在しなければ nullptr）
	const Node* getNode(int id) const
	{
		const auto it = nodes.find(id);
		return (it != nodes.end()) ? &it->second : nullptr;
	}

private:
	/// @brief 全件更新と局所更新で同じエッジ情報を抽出する。
	static Edge snapshotEdge(const RoadEdge& edge, const RoadNetwork& network)
	{
		Edge se;
		se.id         = edge.id;
		se.nodeA      = edge.nodeA;
		se.nodeB      = edge.nodeB;
		se.length     = edge.length;
		se.speedLimit = edge.speedLimit;
		se.congestion = edge.congestion;
		se.roadType   = edge.roadType;
		se.edgeState  = edge.edgeState;
		se.parts      = edge.parts;
		se.lanes      = edge.lanes;

		// ベジェ接線角を計算（ターン判定用）
		if (const auto bez = network.getBezier(edge.id))
		{
			const Vec3 tA = bez->tangentAt(0.0f);
			const Vec3 tB = bez->tangentAt(bez->totalLength);
			se.tangentAngleA = static_cast<float>(Math::Atan2(tA.x, tA.z));
			se.tangentAngleB = static_cast<float>(Math::Atan2(tB.x, tB.z));
		}
		se.stopLineA = RoadMarkingGenerator::approachAt(network, edge, edge.nodeA).stopLine;
		se.stopLineB = RoadMarkingGenerator::approachAt(network, edge, edge.nodeB).stopLine;
		return se;
	}

	/// @brief ノードの接続と規制を一つの読取り専用スナップショットへまとめる。
	static Node snapshotNode(const RoadNode& node)
	{
		Node sn;
		sn.id      = node.id;
		sn.edgeIds = node.edgeIds();
		for (const auto& att : node.attachments)
			sn.edgeControl[att.edgeId] = att.control;
		sn.laneConnections = node.laneConnections;
		return sn;
	}
};
