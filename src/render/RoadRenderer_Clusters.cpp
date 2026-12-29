#include "RoadRenderer.hpp"
#include "MeshGeometry.hpp"
#include "MeshUploadSlices.hpp"
#include "../debug/DebugLog.hpp"

/// @file
/// @brief 近くの道路を一辺 256m の区画ごとにまとめて描く。描画命令の数は道路の本数ではなく区画と材質の数で決まる。

namespace
{
	constexpr int kClusterCells = 4;             ///< 1チャンクの一辺を分ける数
	constexpr double kClusterCell = static_cast<double>(CHUNK_SIZE) / kClusterCells;
	constexpr double kSettleSeconds = 0.3;       ///< 区画の道路がこの時間増えなければまとめる
	constexpr double kMaximumWaitSeconds = 2.0;  ///< 増え続けていても、この時間でいったんまとめる
	constexpr double kUploadBudgetMs = 1.0;
	constexpr size_t kMaximumJobs = 3;
	constexpr size_t kMaximumFarJobs = 8, kMaximumFarCells = 1024;
	constexpr uint64 kFarCellLifetimeFrames = 1800;
	constexpr size_t kSliceVertices = 49152, kSliceTriangles = 49152;

	/// @brief drawSurface が選ぶシェーダの種類。
	int surfaceShader(const PartMeshEntry& entry)
	{
		if (entry.asphalt) { return 1; }
		return entry.materialType == RoadPartType::Sidewalk || entry.materialType == RoadPartType::Curb ? 2 : 0;
	}
}

int64 RoadRenderer::clusterKey(Vec3 position)
{
	return chunkCoordToKey({static_cast<int>(Floor(position.x / kClusterCell)), static_cast<int>(Floor(position.z / kClusterCell))});
}

void RoadRenderer::markClusterReady(int64 owner, Vec3 position)
{
	if (m_clusterSlots.contains(owner)) { return; }
	const int64 cell = clusterKey(position);
	m_clusterSlots[owner] = ClusterSlot{cell, false};
	touchCluster(m_clusters[cell]);
	m_clusters[cell].owners.insert(owner);
}

void RoadRenderer::touchCluster(RoadCluster& cluster)
{
	const double now = m_clusterClock.sF();
	if (!cluster.dirty) { cluster.dirtySince = now; }
	cluster.dirty = true;
	cluster.changedAt = now;
	++cluster.revision;
}

void RoadRenderer::releaseFromCluster(int64 owner)
{
	const auto slot = m_clusterSlots.find(owner);
	if (slot == m_clusterSlots.end()) { return; }
	auto& cluster = m_clusters[slot->second.cell];
	const bool merged = slot->second.merged;
	m_clusterSlots.erase(owner);
	cluster.owners.erase(owner);
	if (merged)
	{
		// 1本でも変わったら区画の束を捨て、作り直すまでは道路ごとに描く。
		cluster.batches.clear();
		for (const int64 other : cluster.owners) { m_clusterSlots.at(other).merged = false; }
	}
	touchCluster(cluster);
}

void RoadRenderer::clearClusters()
{
	m_clusters.clear();
	m_clusterSlots.clear();
	m_clusterJobs.clear();
}

RoadRenderer::ClusterResult RoadRenderer::mergeCluster(const Array<ClusterPiece>& pieces)
{
	struct Group { ClusterBatch batch; MeshData data; };
	Array<Group> groups;
	for (const auto& piece : pieces)
	{
		auto group = std::find_if(groups.begin(), groups.end(), [&](const Group& candidate)
		{
			const auto& visual = candidate.batch.visual;
			return candidate.batch.castsShadow == piece.castsShadow && visual.texture == piece.visual.texture
				&& visual.color == piece.visual.color && surfaceShader(visual) == surfaceShader(piece.visual);
		});
		if (group == groups.end()) { groups << Group{ClusterBatch{piece.visual, piece.castsShadow}, {}}; group = groups.end() - 1; }
		MeshGeometry::appendMeshData(group->data, *piece.data);
	}
	ClusterResult result;
	for (auto& group : groups)
	{
		for (auto& slice : MeshUploadSlices::split(std::move(group.data), kSliceVertices, kSliceTriangles))
		{
			result.batches << group.batch;
			result.meshes << std::move(slice);
		}
	}
	return result;
}

void RoadRenderer::startClusterJob(int64 cell, RoadCluster& cluster)
{
	ClusterJob job;
	job.cell = cell; job.revision = cluster.revision;
	Array<ClusterPiece> pieces;
	const auto addLines = [&](const Array<LaneLineBatch>& batches, bool castsShadow)
	{
		for (const auto& batch : batches)
		{
			if (!batch.source) { continue; }
			PartMeshEntry visual; visual.color = batch.color; visual.asphalt = false;
			pieces << ClusterPiece{batch.source, std::move(visual), castsShadow};
		}
	};
	const auto addSurfaces = [&](const Array<PartMeshEntry>& entries)
	{
		for (const auto& entry : entries)
		{
			if (!entry.source) { continue; }
			PartMeshEntry visual; visual.color = entry.color; visual.texture = entry.texture;
			visual.materialType = entry.materialType; visual.asphalt = entry.asphalt;
			pieces << ClusterPiece{entry.source, std::move(visual), true};
		}
	};
	for (const int64 owner : cluster.owners)
	{
		job.owners << owner;
		const int id = static_cast<int>(owner / 2);
		if (owner % 2 != 0)
		{
			addSurfaces(m_nodeCapCache.at(id));
			addLines(m_markingCacheByNode.at(static_cast<int64>(id) * 2 + 1), false);
		}
		else
		{
			addSurfaces(m_partMeshCache.at(id));
			addLines(m_markingCacheByEdge.at(id), false);
			addLines(m_streetFurnitureCache.at(id), true);
		}
	}
	job.future = std::async(std::launch::async, [pieces = std::move(pieces)] { return mergeCluster(pieces); });
	m_clusterJobs << std::move(job);
}

void RoadRenderer::updateClusters()
{
	if (!m_asyncDetails) { return; }
	const Stopwatch timer{StartImmediately::Yes};
	for (size_t index = 0; index < m_clusterJobs.size();)
	{
		auto& job = m_clusterJobs[index];
		if (!job.result)
		{
			if (job.future.wait_for(std::chrono::seconds{0}) != std::future_status::ready) { ++index; continue; }
			job.result = job.future.get();
		}
		const auto found = m_clusters.find(job.cell);
		if (found == m_clusters.end() || found->second.revision != job.revision) { m_clusterJobs.erase(m_clusterJobs.begin() + index); continue; }
		auto& result = *job.result;
		while (job.uploaded < result.meshes.size() && timer.msF() < kUploadBudgetMs)
		{
			const Mesh mesh{result.meshes[job.uploaded]};
			result.batches[job.uploaded].visual.meshPair = {mesh, mesh};
			result.meshes[job.uploaded++] = {};
		}
		if (job.uploaded < result.meshes.size()) { break; }
		auto& cluster = found->second;
		cluster.batches = std::move(result.batches);
		cluster.dirty = false;
		for (const int64 owner : job.owners) { m_clusterSlots.at(owner).merged = true; }
		m_clusterJobs.erase(m_clusterJobs.begin() + index);
		++m_geometryRevision;
	}
	const double now = m_clusterClock.sF();
	for (auto& [cell, cluster] : m_clusters)
	{
		if (m_clusterJobs.size() >= kMaximumJobs) { break; }
		if (!cluster.dirty || cluster.owners.empty()) { continue; }
		if (now - cluster.changedAt < kSettleSeconds && now - cluster.dirtySince < kMaximumWaitSeconds) { continue; }
		if (m_clusterJobs.any([key = cell](const ClusterJob& job) { return job.cell == key; })) { continue; }
		// 増え続ける区画が毎回作り直しにならないよう、待ち時間を数え直す。
		cluster.dirtySince = now;
		startClusterJob(cell, cluster);
	}
}

void RoadRenderer::drawClusters(const ViewFrustum& frustum)
{
	m_clusterDrawCalls = 0;
	if (m_clusterSlots.empty()) { return; }
	++m_clusterFrame;
	for (const auto& visible : m_visibleRoads)
	{
		if (!visible.close) { continue; }
		const auto slot = m_clusterSlots.find(static_cast<int64>(visible.id) * 2 + (visible.node ? 1 : 0));
		if (slot == m_clusterSlots.end() || !slot->second.merged) { continue; }
		auto& cluster = m_clusters.at(slot->second.cell);
		if (cluster.drawnFrame == m_clusterFrame) { continue; }
		cluster.drawnFrame = m_clusterFrame;
		for (const auto& batch : cluster.batches)
		{
			const auto& mesh = batch.visual.meshPair.detail;
			if (!frustum.intersects(mesh.boundingSphere())) { continue; }
			// 路面標示は影を作らず、縁石・ガードレールなどの立体物だけが影を作る。
			if (!batch.castsShadow) { drawMarking(mesh, batch.visual.color); }
			else { drawSurface(batch.visual, mesh); }
			++m_clusterDrawCalls;
		}
	}
}

bool RoadRenderer::drawnByCluster(int64 owner) const
{
	const auto slot = m_clusterSlots.find(owner);
	return slot != m_clusterSlots.end() && slot->second.merged && m_clusters.at(slot->second.cell).drawnFrame == m_clusterFrame;
}

void RoadRenderer::renderClusterShadows(Vec3 focus, double radius) const
{
	for (const auto& [cell, cluster] : m_clusters)
	{
		for (const auto& batch : cluster.batches)
		{
			if (!batch.castsShadow) { continue; }
			const auto sphere = batch.visual.meshPair.detail.boundingSphere();
			const Vec2 delta{sphere.center.x - focus.x, sphere.center.z - focus.z};
			if (delta.lengthSq() > Square(radius + sphere.r)) { continue; }
			batch.visual.meshPair.detail.draw(ColorF{1});
		}
	}
}

void RoadRenderer::startFarCellJob(int64 cell, FarCell& state)
{
	if (state.revision != 0 || m_farCellJobs.size() >= kMaximumFarJobs) { return; }
	const int x = static_cast<int>(cell >> 32), z = static_cast<int>(static_cast<uint32>(cell));
	const auto chunkOf = [](int value) { return static_cast<int>(Floor(static_cast<double>(value) / kClusterCells)); };
	const auto owners = m_overviewOwners.find(chunkCoordToKey({chunkOf(x), chunkOf(z)}));
	if (owners == m_overviewOwners.end()) { return; }
	Array<OverviewPart> parts;
	for (const int64 owner : owners->second)
	{
		if (const auto source = m_overviewSources.find(owner); source != m_overviewSources.end() && source->second.cell == cell) { parts.append(source->second.parts); }
	}
	state.revision = ++m_farRevision;
	m_farCellJobs << FarCellJob{cell, state.revision, std::async(std::launch::async, [parts = std::move(parts)] { return mergeParts(parts); })};
}

void RoadRenderer::updateFarCells()
{
	++m_farFrame;
	m_farDrawCalls = 0;
	const Stopwatch timer{StartImmediately::Yes};
	for (size_t index = 0; index < m_farCellJobs.size() && timer.msF() < kUploadBudgetMs;)
	{
		auto& job = m_farCellJobs[index];
		if (job.future.wait_for(std::chrono::seconds{0}) != std::future_status::ready) { ++index; continue; }
		const auto groups = job.future.get();
		if (const auto found = m_farCells.find(job.cell); found != m_farCells.end() && found->second.revision == job.revision)
		{
			for (const auto& group : groups)
			{
				if (group.data.indices.isEmpty()) { continue; }
				found->second.batches << group.visual.entry(Mesh{group.data});
			}
			found->second.ready = true;
		}
		m_farCellJobs.erase(m_farCellJobs.begin() + index);
	}
	// 通り過ぎた区画の束は、しばらく描かなければ手放す。
	if (m_farCells.size() > kMaximumFarCells)
	{
		for (auto it = m_farCells.begin(); it != m_farCells.end();)
		{
			if (it->second.ready && it->second.frame + kFarCellLifetimeFrames < m_farFrame) { m_farCells.erase(it++); }
			else { ++it; }
		}
	}
}

bool RoadRenderer::drawFarCell(int64 cell, const ViewFrustum& frustum, Vec3 cameraPos)
{
	auto& state = m_farCells[cell];
	if (state.frame == m_farFrame) { return state.drawn; }
	state.frame = m_farFrame;
	state.drawn = false;
	if (!state.ready) { startFarCellJob(cell, state); return false; }
	for (const auto& batch : state.batches)
	{
		// 一部でも詳細を描く距離に入る区画は、道路ごとに描き分ける。
		const auto sphere = batch.meshPair.detail.boundingSphere();
		if (cameraPos.distanceFrom(sphere.center) - sphere.r < kLodDist) { return false; }
	}
	for (const auto& batch : state.batches)
	{
		if (!frustum.intersects(batch.meshPair.detail.boundingSphere())) { continue; }
		drawSurface(batch, batch.meshPair.detail); ++m_farDrawCalls;
	}
	return state.drawn = true;
}
