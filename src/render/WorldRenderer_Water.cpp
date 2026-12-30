#include "WorldRenderer.hpp"
#include "SourceWaterGeometry.hpp"
#include "../debug/DebugLog.hpp"
#include <array>
#include <cstring>
#include "../sim/ParallelJobs.hpp"

namespace SourceWaterGeometry
{
	/// @brief Shared world lattice clips the water against the actual uncarved terrain.
	MeshData build(const World& world, double originX, double originZ, int cells, double step, int mode, LatticeCache* cache)
	{
		const auto& water = *world.sourceWater();
		if (mode==2 && step>16 && !water.channels().empty())
		{
			// 断面は水路ごとに独立しているので、並列に求めてから順に並べる。
			const int count=static_cast<int>(water.channels().size());
			Array<Optional<std::array<Vertex3D,4>>> sections(count);
			constexpr int kBatch=128;
			ParallelJobs::run((count+kBatch-1)/kBatch,[&](int batch)
			{
				for (int channel=batch*kBatch;channel<Min(count,(batch+1)*kBatch);++channel)
				{
					const auto index=static_cast<std::size_t>(channel);
					if (water.channelDepth(index)<=.003) { continue; }
					const auto& c=water.channels()[index];
					const double speed=water.channelFlow(index)/Max(.01,(c.width0+c.width1)*.5*water.channelDepth(index));
					const Vec2 delta{c.x1-c.x0,c.z1-c.z0};const Vec2 right{delta.y,-delta.x};const auto normal=right.normalized(),flow=delta.normalized();
					std::array<Vertex3D,4> corners;size_t slot=0;
					for (const bool end:{false,true}) { for (const int side:{-1,1})
					{
						const Vec2 center=end ? Vec2{c.x1,c.z1} : Vec2{c.x0,c.z0};const auto p=center+normal*(end ? c.width1 : c.width0)*.5*side;
						const auto sample=water.sample(p.x,p.y,world.waterBedHeight(p.x,p.y));
						corners[slot++]=Vertex3D{Float3{static_cast<float>(p.x),static_cast<float>(sample.head+.01),static_cast<float>(p.y)},Float3{static_cast<float>(flow.x),1+static_cast<float>(Clamp(speed,0.0,4.0)),static_cast<float>(flow.y)},Float2{static_cast<float>(sample.depth),8}};
					} }
					sections[index]=corners;
				}
			});
			MeshData strips;
			for (const auto& section:sections)
			{
				if (!section) { continue; }
				const uint32 first=static_cast<uint32>(strips.vertices.size());
				strips.vertices.insert(strips.vertices.end(),section->begin(),section->end());
				strips.indices << TriangleIndex32{first,first+2,first+1} << TriangleIndex32{first+1,first+2,first+3};
			}
			return strips;
		}
		const int corners = cells+1;
		MeshData data;
		data.vertices.resize(static_cast<size_t>(corners)*corners);
		// 水位が変わっても、同じ水際の頂点に近い河道は変わらない。
		const int side = 4*cells + 1;
		Array<uint32> refined;
		const bool cached=cache && mode==2 && !water.channels().empty();
		if (cached && (cache->owner!=&water || cache->side!=side))
		{
			const size_t nodes=static_cast<size_t>(side)*side;
			cache->owner=&water;cache->side=side;
			cache->reach.assign(nodes,-2);cache->first.assign(nodes,0);cache->count.assign(nodes,0);cache->candidates.clear();
		}
		const double bankSlope = GenerationSettings::get().rivers_bankSlope;
		// 浅瀬の途中で4mと16mの補間を切り替えると水色が格子ごとに変わる。
		const double shallows = GenerationSettings::get().rivers_bedDepth * .95;
		const auto vertexAt=[&](double wx,double wz,int hx,int hz)
		{
			const double bed=world.waterBedHeight(wx,wz);
			size_t node=0;
			if (cached)
			{
				node=static_cast<size_t>(hz)*cache->side+hx;
				if (cache->reach[node]==-2)
				{
					cache->first[node]=static_cast<uint32>(cache->candidates.size());
					water.channelCandidates(wx,wz,cache->candidates);
					cache->count[node]=static_cast<uint32>(cache->candidates.size())-cache->first[node];
					cache->reach[node]=world.rivers().nearest({wx,wz}).reach;
				}
			}
			const auto sample=mode==1 ? SourceWater::Sample{0.0,-bed,true}
				: cached ? water.sampleCandidates(wx,wz,bed,cache->candidates.data()+cache->first[node],cache->candidates.data()+cache->first[node]+cache->count[node])
				: water.sample(wx,wz,bed);
			Vertex3D vertex;
			vertex.pos={static_cast<float>(wx),static_cast<float>(sample.head+0.01),static_cast<float>(wz)};
			// 水際の水平距離を河岸の勾配で水深に換算する。陸側だけ大きな負値だと
			// 三角形ごとに浅瀬の補間が偏り、斜めの川に鋸歯状の切れ込みができる。
			const double depth = Min(sample.head - bed, sample.bankDistance * bankSlope);
			vertex.normal={0,1,0};vertex.tex={static_cast<float>(depth),mode==1 ? -1.f : 0.f};
			// 河口に入り込むにつれて外海の砕波は消える。河口で曲がる流路でも岸の向きに依存しない。
			if (mode==1 && depth>-.8 && depth<4. && !water.channels().empty())
			{
				const auto river=world.rivers().nearest({wx,wz},48.);
				if (river.reach>=0)
				{
					vertex.tex.y=static_cast<float>(-.1-.9*Clamp((river.distance-river.halfWidth+6.)/46.,0.,1.));
				}
			}
			// 外海の頂点を陸水の縁にも流用すると、海面の上に格子幅の三角形が二重に載る。
			if (mode==2 && sample.ocean)
			{
				vertex.tex={-.05f,8.f};
				return vertex;
			}
			if (mode==2 && !water.channels().empty())
			{
				const RiverNetwork::Sample river=cached ? RiverNetwork::Sample{.reach=cache->reach[node]} : world.rivers().nearest({wx,wz});
				if (river.reach>=0)
				{
					const auto& reach=world.rivers().reaches[river.reach];
					const auto flow=Vec2{reach.end.x-reach.start.x,reach.end.z-reach.start.z}.normalized();
					// Interpolate direction vectors across bends without wrapping an angle at +/- pi.
					vertex.tex.y=8;vertex.normal.x=static_cast<float>(flow.x);vertex.normal.z=static_cast<float>(flow.y);
					const auto index=static_cast<std::size_t>(river.reach);const auto& channel=water.channels()[index];
					const double speed=water.channelFlow(index)/Max(.01,(channel.width0+channel.width1)*.5*water.channelDepth(index));
					vertex.normal.y=1+static_cast<float>(Clamp(speed,0.0,4.0));
				}
			}
			return vertex;
		};
		const auto fillRow=[&](int z)
		{
			for (int x=0;x<=cells;++x)
			{
				data.vertices[static_cast<size_t>(z)*corners+x]=vertexAt(originX+x*step,originZ+z*step,4*x,4*z);
			}
		};
		// 初回は水路の候補を1つの配列へ書き足すので、順に計算する。
		if (cached && cache->candidates.empty()) { for (int z=0;z<=cells;++z) { fillRow(z); } }
		else { ParallelJobs::run(corners,fillRow,8); }
		for (int z=0; z<cells; ++z)
		{
			for (int x=0; x<cells; ++x)
			{
				const double wx=originX+(x+0.5)*step, wz=originZ+(z+0.5)*step;
				const bool sea=water.ocean(static_cast<int>(wx/water.grid().cellSize),static_cast<int>(wz/water.grid().cellSize));
				if (mode==2 && sea) { continue; }
				const uint32 a=static_cast<uint32>(z*corners+x), b=a+1, c=a+corners, d=c+1;
				const float minimum=Min({data.vertices[a].tex.x,data.vertices[b].tex.x,data.vertices[c].tex.x,data.vertices[d].tex.x});
				const float maximum=Max({data.vertices[a].tex.x,data.vertices[b].tex.x,data.vertices[c].tex.x,data.vertices[d].tex.x});
				// 128mの水収支セルの中心が陸でも、海側の一角は海面下にある。
				// 外海に続く頂点を持つ升だけ海面を延ばし、内陸の窪地や河床を海にしない。
				if (mode==1 && !sea)
				{
					if (maximum<=.002f) { continue; }
					const auto marine=[&](uint32 index)
					{
						const auto& v=data.vertices[index];
						if (v.tex.x<=.002f) { return false; }
						if (world.getBiome(v.pos.x,v.pos.z)==BiomeType::Ocean) { return true; }
						// 河口の海面下に掘った河床では、陸水が薄くなる区間の下まで海を延ばす。
						const auto reach=world.rivers().nearest({v.pos.x,v.pos.z},32.);
						return reach.reach>=0 && reach.surface<1.6 && reach.distance<reach.halfWidth+16.;
					};
					if (!marine(a) && !marine(b) && !marine(c) && !marine(d)) { continue; }
				}
				// 海岸も通常視点では地表と同じ16m。沖は粗いままにする。
				const bool beach = mode==1 && step>=64. && minimum<6.f;
				const bool shore = mode == 2 && step == 16.0 && !water.channels().empty() && minimum <= shallows;
				if (shore && maximum <= .002f)
				{
					constexpr double kNarrow = 9.; // 半幅 [m]。
					const double radius = step * Math::Sqrt2 * .5;
					const auto river = world.rivers().nearest({wx,wz}, radius + kNarrow * .5);
					if (river.reach < 0 || river.halfWidth >= kNarrow || river.distance > river.halfWidth * 1.5 + radius) { continue; }
				}
				if (!shore && !beach)
				{
					if (mode != 2 || maximum > .002f) { data.indices << TriangleIndex32{a,c,b} << TriangleIndex32{b,c,d}; }
					continue;
				}
				// 沢と河岸は4m、砂浜は16m。隣の升との境界には同じ頂点を使う。
				if (refined.isEmpty()) { refined.assign(static_cast<size_t>(side) * side, 0); }
				std::array<uint32, 25> ids{};
				constexpr int divisions = 4, stride = divisions + 1;
				for (int row = 0; row <= divisions; ++row) for (int col = 0; col <= divisions; ++col)
				{
					const int u = 4*x + col, v = 4*z + row;
					auto& id = ids[row*stride + col];
					if (u%4 == 0 && v%4 == 0) { id = static_cast<uint32>((v/4)*corners + u/4); continue; }
					auto& stored = refined[v*side + u];
					if (!stored)
					{
						stored = static_cast<uint32>(data.vertices.size());
						data.vertices << vertexAt(originX + u*step*.25, originZ + v*step*.25, u, v);
					}
					id = stored;
				}
				for (int row = 0; row < divisions; ++row) for (int col = 0; col < divisions; ++col)
				{
					const int i = row*stride + col;
					const uint32 p = ids[i], q = ids[i+1], r = ids[i+stride], s = ids[i+stride+1];
					if (Max({data.vertices[p].tex.x,data.vertices[q].tex.x,data.vertices[r].tex.x,data.vertices[s].tex.x}) <= .002f) { continue; }
					data.indices << TriangleIndex32{p,r,q} << TriangleIndex32{q,r,s};
				}
			}
		}
		// Finite differences supply gentle flow-aligned highlights without another simulation field.
		for (int z=0; z<=cells; ++z)
		{
			for (int x=0; x<=cells; ++x)
			{
				auto& vertex=data.vertices[static_cast<size_t>(z)*corners+x];
				const auto& left=data.vertices[static_cast<size_t>(z)*corners+Max(0,x-1)];
				const auto& right=data.vertices[static_cast<size_t>(z)*corners+Min(cells,x+1)];
				const auto& back=data.vertices[static_cast<size_t>(Max(0,z-1))*corners+x];
				const auto& front=data.vertices[static_cast<size_t>(Min(cells,z+1))*corners+x];
				if (vertex.tex.y<=4 && vertex.tex.x>0.002f && left.tex.x>0.002f && right.tex.x>0.002f && back.tex.x>0.002f && front.tex.x>0.002f)
				{
					vertex.normal=Float3{-(right.pos.y-left.pos.y)/static_cast<float>(step*2),1,-(front.pos.y-back.pos.y)/static_cast<float>(step*2)}.normalized();
				}
			}
		}
		return data;
	}
}

namespace SourceWaterGeometry
{
	namespace
	{
		/// @brief Heights read by a chunk's lattice: its own chunk and the +x/+z neighbours for the far edges.
		/// A missing chunk falls back to the fixed generated terrain, recorded as an empty block.
		void collectGround(const World& world,Point chunk,Array<float>& out)
		{
			out.clear();
			for (const Point offset:{Point{0,0},Point{1,0},Point{0,1},Point{1,1}})
			{
				const auto* source=world.getChunk(chunk+offset);
				out << static_cast<float>(source ? source->heightMap.num_elements() : 0);
				if (source) { out.insert(out.end(),source->heightMap.begin(),source->heightMap.end()); }
			}
		}

		void collectStages(const SourceWater& water,const Array<uint32>& channels,Array<double>& out)
		{
			out.clear();
			for (const uint32 index:channels) { out << water.channelDepth(index) << water.channelFlow(index); }
		}

		bool sameBits(const auto& a,const auto& b)
		{
			return a.size()==b.size() && (a.isEmpty() || std::memcmp(a.data(),b.data(),a.size_bytes())==0);
		}
	}

	void remember(const World& world,Point chunk,LatticeCache& cache)
	{
		const auto* water=world.sourceWater();
		cache.built=water && !water->channels().empty() && cache.owner==water;
		if (!cache.built) { return; }
		cache.channels.clear();
		for (size_t node=0;node<cache.reach.size();++node)
		{
			if (cache.reach[node]==-2) { continue; }
			if (cache.reach[node]>=0) { cache.channels << static_cast<uint32>(cache.reach[node]); }
			for (uint32 i=cache.first[node];i<cache.first[node]+cache.count[node];++i)
			{
				const auto index=cache.candidates[i].index;cache.channels << static_cast<uint32>(index);
				if (const int downstream=water->channels()[index].downstream;downstream>=0) { cache.channels << static_cast<uint32>(downstream); }
			}
		}
		cache.channels.sort();cache.channels.unique_consecutive();
		collectStages(*water,cache.channels,cache.stages);
		collectGround(world,chunk,cache.ground);
	}

	bool unchanged(const World& world,Point chunk,const LatticeCache& cache)
	{
		const auto* water=world.sourceWater();
		if (!cache.built || !water || cache.owner!=water || water->channels().empty()) { return false; }
		Array<double> stages;collectStages(*water,cache.channels,stages);
		if (!sameBits(stages,cache.stages)) { return false; }
		Array<float> ground;collectGround(world,chunk,ground);
		return sameBits(ground,cache.ground);
	}
}

void WorldRenderer::renderSourceWater(const World& world, bool regional)
{
	const auto* water=world.sourceWater();
	if (!water) { return; }
	if (m_sourceWaterIdentity!=water)
	{
		m_sourceWaterMeshes.clear(); m_sourceSeaRegional=Mesh{};m_sourceLandRegional=SourceWaterMesh{};
		m_sourceWaterIdentity=water; m_sourceWaterCursor=0;
	}
	if (!m_sourceWaterShader)
	{
		const FilePath path=FileSystem::Exists(U"shaders/hlsl/source_water.hlsl") ? U"shaders/hlsl/source_water.hlsl" : U"../../App/shaders/hlsl/source_water.hlsl";
		m_sourceWaterShader=ShaderAsset::pixel(path,U"WaterPS");
		DBG_LOG(U"[SourceWaterRender] shader={} path={}"_fmt(static_cast<bool>(m_sourceWaterShader),path));
		if (!m_sourceWaterShader) { return; }
	}
	m_sourceWaterVisual->parameters={static_cast<float>(water->elapsed()/60.0),0,0,0};
	Graphics3D::SetPSConstantBuffer(5,m_sourceWaterVisual);
	const ScopedCustomShader3D shader{m_sourceWaterShader};
	const ScopedRenderStates3D states{BlendState::NonPremultiplied,RasterizerState::SolidCullNone,DepthStencilState::DepthTest};
	if (regional)
	{
		if (!m_sourceSeaRegional || m_sourceLandRegional.terrainRevision!=water->terrainRevision())
		{
			const Stopwatch timer{StartImmediately::Yes};
			const auto data=SourceWaterGeometry::build(world,0,0,water->grid().width,water->grid().cellSize,1);
			if (!data.indices.isEmpty()) { m_sourceSeaRegional=Mesh{data}; }
			DBG_LOG(U"[SourceWaterRender] regionalSea vertices={} triangles={} buildMs={:.2f}"_fmt(data.vertices.size(),data.indices.size(),timer.msF()));
		}
		if (m_sourceSeaRegional) { m_sourceSeaRegional.draw(ColorF{1}); }
		if (m_sourceLandRegional.revision!=water->revision() && Scene::Time()-m_sourceLandRegional.updated>=5.0)
		{
			const auto data=SourceWaterGeometry::build(world,0,0,water->grid().width,water->grid().cellSize,2);
			m_sourceLandRegional.mesh=data.indices.isEmpty() ? DynamicMesh{} : DynamicMesh{data};
			m_sourceLandRegional.revision=water->revision(); m_sourceLandRegional.updated=Scene::Time();m_sourceLandRegional.terrainRevision=water->terrainRevision();
		}
		if (m_sourceLandRegional.mesh) { m_sourceLandRegional.mesh.draw(ColorF{1}); }
		return;
	}
	const auto& chunks=world.getActiveChunks();
	HashSet<Key> active;
	for (const auto* chunk:chunks) { if (chunk) { active.insert(chunkCoordToKey(chunk->coord)); } }
	for (auto it=m_sourceWaterMeshes.begin();it!=m_sourceWaterMeshes.end();)
	{
		if (!active.contains(it->first)) { it=m_sourceWaterMeshes.erase(it); } else { ++it; }
	}
	int uploaded=0;
	for (size_t visit=0; visit<chunks.size() && uploaded<2; ++visit)
	{
		const auto* chunk=chunks[(m_sourceWaterCursor++)%chunks.size()];
		if (!chunk) { continue; }
		const Key key=chunkCoordToKey(chunk->coord);
		const auto origin=chunk->worldOrigin();
		const bool dynamic=water->hasLandWater(origin.x,origin.z,CHUNK_SIZE,CHUNK_SIZE);
		auto& entry=m_sourceWaterMeshes[key];
		if (entry.revision!=0 && (!dynamic && !entry.dynamic && entry.terrainRevision==water->terrainRevision())) { continue; }
		if ((entry.revision==water->revision() && entry.terrainRevision==water->terrainRevision()) || Scene::Time()-entry.updated<0.1) { continue; }
		if (dynamic && entry.dynamic && entry.revision!=0 && entry.terrainRevision==water->terrainRevision()
			&& SourceWaterGeometry::unchanged(world,chunk->coord,entry.lattice))
		{
			// Same channel stages and ground: a rebuild would produce an identical mesh. It still uses this
			// chunk's update slot so the other chunks refresh on the same frames as before.
			entry.revision=water->revision();entry.updated=Scene::Time();
			++uploaded;
			continue;
		}
		if (entry.revision==0 || entry.terrainRevision!=water->terrainRevision())
		{
			const auto sea=SourceWaterGeometry::build(world,origin.x,origin.z,16,64.0,1);
			entry.sea=sea.indices.isEmpty() ? Mesh{} : Mesh{sea};
		}
		const auto data=dynamic ? SourceWaterGeometry::build(world,origin.x,origin.z,HEIGHT_CELLS,16.0,2,&entry.lattice) : MeshData{};
		if (dynamic) { SourceWaterGeometry::remember(world,chunk->coord,entry.lattice); }
		if (!dynamic) { entry.mesh=DynamicMesh{}; }
		else if (!data.indices.isEmpty())
		{
			// Shore refinement changes the index layout as water arrives or recedes.
			uint64 topology=14695981039346656037ULL;
			for (const auto& face:data.indices)
			{
				for (const uint32 index:{face.i0,face.i1,face.i2}) { topology=(topology^index)*1099511628211ULL; }
			}
			if (entry.mesh && entry.vertices==data.vertices.size() && entry.topology==topology) { entry.mesh.fill(data.vertices); }
			else { entry.mesh=DynamicMesh{data}; }
			entry.vertices=data.vertices.size();entry.topology=topology;
		}
		else { entry.mesh=DynamicMesh{};entry.vertices=0;entry.topology=0; }
		entry.terrainRevision=water->terrainRevision();entry.revision=water->revision();entry.updated=Scene::Time();entry.dynamic=dynamic;
		++uploaded;
	}
	for (const auto& [key,entry]:m_sourceWaterMeshes) { if (entry.sea) { entry.sea.draw(ColorF{1}); } if (entry.mesh) { entry.mesh.draw(ColorF{1}); } }
}
