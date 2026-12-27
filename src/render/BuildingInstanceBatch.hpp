#pragma once
#include "ModelBatch.hpp"
#include "ShaderAsset.hpp"
#include <future>

/// @brief 同じ模型の建物をまとめて描く。頂点は模型ごとに共有し、1棟ごとの行列と塗り分け番号だけをGPUへ送る。
class BuildingInstanceBatch
{
public:
	/// @param path 詳細模型のパス。実際に読む段階のパスは、ファイルを調べるため重いので準備を始める時だけ求める。
	/// @brief 1棟を予約する。束ねる準備ができていなければ準備だけ始めて false を返すので、呼び出し側が単独で描く。
	bool submit(uint64 key, FilePathView path, int lod, const Model& model, const Mat4x4& transform, uint32 tint)
	{
		auto& entry = m_entries[key];
		if (entry.state == State::Unused)
		{
			if (m_loading >= kMaximumJobs) { return false; }
			entry.state = State::Loading; ++m_loading;
			entry.future = std::async(std::launch::async, [path = modelLodPath(path, lod), model] { return pack(loadModelMeshSource(path, model)); });
		}
		if (entry.state != State::Ready || entry.parts.isEmpty()) { return false; }
		if (entry.transforms.isEmpty()) { m_used << key; }
		entry.transforms << transform; entry.tints << tint;
		return true;
	}

	/// @brief 予約した建物をすべて描き、描画命令の数を返す。
	size_t draw(size_t& triangles)
	{
		upload();
		if (m_used.isEmpty()) { return 0; }
		const ScopedCustomShader3D shader{vertexShader()};
		size_t calls = 0;
		for (const uint64 key : m_used)
		{
			auto& entry = m_entries.at(key);
			for (size_t start = 0; start < entry.transforms.size(); start += entry.capacity)
			{
				const uint32 count = static_cast<uint32>(Min<size_t>(entry.capacity, entry.transforms.size() - start));
				for (uint32 i = 0; i < count; ++i)
				{
					m_constants->matrices[i] = entry.transforms[start + i];
					m_constants->tints[i] = Float4{static_cast<float>(entry.tints[start + i]), 0, 0, 0};
				}
				Graphics3D::SetVSConstantBuffer(4, m_constants);
				for (const auto& part : entry.parts)
				{
					if (part.texture) { part.mesh.drawSubset(0, count * part.triangles, part.texture, PhongMaterial{part.material, HasDiffuseTexture::Yes}); }
					else { part.mesh.drawSubset(0, count * part.triangles, PhongMaterial{part.material, HasDiffuseTexture::No}); }
					++calls; triangles += static_cast<size_t>(count) * part.triangles;
				}
			}
			entry.transforms.clear(); entry.tints.clear();
		}
		m_used.clear();
		return calls;
	}

private:
	enum class State : uint8 { Unused, Loading, Ready };
	static constexpr uint32 kMaximumInstances = 64;      ///< building_instances.hlsl の配列長
	static constexpr size_t kPackedTriangles = 65536;    ///< 1つの束に入れる三角形の目安
	static constexpr size_t kMaximumJobs = 4;
	static constexpr float kSlotStride = 2.0f;           ///< U（0〜1）に載せる棟番号の間隔
	struct PackedPart { MeshData data; Material material; uint32 triangles = 0; };
	struct Packed { Array<PackedPart> parts; uint32 capacity = 1; };
	struct Part { Mesh mesh; Texture texture; Material material; uint32 triangles = 0; };
	struct Entry
	{
		State state = State::Unused;
		std::future<Packed> future;
		Array<Part> parts;
		uint32 capacity = 1;
		Array<Mat4x4> transforms;
		Array<uint32> tints;
	};
	struct Constants { std::array<Mat4x4, kMaximumInstances> matrices; std::array<Float4, kMaximumInstances> tints; };

	static const VertexShader& vertexShader()
	{
		static const VertexShader shader = ShaderAsset::vertex(U"shaders/hlsl/building_instances.hlsl", U"VS");
		if (shader.isEmpty()) { throw Error{U"建物の一括描画シェーダーを読み込めません"}; }
		return shader;
	}

	static Packed pack(const Array<ModelMeshSource>& sources)
	{
		size_t total = 0;
		for (const auto& source : sources) { total += source.geometry.indices.size(); }
		Packed result;
		if (total == 0) { return result; }
		result.capacity = static_cast<uint32>(Clamp<size_t>(kPackedTriangles / total, 4, kMaximumInstances));
		for (const auto& source : sources)
		{
			PackedPart part; part.material = source.material; part.triangles = static_cast<uint32>(source.geometry.indices.size());
			part.data.vertices.reserve(source.geometry.vertices.size() * result.capacity);
			part.data.indices.reserve(source.geometry.indices.size() * result.capacity);
			for (uint32 slot = 0; slot < result.capacity; ++slot)
			{
				const uint32 offset = static_cast<uint32>(part.data.vertices.size());
				for (auto vertex : source.geometry.vertices)
				{
					vertex.tex.x = slot * kSlotStride + Clamp(vertex.tex.x, 0.0f, 1.0f);
					part.data.vertices << vertex;
				}
				for (const auto& face : source.geometry.indices) { part.data.indices << TriangleIndex32{face.i0 + offset, face.i1 + offset, face.i2 + offset}; }
			}
			result.parts << std::move(part);
		}
		return result;
	}

	/// @brief 準備できた模型を1回に1つだけGPUへ送り、描画の引っかかりを避ける。
	void upload()
	{
		if (m_loading == 0) { return; }
		for (auto& [key, entry] : m_entries)
		{
			if (entry.state != State::Loading || entry.future.wait_for(std::chrono::seconds{0}) != std::future_status::ready) { continue; }
			auto packed = entry.future.get();
			for (auto& part : packed.parts)
			{
				Part uploaded; uploaded.mesh = Mesh{part.data}; uploaded.material = part.material; uploaded.triangles = part.triangles;
				if (!part.material.diffuseTextureName.isEmpty()) { uploaded.texture = TextureAsset{part.material.diffuseTextureName}; }
				entry.parts << std::move(uploaded);
			}
			entry.capacity = packed.capacity; entry.state = State::Ready; --m_loading;
			return;
		}
	}

	std::unordered_map<uint64, Entry> m_entries;
	Array<uint64> m_used;
	size_t m_loading = 0;
	ConstantBuffer<Constants> m_constants;
};
