#pragma once
#include <Siv3D.hpp>
#include <stdexcept>
#include <vector>

/// @brief 0 からの連番に近い id を鍵にする表。使い方は HashTable と同じで、id から直接位置を引く。
/// @details 道路・ノードごとの値は1フレームに何万回も引くため、ハッシュ計算と衝突の探索を省く。
///   値は隙間なく並べ、削除した場所には末尾の値を移す。追加・削除の後は、以前に得た参照を使わないこと。
template <class Type, class Key = int>
class IdTable
{
public:
	struct value_type { Key first; Type second; };
	using iterator = value_type*;
	using const_iterator = const value_type*;

	[[nodiscard]] iterator begin() { return m_entries.data(); }
	[[nodiscard]] iterator end() { return m_entries.data() + m_entries.size(); }
	[[nodiscard]] const_iterator begin() const { return m_entries.data(); }
	[[nodiscard]] const_iterator end() const { return m_entries.data() + m_entries.size(); }
	[[nodiscard]] size_t size() const { return m_entries.size(); }
	[[nodiscard]] bool empty() const { return m_entries.empty(); }

	[[nodiscard]] iterator find(Key id) { const int32 slot = slotOf(id); return slot < 0 ? end() : begin() + slot; }
	[[nodiscard]] const_iterator find(Key id) const { const int32 slot = slotOf(id); return slot < 0 ? end() : begin() + slot; }
	[[nodiscard]] bool contains(Key id) const { return slotOf(id) >= 0; }
	[[nodiscard]] Type& at(Key id) { const auto found = find(id); if (found == end()) { throw std::out_of_range{"IdTable::at"}; } return found->second; }
	[[nodiscard]] const Type& at(Key id) const { const auto found = find(id); if (found == end()) { throw std::out_of_range{"IdTable::at"}; } return found->second; }
	Type& operator[](Key id) { return emplace(id).first->second; }

	/// @brief 未登録の場合だけ値を作る。
	template <class... Args>
	std::pair<iterator, bool> emplace(Key id, Args&&... args)
	{
		if (const int32 slot = slotOf(id); slot >= 0) { return {begin() + slot, false}; }
		m_entries.push_back(value_type{id, Type(std::forward<Args>(args)...)});
		setSlot(id, static_cast<int32>(m_entries.size() - 1));
		return {end() - 1, true};
	}

	void reserve(size_t count) { m_entries.reserve(count); }

	size_t erase(Key id)
	{
		const int32 slot = slotOf(id);
		if (slot < 0) { return 0; }
		if (static_cast<size_t>(slot) + 1 < m_entries.size())
		{
			m_entries[slot] = std::move(m_entries.back());
			setSlot(m_entries[slot].first, slot);
		}
		m_entries.pop_back();
		if (dense(id)) { m_slots[static_cast<size_t>(id)] = -1; } else { m_sparse.erase(id); }
		return 1;
	}
	void erase(const_iterator position) { erase(position->first); }

	void clear() { m_entries.clear(); m_slots.clear(); m_sparse.clear(); }

private:
	/// これ以上の id や負の id は、表が大きくなりすぎないようにハッシュで引く。
	static constexpr Key kDenseLimit = 1 << 22;
	std::vector<value_type> m_entries;
	std::vector<int32> m_slots;   ///< id → m_entries の位置（-1 は未登録）
	HashTable<Key, int32> m_sparse;

	static bool dense(Key id) { return 0 <= id && id < kDenseLimit; }

	int32 slotOf(Key id) const
	{
		if (dense(id)) { return static_cast<size_t>(id) < m_slots.size() ? m_slots[static_cast<size_t>(id)] : -1; }
		if (m_sparse.empty()) { return -1; }
		const auto found = m_sparse.find(id);
		return found == m_sparse.end() ? -1 : found->second;
	}

	void setSlot(Key id, int32 slot)
	{
		if (!dense(id)) { m_sparse[id] = slot; return; }
		if (static_cast<size_t>(id) >= m_slots.size()) { m_slots.resize(static_cast<size_t>(id) + 1, -1); }
		m_slots[static_cast<size_t>(id)] = slot;
	}
};
