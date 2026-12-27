#pragma once
#include <Siv3D.hpp>
#include <atomic>
#include <mutex>
#include <vector>

/// @brief 複製を安く行える配列。要素をページ単位で共有し、書き込む時に初めてそのページだけを複製する。
/// @details 生成処理は、試した道を取り消せるように道路網を丸ごと何度も複製する。変わるのは毎回ごく一部なので、残りは共有のままでよい。
///   読み取り専用の反復と const の添字は複製しない。書き込む反復は writable() を使う。
///   複製した後に書き込むと、それ以前に const で得た参照は書き込み前の内容を指し続ける。
template <class Type>
class SharedPages
{
	static constexpr size_t kShift = 5, kPageSize = size_t{1} << kShift, kMask = kPageSize - 1;
	struct Page { std::atomic<int32> owners{1}; std::vector<Type> items; Page() { items.reserve(kPageSize); } };

public:
	template <class Owner, class Value>
	struct Iterator
	{
		using iterator_category = std::random_access_iterator_tag;
		using value_type = Type; using difference_type = std::ptrdiff_t; using pointer = Value*; using reference = Value&;
		Owner* owner = nullptr; size_t index = 0;
		reference operator*() const { return (*owner)[index]; }
		pointer operator->() const { return &(*owner)[index]; }
		reference operator[](difference_type offset) const { return (*owner)[index + offset]; }
		Iterator& operator++() { ++index; return *this; }
		Iterator operator++(int) { auto old = *this; ++index; return old; }
		Iterator& operator--() { --index; return *this; }
		Iterator operator--(int) { auto old = *this; --index; return old; }
		Iterator& operator+=(difference_type offset) { index += offset; return *this; }
		Iterator& operator-=(difference_type offset) { index -= offset; return *this; }
		friend Iterator operator+(Iterator it, difference_type offset) { return it += offset; }
		friend Iterator operator+(difference_type offset, Iterator it) { return it += offset; }
		friend Iterator operator-(Iterator it, difference_type offset) { return it -= offset; }
		friend difference_type operator-(const Iterator& a, const Iterator& b) { return static_cast<difference_type>(a.index) - static_cast<difference_type>(b.index); }
		friend bool operator==(const Iterator& a, const Iterator& b) { return a.index == b.index; }
		friend auto operator<=>(const Iterator& a, const Iterator& b) { return a.index <=> b.index; }
	};
	using value_type = Type;
	using const_iterator = Iterator<const SharedPages, const Type>;
	using iterator = const_iterator;
	struct Writable
	{
		SharedPages& pages;
		auto begin() const { return Iterator<SharedPages, Type>{&pages, 0}; }
		auto end() const { return Iterator<SharedPages, Type>{&pages, pages.size()}; }
	};

	SharedPages() = default;
	SharedPages(const SharedPages& other) { share(other); }
	SharedPages(SharedPages&& other) noexcept : m_pages{std::move(other.m_pages)}, m_size{std::exchange(other.m_size, 0)} { other.m_pages.clear(); }
	SharedPages& operator=(const SharedPages& other) { if (this != &other) { SharedPages copy{other}; swap(copy); } return *this; }
	SharedPages& operator=(SharedPages&& other) noexcept { if (this != &other) { SharedPages moved{std::move(other)}; swap(moved); } return *this; }
	~SharedPages() { for (auto& slot : m_pages) { release(slot.page.load(std::memory_order_relaxed)); } }

	[[nodiscard]] size_t size() const { return m_size; }
	[[nodiscard]] bool isEmpty() const { return m_size == 0; }
	[[nodiscard]] bool empty() const { return m_size == 0; }
	[[nodiscard]] const_iterator begin() const { return {this, 0}; }
	[[nodiscard]] const_iterator end() const { return {this, m_size}; }
	[[nodiscard]] Writable writable() { return {*this}; }
	[[nodiscard]] const Type& operator[](size_t index) const { return m_pages[index >> kShift].page.load(std::memory_order_acquire)->items[index & kMask]; }
	[[nodiscard]] Type& operator[](size_t index) { return own(index >> kShift)->items[index & kMask]; }
	[[nodiscard]] const Type& front() const { return (*this)[0]; }
	[[nodiscard]] const Type& back() const { return (*this)[m_size - 1]; }

	SharedPages& operator<<(Type value)
	{
		if ((m_size & kMask) == 0) { m_pages.emplace_back(new Page{}); }
		own(m_size >> kShift)->items.push_back(std::move(value));
		++m_size;
		return *this;
	}
	void clear() { SharedPages empty; swap(empty); }
	[[nodiscard]] Array<Type> toArray() const { Array<Type> result; result.reserve(m_size); for (const auto& value : *this) { result << value; } return result; }

private:
	/// @brief ページへのポインタ。並列処理の中で別々の要素へ書き込んでも、ページの差し替えが競合しないよう原子的に扱う。
	struct Slot
	{
		std::atomic<Page*> page{nullptr};
		explicit Slot(Page* value) : page{value} {}
		Slot(Slot&& other) noexcept : page{other.page.load(std::memory_order_relaxed)} { other.page.store(nullptr, std::memory_order_relaxed); }
	};
	std::vector<Slot> m_pages;
	size_t m_size = 0;

	static void release(Page* page) { if (page && page->owners.fetch_sub(1, std::memory_order_acq_rel) == 1) { delete page; } }
	void swap(SharedPages& other) noexcept { m_pages.swap(other.m_pages); std::swap(m_size, other.m_size); }
	void share(const SharedPages& other)
	{
		m_pages.reserve(other.m_pages.size() + 1);
		for (const auto& slot : other.m_pages)
		{
			Page* page = slot.page.load(std::memory_order_acquire);
			page->owners.fetch_add(1, std::memory_order_relaxed);
			m_pages.emplace_back(page);
		}
		m_size = other.m_size;
	}
	Page* own(size_t index)
	{
		auto& slot = m_pages[index].page;
		Page* page = slot.load(std::memory_order_acquire);
		if (page->owners.load(std::memory_order_acquire) == 1) { return page; }
		static std::mutex mutex;
		const std::lock_guard lock{mutex};
		page = slot.load(std::memory_order_acquire);
		if (page->owners.load(std::memory_order_acquire) == 1) { return page; }
		Page* copy = new Page{};
		copy->items.insert(copy->items.end(), page->items.begin(), page->items.end());
		slot.store(copy, std::memory_order_release);
		release(page);
		return copy;
	}
};
