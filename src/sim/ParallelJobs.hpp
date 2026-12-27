#pragma once
#include <Siv3D.hpp>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>

/// @brief 独立したインデックスの CPU 処理を並列実行し、全ワーカを必ず合流させる。
namespace ParallelJobs
{
	namespace Detail
	{
		/// @brief 常駐する補助スレッド。生成処理は短い並列処理を何千回も行うので、毎回スレッドを作らない。
		/// @details 呼び出し側も必ず処理に加わる。補助スレッドがすべて使用中でも、入れ子で呼ばれても止まらない。
		class HelperPool
		{
		public:
			struct Job
			{
				std::function<void()> work;
				unsigned vacancies = 0; ///< まだ加われる補助スレッドの数
				unsigned active = 0;    ///< 処理中の補助スレッドの数
			};

			static HelperPool& get()
			{
				// 終了時に静的変数の破棄順と競合しないよう、プロセスの終了まで破棄しない。
				static HelperPool* const pool = new HelperPool;
				return *pool;
			}

			/// @brief work を補助スレッド helpers 本までと呼び出し側で同時に実行し、全員の終了を待つ。work は例外を出さないこと。
			void run(unsigned helpers, std::function<void()> work)
			{
				const auto job = std::make_shared<Job>(Job{std::move(work), helpers, 0});
				{
					const std::lock_guard lock{m_mutex};
					m_jobs.push_back(job);
				}
				if (helpers == 1) { m_wake.notify_one(); } else { m_wake.notify_all(); }
				job->work();
				std::unique_lock lock{m_mutex};
				std::erase(m_jobs, job);
				m_finished.wait(lock, [&] { return job->active == 0; });
			}

		private:
			HelperPool()
			{
				const unsigned count = Max(1u, std::thread::hardware_concurrency()) - 1;
				for (unsigned i = 0; i < count; ++i) { std::thread{[this] { serve(); }}.detach(); }
			}

			void serve()
			{
				std::unique_lock lock{m_mutex};
				for (;;)
				{
					m_wake.wait(lock, [&] { return !m_jobs.empty(); });
					const auto job = m_jobs.front();
					++job->active;
					if (--job->vacancies == 0) { m_jobs.pop_front(); }
					lock.unlock();
					job->work();
					lock.lock();
					// 仕事が尽きたので、これ以上は誰も加わらなくてよい。
					std::erase(m_jobs, job);
					if (--job->active == 0) { m_finished.notify_all(); }
				}
			}

			std::mutex m_mutex;
			std::condition_variable m_wake, m_finished;
			std::deque<std::shared_ptr<Job>> m_jobs;
		};
	}

	/// @brief ワーカの例外を所有スレッドへ再送出する。task は異なる index で同時に呼ばれる。
	template <typename Task>
	void run(int count, Task&& task, unsigned concurrency = std::thread::hardware_concurrency())
	{
		if (count <= 0) { return; }
		const unsigned workers = Min(static_cast<unsigned>(count), Max(1u, concurrency));
		std::atomic<int> next{0};
		std::atomic<bool> failed{false};
		std::exception_ptr failure;
		std::mutex failureMutex;
		const auto work = [&]
		{
			try
			{
				while (!failed.load(std::memory_order_relaxed))
				{
					const int index = next.fetch_add(1, std::memory_order_relaxed);
					if (index >= count) { break; }
					task(index);
				}
			}
			catch (...)
			{
				std::lock_guard lock(failureMutex);
				if (!failure) { failure = std::current_exception(); }
				failed.store(true, std::memory_order_relaxed);
			}
		};
		if (workers == 1) { work(); }
		else { Detail::HelperPool::get().run(workers - 1, work); }
		if (failure) { std::rethrow_exception(failure); }
	}
}
