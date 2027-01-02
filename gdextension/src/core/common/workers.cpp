#include "core/common/workers.h"

#include <algorithm>

#ifdef __APPLE__
#include <sys/sysctl.h>
#endif

namespace {
constexpr int MOST_THREADS = 8;
constexpr int QUICK_CHECKS = 64;

constexpr uint64_t HALF = 0xffff;

// Counts unused cores
int spare_cores() {
#if defined(__EMSCRIPTEN__) && !defined(__EMSCRIPTEN_PTHREADS__)
	return 0;
#else
	int cores = static_cast<int>(std::thread::hardware_concurrency());

#ifdef __APPLE__
	int fast = 0;
	size_t size = sizeof fast;

	if (sysctlbyname("hw.perflevel0.physicalcpu", &fast, &size, nullptr, 0) == 0)
		cores = fast;
#endif

	return std::clamp(cores - 1, 0, MOST_THREADS);
#endif
}

// Waits without sleeping
void wait_a_bit(int &checks) {
	if (++checks > QUICK_CHECKS)
		std::this_thread::yield();
}
} // namespace

void Workers::wake() {
	static const int wanted = spare_cores();

	while (static_cast<int>(threads.size()) < wanted)
		threads.emplace_back([this] { work(); });

	{
		std::lock_guard<std::mutex> lock(mutex);
		awake = true;
	}

	called.notify_all();
}

void Workers::rest() {
	awake = false;
}

void Workers::run(int jobs, const std::function<void(int)> &job) {
	busy = true;

	current = &job;
	left.store(jobs, std::memory_order_relaxed);

	const uint64_t next_round = ++round << 32;
	ticket.store(next_round | static_cast<uint64_t>(jobs) << 16, std::memory_order_release);

	while (take()) {
	}

	int checks = 0;
	while (left.load(std::memory_order_acquire) > 0)
		wait_a_bit(checks);

	busy = false;
}

bool Workers::idle() const {
	return awake && !busy && !threads.empty();
}

bool Workers::can_run_alongside() const {
	return spare_cores() > 0;
}

void Workers::start(std::function<void()> task) {
	if (!runner.joinable())
		runner = std::thread([this] { follow(); });

	{
		std::lock_guard<std::mutex> lock(mutex);
		alongside = std::move(task);
	}

	changed.notify_all();
}

void Workers::wait() {
	std::unique_lock<std::mutex> lock(mutex);
	changed.wait(lock, [this] { return !alongside; });
}

void Workers::stop() {
	{
		std::lock_guard<std::mutex> lock(mutex);
		quitting = true;
	}

	called.notify_all();
	changed.notify_all();

	if (runner.joinable())
		runner.join();

	for (std::thread &thread : threads)
		thread.join();

	threads.clear();
	quitting = false;
}

bool Workers::take() {
	uint64_t seen = ticket.load(std::memory_order_acquire);

	const int next = static_cast<int>(seen & HALF);
	const int jobs = static_cast<int>(seen >> 16 & HALF);

	if (next >= jobs)
		return false;

	if (ticket.compare_exchange_weak(seen, seen + 1, std::memory_order_acq_rel)) {
		(*current)(next);
		left.fetch_sub(1, std::memory_order_release);
	}

	return true;
}

void Workers::follow() {
	std::unique_lock<std::mutex> lock(mutex);

	while (true) {
		changed.wait(lock, [this] { return quitting || alongside; });

		if (!alongside)
			return;

		lock.unlock();
		alongside();
		lock.lock();

		alongside = nullptr;
		changed.notify_all();
	}
}

void Workers::work() {
	while (true) {
		{
			std::unique_lock<std::mutex> lock(mutex);
			called.wait(lock, [this] { return quitting || awake; });

			if (quitting)
				return;
		}

		int checks = 0;
		while (awake) {
			if (take())
				checks = 0;
			else
				wait_a_bit(checks);
		}
	}
}
