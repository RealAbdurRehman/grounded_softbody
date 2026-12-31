#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

struct Workers {
	~Workers() {
		stop();
	}

	void wake();
	void rest();

	void run(int jobs, const std::function<void(int)> &job);
	void stop();

  private:
	bool take();
	void work();

	std::vector<std::thread> threads;

	std::mutex mutex;
	std::condition_variable called;

	std::atomic<bool> awake{false};
	bool quitting = false;

	std::atomic<uint64_t> ticket{0};
	std::atomic<int> left{0};

	const std::function<void(int)> *current = nullptr;
	uint64_t round = 0;
};

inline Workers workers;