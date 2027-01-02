#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

// Shares jobs between spare cores
struct Workers {
	~Workers() {
		stop();
	}

	void wake(); // Gets the threads ready
	void rest(); // Lets the threads sleep

	void run(int jobs, const std::function<void(int)> &job); // Does the jobs
	void stop();

	bool idle() const; // Awake with nothing to do

	bool can_run_alongside() const;
	void start(std::function<void()> task);
	void wait();

  private:
	bool take();
	void work();
	void follow();

	std::vector<std::thread> threads;
	std::thread runner;
	std::function<void()> alongside;

	std::mutex mutex;
	std::condition_variable called;
	std::condition_variable changed;

	std::atomic<bool> awake{false};

	bool busy = false;
	bool quitting = false;

	std::atomic<uint64_t> ticket{0}; // Which job is next
	std::atomic<int> left{0};

	const std::function<void(int)> *current = nullptr;
	uint64_t round = 0;
};

inline Workers workers;
