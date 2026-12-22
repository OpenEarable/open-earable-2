#pragma once
#include <algorithm>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <thread>
#include <chrono>
#define ARG_UNUSED(x) (void)(x)
#define MIN(a,b) std::min((a),(b))
#define MAX(a,b) std::max((a),(b))
#define CLAMP(x,a,b) std::clamp((x),(a),(b))
#define BIT(n) (1U << (n))
#define K_FOREVER -1
extern std::atomic<uint64_t> clock_us;
inline void k_usleep(int n) { clock_us += n; }
inline int64_t k_uptime_get() { return clock_us.load() / 1000; }
inline void k_msleep(int n) { clock_us += n * 1000; }
using k_timeout_t = int;
struct k_mutex { std::recursive_mutex mutex; };
inline void k_mutex_init(k_mutex *) {}
inline int k_mutex_lock(k_mutex *m, int timeout) {
    if (timeout == 0) return m->mutex.try_lock() ? 0 : -1;
    m->mutex.lock();
    return 0;
}
inline int k_mutex_unlock(k_mutex *m) { m->mutex.unlock(); return 0; }

#define K_MUTEX_DEFINE(name) struct k_mutex name
