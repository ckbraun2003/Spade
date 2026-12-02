// Probes for the budget pair (budget_harness.hpp): three tests that do nothing unless an environment variable asks, so the
// plain suite skips them. tests/CMakeLists.txt's BudgetRun.* entries run each one in its own process, with
// tests/budget/probe_table.tsv as its table and a lowered watchdog floor, and read the process's output: that a test over its CPU
// budget is failed with the budget line, that one within it passes, that one which only waits passes the CPU budget and is
// stopped only by the watchdog, and that a blocked one is stopped and named hung.
#include <gtest/gtest.h>

#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <mutex>
#include <thread>

#include "budget_harness.hpp"

#if defined(_MSC_VER)
#pragma warning(disable : 4996)  // std::getenv: MSVC deprecates it, and a test reads its knobs from the environment
#endif

namespace {

double env_seconds(const char* name) {
    const char* v = std::getenv(name);
    return v != nullptr && *v != '\0' ? std::atof(v) : 0.0;
}

}  // namespace

// Spins until the process has used SPADE_BUDGET_PROBE_CPU_S of CPU: the CPU it uses does not depend on how busy the box is.
TEST(BudgetProbe, BurnsCpu) {
    const double target = env_seconds("SPADE_BUDGET_PROBE_CPU_S");
    if (target <= 0.0) GTEST_SKIP() << "SPADE_BUDGET_PROBE_CPU_S is not set";
    const double begin = spade::test_budget::process_cpu_seconds();
    unsigned long long x = 1;
    while (spade::test_budget::process_cpu_seconds() - begin < target) {
        for (int i = 0; i < 20000; ++i) x = x * 6364136223846793005ULL + 1442695040888963407ULL;
    }
    EXPECT_NE(x, 0ULL);
}

// Waits SPADE_BUDGET_PROBE_SLEEP_S of wall time and uses almost no CPU.
TEST(BudgetProbe, Sleeps) {
    const double seconds = env_seconds("SPADE_BUDGET_PROBE_SLEEP_S");
    if (seconds <= 0.0) GTEST_SKIP() << "SPADE_BUDGET_PROBE_SLEEP_S is not set";
    std::this_thread::sleep_for(std::chrono::duration<double>(seconds));
}

// Blocks on a condition nobody signals.
TEST(BudgetProbe, BlocksForever) {
    if (env_seconds("SPADE_BUDGET_PROBE_BLOCK") <= 0.0) GTEST_SKIP() << "SPADE_BUDGET_PROBE_BLOCK is not set";
    std::mutex m;
    std::condition_variable cv;
    std::unique_lock<std::mutex> lock(m);
    cv.wait(lock, [] { return false; });
}
