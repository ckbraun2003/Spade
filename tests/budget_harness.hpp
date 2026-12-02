// The test harness's per-test budget pair (O322, part B).
//
//   * The CPU budget is the regression check: a test that uses more CPU (user + kernel, every thread of its process) than
//     its recorded median x kCpuFactor fails with "CPU budget exceeded: used X s of Y s". CPU does not rise when the box is
//     busy, so a slow gate does not fail it and a slower test does.
//   * The wall watchdog is the hang detector: max(kFloorS, kWallFactor x the test's quiet wall) of wall time without the
//     test finishing stops the process and names the test "hung". It is not the regression check.
//
// Both read tests/budget/test_budget.tsv. A test with no row, or a row with no median, is unbudgeted: it gets the watchdog
// only and its log line says so. Every test's CPU, wall and ratio is written to the log either way.
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace spade::test_budget {

// PROVISIONAL: the largest CPU repeat spread measured so far (1.073 over Physics's four runs of nine compute tests, 1.06 over
// my MeshImport runs) plus a little margin. The approved rule fixes it after one run in the gate regime (gate 57, with this
// listener in); the fixed value lands in its own commit with that run's load line.
inline constexpr double kCpuFactor = 1.08;
// Today's ctest limit: the watchdog is never stricter than what the gate had before.
inline constexpr double kFloorS = 60.0;
// 99.9% of gate 56's tests ran within 14.06 x their gate 55 time and the worst within 18.08, so 20 fits every run seen.
inline constexpr double kWallFactor = 20.0;
// ctest's own TIMEOUT for every discovered test (tests/CMakeLists.txt): a backstop behind the in-process watchdog, which is
// what stops a test. A table row whose watchdog plus kBackstopMarginS passes it is refused.
#ifndef SPADE_BUDGET_BACKSTOP_S
#error "SPADE_BUDGET_BACKSTOP_S is ctest's TIMEOUT for a discovered test (tests/CMakeLists.txt)"
#endif
inline constexpr double kBackstopS = SPADE_BUDGET_BACKSTOP_S;
inline constexpr double kBackstopMarginS = 120.0;
// The exit code of a hung test's process (the shell's own `timeout` code).
inline constexpr int kHungExit = 124;

struct Row {
    std::string test;    // Suite.Name as ctest lists it
    std::string config;  // "debug" or "release"
    std::optional<double> cpu_median_s;
    int runs = 0;  // runs the median is over, 0 when none
    std::optional<double> quiet_wall_s;
    std::string note;
};

struct Table {
    std::vector<Row> rows;
    std::string error;  // empty when the text parsed; otherwise "line N: ..." naming the first fault
    const Row* find(std::string_view test, std::string_view config) const;
};

// The file's text: '#' lines are comments, the first other line is the header
//   test<TAB>config<TAB>cpu_median_s<TAB>runs<TAB>quiet_wall_s<TAB>note
// and every other line is one row. "-" means "none" in the cpu_median_s, runs and quiet_wall_s columns. Refused, with a line
// number: a carriage return, a wrong header or column count, a config that is not debug|release, a number that is not
// positive, a median over fewer than 3 runs, a repeated (test, config), or a watchdog past ctest's backstop.
Table parse_table(std::string_view text);

// "debug" when NDEBUG is not defined, else "release".
const char* build_config();

// max(floor_s, kWallFactor x quiet wall); the floor alone when the test has no row or no quiet wall.
double watchdog_s(const Row* row, double floor_s = kFloorS);

// kFloorS, lowered (never raised) to the number in SPADE_BUDGET_FLOOR_S when that is set: the probe tests use it, and a
// stricter floor cannot loosen anything.
double floor_from_env();

// median x kCpuFactor, or nothing when the test is unbudgeted.
std::optional<double> cpu_limit_s(const Row* row);

enum class CpuVerdict { Unbudgeted, Within, Over };
CpuVerdict cpu_verdict(const Row* row, double used_s);

// "CPU budget exceeded: used 2.345 s of 1.944 s (median 1.800 s x 1.08), wall 3.100 s"
std::string over_message(double used_s, double limit_s, double median_s, double wall_s);

// The gate report's word for a test that ran into its limit: "waited" (CPU within budget, so the box was busy),
// "regressed" (CPU over it) or "unbudgeted".
const char* classify_timeout(const Row* row, double cpu_used_s);

// One log line per finished test, greppable by the gate report:
//   [ budget   ] Suite.Name cpu=1.234 s wall=2.345 s wall/cpu=1.90 cpu_budget=1.944 s watchdog=60 s verdict=within
// cpu_budget is "none" and the verdict "unbudgeted" for a test without a median.
std::string log_line(std::string_view test, double cpu_s, double wall_s, const Row* row, double floor_s = kFloorS);

// "[ hung     ] Suite.Name: no finish in 60 s (watchdog max(60 s floor, 20 x quiet wall none)); cpu so far 0.100 s,
//  within its CPU budget; wall 60.0 s" on one line.
std::string hung_message(std::string_view test, double limit_s, double floor_s, const Row* row, double cpu_so_far_s,
                         double wall_s);

// The process's own CPU time, user + kernel, all threads.
double process_cpu_seconds();

// One timer thread. arm() starts counting limit_s of wall seconds for a named test; if disarm() has not been called by then,
// fire is called once on the timer thread (and the watchdog disarms itself). arm() again replaces the previous arming.
class Watchdog {
public:
    using Fire = std::function<void(const std::string& test, double limit_s)>;
    explicit Watchdog(Fire fire);
    ~Watchdog();
    Watchdog(const Watchdog&) = delete;
    Watchdog& operator=(const Watchdog&) = delete;
    void arm(std::string test, double limit_s);
    void disarm();

private:
    void run();
    Fire fire_;
    std::mutex mutex_;
    std::condition_variable cv_;
    bool armed_ = false;
    bool stop_ = false;
    std::uint64_t generation_ = 0;
    std::string test_;
    double limit_s_ = 0;
    std::chrono::steady_clock::time_point deadline_;
    std::thread thread_;
};

}  // namespace spade::test_budget
