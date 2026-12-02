// The per-test budget pair (budget_harness.hpp, O322 part B): its table, its limits, its messages, its timer, and the
// committed table. The end-to-end behaviour (a test that burns CPU, one that sleeps, one that blocks) is the BudgetRun.* ctest
// entries in CMakeLists.txt, which run test_budget_probe.cpp's tests in their own processes.
#include <gtest/gtest.h>

#include <atomic>
#include <cstdio>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <string>
#include <thread>

#include "budget_harness.hpp"

#ifndef SPADE_TESTS_DIR
#error "SPADE_TESTS_DIR names the tests directory (tests/CMakeLists.txt)"
#endif

namespace {

namespace tb = spade::test_budget;

const std::string kHeader = "test\tconfig\tcpu_median_s\truns\tquiet_wall_s\tnote\n";

tb::Table parse(const std::string& rows) { return tb::parse_table(kHeader + rows); }

std::string fixed(double v, const char* fmt) {
    char buf[64];
    std::snprintf(buf, sizeof buf, fmt, v);
    return buf;
}
std::string factor() { return fixed(tb::kCpuFactor, "%.2f"); }

}  // namespace

TEST(BudgetTable, ReadsEveryColumnOfARow) {
    const tb::Table t = parse("# a comment\n\nSuite.Name\tdebug\t1.800\t4\t6.5\twas 2.0, changed by abc\nSuite.Name\trelease\t-\t-\t-\t\n");
    ASSERT_EQ(t.error, "");
    ASSERT_EQ(t.rows.size(), 2u);
    const tb::Row* d = t.find("Suite.Name", "debug");
    ASSERT_NE(d, nullptr);
    ASSERT_TRUE(d->cpu_median_s.has_value());
    EXPECT_DOUBLE_EQ(*d->cpu_median_s, 1.8);
    EXPECT_EQ(d->runs, 4);
    ASSERT_TRUE(d->quiet_wall_s.has_value());
    EXPECT_DOUBLE_EQ(*d->quiet_wall_s, 6.5);
    EXPECT_EQ(d->note, "was 2.0, changed by abc");
    const tb::Row* r = t.find("Suite.Name", "release");
    ASSERT_NE(r, nullptr);
    EXPECT_FALSE(r->cpu_median_s.has_value());
    EXPECT_FALSE(r->quiet_wall_s.has_value());
    EXPECT_EQ(t.find("Suite.Name", "release"), r);
    EXPECT_EQ(t.find("Other.Name", "debug"), nullptr);
}

TEST(BudgetTable, RefusesAMalformedFileByLineNumber) {
    struct Case {
        std::string rows;
        std::string expect;
    };
    const Case cases[] = {
        {"A.B\tdebug\t1.0\t2\t-\t\n", "line 2: a CPU median over 2 runs; it needs at least 3"},
        {"A.B\tdebug\t1.0\t3\t-\n", "line 2: expected 6 tab-separated columns, found 5"},
        {"A.B\tfast\t1.0\t3\t-\t\n", "line 2: config \"fast\" is not debug or release"},
        {"A.B\tdebug\t0\t3\t-\t\n", "line 2: cpu_median_s \"0\" is not a positive number or -"},
        {"A.B\tdebug\t-\t-\tabc\t\n", "line 2: quiet_wall_s \"abc\" is not a positive number or -"},
        {"A.B\tdebug\t-\tx\t-\t\n", "line 2: runs \"x\" is not a count or -"},
        {"\tdebug\t-\t-\t-\t\n", "line 2: the test name is empty"},
        {"A.B\tdebug\t-\t-\t-\t\nA.B\tdebug\t-\t-\t-\t\n", "line 3: a second row for A.B (debug)"},
        {"A.B\tdebug\t-\t-\t1300\t\n", "line 2: the watchdog of A.B (26000 s) is past ctest's backstop of 1500 s less 120 s"},
    };
    for (const Case& c : cases) {
        const tb::Table t = parse(c.rows);
        EXPECT_EQ(t.error, c.expect) << c.rows;
        EXPECT_TRUE(t.rows.empty()) << c.rows;
    }
    EXPECT_EQ(tb::parse_table("test\tconfig\n").error, "line 1: the header is not exactly \"test\tconfig\tcpu_median_s\truns\tquiet_wall_s\tnote\"");
    EXPECT_EQ(tb::parse_table("# only comments\n").error, "line 1: no header line");
    EXPECT_EQ(tb::parse_table(kHeader + "A.B\tdebug\t-\t-\t-\t\r\n").error, "line 1: the file has a carriage return; it is LF only");
}

TEST(BudgetLimits, TheWatchdogIsTheLargerOfTheFloorAndTwentyQuietWalls) {
    tb::Row quiet;
    quiet.quiet_wall_s = 6.0;
    tb::Row fast;
    fast.quiet_wall_s = 0.2;
    tb::Row slow;
    slow.quiet_wall_s = 60.23;
    tb::Row no_wall;
    EXPECT_DOUBLE_EQ(tb::watchdog_s(nullptr), 60.0);
    EXPECT_DOUBLE_EQ(tb::watchdog_s(&no_wall), 60.0);
    EXPECT_DOUBLE_EQ(tb::watchdog_s(&fast), 60.0);
    EXPECT_DOUBLE_EQ(tb::watchdog_s(&quiet), 120.0);
    EXPECT_DOUBLE_EQ(tb::watchdog_s(&slow), 1204.6);
    EXPECT_DOUBLE_EQ(tb::watchdog_s(&quiet, 1.0), 120.0);
    EXPECT_DOUBLE_EQ(tb::watchdog_s(&fast, 1.0), 4.0);
}

TEST(BudgetLimits, AWatchdogNeverLooserThanTodaysSixtySecondsWithoutARow) {
    // Gate 56's worst wall ratio over a test's gate 55 time was 18.08 (the 912 tests of 1 s and over): 20 covers it.
    EXPECT_GE(tb::kWallFactor, 18.08);
    EXPECT_DOUBLE_EQ(tb::kFloorS, 60.0);
    // At least the largest spread measured (1.204, MeshImport in debug, Physics's 8 runs): a smaller constant fails gate 57 falsely.
    EXPECT_GE(tb::kCpuFactor, 1.204);
}

TEST(BudgetLimits, TheBackstopIsTheNumberCMakeSets) {
    std::ifstream in(std::string(SPADE_TESTS_DIR) + "/CMakeLists.txt", std::ios::binary);
    ASSERT_TRUE(in.good());
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const std::string key = "set(SPADE_BUDGET_BACKSTOP_S ";
    const std::size_t at = text.find(key);
    ASSERT_NE(at, std::string::npos);
    EXPECT_EQ(std::atof(text.c_str() + at + key.size()), tb::kBackstopS);
}

TEST(BudgetLimits, TheCpuBudgetIsTheMedianTimesTheFactor) {
    tb::Row row;
    row.cpu_median_s = 2.0;
    row.runs = 3;
    ASSERT_TRUE(tb::cpu_limit_s(&row).has_value());
    EXPECT_DOUBLE_EQ(*tb::cpu_limit_s(&row), 2.0 * tb::kCpuFactor);
    EXPECT_EQ(tb::cpu_verdict(&row, 2.0), tb::CpuVerdict::Within);
    EXPECT_EQ(tb::cpu_verdict(&row, 2.0 * tb::kCpuFactor), tb::CpuVerdict::Within);
    EXPECT_EQ(tb::cpu_verdict(&row, 2.0 * tb::kCpuFactor + 0.001), tb::CpuVerdict::Over);
    EXPECT_EQ(tb::cpu_verdict(&row, 2.0 * tb::kCpuFactor * 2.0), tb::CpuVerdict::Over);
    tb::Row none;
    EXPECT_FALSE(tb::cpu_limit_s(&none).has_value());
    EXPECT_EQ(tb::cpu_verdict(&none, 1e9), tb::CpuVerdict::Unbudgeted);
    EXPECT_EQ(tb::cpu_verdict(nullptr, 1e9), tb::CpuVerdict::Unbudgeted);
}

TEST(BudgetLimits, TheFloorFromTheEnvironmentOnlyEverLowersIt) {
#if defined(_WIN32)
    const auto set = [](const char* v) { _putenv_s("SPADE_BUDGET_FLOOR_S", v); };
#else
    const auto set = [](const char* v) { setenv("SPADE_BUDGET_FLOOR_S", v, 1); };
#endif
    set("");
    EXPECT_DOUBLE_EQ(tb::floor_from_env(), 60.0);
    set("5");
    EXPECT_DOUBLE_EQ(tb::floor_from_env(), 5.0);
    set("600");
    EXPECT_DOUBLE_EQ(tb::floor_from_env(), 60.0);
    set("junk");
    EXPECT_DOUBLE_EQ(tb::floor_from_env(), 60.0);
    set("-3");
    EXPECT_DOUBLE_EQ(tb::floor_from_env(), 60.0);
    set("");
}

TEST(BudgetLimits, ARunWithoutAUsableTableHasAWatchdogOnlyTheBackstopBounds) {
#if defined(_WIN32)
    _putenv_s("SPADE_BUDGET_FLOOR_S", "");
#else
    setenv("SPADE_BUDGET_FLOOR_S", "", 1);
#endif
    EXPECT_DOUBLE_EQ(tb::kUnusableTableFloorS, tb::kBackstopS - tb::kBackstopMarginS);
    EXPECT_DOUBLE_EQ(tb::floor_from_env(tb::kUnusableTableFloorS), tb::kUnusableTableFloorS);
    EXPECT_DOUBLE_EQ(tb::watchdog_s(nullptr, tb::floor_from_env(tb::kUnusableTableFloorS)), 1380.0);
}

TEST(BudgetMessages, TheOverrunLineNamesWhatWasUsedAndWhatWasAllowed) {
    EXPECT_EQ(tb::over_message(2.345, 1.944, 1.8, 3.1), "CPU budget exceeded: used 2.345 s of 1.944 s (median 1.800 s x " + factor() + "), wall 3.100 s");
}

TEST(BudgetMessages, ALogLineCarriesCpuWallRatioBudgetAndVerdict) {
    tb::Row row;
    row.cpu_median_s = 1.8;
    row.runs = 3;
    row.quiet_wall_s = 6.0;
    const std::string limit = fixed(1.8 * tb::kCpuFactor, "%.3f");
    EXPECT_EQ(tb::log_line("S.T", 1.5, 3.0, &row), "[ budget   ] S.T cpu=1.500 s wall=3.000 s wall/cpu=2.00 cpu_budget=" + limit + " s watchdog=120 s verdict=within");
    EXPECT_EQ(tb::log_line("S.T", 2.5, 3.0, &row), "[ budget   ] S.T cpu=2.500 s wall=3.000 s wall/cpu=1.20 cpu_budget=" + limit + " s watchdog=120 s verdict=over");
    EXPECT_EQ(tb::log_line("S.T", 0.1, 0.5, nullptr), "[ budget   ] S.T cpu=0.100 s wall=0.500 s wall/cpu=5.00 cpu_budget=none watchdog=60 s verdict=unbudgeted");
    EXPECT_EQ(tb::log_line("S.T", 0.0, 0.5, nullptr), "[ budget   ] S.T cpu=0.000 s wall=0.500 s wall/cpu=- cpu_budget=none watchdog=60 s verdict=unbudgeted");
}

TEST(BudgetMessages, AHungLineSaysHungAndWhetherTheCpuWasWithinBudget) {
    tb::Row row;
    row.cpu_median_s = 1.0;
    row.runs = 3;
    EXPECT_EQ(tb::hung_message("S.T", 60.0, 60.0, &row, 0.1, 60.2),
              "[ hung     ] S.T: no finish in 60 s (watchdog max(60 s floor, 20 x quiet wall none)); cpu so far 0.100 s, within its CPU budget; wall 60.2 s");
    EXPECT_NE(tb::hung_message("S.T", 60.0, 60.0, &row, 5.0, 60.2).find("over its CPU budget"), std::string::npos);
    EXPECT_NE(tb::hung_message("S.T", 60.0, 60.0, nullptr, 5.0, 60.2).find("unbudgeted"), std::string::npos);
}

TEST(BudgetMessages, ATimeoutIsWaitedWhenItsCpuWasWithinBudgetAndRegressedWhenOver) {
    tb::Row row;
    row.cpu_median_s = 10.0;
    row.runs = 3;
    EXPECT_STREQ(tb::classify_timeout(&row, 9.0), "waited");
    EXPECT_STREQ(tb::classify_timeout(&row, 10.0 * tb::kCpuFactor), "waited");
    EXPECT_STREQ(tb::classify_timeout(&row, 10.0 * tb::kCpuFactor + 0.1), "regressed");
    EXPECT_STREQ(tb::classify_timeout(nullptr, 11.0), "unbudgeted");
}

TEST(BudgetCpu, TheProcessCpuClockCountsEveryThread) {
    // The main thread only waits; two other threads spin. The clock must move by what they use. It is read until it has
    // moved 0.1 s (not for a fixed wall time: a loaded box can starve two spinning threads for a while, and the clock ticks
    // in kClockTickS steps), with a 60 s cap so a clock that never moves fails instead of hanging.
    const double before = tb::process_cpu_seconds();
    std::atomic<bool> stop{false};
    std::atomic<unsigned long long> sink{0};
    const auto spin = [&] {
        unsigned long long x = 1;
        while (!stop.load(std::memory_order_relaxed)) {
            for (int i = 0; i < 10000; ++i) x = x * 6364136223846793005ULL + 1;
        }
        sink += x;
    };
    std::thread a(spin), b(spin);
    const auto t0 = std::chrono::steady_clock::now();
    double moved = 0;
    while (moved < 0.1 && std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 60.0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        moved = tb::process_cpu_seconds() - before;
    }
    stop = true;
    a.join();
    b.join();
    EXPECT_GE(moved, 0.1);
}

TEST(BudgetCpu, AMedianBelowEightClockTicksIsRefused) {
    // GetProcessTimes advances in 15.625 ms ticks (measured on this box: 207 steps, every one 15.625 ms), so a reading is
    // off by up to one tick and a used-minus-start by up to two. The 25% slack of k_cpu must cover that: median >= 8 ticks.
    EXPECT_DOUBLE_EQ(tb::kMinJudgedCpuS, 8 * tb::kClockTickS);
    EXPECT_EQ(parse("A.B\tdebug\t0.124\t3\t-\t\n").error, "line 2: a CPU median of 0.124 s is under 0.125 s (8 ticks of the CPU clock), too small to judge");
    EXPECT_EQ(parse("A.B\tdebug\t0.125\t3\t-\t\n").error, "");
}

TEST(BudgetWatchdog, FiresOnceNamingTheTestWhenNotDisarmedInTime) {
    std::atomic<int> fired{0};
    std::string who;
    double limit = 0;
    std::mutex m;
    tb::Watchdog w([&](const std::string& test, double l) {
        std::lock_guard<std::mutex> lock(m);
        who = test;
        limit = l;
        ++fired;
    });
    w.arm("S.Hangs", 0.1);
    const auto t0 = std::chrono::steady_clock::now();
    while (fired.load() == 0 && std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() < 5.0) std::this_thread::sleep_for(std::chrono::milliseconds(5));
    EXPECT_EQ(fired.load(), 1);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    EXPECT_EQ(fired.load(), 1) << "it fires once per arming";
    std::lock_guard<std::mutex> lock(m);
    EXPECT_EQ(who, "S.Hangs");
    EXPECT_DOUBLE_EQ(limit, 0.1);
}

TEST(BudgetWatchdog, ADisarmedOrRearmedTestNeverFiresTheOldArming) {
    std::atomic<int> fired{0};
    std::string who;
    std::mutex m;
    tb::Watchdog w([&](const std::string& test, double) {
        std::lock_guard<std::mutex> lock(m);
        who = test;
        ++fired;
    });
    w.arm("S.First", 0.15);
    w.disarm();
    w.arm("S.Second", 0.15);
    w.arm("S.Third", 0.5);  // replaces the second arming: it must not fire at 0.15 s
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    EXPECT_EQ(fired.load(), 0);
    w.disarm();
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    EXPECT_EQ(fired.load(), 0);
}

TEST(BudgetTableFile, TheCommittedTableParsesAndEveryMedianHasItsRuns) {
    std::ifstream in(std::string(SPADE_TESTS_DIR) + "/budget/test_budget.tsv", std::ios::binary);
    ASSERT_TRUE(in.good());
    const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    const tb::Table t = tb::parse_table(text);
    ASSERT_EQ(t.error, "");
    EXPECT_FALSE(t.rows.empty());
    for (const tb::Row& r : t.rows) {
        if (r.cpu_median_s) {
            EXPECT_GE(r.runs, 3) << r.test;
        }
        EXPECT_FALSE(r.note.empty() && r.cpu_median_s) << r.test << " has a median and no note naming where it came from";
    }
}

// The table main() loaded for THIS process (the committed one, or SPADE_BUDGET_TABLE's). A table that is missing or refused does not
// stop the run: every other test runs unbudgeted, and this is the one test that fails, naming the fault.
TEST(BudgetTable, TheTableThisRunLoadedHasNoFault) {
    EXPECT_EQ(tb::table_load_error(), "") << "every test in this run was unbudgeted (watchdog only) because of it";
}
