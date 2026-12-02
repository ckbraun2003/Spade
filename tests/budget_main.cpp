// spade_tests' main(): gtest's, plus the per-test budget listener (budget_harness.hpp, O322 part B). It replaces
// GTest::gtest_main, so every test, run alone under ctest or all together, is measured the same way.
#include <gtest/gtest.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>

#include "budget_harness.hpp"

#if defined(_MSC_VER)
#pragma warning(disable : 4996)  // std::getenv: MSVC deprecates it, and a test reads its knobs from the environment
#endif

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <unistd.h>
#endif

#ifndef SPADE_TESTS_DIR
#error "SPADE_TESTS_DIR names the tests directory (tests/CMakeLists.txt)"
#endif

namespace {

namespace tb = spade::test_budget;

// Written without stdio: the hung test may hold stdout's lock.
void raw_stderr(const std::string& text) {
    const std::string line = text + "\n";
#if defined(_WIN32)
    DWORD wrote = 0;
    WriteFile(GetStdHandle(STD_ERROR_HANDLE), line.data(), static_cast<DWORD>(line.size()), &wrote, nullptr);
    WriteFile(GetStdHandle(STD_OUTPUT_HANDLE), line.data(), static_cast<DWORD>(line.size()), &wrote, nullptr);
#else
    const ssize_t a = write(2, line.data(), line.size());
    const ssize_t b = write(1, line.data(), line.size());
    (void)a;
    (void)b;
#endif
}

class BudgetListener final : public ::testing::EmptyTestEventListener {
public:
    BudgetListener(tb::Table table, double floor_s)
        : table_(std::move(table)), floor_s_(floor_s), watchdog_([this](const std::string& test, double limit_s) { hung(test, limit_s); }) {}

    void OnTestStart(const ::testing::TestInfo& info) override {
        name_ = std::string(info.test_suite_name()) + "." + info.name();
        row_ = table_.find(name_, tb::build_config());
        cpu0_ = tb::process_cpu_seconds();
        wall0_ = std::chrono::steady_clock::now();
        watchdog_.arm(name_, tb::watchdog_s(row_, floor_s_));
    }

    void OnTestEnd(const ::testing::TestInfo&) override {
        watchdog_.disarm();
        const double cpu = tb::process_cpu_seconds() - cpu0_;
        const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0_).count();
        std::printf("%s\n", tb::log_line(name_, cpu, wall, row_, floor_s_).c_str());
        if (tb::cpu_verdict(row_, cpu) == tb::CpuVerdict::Over) {
            ADD_FAILURE() << tb::over_message(cpu, *tb::cpu_limit_s(row_), *row_->cpu_median_s, wall);
        }
        std::fflush(stdout);
    }

private:
    void hung(const std::string& test, double limit_s) {
        const double cpu = tb::process_cpu_seconds() - cpu0_;
        const double wall = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall0_).count();
        raw_stderr(tb::hung_message(test, limit_s, floor_s_, row_, cpu, wall));
        std::_Exit(tb::kHungExit);
    }

    tb::Table table_;
    double floor_s_;
    std::string name_;
    const tb::Row* row_ = nullptr;
    double cpu0_ = 0;
    std::chrono::steady_clock::time_point wall0_;
    tb::Watchdog watchdog_;
};

}  // namespace

int main(int argc, char** argv) {
    ::testing::InitGoogleTest(&argc, argv);

    const char* env = std::getenv("SPADE_BUDGET_TABLE");
    const std::string path = env != nullptr && *env != '\0' ? std::string(env) : std::string(SPADE_TESTS_DIR) + "/budget/test_budget.tsv";
    // A table that cannot be opened or is refused does not end the process: main() returning here, before RUN_ALL_TESTS, failed
    // gtest_discover_tests and with it the whole build (a CRLF checkout of the table did exactly that, gate 57). The run goes on
    // with no rows, so every test is unbudgeted, and one named test, BudgetTable.TheTableThisRunLoadedHasNoFault, fails with the fault.
    tb::Table table;
    std::string fault;
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        fault = "the budget table " + path + " cannot be opened";
    } else {
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        table = tb::parse_table(text);
        if (!table.error.empty()) {
            fault = "the budget table " + path + ": " + table.error;
            table = tb::Table{};
        }
    }
    if (!fault.empty()) {
        tb::table_load_error() = fault;
        std::fprintf(stderr,
                     "spade_tests: %s\n  every test runs unbudgeted, its watchdog %.0f s (the backstop less its margin); "
                     "BudgetTable.TheTableThisRunLoadedHasNoFault fails and names this\n",
                     fault.c_str(), tb::kUnusableTableFloorS);
    }

    // Ahead of gtest's own printer, so a failure added at a test's end is printed with that test.
    ::testing::TestEventListeners& listeners = ::testing::UnitTest::GetInstance()->listeners();
    ::testing::TestEventListener* printer = listeners.Release(listeners.default_result_printer());
    listeners.Append(new BudgetListener(std::move(table), tb::floor_from_env(fault.empty() ? tb::kFloorS : tb::kUnusableTableFloorS)));
    if (printer != nullptr) listeners.Append(printer);
    return RUN_ALL_TESTS();
}
