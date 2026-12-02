#include "budget_harness.hpp"

#if defined(_MSC_VER)
#pragma warning(disable : 4996)  // std::getenv: MSVC deprecates it, and a test reads its knobs from the environment
#endif

#include <algorithm>
#include <charconv>
#include <cstdio>
#include <cstdlib>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <ctime>
#endif

namespace spade::test_budget {

namespace {

constexpr std::string_view kHeader = "test\tconfig\tcpu_median_s\truns\tquiet_wall_s\tnote";

std::vector<std::string_view> split_tabs(std::string_view line) {
    std::vector<std::string_view> out;
    std::size_t at = 0;
    for (;;) {
        const std::size_t tab = line.find('\t', at);
        if (tab == std::string_view::npos) {
            out.push_back(line.substr(at));
            return out;
        }
        out.push_back(line.substr(at, tab - at));
        at = tab + 1;
    }
}

bool parse_positive(std::string_view text, double& out) {
    if (text.empty()) return false;
    double v = 0;
    const auto r = std::from_chars(text.data(), text.data() + text.size(), v);
    if (r.ec != std::errc() || r.ptr != text.data() + text.size()) return false;
    if (!(v > 0.0)) return false;
    out = v;
    return true;
}

bool parse_count(std::string_view text, int& out) {
    int v = 0;
    const auto r = std::from_chars(text.data(), text.data() + text.size(), v);
    if (text.empty() || r.ec != std::errc() || r.ptr != text.data() + text.size() || v < 0) return false;
    out = v;
    return true;
}

Table fail(Table t, std::size_t line_no, const std::string& why) {
    t.rows.clear();
    t.error = "line " + std::to_string(line_no) + ": " + why;
    return t;
}

std::string seconds(double s, int decimals = 3) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.*f", decimals, s);
    return buf;
}

}  // namespace

const Row* Table::find(std::string_view test, std::string_view config) const {
    for (const Row& r : rows)
        if (r.test == test && r.config == config) return &r;
    return nullptr;
}

Table parse_table(std::string_view text) {
    Table t;
    if (text.find('\r') != std::string_view::npos) return fail(t, 1, "the file has a carriage return; it is LF only");
    bool have_header = false;
    std::size_t line_no = 0;
    std::size_t at = 0;
    while (at <= text.size()) {
        std::size_t nl = text.find('\n', at);
        if (nl == std::string_view::npos) nl = text.size();
        const std::string_view line = text.substr(at, nl - at);
        at = nl + 1;
        ++line_no;
        if (line.empty() || line.front() == '#') continue;
        if (!have_header) {
            if (line != kHeader) return fail(t, line_no, "the header is not exactly \"" + std::string(kHeader) + "\"");
            have_header = true;
            continue;
        }
        const std::vector<std::string_view> c = split_tabs(line);
        if (c.size() != 6) return fail(t, line_no, "expected 6 tab-separated columns, found " + std::to_string(c.size()));
        Row row;
        row.test = std::string(c[0]);
        row.config = std::string(c[1]);
        row.note = std::string(c[5]);
        if (row.test.empty()) return fail(t, line_no, "the test name is empty");
        if (row.config != "debug" && row.config != "release") return fail(t, line_no, "config \"" + row.config + "\" is not debug or release");
        if (c[2] != "-") {
            double v = 0;
            if (!parse_positive(c[2], v)) return fail(t, line_no, "cpu_median_s \"" + std::string(c[2]) + "\" is not a positive number or -");
            row.cpu_median_s = v;
        }
        if (c[3] == "-") {
            row.runs = 0;
        } else if (!parse_count(c[3], row.runs)) {
            return fail(t, line_no, "runs \"" + std::string(c[3]) + "\" is not a count or -");
        }
        if (row.cpu_median_s && *row.cpu_median_s < kMinJudgedCpuS)
            return fail(t, line_no, "a CPU median of " + seconds(*row.cpu_median_s) + " s is under " + seconds(kMinJudgedCpuS) + " s (8 ticks of the CPU clock), too small to judge");
        if (row.cpu_median_s && row.runs < 3) return fail(t, line_no, "a CPU median over " + std::to_string(row.runs) + " runs; it needs at least 3");
        if (c[4] != "-") {
            double v = 0;
            if (!parse_positive(c[4], v)) return fail(t, line_no, "quiet_wall_s \"" + std::string(c[4]) + "\" is not a positive number or -");
            row.quiet_wall_s = v;
        }
        if (t.find(row.test, row.config)) return fail(t, line_no, "a second row for " + row.test + " (" + row.config + ")");
        if (watchdog_s(&row) + kBackstopMarginS > kBackstopS)
            return fail(t, line_no, "the watchdog of " + row.test + " (" + seconds(watchdog_s(&row), 0) + " s) is past ctest's backstop of " + seconds(kBackstopS, 0) + " s less " + seconds(kBackstopMarginS, 0) + " s");
        t.rows.push_back(std::move(row));
    }
    if (!have_header) return fail(t, 1, "no header line");
    return t;
}

const char* build_config() {
#if defined(NDEBUG)
    return "release";
#else
    return "debug";
#endif
}

double watchdog_s(const Row* row, double floor_s) {
    if (row == nullptr || !row->quiet_wall_s) return floor_s;
    return std::max(floor_s, kWallFactor * *row->quiet_wall_s);
}

double floor_from_env(double base_s) {
    const char* env = std::getenv("SPADE_BUDGET_FLOOR_S");
    double v = 0;
    if (env != nullptr && parse_positive(env, v) && v < base_s) return v;
    return base_s;
}

std::string& table_load_error() {
    static std::string error;
    return error;
}

std::optional<double> cpu_limit_s(const Row* row) {
    if (row == nullptr || !row->cpu_median_s) return std::nullopt;
    return *row->cpu_median_s * kCpuFactor;
}

CpuVerdict cpu_verdict(const Row* row, double used_s) {
    const std::optional<double> limit = cpu_limit_s(row);
    if (!limit) return CpuVerdict::Unbudgeted;
    return used_s > *limit ? CpuVerdict::Over : CpuVerdict::Within;
}

std::string over_message(double used_s, double limit_s, double median_s, double wall_s) {
    return "CPU budget exceeded: used " + seconds(used_s) + " s of " + seconds(limit_s) + " s (median " + seconds(median_s) +
           " s x " + seconds(kCpuFactor, 2) + "), wall " + seconds(wall_s) + " s";
}

const char* classify_timeout(const Row* row, double cpu_used_s) {
    switch (cpu_verdict(row, cpu_used_s)) {
        case CpuVerdict::Unbudgeted: return "unbudgeted";
        case CpuVerdict::Within: return "waited";
        case CpuVerdict::Over: return "regressed";
    }
    return "unbudgeted";
}

std::string log_line(std::string_view test, double cpu_s, double wall_s, const Row* row, double floor_s) {
    const std::optional<double> limit = cpu_limit_s(row);
    const char* verdict = "unbudgeted";
    switch (cpu_verdict(row, cpu_s)) {
        case CpuVerdict::Within: verdict = "within"; break;
        case CpuVerdict::Over: verdict = "over"; break;
        case CpuVerdict::Unbudgeted: break;
    }
    std::string s = "[ budget   ] ";
    s += test;
    s += " cpu=" + seconds(cpu_s) + " s wall=" + seconds(wall_s) + " s wall/cpu=" + (cpu_s > 0.0 ? seconds(wall_s / cpu_s, 2) : std::string("-"));
    s += " cpu_budget=" + (limit ? seconds(*limit) + " s" : std::string("none"));
    s += " watchdog=" + seconds(watchdog_s(row, floor_s), 0) + " s verdict=" + verdict;
    return s;
}

std::string hung_message(std::string_view test, double limit_s, double floor_s, const Row* row, double cpu_so_far_s, double wall_s) {
    std::string s = "[ hung     ] ";
    s += test;
    s += ": no finish in " + seconds(limit_s, 0) + " s (watchdog max(" + seconds(floor_s, 0) + " s floor, " + seconds(kWallFactor, 0) + " x quiet wall " +
         (row != nullptr && row->quiet_wall_s ? seconds(*row->quiet_wall_s) + " s" : std::string("none")) + ")); cpu so far " + seconds(cpu_so_far_s) + " s, ";
    switch (cpu_verdict(row, cpu_so_far_s)) {
        case CpuVerdict::Within: s += "within its CPU budget"; break;
        case CpuVerdict::Over: s += "over its CPU budget"; break;
        case CpuVerdict::Unbudgeted: s += "unbudgeted"; break;
    }
    s += "; wall " + seconds(wall_s, 1) + " s";
    return s;
}

double process_cpu_seconds() {
#if defined(_WIN32)
    FILETIME created, exited, kernel, user;
    if (!GetProcessTimes(GetCurrentProcess(), &created, &exited, &kernel, &user)) return 0.0;
    const auto ticks = [](const FILETIME& f) { return static_cast<double>((static_cast<unsigned long long>(f.dwHighDateTime) << 32) | f.dwLowDateTime); };
    return (ticks(kernel) + ticks(user)) * 1e-7;
#else
    timespec ts{};
    if (clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts) != 0) return 0.0;
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
#endif
}

Watchdog::Watchdog(Fire fire) : fire_(std::move(fire)), thread_([this] { run(); }) {}

Watchdog::~Watchdog() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    cv_.notify_all();
    thread_.join();
}

void Watchdog::arm(std::string test, double limit_s) {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        test_ = std::move(test);
        limit_s_ = limit_s;
        deadline_ = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(limit_s));
        armed_ = true;
        ++generation_;
    }
    cv_.notify_all();
}

void Watchdog::disarm() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        armed_ = false;
        ++generation_;
    }
    cv_.notify_all();
}

void Watchdog::run() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (!stop_) {
        if (!armed_) {
            cv_.wait(lock, [this] { return stop_ || armed_; });
            continue;
        }
        const std::uint64_t seen = generation_;
        if (cv_.wait_until(lock, deadline_, [this, seen] { return stop_ || generation_ != seen; })) continue;
        // The deadline passed with the same arming still in place.
        armed_ = false;
        const std::string test = test_;
        const double limit = limit_s_;
        lock.unlock();
        fire_(test, limit);
        lock.lock();
    }
}

}  // namespace spade::test_budget
