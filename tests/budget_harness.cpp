// RED stub: every function answers "nothing" so the tests fail by assertion, not by compile error. The GREEN commit replaces it.
#include "budget_harness.hpp"

namespace spade::test_budget {

const Row* Table::find(std::string_view, std::string_view) const { return nullptr; }
Table parse_table(std::string_view) { return Table{}; }
const char* build_config() { return "debug"; }
double watchdog_s(const Row*, double) { return 0.0; }
double floor_from_env() { return 0.0; }
std::optional<double> cpu_limit_s(const Row*) { return std::nullopt; }
CpuVerdict cpu_verdict(const Row*, double) { return CpuVerdict::Unbudgeted; }
std::string over_message(double, double, double, double) { return ""; }
const char* classify_timeout(const Row*, double) { return ""; }
std::string log_line(std::string_view, double, double, const Row*, double) { return ""; }
std::string hung_message(std::string_view, double, double, const Row*, double, double) { return ""; }
double process_cpu_seconds() { return 0.0; }
Watchdog::Watchdog(Fire fire) : fire_(std::move(fire)) {}
Watchdog::~Watchdog() {
    if (thread_.joinable()) thread_.join();
}
void Watchdog::arm(std::string, double) {}
void Watchdog::disarm() {}
void Watchdog::run() {}

}  // namespace spade::test_budget
