#pragma once

#include <cstdint>
#include <iosfwd>
#include <string>
#include <string_view>
#include <vector>

namespace vectors::examples {

enum class CheckStatus {
    Pass,
    Fail,
    Skip,
};

struct CheckResult {
    CheckStatus status = CheckStatus::Pass;
    std::string message;
};

[[nodiscard]] CheckResult Pass(std::string detail = {});
[[nodiscard]] CheckResult Fail(std::string reason);
[[nodiscard]] CheckResult Skip(std::string reason);

struct CheckContext {
    std::uint64_t seed = 0;
};

using CheckFn = CheckResult (*)(const CheckContext&);

struct CheckCase {
    std::string name;
    CheckFn fn = nullptr;
    bool perf = false;
};

struct RunSummary {
    int passed = 0;
    int failed = 0;
    int skipped = 0;
};

inline constexpr std::uint64_t kDefaultSeed = 0x5EED5EED5EED5EEDULL;

/// Console harness shared by all `vectors_phaseNN_check` executables.
///
/// Output contract (see AGENTS.md section 9):
///   [RUN ] name
///   [PASS] name [— detail]
///   [FAIL] name — reason
///   [SKIP] name — reason
///   Summary: X passed, Y failed, Z skipped
///
/// Exit codes: 0 = no failures, 1 = at least one failure, 2 = invalid CLI usage.
class Harness {
public:
    Harness(std::string title, std::ostream& out, std::ostream& err);

    /// Registers a check. Throws std::invalid_argument for an empty name or null function.
    void AddCheck(std::string name, CheckFn fn, bool perf = false);

    /// Runs every registered check in registration order and prints the report.
    [[nodiscard]] RunSummary RunAll(std::uint64_t seed);

    /// Parses `--list`, `--seed <n>` and runs the checks. Safe to call once per Harness.
    [[nodiscard]] int RunCli(int argc, char* argv[]);

    [[nodiscard]] const std::vector<CheckCase>& Checks() const noexcept;

    [[nodiscard]] static int ExitCode(const RunSummary& summary) noexcept;

    static void PrintList(const std::vector<CheckCase>& checks, std::ostream& out);

private:
    [[nodiscard]] int ReportUsageError(std::string_view message) const;

    std::string title_;
    std::vector<CheckCase> checks_;
    std::ostream& out_;
    std::ostream& err_;
};

} // namespace vectors::examples
