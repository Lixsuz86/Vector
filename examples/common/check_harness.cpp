#include "check_harness.hpp"

#include <charconv>
#include <exception>
#include <ostream>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <utility>

namespace vectors::examples {

namespace {

constexpr std::string_view kEmDash = "\xE2\x80\x94";

} // namespace

CheckResult Pass(std::string detail) {
    return CheckResult{CheckStatus::Pass, std::move(detail)};
}

CheckResult Fail(std::string reason) {
    return CheckResult{CheckStatus::Fail, std::move(reason)};
}

CheckResult Skip(std::string reason) {
    return CheckResult{CheckStatus::Skip, std::move(reason)};
}

Harness::Harness(std::string title, std::ostream& out, std::ostream& err)
    : title_(std::move(title)), out_(out), err_(err) {}

void Harness::AddCheck(std::string name, CheckFn fn, bool perf) {
    if (name.empty()) {
        throw std::invalid_argument("check name must not be empty");
    }
    if (fn == nullptr) {
        throw std::invalid_argument("check function must not be null");
    }
    checks_.push_back(CheckCase{std::move(name), fn, perf});
}

RunSummary Harness::RunAll(std::uint64_t seed) {
    RunSummary summary;
    const CheckContext context{seed};

    out_ << title_ << '\n';
    out_ << "Seed: " << seed << '\n';

    for (const CheckCase& check : checks_) {
        out_ << "[RUN ] " << check.name << '\n';

        CheckResult result;
        try {
            result = check.fn(context);
        } catch (const std::exception& exception) {
            result = Fail(std::string("unexpected exception: ") + exception.what());
        } catch (...) {
            result = Fail("unexpected unknown exception");
        }

        switch (result.status) {
        case CheckStatus::Pass:
            ++summary.passed;
            out_ << "[PASS] " << check.name;
            if (!result.message.empty()) {
                out_ << ' ' << kEmDash << ' ' << result.message;
            }
            out_ << '\n';
            break;

        case CheckStatus::Fail:
            ++summary.failed;
            out_ << "[FAIL] " << check.name;
            if (!result.message.empty()) {
                out_ << ' ' << kEmDash << ' ' << result.message;
            }
            out_ << '\n';
            break;

        case CheckStatus::Skip:
            ++summary.skipped;
            out_ << "[SKIP] " << check.name;
            if (!result.message.empty()) {
                out_ << ' ' << kEmDash << ' ' << result.message;
            }
            out_ << '\n';
            break;
        }
    }

    out_ << "Summary: " << summary.passed << " passed, " << summary.failed << " failed, "
         << summary.skipped << " skipped\n";
    return summary;
}

int Harness::RunCli(int argc, char* argv[]) {
    bool listOnly = false;
    std::uint64_t seed = kDefaultSeed;

    for (int i = 1; i < argc; ++i) {
        const std::string_view argument(argv[i]);
        if (argument == "--list") {
            listOnly = true;
            continue;
        }
        if (argument == "--seed") {
            if (i + 1 >= argc) {
                return ReportUsageError("--seed requires a value");
            }
            const std::string_view value(argv[++i]);
            std::uint64_t parsed = 0;
            const char* const begin = value.data();
            const char* const end = begin + value.size();
            const auto [ptr, ec] = std::from_chars(begin, end, parsed);
            if (ec != std::errc{} || ptr != end) {
                return ReportUsageError("--seed expects an unsigned 64-bit decimal integer");
            }
            seed = parsed;
            continue;
        }
        return ReportUsageError("unknown argument: " + std::string(argument));
    }

    if (listOnly) {
        PrintList(checks_, out_);
        return 0;
    }

    return ExitCode(RunAll(seed));
}

const std::vector<CheckCase>& Harness::Checks() const noexcept {
    return checks_;
}

int Harness::ExitCode(const RunSummary& summary) noexcept {
    return summary.failed == 0 ? 0 : 1;
}

void Harness::PrintList(const std::vector<CheckCase>& checks, std::ostream& out) {
    for (const CheckCase& check : checks) {
        out << check.name;
        if (check.perf) {
            out << "\t[perf]";
        }
        out << '\n';
    }
}

int Harness::ReportUsageError(std::string_view message) const {
    err_ << "error: " << message << '\n';
    err_ << "usage: vectors_phaseNN_check [--list] [--seed <unsigned 64-bit decimal>]\n";
    return 2;
}

} // namespace vectors::examples
