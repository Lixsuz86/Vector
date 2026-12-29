#include "check_harness.hpp"
#include "deterministic_rng.hpp"
#include "vectors/version.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>
#include <string_view>

namespace {

using vectors::examples::CheckContext;
using vectors::examples::CheckResult;
using vectors::examples::DeterministicRng;
using vectors::examples::Fail;
using vectors::examples::Harness;
using vectors::examples::Pass;
using vectors::examples::RunSummary;
using vectors::examples::Skip;

CheckResult ProbePass(const CheckContext&) {
    return Pass("ok");
}

CheckResult ProbeFail(const CheckContext&) {
    return Fail("boom");
}

CheckResult ProbeSkip(const CheckContext&) {
    return Skip("not applicable");
}

CheckResult LibraryLinksAndReportsVersion(const CheckContext&) {
    const std::string expected = std::to_string(vectors::kVersionMajor) + "." +
                                 std::to_string(vectors::kVersionMinor) + "." +
                                 std::to_string(vectors::kVersionPatch);
    const std::string_view actual = vectors::VersionString();
    if (actual.empty()) {
        return Fail("VersionString() returned an empty string");
    }
    if (actual != expected) {
        return Fail("VersionString()='" + std::string(actual) +
                    "' does not match compiled version '" + expected + "'");
    }
    return Pass("Vectors " + std::string(actual));
}

CheckResult Cpp20StandardActive(const CheckContext&) {
#if defined(_MSVC_LANG)
    constexpr long standard = _MSVC_LANG;
#else
    constexpr long standard = __cplusplus;
#endif
    if (standard < 202002L) {
        return Fail("C++20 or newer is required; compiled with " + std::to_string(standard));
    }
    return Pass("C++ standard macro " + std::to_string(standard));
}

CheckResult HarnessDetectsSuccessAndFailure(const CheckContext&) {
    std::ostringstream reportOut;
    std::ostringstream reportErr;
    Harness probe("probe", reportOut, reportErr);
    probe.AddCheck("probe_pass", &ProbePass);
    probe.AddCheck("probe_fail", &ProbeFail, true);
    probe.AddCheck("probe_skip", &ProbeSkip);

    const RunSummary summary = probe.RunAll(42U);
    if (summary.passed != 1 || summary.failed != 1 || summary.skipped != 1) {
        return Fail("RunAll counted checks incorrectly");
    }
    if (Harness::ExitCode(summary) != 1) {
        return Fail("a run with one failure must exit with code 1");
    }
    if (Harness::ExitCode(RunSummary{1, 0, 0}) != 0) {
        return Fail("a run without failures must exit with code 0");
    }

    const std::string report = reportOut.str();
    const std::array<std::string_view, 7> expectedLines = {
        "[RUN ] probe_pass",
        "[PASS] probe_pass \xE2\x80\x94 ok",
        "[RUN ] probe_fail",
        "[FAIL] probe_fail \xE2\x80\x94 boom",
        "[SKIP] probe_skip \xE2\x80\x94 not applicable",
        "Summary: 1 passed, 1 failed, 1 skipped",
        "[RUN ] probe_skip",
    };
    for (const std::string_view expected : expectedLines) {
        if (report.find(expected) == std::string::npos) {
            return Fail("harness report is missing expected line: " + std::string(expected));
        }
    }

    // --list must expose names in registration order and tag performance checks.
    std::ostringstream listOut;
    std::ostringstream listErr;
    Harness listHarness("probe", listOut, listErr);
    listHarness.AddCheck("probe_pass", &ProbePass);
    listHarness.AddCheck("probe_fail", &ProbeFail, true);
    listHarness.AddCheck("probe_skip", &ProbeSkip);
    char listArg0[] = "probe";
    char listArg1[] = "--list";
    char* listArgv[] = {listArg0, listArg1};
    if (listHarness.RunCli(2, listArgv) != 0) {
        return Fail("--list must exit with code 0");
    }
    if (listOut.str() != "probe_pass\nprobe_fail\t[perf]\nprobe_skip\n") {
        return Fail("--list output did not match the contract");
    }

    // Unknown arguments are usage errors and must exit with code 2.
    std::ostringstream badOut;
    std::ostringstream badErr;
    Harness badHarness("probe", badOut, badErr);
    badHarness.AddCheck("probe_pass", &ProbePass);
    char badArg0[] = "probe";
    char badArg1[] = "--unknown";
    char* badArgv[] = {badArg0, badArg1};
    if (badHarness.RunCli(2, badArgv) != 2) {
        return Fail("unknown CLI argument must exit with code 2");
    }
    if (badErr.str().find("unknown argument") == std::string::npos) {
        return Fail("CLI usage error must explain the invalid argument");
    }

    return Pass("pass/fail/skip classification, --list and exit codes verified");
}

CheckResult DeterministicRngKnownSequence(const CheckContext&) {
    // Reference vector for SplitMix64 seeded with 0.
    const std::array<std::uint64_t, 5> expected = {
        0xE220A8397B1DCDAFULL, 0x6E789E6AA1B965F4ULL, 0x06C45D188009454FULL,
        0xF88BB8A8724C81ECULL, 0x1B39896A51A8749BULL,
    };

    DeterministicRng known(0U);
    for (std::size_t i = 0; i < expected.size(); ++i) {
        const std::uint64_t actual = known.NextU64();
        if (actual != expected[i]) {
            return Fail("SplitMix64 reference vector mismatch at index " + std::to_string(i));
        }
    }

    DeterministicRng first(42U);
    DeterministicRng second(42U);
    for (int i = 0; i < 16; ++i) {
        if (first.NextU64() != second.NextU64()) {
            return Fail("equal seeds produced different NextU64 sequences");
        }
        const std::uint64_t firstBelow = first.NextBelow(1000U);
        const std::uint64_t secondBelow = second.NextBelow(1000U);
        if (firstBelow != secondBelow) {
            return Fail("equal seeds produced different NextBelow sequences");
        }
        if (firstBelow >= 1000U) {
            return Fail("NextBelow returned a value outside [0, bound)");
        }
    }

    if (first.NextBelow(0U) != 0U) {
        return Fail("NextBelow(0) must return 0");
    }

    return Pass("SplitMix64 seed-0 vector and repeated-seed sequence verified");
}

} // namespace

int main(int argc, char* argv[]) {
    Harness harness("Vectors - Phase 00 check (bootstrap)", std::cout, std::cerr);
    harness.AddCheck("library_links_and_reports_version", &LibraryLinksAndReportsVersion);
    harness.AddCheck("cpp20_standard_active", &Cpp20StandardActive);
    harness.AddCheck("check_harness_detects_success_and_failure", &HarnessDetectsSuccessAndFailure);
    harness.AddCheck("deterministic_rng_known_sequence", &DeterministicRngKnownSequence);
    return harness.RunCli(argc, argv);
}
