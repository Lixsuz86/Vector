#include <catch2/catch_test_macros.hpp>

#include <vectors/version.hpp>

#include <string>

TEST_CASE("library exposes a semantic version", "[smoke]") {
    const std::string expected = std::to_string(vectors::kVersionMajor) + "." +
                                 std::to_string(vectors::kVersionMinor) + "." +
                                 std::to_string(vectors::kVersionPatch);

    REQUIRE_FALSE(vectors::VersionString().empty());
    REQUIRE(vectors::VersionString() == expected);
}
