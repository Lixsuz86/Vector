#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

#include <vectors/collision/shapes.hpp>
#include <vectors/dynamics/body.hpp>
#include <vectors/math/real.hpp>
#include <vectors/math/rot2.hpp>
#include <vectors/math/transform2.hpp>
#include <vectors/math/vec2.hpp>
#include <vectors/world/snapshot.hpp>
#include <vectors/world/world.hpp>

#include "snapshot_io.hpp"
#include "state_hash.hpp"

namespace {

using vectors::BodyDef;
using vectors::BodyResult;
using vectors::BodyType;
using vectors::MakeBox;
using vectors::Real;
using vectors::Rot2;
using vectors::SnapshotError;
using vectors::Transform2;
using vectors::Vec2;
using vectors::World;
using vectors::examples::WorldStateHash;
using vectors::tools::kMaxSnapshotFileBytes;
using vectors::tools::LoadSnapshotFile;
using vectors::tools::SaveSnapshotFile;
using vectors::tools::SnapshotIoError;
using vectors::tools::SnapshotIoErrorName;
using vectors::tools::SnapshotIoResult;

constexpr Real kDt = 1.0F / 60.0F;

struct TempFile {
    std::filesystem::path path;

    explicit TempFile(std::string name)
        : path(std::filesystem::temp_directory_path() / std::move(name)) {
        std::error_code ignored;
        std::filesystem::remove(path, ignored);
    }

    ~TempFile() {
        std::error_code ignored;
        std::filesystem::remove(path, ignored);
    }

    TempFile(const TempFile&) = delete;
    TempFile& operator=(const TempFile&) = delete;
};

World BuildIoWorld() {
    World world;
    (void)world.SetGravity(Vec2{0.0F, -9.81F});
    BodyDef floorDef{};
    floorDef.type = BodyType::Static;
    floorDef.shape = MakeBox(5.0F, 0.5F).shape;
    floorDef.transform = Transform2{Rot2{}, Vec2{0.0F, 0.0F}};
    floorDef.density = 1.0F;
    (void)world.AddBody(floorDef);
    for (int i = 0; i < 4; ++i) {
        BodyDef boxDef{};
        boxDef.type = BodyType::Dynamic;
        boxDef.shape = MakeBox(0.4F, 0.4F).shape;
        boxDef.transform = Transform2{Rot2::FromAngle(0.1F * static_cast<Real>(i)),
                                      Vec2{0.0F, 0.9F + static_cast<Real>(i) * 0.85F}};
        boxDef.density = 1.0F;
        (void)world.AddBody(boxDef);
    }
    return world;
}

TEST_CASE("Snapshot file helper saves and loads worlds", "[tools][snapshot]") {
    TempFile file("vectors_snapshot_io_roundtrip.bin");
    World source = BuildIoWorld();
    for (int step = 0; step < 40; ++step) {
        REQUIRE(source.Step(kDt));
    }
    const SnapshotIoResult saved = SaveSnapshotFile(source, file.path.string());
    REQUIRE(saved.Ok());
    REQUIRE(saved.error == SnapshotIoError::None);
    REQUIRE(std::filesystem::exists(file.path));
    const std::vector<std::uint8_t> memoryBytes = source.SaveSnapshot();
    REQUIRE(std::filesystem::file_size(file.path) == memoryBytes.size());

    World restored;
    const SnapshotIoResult loaded = LoadSnapshotFile(restored, file.path.string());
    REQUIRE(loaded.Ok());
    REQUIRE(restored.SaveSnapshot() == memoryBytes);
    REQUIRE(restored.BodyCount() == source.BodyCount());
    for (int step = 0; step < 60; ++step) {
        REQUIRE(restored.Step(kDt));
        REQUIRE(source.Step(kDt));
    }
    REQUIRE(WorldStateHash(restored) == WorldStateHash(source));
}

TEST_CASE("Snapshot file helper reports I/O and validation errors", "[tools][snapshot]") {
    TempFile missing("vectors_snapshot_io_missing.bin");
    World world = BuildIoWorld();
    const std::vector<std::uint8_t> before = world.SaveSnapshot();

    const SnapshotIoResult missingLoad = LoadSnapshotFile(world, missing.path.string());
    REQUIRE(missingLoad.error == SnapshotIoError::OpenFailed);
    REQUIRE(world.SaveSnapshot() == before);

    const SnapshotIoResult badSave =
        SaveSnapshotFile(world, (missing.path / "nested" / "file.bin").string());
    REQUIRE(badSave.error == SnapshotIoError::OpenFailed);

    TempFile empty("vectors_snapshot_io_empty.bin");
    {
        std::ofstream emptyFile(empty.path, std::ios::binary);
        REQUIRE(emptyFile.is_open());
    }
    const SnapshotIoResult emptyLoad = LoadSnapshotFile(world, empty.path.string());
    REQUIRE(emptyLoad.error == SnapshotIoError::InvalidSnapshot);
    REQUIRE(emptyLoad.snapshotError == SnapshotError::TruncatedData);
    REQUIRE(world.SaveSnapshot() == before);

    TempFile corrupted("vectors_snapshot_io_corrupted.bin");
    REQUIRE(SaveSnapshotFile(world, corrupted.path.string()).Ok());
    {
        std::vector<std::uint8_t> bytes = before;
        REQUIRE(bytes.size() > 12U);
        bytes[bytes.size() - 12U] ^= 0x5AU;
        std::ofstream output(corrupted.path, std::ios::binary | std::ios::trunc);
        REQUIRE(output.is_open());
        output.write(reinterpret_cast<const char*>(bytes.data()),
                     static_cast<std::streamsize>(bytes.size()));
    }
    const SnapshotIoResult corruptedLoad = LoadSnapshotFile(world, corrupted.path.string());
    REQUIRE(corruptedLoad.error == SnapshotIoError::InvalidSnapshot);
    REQUIRE(corruptedLoad.snapshotError == SnapshotError::InvalidData);
    REQUIRE(world.SaveSnapshot() == before);

    REQUIRE(kMaxSnapshotFileBytes >= 1024U);
    REQUIRE(SnapshotIoErrorName(SnapshotIoError::FileTooLarge) != nullptr);
    REQUIRE(SnapshotIoErrorName(SnapshotIoError::InvalidSnapshot) != nullptr);
}

} // namespace
