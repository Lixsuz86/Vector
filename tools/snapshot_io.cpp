#include "snapshot_io.hpp"

#include <cstdio>
#include <fstream>
#include <ios>
#include <limits>
#include <span>
#include <vector>

namespace vectors::tools {

const char* SnapshotIoErrorName(SnapshotIoError error) noexcept {
    switch (error) {
    case SnapshotIoError::None:
        return "none";
    case SnapshotIoError::OpenFailed:
        return "failed to open snapshot file";
    case SnapshotIoError::ReadFailed:
        return "failed to read snapshot file";
    case SnapshotIoError::WriteFailed:
        return "failed to write snapshot file";
    case SnapshotIoError::FileTooLarge:
        return "snapshot file exceeds size limit";
    case SnapshotIoError::InvalidSnapshot:
        return "invalid snapshot data";
    }
    return "unknown snapshot I/O error";
}

SnapshotIoResult SaveSnapshotFile(const World& world, const std::string& path) {
    const std::vector<std::uint8_t> bytes = world.SaveSnapshot();
    if (bytes.empty()) {
        return SnapshotIoResult{SnapshotIoError::InvalidSnapshot, SnapshotError::InvalidData};
    }
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    if (!output.is_open()) {
        return SnapshotIoResult{SnapshotIoError::OpenFailed};
    }
    output.write(reinterpret_cast<const char*>(bytes.data()),
                 static_cast<std::streamsize>(bytes.size()));
    output.flush();
    if (!output.good()) {
        output.close();
        (void)std::remove(path.c_str());
        return SnapshotIoResult{SnapshotIoError::WriteFailed};
    }
    return SnapshotIoResult{};
}

SnapshotIoResult LoadSnapshotFile(World& world, const std::string& path) {
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input.is_open()) {
        return SnapshotIoResult{SnapshotIoError::OpenFailed};
    }
    const std::streampos end = input.tellg();
    if (end < std::streampos(0)) {
        return SnapshotIoResult{SnapshotIoError::ReadFailed};
    }
    const auto fileSize = static_cast<std::uint64_t>(end);
    if (fileSize > kMaxSnapshotFileBytes) {
        return SnapshotIoResult{SnapshotIoError::FileTooLarge};
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(fileSize));
    input.seekg(0, std::ios::beg);
    if (!bytes.empty()) {
        input.read(reinterpret_cast<char*>(bytes.data()),
                   static_cast<std::streamsize>(bytes.size()));
        if (input.gcount() != static_cast<std::streamsize>(bytes.size())) {
            return SnapshotIoResult{SnapshotIoError::ReadFailed};
        }
    }
    const SnapshotLoadResult load = world.LoadSnapshot(bytes);
    if (!load.Ok()) {
        return SnapshotIoResult{SnapshotIoError::InvalidSnapshot, load.error};
    }
    return SnapshotIoResult{};
}

} // namespace vectors::tools
