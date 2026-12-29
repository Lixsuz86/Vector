#pragma once

#include <compare>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace vectors {

class World;

/// Strongly typed generational handle. Tag makes Body and Shape handles distinct types.
///
/// The default-constructed handle is invalid. Equality and ordering compare the
/// integer index and generation deterministically, never floating-point values.
template <typename Tag>
class Handle {
public:
    using IndexType = std::uint32_t;
    using GenerationType = std::uint32_t;

    static constexpr IndexType kInvalidIndex = std::numeric_limits<IndexType>::max();
    static constexpr GenerationType kInvalidGeneration = 0U;

    constexpr Handle() noexcept = default;

    [[nodiscard]] static constexpr Handle Invalid() noexcept {
        return Handle{};
    }

    [[nodiscard]] static constexpr Handle FromParts(IndexType index,
                                                    GenerationType generation) noexcept {
        return Handle{index, generation};
    }

    [[nodiscard]] constexpr bool IsValid() const noexcept {
        return index_ != kInvalidIndex && generation_ != kInvalidGeneration;
    }

    [[nodiscard]] constexpr IndexType Index() const noexcept {
        return index_;
    }

    [[nodiscard]] constexpr GenerationType Generation() const noexcept {
        return generation_;
    }

    /// Packs generation in the high 32 bits and index in the low 32 bits.
    [[nodiscard]] constexpr std::uint64_t Value() const noexcept {
        return (static_cast<std::uint64_t>(generation_) << 32U) |
               static_cast<std::uint64_t>(index_);
    }

    friend constexpr bool operator==(const Handle&, const Handle&) noexcept = default;
    friend constexpr auto operator<=>(const Handle&, const Handle&) noexcept = default;

private:
    constexpr Handle(IndexType index, GenerationType generation) noexcept
        : index_(index), generation_(generation) {}

    IndexType index_ = kInvalidIndex;
    GenerationType generation_ = kInvalidGeneration;
};

/// Allocates handles from recycled slots and validates generation on lookup/release.
///
/// Slots are stored contiguously. Acquire may grow the slot array; Release never
/// allocates and recycles the slot in LIFO order. Releasing a slot increments its
/// generation so handles obtained before reuse become stale and are rejected.
template <typename Tag>
class HandlePool {
public:
    using HandleType = Handle<Tag>;
    using Index = typename HandleType::IndexType;
    using Generation = typename HandleType::GenerationType;

    HandlePool() noexcept = default;

    explicit HandlePool(std::size_t reserveCount) {
        slots_.reserve(reserveCount);
    }

    HandlePool(const HandlePool&) = default;
    HandlePool& operator=(const HandlePool&) = default;
    HandlePool(HandlePool&&) noexcept = default;
    HandlePool& operator=(HandlePool&&) noexcept = default;
    ~HandlePool() = default;

    /// Preallocates slot storage; handles remain valid across Reserve calls.
    void Reserve(std::size_t count) {
        slots_.reserve(count);
    }

    /// Returns a valid handle, reusing a free slot if available, or an invalid handle
    /// if the 32-bit index space is exhausted.
    [[nodiscard]] HandleType Acquire() {
        if (freeHead_ != HandleType::kInvalidIndex) {
            const Index index = freeHead_;
            Slot& slot = slots_[index];
            freeHead_ = slot.nextFree;
            slot.nextFree = HandleType::kInvalidIndex;
            slot.alive = true;
            return HandleType::FromParts(index, slot.generation);
        }

        if (slots_.size() >= static_cast<std::size_t>(HandleType::kInvalidIndex)) {
            return HandleType::Invalid();
        }

        const Index index = static_cast<Index>(slots_.size());
        slots_.push_back(Slot{});
        Slot& slot = slots_.back();
        slot.alive = true;
        return HandleType::FromParts(index, slot.generation);
    }

    /// Releases a live handle. Returns false without changing state for an invalid,
    /// unknown, or stale handle.
    [[nodiscard]] bool Release(HandleType handle) noexcept {
        if (!IsAlive(handle)) {
            return false;
        }

        Slot& slot = slots_[handle.Index()];
        slot.alive = false;
        slot.nextFree = freeHead_;
        freeHead_ = handle.Index();
        ++slot.generation;
        if (slot.generation == 0U) {
            slot.generation = 1U;
        }
        return true;
    }

    /// Returns true only when the handle matches a currently live slot and generation.
    [[nodiscard]] bool IsAlive(HandleType handle) const noexcept {
        if (!handle.IsValid() || handle.Index() >= slots_.size()) {
            return false;
        }
        const Slot& slot = slots_[handle.Index()];
        return slot.alive && slot.generation == handle.Generation();
    }

    [[nodiscard]] std::size_t SlotCount() const noexcept {
        return slots_.size();
    }

private:
    friend class World;

    struct Slot {
        Generation generation = 1U;
        Index nextFree = HandleType::kInvalidIndex;
        bool alive = false;
    };

    std::vector<Slot> slots_;
    Index freeHead_ = HandleType::kInvalidIndex;
};

} // namespace vectors
