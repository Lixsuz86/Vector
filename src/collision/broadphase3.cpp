#include "vectors/collision/broadphase3.hpp"

#include <algorithm>
#include <cmath>

namespace vectors {

namespace {

[[nodiscard]] bool IsFiniteAabb3(const AABB3& aabb) noexcept {
    return std::isfinite(aabb.min.x) && std::isfinite(aabb.min.y) && std::isfinite(aabb.min.z) &&
           std::isfinite(aabb.max.x) && std::isfinite(aabb.max.y) && std::isfinite(aabb.max.z) &&
           aabb.min.x <= aabb.max.x && aabb.min.y <= aabb.max.y && aabb.min.z <= aabb.max.z;
}

} // namespace

void Broadphase3::Reserve(std::size_t proxyCount) {
    proxies_.reserve(proxyCount);
    sortedIds_.reserve(proxyCount);
    order_.reserve(proxyCount);
}

void Broadphase3::Clear() noexcept {
    proxies_.clear();
    sortedIds_.clear();
    order_.clear();
}

bool Broadphase3::AddProxy(std::uint32_t id, const AABB3& aabb) {
    if (!IsFiniteAabb3(aabb)) {
        return false;
    }
    const auto position = std::lower_bound(sortedIds_.begin(), sortedIds_.end(), id);
    if (position != sortedIds_.end() && *position == id) {
        return false;
    }
    sortedIds_.insert(position, id);
    proxies_.push_back(Proxy{id, aabb});
    return true;
}

bool Broadphase3::UpdateProxy(std::uint32_t id, const AABB3& aabb) {
    if (!IsFiniteAabb3(aabb)) {
        return false;
    }
    for (Proxy& proxy : proxies_) {
        if (proxy.id == id) {
            proxy.aabb = aabb;
            return true;
        }
    }
    return false;
}

bool Broadphase3::RemoveProxy(std::uint32_t id) {
    for (std::size_t i = 0U; i < proxies_.size(); ++i) {
        if (proxies_[i].id == id) {
            proxies_.erase(proxies_.begin() + static_cast<std::ptrdiff_t>(i));
            const auto position = std::lower_bound(sortedIds_.begin(), sortedIds_.end(), id);
            if (position != sortedIds_.end() && *position == id) {
                sortedIds_.erase(position);
            }
            order_.clear();
            return true;
        }
    }
    return false;
}

bool Broadphase3::ContainsProxy(std::uint32_t id) const noexcept {
    return std::binary_search(sortedIds_.begin(), sortedIds_.end(), id);
}

std::size_t Broadphase3::ProxyCount() const noexcept {
    return proxies_.size();
}

void Broadphase3::ComputePairs(std::vector<PairKey>& outPairs) const {
    outPairs.clear();
    const std::size_t count = proxies_.size();
    if (count < 2U) {
        return;
    }

    order_.resize(count);
    for (std::size_t i = 0U; i < count; ++i) {
        order_[i] = i;
    }

    const auto sweepLess = [this](std::size_t lhs, std::size_t rhs) noexcept {
        const Proxy& a = proxies_[lhs];
        const Proxy& b = proxies_[rhs];
        if (a.aabb.min.x < b.aabb.min.x) {
            return true;
        }
        if (b.aabb.min.x < a.aabb.min.x) {
            return false;
        }
        return a.id < b.id;
    };
    std::sort(order_.begin(), order_.end(), sweepLess);

    for (std::size_t i = 0U; i < count; ++i) {
        const Proxy& a = proxies_[order_[i]];
        for (std::size_t j = i + 1U; j < count; ++j) {
            const Proxy& b = proxies_[order_[j]];
            if (b.aabb.min.x > a.aabb.max.x) {
                break;
            }
            if (a.aabb.min.y <= b.aabb.max.y && a.aabb.max.y >= b.aabb.min.y &&
                a.aabb.min.z <= b.aabb.max.z && a.aabb.max.z >= b.aabb.min.z) {
                const std::uint32_t first = a.id < b.id ? a.id : b.id;
                const std::uint32_t second = a.id < b.id ? b.id : a.id;
                outPairs.push_back(PairKey{first, second});
            }
        }
    }

    std::sort(outPairs.begin(), outPairs.end());
    outPairs.erase(std::unique(outPairs.begin(), outPairs.end()), outPairs.end());
}

} // namespace vectors
