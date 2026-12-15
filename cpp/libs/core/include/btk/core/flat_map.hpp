#pragma once

#include <bit>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <utility>
#include <vector>

namespace btk::core {

/// High-performance open-addressed hash table mapping `uint64_t` keys to compact values `V`.
/// Uses `kEmptyKey = UINT64_MAX` as the empty sentinel (safe for packed `(int32_t, int32_t)`
/// cell keys because `(-1, -1)` is remapped via `encode_key` or avoided via an occupied bit).
/// To support ALL 64-bit keys including `UINT64_MAX`, each slot stores a 1-byte occupancy tag.
template <typename V>
class FlatU64Map {
public:
    struct Slot {
        uint64_t key = 0;
        V value{};
        uint8_t occupied = 0;
    };

    FlatU64Map() = default;

    explicit FlatU64Map(std::size_t expected_size) {
        reserve(expected_size);
    }

    void clear() noexcept {
        for (auto& s : slots_) {
            if (s.occupied) {
                s.occupied = 0;
                if constexpr (!std::is_trivially_destructible_v<V>) {
                    s.value = V{};
                }
            }
        }
        size_ = 0;
    }

    void reserve(std::size_t count) {
        if (count == 0) return;
        std::size_t need = static_cast<std::size_t>(static_cast<double>(count) / 0.60) + 1;
        std::size_t cap = std::bit_ceil(std::max<std::size_t>(need, 16));
        if (cap > slots_.size()) {
            rehash(cap);
        }
    }

    std::size_t size() const noexcept { return size_; }
    bool empty() const noexcept { return size_ == 0; }
    std::size_t capacity() const noexcept { return slots_.size(); }

    V* find(uint64_t key) noexcept {
        if (slots_.empty()) return nullptr;
        const std::size_t mask = slots_.size() - 1;
        std::size_t idx = hash_key(key) & mask;
        while (true) {
            Slot& s = slots_[idx];
            if (!s.occupied) return nullptr;
            if (s.key == key) return &s.value;
            idx = (idx + 1) & mask;
        }
    }

    const V* find(uint64_t key) const noexcept {
        if (slots_.empty()) return nullptr;
        const std::size_t mask = slots_.size() - 1;
        std::size_t idx = hash_key(key) & mask;
        while (true) {
            const Slot& s = slots_[idx];
            if (!s.occupied) return nullptr;
            if (s.key == key) return &s.value;
            idx = (idx + 1) & mask;
        }
    }

    bool contains(uint64_t key) const noexcept {
        return find(key) != nullptr;
    }

    /// Inserts or overwrites `key -> value`. Returns true if inserted (new key).
    bool insert_or_assign(uint64_t key, V value) {
        maybe_grow();
        const std::size_t mask = slots_.size() - 1;
        std::size_t idx = hash_key(key) & mask;
        while (true) {
            Slot& s = slots_[idx];
            if (!s.occupied) {
                s.key = key;
                s.value = std::move(value);
                s.occupied = 1;
                ++size_;
                return true;
            }
            if (s.key == key) {
                s.value = std::move(value);
                return false;
            }
            idx = (idx + 1) & mask;
        }
    }

    /// Inserts `key -> value` if absent. Returns `{ptr, inserted}`.
    std::pair<V*, bool> try_emplace(uint64_t key, V value) {
        maybe_grow();
        const std::size_t mask = slots_.size() - 1;
        std::size_t idx = hash_key(key) & mask;
        while (true) {
            Slot& s = slots_[idx];
            if (!s.occupied) {
                s.key = key;
                s.value = std::move(value);
                s.occupied = 1;
                ++size_;
                return {&s.value, true};
            }
            if (s.key == key) {
                return {&s.value, false};
            }
            idx = (idx + 1) & mask;
        }
    }

    template <typename Fn>
    void for_each(Fn&& fn) const {
        for (const auto& s : slots_) {
            if (s.occupied) {
                fn(s.key, s.value);
            }
        }
    }

private:
    static constexpr std::size_t hash_key(uint64_t x) noexcept {
        x ^= x >> 33;
        x *= 0xff51afd7ed558ccdULL;
        x ^= x >> 33;
        x *= 0xc4ceb9fe1a85ec53ULL;
        x ^= x >> 33;
        return static_cast<std::size_t>(x);
    }

    void maybe_grow() {
        if (slots_.empty()) {
            rehash(16);
        } else if ((size_ + 1) * 10 >= slots_.size() * 6) {
            rehash(slots_.size() * 2);
        }
    }

    void rehash(std::size_t new_cap) {
        std::vector<Slot> next(new_cap);
        const std::size_t mask = new_cap - 1;
        for (auto& old : slots_) {
            if (!old.occupied) continue;
            std::size_t idx = hash_key(old.key) & mask;
            while (next[idx].occupied) {
                idx = (idx + 1) & mask;
            }
            next[idx].key = old.key;
            next[idx].value = std::move(old.value);
            next[idx].occupied = 1;
        }
        slots_ = std::move(next);
    }

    std::vector<Slot> slots_;
    std::size_t size_ = 0;
};

} // namespace btk::core
