#pragma once

#include "Footprint.hpp"

#include <cstddef>
#include <cstdint>
#include <list>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <utility>

namespace Slic3r::footprint {

// Profiles by FootprintSource::key(). When full, the least recently used profile goes first.
// Safe to use from several threads.
class FootprintCache
{
public:
    explicit FootprintCache(size_t capacity = 512) : m_capacity(capacity) {}

    std::shared_ptr<const FootprintProfile> find(uint64_t key);
    void                                    insert(uint64_t key, std::shared_ptr<const FootprintProfile> profile);
    void                                    clear();
    size_t                                  size() const;

private:
    using Entry = std::pair<uint64_t, std::shared_ptr<const FootprintProfile>>;

    mutable std::mutex                                       m_mutex;
    std::list<Entry>                                         m_entries; // most recently used first
    std::unordered_map<uint64_t, std::list<Entry>::iterator> m_index;
    size_t                                                   m_capacity;
};

} // namespace Slic3r::footprint
