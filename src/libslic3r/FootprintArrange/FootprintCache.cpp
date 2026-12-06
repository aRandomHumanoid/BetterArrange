#include "FootprintCache.hpp"

namespace Slic3r::footprint {

std::shared_ptr<const FootprintProfile> FootprintCache::find(uint64_t key)
{
    std::scoped_lock lock(m_mutex);
    const auto       it = m_index.find(key);
    if (it == m_index.end())
        return nullptr;
    m_entries.splice(m_entries.begin(), m_entries, it->second);
    return it->second->second;
}

void FootprintCache::insert(uint64_t key, std::shared_ptr<const FootprintProfile> profile)
{
    std::scoped_lock lock(m_mutex);
    if (const auto it = m_index.find(key); it != m_index.end()) {
        it->second->second = std::move(profile);
        m_entries.splice(m_entries.begin(), m_entries, it->second);
        return;
    }
    m_entries.emplace_front(key, std::move(profile));
    m_index.emplace(key, m_entries.begin());
    while (m_entries.size() > m_capacity) {
        m_index.erase(m_entries.back().first);
        m_entries.pop_back();
    }
}

void FootprintCache::clear()
{
    std::scoped_lock lock(m_mutex);
    m_entries.clear();
    m_index.clear();
}

size_t FootprintCache::size() const
{
    std::scoped_lock lock(m_mutex);
    return m_entries.size();
}

} // namespace Slic3r::footprint
