#pragma once

// FORK: printing the overlapping support bases of different instances once
// (docs/fork/footprint-arrange-design.md, section 6.7).

#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"

#include <algorithm>
#include <cstdint>
#include <functional>
#include <vector>

namespace Slic3r {

class Print;
class PrintObject;
struct PrintInstance;

// Extrusions of a support layer, sorted for is_suppressed().
using ExtrusionSet = std::vector<const ExtrusionEntity *>;

inline bool is_suppressed(const ExtrusionSet *suppressed, const ExtrusionEntity &extrusion)
{
    return suppressed != nullptr && std::binary_search(suppressed->begin(), suppressed->end(), &extrusion, std::less<>());
}

// The base extrusions of one instance that a shared region prints instead.
struct ReplacedSupport
{
    const PrintInstance *instance = nullptr;
    ExtrusionSet         extrusions; // extrusions of its object's support layer, never collections
};

// Support base printed once where the bases of several instances overlap. Every extrusion it
// replaces lies inside its area.
struct SharedSupportRegion
{
    const PrintObject           *object   = nullptr; // whose support settings and layer print it
    const PrintInstance         *instance = nullptr; // whose origin it prints at
    ExPolygons                   area;               // in `object`'s coordinates
    ExtrusionEntityCollection    fills;              // in `object`'s coordinates, lined up with its own support
    std::vector<ReplacedSupport> replaced;
};

struct SharedSupportLayer
{
    double                           print_z = 0.;
    std::vector<SharedSupportRegion> regions;
};

class SharedSupports
{
public:
    bool empty() const { return m_layers.empty(); }
    void clear() { m_layers.clear(); }

    // The shared support of the layer at `print_z`, or nullptr.
    const SharedSupportLayer *at(double print_z) const;

    const std::vector<SharedSupportLayer> &layers() const { return m_layers; }

private:
    friend SharedSupports merge_supports(const Print &print);
    std::vector<SharedSupportLayer> m_layers; // by print_z
};

// The base extrusions `instance` leaves to the regions of `layer`: to all of them, or to those
// `printed` marks.
ExtrusionSet suppressed_support(const SharedSupportLayer &layer, const PrintInstance &instance,
                                const std::vector<bool> *printed = nullptr);

// Whether two objects' support bases may print as one: the same filaments, generator, pattern,
// spacing and line width. 0 when an object's base cannot be shared: no support, a belt printer, a
// base interface under a soluble interface, or a support generator whose fills are not redone here.
// merge_supports() also leaves out objects that flush into support when several filaments print,
// as that plans purge volume per object.
uint64_t support_merge_signature(const PrintObject &object);

// Finds where the support bases of different instances overlap on a layer they share exactly, and
// gives each overlapping cluster one fill. Raft layers are left alone. Empty unless
// support_merge_across_objects is on and objects print by layer.
SharedSupports merge_supports(const Print &print);

} // namespace Slic3r
