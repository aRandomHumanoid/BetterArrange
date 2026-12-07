#pragma once

// Glue between footprint profiles and Orca's arrange (Arrange.hpp).

#include "Footprint.hpp"

#include "libslic3r/Arrange.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <cstddef>
#include <functional>
#include <vector>

namespace Slic3r::footprint {

// The 2D convex hull of the part of a mesh, placed by `trafo`, at or below height `z`, scaled.
// Empty when nothing of the mesh is that low.
Polygon convex_hull_2d_below(const indexed_triangle_set &its, const Transform3d &trafo, double z);

// How arrange may stack items with footprints in height (design doc section 6.3).
struct LayerAware
{
    size_t  max_bands   = 6;                                // hulls per item for the nester
    coord_t z_clearance = coord_t(1. / SCALING_FACTOR);     // least vertical gap between parts
    // Support merging (section 6.7): whether support_merge_across_objects is on, and whether several
    // filaments print, which keeps parts that flush into support from merging.
    bool merge_supports    = false;
    bool several_filaments = true;
};

// The signature under which a part's support base may overlap another part's, 0 when it may not.
uint64_t merge_signature(const FootprintProfile &profile, const LayerAware &layer_aware);

// Groups a profile's bands into at most `max_bands` convex hulls, merging the neighbors whose
// merged hull grows least. Each hull covers everything its bands print. With `split`, each band also
// gets the hulls of its hard outline and brim, and of its soft outline.
std::vector<arrangement::ArrangePolygon::Band> nesting_bands(const FootprintProfile &profile, size_t max_bands, bool split = false);

// The vertical gap two parts keep: the setting, but never less than twice the larger layer height.
coord_t z_clearance(const FootprintProfile &profile, coord_t setting);

// Replaces an arrange item's outline with the convex hull of everything its part prints, in the
// item's frame (Z rotation removed, relative to the instance offset). With `layer_aware`, also gives
// it height bands, so a short part may stand under another part's overhang, and what support merging
// needs. The profile must have been built at the item's current rotation.
void apply_footprint(arrangement::ArrangePolygon &item, const FootprintProfile &profile, const LayerAware *layer_aware = nullptr);

// How much arrange grows an item that has a footprint: half the spacing, or with automatic spacing
// the 1 mm Orca keeps around parts without support. The footprint already holds support and brim.
coord_t footprint_inflation(coord_t min_obj_distance);

// The profile behind an item's footprint_id, and the Z rotation it was built at.
struct FootprintLookup
{
    const FootprintProfile *profile  = nullptr;
    double                  rotation = 0.;
};
using FootprintOf = std::function<FootprintLookup(int footprint_id)>;

// Checks an arranged layout independently of the nester, with plain polygon intersection. Items are
// grown by their inflation with round joins, which stays inside the square-joined growth the nester
// uses, so a correct layout never fails. Returns the indices into `moved` of placed items that
// overlap another moved item, or a fixed item they may collide with, on the same bed. Items with a
// footprint are checked with their footprint's outline rather than its hull; two items with bands
// collide only where the profile's bands within their z_clearance of each other overlap. With
// `layer_aware` allowing support merging, two bands' soft outlines may overlap by the rule the nester
// applies to nesting bands (arrangement::support_layers_match()), which holds for the profile bands
// inside them whenever it holds for the nesting bands. With `layer_aware` given, brims of the same
// brim_signature, which Orca prints as one, may overlap each other but nothing else.
std::vector<size_t> layout_collisions(const arrangement::ArrangePolygons &moved, const arrangement::ArrangePolygons &fixed,
                                      const FootprintOf &footprint_of, const LayerAware *layer_aware = nullptr);

} // namespace Slic3r::footprint
