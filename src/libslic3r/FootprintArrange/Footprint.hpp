#pragma once

// Printed footprints of parts for arranging: what a part puts on each height of the bed
// (body, support, raft, brim), grouped into height bands. See docs/fork/footprint-arrange-design.md.

#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Polygon.hpp"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace Slic3r {

class ExtrusionEntity;
class PrintObject;

namespace footprint {

// Heights are kept scaled, so layers of different objects compare exactly.
coord_t scaled_z(double z);

// Support toolpaths are lines with gaps between them. Closing their coverage by this much, half the
// widest gap, gives the area the support occupies without growing its outer boundary.
float support_gap_closing(const PrintObject &object);

// Adds the area `extrusion` covers to `out`. The coverage of a closed path may come out wound either
// way, which would cancel other coverage in a union, so it is unioned on its own first.
void append_coverage(const ExtrusionEntity &extrusion, Polygons &out);

// Support base printed at its layer's own height, which the support merge pass may print once for
// several parts (Support/SupportMerge.hpp). A part's soft outline holds exactly this; the generator
// lowers base under contact layers out of step with it, and that base, like interfaces, is hard.
bool is_plain_support_base(const ExtrusionEntity &extrusion, double layer_height);

// The printed outline of one layer. XY is in the instance frame: world orientation, relative to
// the instance offset.
struct LayerOutline
{
    coord_t    z_lo = 0;      // bottom of the layer
    coord_t    z_hi = 0;      // top of the layer (print_z)
    ExPolygons hard;          // part body and support other than plain base: interfaces, transitions
    ExPolygons soft;          // plain support base, including raft base and support brims
    bool       support = false; // a support or raft layer rather than a layer of the part
};

// A height range whose outlines are the union of every layer it covers.
struct FootprintBand
{
    coord_t    z_lo = 0;
    coord_t    z_hi = 0;
    ExPolygons hard;
    ExPolygons soft;
    ExPolygons brim;      // body brim, first band only
    Polygon    hard_hull; // convex hull of hard and brim
    Polygon    soft_hull; // convex hull of soft
};

struct BandParams
{
    double  tolerance  = 0.10;            // allowed overestimate of a band, as a share of its area
    coord_t max_height = coord_t(20. / SCALING_FACTOR);
    size_t  max_bands  = 32;
};

struct FootprintProfile
{
    std::vector<FootprintBand>               bands;          // bottom up; bands[0] holds the first layer
    ExPolygons                               shadow;         // union of every outline at every height
    BoundingBox                              bbox;           // of the shadow
    std::vector<std::pair<coord_t, coord_t>> support_layers; // [z_lo, z_hi] of every support and raft layer
    coord_t                                  max_layer_height = 0; // of the part's own layers
    // Support merging (design doc section 6.7): the part's support_merge_signature(), 0 when its base
    // never merges; whether it flushes into support, which stops merging when several filaments
    // print; and the top of its raft, below which nothing merges.
    uint64_t                                 merge_signature    = 0;
    bool                                     flush_into_support = false;
    coord_t                                  merge_floor        = 0;
    // Brims with the same signature, not 0, may overlap: Orca prints every place of overlapping
    // brims once (Brim.cpp, make_brim()). Hashes the brim's filament and line width; 0 without a brim.
    uint64_t                                 brim_signature     = 0;

    bool empty() const { return bands.empty(); }
};

// Groups layers into bands, bottom up. The layers starting at the lowest height form the first band
// on their own; above it a layer joins the band below while the band's union overestimates its
// smallest layer by at most `tolerance` and stays within `max_height`. The tolerance and height
// limit grow until there are at most `max_bands` bands. Every layer lies inside its band, both in
// outline and in height.
std::vector<FootprintBand> compress_bands(std::vector<LayerOutline> layers, const ExPolygons &first_layer_brim,
                                          const BandParams &params);

FootprintProfile make_profile(std::vector<LayerOutline> layers, const ExPolygons &first_layer_brim, const BandParams &params);

// Reads the printed outlines of a sliced object, in the frame of its first instance: the object's
// layer slices, and the area its support toolpaths cover. Needs posSupportMaterial done.
std::vector<LayerOutline> extract_layers(const PrintObject &object);

// Reads the area covered by the brim of the object's first instance, in the same frame.
// Needs psSkirtBrim done.
ExPolygons extract_brim(const PrintObject &object);

} // namespace footprint
} // namespace Slic3r
