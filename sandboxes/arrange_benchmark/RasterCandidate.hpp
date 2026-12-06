// Benchmark candidate C: the raster nester from Bambu Studio pull request #13037 by Gordonynh
// (https://github.com/bambulab/BambuStudio/pull/13037), copied for the M3 engine benchmark only
// (docs/fork/footprint-arrange-design.md, section 6.4). Changes from the pull request: its own
// namespace, and the item fields and parameter it adds to ArrangePolygon / ArrangeParams declared
// in RasterCandidate.hpp. Not built into OrcaSlicer.
#pragma once

#include "libslic3r/Arrange.hpp"

#include <map>
#include <string>
#include <vector>

namespace Slic3r { namespace raster_candidate {

// The fields the pull request adds to arrangement::ArrangePolygon.
struct RasterItem : arrangement::ArrangePolygon
{
    ExPolygons                 footprint;    // the real outline, with holes; empty: use poly
    ExPolygons                 support_area; // room kept for supports
    std::map<int, std::string> extrude_id_filament_types;
};
using RasterItems = std::vector<RasterItem>;

// The parameter the pull request adds to arrangement::ArrangeParams.
struct RasterParams : arrangement::ArrangeParams
{
    bool allow_nesting_in_holes = true;
};

// Places `items` like arrangement::arrange(): fills in translation, rotation and bed_idx. The
// excludes are fixed obstacles on their bed_idx.
void raster_arrange(RasterItems &items, const RasterItems &excludes, const Polygon &bed, const RasterParams &params);

}} // namespace Slic3r::raster_candidate
