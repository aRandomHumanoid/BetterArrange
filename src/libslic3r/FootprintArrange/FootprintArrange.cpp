#include "FootprintArrange.hpp"

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>

namespace Slic3r::footprint {

namespace {

using arrangement::ArrangePolygon;
using arrangement::ArrangePolygons;

// Touching outlines are fine; only an overlap with real area counts.
bool overlap_with_area(const ExPolygons &a, const ExPolygons &b)
{
    const double tolerance = scaled<double>(0.01) * scaled<double>(0.01);
    for (const ExPolygon &e : intersection_ex(a, b))
        if (e.area() > tolerance)
            return true;
    return false;
}

Polygon hull_of(const Polygon &a, const Polygon &b)
{
    Points points = a.points;
    append(points, b.points);
    return points.size() < 3 ? Polygon() : Geometry::convex_hull(std::move(points));
}

// Part of an item as placed and grown by its inflation, over a height range. When parts of it may
// overlap like parts of other items, also those: soft outlines with support merging, the brim with
// brim merging, and the hard rest.
struct PlacedBand
{
    coord_t     z_lo = std::numeric_limits<coord_t>::lowest();
    coord_t     z_hi = std::numeric_limits<coord_t>::max();
    ExPolygons  outline;
    BoundingBox box;
    ExPolygons  hard;
    ExPolygons  soft;
    ExPolygons  brim;
};

// An item as placed: one band at every height, or a footprint's bands.
struct Placed
{
    std::vector<PlacedBand> bands;
    BoundingBox             box;
    bool                    banded    = false;
    const FootprintProfile *profile   = nullptr;
    uint64_t                signature = 0; // merge_signature(), when it may merge supports
    uint64_t                brims     = 0; // the brim_signature, when its brim may merge
};

// A footprint outline moved to where the item stands. `rotation` is relative to the profile's own.
ExPolygons moved_to(ExPolygons outline, const ArrangePolygon &item, double rotation)
{
    for (ExPolygon &e : outline) {
        e.rotate(rotation);
        e.translate(item.translation);
    }
    return outline;
}

ExPolygons grown(ExPolygons placed, const ArrangePolygon &item)
{
    return item.inflation > 0 ? offset_ex(placed, float(item.inflation), jtRound) : placed;
}

PlacedBand placed_band(ExPolygons placed, const ArrangePolygon &item, coord_t z_lo = std::numeric_limits<coord_t>::lowest(),
                       coord_t z_hi = std::numeric_limits<coord_t>::max())
{
    PlacedBand band{ z_lo, z_hi, grown(std::move(placed), item) };
    band.box = get_extents(band.outline);
    return band;
}

Placed place(const ArrangePolygon &item, const FootprintOf &footprint_of, const LayerAware *layer_aware)
{
    Placed                placed;
    const FootprintLookup footprint = item.has_footprint ? footprint_of(item.footprint_id) : FootprintLookup{};
    const double          rotation  = item.rotation - footprint.rotation;
    if (footprint.profile == nullptr)
        placed.bands.push_back(placed_band({ item.transformed_poly() }, item));
    else if (item.bands.empty())
        placed.bands.push_back(placed_band(moved_to(footprint.profile->shadow, item, rotation), item));
    else {
        placed.banded    = true;
        placed.profile   = footprint.profile;
        placed.signature = layer_aware != nullptr ? merge_signature(*footprint.profile, *layer_aware) : 0;
        placed.brims     = layer_aware != nullptr ? footprint.profile->brim_signature : 0;
        for (const FootprintBand &band : footprint.profile->bands) {
            ExPolygons outline = band.hard;
            append(outline, band.brim);
            append(outline, band.soft);
            PlacedBand placed_part = placed_band(moved_to(union_ex(outline), item, rotation), item, band.z_lo, band.z_hi);
            const bool soft_apart = placed.signature != 0, brim_apart = placed.brims != 0 && !band.brim.empty();
            if (soft_apart || brim_apart) {
                ExPolygons hard = band.hard;
                if (!soft_apart)
                    append(hard, band.soft);
                if (!brim_apart)
                    append(hard, band.brim);
                placed_part.hard = grown(moved_to(union_ex(hard), item, rotation), item);
                if (soft_apart)
                    placed_part.soft = grown(moved_to(band.soft, item, rotation), item);
                if (brim_apart)
                    placed_part.brim = grown(moved_to(band.brim, item, rotation), item);
            } else
                placed_part.hard = placed_part.outline;
            placed.bands.push_back(std::move(placed_part));
        }
    }
    for (const PlacedBand &band : placed.bands)
        placed.box.merge(band.box);
    return placed;
}

// Whether the soft parts of two placed bands may overlap: the merge pass prints them once.
bool may_merge(const Placed &pa, const PlacedBand &ba, const Placed &pb, const PlacedBand &bb)
{
    return pa.signature != 0 && pa.signature == pb.signature && ba.z_lo >= pa.profile->merge_floor && bb.z_lo >= pb.profile->merge_floor &&
           arrangement::support_layers_match(pa.profile->support_layers, ba.z_lo, ba.z_hi, pb.profile->support_layers, bb.z_lo, bb.z_hi);
}

// Whether the brims of two placed items may overlap: Orca prints every place of overlapping brims
// once (Brim.cpp, make_brim()).
bool brims_merge(const Placed &pa, const Placed &pb) { return pa.brims != 0 && pa.brims == pb.brims; }

// Two placed bands collide where a part of one overlaps a part of the other unless both are soft and
// may merge, or both are brims of the same kind.
bool bands_collide(const PlacedBand &ba, const PlacedBand &bb, bool soft_merge, bool brim_merge)
{
    if (!soft_merge && !brim_merge)
        return overlap_with_area(ba.outline, bb.outline);
    if (overlap_with_area(ba.hard, bb.outline) || overlap_with_area(ba.outline, bb.hard))
        return true;
    // Soft and brim never overlap each other, and each only its own kind where it merges.
    return overlap_with_area(ba.soft, bb.brim) || overlap_with_area(ba.brim, bb.soft) ||
           (!soft_merge && overlap_with_area(ba.soft, bb.soft)) || (!brim_merge && overlap_with_area(ba.brim, bb.brim));
}

bool collide(const ArrangePolygon &a, const Placed &pa, const ArrangePolygon &b, const Placed &pb)
{
    if (a.bed_idx != b.bed_idx || !arrangement::items_may_collide(a, b) || !pa.box.overlap(pb.box))
        return false;
    const bool    by_height  = pa.banded && pb.banded;
    const coord_t gap        = std::max(a.z_clearance, b.z_clearance);
    const bool    brim_merge = by_height && brims_merge(pa, pb);
    for (const PlacedBand &ba : pa.bands)
        for (const PlacedBand &bb : pb.bands) {
            if ((by_height && (ba.z_hi + gap <= bb.z_lo || bb.z_hi + gap <= ba.z_lo)) || !ba.box.overlap(bb.box))
                continue;
            if (bands_collide(ba, bb, by_height && may_merge(pa, ba, pb, bb), brim_merge && !ba.brim.empty() && !bb.brim.empty()))
                return true;
        }
    return false;
}

} // namespace

Polygon convex_hull_2d_below(const indexed_triangle_set &its, const Transform3d &trafo, double z)
{
    std::vector<Vec3d> vertices;
    vertices.reserve(its.vertices.size());
    for (const stl_vertex &v : its.vertices)
        vertices.push_back(trafo * v.cast<double>());

    Points points;
    auto   add = [&points](const Vec3d &p) { points.emplace_back(scaled<coord_t>(p.x()), scaled<coord_t>(p.y())); };
    for (const stl_triangle_vertex_indices &face : its.indices)
        for (int i = 0; i < 3; ++i) {
            const Vec3d &a = vertices[face[i]];
            const Vec3d &b = vertices[face[(i + 1) % 3]];
            if (a.z() <= z)
                add(a);
            // Where the edge crosses the height.
            if ((a.z() < z) != (b.z() < z) && a.z() != b.z())
                add(a + (b - a) * ((z - a.z()) / (b.z() - a.z())));
        }
    return points.size() < 3 ? Polygon() : Geometry::convex_hull(std::move(points));
}

uint64_t merge_signature(const FootprintProfile &profile, const LayerAware &layer_aware)
{
    return layer_aware.merge_supports && !(layer_aware.several_filaments && profile.flush_into_support) ? profile.merge_signature : 0;
}

std::vector<ArrangePolygon::Band> nesting_bands(const FootprintProfile &profile, size_t max_bands, bool split)
{
    std::vector<ArrangePolygon::Band> bands;
    for (const FootprintBand &band : profile.bands) {
        ExPolygons outline = band.hard;
        append(outline, band.soft);
        append(outline, band.brim);
        Polygon hull = Geometry::convex_hull(outline);
        if (hull.size() >= 3)
            bands.push_back({ std::move(hull), band.z_lo, band.z_hi, split ? band.hard_hull : Polygon(), split ? band.soft_hull : Polygon() });
    }
    auto merged = [](const ArrangePolygon::Band &a, const ArrangePolygon::Band &b) {
        return ArrangePolygon::Band{ hull_of(a.hull, b.hull), std::min(a.z_lo, b.z_lo), std::max(a.z_hi, b.z_hi),
                                     hull_of(a.hard_hull, b.hard_hull), hull_of(a.soft_hull, b.soft_hull) };
    };
    while (bands.size() > std::max<size_t>(max_bands, 1)) {
        size_t best = 0;
        double least_growth = std::numeric_limits<double>::max();
        for (size_t i = 0; i + 1 < bands.size(); ++i) {
            const double growth = merged(bands[i], bands[i + 1]).hull.area() - std::max(bands[i].hull.area(), bands[i + 1].hull.area());
            if (growth < least_growth) {
                least_growth = growth;
                best         = i;
            }
        }
        bands[best] = merged(bands[best], bands[best + 1]);
        bands.erase(bands.begin() + best + 1);
    }
    return bands;
}

coord_t z_clearance(const FootprintProfile &profile, coord_t setting) { return std::max(setting, 2 * profile.max_layer_height); }

void apply_footprint(ArrangePolygon &item, const FootprintProfile &profile, const LayerAware *layer_aware)
{
    Polygon hull = Geometry::convex_hull(profile.shadow);
    hull.rotate(-item.rotation);
    item.poly             = ExPolygon(std::move(hull));
    item.has_footprint    = true;
    item.has_tree_support = false;
    item.brim_width       = 0.;
    item.bands.clear();
    item.z_clearance     = 0;
    item.merge_signature = 0;
    item.merge_floor     = 0;
    item.support_layers.reset();
    item.brim_signature  = 0;
    if (layer_aware != nullptr) {
        item.brim_signature = profile.brim_signature;
        const uint64_t signature = merge_signature(profile, *layer_aware);
        item.bands               = nesting_bands(profile, layer_aware->max_bands, signature != 0);
        for (ArrangePolygon::Band &band : item.bands) {
            band.hull.rotate(-item.rotation);
            band.hard_hull.rotate(-item.rotation);
            band.soft_hull.rotate(-item.rotation);
        }
        item.z_clearance = z_clearance(profile, layer_aware->z_clearance);
        if (signature != 0) {
            item.merge_signature = signature;
            item.merge_floor     = profile.merge_floor;
            item.support_layers  = std::make_shared<const std::vector<std::pair<coord_t, coord_t>>>(profile.support_layers);
        }
    }
}

coord_t footprint_inflation(coord_t min_obj_distance) { return min_obj_distance != 0 ? min_obj_distance / 2 : scaled<coord_t>(1.); }

std::vector<size_t> layout_collisions(const ArrangePolygons &moved, const ArrangePolygons &fixed, const FootprintOf &footprint_of,
                                      const LayerAware *layer_aware)
{
    std::vector<Placed> placed_moved, placed_fixed;
    for (const ArrangePolygon &item : moved)
        placed_moved.push_back(item.is_arranged() ? place(item, footprint_of, layer_aware) : Placed{});
    for (const ArrangePolygon &item : fixed)
        placed_fixed.push_back(item.is_arranged() ? place(item, footprint_of, layer_aware) : Placed{});

    std::vector<char> colliding(moved.size(), 0);
    for (size_t i = 0; i < moved.size(); ++i) {
        if (!moved[i].is_arranged())
            continue;
        for (size_t j = i + 1; j < moved.size(); ++j)
            if (moved[j].is_arranged() && collide(moved[i], placed_moved[i], moved[j], placed_moved[j]))
                colliding[i] = colliding[j] = 1;
        for (size_t j = 0; j < fixed.size() && !colliding[i]; ++j)
            if (fixed[j].is_arranged() && collide(moved[i], placed_moved[i], fixed[j], placed_fixed[j]))
                colliding[i] = 1;
    }

    std::vector<size_t> result;
    for (size_t i = 0; i < moved.size(); ++i)
        if (colliding[i])
            result.push_back(i);
    return result;
}

} // namespace Slic3r::footprint
