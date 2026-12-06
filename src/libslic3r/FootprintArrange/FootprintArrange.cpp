#include "FootprintArrange.hpp"

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"

#include <algorithm>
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

// Part of an item as placed and grown by its inflation, over a height range.
struct PlacedBand
{
    coord_t     z_lo = std::numeric_limits<coord_t>::lowest();
    coord_t     z_hi = std::numeric_limits<coord_t>::max();
    ExPolygons  outline;
    BoundingBox box;
};

// An item as placed: one band at every height, or a footprint's bands.
struct Placed
{
    std::vector<PlacedBand> bands;
    BoundingBox             box;
    bool                    banded = false;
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

PlacedBand grown(ExPolygons placed, const ArrangePolygon &item, coord_t z_lo = std::numeric_limits<coord_t>::lowest(),
                 coord_t z_hi = std::numeric_limits<coord_t>::max())
{
    PlacedBand band{ z_lo, z_hi, item.inflation > 0 ? offset_ex(placed, float(item.inflation), jtRound) : std::move(placed), {} };
    band.box = get_extents(band.outline);
    return band;
}

Placed place(const ArrangePolygon &item, const FootprintOf &footprint_of)
{
    Placed                placed;
    const FootprintLookup footprint = item.has_footprint ? footprint_of(item.footprint_id) : FootprintLookup{};
    const double          rotation  = item.rotation - footprint.rotation;
    if (footprint.profile == nullptr)
        placed.bands.push_back(grown({ item.transformed_poly() }, item));
    else if (item.bands.empty())
        placed.bands.push_back(grown(moved_to(footprint.profile->shadow, item, rotation), item));
    else {
        placed.banded = true;
        for (const FootprintBand &band : footprint.profile->bands) {
            ExPolygons outline = band.hard;
            append(outline, band.soft);
            append(outline, band.brim);
            placed.bands.push_back(grown(moved_to(union_ex(outline), item, rotation), item, band.z_lo, band.z_hi));
        }
    }
    for (const PlacedBand &band : placed.bands)
        placed.box.merge(band.box);
    return placed;
}

bool collide(const ArrangePolygon &a, const Placed &pa, const ArrangePolygon &b, const Placed &pb)
{
    if (a.bed_idx != b.bed_idx || !arrangement::items_may_collide(a, b) || !pa.box.overlap(pb.box))
        return false;
    const bool    by_height = pa.banded && pb.banded;
    const coord_t gap       = std::max(a.z_clearance, b.z_clearance);
    for (const PlacedBand &ba : pa.bands)
        for (const PlacedBand &bb : pb.bands)
            if ((!by_height || (ba.z_lo < bb.z_hi + gap && bb.z_lo < ba.z_hi + gap)) && ba.box.overlap(bb.box) &&
                overlap_with_area(ba.outline, bb.outline))
                return true;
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

std::vector<ArrangePolygon::Band> nesting_bands(const FootprintProfile &profile, size_t max_bands)
{
    std::vector<ArrangePolygon::Band> bands;
    for (const FootprintBand &band : profile.bands) {
        ExPolygons outline = band.hard;
        append(outline, band.soft);
        append(outline, band.brim);
        Polygon hull = Geometry::convex_hull(outline);
        if (hull.size() >= 3)
            bands.push_back({ std::move(hull), band.z_lo, band.z_hi });
    }
    auto merged = [](const ArrangePolygon::Band &a, const ArrangePolygon::Band &b) {
        Points points = a.hull.points;
        append(points, b.hull.points);
        return ArrangePolygon::Band{ Geometry::convex_hull(std::move(points)), std::min(a.z_lo, b.z_lo), std::max(a.z_hi, b.z_hi) };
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
    item.z_clearance = 0;
    if (layer_aware != nullptr) {
        item.bands = nesting_bands(profile, layer_aware->max_bands);
        for (ArrangePolygon::Band &band : item.bands)
            band.hull.rotate(-item.rotation);
        item.z_clearance = z_clearance(profile, layer_aware->z_clearance);
    }
}

coord_t footprint_inflation(coord_t min_obj_distance) { return min_obj_distance != 0 ? min_obj_distance / 2 : scaled<coord_t>(1.); }

std::vector<size_t> layout_collisions(const ArrangePolygons &moved, const ArrangePolygons &fixed, const FootprintOf &footprint_of)
{
    std::vector<Placed> placed_moved, placed_fixed;
    for (const ArrangePolygon &item : moved)
        placed_moved.push_back(item.is_arranged() ? place(item, footprint_of) : Placed{});
    for (const ArrangePolygon &item : fixed)
        placed_fixed.push_back(item.is_arranged() ? place(item, footprint_of) : Placed{});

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
