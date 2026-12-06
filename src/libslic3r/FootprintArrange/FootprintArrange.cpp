#include "FootprintArrange.hpp"

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"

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

// The item as placed, grown by its inflation.
ExPolygons placed_outline(const ArrangePolygon &item, const FootprintOf &footprint_of)
{
    ExPolygons outline;
    const FootprintLookup footprint = item.has_footprint ? footprint_of(item.footprint_id) : FootprintLookup{};
    if (footprint.profile != nullptr) {
        outline = footprint.profile->shadow;
        for (ExPolygon &e : outline) {
            e.rotate(item.rotation - footprint.rotation);
            e.translate(item.translation);
        }
    } else
        outline = { item.transformed_poly() };
    return item.inflation > 0 ? offset_ex(outline, float(item.inflation), jtRound) : outline;
}

struct Placed
{
    ExPolygons  outline;
    BoundingBox box;
};

Placed place(const ArrangePolygon &item, const FootprintOf &footprint_of)
{
    Placed placed{ placed_outline(item, footprint_of), {} };
    placed.box = get_extents(placed.outline);
    return placed;
}

bool collide(const ArrangePolygon &a, const Placed &pa, const ArrangePolygon &b, const Placed &pb)
{
    return a.bed_idx == b.bed_idx && arrangement::items_may_collide(a, b) && pa.box.overlap(pb.box) && overlap_with_area(pa.outline, pb.outline);
}

} // namespace

void apply_footprint(ArrangePolygon &item, const FootprintProfile &profile)
{
    Polygon hull = Geometry::convex_hull(profile.shadow);
    hull.rotate(-item.rotation);
    item.poly             = ExPolygon(std::move(hull));
    item.has_footprint    = true;
    item.has_tree_support = false;
    item.brim_width       = 0.;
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
