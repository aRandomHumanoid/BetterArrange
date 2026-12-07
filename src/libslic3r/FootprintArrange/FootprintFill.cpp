#include "FootprintFill.hpp"

#include "../ClipperUtils.hpp"
#include "../Geometry/ConvexHull.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <limits>
#include <numeric>
#include <unordered_set>

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_invoke.h>

namespace Slic3r::footprint {

using arrangement::ArrangePolygon;
using arrangement::ArrangePolygons;

namespace {

// Stage timings on stderr, with FOOTPRINT_FILL_TRACE set.
struct Trace
{
    bool on = std::getenv("FOOTPRINT_FILL_TRACE") != nullptr;
    std::chrono::steady_clock::time_point last = std::chrono::steady_clock::now();
    void operator()(const char *stage, size_t n = 0)
    {
        const auto now = std::chrono::steady_clock::now();
        if (on)
            std::fprintf(stderr, "  %-20s %8.1f ms  %zu\n", stage, std::chrono::duration<double, std::milli>(now - last).count(), n);
        last = now;
    }
};

// --- Shapes ---------------------------------------------------------------------------------------

// A copy's outlines in a height slab, by how they may overlap another copy's there, as
// layout_collisions() decides it: soft outlines, support base that the merge pass prints once, may
// overlap each other, and so may brims, which Orca prints once; nothing else may overlap anything.
struct Slab
{
    ExPolygons hard;
    ExPolygons soft;
    ExPolygons brim;
};

// A copy's outlines: in slabs of height, and all of them.
struct CopyOutlines
{
    std::vector<Slab> slabs;
    ExPolygons        all;
};

// Cuts heights into at most `max_slabs` slabs at the edges of the profile's bands, each band reaching
// up by the clearance, as the raster nester does: two bands are within the clearance of each other
// exactly when they share a slab. Too many slabs merge with a neighbour, the pair whose merge makes
// the least band area cover more height, which can only add collisions. `rotation` turns the
// outlines from the profile's rotation to the copy's.
CopyOutlines copy_outlines(const FootprintProfile &profile, double rotation, const LayerAware *layer_aware, coord_t clearance,
                           size_t max_slabs)
{
    struct Interval { coord_t lo, hi; double weight; };
    std::vector<Interval> intervals;
    std::vector<coord_t>  cuts;
    for (const FootprintBand &band : profile.bands) {
        intervals.push_back({ band.z_lo, band.z_hi + clearance, double(band.hard_hull.area()) + double(band.soft_hull.area()) });
        cuts.push_back(band.z_lo);
        cuts.push_back(band.z_hi + clearance);
    }
    sort_remove_duplicates(cuts);
    std::vector<std::pair<coord_t, coord_t>> slabs;
    for (size_t i = 0; i + 1 < cuts.size(); ++i)
        slabs.emplace_back(cuts[i], cuts[i + 1]);
    const auto meets = [](const Interval &in, const std::pair<coord_t, coord_t> &slab) { return in.lo < slab.second && slab.first < in.hi; };
    const auto cost  = [&](size_t i) {
        double c = 0.;
        for (const Interval &in : intervals)
            if (meets(in, slabs[i]) != meets(in, slabs[i + 1]))
                c += in.weight;
        return c;
    };
    while (slabs.size() > std::max<size_t>(max_slabs, 1)) {
        size_t best = 0;
        double least = std::numeric_limits<double>::max();
        for (size_t i = 0; i + 1 < slabs.size(); ++i)
            if (const double c = cost(i); c < least) {
                least = c;
                best  = i;
            }
        slabs[best].second = slabs[best + 1].second;
        slabs.erase(slabs.begin() + best + 1);
    }

    const bool   merges = layer_aware != nullptr && merge_signature(profile, *layer_aware) != 0;
    const bool   brims  = layer_aware != nullptr && profile.brim_signature != 0;
    CopyOutlines out;
    out.slabs.assign(std::max<size_t>(slabs.size(), 1), {});
    for (const FootprintBand &band : profile.bands) {
        // Below the raft top nothing merges, so there soft outlines are hard.
        const bool soft_merges = merges && band.z_lo >= profile.merge_floor;
        for (size_t s = 0; s < out.slabs.size(); ++s)
            if (slabs.empty() || meets({ band.z_lo, band.z_hi + clearance, 0. }, slabs[s])) {
                append(out.slabs[s].hard, band.hard);
                append(soft_merges ? out.slabs[s].soft : out.slabs[s].hard, band.soft);
                append(brims ? out.slabs[s].brim : out.slabs[s].hard, band.brim);
            }
        append(out.all, band.hard);
        append(out.all, band.soft);
        append(out.all, band.brim);
    }
    out.all = union_ex(out.all);
    for (Slab &slab : out.slabs) {
        slab.hard = union_ex(slab.hard);
        slab.soft = union_ex(slab.soft);
        slab.brim = union_ex(slab.brim);
    }
    if (rotation != 0.) {
        const auto turn = [rotation](ExPolygons &shapes) {
            for (ExPolygon &shape : shapes)
                shape.rotate(rotation);
        };
        turn(out.all);
        for (Slab &slab : out.slabs) {
            turn(slab.hard);
            turn(slab.soft);
            turn(slab.brim);
        }
    }
    return out;
}

// `shapes` grown by `delta` with round corners, a little more so that the arcs, polygons within
// a set tolerance of true arcs, stay outside the true offset. The tolerance is coarse enough for
// short arcs: Clipper's default for Orca, a few nanometres, makes them of thousands of points.
template<class Shapes> ExPolygons grown(const Shapes &shapes, coord_t delta)
{
    const double arc = scaled<double>(0.005);
    return offset_ex(shapes, float(double(delta) + arc), jtRound, arc);
}

// Contours holding `shapes`, with fewer points: grown by `tolerance` and simplified within it.
// Holes are left out: a copy never fits in a hole of its own.
Polygons coarse_contours(const ExPolygons &shapes, coord_t tolerance)
{
    Polygons out;
    for (ExPolygon &shape : grown(shapes, tolerance)) {
        shape.contour.douglas_peucker(double(tolerance));
        if (shape.contour.size() >= 3)
            out.push_back(std::move(shape.contour));
    }
    return out;
}

Polygons reflected(Polygons polygons)
{
    for (Polygon &polygon : polygons)
        for (Point &p : polygon.points)
            p = -p;
    return polygons;
}

// Appends the parallelograms edges first..last of `a` sweep along every edge of `b`, both simple
// and counter-clockwise: with a and b moved by a point of each other, a ⊕ b.
void append_edge_sums(const Polygon &a, size_t first, size_t last, const Polygon &b, Polygons &out)
{
    const size_t na = a.size(), nb = b.size();
    for (size_t i = first; i < last; ++i) {
        const Point &a0 = a.points[i], &a1 = a.points[(i + 1) % na];
        for (size_t j = 0; j < nb; ++j) {
            const Point &b0 = b.points[j], &b1 = b.points[(j + 1) % nb];
            Polygon quad({ a0 + b0, a1 + b0, a1 + b1, a0 + b1 });
            const double signed_area = quad.area();
            if (signed_area == 0.)
                continue; // parallel edges
            if (signed_area < 0.)
                quad.reverse();
            out.push_back(std::move(quad));
        }
    }
}

// The shapes' outlines, their holes filled. An island in a hole is then inside another outline, and
// united with it: located by even-odd, it would read as outside.
Polygons contours_of(ExPolygons shapes)
{
    Polygons out;
    out.reserve(shapes.size());
    bool holes = false;
    for (ExPolygon &e : shapes) {
        holes = holes || !e.holes.empty();
        out.push_back(std::move(e.contour));
    }
    if (!holes)
        return out;
    // Filled, disjoint shapes only nest, so their union has no holes.
    ExPolygons filled = union_ex(out);
    out.clear();
    for (ExPolygon &e : filled)
        out.push_back(std::move(e.contour));
    return out;
}

// a ⊕ b of counter-clockwise polygons, as contours: a hole would be where a copy sits in a hole of
// another, which it never fits. United in blocks of edges of `a` in parallel, then together; a
// hole of a block is inside the whole sum or in a hole of it, so it is dropped along the way.
Polygons minkowski_sum(const Polygons &a, const Polygons &b)
{
    size_t nb = 0;
    for (const Polygon &pb : b)
        nb += pb.size();
    if (a.empty() || nb == 0)
        return {};
    struct Block { size_t polygon, first, last; };
    std::vector<Block> blocks;
    const size_t       per_block = std::max<size_t>(1, 2048 / nb);
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t first = 0; first < a[i].size(); first += per_block)
            blocks.push_back({ i, first, std::min(a[i].size(), first + per_block) });
    std::vector<Polygons> united(blocks.size());
    tbb::parallel_for(tbb::blocked_range<size_t>(0, blocks.size(), 1), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t k = range.begin(); k < range.end(); ++k) {
            const Block   &block = blocks[k];
            const Polygon &pa    = a[block.polygon];
            Polygons       parts;
            for (const Polygon &pb : b) {
                append_edge_sums(pa, block.first, block.last, pb, parts);
                if (block.first == 0) {
                    Polygon moved_a = pa;
                    moved_a.translate(pb.points.front());
                    parts.push_back(std::move(moved_a));
                    Polygon moved_b = pb;
                    moved_b.translate(pa.points.front());
                    parts.push_back(std::move(moved_b));
                }
            }
            united[k] = contours_of(union_ex(parts));
        }
    });
    if (united.size() == 1)
        return std::move(united.front());
    Polygons all;
    for (Polygons &u : united)
        append(all, std::move(u));
    return contours_of(union_ex(all));
}

// --- Point location -------------------------------------------------------------------------------

// Exact even-odd point location in polygons, with their edges bucketed by height.
class PointLocator
{
public:
    PointLocator() = default;
    explicit PointLocator(const Polygons &polygons)
    {
        for (const Polygon &polygon : polygons)
            for (size_t i = 0; i < polygon.size(); ++i) {
                const Point &a = polygon.points[i], &b = polygon.points[(i + 1) % polygon.size()];
                (a.y() != b.y() ? m_edges : m_flat).push_back({ double(a.x()), double(a.y()), double(b.x()), double(b.y()) });
                m_box.merge(a);
            }
        if (m_edges.empty())
            return;
        m_y0      = double(m_box.min.y());
        const size_t buckets = std::clamp<size_t>(m_edges.size() / 2, 1, 4096);
        m_step    = std::max(1., double(m_box.max.y() - m_box.min.y()) / double(buckets));
        m_buckets.assign(buckets + 1, {});
        for (size_t i = 0; i < m_edges.size(); ++i) {
            const Edge &e = m_edges[i];
            for (size_t k = bucket(std::min(e.y0, e.y1)); k <= bucket(std::max(e.y0, e.y1)); ++k)
                m_buckets[k].push_back(uint32_t(i));
        }
    }

    bool empty() const { return m_edges.empty(); }

    bool inside(const Vec2d &p) const
    {
        if (m_edges.empty() || p.x() < m_box.min.x() || p.x() > m_box.max.x() || p.y() < m_box.min.y() || p.y() > m_box.max.y())
            return false;
        bool in = false;
        for (uint32_t i : m_buckets[bucket(p.y())]) {
            const Edge &e = m_edges[i];
            if ((e.y0 > p.y()) != (e.y1 > p.y()) && p.x() < e.x0 + (p.y() - e.y0) * (e.x1 - e.x0) / (e.y1 - e.y0))
                in = !in;
        }
        return in;
    }

    // Where the row at height y crosses the region, moved right by `shift`: the spans inside, added.
    // `xs` is scratch.
    void row_spans(double y, double shift, std::vector<std::pair<double, double>> &spans, std::vector<double> &xs) const
    {
        if (m_edges.empty() || y < m_box.min.y() || y > m_box.max.y())
            return;
        xs.clear();
        for (uint32_t i : m_buckets[bucket(y)]) {
            const Edge &e = m_edges[i];
            if ((e.y0 > y) != (e.y1 > y))
                xs.push_back(e.x0 + (y - e.y0) * (e.x1 - e.x0) / (e.y1 - e.y0));
        }
        std::sort(xs.begin(), xs.end());
        for (size_t k = 0; k + 1 < xs.size(); k += 2)
            spans.emplace_back(xs[k] + shift, xs[k + 1] + shift);
    }

    // Parameters t > 0 where the ray from `origin` along `dir` crosses an edge, sorted.
    std::vector<double> ray_crossings(const Vec2d &origin, const Vec2d &dir) const
    {
        std::vector<double> out;
        for (const std::vector<Edge> *edges : { &m_edges, &m_flat })
            for (const Edge &e : *edges) {
                const Vec2d  a(e.x0, e.y0), b(e.x1, e.y1), ab = b - a;
                const double denom = dir.x() * ab.y() - dir.y() * ab.x();
                if (denom == 0.)
                    continue;
                const Vec2d  ao = a - origin;
                const double t  = (ao.x() * ab.y() - ao.y() * ab.x()) / denom;
                const double s  = (ao.x() * dir.y() - ao.y() * dir.x()) / denom;
                if (t > 0. && s >= 0. && s < 1.)
                    out.push_back(t);
            }
        std::sort(out.begin(), out.end());
        return out;
    }

private:
    struct Edge { double x0, y0, x1, y1; };

    size_t bucket(double y) const { return std::min(m_buckets.size() - 1, size_t(std::max(0., (y - m_y0) / m_step))); }

    std::vector<Edge>                  m_edges; // but horizontal ones, which never cross a horizontal ray
    std::vector<Edge>                  m_flat;  // horizontal edges, for rays in other directions
    std::vector<std::vector<uint32_t>> m_buckets;
    BoundingBox                        m_box;
    double                             m_y0 = 0., m_step = 1.;
};

// --- Quarter turns --------------------------------------------------------------------------------

// `p` turned counter-clockwise by `k` quarter turns, exactly.
template<class P> P turned(const P &p, int k)
{
    switch (k & 3) {
    case 1: return P(-p.y(), p.x());
    case 2: return P(-p.x(), -p.y());
    case 3: return P(p.y(), -p.x());
    default: return p;
    }
}

Polygons turned(Polygons polygons, int k)
{
    if ((k & 3) != 0)
        for (Polygon &polygon : polygons)
            for (Point &p : polygon.points)
                p = turned(p, k);
    return polygons;
}

// A copy's outlines as coarse contours: what the no-fit regions are built from.
struct SlabContours
{
    Polygons hard, soft, brim;
    Polygons all; // the three together
};

struct Shape
{
    std::vector<SlabContours> slabs;
    Polygons                  all;  // every outline
    Polygon                   hull; // of every outline grown by the inflation
};

Shape coarse_shape(const CopyOutlines &outlines, coord_t inflation)
{
    // Holes and fine detail don't matter for spacing; a coarser outline only forbids more.
    const coord_t tolerance = scaled<coord_t>(0.05);
    Shape         out;
    for (const Slab &slab : outlines.slabs) {
        SlabContours contours;
        contours.hard = coarse_contours(slab.hard, tolerance);
        contours.soft = coarse_contours(slab.soft, tolerance);
        contours.brim = coarse_contours(slab.brim, tolerance);
        contours.all  = slab.soft.empty() && slab.brim.empty() ? contours.hard :
                                                                 coarse_contours(union_ex(union_ex(slab.hard, slab.soft), slab.brim), tolerance);
        out.slabs.push_back(std::move(contours));
    }
    out.all  = coarse_contours(outlines.all, tolerance);
    out.hull = Geometry::convex_hull(to_points(grown(outlines.all, inflation)));
    return out;
}

Shape turned(const Shape &shape, int k)
{
    Shape out;
    for (const SlabContours &slab : shape.slabs)
        out.slabs.push_back({ turned(slab.hard, k), turned(slab.soft, k), turned(slab.brim, k), turned(slab.all, k) });
    out.all  = turned(shape.all, k);
    out.hull = turned(Polygons{ shape.hull }, k).front();
    return out;
}

// --- No-fit regions -------------------------------------------------------------------------------

// Where a copy may not stand relative to another: the offsets t at which it, moved by t, collides.
struct NoFit
{
    Polygons     polygons;
    PointLocator locator;
    double       radius = 0.; // of the circle about the origin holding it
};

NoFit make_no_fit(Polygons polygons)
{
    NoFit out;
    out.polygons = std::move(polygons);
    out.locator  = PointLocator(out.polygons);
    for (const Polygon &polygon : out.polygons)
        for (const Point &p : polygon.points)
            out.radius = std::max(out.radius, p.cast<double>().norm());
    return out;
}

// Of a copy shaped `b` against one shaped `a` at the origin, both grown by `inflation`, as
// layout_collisions() decides it: in each slab, hard outlines may touch nothing, soft ones may touch
// soft ones, and brims brims. `same` when b is a: the region is then centrally symmetric.
NoFit no_fit(const Shape &a, const Shape &b, coord_t inflation, bool same)
{
    std::vector<std::pair<const Polygons *, const Polygons *>> terms; // x ⊕ -y
    const auto add = [&terms](const Polygons &x, const Polygons &y) {
        if (!x.empty() && !y.empty())
            terms.emplace_back(&x, &y);
    };
    for (size_t s = 0; s < a.slabs.size(); ++s) {
        const SlabContours &sa = a.slabs[s], &sb = b.slabs[s];
        add(sa.hard, sb.all);
        add(sa.soft, sb.brim);
        if (!same) {
            // The same the other way round; for one shape, that is the reflection of the above.
            add(sa.soft, sb.hard);
            add(sa.brim, sb.hard);
            add(sa.brim, sb.soft);
        }
    }
    std::vector<Polygons> sums(terms.size());
    tbb::parallel_for(tbb::blocked_range<size_t>(0, terms.size(), 1), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t k = range.begin(); k < range.end(); ++k)
            sums[k] = minkowski_sum(*terms[k].first, reflected(*terms[k].second));
    });
    Polygons sum;
    for (Polygons &part : sums)
        append(sum, std::move(part));
    if (same)
        append(sum, reflected(sum));
    // A little more than the inflation of both covers rounding in the check.
    return make_no_fit(contours_of(grown(union_ex(sum), 2 * inflation + scaled<coord_t>(0.02))));
}

// Whether two regions are the same within a small part of their area: packing copies by one or
// by the other then makes little difference.
bool same_region(const Polygons &a, const Polygons &b)
{
    const double whole = std::max(area(a), 1.);
    return area(diff(a, b)) + area(diff(b, a)) < 0.01 * whole;
}

// --- Poses ----------------------------------------------------------------------------------------

// Copies of the part in quarter turns from the prototype's rotation, when rotations are allowed:
// their shapes, where on the bed each may stand, and where they keep each other.
struct Poses
{
    BoundingBox            bed;
    std::vector<int>       used;      // poses that differ for packing, the prototype's first
    std::array<Shape, 4>   shapes;
    std::array<Polygon, 4> regions;   // where each may stand on the bed (placement_region())
    std::array<PointLocator, 4> obstacles; // where each would collide with fixed items
    std::array<NoFit, 4>   relative;  // of a copy turned by d against one in pose 0
    std::array<NoFit, 16>  pairs;     // of a copy in pose b against one in pose a: pairs[4 a + b]

    const NoFit &between(int a, int b) const { return pairs[4 * (a & 3) + (b & 3)]; }
    bool         uses(int pose) const { return std::find(used.begin(), used.end(), pose) != used.end(); }
};

// Where on the bed a copy may stand: its translations that keep its hull on the bed. Empty when
// the bed isn't convex.
Polygon placement_region(const Polygon &bed, const Polygon &hull)
{
    if (!bed.is_counter_clockwise() || Geometry::convex_hull(bed.points).size() != bed.size())
        return {};
    // Inside a convex bed when every hull point is: the intersection of the bed moved back by each.
    Polygons region{ bed };
    for (const Point &p : hull.points) {
        Polygon moved = bed;
        moved.translate(-p);
        region = intersection(region, Polygons{ moved });
        if (region.empty())
            return {};
    }
    return region.front();
}

// Where copies shaped `shape` would collide with the fixed items, grown by their inflation.
PointLocator obstacles_for(const Polygons &fixed, const Shape &shape, coord_t inflation)
{
    if (fixed.empty())
        return {};
    return PointLocator(contours_of(grown(union_ex(minkowski_sum(fixed, reflected(shape.all))), inflation + scaled<coord_t>(0.02))));
}

Poses make_poses(const Shape &shape, const Polygon &bed, const Polygons &fixed, coord_t inflation, bool rotations)
{
    Poses poses;
    poses.bed       = bed.bounding_box();
    poses.shapes[0] = shape;
    poses.used      = { 0 };
    for (int k = 1; k < (rotations ? 4 : 1); ++k)
        poses.shapes[k] = turned(shape, k);
    tbb::parallel_invoke([&] { poses.relative[0] = no_fit(shape, shape, inflation, true); },
                         [&] { if (rotations) poses.relative[1] = no_fit(shape, poses.shapes[1], inflation, false); },
                         [&] { if (rotations) poses.relative[2] = no_fit(shape, poses.shapes[2], inflation, false); });
    if (rotations) {
        // A copy turned three quarters against one in pose 0 is one turned a quarter against one
        // in pose 3, which turned back is a copy in pose 0 against one in pose 1, turned.
        poses.relative[3] = make_no_fit(turned(poses.relative[1].polygons, 1));
        // A pose packs like another when it keeps the same distance from pose 0: a part that a
        // quarter turn or a half turn maps onto itself gains nothing from it.
        const bool quarter = !same_region(poses.relative[1].polygons, poses.relative[0].polygons);
        const bool half    = !same_region(poses.relative[2].polygons, poses.relative[0].polygons);
        if (quarter)
            poses.used.push_back(1);
        if (half)
            poses.used.push_back(2);
        if (quarter && half)
            poses.used.push_back(3);
    }
    for (int a : poses.used) {
        poses.regions[a]   = placement_region(bed, poses.shapes[a].hull);
        poses.obstacles[a] = obstacles_for(fixed, poses.shapes[a], inflation);
        for (int b : poses.used) {
            const NoFit &relative = poses.relative[(b - a) & 3];
            poses.pairs[4 * a + b] = a == 0 ? relative : make_no_fit(turned(relative.polygons, a));
        }
    }
    return poses;
}

// --- Lattices -------------------------------------------------------------------------------------

// The no-fit region of a lattice pattern: of one copy repeated, or of a pair, a copy and another
// at `t` turned half way round. Pairs at two lattice points collide where the copies do, or the
// half-turned ones, or either against the other: F ∪ (G - t) ∪ (t - G), F of a copy against
// another, G of a half-turned one against a copy.
struct PatternNoFit
{
    const NoFit *self  = nullptr;
    const NoFit *other = nullptr;
    Vec2d        t     = Vec2d::Zero();

    double radius() const { return other == nullptr ? self->radius : std::max(self->radius, other->radius + t.norm()); }

    bool inside(const Vec2d &p) const
    {
        return self->locator.inside(p) || (other != nullptr && (other->locator.inside(p + t) || other->locator.inside(t - p)));
    }

    // Distances along the unit `dir` at which the ray from the origin leaves the region.
    std::vector<double> exits(const Vec2d &dir) const
    {
        std::vector<double> out;
        const std::vector<double> crossings = self->locator.ray_crossings(Vec2d::Zero(), dir);
        if (other == nullptr) {
            // Inside at the origin, so every other crossing leaves.
            for (size_t i = 0; i < crossings.size(); i += 2)
                out.push_back(crossings[i]);
            return out;
        }
        std::vector<std::pair<double, double>> spans; // where the ray is inside
        const auto add = [&spans](const std::vector<double> &c, bool inside_at_start) {
            size_t i = 0;
            if (inside_at_start) {
                spans.emplace_back(0., c.empty() ? std::numeric_limits<double>::max() : c.front());
                i = 1;
            }
            for (; i + 1 < c.size(); i += 2)
                spans.emplace_back(c[i], c[i + 1]);
        };
        add(crossings, true);
        const bool at_t = other->locator.inside(t);
        add(other->locator.ray_crossings(t, dir), at_t);
        add(other->locator.ray_crossings(t, -dir), at_t);
        std::sort(spans.begin(), spans.end());
        double end = spans.front().second;
        for (size_t i = 1; i < spans.size(); ++i) {
            if (spans[i].first > end) {
                out.push_back(end);
                end = spans[i].second;
            } else
                end = std::max(end, spans[i].second);
        }
        if (end < std::numeric_limits<double>::max())
            out.push_back(end);
        return out;
    }
};

struct Lattice
{
    Vec2d  u, v;
    double det = 0.; // area per lattice point
};

// Whether no point of the lattice but the origin falls in the no-fit region.
bool lattice_fits(const PatternNoFit &nofit, const Vec2d &u, const Vec2d &v)
{
    // Points i u + j v within the radius: by symmetry, those with j > 0, or j == 0 and i > 0.
    const double radius = nofit.radius();
    const double det    = u.x() * v.y() - u.y() * v.x();
    const double h      = std::abs(det) / u.norm(); // row spacing
    const Vec2d  e1     = u.normalized();
    const int    rows   = int(std::floor(radius / h));
    for (int j = 0; j <= rows; ++j) {
        const double along = j * v.dot(e1);
        const int    i0    = j == 0 ? 1 : int(std::ceil((-radius - along) / u.norm()));
        const int    i1    = int(std::floor((radius - along) / u.norm()));
        for (int i = i0; i <= i1; ++i)
            if (nofit.inside(double(i) * u + double(j) * v))
                return false;
    }
    return true;
}

// Reduces a basis to its shortest vectors (Lagrange), with det > 0.
Lattice reduced(Vec2d u, Vec2d v)
{
    for (int guard = 0; guard < 64; ++guard) {
        if (v.squaredNorm() < u.squaredNorm())
            std::swap(u, v);
        const double k = std::round(u.dot(v) / u.squaredNorm());
        if (k == 0.)
            break;
        v -= k * u;
    }
    if (u.x() * v.y() - u.y() * v.x() < 0.)
        v = -v;
    return { u, v, u.x() * v.y() - u.y() * v.x() };
}

// Whether two lattices are the same point set, within `tolerance`: each basis vector of one is an
// integer combination of the other's.
bool same_lattice(const Lattice &a, const Lattice &b, double tolerance)
{
    if (std::abs(a.det - b.det) > tolerance * (a.u.norm() + a.v.norm()))
        return false;
    const auto in = [&b, tolerance](const Vec2d &p) {
        // p = x b.u + y b.v, solved by Cramer's rule.
        const double x = (p.x() * b.v.y() - p.y() * b.v.x()) / b.det, y = (b.u.x() * p.y() - b.u.y() * p.x()) / b.det;
        return (p - (std::round(x) * b.u + std::round(y) * b.v)).norm() < tolerance;
    };
    return in(a.u) && in(a.v);
}

// Whether the lattice has rows along the bed's axes: one of its shortest vectors along one.
bool axis_aligned(const Lattice &lattice)
{
    for (const Vec2d &w : { lattice.u, lattice.v, Vec2d(lattice.u + lattice.v), Vec2d(lattice.u - lattice.v) })
        if (std::abs(w.x()) < 1e-6 * w.norm() || std::abs(w.y()) < 1e-6 * w.norm())
            return true;
    return false;
}

// Lattices a pattern packs in, densest first, up to 1.3 times the densest's area: for each
// direction of a first basis vector touching the no-fit region, the densest second one that fits,
// and the one across it. The bed's axes are among the directions, so rows can line up with its
// edges, which a denser lattice at another angle may not: those along them are kept beyond
// `max_count`, as many again.
std::vector<Lattice> find_lattices(const PatternNoFit &nofit, size_t max_count)
{
    // Where rays from the origin leave the no-fit region: every touching neighbor lies on one.
    const int          directions = 360;
    std::vector<Vec2d> exits;
    std::vector<int>   exit_direction;         // of each exit
    std::vector<Vec2d> first_exit(directions); // the nearest exit in each direction
    for (int k = 0; k < directions; ++k) {
        const double angle = 2. * PI * k / directions;
        const Vec2d  dir(std::cos(angle), std::sin(angle));
        const std::vector<double> t = nofit.exits(dir);
        for (double d : t) {
            exits.push_back((d + 100.) * dir);
            exit_direction.push_back(k);
        }
        first_exit[k] = t.empty() ? Vec2d::Zero() : Vec2d((t.front() + 100.) * dir);
    }
    if (exits.empty())
        return {};
    // A disk about the origin up to the nearest exit lies in the region, so no lattice vector is
    // shorter, and a reduced basis spans at least sqrt(3) / 2 of that squared.
    double shortest = std::numeric_limits<double>::max();
    for (const Vec2d &e : exits)
        shortest = std::min(shortest, e.norm());
    const double least_det = 0.85 * shortest * shortest;

    std::vector<Lattice> found;
    std::vector<std::pair<double, Vec2d>> second;
    const auto keep = [&](const Vec2d &u, const Vec2d &v) {
        const Lattice lattice = reduced(u, v);
        if (lattice.u.norm() < 0.99 * shortest || lattice.det < least_det || !lattice_fits(nofit, lattice.u, lattice.v))
            return false;
        found.push_back(lattice);
        return true;
    };
    for (size_t e = 0; e < exits.size(); ++e) {
        const Vec2d &u = exits[e];
        if (u.y() < 0. || (u.y() == 0. && u.x() < 0.))
            continue; // -u gives the same lattices
        // Second vectors touching the region about the origin or about u, by area per point.
        second.clear();
        for (const Vec2d &e : exits)
            for (const Vec2d &v : { e, Vec2d(u + e) }) {
                const double det = u.x() * v.y() - u.y() * v.x();
                if (det >= least_det)
                    second.emplace_back(det, v);
            }
        // The densest that fits, tried densest first, taken off a heap: one of the first few
        // usually fits. And the rectangular one: on a rectangular bed, a square grid can hold more
        // than a denser hexagonal one.
        const auto denser = [](const auto &a, const auto &b) { return a.first > b.first; };
        std::make_heap(second.begin(), second.end(), denser);
        for (auto end = second.end(); end != second.begin(); --end) {
            std::pop_heap(second.begin(), end, denser);
            if (keep(u, (end - 1)->second))
                break;
        }
        if (const Vec2d &v = first_exit[(exit_direction[e] + directions / 4) % directions]; v != Vec2d::Zero())
            keep(u, v);
    }
    if (found.empty())
        return {};
    // Densest first; of about as dense, the most rectangular, whose rows and columns both line up.
    // Lattices sliding along a row of touching copies are all as dense, and the rectangular one
    // leaves the least room unused at the bed's edges.
    const double least = std::min_element(found.begin(), found.end(), [](const Lattice &a, const Lattice &b) { return a.det < b.det; })->det;
    const auto   key   = [least](const Lattice &l) {
        return std::make_pair(std::llround(l.det / (1e-4 * least)), std::abs(l.u.dot(l.v)) / (l.u.norm() * l.v.norm()));
    };
    std::sort(found.begin(), found.end(), [&key](const Lattice &a, const Lattice &b) { return key(a) < key(b); });
    std::vector<Lattice> out;
    const double         tolerance = scaled<double>(0.01);
    size_t               densest = 0, aligned = 0; // kept as such
    // Of lattices sliding along the same row, as dense, the two most rectangular: the others
    // differ from them only at the bed's edges.
    const auto sliding = [tolerance](const Lattice &a, const Lattice &b) {
        return std::abs(a.det - b.det) < 1e-4 * a.det && ((a.u - b.u).norm() < tolerance || (a.u + b.u).norm() < tolerance);
    };
    for (const Lattice &lattice : found) {
        if (aligned >= max_count || (!out.empty() && lattice.det > 1.3 * out.front().det))
            break;
        const bool dense = densest < max_count;
        if ((!dense && !axis_aligned(lattice)) ||
            std::any_of(out.begin(), out.end(), [&](const Lattice &l) { return same_lattice(l, lattice, tolerance); }) ||
            std::count_if(out.begin(), out.end(), [&](const Lattice &l) { return sliding(l, lattice); }) >= 2)
            continue;
        out.push_back(lattice);
        ++(dense ? densest : aligned);
    }
    return out;
}

// Offsets at which a copy turned half way round touches one in pose 0, the most compact pairs
// first, by the area of their hull, and apart from each other.
std::vector<Vec2d> pair_offsets(const Poses &poses, size_t max_count)
{
    const NoFit &nofit   = poses.relative[2];
    const bool   at_zero = nofit.locator.inside(Vec2d::Zero());
    const Points &a = poses.shapes[0].hull.points, &b = poses.shapes[2].hull.points;
    std::vector<std::pair<double, Vec2d>> found;
    const int directions = 180;
    for (int k = 0; k < directions; ++k) {
        const double angle = 2. * PI * k / directions;
        const Vec2d  dir(std::cos(angle), std::sin(angle));
        const std::vector<double> crossings = nofit.locator.ray_crossings(Vec2d::Zero(), dir);
        for (size_t i = at_zero ? 0 : 1; i < crossings.size(); i += 2) {
            const Vec2d t     = (crossings[i] + 100.) * dir;
            Points      pair  = a;
            const Point shift(t);
            for (const Point &p : b)
                pair.push_back(p + shift);
            found.emplace_back(Geometry::convex_hull(pair).area(), t);
        }
    }
    std::sort(found.begin(), found.end(), [](const auto &x, const auto &y) { return x.first < y.first; });
    std::vector<Vec2d> out;
    const double       apart = 0.1 * nofit.radius;
    for (const auto &[hull_area, t] : found) {
        if (out.size() >= max_count)
            break;
        if (std::none_of(out.begin(), out.end(), [&](const Vec2d &o) { return (o - t).norm() < apart; }))
            out.push_back(t);
    }
    return out;
}

// --- Placing on the bed ---------------------------------------------------------------------------

// A copy on the bed: where, and in which pose.
struct Placed
{
    Vec2d at;
    int   pose = 0;
};

// Copies at the points of a lattice: one per point, or a pair.
struct Pattern
{
    Lattice lattice;
    std::vector<Placed> members; // offsets from the lattice point, and poses
};

Pattern turned(const Pattern &pattern, int k)
{
    Pattern out{ { turned(pattern.lattice.u, k), turned(pattern.lattice.v, k), pattern.lattice.det }, {} };
    for (const Placed &m : pattern.members)
        out.members.push_back({ turned(m.at, k), (m.pose + k) & 3 });
    return out;
}

// Clips the line p + s d to a convex counter-clockwise polygon: the range of s, if any.
bool clip_line(const Polygon &convex, const Vec2d &p, const Vec2d &d, double &s0, double &s1)
{
    s0 = -std::numeric_limits<double>::max();
    s1 = std::numeric_limits<double>::max();
    for (size_t i = 0; i < convex.size(); ++i) {
        const Vec2d  a = convex.points[i].cast<double>(), b = convex.points[(i + 1) % convex.size()].cast<double>();
        const Vec2d  n(b.y() - a.y(), a.x() - b.x()); // outward normal
        const double num = n.dot(a - p), den = n.dot(d);
        if (den == 0.) {
            if (num < 0.)
                return false;
        } else if (den > 0.)
            s1 = std::min(s1, num / den);
        else
            s0 = std::max(s0, num / den);
    }
    return s0 <= s1;
}

// Lattice points o + i u + j v in the region and outside the obstacles: their count, up to about
// `limit`, with `out` the points, and with `extent` their box.
size_t lattice_points(const Polygon &region, const PointLocator &obstacles, const Lattice &lattice, const Vec2d &o, std::vector<Vec2d> *out,
                      BoundingBoxf *extent = nullptr, size_t limit = std::numeric_limits<size_t>::max())
{
    if (region.size() < 3)
        return 0;
    size_t count = 0;
    // Rows along u; their range from the region's extent across them.
    const Vec2d n(-lattice.u.y(), lattice.u.x());
    double      lo = std::numeric_limits<double>::max(), hi = std::numeric_limits<double>::lowest();
    for (const Point &p : region.points) {
        const double across = n.dot(p.cast<double>() - o) / n.dot(lattice.v);
        lo = std::min(lo, across);
        hi = std::max(hi, across);
    }
    const double eps = 1e-9;
    for (int j = int(std::ceil(lo - eps)); j <= int(std::floor(hi + eps)) && count < limit; ++j) {
        const Vec2d start = o + double(j) * lattice.v;
        double      s0, s1;
        if (!clip_line(region, start, lattice.u, s0, s1))
            continue;
        const int first = int(std::ceil(s0 - eps)), last = int(std::floor(s1 + eps));
        if (out == nullptr && obstacles.empty()) {
            if (first <= last) {
                count += size_t(last - first + 1);
                if (extent != nullptr) {
                    extent->merge(Vec2d(start + double(first) * lattice.u));
                    extent->merge(Vec2d(start + double(last) * lattice.u));
                }
            }
            continue;
        }
        for (int i = first; i <= last && count < limit; ++i) {
            const Vec2d p = start + double(i) * lattice.u;
            if (!obstacles.empty() && obstacles.inside(p))
                continue;
            ++count;
            if (out != nullptr)
                out->push_back(p);
            if (extent != nullptr)
                extent->merge(p);
        }
    }
    return count;
}

size_t pattern_points(const Poses &poses, const Pattern &pattern, const Vec2d &o, std::vector<Placed> *out,
                      size_t limit = std::numeric_limits<size_t>::max())
{
    size_t             count = 0;
    std::vector<Vec2d> points;
    for (const Placed &m : pattern.members) {
        if (count >= limit)
            break;
        points.clear();
        count += lattice_points(poses.regions[m.pose], poses.obstacles[m.pose], pattern.lattice, o + m.at, out ? &points : nullptr,
                                nullptr, limit - count);
        if (out != nullptr)
            for (const Vec2d &p : points)
                out->push_back({ p, m.pose });
    }
    return count;
}

// Offsets putting a copy of the pattern in a corner of its region's box, a hair inside: on the
// edge, rounding could move a whole row of a lattice that runs along it out.
void append_corner_offsets(const Poses &poses, const Pattern &pattern, std::vector<Vec2d> &offsets)
{
    for (const Placed &m : pattern.members) {
        const BoundingBox box  = poses.regions[m.pose].bounding_box();
        const double      hair = 2.;
        for (const Vec2d &corner : { Vec2d(double(box.min.x()) + hair, double(box.min.y()) + hair), Vec2d(double(box.max.x()) - hair, double(box.min.y()) + hair),
                                     Vec2d(double(box.min.x()) + hair, double(box.max.y()) - hair), Vec2d(double(box.max.x()) - hair, double(box.max.y()) - hair) })
            offsets.push_back(corner - m.at);
    }
}

// How many copies the pattern holds on the bed, about: the most at a few offsets, a grid of them
// and those putting a copy in a corner. With an estimate of how many more fit in the strips of bed
// it leaves free along the edges, from their area, at the pattern's density and some less.
struct QuickCount
{
    size_t count    = 0;
    double estimate = 0.; // with copies in the strips
};

QuickCount quick_count(const Poses &poses, const Pattern &pattern, size_t max_count)
{
    const Lattice     &lattice = pattern.lattice;
    std::vector<Vec2d> offsets;
    append_corner_offsets(poses, pattern, offsets);
    const Vec2d base = poses.regions[pattern.members.front().pose].bounding_box().min.cast<double>();
    const int   grid = 4;
    for (int a = 0; a < grid; ++a)
        for (int b = 0; b < grid; ++b)
            offsets.push_back(base + (double(a) / grid) * lattice.u + (double(b) / grid) * lattice.v);

    // A strip holds copies when one fits across it in some pose.
    double thinnest = std::numeric_limits<double>::max();
    for (int pose : poses.used) {
        const Vec2crd size = poses.shapes[pose].hull.bounding_box().size();
        thinnest           = std::min({ thinnest, double(size.x()), double(size.y()) });
    }
    const double per_copy = lattice.det / double(pattern.members.size());
    const Vec2d  bed_size = poses.bed.size().cast<double>();
    QuickCount   out;
    for (const Vec2d &o : offsets) {
        // The box of the copies: of their positions, grown by their hulls.
        BoundingBoxf extent;
        size_t       count = 0;
        for (const Placed &m : pattern.members) {
            BoundingBoxf points;
            count += lattice_points(poses.regions[m.pose], poses.obstacles[m.pose], lattice, o + m.at, nullptr, &points, max_count - count);
            if (count >= max_count)
                return { max_count, double(max_count) }; // as many as wanted
            if (points.defined) {
                const BoundingBox hull = poses.shapes[m.pose].hull.bounding_box();
                extent.merge(points.min + hull.min.cast<double>());
                extent.merge(points.max + hull.max.cast<double>());
            }
        }
        double strips = 0.;
        if (extent.defined) {
            const Vec2d low = extent.min - poses.bed.min.cast<double>(), high = poses.bed.max.cast<double>() - extent.max;
            for (const double across : { low.x(), high.x() })
                strips += across >= thinnest ? across * bed_size.y() : 0.;
            for (const double across : { low.y(), high.y() })
                strips += across >= thinnest ? across * bed_size.x() : 0.;
        }
        out.count    = std::max(out.count, count);
        out.estimate = std::max(out.estimate, double(count) + 0.7 * strips / per_copy);
    }
    return out;
}

// Drops the offsets placing the lattice where an earlier one does: a lattice vector from it.
void drop_equivalent(const Lattice &lattice, std::vector<Vec2d> &offsets)
{
    const double det = lattice.u.x() * lattice.v.y() - lattice.u.y() * lattice.v.x();
    if (offsets.empty() || det == 0.)
        return;
    // Where an offset falls in the lattice's cell, to a millionth of it.
    const double  cells  = 1e6;
    const Vec2d   origin = offsets.front();
    const auto    in_cell = [cells](double t) { return uint64_t(std::llround((t - std::floor(t)) * cells)) % uint64_t(cells); };
    std::unordered_set<uint64_t> seen;
    size_t                       kept = 0;
    for (const Vec2d &o : offsets) {
        const Vec2d  d = o - origin;
        const double a = (d.x() * lattice.v.y() - d.y() * lattice.v.x()) / det;
        const double b = (lattice.u.x() * d.y() - lattice.u.y() * d.x()) / det;
        if (seen.insert(in_cell(a) * uint64_t(cells) + in_cell(b)).second)
            offsets[kept++] = o;
    }
    offsets.resize(kept);
}

// The pattern's best offset on the bed, and up to `max_count` of its copies there, the lowest. The
// best has a copy on a region's lowest edge and one on a region's leftmost, so those offsets are
// tried, with a grid of others for obstacles and odd beds.
std::vector<Placed> best_pattern_points(const Poses &poses, const Pattern &pattern, size_t max_count)
{
    const Lattice     &lattice = pattern.lattice;
    std::vector<Vec2d> offsets;
    for (const Placed &low : pattern.members)
        for (const Placed &left : pattern.members) {
            const BoundingBox a = poses.regions[low.pose].bounding_box(), b = poses.regions[left.pose].bounding_box();
            // `low` at height a.min.y; `left` at a lattice vector d from it, at b.min.x, both in their boxes.
            const double y  = double(a.min.y()) - low.at.y();
            const double rows = std::ceil(double(b.size().x() + b.size().y() + a.size().x()) / std::min(lattice.u.norm(), lattice.v.norm())) + 2.;
            for (int j = -int(rows); j <= int(rows); ++j)
                for (int i = -int(rows); i <= int(rows); ++i) {
                    const Vec2d  d = double(i) * lattice.u + double(j) * lattice.v;
                    const double left_y = y + left.at.y() + d.y();
                    const double x      = double(b.min.x()) - left.at.x() - d.x();
                    const double low_x  = x + low.at.x();
                    if (left_y >= double(b.min.y()) && left_y <= double(b.max.y()) && low_x >= double(a.min.x()) && low_x <= double(a.max.x()))
                        offsets.emplace_back(x, y);
                }
        }
    append_corner_offsets(poses, pattern, offsets);
    const Vec2d base = poses.regions[pattern.members.front().pose].bounding_box().min.cast<double>();
    const int   grid = 16;
    for (int a = 0; a < grid; ++a)
        for (int b = 0; b < grid; ++b)
            offsets.push_back(base + (double(a) / grid) * lattice.u + (double(b) / grid) * lattice.v);
    drop_equivalent(lattice, offsets);

    size_t best = 0;
    Vec2d  best_offset = base;
    for (const Vec2d &o : offsets)
        if (const size_t count = pattern_points(poses, pattern, o, nullptr, max_count); count > best) {
            best        = count;
            best_offset = o;
            if (best >= max_count)
                break;
        }
    std::vector<Placed> out;
    pattern_points(poses, pattern, best_offset, &out);
    if (out.size() > max_count) {
        std::sort(out.begin(), out.end(), [](const Placed &a, const Placed &b) {
            return a.at.y() != b.at.y() ? a.at.y() < b.at.y() : a.at.x() < b.at.x();
        });
        out.resize(max_count);
    }
    return out;
}

// Adds copies where they still fit, in the given poses: on rows a little apart, bottom up, each
// as far left as it fits, the pose leftmost first.
void fill_gaps(const Poses &poses, const std::vector<int> &allowed, std::vector<Placed> &placed, size_t max_count)
{
    if (placed.size() >= max_count || allowed.empty())
        return;
    double reach = 0.; // the farthest two copies collide at
    for (const NoFit &nofit : poses.relative)
        reach = std::max(reach, nofit.radius);
    BoundingBox box;
    for (int pose : allowed)
        if (poses.regions[pose].size() >= 3)
            box.merge(poses.regions[pose].bounding_box());
    if (!box.defined || reach <= 0.)
        return;
    // Copies by band of rows as high as the reach: only those in the three bands about a row can
    // collide with a copy on it.
    const double y0   = double(box.min.y()) - reach;
    const auto   band = [&](double y) { return size_t(std::max(0., std::floor((y - y0) / reach))); };
    std::vector<std::vector<uint32_t>> bands(band(double(box.max.y()) + reach) + 2);
    const auto add = [&](const Placed &copy) {
        bands[std::min(band(copy.at.y()), bands.size() - 1)].push_back(uint32_t(placed.size()));
        placed.push_back(copy);
    };
    {
        std::vector<Placed> initial;
        initial.swap(placed);
        for (const Placed &copy : initial)
            add(copy);
    }

    std::vector<std::pair<double, double>> spans;
    std::vector<double>                    xs;
    const double eps  = 10.;
    const double step = scaled<double>(0.5);
    for (double y = double(box.min.y()); y <= double(box.max.y()); y += step) {
        const size_t row_band = band(y);
        for (;;) {
            double best_x = std::numeric_limits<double>::max();
            int    best_pose = -1;
            for (int pose : allowed) {
                double s0, s1;
                if (poses.regions[pose].size() < 3 || !clip_line(poses.regions[pose], Vec2d(0., y), Vec2d(1., 0.), s0, s1) || s0 >= best_x)
                    continue;
                spans.clear();
                poses.obstacles[pose].row_spans(y, 0., spans, xs);
                for (size_t b = row_band > 0 ? row_band - 1 : 0; b <= std::min(row_band + 1, bands.size() - 1); ++b)
                    for (uint32_t i : bands[b]) {
                        const Placed &other  = placed[i];
                        const NoFit  &nofit  = poses.between(other.pose, pose);
                        if (std::abs(y - other.at.y()) <= nofit.radius)
                            nofit.locator.row_spans(y - other.at.y(), other.at.x(), spans, xs);
                    }
                // The leftmost point of [s0, s1] in no span.
                std::sort(spans.begin(), spans.end());
                double x = s0;
                for (const auto &[from, to] : spans) {
                    if (from > x)
                        break;
                    x = std::max(x, to + eps);
                }
                if (x <= s1 && x < best_x) {
                    best_x    = x;
                    best_pose = pose;
                }
            }
            if (best_pose < 0)
                break;
            add({ Vec2d(best_x, y), best_pose });
            if (placed.size() >= max_count)
                return;
        }
    }
}

// Fills the plate with copies: in the lattice patterns that hold the most, the leftover gaps
// filled, or placed one by one bottom up; the most copies win. Empty when the part has no outline
// or the bed isn't convex.
std::vector<Placed> fill_points(const FillRequest &request, const FootprintLookup &lookup, size_t max_count)
{
    Trace              trace;
    const coord_t      inflation = footprint_inflation(request.params.min_obj_distance);
    const CopyOutlines outlines  = copy_outlines(*lookup.profile, request.prototype.rotation - lookup.rotation, request.layer_aware,
                                                 request.prototype.z_clearance, request.prototype.bands.empty() ? 1 : 6);
    if (outlines.all.empty())
        return {};
    const Shape shape = coarse_shape(outlines, inflation);
    if (shape.all.empty() || shape.hull.size() < 3)
        return {};

    // Fixed items and excluded areas, as outlines grown by their inflation: where they keep a copy out.
    Polygons fixed;
    for (const ArrangePolygon &ap : request.fixed) {
        if (ap.bed_idx != 0 || !arrangement::items_may_collide(request.prototype, ap))
            continue;
        const FootprintLookup other = ap.has_footprint ? request.footprint_of(ap.footprint_id) : FootprintLookup{};
        ExPolygons            outline;
        if (other.profile != nullptr) {
            outline = other.profile->shadow;
            for (ExPolygon &e : outline) {
                e.rotate(ap.rotation - other.rotation);
                e.translate(ap.translation);
            }
        } else
            outline = { ap.transformed_poly() };
        append(fixed, coarse_contours(offset_ex(outline, float(std::max<coord_t>(ap.inflation, 0))), scaled<coord_t>(0.05)));
    }
    for (const ArrangePolygon &ex : request.params.excluded_regions)
        append(fixed, coarse_contours(offset_ex(ex.transformed_poly(), float(std::max<coord_t>(ex.inflation, 0))), scaled<coord_t>(0.05)));
    trace("outlines");
    const Poses poses = make_poses(shape, request.bed, fixed, inflation, request.params.allow_rotations);
    trace("poses", poses.used.size());
    if (poses.regions[0].size() < 3 || poses.relative[0].polygons.empty() || !poses.relative[0].locator.inside(Vec2d::Zero()))
        return {};

    // Lattice patterns: of single copies, in pose 0 or turned a quarter, and of a copy and one
    // turned half way round, in pose 0 or turned a quarter.
    std::vector<Pattern> patterns;
    const auto add_pattern = [&](const Pattern &pattern) {
        patterns.push_back(pattern);
        if (poses.uses(1))
            patterns.push_back(turned(pattern, 1));
    };
    for (const Lattice &lattice : find_lattices(PatternNoFit{ &poses.relative[0] }, 400))
        add_pattern({ lattice, { { Vec2d::Zero(), 0 } } });
    trace("lattices", patterns.size());
    if (poses.uses(2)) {
        const std::vector<Vec2d>          offsets = pair_offsets(poses, 16);
        std::vector<std::vector<Lattice>> found(offsets.size());
        tbb::parallel_for(tbb::blocked_range<size_t>(0, offsets.size(), 1), [&](const tbb::blocked_range<size_t> &range) {
            for (size_t k = range.begin(); k < range.end(); ++k)
                found[k] = find_lattices(PatternNoFit{ &poses.relative[0], &poses.relative[2], offsets[k] }, 60);
        });
        for (size_t k = 0; k < offsets.size(); ++k)
            for (const Lattice &lattice : found[k])
                add_pattern({ lattice, { { Vec2d::Zero(), 0 }, { offsets[k], 2 } } });
        trace("pair lattices", patterns.size());
    }
    // Only those near the densest, by area per copy.
    const auto per_copy = [](const Pattern &p) { return p.lattice.det / double(p.members.size()); };
    std::stable_sort(patterns.begin(), patterns.end(), [&](const Pattern &a, const Pattern &b) { return per_copy(a) < per_copy(b); });
    while (!patterns.empty() && per_copy(patterns.back()) > 1.3 * per_copy(patterns.front()))
        patterns.pop_back();

    // The patterns holding the most at a few offsets, placed at their best offsets.
    std::vector<QuickCount> quick(patterns.size());
    tbb::parallel_for(tbb::blocked_range<size_t>(0, patterns.size()), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t k = range.begin(); k < range.end(); ++k)
            quick[k] = quick_count(poses, patterns[k], max_count);
    });
    // The most copies, those along the bed's axes first of as many: they leave the room they
    // don't use in strips. And those leaving the strips that may take the most.
    std::vector<size_t> order(patterns.size());
    std::iota(order.begin(), order.end(), size_t(0));
    std::vector<char> along(patterns.size());
    for (size_t k = 0; k < patterns.size(); ++k)
        along[k] = axis_aligned(patterns[k].lattice);
    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
        return quick[a].count != quick[b].count ? quick[a].count > quick[b].count : along[a] > along[b];
    });
    const size_t shortlist = 48, by_strips = 16;
    if (order.size() > shortlist) {
        std::vector<size_t> kept(order.begin(), order.begin() + shortlist);
        std::vector<size_t> rest(order.begin() + shortlist, order.end());
        const size_t        least = quick[kept.back()].count;
        std::stable_sort(rest.begin(), rest.end(), [&](size_t a, size_t b) { return quick[a].estimate > quick[b].estimate; });
        for (size_t i = 0; i < std::min(rest.size(), by_strips) && quick[rest[i]].estimate > double(least); ++i)
            kept.push_back(rest[i]);
        order = std::move(kept);
    }
    std::vector<std::vector<Placed>> fills(order.size());
    tbb::parallel_for(tbb::blocked_range<size_t>(0, order.size(), 1), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t k = range.begin(); k < range.end(); ++k) {
            fills[k] = best_pattern_points(poses, patterns[order[k]], max_count);
        }
    });
    std::stable_sort(fills.begin(), fills.end(), [](const auto &a, const auto &b) { return a.size() > b.size(); });
    trace("bed fit", fills.empty() ? 0 : fills.front().size());

    // Candidates: those lattice fills, their gaps filled in any pose; and copies placed one by one,
    // which can beat a lattice on a bed that is small for it: in the prototype's pose, or a quarter
    // turn from it, then in any pose where they still fit, or in any pose from the start.
    struct Candidate
    {
        std::vector<Placed>           placed;
        std::vector<std::vector<int>> passes; // poses allowed in each pass of fill_gaps()
    };
    std::vector<Candidate> candidates;
    for (size_t k = 0; k < fills.size(); ++k)
        candidates.push_back({ std::move(fills[k]), { poses.used } });
    candidates.push_back({ {}, { { 0 }, poses.used } });
    if (poses.uses(1))
        candidates.push_back({ {}, { { 1 }, poses.used } });
    if (poses.used.size() > 1)
        candidates.push_back({ {}, { poses.used } });
    tbb::parallel_for(tbb::blocked_range<size_t>(0, candidates.size(), 1), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t k = range.begin(); k < range.end(); ++k)
            for (const std::vector<int> &allowed : candidates[k].passes)
                fill_gaps(poses, allowed, candidates[k].placed, max_count);
    });
    // The most copies; of as many, the first: lattices before copies placed one by one.
    std::vector<Placed> best;
    for (Candidate &candidate : candidates)
        if (candidate.placed.size() > best.size())
            best = std::move(candidate.placed);
    trace("gaps", best.size());
    return best;
}

// Fill Bed as before: as many copies as the footprint's area allows, placed by the raster nester.
ArrangePolygons raster_fill(const FillRequest &request, const FootprintProfile *profile)
{
    ArrangePolygons items = request.instances;
    items.insert(items.begin(), request.prototype);
    if (profile != nullptr) {
        const double part_area  = area(offset_ex(profile->shadow, float(request.params.min_obj_distance / 2)));
        double       fixed_area = 0.;
        for (const ArrangePolygon &ap : request.fixed)
            fixed_area += ap.bed_idx == 0 ? ap.poly.area() : 0.;
        const size_t   wanted = part_area > 0. ? size_t(std::max(0., (request.bed.area() - fixed_area) / part_area)) : 0;
        ArrangePolygon copy   = request.prototype;
        copy.priority         = 0;
        const size_t   target = std::min(items.size() + wanted, request.max_copies);
        while (items.size() < target)
            items.push_back(copy);
    }
    for (ArrangePolygon &ap : items)
        ap.inflation = footprint_inflation(request.params.min_obj_distance);
    raster_arrange(items, request.fixed, request.bed, request.params, request.footprint_of, request.options);
    return items;
}

} // namespace

ArrangePolygons fill_bed(const FillRequest &request)
{
    const FootprintLookup lookup = request.footprint_of(request.prototype.footprint_id);
    if (lookup.profile == nullptr || !request.prototype.has_footprint)
        return raster_fill(request, nullptr);
    // Lattices repeat one footprint; instances printing otherwise, turned for one, are nested.
    const auto alike = [&request](const ArrangePolygon &ap) {
        return ap.has_footprint && ap.footprint_id == request.prototype.footprint_id && ap.rotation == request.prototype.rotation;
    };
    if (!std::all_of(request.instances.begin(), request.instances.end(), alike))
        return raster_fill(request, lookup.profile);
    const size_t        existing = 1 + request.instances.size();
    std::vector<Placed> points   = fill_points(request, lookup, std::max(request.max_copies, existing));
    if (points.size() < existing)
        return raster_fill(request, lookup.profile);

    ArrangePolygons items = request.instances;
    items.insert(items.begin(), request.prototype);
    ArrangePolygon copy = request.prototype;
    copy.priority       = 0;
    items.resize(points.size(), copy);
    for (size_t i = 0; i < items.size(); ++i) {
        items[i].translation = Point(points[i].at);
        // Quarter turns from the prototype, only where rotations are allowed.
        items[i].rotation    = request.prototype.rotation + points[i].pose * (PI / 2.);
        items[i].bed_idx     = 0;
        items[i].inflation   = footprint_inflation(request.params.min_obj_distance);
    }
    return items;
}

} // namespace Slic3r::footprint
