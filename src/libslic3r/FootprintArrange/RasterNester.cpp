// FORK: backend B of footprint arrange (docs/fork/footprint-arrange-design.md, section 6.4). The
// raster nester of Bambu Studio pull request #13037 by Gordonynh
// (https://github.com/bambulab/BambuStudio/pull/13037): its bit-grid kernel and search kept, its
// interface reworked for footprint profiles, with height slabs and support merge classes added.

#include "RasterNester.hpp"

#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include "libslic3r/Print.hpp"

#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <boost/log/trivial.hpp>

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <tuple>
#include <utility>
#include <vector>
#ifdef _MSC_VER
#include <intrin.h>
#endif

namespace Slic3r::footprint {

namespace {

using arrangement::ArrangeParams;
using arrangement::ArrangePolygon;
using arrangement::ArrangePolygons;

using Word = uint64_t;
constexpr Word ALL_ONES = ~Word(0);


struct Span { int a; int len; };              // [a, a + len) in cells
using Rows = std::vector<std::vector<Span>>;  // spans per raster row

// ----------------------------------------------------------------------------------------------
// Bit helpers. Bit x of a row lives in word x / 64, bit x % 64. Reading past the end of a row
// yields ones (= blocked), so the outside of the bed is always an obstacle.
// ----------------------------------------------------------------------------------------------

// dst[x] |= src[x + k] for all x.
inline void shr_or(Word *dst, const Word *src, int nw, int k)
{
    const int q = k >> 6, r = k & 63;
    if (r == 0) {
        for (int w = 0; w < nw; ++w)
            dst[w] |= (w + q < nw) ? src[w + q] : ALL_ONES;
    } else {
        for (int w = 0; w < nw; ++w) {
            const Word lo = (w + q < nw) ? src[w + q] : ALL_ONES;
            const Word hi = (w + q + 1 < nw) ? src[w + q + 1] : ALL_ONES;
            dst[w] |= (lo >> r) | (hi << (64 - r));
        }
    }
}

inline void set_bits(Word *row, int x0, int len)
{
    int x1 = x0 + len; // exclusive
    while (x0 < x1) {
        const int w = x0 >> 6, b = x0 & 63;
        const int n = std::min(64 - b, x1 - x0);
        const Word m = (n == 64) ? ALL_ONES : (((Word(1) << n) - 1) << b);
        row[w] |= m;
        x0 += n;
    }
}

inline void clear_bits(Word *row, int x0, int len)
{
    int x1 = x0 + len;
    while (x0 < x1) {
        const int w = x0 >> 6, b = x0 & 63;
        const int n = std::min(64 - b, x1 - x0);
        const Word m = (n == 64) ? ALL_ONES : (((Word(1) << n) - 1) << b);
        row[w] &= ~m;
        x0 += n;
    }
}

// Index of the lowest / highest set bit of a non-zero word.
inline int ctz64(Word v)
{
#ifdef _MSC_VER
    unsigned long i;
    _BitScanForward64(&i, v);
    return int(i);
#else
    return __builtin_ctzll(v);
#endif
}
inline int msb64(Word v)
{
#ifdef _MSC_VER
    unsigned long i;
    _BitScanReverse64(&i, v);
    return int(i);
#else
    return 63 - __builtin_clzll(v);
#endif
}

inline int floor_log2(int v)
{
    int k = 0;
    while ((2 << k) <= v) ++k;
    return k;
}

// Lowest zero bit in [0, xmax], -1 if none.
inline int lowest_zero(const Word *row, int xmax)
{
    for (int w = 0; (w << 6) <= xmax; ++w) {
        Word z = ~row[w];
        if (z) {
            const int x = (w << 6) + ctz64(z);
            return x <= xmax ? x : -1;
        }
    }
    return -1;
}

// Highest zero bit in [0, xmax], -1 if none.
inline int highest_zero(const Word *row, int xmax)
{
    for (int w = xmax >> 6; w >= 0; --w) {
        Word z = ~row[w];
        if (w == (xmax >> 6)) {
            const int b = xmax & 63;
            if (b < 63) z &= (Word(1) << (b + 1)) - 1;
        }
        if (z) return (w << 6) + msb64(z);
    }
    return -1;
}

// ----------------------------------------------------------------------------------------------
// Scanline rasterization: a cell is set when its center lies inside the shape (even-odd rule over
// all contours and holes). Shapes are pre-inflated by half of the cell diagonal, therefore every
// cell touched by the original shape gets set (conservative rasterization).
// ----------------------------------------------------------------------------------------------
struct Edge { double x0, y0, x1, y1; };

void collect_edges(const ExPolygons &shape, std::vector<Edge> &edges)
{
    auto add = [&edges](const Polygon &p) {
        const size_t n = p.points.size();
        for (size_t i = 0; i < n; ++i) {
            const Point &a = p.points[i];
            const Point &b = p.points[(i + 1) % n];
            if (a.y() != b.y()) edges.push_back({double(a.x()), double(a.y()), double(b.x()), double(b.y())});
        }
    };
    for (const ExPolygon &ex : shape) {
        add(ex.contour);
        for (const Polygon &h : ex.holes) add(h);
    }
}

Rows scanline(const ExPolygons &shape, double minx, double miny, double s, int w, int h)
{
    std::vector<Edge> edges;
    collect_edges(shape, edges);
    // Bucket edges by the rows they span so every row only looks at relevant edges.
    std::vector<std::vector<int>> bucket(std::max(h, 0));
    for (int e = 0; e < int(edges.size()); ++e) {
        const double ylo = std::min(edges[e].y0, edges[e].y1), yhi = std::max(edges[e].y0, edges[e].y1);
        int i0 = std::max(0, int(std::floor((ylo - miny) / s - 0.5)));
        int i1 = std::min(h - 1, int(std::ceil((yhi - miny) / s - 0.5)));
        for (int i = i0; i <= i1; ++i) bucket[i].push_back(e);
    }
    Rows rows(std::max(h, 0));
    std::vector<double> xs;
    for (int i = 0; i < h; ++i) {
        const double yc = miny + (i + 0.5) * s;
        xs.clear();
        for (int e : bucket[i]) {
            const Edge &E = edges[e];
            if ((E.y0 <= yc) != (E.y1 <= yc))
                xs.push_back(E.x0 + (yc - E.y0) * (E.x1 - E.x0) / (E.y1 - E.y0));
        }
        std::sort(xs.begin(), xs.end());
        auto &row = rows[i];
        for (size_t k = 0; k + 1 < xs.size(); k += 2) {
            int j0 = int(std::ceil((xs[k] - minx) / s - 0.5));
            int j1 = int(std::floor((xs[k + 1] - minx) / s - 0.5));
            j0 = std::max(j0, 0);
            j1 = std::min(j1, w - 1);
            if (j0 > j1) continue;
            if (!row.empty() && row.back().a + row.back().len >= j0)
                row.back().len = std::max(row.back().len, j1 + 1 - row.back().a);
            else
                row.push_back({j0, j1 - j0 + 1});
        }
    }
    return rows;
}

// ----------------------------------------------------------------------------------------------
// Occupancy grid with dilation levels: level k row y has bit x set when any of the cells
// x .. x + 2^k - 1 of row y is occupied. With these, "is the span [x + a, x + a + L) free"
// for all x at once costs two shifted ORs per word.
// ----------------------------------------------------------------------------------------------
struct Occupancy {
    int H = 0, nw = 0, K = 0;
    std::vector<Word> lv; // (K + 1) * H * nw

    Word       *row(int k, int y)       { return &lv[(size_t(k) * H + y) * nw]; }
    const Word *row(int k, int y) const { return &lv[(size_t(k) * H + y) * nw]; }

    void init(int H_, int nw_, int K_)
    {
        H = H_; nw = nw_; K = K_;
        lv.assign(size_t(K + 1) * H * nw, ALL_ONES);
    }
    void rebuild_row(int y)
    {
        for (int k = 1; k <= K; ++k) {
            Word *dst = row(k, y);
            const Word *src = row(k - 1, y);
            std::copy(src, src + nw, dst);
            shr_or(dst, src, nw, 1 << (k - 1));
        }
    }
    void rebuild() { for (int y = 0; y < H; ++y) rebuild_row(y); }

    // OR spans placed at (X, Y) into the grid (clipped) and refresh the dilation levels.
    void stamp(const Rows &rows, int X, int Y, int W)
    {
        for (int i = 0; i < int(rows.size()); ++i) {
            const int y = Y + i;
            if (y < 0 || y >= H || rows[i].empty()) continue;
            Word *r = row(0, y);
            for (const Span &sp : rows[i]) {
                int x0 = std::max(0, X + sp.a), x1 = std::min(W, X + sp.a + sp.len);
                if (x0 < x1) set_bits(r, x0, x1 - x0);
            }
            rebuild_row(y);
        }
    }
};

bool same_rows(const Rows &a, const Rows &b)
{
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        if (a[i].size() != b[i].size()) return false;
        for (size_t j = 0; j < a[i].size(); ++j)
            if (a[i][j].a != b[i][j].a || a[i][j].len != b[i][j].len) return false;
    }
    return true;
}

// ----------------------------------------------------------------------------------------------
// Height slabs and merge classes (FORK). Heights are cut into slabs, and every slab has 1 + C grids:
// kind 0 holds everything printed in it ("any"), kind 1 + m everything but the outlines of merge
// class m ("blocked for m"). A class is support base that the merge pass prints once, or brims that
// Orca prints once where they overlap. A hard outline tests "any" and is stamped into all of the
// slab's grids; an outline of class m tests "blocked for m" and is stamped into "any" and the other
// classes' grids. Two parts of different items then never share a cell of a slab unless both are of
// one class.
// ----------------------------------------------------------------------------------------------

using Grids = std::vector<Occupancy>;

struct Part
{
    int  grid = 0;
    Rows rows;
};

// An item at one angle: what must be free where it lands, and what it occupies there. All parts
// share the raster's origin and size.
struct Raster
{
    double            angle = 0.; // absolute rotation applied to the item's outlines
    int               tier  = 0;  // lower tiers are preferred, higher ones only used if nothing else fits
    int               w = 0, h = 0;
    double            minx = 0., miny = 0.; // item-frame (rotated) coordinate of the raster origin
    std::vector<Part> tests;
    std::vector<Part> stamps;
    size_t            cells = 0;
};

// An item's outlines in one slab, in the item's frame: soft ones of its merge class, brims of its
// brim class, and the hard rest.
struct SlabShape
{
    ExPolygons hard;
    ExPolygons soft;
    ExPolygons brim;
};

struct ItemData
{
    int                    idx = -1;      // index into the input vector
    std::vector<SlabShape> slabs;         // per slab
    int                    merge_class = -1;
    int                    brim_class  = -1;
    ExPolygons             shadow;        // everything at every height, for sizes and angles
    double                 area = 0.;     // area of the part's body, scaled^2
    double                 inflation = 0.;
    std::vector<Raster>    rasters;
    std::vector<Raster>    boxes;         // the rasters' bounding rectangles
    bool                   fits_empty = false;
    int                    fit_count  = 0;
    int                    max_dim    = 0;
    int                    bbox_cells = 0;
};

ExPolygons rotated(ExPolygons shape, double angle)
{
    if (angle != 0.)
        for (ExPolygon &e : shape)
            e.rotate(angle);
    return shape;
}

ExPolygons translated(ExPolygons shape, const Point &offset)
{
    for (ExPolygon &e : shape)
        e.translate(offset);
    return shape;
}

// Rotation which turns the minimum area bounding box of the convex hull axis aligned. Also reports
// the box size after that rotation.
double min_area_box_angle(const ExPolygons &shape, double &bw, double &bh)
{
    Points pts;
    for (const ExPolygon &e : shape)
        append(pts, e.contour.points);
    const Polygon hull = Geometry::convex_hull(pts);
    double best = 0., best_area = std::numeric_limits<double>::max();
    bw = bh = 0.;
    const size_t n = hull.points.size();
    for (size_t i = 0; i < n; ++i) {
        const Point &a = hull.points[i], &b = hull.points[(i + 1) % n];
        const double ang = std::atan2(double(b.y() - a.y()), double(b.x() - a.x()));
        const double c = std::cos(-ang), sn = std::sin(-ang);
        double x0 = 1e300, x1 = -1e300, y0 = 1e300, y1 = -1e300;
        for (const Point &p : hull.points) {
            const double x = c * p.x() - sn * p.y(), y = sn * p.x() + c * p.y();
            x0 = std::min(x0, x); x1 = std::max(x1, x); y0 = std::min(y0, y); y1 = std::max(y1, y);
        }
        const double area = (x1 - x0) * (y1 - y0);
        if (area < best_area) { best_area = area; best = -ang; bw = x1 - x0; bh = y1 - y0; }
    }
    return best;
}

// Corner gravities 1..8: c = g - 1; bit 0: right side, bit 1: top side, bit 2: X is the primary axis.
enum Gravity : int { G_CENTER = 0, G_CORNER_FIRST = 1, G_COUNT = 9 };

struct Placement { int item; int raster; int X; int Y; };

struct Strategy
{
    std::vector<int> order; // indices into items
    int              gravity = G_CENTER;
    // Place the bounding rectangles instead of the real shapes. Greedy placement of round or
    // irregular parts tends to drop parts into the valleys between their neighbours, which can
    // leave less room than a plain grid; packing the boxes yields such grids.
    bool             boxes = false;
    // Treat all rotations of tier 1 like the original orientation.
    bool             any_angle = false;
};

struct BinResult
{
    std::vector<Placement> placed;
    double                 area = 0.;
    long long              pile_area = 0; // bbox of the pile in cells^2
    double                 tour = 0.;     // nearest neighbour tour through the objects, cells
    int                    strategy = -1;
};

// The merge class of items whose soft outlines may overlap: the same signature, raft top and support
// layers, so arrangement::support_layers_match() holds for any two of their bands.
using ClassKey = std::tuple<uint64_t, coord_t, std::vector<std::pair<coord_t, coord_t>>>;

class Nester
{
public:
    Nester(ArrangePolygons &items, const ArrangePolygons &excludes, const Polygon &bed, const ArrangeParams &params,
           const FootprintOf &footprint_of, const RasterOptions &options)
        : m_items(items), m_excludes(excludes), m_bed(bed), m_params(params), m_footprint_of(footprint_of), m_options(options)
    {}

    void run();

private:
    ArrangePolygons       &m_items;
    const ArrangePolygons &m_excludes;
    Polygon                m_bed;
    const ArrangeParams   &m_params;
    const FootprintOf     &m_footprint_of;
    const RasterOptions   &m_options;

    double m_s = 0., m_ox = 0., m_oy = 0., m_halfdiag = 0.;
    int    m_W = 0, m_H = 0, m_nw = 0, m_K = 0;
    Occupancy m_bed_occ; // bed outline and global excluded regions
    std::vector<ItemData> m_data;

    coord_t                                   m_clearance = 0;
    std::vector<std::pair<coord_t, coord_t>>  m_slabs;   // [z_lo, z_hi) of every slab, bottom up
    std::map<ClassKey, int>                   m_classes;

    bool stopped() const { return m_params.stopcondition && m_params.stopcondition(); }

    size_t num_classes() const { return m_classes.size(); }
    int    grid(size_t slab, int kind) const { return int(slab * (1 + num_classes()) + size_t(kind)); }
    size_t num_grids() const { return m_slabs.size() * (1 + num_classes()); }

    void   setup_grid();
    void   setup_layers();
    int    merge_class(const ArrangePolygon &ap) const;
    int    brim_class(const ArrangePolygon &ap) const;
    void   item_shapes(const ArrangePolygon &ap, ItemData &d) const;
    void   stamp_shape(Occupancy &occ, const ExPolygons &shape, double grow) const;
    void   stamp_item(Grids &grids, const ItemData &d, double rotation, const Point &translation) const;
    Raster make_raster(const ItemData &d, double angle, int tier) const;
    void   prepare_items();
    bool   fits(const Grids &grids, const Raster &r) const;

    void   bad_row(const Grids &grids, const Raster &r, int y, Word *out, Word *tmp) const;
    bool   find(const Grids &grids, const Raster &r, int gravity, const int pile[4], double tx, double ty,
                int &X, int &Y, double &score) const;

    bool   compatible(const ArrangePolygon &ap, const std::vector<const ArrangePolygon *> &members) const;

    BinResult pack_bin(const Strategy &st, const Grids &hard, const Grids *soft,
                       const std::vector<const ArrangePolygon *> &fixed_members, int sidx) const;
    void   align_pile(BinResult &res, const Grids &hard, const Grids *soft) const;
    const Raster &rasters_of(const Strategy &st, const Placement &p) const;
    std::vector<Strategy> make_strategies(const std::vector<int> &remaining, bool tall_first, bool any_angle) const;

    // A complete assignment of the items to plates.
    struct Plan
    {
        std::vector<std::pair<int, BinResult>> bins; // plate index, placements
        std::vector<int>                       gravity;
        int       unplaced  = 0;
        int       last_bin  = -1;
        double    layers    = 0.; // sum of the plate heights (tallest object of every plate), mm
        long long pile_area = 0;  // sum of the pile bounding boxes, cells^2
        double    tour      = 0.; // sum of the travel tours of the plates, cells
        bool      better_than(const Plan &o) const;
    };
    Plan   pack_all(const std::vector<int> &items, bool tall_first, bool any_angle) const;
    double height_class(int item) const { return std::floor(m_items[m_data[item].idx].height / 2.); }

    double target_x() const { return m_params.align_center.x() * m_W; }
    double target_y() const { return m_params.align_center.y() * m_H; }
};

void Nester::setup_grid()
{
    const BoundingBox bb     = m_bed.bounding_box();
    const double      maxdim = double(std::max(bb.max.x() - bb.min.x(), bb.max.y() - bb.min.y()));
    m_s        = std::clamp(maxdim / double(std::max<size_t>(m_options.cells, 16)), scale_(0.05), scale_(2.0));
    m_halfdiag = m_s * 0.5 * std::sqrt(2.);
    m_ox = double(bb.min.x());
    m_oy = double(bb.min.y());
    m_W  = std::max(1, int(std::ceil(double(bb.max.x() - bb.min.x()) / m_s)));
    m_H  = std::max(1, int(std::ceil(double(bb.max.y() - bb.min.y()) / m_s)));
    m_nw = (m_W + 63) / 64 + 1;
    // Spans longer than the top level are tested in chunks; a few levels keep the grids small.
    m_K  = std::min(floor_log2(m_W), 7);

    // Free cells are those lying completely inside the bed.
    m_bed_occ.init(m_H, m_nw, m_K);
    const ExPolygons inner = offset_ex(ExPolygon(m_bed), float(-m_halfdiag));
    const Rows free_rows = scanline(inner, m_ox, m_oy, m_s, m_W, m_H);
    for (int y = 0; y < m_H; ++y)
        for (const Span &sp : free_rows[y])
            clear_bits(m_bed_occ.row(0, y), sp.a, sp.len);
    for (const ArrangePolygon &ex : m_params.excluded_regions)
        stamp_shape(m_bed_occ, translated(rotated({ ex.poly }, ex.rotation), ex.translation), std::max(double(ex.inflation), 0.));
    m_bed_occ.rebuild();
}

int Nester::merge_class(const ArrangePolygon &ap) const
{
    if (ap.merge_signature == 0 || !ap.support_layers)
        return -1;
    const auto it = m_classes.find(ClassKey{ ap.merge_signature, ap.merge_floor, *ap.support_layers });
    return it == m_classes.end() ? -1 : it->second;
}

// Brim classes are keyed apart from support classes by a floor no support has.
static ClassKey brim_key(const ArrangePolygon &ap) { return ClassKey{ ap.brim_signature, std::numeric_limits<coord_t>::lowest(), {} }; }

int Nester::brim_class(const ArrangePolygon &ap) const
{
    if (ap.brim_signature == 0)
        return -1;
    const auto it = m_classes.find(brim_key(ap));
    return it == m_classes.end() ? -1 : it->second;
}

// Cuts heights into at most `max_slabs` slabs at the edges of the items' bands, each band reaching
// up by the clearance. Two bands then share a slab exactly when they are within the clearance of each
// other. Too many slabs merge with a neighbour, the pair whose merge makes the fewest bands (weighted
// by area) cover more height: a band in part of a merged slab counts in all of it, which can only
// add collisions.
void Nester::setup_layers()
{
    struct Interval { coord_t lo, hi; double weight; };
    std::vector<Interval> intervals;
    std::map<ClassKey, size_t> class_count;
    const auto collect = [&](const ArrangePolygon &ap) {
        m_clearance = std::max(m_clearance, ap.z_clearance);
        if (ap.merge_signature != 0 && ap.support_layers)
            ++class_count[ClassKey{ ap.merge_signature, ap.merge_floor, *ap.support_layers }];
        if (ap.brim_signature != 0)
            ++class_count[brim_key(ap)];
    };
    for (const ArrangePolygon &ap : m_items) collect(ap);
    for (const ArrangePolygon &ap : m_excludes) collect(ap);
    const auto add_bands = [&](const ArrangePolygon &ap) {
        for (const ArrangePolygon::Band &band : ap.bands)
            intervals.push_back({ band.z_lo, band.z_hi + m_clearance, band.hull.area() });
    };
    for (const ArrangePolygon &ap : m_items) add_bands(ap);
    for (const ArrangePolygon &ap : m_excludes) add_bands(ap);

    // Merge classes: only classes with two members can merge anything; the most common ones get
    // grids, up to max_classes.
    std::vector<std::pair<size_t, ClassKey>> by_count;
    for (const auto &[key, count] : class_count)
        if (count >= 2)
            by_count.emplace_back(count, key);
    std::stable_sort(by_count.begin(), by_count.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
    for (size_t i = 0; i < by_count.size() && i < m_options.max_classes; ++i)
        m_classes.emplace(by_count[i].second, int(m_classes.size()));

    std::vector<coord_t> cuts;
    for (const Interval &in : intervals) {
        cuts.push_back(in.lo);
        cuts.push_back(in.hi);
    }
    sort_remove_duplicates(cuts);
    if (cuts.size() < 2) {
        m_slabs = { { std::numeric_limits<coord_t>::lowest(), std::numeric_limits<coord_t>::max() } };
        return;
    }
    for (size_t i = 0; i + 1 < cuts.size(); ++i)
        m_slabs.emplace_back(cuts[i], cuts[i + 1]);
    const auto meets = [](const Interval &in, const std::pair<coord_t, coord_t> &slab) { return in.lo < slab.second && slab.first < in.hi; };
    const auto cost  = [&](size_t i) {
        double c = 0.;
        for (const Interval &in : intervals)
            if (meets(in, m_slabs[i]) != meets(in, m_slabs[i + 1]))
                c += in.weight;
        return c;
    };
    const size_t max_slabs = std::max<size_t>(m_options.max_slabs, 1);
    std::vector<double> costs(m_slabs.size() - 1);
    for (size_t i = 0; i + 1 < m_slabs.size(); ++i)
        costs[i] = cost(i);
    while (m_slabs.size() > max_slabs) {
        const size_t i = size_t(std::min_element(costs.begin(), costs.end()) - costs.begin());
        m_slabs[i].second = m_slabs[i + 1].second;
        m_slabs.erase(m_slabs.begin() + i + 1);
        costs.erase(costs.begin() + i);
        if (i < costs.size())
            costs[i] = cost(i);
        if (i > 0)
            costs[i - 1] = cost(i - 1);
    }
    // Everything below the first cut and above the last belongs to the outer slabs.
    m_slabs.front().first = std::numeric_limits<coord_t>::lowest();
    m_slabs.back().second = std::numeric_limits<coord_t>::max();
}

// An item's outlines per slab, in its own frame: its footprint's bands, or its outline at every height.
void Nester::item_shapes(const ArrangePolygon &ap, ItemData &d) const
{
    d.slabs.assign(m_slabs.size(), {});
    d.merge_class = merge_class(ap);
    d.brim_class  = brim_class(ap);
    const FootprintLookup footprint = ap.has_footprint && m_footprint_of ? m_footprint_of(ap.footprint_id) : FootprintLookup{};
    if (footprint.profile == nullptr || ap.bands.empty()) {
        // Footprints are in the frame they were built at; the item's frame has no rotation.
        d.shadow = footprint.profile != nullptr ? rotated(footprint.profile->shadow, -footprint.rotation) : ExPolygons{ ap.poly };
        for (SlabShape &slab : d.slabs)
            slab.hard = d.shadow;
        d.area = area(d.shadow);
        d.merge_class = -1;
        d.brim_class  = -1;
        return;
    }
    ExPolygons all, body;
    for (const FootprintBand &band : footprint.profile->bands) {
        ExPolygons hard = rotated(band.hard, -footprint.rotation);
        ExPolygons brim = rotated(band.brim, -footprint.rotation);
        ExPolygons soft = rotated(band.soft, -footprint.rotation);
        append(body, rotated(band.hard, -footprint.rotation));
        // Below the raft top nothing merges, so there soft outlines are hard.
        const bool    merges = d.merge_class >= 0 && band.z_lo >= footprint.profile->merge_floor;
        const coord_t top    = band.z_hi + m_clearance;
        for (size_t s = 0; s < m_slabs.size(); ++s) {
            if (!(band.z_lo < m_slabs[s].second && m_slabs[s].first < top))
                continue;
            append(d.slabs[s].hard, hard);
            append(merges ? d.slabs[s].soft : d.slabs[s].hard, soft);
            append(d.brim_class >= 0 ? d.slabs[s].brim : d.slabs[s].hard, brim);
        }
        append(all, std::move(hard));
        append(all, std::move(brim));
        append(all, std::move(soft));
    }
    for (SlabShape &slab : d.slabs) {
        slab.hard = union_ex(slab.hard);
        slab.soft = union_ex(slab.soft);
        slab.brim = union_ex(slab.brim);
    }
    d.shadow = union_ex(all);
    d.area   = area(union_ex(body));
}

void Nester::stamp_shape(Occupancy &occ, const ExPolygons &shape, double grow) const
{
    const ExPolygons infl = offset_ex(shape, float(grow + m_halfdiag));
    if (infl.empty())
        return;
    const BoundingBox bb = get_extents(infl);
    const int j0 = std::max(0, int(std::floor((bb.min.x() - m_ox) / m_s)) - 1);
    const int i0 = std::max(0, int(std::floor((bb.min.y() - m_oy) / m_s)) - 1);
    const int j1 = std::min(m_W - 1, int(std::ceil((bb.max.x() - m_ox) / m_s)) + 1);
    const int i1 = std::min(m_H - 1, int(std::ceil((bb.max.y() - m_oy) / m_s)) + 1);
    if (j0 > j1 || i0 > i1)
        return;
    const Rows rows = scanline(infl, m_ox + j0 * m_s, m_oy + i0 * m_s, m_s, j1 - j0 + 1, i1 - i0 + 1);
    for (int i = 0; i < int(rows.size()); ++i)
        for (const Span &sp : rows[i])
            set_bits(occ.row(0, i0 + i), j0 + sp.a, sp.len);
}

// Stamps a fixed item into every grid its outlines occupy. The dilation levels are left stale.
void Nester::stamp_item(Grids &grids, const ItemData &d, double rotation, const Point &translation) const
{
    const size_t classes = num_classes();
    for (size_t s = 0; s < m_slabs.size(); ++s) {
        const ExPolygons hard = translated(rotated(d.slabs[s].hard, rotation), translation);
        const ExPolygons soft = translated(rotated(d.slabs[s].soft, rotation), translation);
        const ExPolygons brim = translated(rotated(d.slabs[s].brim, rotation), translation);
        for (int kind = 0; kind <= int(classes); ++kind) {
            stamp_shape(grids[grid(s, kind)], hard, d.inflation);
            if (kind != d.merge_class + 1)
                stamp_shape(grids[grid(s, kind)], soft, d.inflation);
            if (kind != d.brim_class + 1)
                stamp_shape(grids[grid(s, kind)], brim, d.inflation);
        }
    }
}

Raster Nester::make_raster(const ItemData &d, double angle, int tier) const
{
    Raster r;
    r.angle = angle;
    r.tier  = tier;
    const float  grow    = float(d.inflation + m_halfdiag);
    const size_t classes = num_classes();
    std::vector<ExPolygons> hard(m_slabs.size()), soft(m_slabs.size()), brim(m_slabs.size());
    BoundingBox bb;
    for (size_t s = 0; s < m_slabs.size(); ++s) {
        hard[s] = offset_ex(rotated(d.slabs[s].hard, angle), grow);
        soft[s] = offset_ex(rotated(d.slabs[s].soft, angle), grow);
        brim[s] = offset_ex(rotated(d.slabs[s].brim, angle), grow);
        if (!hard[s].empty()) bb.merge(get_extents(hard[s]));
        if (!soft[s].empty()) bb.merge(get_extents(soft[s]));
        if (!brim[s].empty()) bb.merge(get_extents(brim[s]));
    }
    if (!bb.defined)
        return r;
    const int w = int(std::ceil((bb.max.x() - bb.min.x()) / m_s)) + 1;
    const int h = int(std::ceil((bb.max.y() - bb.min.y()) / m_s)) + 1;

    // Rows of every part on one origin, then the empty borders they all share trimmed. A hard part
    // tests "any" and stays in every grid of its slab; a soft one or a brim tests "blocked for" its
    // own class and stays in all the others.
    struct Use { Part part; bool test; bool stamp; };
    std::vector<Use> uses;
    for (size_t s = 0; s < m_slabs.size(); ++s) {
        if (!hard[s].empty()) {
            const Rows rows = scanline(hard[s], double(bb.min.x()), double(bb.min.y()), m_s, w, h);
            for (int kind = 0; kind <= int(classes); ++kind)
                uses.push_back({ Part{ grid(s, kind), rows }, kind == 0, true });
        }
        for (const auto &[shape, cls] : { std::pair{ &soft[s], d.merge_class }, std::pair{ &brim[s], d.brim_class } })
            if (!shape->empty()) {
                const Rows rows = scanline(*shape, double(bb.min.x()), double(bb.min.y()), m_s, w, h);
                for (int kind = 0; kind <= int(classes); ++kind)
                    uses.push_back({ Part{ grid(s, kind), rows }, kind == cls + 1, kind != cls + 1 });
            }
    }
    int i0 = h, i1 = -1, j0 = w, j1 = -1;
    for (const Use &use : uses)
        for (int i = 0; i < h; ++i)
            for (const Span &sp : use.part.rows[i]) {
                i0 = std::min(i0, i); i1 = std::max(i1, i);
                j0 = std::min(j0, sp.a); j1 = std::max(j1, sp.a + sp.len - 1);
            }
    if (i1 < i0)
        return r;
    for (Use &use : uses) {
        Rows rows(use.part.rows.begin() + i0, use.part.rows.begin() + i1 + 1);
        for (auto &row : rows)
            for (Span &sp : row)
                sp.a -= j0;
        use.part.rows = std::move(rows);
        if (use.test) {
            for (const auto &row : use.part.rows)
                for (const Span &sp : row)
                    r.cells += sp.len;
            r.tests.push_back(use.part);
        }
        if (use.stamp)
            r.stamps.push_back(std::move(use.part));
    }
    r.w    = j1 - j0 + 1;
    r.h    = i1 - i0 + 1;
    r.minx = double(bb.min.x()) + j0 * m_s;
    r.miny = double(bb.min.y()) + i0 * m_s;
    return r;
}

bool same_raster(const Raster &a, const Raster &b)
{
    const auto same_parts = [](const std::vector<Part> &x, const std::vector<Part> &y) {
        if (x.size() != y.size())
            return false;
        for (size_t i = 0; i < x.size(); ++i)
            if (x[i].grid != y[i].grid || !same_rows(x[i].rows, y[i].rows))
                return false;
        return true;
    };
    return a.tier == b.tier && a.w == b.w && a.h == b.h && same_parts(a.tests, b.tests) && same_parts(a.stamps, b.stamps);
}

// A raster's bounding rectangle, in the same grids.
Raster box_of(const Raster &r)
{
    Raster box = r;
    const Rows full(r.h, std::vector<Span>{ Span{ 0, r.w } });
    for (Part &part : box.tests) part.rows = full;
    for (Part &part : box.stamps) part.rows = full;
    box.cells = size_t(r.w) * r.h * box.tests.size();
    return box;
}

void Nester::prepare_items()
{
    m_data.resize(m_items.size());
    for (size_t i = 0; i < m_items.size(); ++i) {
        ItemData &d = m_data[i];
        d.idx = int(i);
        item_shapes(m_items[i], d);
        d.inflation = std::max(double(m_items[i].inflation), 0.);
    }

    // Candidate angles per item, by tier.
    struct Job { int item; double angle; int tier; };
    std::vector<std::vector<Job>> jobs(m_items.size());
    const double deg = M_PI / 180.;
    for (size_t i = 0; i < m_items.size(); ++i) {
        const ArrangePolygon &ap = m_items[i];
        const ItemData       &d  = m_data[i];
        auto                 &J  = jobs[i];
        const double r0 = ap.rotation;
        if (d.shadow.empty())
            continue;
        const bool fixed_rot = ap.is_virt_object || ap.is_wipe_tower;
        double bw, bh;
        const double mab = fixed_rot ? 0. : min_area_box_angle(d.shadow, bw, bh);
        if (fixed_rot) {
            J.push_back({ int(i), r0, 0 });
        } else if (m_params.allow_rotations) {
            // Quarter turns keep the part aligned with the infill and wall directions it was prepared with;
            // other angles change its infill paths and printing time, so they are only used where no
            // quarter turn fits (unless they save plates, see run()).
            for (int k = 0; k < 4; ++k) J.push_back({ int(i), r0 + k * 90. * deg, 0 });
            for (int k = 0; k < 12; ++k)
                if (k % 3 != 0) J.push_back({ int(i), r0 + k * 30. * deg, 1 });
            for (int k = 0; k < 4; ++k) J.push_back({ int(i), mab + k * 90. * deg, 1 });
        } else if (m_params.align_to_y_axis && (bw > bh * 1.1 || bh > bw * 1.1)) {
            // long side along Y, original orientation as fallback
            const double ay = mab + (bw > bh ? 90. * deg : 0.);
            J.push_back({ int(i), ay, 0 });
            J.push_back({ int(i), ay + 180. * deg, 0 });
            J.push_back({ int(i), r0, 1 });
        } else {
            J.push_back({ int(i), r0, 0 });
        }
    }

    const auto normalize = [](double a) { a = std::fmod(a, 2. * M_PI); return a < 0 ? a + 2. * M_PI : a; };
    const auto build = [&](std::vector<std::vector<Job>> &all) {
        std::vector<Job> flat;
        for (auto &J : all) {
            std::vector<Job> uniq; // without duplicate angles
            for (const Job &j : J) {
                bool dup = false;
                for (const Job &u : uniq)
                    if (std::abs(normalize(u.angle - j.angle)) < 1e-4 || std::abs(normalize(u.angle - j.angle) - 2. * M_PI) < 1e-4) { dup = true; break; }
                if (!dup) uniq.push_back(j);
            }
            J = uniq;
            append(flat, J);
        }
        std::vector<Raster> out(flat.size());
        tbb::parallel_for(tbb::blocked_range<size_t>(0, flat.size()), [&](const tbb::blocked_range<size_t> &range) {
            for (size_t k = range.begin(); k < range.end(); ++k)
                out[k] = make_raster(m_data[flat[k].item], flat[k].angle, flat[k].tier);
        });
        for (size_t k = 0; k < flat.size(); ++k) {
            ItemData &d = m_data[flat[k].item];
            if (out[k].tests.empty())
                continue;
            if (std::none_of(d.rasters.begin(), d.rasters.end(), [&](const Raster &r) { return same_raster(r, out[k]); }))
                d.rasters.push_back(std::move(out[k]));
        }
    };
    build(jobs);

    // With rotations allowed, rescue rotations for objects which don't fit the empty bed at any of
    // their candidate angles, such as long parts that only fit along the diagonal.
    const Grids empty(num_grids(), m_bed_occ);
    std::vector<std::vector<Job>> rescue(m_items.size());
    bool any_rescue = false;
    for (size_t i = 0; i < m_items.size(); ++i) {
        ItemData &d = m_data[i];
        d.fit_count = int(std::count_if(d.rasters.begin(), d.rasters.end(), [&](const Raster &r) { return fits(empty, r); }));
        d.fits_empty = d.fit_count > 0;
        const ArrangePolygon &ap = m_items[i];
        if (m_params.allow_rotations && !d.fits_empty && !d.shadow.empty() && !ap.is_virt_object && !ap.is_wipe_tower) {
            double bw, bh;
            const double mab = min_area_box_angle(d.shadow, bw, bh);
            for (int k = 0; k < 4; ++k) rescue[i].push_back({ int(i), mab + k * 90. * deg, 2 });
            for (int k = 1; k < 72; ++k) rescue[i].push_back({ int(i), ap.rotation + k * 5. * deg, 2 });
            any_rescue = true;
        }
    }
    if (any_rescue) {
        build(rescue);
        for (size_t i = 0; i < m_items.size(); ++i) {
            ItemData &d = m_data[i];
            if (d.fits_empty)
                continue;
            std::vector<Raster> keep;
            for (Raster &r : d.rasters)
                if (r.tier == 2 && fits(empty, r)) keep.push_back(std::move(r));
            d.rasters    = std::move(keep);
            d.fit_count  = int(d.rasters.size());
            d.fits_empty = d.fit_count > 0;
        }
    }

    for (ItemData &d : m_data) {
        d.boxes.clear();
        for (const Raster &r : d.rasters) {
            d.boxes.push_back(box_of(r));
            d.max_dim    = std::max(d.max_dim, std::max(r.w, r.h));
            d.bbox_cells = std::max(d.bbox_cells, r.w * r.h);
        }
    }
}

void Nester::bad_row(const Grids &grids, const Raster &r, int y, Word *out, Word *tmp) const
{
    std::fill(out, out + m_nw, Word(0));
    for (const Part &part : r.tests) {
        const Occupancy &occ = grids[part.grid];
        for (int i = 0; i < r.h; ++i) {
            for (const Span &sp : part.rows[i]) {
                const int   k = std::min(floor_log2(sp.len), occ.K);
                const Word *P = occ.row(k, y + i);
                std::copy(P, P + m_nw, tmp);
                // Spans longer than the top level are covered in chunks.
                int rest = sp.len - (1 << k);
                int off  = 0;
                while (rest > 0) {
                    const int step = std::min(rest, 1 << k);
                    off += step;
                    shr_or(tmp, P, m_nw, off);
                    rest -= step;
                }
                shr_or(out, tmp, m_nw, sp.a);
            }
            if ((i & 15) == 15 && std::all_of(out, out + m_nw, [](Word w) { return w == ALL_ONES; }))
                return;
        }
    }
}

bool Nester::fits(const Grids &grids, const Raster &r) const
{
    if (r.w > m_W || r.h > m_H)
        return false;
    std::vector<Word> bad(m_nw), tmp(m_nw);
    for (int y = 0; y + r.h <= m_H; ++y) {
        bad_row(grids, r, y, bad.data(), tmp.data());
        if (lowest_zero(bad.data(), m_W - r.w) >= 0)
            return true;
    }
    return false;
}

// pile: x0, y0, x1, y1 (exclusive) of already placed items, x0 > x1 means empty
bool Nester::find(const Grids &grids, const Raster &r, int gravity, const int pile[4], double tx, double ty, int &X, int &Y,
                  double &score) const
{
    if (r.w > m_W || r.h > m_H)
        return false;
    const int ymax = m_H - r.h, xmax = m_W - r.w;
    std::vector<Word> bad(m_nw), tmp(m_nw);

    if (gravity != G_CENTER && ((gravity - 1) & 4) == 0) {
        // Corner gravity, Y primary: scan rows from the gravity side and stop at the first hit.
        const bool right = (gravity - 1) & 1, top = (gravity - 1) & 2;
        for (int t = 0; t <= ymax; ++t) {
            const int y = top ? ymax - t : t;
            bad_row(grids, r, y, bad.data(), tmp.data());
            const int x = right ? highest_zero(bad.data(), xmax) : lowest_zero(bad.data(), xmax);
            if (x >= 0) {
                X = x; Y = y;
                score = double(t) * (m_W + 1) + (right ? xmax - x : x);
                return true;
            }
        }
        return false;
    }

    bool         found      = false;
    double       best       = std::numeric_limits<double>::max();
    const bool   pile_empty = pile[0] > pile[2];
    const double cx_t       = pile_empty ? tx : 0.5 * (pile[0] + pile[2]);
    const double cy_t       = pile_empty ? ty : 0.5 * (pile[1] + pile[3]);
    const bool   right      = gravity != G_CENTER && ((gravity - 1) & 1);
    const bool   top        = gravity != G_CENTER && ((gravity - 1) & 2);
    for (int y = 0; y <= ymax; ++y) {
        bad_row(grids, r, y, bad.data(), tmp.data());
        for (int w = 0; (w << 6) <= xmax; ++w) {
            Word z = ~bad[w];
            while (z) {
                const int x = (w << 6) + ctz64(z);
                z &= z - 1;
                if (x > xmax)
                    break;
                double sc;
                if (gravity == G_CENTER) {
                    int ux0 = x, uy0 = y, ux1 = x + r.w, uy1 = y + r.h;
                    if (!pile_empty) {
                        ux0 = std::min(ux0, pile[0]); uy0 = std::min(uy0, pile[1]);
                        ux1 = std::max(ux1, pile[2]); uy1 = std::max(uy1, pile[3]);
                    }
                    const double Wu = ux1 - ux0, Hu = uy1 - uy0;
                    const double dx = x + 0.5 * r.w - cx_t, dy = y + 0.5 * r.h - cy_t;
                    sc = Wu + Hu + std::max(Wu, Hu) + 0.5 * std::sqrt(dx * dx + dy * dy);
                } else {
                    // X primary corner gravity
                    const double px = right ? xmax - x : x;
                    const double py = top ? ymax - y : y;
                    sc = px * (m_H + 1) + py;
                }
                if (sc < best) { best = sc; X = x; Y = y; found = true; }
            }
        }
    }
    score = best;
    return found;
}

// Orca's plate rules (arrangement::_arrange): compatible filament temperatures, and with
// allow_multi_materials_on_same_plate off, extruder sets that nest.
bool Nester::compatible(const ArrangePolygon &ap, const std::vector<const ArrangePolygon *> &members) const
{
    if (ap.is_virt_object)
        return true;
    std::set<int> ids;
    for (const ArrangePolygon *p : members) {
        if (p->is_virt_object)
            continue;
        if (!Print::is_filaments_compatible({ ap.filament_temp_type, p->filament_temp_type }))
            return false;
        ids.insert(p->extrude_ids.begin(), p->extrude_ids.end());
    }
    if (!m_params.allow_multi_materials_on_same_plate && !ids.empty()) {
        const std::set<int> own(ap.extrude_ids.begin(), ap.extrude_ids.end());
        if (!std::includes(own.begin(), own.end(), ids.begin(), ids.end()) && !std::includes(ids.begin(), ids.end(), own.begin(), own.end()))
            return false;
    }
    return true;
}

const Raster &Nester::rasters_of(const Strategy &st, const Placement &p) const
{
    return st.boxes ? m_data[p.item].boxes[p.raster] : m_data[p.item].rasters[p.raster];
}

BinResult Nester::pack_bin(const Strategy &st, const Grids &hard_in, const Grids *soft_in,
                           const std::vector<const ArrangePolygon *> &fixed_members, int sidx) const
{
    BinResult res;
    res.strategy = sidx;
    Grids hard = hard_in;
    std::unique_ptr<Grids> soft;
    if (soft_in)
        soft = std::make_unique<Grids>(*soft_in);
    std::vector<const ArrangePolygon *> members = fixed_members;
    int pile[4] = { m_W, m_H, -1, -1 };
    for (int it : st.order) {
        if (stopped())
            break;
        const ItemData       &d  = m_data[it];
        const ArrangePolygon &ap = m_items[d.idx];
        if (!compatible(ap, members))
            continue;
        int best_r = -1, bX = 0, bY = 0;
        // Prefer placements outside of the non-preferred regions, then the lowest rotation tier.
        const std::vector<Raster> &rasters = st.boxes ? d.boxes : d.rasters;
        for (int pass = soft ? 0 : 1; pass < 2 && best_r < 0; ++pass) {
            const Grids &grids      = pass == 0 ? *soft : hard;
            int          tier_found = INT_MAX;
            double       best       = std::numeric_limits<double>::max();
            for (int ri = 0; ri < int(rasters.size()); ++ri) {
                const Raster &r    = rasters[ri];
                const int     tier = st.any_angle && r.tier == 1 ? 0 : r.tier;
                if (tier > tier_found)
                    continue;
                int    X, Y;
                double sc;
                if (find(grids, r, st.gravity, pile, target_x(), target_y(), X, Y, sc) && (tier < tier_found || sc < best)) {
                    tier_found = tier; best = sc; best_r = ri; bX = X; bY = Y;
                }
            }
        }
        if (best_r < 0)
            continue;
        const Raster &r = rasters[best_r];
        for (const Part &part : r.stamps) {
            hard[part.grid].stamp(part.rows, bX, bY, m_W);
            if (soft)
                (*soft)[part.grid].stamp(part.rows, bX, bY, m_W);
        }
        members.push_back(&ap);
        res.placed.push_back({ it, best_r, bX, bY });
        res.area += d.area;
        pile[0] = std::min(pile[0], bX); pile[1] = std::min(pile[1], bY);
        pile[2] = std::max(pile[2], bX + r.w); pile[3] = std::max(pile[3], bY + r.h);
    }
    if (!res.placed.empty())
        res.pile_area = (long long) (pile[2] - pile[0]) * (pile[3] - pile[1]);
    // Travel between the objects of a layer: nearest neighbour tour through their centres.
    const size_t n = res.placed.size();
    if (n > 1 && n <= 200) {
        std::vector<Vec2d> c(n);
        for (size_t k = 0; k < n; ++k) {
            const Raster &r = rasters_of(st, res.placed[k]);
            c[k] = Vec2d(res.placed[k].X + 0.5 * r.w, res.placed[k].Y + 0.5 * r.h);
        }
        std::vector<char> visited(n, 0);
        size_t cur = 0;
        visited[0] = 1;
        for (size_t step = 1; step < n; ++step) {
            size_t next = 0;
            double dmin = std::numeric_limits<double>::max();
            for (size_t k = 0; k < n; ++k)
                if (!visited[k] && (c[k] - c[cur]).squaredNorm() < dmin) { dmin = (c[k] - c[cur]).squaredNorm(); next = k; }
            res.tour += std::sqrt(dmin);
            visited[next] = 1;
            cur = next;
        }
        res.tour += (c[cur] - c[0]).norm();
    }
    return res;
}

// Moves the whole pile as close as possible to the preferred object position, past the fixed
// obstacles only: the placed items move together.
void Nester::align_pile(BinResult &res, const Grids &hard, const Grids *soft) const
{
    if (res.placed.empty())
        return;
    int x0 = m_W, y0 = m_H, x1 = -1, y1 = -1;
    for (const Placement &p : res.placed) {
        const Raster &r = m_data[p.item].rasters[p.raster];
        x0 = std::min(x0, p.X); y0 = std::min(y0, p.Y);
        x1 = std::max(x1, p.X + r.w); y1 = std::max(y1, p.Y + r.h);
    }
    // The union of the pile's tests, per grid, as one raster.
    Raster pile;
    pile.w = x1 - x0;
    pile.h = y1 - y0;
    const int pnw = (pile.w + 63) / 64 + 1;
    std::map<int, std::vector<Word>> bits;
    for (const Placement &p : res.placed) {
        const Raster &r = m_data[p.item].rasters[p.raster];
        for (const Part &part : r.tests) {
            std::vector<Word> &b = bits[part.grid];
            if (b.empty())
                b.assign(size_t(pile.h) * pnw, 0);
            for (int i = 0; i < r.h; ++i)
                for (const Span &sp : part.rows[i])
                    set_bits(&b[size_t(p.Y - y0 + i) * pnw], p.X - x0 + sp.a, sp.len);
        }
    }
    for (const auto &[grid_index, b] : bits) {
        Part part{ grid_index, Rows(pile.h) };
        for (int i = 0; i < pile.h; ++i) {
            const Word *row = &b[size_t(i) * pnw];
            for (int x = 0; x < pile.w;) {
                if (!((row[x >> 6] >> (x & 63)) & 1)) { ++x; continue; }
                const int a = x;
                while (x < pile.w && ((row[x >> 6] >> (x & 63)) & 1)) ++x;
                part.rows[i].push_back({ a, x - a });
            }
        }
        pile.tests.push_back(std::move(part));
    }
    // desired pile origin
    const double tx = target_x() - 0.5 * pile.w, ty = target_y() - 0.5 * pile.h;
    std::vector<Word> bad(m_nw), tmp(m_nw);
    for (const Grids *grids : { soft, &hard }) {
        if (!grids)
            continue;
        int    bestX = -1, bestY = -1;
        double best  = std::numeric_limits<double>::max();
        for (int y = 0; y + pile.h <= m_H; ++y) {
            const double dy = y - ty;
            if (dy * dy >= best)
                continue;
            bad_row(*grids, pile, y, bad.data(), tmp.data());
            for (int w = 0; (w << 6) <= m_W - pile.w; ++w) {
                Word z = ~bad[w];
                while (z) {
                    const int x = (w << 6) + ctz64(z);
                    z &= z - 1;
                    if (x > m_W - pile.w)
                        break;
                    const double dx = x - tx, dd = dx * dx + dy * dy;
                    if (dd < best) { best = dd; bestX = x; bestY = y; }
                }
            }
        }
        if (bestX >= 0) {
            for (Placement &p : res.placed) { p.X += bestX - x0; p.Y += bestY - y0; }
            return;
        }
    }
}

std::vector<Strategy> Nester::make_strategies(const std::vector<int> &remaining, bool tall_first, bool any_angle) const
{
    // tall_first: place the tallest objects first, so that they end up on the same plate and the
    // following plates only contain short objects (fewer layers in total, so less printing time).
    const auto prio_then = [this, tall_first](auto key) {
        return [this, key, tall_first](int a, int b) {
            const int pa = m_items[m_data[a].idx].priority, pb = m_items[m_data[b].idx].priority;
            if (pa != pb) return pa > pb;
            if (tall_first && height_class(a) != height_class(b)) return height_class(a) > height_class(b);
            return key(a, b);
        };
    };
    std::vector<std::vector<int>> orders;
    const auto add_order = [&](auto key) {
        std::vector<int> o = remaining;
        std::stable_sort(o.begin(), o.end(), prio_then(key));
        if (std::find(orders.begin(), orders.end(), o) == orders.end())
            orders.push_back(std::move(o));
    };
    add_order([this](int a, int b) { return m_data[a].area > m_data[b].area; });
    add_order([this](int a, int b) {
        // hardest first: objects which fit the bed at few angles, then big ones
        if ((m_data[a].fit_count <= 2) != (m_data[b].fit_count <= 2)) return m_data[a].fit_count <= 2;
        return m_data[a].area > m_data[b].area;
    });
    add_order([this](int a, int b) { return m_data[a].max_dim > m_data[b].max_dim; });
    add_order([this](int a, int b) { return m_data[a].bbox_cells > m_data[b].bbox_cells; });

    size_t rasters = 0;
    for (int i : remaining) rasters += m_data[i].rasters.size();
    // Spend less effort on big jobs.
    const bool big   = remaining.size() > 40 || rasters > 400;
    const bool large = remaining.size() > 150 || rasters > 1500;
    if (!big && remaining.size() >= 3) {
        std::mt19937 rng(12345);
        for (int k = 0; k < 6; ++k) {
            std::vector<int> o = orders.front();
            for (int s = 0; s < int(o.size()) / 3 + 1; ++s) {
                const int i = int(rng() % o.size()), j = int(rng() % o.size());
                if (m_items[m_data[o[i]].idx].priority == m_items[m_data[o[j]].idx].priority &&
                    (!tall_first || height_class(o[i]) == height_class(o[j])))
                    std::swap(o[i], o[j]);
            }
            if (std::find(orders.begin(), orders.end(), o) == orders.end())
                orders.push_back(std::move(o));
        }
    }

    std::vector<Strategy> out;
    if (large) {
        out.push_back({ orders[0], G_CENTER });
        out.push_back({ orders[0], G_CORNER_FIRST });
        out.push_back({ orders[0], G_CORNER_FIRST, true });
    } else if (big) {
        for (size_t o = 0; o < std::min<size_t>(2, orders.size()); ++o) {
            for (int g : { int(G_CENTER), 1, 2, 3, 4 })
                out.push_back({ orders[o], g });
            for (int g : { int(G_CENTER), 1, 5 })
                out.push_back({ orders[o], g, true });
        }
    } else {
        for (size_t o = 0; o < orders.size(); ++o) {
            for (int g = 0; g < G_COUNT; ++g)
                out.push_back({ orders[o], g });
            // grid-like packings of the bounding boxes (only the deterministic orders)
            if (o < 4)
                for (int g : { int(G_CENTER), 1, 2, 5, 6 })
                    out.push_back({ orders[o], g, true });
        }
    }
    for (Strategy &st : out) st.any_angle = any_angle;
    return out;
}

bool Nester::Plan::better_than(const Plan &o) const
{
    if (unplaced != o.unplaced) return unplaced < o.unplaced;
    if (last_bin != o.last_bin) return last_bin < o.last_bin;
    // Same number of plates: the fewest layers in total, then the shortest travels between the objects.
    if (std::abs(layers - o.layers) > 0.5) return layers < o.layers;
    if (std::abs(tour - o.tour) > 1e-3 * std::max(tour, o.tour)) return tour < o.tour;
    return pile_area < o.pile_area;
}

Nester::Plan Nester::pack_all(const std::vector<int> &items, bool tall_first, bool any_angle) const
{
    Plan             plan;
    std::vector<int> remaining = items;
    int              max_fixed_bed = -1;
    for (const ArrangePolygon &ex : m_excludes) max_fixed_bed = std::max(max_fixed_bed, ex.bed_idx);

    // The fixed items, with their outlines per slab.
    std::vector<ItemData> fixed(m_excludes.size());
    for (size_t k = 0; k < m_excludes.size(); ++k) {
        item_shapes(m_excludes[k], fixed[k]);
        fixed[k].inflation = std::max(double(m_excludes[k].inflation), 0.);
        if (m_excludes[k].is_virt_object)
            for (SlabShape &slab : fixed[k].slabs)
                for (ExPolygon &e : slab.hard) e.holes.clear();
    }

    for (int bin = 0; !remaining.empty() && bin < 1000; ++bin) {
        if (stopped())
            break;
        // Obstacles of this bin
        Grids hard(num_grids(), m_bed_occ);
        std::unique_ptr<Grids> soft;
        std::vector<const ArrangePolygon *> fixed_members;
        double fixed_height = 0.;
        for (size_t k = 0; k < m_excludes.size(); ++k) {
            const ArrangePolygon &ex = m_excludes[k];
            if (ex.bed_idx != bin)
                continue;
            stamp_item(hard, fixed[k], ex.rotation, ex.translation);
            fixed_members.push_back(&ex);
            if (!ex.is_virt_object) fixed_height = std::max(fixed_height, ex.height);
        }
        for (Occupancy &occ : hard) occ.rebuild();
        if (!m_params.nonprefered_regions.empty()) {
            soft = std::make_unique<Grids>(hard);
            for (Occupancy &occ : *soft) {
                for (const ArrangePolygon &np : m_params.nonprefered_regions)
                    stamp_shape(occ, translated(rotated({ np.poly }, np.rotation), np.translation), std::max(double(np.inflation), 0.));
                occ.rebuild();
            }
        }

        const std::vector<Strategy> strategies = make_strategies(remaining, tall_first, any_angle);
        std::vector<BinResult>      results(strategies.size());
        tbb::parallel_for(tbb::blocked_range<size_t>(0, strategies.size(), 1), [&](const tbb::blocked_range<size_t> &range) {
            for (size_t k = range.begin(); k < range.end(); ++k)
                results[k] = pack_bin(strategies[k], hard, soft.get(), fixed_members, int(k));
        });

        // Most placed area wins; among equal fills the shortest travel between the objects of a layer,
        // then the most compact pile.
        int best = -1;
        for (int k = 0; k < int(results.size()); ++k) {
            if (results[k].placed.empty()) continue;
            if (best < 0) { best = k; continue; }
            const BinResult &a = results[k], &b = results[best];
            const double eps = 1e-6 * std::max(a.area, b.area);
            if (a.area > b.area + eps) { best = k; continue; }
            if (std::abs(a.area - b.area) > eps) continue;
            if (std::abs(a.tour - b.tour) > 1e-3 * std::max(a.tour, b.tour)) {
                if (a.tour < b.tour) best = k;
            } else if (a.pile_area < b.pile_area)
                best = k;
        }
        if (best < 0) {
            // Nothing fits here (plate taken by fixed objects). Further plates are empty once we are past
            // the last plate with fixed objects, and every remaining item fits an empty plate.
            if (bin > max_fixed_bed) break;
            continue;
        }
        BinResult &res = results[best];
        if (m_params.do_final_align)
            align_pile(res, hard, soft.get());

        std::vector<char> done(m_data.size(), 0);
        double height = fixed_height;
        for (const Placement &p : res.placed) {
            done[p.item] = 1;
            height = std::max(height, m_items[m_data[p.item].idx].height);
        }
        remaining.erase(std::remove_if(remaining.begin(), remaining.end(), [&done](int i) { return done[i] != 0; }), remaining.end());
        plan.layers += height;
        plan.pile_area += res.pile_area;
        plan.tour += res.tour;
        plan.last_bin = bin;
        plan.gravity.push_back(strategies[best].gravity);
        // A box strategy's placements hold for the real rasters too, which share the boxes' origins.
        plan.bins.emplace_back(bin, std::move(res));
    }
    plan.unplaced = int(remaining.size());
    return plan;
}

void Nester::run()
{
    const auto t0 = std::chrono::steady_clock::now();
    setup_layers();
    setup_grid();
    prepare_items();
    if (stopped())
        return;

    std::vector<int> items;
    double hmin = std::numeric_limits<double>::max(), hmax = 0.;
    for (size_t i = 0; i < m_data.size(); ++i) {
        m_items[m_data[i].idx].bed_idx = arrangement::UNARRANGED;
        if (!m_data[i].fits_empty)
            continue;
        items.push_back(int(i));
        hmin = std::min(hmin, m_items[i].height);
        hmax = std::max(hmax, m_items[i].height);
    }

    // First pass: every object in one of its preferred orientations (up to quarter turns), short
    // travels between the objects of a layer.
    Plan plan = pack_all(items, false, false);
    bool tall_first = false;
    // More than one plate and objects of different heights: also try to put the tall objects together.
    // Printing time grows with the number of layers of every plate, not only with the material.
    if (plan.bins.size() > 1 && hmax - hmin > 2. && !stopped()) {
        Plan tall = pack_all(items, true, false);
        if (!stopped() && tall.better_than(plan)) { plan = std::move(tall); tall_first = true; }
    }
    // Arbitrary angles only where they save a plate or layers.
    if (m_params.allow_rotations && plan.bins.size() > 1 && !stopped()) {
        Plan any = pack_all(items, tall_first, true);
        const bool saves = any.unplaced != plan.unplaced ? any.unplaced < plan.unplaced :
                           any.last_bin != plan.last_bin ? any.last_bin < plan.last_bin :
                                                           any.layers < plan.layers - 0.5;
        if (!stopped() && saves) plan = std::move(any);
    }
    if (stopped())
        return;

    for (const auto &[bin, res] : plan.bins)
        for (const Placement &p : res.placed) {
            const ItemData &d  = m_data[p.item];
            const Raster   &r  = d.rasters[p.raster];
            ArrangePolygon &ap = m_items[d.idx];
            ap.rotation = r.angle;
            // The raster was built from the outlines rotated by `angle` around the item origin, exactly
            // like transformed_poly() rotates the poly by `rotation` before translating it.
            ap.translation = Vec2crd(coord_t(std::llround(m_ox + p.X * m_s - r.minx)), coord_t(std::llround(m_oy + p.Y * m_s - r.miny)));
            ap.bed_idx     = bin;
            if (m_params.on_packed) m_params.on_packed(ap);
        }

    BOOST_LOG_TRIVIAL(info) << "Raster arrange: " << m_items.size() << " items, " << plan.last_bin + 1 << " plates, " << m_slabs.size()
                            << " slabs, " << num_classes() << " merge classes, cell " << unscale<double>(m_s) << " mm, "
                            << std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() << " s";
}

} // namespace

RasterOptions raster_options(int effort, bool rotations)
{
    static constexpr size_t cells[2][3] = { { 640, 960, 1280 }, { 480, 640, 960 } };
    static constexpr size_t slabs[3]    = { 2, 4, 6 };
    const int     level = std::clamp(effort, 0, 2);
    RasterOptions options;
    options.cells     = cells[rotations ? 1 : 0][level];
    options.max_slabs = slabs[level];
    return options;
}

void raster_arrange(ArrangePolygons &items, const ArrangePolygons &excludes, const Polygon &bed, const ArrangeParams &params,
                    const FootprintOf &footprint_of, const RasterOptions &options)
{
    if (items.empty() || bed.points.size() < 3)
        return;
    Polygon b = bed;
    if (b.is_clockwise())
        b.reverse();
    Nester(items, excludes, b, params, footprint_of, options).run();
}

} // namespace Slic3r::footprint
