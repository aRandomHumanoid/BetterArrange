#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "libslic3r/Arrange.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/FootprintArrange/Footprint.hpp"
#include "libslic3r/FootprintArrange/FootprintArrange.hpp"
#include "libslic3r/FootprintArrange/RasterNester.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"

#include <cmath>
#include <vector>

using namespace Slic3r;
using namespace Slic3r::footprint;

namespace {

coord_t mm(double v) { return scaled<coord_t>(v); }

Polygon rect(double x, double y, double w, double h)
{
    return Polygon({ { mm(x), mm(y) }, { mm(x + w), mm(y) }, { mm(x + w), mm(y + h) }, { mm(x), mm(y + h) } });
}

Polygon circle(double r, int n = 96)
{
    Polygon p;
    for (int i = 0; i < n; ++i) {
        const double a = 2. * M_PI * i / n;
        p.points.emplace_back(mm(r * std::cos(a)), mm(r * std::sin(a)));
    }
    return p;
}

// A footprint that prints `shape` at every height up to `height` mm.
FootprintProfile flat_profile(const ExPolygons &shape, double height = 10.)
{
    FootprintProfile profile;
    FootprintBand    band;
    band.z_hi                = scaled_z(height);
    band.hard                = shape;
    band.hard_hull           = Geometry::convex_hull(shape);
    profile.bands            = { band };
    profile.shadow           = shape;
    profile.bbox             = get_extents(shape);
    profile.max_layer_height = scaled_z(0.2);
    return profile;
}

struct Scene
{
    std::vector<FootprintProfile> profiles;
    arrangement::ArrangePolygons  items;

    FootprintOf footprint_of() const
    {
        return [this](int id) { return FootprintLookup{ &profiles[size_t(id)], 0. }; };
    }

    void add(FootprintProfile profile, const LayerAware *layer_aware = nullptr, double spacing = 2.)
    {
        profiles.push_back(std::move(profile));
        arrangement::ArrangePolygon item;
        item.footprint_id = int(profiles.size() - 1);
        item.itemid       = item.footprint_id;
        item.bed_idx      = 0;
        apply_footprint(item, profiles.back(), layer_aware);
        item.inflation = mm(spacing / 2.);
        items.push_back(std::move(item));
    }

    int plates() const
    {
        int n = 0;
        for (const arrangement::ArrangePolygon &item : items)
            n = std::max(n, item.bed_idx + 1);
        return n;
    }

    bool all_placed() const
    {
        return std::all_of(items.begin(), items.end(), [](const arrangement::ArrangePolygon &item) { return item.is_arranged(); });
    }

    void arrange(double bed, const RasterOptions &options = {}, bool rotations = false)
    {
        arrangement::ArrangeParams params;
        params.allow_rotations = rotations;
        raster_arrange(items, {}, rect(0., 0., bed, bed), params, footprint_of(), options);
    }
};

} // namespace

TEST_CASE("The raster nester nests a part into another part's hole", "[Footprint][Raster]")
{
    // A ring of 40 mm radius with a 25 mm hole leaves no room beside it on a 90 mm bed.
    Scene scene;
    ExPolygon ring(circle(40.));
    Polygon   hole = circle(25.);
    hole.reverse();
    ring.holes.push_back(hole);
    scene.add(flat_profile({ ring }));
    scene.add(flat_profile({ ExPolygon(circle(15.)) }));
    scene.arrange(90.);
    CHECK(scene.all_placed());
    CHECK(scene.plates() == 1);
    CHECK(layout_collisions(scene.items, {}, scene.footprint_of()).empty());
}

TEST_CASE("The raster nester places a part inside another's concavity", "[Footprint][Raster]")
{
    // A 60 mm U with a 30 mm wide, 40 mm deep opening, and a 20 mm square, on a 63 mm bed: the
    // square fits only in the opening, where the U's hull would leave no room.
    Scene scene;
    const ExPolygons u = diff_ex(Polygons{ rect(0., 0., 60., 60.) }, Polygons{ rect(15., 20., 30., 40.) });
    scene.add(flat_profile(u));
    scene.add(flat_profile({ ExPolygon(rect(0., 0., 20., 20.)) }));
    scene.arrange(63.);
    CHECK(scene.all_placed());
    CHECK(scene.plates() == 1);
    CHECK(layout_collisions(scene.items, {}, scene.footprint_of()).empty());
}

TEST_CASE("The raster nester keeps every part apart by the inflations and is deterministic", "[Footprint][Raster]")
{
    const auto make = [] {
        Scene scene;
        for (int i = 0; i < 24; ++i) {
            const double w = 10. + 7. * (i % 5), h = 8. + 5. * (i % 3);
            ExPolygons   shape{ ExPolygon(rect(0., 0., w, h)) };
            if (i % 4 == 0) // an L
                shape = diff_ex(shape, Polygons{ rect(w / 2., h / 2., w, h) });
            scene.add(flat_profile(shape));
        }
        scene.arrange(120.);
        return scene;
    };
    const Scene first = make(), second = make();
    CHECK(first.all_placed());
    CHECK(layout_collisions(first.items, {}, first.footprint_of()).empty());
    for (size_t i = 0; i < first.items.size(); ++i) {
        CHECK(first.items[i].bed_idx == second.items[i].bed_idx);
        CHECK(first.items[i].translation == second.items[i].translation);
    }
}

TEST_CASE("The raster nester stands short parts under an overhang only by height bands", "[Footprint][Raster]")
{
    // A 10 mm stem up to 20 mm under a 30 mm cap, and four 8 mm parts 5 mm tall, on a 32 mm bed:
    // the short parts fit only under the cap, beside the stem.
    FootprintProfile mushroom;
    {
        FootprintBand stem, cap;
        stem.z_hi      = scaled_z(20.);
        stem.hard      = { ExPolygon(rect(10., 10., 10., 10.)) };
        stem.hard_hull = Geometry::convex_hull(stem.hard);
        cap.z_lo       = scaled_z(20.);
        cap.z_hi       = scaled_z(25.);
        cap.hard       = { ExPolygon(rect(0., 0., 30., 30.)) };
        cap.hard_hull  = Geometry::convex_hull(cap.hard);
        mushroom.bands            = { stem, cap };
        mushroom.shadow           = cap.hard;
        mushroom.max_layer_height = scaled_z(0.2);
    }
    const FootprintProfile small = flat_profile({ ExPolygon(rect(0., 0., 8., 8.)) }, 5.);
    const bool             banded = GENERATE(true, false);
    const LayerAware       layer_aware;
    Scene                  scene;
    scene.add(mushroom, banded ? &layer_aware : nullptr, 0.5);
    for (int i = 0; i < 4; ++i)
        scene.add(small, banded ? &layer_aware : nullptr, 0.5);
    scene.arrange(32.);
    if (banded) {
        CHECK(scene.plates() == 1);
        CHECK(layout_collisions(scene.items, {}, scene.footprint_of()).empty());
    } else
        CHECK(scene.plates() > 1);
}

TEST_CASE("The raster nester overlaps support bases only where they merge", "[Footprint][Raster]")
{
    // A 10 mm pillar in a 30 mm square support base: side by side two need 60 mm; with their bases
    // overlapping, only 50 mm.
    std::vector<LayerOutline> layers;
    for (double z = 0.; z < 10. - EPSILON; z += 0.5) {
        layers.push_back({ scaled_z(z), scaled_z(z + 0.5), { ExPolygon(rect(10., 10., 10., 10.)) }, {}, false });
        layers.push_back({ scaled_z(z), scaled_z(z + 0.5), {}, { ExPolygon(rect(0., 0., 30., 30.)) }, true });
    }
    FootprintProfile profile = make_profile(std::move(layers), {}, BandParams{});
    profile.merge_signature  = 42;

    const bool merge = GENERATE(true, false);
    LayerAware layer_aware;
    layer_aware.merge_supports    = merge;
    layer_aware.several_filaments = false;
    Scene scene;
    scene.add(profile, &layer_aware, 0.);
    scene.add(profile, &layer_aware, 0.);
    scene.arrange(55.);
    CHECK((scene.plates() == 1) == merge);
    CHECK(layout_collisions(scene.items, {}, scene.footprint_of(), &layer_aware).empty());
}

TEST_CASE("Higher nesting effort means a finer grid and more height slabs", "[Footprint][Raster]")
{
    for (const bool rotations : { false, true }) {
        const RasterOptions low = raster_options(0, rotations), medium = raster_options(1, rotations), high = raster_options(2, rotations);
        CHECK(low.cells < medium.cells);
        CHECK(medium.cells < high.cells);
        CHECK(low.max_slabs < medium.max_slabs);
        CHECK(medium.max_slabs < high.max_slabs);
        CHECK(raster_options(7, rotations).cells == high.cells);
    }
    CHECK(raster_options(1, true).cells < raster_options(1, false).cells);
}
