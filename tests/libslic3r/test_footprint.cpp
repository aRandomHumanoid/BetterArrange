#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/FootprintArrange/Footprint.hpp"
#include "libslic3r/FootprintArrange/FootprintArrange.hpp"
#include "libslic3r/FootprintArrange/FootprintCache.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include "libslic3r/Polygon.hpp"

#include <cstddef>
#include <memory>
#include <random>
#include <vector>

using namespace Slic3r;
using namespace Slic3r::footprint;

namespace {

coord_t mm(double v) { return coord_t(v / SCALING_FACTOR); }

ExPolygons square(double x, double y, double size)
{
    Polygon p({ { mm(x), mm(y) }, { mm(x + size), mm(y) }, { mm(x + size), mm(y + size) }, { mm(x), mm(y + size) } });
    return { ExPolygon(p) };
}

LayerOutline layer(double z_lo, double z_hi, ExPolygons hard, ExPolygons soft = {}, bool support = false)
{
    return { scaled_z(z_lo), scaled_z(z_hi), std::move(hard), std::move(soft), support };
}

// A region left over after subtracting `outer` from `inner`, ignoring rounding slivers.
bool contained(const ExPolygons &inner, const ExPolygons &outer)
{
    double area = 0.;
    for (const ExPolygon &e : diff_ex(inner, outer))
        area += e.area();
    return area < double(mm(0.01)) * double(mm(0.01));
}

bool band_contains(const FootprintBand &band, const LayerOutline &l)
{
    return band.z_lo <= l.z_lo && l.z_hi <= band.z_hi && contained(l.hard, band.hard) && contained(l.soft, band.soft);
}

bool some_band_contains(const std::vector<FootprintBand> &bands, const LayerOutline &l)
{
    for (const FootprintBand &band : bands)
        if (band_contains(band, l))
            return true;
    return false;
}

// A part that widens and narrows, with support layers on their own heights beside it.
std::vector<LayerOutline> random_part(unsigned seed, size_t num_layers)
{
    std::mt19937                     rng(seed);
    std::uniform_real_distribution<> size(5., 40.), shift(-3., 3.);
    std::vector<LayerOutline>        layers;
    for (size_t i = 0; i < num_layers; ++i) {
        const double z = 0.2 * double(i);
        layers.push_back(layer(z, z + 0.2, square(shift(rng), shift(rng), size(rng))));
        if (i % 3 == 0)
            layers.push_back(layer(z + 0.05, z + 0.25, {}, square(50. + shift(rng), shift(rng), size(rng) / 2.), true));
    }
    return layers;
}

} // namespace

TEST_CASE("Every layer lies inside a band, in outline and in height", "[Footprint]")
{
    const unsigned  seed      = GENERATE(1u, 2u, 3u, 4u);
    const size_t    max_bands = GENERATE(size_t(3), size_t(8), size_t(32));
    BandParams      params;
    params.max_bands = max_bands;
    const std::vector<LayerOutline> layers = random_part(seed, 120);

    const std::vector<FootprintBand> bands = compress_bands(layers, {}, params);

    CHECK(bands.size() <= max_bands);
    for (const LayerOutline &l : layers)
        CHECK(some_band_contains(bands, l));
}

TEST_CASE("Identical layers above the first collapse into one band", "[Footprint]")
{
    // 100 layers of 0.2 mm make a 20 mm prism; a 50 mm height limit lets it be one band.
    std::vector<LayerOutline> layers;
    for (int i = 0; i < 100; ++i)
        layers.push_back(layer(0.2 * i, 0.2 * (i + 1), square(0., 0., 10.)));
    BandParams params;
    params.max_height = mm(50.);

    const std::vector<FootprintBand> bands = compress_bands(layers, {}, params);

    REQUIRE(bands.size() == 2);
    CHECK(bands[0].z_hi == scaled_z(0.2));
    CHECK(bands[1].z_lo == scaled_z(0.2));
    CHECK(bands[1].z_hi == scaled_z(20.));
}

TEST_CASE("No band above the first is taller than the height limit", "[Footprint]")
{
    // A 20 mm prism with a 5 mm limit needs at least four bands above the first.
    std::vector<LayerOutline> layers;
    for (int i = 0; i < 100; ++i)
        layers.push_back(layer(0.2 * i, 0.2 * (i + 1), square(0., 0., 10.)));
    BandParams params;
    params.max_height = mm(5.);

    const std::vector<FootprintBand> bands = compress_bands(layers, {}, params);

    CHECK(bands.size() >= 5);
    for (size_t i = 1; i < bands.size(); ++i)
        CHECK(bands[i].z_hi - bands[i].z_lo <= mm(5.));
}

TEST_CASE("A layer that grows past the tolerance starts a new band", "[Footprint]")
{
    // A 10 mm square on 10 layers, then a 30 mm square: merging would overestimate the small
    // square by 89 percent of the band, far above the 10 percent tolerance.
    std::vector<LayerOutline> layers;
    for (int i = 0; i < 10; ++i)
        layers.push_back(layer(0.2 * i, 0.2 * (i + 1), square(0., 0., 10.)));
    for (int i = 10; i < 20; ++i)
        layers.push_back(layer(0.2 * i, 0.2 * (i + 1), square(0., 0., 30.)));

    const std::vector<FootprintBand> bands = compress_bands(layers, {}, BandParams{});

    REQUIRE(bands.size() == 3);
    CHECK(bands[1].z_hi == scaled_z(2.0));
    CHECK(bands[2].z_lo == scaled_z(2.0));
}

TEST_CASE("The first layer is a band of its own and alone carries the brim", "[Footprint]")
{
    std::vector<LayerOutline> layers;
    for (int i = 0; i < 20; ++i)
        layers.push_back(layer(0.2 * i, 0.2 * (i + 1), square(0., 0., 10.)));
    const ExPolygons brim = diff_ex(square(-5., -5., 20.), square(0., 0., 10.));

    const std::vector<FootprintBand> bands = compress_bands(layers, brim, BandParams{});

    REQUIRE(bands.size() >= 2);
    CHECK(bands[0].z_lo == 0);
    CHECK(bands[0].z_hi == scaled_z(0.2));
    CHECK_FALSE(bands[0].brim.empty());
    for (size_t i = 1; i < bands.size(); ++i)
        CHECK(bands[i].brim.empty());
    // The hard hull of the first band covers the brim.
    CHECK(contained(brim, { ExPolygon(bands[0].hard_hull) }));
}

TEST_CASE("A profile records support layer heights and covers every outline in its shadow", "[Footprint]")
{
    const std::vector<LayerOutline> layers = random_part(7u, 60);

    const FootprintProfile profile = make_profile(layers, {}, BandParams{});

    size_t support_layers = 0;
    for (const LayerOutline &l : layers)
        support_layers += l.support ? 1 : 0;
    CHECK(profile.support_layers.size() == support_layers);
    CHECK(profile.max_layer_height == scaled_z(0.2));
    for (const LayerOutline &l : layers) {
        CHECK(contained(l.hard, profile.shadow));
        CHECK(contained(l.soft, profile.shadow));
    }
}

TEST_CASE("An arrange item takes the hull of its footprint in the frame without Z rotation", "[Footprint]")
{
    // An L of two squares: its hull is larger than either square, and arrange stores the item with
    // its Z rotation removed, so the hull is turned back by the item's rotation.
    FootprintProfile profile;
    profile.shadow = union_ex(union_ex(square(0., 0., 10.), square(10., 0., 10.)), square(0., 10., 10.));
    arrangement::ArrangePolygon item;
    item.rotation         = PI / 2.;
    item.has_tree_support = true;
    item.brim_width       = 24.;

    apply_footprint(item, profile);

    CHECK(item.has_footprint);
    CHECK_FALSE(item.has_tree_support);
    CHECK(item.brim_width == 0.);
    ExPolygon placed = item.poly;
    placed.rotate(item.rotation);
    CHECK(contained(profile.shadow, { placed }));
    CHECK(contained({ placed }, { ExPolygon(Geometry::convex_hull(profile.shadow)) }));
}

TEST_CASE("An item without automatic spacing gets half the spacing, otherwise 1 mm", "[Footprint]")
{
    CHECK(footprint_inflation(mm(6.)) == mm(3.));
    CHECK(footprint_inflation(0) == mm(1.));
}

TEST_CASE("The layout check finds overlapping items on a bed and nothing else", "[Footprint]")
{
    // An L-shaped footprint: its hull covers the corner the L leaves free.
    FootprintProfile profile;
    profile.shadow = union_ex(union_ex(square(0., 0., 10.), square(10., 0., 10.)), square(0., 10., 10.));
    const FootprintOf footprint_of = [&](int) { return FootprintLookup{ &profile, 0. }; };
    auto footprint_at = [&](double x, double y, int bed, double inflation = 0.) {
        arrangement::ArrangePolygon item;
        apply_footprint(item, profile);
        item.translation = Point(mm(x), mm(y));
        item.bed_idx     = bed;
        item.inflation   = mm(inflation);
        return item;
    };
    auto box_at = [&](double x, double y, double size, int bed) {
        arrangement::ArrangePolygon item;
        item.poly        = square(0., 0., size).front();
        item.translation = Point(mm(x), mm(y));
        item.bed_idx     = bed;
        return item;
    };

    SECTION("touching footprints don't collide")
    {
        CHECK(layout_collisions({ footprint_at(0., 0., 0), footprint_at(20., 0., 0) }, {}, footprint_of).empty());
    }
    SECTION("overlapping footprints do")
    {
        CHECK(layout_collisions({ footprint_at(0., 0., 0), footprint_at(19., 0., 0) }, {}, footprint_of).size() == 2);
    }
    SECTION("inflation counts")
    {
        CHECK(layout_collisions({ footprint_at(0., 0., 0, 1.), footprint_at(21.5, 0., 0, 1.) }, {}, footprint_of).size() == 2);
    }
    SECTION("footprints on different beds don't collide")
    {
        CHECK(layout_collisions({ footprint_at(0., 0., 0), footprint_at(5., 0., 1) }, {}, footprint_of).empty());
    }
    SECTION("a box in the free corner of the L doesn't collide with the footprint, only with its hull")
    {
        CHECK(layout_collisions({ footprint_at(0., 0., 0) }, { box_at(12., 12., 5., 0) }, footprint_of).empty());
    }
    SECTION("a fixed item on the same bed collides")
    {
        const std::vector<size_t> hits = layout_collisions({ footprint_at(0., 0., 0), footprint_at(40., 0., 0) },
                                                           { box_at(42., 2., 2., 0) }, footprint_of);
        REQUIRE(hits.size() == 1);
        CHECK(hits.front() == 1);
    }
    SECTION("an exclusion volume above a short part doesn't collide")
    {
        arrangement::ArrangePolygon part = footprint_at(0., 0., 0);
        part.has_z_range = true;
        part.z_min       = 0.;
        part.z_max       = 10.;
        arrangement::ArrangePolygon volume = box_at(2., 2., 5., 0);
        volume.is_bed_exclusion = true;
        volume.has_z_range      = true;
        volume.z_min            = 20.;
        volume.z_max            = 30.;
        CHECK(layout_collisions({ part }, { volume }, footprint_of).empty());
    }
}

TEST_CASE("The footprint cache drops the least recently used profile when full", "[Footprint]")
{
    FootprintCache cache(2);
    auto           profile = std::make_shared<const FootprintProfile>();
    cache.insert(1, profile);
    cache.insert(2, profile);
    REQUIRE(cache.find(1) != nullptr); // 1 is now the most recently used
    cache.insert(3, profile);

    CHECK(cache.size() == 2);
    CHECK(cache.find(1) != nullptr);
    CHECK(cache.find(2) == nullptr);
    CHECK(cache.find(3) != nullptr);
}
