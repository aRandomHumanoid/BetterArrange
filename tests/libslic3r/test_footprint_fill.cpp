#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/FootprintArrange/Footprint.hpp"
#include "libslic3r/FootprintArrange/FootprintArrange.hpp"
#include "libslic3r/FootprintArrange/FootprintFill.hpp"
#include "libslic3r/Polygon.hpp"

#include <cmath>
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

// A part printing `outline` 5 mm high, with `brim` around its first layer.
FootprintProfile prism(const ExPolygons &outline, const ExPolygons &brim = {})
{
    std::vector<LayerOutline> layers;
    for (double z = 0.; z < 5. - EPSILON; z += 1.)
        layers.push_back({ scaled_z(z), scaled_z(z + 1.), outline, {}, false });
    return make_profile(std::move(layers), brim, BandParams{});
}

struct Filled
{
    arrangement::ArrangePolygons on_plate;
    FootprintOf                  footprint_of;
};

// Fills a 100 mm bed with copies of the part, around `fixed` and outside `excluded`, the
// prototype's instances `instances`.
Filled fill(const FootprintProfile &profile, bool rotations, const LayerAware *layer_aware = nullptr,
            const arrangement::ArrangePolygons &fixed = {}, const arrangement::ArrangePolygons &excluded = {},
            const arrangement::ArrangePolygons &instances = {})
{
    FillRequest request;
    request.footprint_of           = [&profile](int) { return FootprintLookup{ &profile, 0. }; };
    request.layer_aware            = layer_aware;
    request.prototype.footprint_id = 0;
    request.prototype.bed_idx      = 0;
    request.prototype.priority     = 1;
    apply_footprint(request.prototype, profile, layer_aware);
    request.instances              = instances;
    request.fixed                  = fixed;
    request.bed                    = square(0., 0., 100.).front().contour;
    request.params.allow_rotations = rotations;
    request.params.excluded_regions = excluded;
    Filled out{ {}, request.footprint_of };
    for (const arrangement::ArrangePolygon &item : fill_bed(request))
        if (item.bed_idx == 0)
            out.on_plate.push_back(item);
    return out;
}

} // namespace

TEST_CASE("Fill Bed packs square parts in a grid that fills the bed", "[FootprintFill]")
{
    // 10 mm squares 2 mm apart, 1 mm from the bed's edge: 8 by 8.
    const FootprintProfile profile = prism(square(0., 0., 10.));
    const Filled           filled  = fill(profile, false);
    CHECK(filled.on_plate.size() == 64);
    CHECK(layout_collisions(filled.on_plate, {}, filled.footprint_of).empty());
    const BoundingBox bed(Point(0, 0), Point(mm(100.), mm(100.)));
    for (const arrangement::ArrangePolygon &item : filled.on_plate) {
        BoundingBox box = get_extents(profile.shadow);
        box.translate(item.translation);
        box.offset(item.inflation);
        CHECK(bed.contains(box.min));
        CHECK(bed.contains(box.max));
        CHECK(item.rotation == 0.);
    }
}

TEST_CASE("Fill Bed turns copies by quarter turns only when rotations are allowed", "[FootprintFill]")
{
    // A right triangle: two of them, one turned half way round, make a rectangle.
    const FootprintProfile profile = prism({ ExPolygon(Polygon({ { 0, 0 }, { mm(40.), 0 }, { 0, mm(30.) } })) });
    const Filled           fixed   = fill(profile, false);
    const Filled           turned  = fill(profile, true);
    CHECK(layout_collisions(fixed.on_plate, {}, fixed.footprint_of).empty());
    CHECK(layout_collisions(turned.on_plate, {}, turned.footprint_of).empty());
    CHECK(turned.on_plate.size() > fixed.on_plate.size());
    for (const arrangement::ArrangePolygon &item : fixed.on_plate)
        CHECK(item.rotation == 0.);
    for (const arrangement::ArrangePolygon &item : turned.on_plate) {
        const double quarters = item.rotation / (PI / 2.);
        CHECK(std::abs(quarters - std::round(quarters)) < 1e-9);
    }
}

TEST_CASE("Fill Bed keeps copies clear of the parts that stay", "[FootprintFill]")
{
    const FootprintProfile      profile = prism(square(0., 0., 10.));
    arrangement::ArrangePolygon other;
    other.poly      = square(35., 35., 30.).front();
    other.bed_idx   = 0;
    other.inflation = mm(1.);
    const Filled filled = fill(profile, false, nullptr, { other });
    CHECK(filled.on_plate.size() < 64);
    CHECK(filled.on_plate.size() >= 64 - 16);
    CHECK(layout_collisions(filled.on_plate, { other }, filled.footprint_of).empty());
}

TEST_CASE("Brims printing alike may overlap, nothing else may", "[FootprintFill]")
{
    // 10 mm squares with 5 mm brims.
    const ExPolygons brim    = diff_ex(square(-5., -5., 20.), square(0., 0., 10.));
    FootprintProfile profile = prism(square(0., 0., 10.), brim);
    profile.brim_signature   = 7;
    FootprintProfile other   = profile;
    other.brim_signature     = 8;
    LayerAware layer_aware;
    layer_aware.several_filaments = false;
    const auto placed = [&](const FootprintProfile &p, int id, double x) {
        arrangement::ArrangePolygon item;
        item.footprint_id = id;
        item.bed_idx      = 0;
        apply_footprint(item, p, &layer_aware);
        item.translation = Point(mm(x), 0);
        item.inflation   = mm(1.);
        return item;
    };
    const FootprintOf alike = [&](int) { return FootprintLookup{ &profile, 0. }; };
    const FootprintOf apart = [&](int id) { return FootprintLookup{ id == 0 ? &profile : &other, 0. }; };

    SECTION("brims overlap, bodies apart")
    {
        CHECK(layout_collisions({ placed(profile, 0, 0.), placed(profile, 1, 18.) }, {}, alike, &layer_aware).empty());
        CHECK(layout_collisions({ placed(profile, 0, 0.), placed(profile, 1, 18.) }, {}, alike).size() == 2);
    }
    SECTION("a body on the other's brim")
    {
        CHECK(layout_collisions({ placed(profile, 0, 0.), placed(profile, 1, 14.) }, {}, alike, &layer_aware).size() == 2);
    }
    SECTION("brims printing differently")
    {
        CHECK(layout_collisions({ placed(profile, 0, 0.), placed(other, 1, 18.) }, {}, apart, &layer_aware).size() == 2);
    }
    SECTION("Fill Bed overlaps the brims")
    {
        const Filled merged = fill(profile, false, &layer_aware), separate = fill(profile, false);
        CHECK(layout_collisions(merged.on_plate, {}, merged.footprint_of, &layer_aware).empty());
        CHECK(layout_collisions(separate.on_plate, {}, separate.footprint_of).empty());
        CHECK(merged.on_plate.size() > separate.on_plate.size());
    }
}

TEST_CASE("Fill Bed keeps copies out of excluded areas", "[FootprintFill]")
{
    const FootprintProfile      profile = prism(square(0., 0., 10.));
    arrangement::ArrangePolygon excluded;
    excluded.poly = square(0., 0., 40.).front();
    const Filled filled = fill(profile, false, nullptr, {}, { excluded });
    CHECK(filled.on_plate.size() >= 64 - 16);
    for (const arrangement::ArrangePolygon &item : filled.on_plate) {
        ExPolygons outline = profile.shadow;
        for (ExPolygon &e : outline)
            e.translate(item.translation);
        CHECK(intersection_ex(outline, square(0., 0., 40.)).empty());
    }
}

TEST_CASE("Fill Bed nests instances turned otherwise than the prototype", "[FootprintFill]")
{
    const FootprintProfile      profile = prism({ ExPolygon(Polygon({ { 0, 0 }, { mm(20.), 0 }, { 0, mm(10.) } })) });
    arrangement::ArrangePolygon turned;
    turned.footprint_id = 0;
    turned.bed_idx      = 0;
    turned.priority     = 1;
    apply_footprint(turned, profile, nullptr);
    turned.rotation = PI / 2.;
    const Filled filled = fill(profile, false, nullptr, {}, {}, { turned });
    REQUIRE(filled.on_plate.size() > 2);
    CHECK(layout_collisions(filled.on_plate, {}, filled.footprint_of).empty());
    // The instance keeps its turn.
    CHECK(filled.on_plate[1].rotation == PI / 2.);
}

TEST_CASE("Fill Bed stops at the copies asked for, the lowest", "[FootprintFill]")
{
    // 10 mm squares 12 mm apart: 20 copies are the lowest two rows of 8 and 4 of the third.
    const FootprintProfile profile = prism(square(0., 0., 10.));
    FillRequest            request;
    request.footprint_of           = [&profile](int) { return FootprintLookup{ &profile, 0. }; };
    request.prototype.footprint_id = 0;
    request.prototype.bed_idx      = 0;
    request.prototype.priority     = 1;
    apply_footprint(request.prototype, profile, nullptr);
    request.bed        = square(0., 0., 100.).front().contour;
    request.max_copies = 20;
    arrangement::ArrangePolygons on_plate;
    for (const arrangement::ArrangePolygon &item : fill_bed(request))
        if (item.bed_idx == 0)
            on_plate.push_back(item);
    CHECK(on_plate.size() == 20);
    CHECK(layout_collisions(on_plate, {}, request.footprint_of).empty());
    for (const arrangement::ArrangePolygon &item : on_plate)
        CHECK(item.translation.y() < mm(30.));
}
