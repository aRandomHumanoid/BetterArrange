#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/FootprintArrange/Footprint.hpp"
#include "libslic3r/FootprintArrange/FootprintPrint.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <vector>

using namespace Slic3r;
using namespace Slic3r::footprint;

namespace {

double mm(double v) { return v / SCALING_FACTOR; }

// A 10 mm square stem, 20 mm tall, under a 30 mm square cap 5 mm thick: the cap overhangs the stem
// by 10 mm on every side and needs support. The stem spans 0..10 mm in X and Y.
TriangleMesh mushroom()
{
    TriangleMesh mesh = make_cube(10., 10., 20.);
    TriangleMesh cap  = make_cube(30., 30., 5.);
    cap.translate(-10.f, -10.f, 20.f);
    mesh.merge(cap);
    return mesh;
}

DynamicPrintConfig config_with(std::initializer_list<ConfigBase::SetDeserializeItem> items)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({ { "enable_support", "1" }, { "support_type", "normal(auto)" }, { "layer_height", "0.2" },
                                    { "initial_layer_print_height", "0.2" }, { "brim_type", "no_brim" }, { "skirt_loops", "0" } });
    config.set_deserialize_strict(items);
    return config;
}

// A model with `mesh` as one object, its one instance standing on the bed at (x, y).
std::unique_ptr<Model> one_object(const TriangleMesh &mesh, double x, double y)
{
    auto         model  = std::make_unique<Model>();
    ModelObject *object = model->add_object();
    object->add_volume(mesh);
    object->add_instance()->set_offset(Vec3d(x, y, 0.));
    object->ensure_on_bed();
    return model;
}

FootprintProfile profile_of(const Model &model, const DynamicPrintConfig &config)
{
    const ModelObject &object = *model.objects.front();
    return FootprintSource(object, *object.instances.front(), config).build(BandParams{});
}

double total_area(const ExPolygons &expolygons)
{
    double a = 0.;
    for (const ExPolygon &e : expolygons)
        a += e.area();
    return a;
}


// The least area, in mm², of a printed layer that a band enclosing its height leaves uncovered, or
// nothing when no band encloses its height.
std::optional<double> uncovered_mm2(const FootprintProfile &profile, const LayerOutline &l)
{
    std::optional<double> least;
    for (const FootprintBand &band : profile.bands)
        if (band.z_lo <= l.z_lo && l.z_hi <= band.z_hi) {
            const double area = std::abs(total_area(diff_ex(l.hard, band.hard))) + std::abs(total_area(diff_ex(l.soft, band.soft)));
            least             = std::min(least.value_or(area), area);
        }
    return least ? std::optional<double>(*least / (mm(1.) * mm(1.))) : std::nullopt;
}

// Slices `model` as a plate would and checks each printed layer and the brim against `profile`.
void check_printed_inside(const Model &model, const DynamicPrintConfig &config, const FootprintProfile &profile)
{
    Print print;
    print.set_status_silent();
    print.apply(model, config);
    print.process();
    REQUIRE(print.objects().size() == 1);
    const PrintObject &object = *print.objects().front();
    for (const LayerOutline &printed : extract_layers(object)) {
        CAPTURE(unscaled(printed.z_lo), unscaled(printed.z_hi), printed.support);
        const std::optional<double> uncovered = uncovered_mm2(profile, printed);
        REQUIRE(uncovered.has_value());
        CHECK(*uncovered < 0.0001);
    }
    CHECK(std::abs(total_area(diff_ex(extract_brim(object), profile.bands.front().brim))) / (mm(1.) * mm(1.)) < 0.0001);
}

ExPolygons soft_below(const FootprintProfile &profile, double z)
{
    ExPolygons soft;
    for (const FootprintBand &band : profile.bands)
        if (band.z_hi <= scaled_z(z))
            append(soft, band.soft);
    return union_ex(soft);
}

} // namespace

TEST_CASE("A footprint holds the part's body as hard outline and its support as soft outline", "[Footprint]")
{
    const auto model = one_object(mushroom(), 100., 100.);

    const FootprintProfile profile = profile_of(*model, config_with({}));

    REQUIRE_FALSE(profile.empty());
    // The first layer is the stem: about 10 mm square.
    const BoundingBox first = get_extents(profile.bands.front().hard);
    CHECK(first.size().x() > mm(9.));
    CHECK(first.size().x() < mm(11.));
    // Under the cap, support fills most of the 30 mm square around the stem.
    const BoundingBox support = get_extents(soft_below(profile, 20.));
    CHECK(support.size().x() > mm(25.));
    CHECK(support.size().y() > mm(25.));
    CHECK(profile.max_layer_height == scaled_z(0.2));
    CHECK_FALSE(profile.support_layers.empty());
}

TEST_CASE("The first band carries the brim when the part has one", "[Footprint]")
{
    const auto model = one_object(make_cube(10., 10., 10.), 100., 100.);

    SECTION("a 5 mm outer brim")
    {
        const FootprintProfile profile = profile_of(*model, config_with({ { "enable_support", "0" }, { "brim_type", "outer_only" },
                                                                          { "brim_width", "5" } }));
        REQUIRE_FALSE(profile.empty());
        // 10 mm of part plus at least 4.5 mm of brim on each side.
        CHECK(get_extents(profile.bands.front().brim).size().x() > mm(19.));
    }
    SECTION("no brim")
    {
        const FootprintProfile profile = profile_of(*model, config_with({ { "enable_support", "0" }, { "brim_type", "no_brim" } }));
        REQUIRE_FALSE(profile.empty());
        CHECK(profile.bands.front().brim.empty());
    }
}

TEST_CASE("A raft fills the first band with soft outline under no hard outline", "[Footprint]")
{
    const auto model = one_object(make_cube(10., 10., 10.), 100., 100.);

    const FootprintProfile profile = profile_of(*model, config_with({ { "raft_layers", "3" } }));

    REQUIRE_FALSE(profile.empty());
    CHECK(profile.bands.front().hard.empty());
    CHECK(total_area(profile.bands.front().soft) > mm(10.) * mm(10.));
}

TEST_CASE("What a part prints anywhere inside the bed lies inside its footprint", "[Footprint]")
{
    // The cap spans -10..20 mm around the stem and the brim adds 5 mm more, so at 20 mm the part
    // stands close to the bed's corner without reaching past it.
    const double             x      = GENERATE(20., 128.);
    const std::string        type   = GENERATE(as<std::string>{}, "normal(auto)", "tree(auto)");
    const DynamicPrintConfig config = config_with({ { "support_type", type }, { "brim_type", "outer_only" }, { "brim_width", "5" } });
    const auto               model  = one_object(mushroom(), x, x);
    CAPTURE(x, type);

    check_printed_inside(*model, config, profile_of(*model, config));
}

TEST_CASE("Normal support clipped by the bed edge stays inside its footprint", "[Footprint]")
{
    // At 5 mm the cap reaches 5 mm past the bed's corner; the bed edge only cuts normal support
    // and brim away. (Tree support routes around the edge instead, which is why arrange keeps every
    // footprint inside the bed.)
    const DynamicPrintConfig config = config_with({ { "brim_type", "outer_only" }, { "brim_width", "5" } });
    const auto               model  = one_object(mushroom(), 5., 5.);

    check_printed_inside(*model, config, profile_of(*model, config));
}

TEST_CASE("A short part under an overhang is not reported as too close", "[Footprint]")
{
    // A 6 mm cube 4 mm tall under the cap's corner, 3 mm beside the stem: their outlines overlap,
    // but the cap starts 16 mm above the cube.
    const DynamicPrintConfig config = config_with({ { "enable_support", "0" } });
    Model                    model;
    ModelObject             *mushroom_object = model.add_object();
    mushroom_object->add_volume(mushroom());
    mushroom_object->add_instance()->set_offset(Vec3d(100., 100., 0.));
    ModelObject *cube_object = model.add_object();
    cube_object->add_volume(make_cube(6., 6., 4.));
    ModelInstance *cube = cube_object->add_instance();
    for (ModelObject *object : model.objects)
        object->ensure_on_bed();

    // The cap's corner: the stem starts 10 mm further in.
    const Vec3d corner = mushroom_object->instance_bounding_box(0).min;
    auto        too_close = [&](double inset) {
        cube->set_offset(Vec3d(corner.x() + inset, corner.y() + inset, 0.));
        Print print;
        print.apply(model, config);
        std::vector<StringObjectException> warnings;
        print.validate(&warnings);
        return std::any_of(warnings.begin(), warnings.end(),
                           [](const StringObjectException &w) { return w.string.find("too close") != std::string::npos; });
    };

    CHECK_FALSE(too_close(1.)); // under the cap, 3 mm from the stem
    CHECK(too_close(12.));      // on the stem
}

TEST_CASE("A footprint key ignores where the part stands but not what changes its geometry", "[Footprint]")
{
    const DynamicPrintConfig config   = config_with({});
    const auto               model    = one_object(mushroom(), 50., 50.);
    ModelObject             &object   = *model->objects.front();
    const ModelInstance     &original = *object.instances.front();
    ModelInstance           *moved    = object.add_instance(original);
    moved->set_offset(Vec3d(150., 20., 0.));
    ModelInstance *turned = object.add_instance(original);
    turned->set_rotation(Z, PI / 2.);

    const uint64_t key = FootprintSource(object, original, config).key();

    CHECK(FootprintSource(object, *moved, config).key() == key);
    CHECK(FootprintSource(object, *turned, config).key() != key);
    CHECK(FootprintSource(object, original, config_with({ { "layer_height", "0.1" } })).key() != key);
    CHECK(FootprintSource(object, original, config, PlateInputs{ true }).key() != key);
}
