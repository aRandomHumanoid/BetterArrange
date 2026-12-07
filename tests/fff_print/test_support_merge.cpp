#include <catch2/catch_test_macros.hpp>

#include "libslic3r/Arrange.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/FootprintArrange/FootprintArrange.hpp"
#include "libslic3r/FootprintArrange/FootprintPrint.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Support/SupportMerge.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <initializer_list>
#include <set>
#include <sstream>
#include <string>

#include "test_helpers.hpp"

using namespace Slic3r;

namespace {

// A 10 mm square stem, `stem` mm tall, under a 30 mm square cap 5 mm thick, which needs support.
TriangleMesh mushroom(double stem = 20.)
{
    TriangleMesh mesh = make_cube(10., 10., stem);
    TriangleMesh cap  = make_cube(30., 30., 5.);
    cap.translate(-10.f, -10.f, float(stem));
    mesh.merge(cap);
    return mesh;
}

DynamicPrintConfig mushroom_config(std::initializer_list<ConfigBase::SetDeserializeItem> items)
{
    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({ { "enable_support", "1" }, { "support_type", "normal(auto)" }, { "support_expansion", "3" },
                                    { "layer_height", "0.2" }, { "initial_layer_print_height", "0.2" }, { "brim_type", "no_brim" },
                                    { "skirt_loops", "0" }, { "gcode_label_objects", "1" } });
    config.set_deserialize_strict(items);
    return config;
}

// Two copies of the mushroom whose caps are 2 mm apart. Their support, grown 3 mm past the caps,
// overlaps in a 4 mm strip between them.
void process_two_mushrooms(Print &print, Model &model, std::initializer_list<ConfigBase::SetDeserializeItem> items)
{
    const DynamicPrintConfig config = mushroom_config(items);

    ModelObject *object = model.add_object();
    object->add_volume(mushroom());
    object->add_instance()->set_offset(Vec3d(100., 100., 0.));
    object->add_instance()->set_offset(Vec3d(132., 100., 0.));
    object->ensure_on_bed();
    print.apply(model, config);
    print.process();
}

template<class Visit> void for_each_extrusion(const ExtrusionEntityCollection &collection, Visit &&visit)
{
    for (const ExtrusionEntity *entity : collection.entities)
        if (const auto *child = dynamic_cast<const ExtrusionEntityCollection *>(entity))
            for_each_extrusion(*child, visit);
        else
            visit(*entity);
}

// The length of support the print extrudes, in mm: every instance's own support but what shared
// support prints instead, and the shared support.
double printed_support_length(const Print &print)
{
    double length = 0.;
    for (const PrintObject *object : print.objects())
        for (const SupportLayer *layer : object->support_layers()) {
            const SharedSupportLayer *shared = print.shared_supports().at(layer->print_z);
            for (const PrintInstance &instance : object->instances()) {
                const ExtrusionSet suppressed = shared != nullptr ? suppressed_support(*shared, instance) : ExtrusionSet{};
                for_each_extrusion(layer->support_fills, [&](const ExtrusionEntity &e) {
                    if (!is_suppressed(&suppressed, e))
                        length += e.length();
                });
            }
        }
    for (const SharedSupportLayer &layer : print.shared_supports().layers())
        for (const SharedSupportRegion &region : layer.regions)
            for_each_extrusion(region.fills, [&](const ExtrusionEntity &e) { length += e.length(); });
    return unscale<double>(length);
}

} // namespace

TEST_CASE("Overlapping support bases of two instances print once", "[SupportMerge]")
{
    // Merging makes support layers follow the object layers; the print without it does so too, to compare.
    Print off_print, on_print;
    Model off_model, on_model;
    process_two_mushrooms(off_print, off_model, { { "independent_support_layer_height", "0" } });
    process_two_mushrooms(on_print, on_model, { { "support_merge_across_objects", "1" } });

    CHECK(off_print.shared_supports().empty());
    REQUIRE_FALSE(on_print.shared_supports().empty());

    SECTION("each replaced extrusion is plain base and lies inside the region that replaces it")
    {
        size_t layers_with_both = 0;
        for (const SharedSupportLayer &layer : on_print.shared_supports().layers())
            for (const SharedSupportRegion &region : layer.regions) {
                REQUIRE_FALSE(region.fills.empty());
                layers_with_both += region.replaced.size() == 2;
                ExPolygons area = region.area;
                translate(area, region.instance->shift);
                const ExPolygons grown = offset_ex(area, scaled<float>(0.1) + SCALED_EPSILON);
                for (const ReplacedSupport &replaced : region.replaced)
                    for (const ExtrusionEntity *e : replaced.extrusions) {
                        CHECK(e->role() == erSupportMaterial);
                        Polylines lines = e->as_polylines();
                        for (Polyline &line : lines)
                            line.translate(replaced.instance->shift);
                        CHECK(diff_pl(lines, grown).empty());
                    }
                for_each_extrusion(region.fills, [](const ExtrusionEntity &e) { CHECK(e.role() == erSupportMaterial); });
            }
        CHECK(layers_with_both > 50);
    }

    SECTION("less support is extruded")
    {
        const double off = printed_support_length(off_print);
        const double on  = printed_support_length(on_print);
        INFO("support extruded: " << off << " mm apart, " << on << " mm merged");
        CHECK(on < 0.98 * off);
    }
}

TEST_CASE("Shared support prints outside every object's label", "[SupportMerge]")
{
    Print print;
    Model model;
    process_two_mushrooms(print, model, { { "support_merge_across_objects", "1" } });
    const std::string gcode = Test::gcode(print);

    std::istringstream lines(gcode);
    bool               in_object = false;
    size_t             shared    = 0;
    for (std::string line; std::getline(lines, line);) {
        if (line.rfind("; printing object", 0) == 0)
            in_object = true;
        else if (line.rfind("; stop printing object", 0) == 0)
            in_object = false;
        else if (line == "; printing shared support") {
            CHECK_FALSE(in_object);
            ++shared;
        }
    }
    CHECK(shared > 50);
}

TEST_CASE("Supports merge only when asked and printing by layer", "[SupportMerge]")
{
    SECTION("off by default, and the G-code does not mention it")
    {
        Print print;
        Model model;
        process_two_mushrooms(print, model, {});
        CHECK(print.shared_supports().empty());
        const std::string gcode = Test::gcode(print);
        CHECK(gcode.find("shared support") == std::string::npos);
        CHECK(gcode.find("support_merge_across_objects") == std::string::npos);
    }
    SECTION("not by object")
    {
        Print print;
        Model model;
        process_two_mushrooms(print, model, { { "support_merge_across_objects", "1" }, { "print_sequence", "by object" } });
        CHECK(print.shared_supports().empty());
    }
    SECTION("not with tree supports drawn by the slim, strong and hybrid styles")
    {
        Print print;
        Model model;
        process_two_mushrooms(print, model,
                              { { "support_merge_across_objects", "1" }, { "support_type", "tree(auto)" }, { "support_style", "tree_hybrid" } });
        CHECK(print.shared_supports().empty());
    }
}

TEST_CASE("Arranged by footprints, parts whose supports merge stand closer and print without conflicts", "[SupportMerge]")
{
    // Without support interfaces, the support under each cap is plain base all the way up, grown 3 mm
    // past the cap. Merging lets one cap stand over the other's grown base instead of beside it.
    const DynamicPrintConfig config = mushroom_config({ { "support_merge_across_objects", "1" }, { "support_interface_top_layers", "0" },
                                                        { "support_interface_bottom_layers", "0" } });
    Model        model;
    ModelObject *object = model.add_object();
    object->add_volume(mushroom());
    object->add_instance()->set_offset(Vec3d(100., 100., 0.));
    object->add_instance()->set_offset(Vec3d(100., 100., 0.));
    object->ensure_on_bed();
    const footprint::FootprintProfile profile = footprint::FootprintSource(*object, *object->instances.front(), config).build({});
    REQUIRE(profile.merge_signature != 0);

    // The distance between the two copies' centres arranged with merging on or off, and the layout.
    const auto arranged = [&](bool merge) {
        footprint::LayerAware layer_aware;
        layer_aware.merge_supports    = merge;
        layer_aware.several_filaments = false;
        arrangement::ArrangePolygons items(2);
        for (size_t i = 0; i < items.size(); ++i) {
            items[i].bed_idx      = 0;
            items[i].itemid       = int(i);
            items[i].footprint_id = 0;
            items[i].inflation    = footprint::footprint_inflation(0);
            footprint::apply_footprint(items[i], profile, &layer_aware);
        }
        arrangement::ArrangeParams params;
        params.progressind = [](unsigned, std::string) {};
        arrangement::arrange(items, BoundingBox(Point(0, 0), Point(scaled<coord_t>(250.), scaled<coord_t>(250.))), params);
        REQUIRE(items[0].bed_idx == 0);
        REQUIRE(items[1].bed_idx == 0);
        const footprint::FootprintOf of = [&](int) { return footprint::FootprintLookup{ &profile, 0. }; };
        CHECK(footprint::layout_collisions(items, {}, of, &layer_aware).empty());
        return items;
    };
    const auto distance = [](const arrangement::ArrangePolygons &items) {
        return unscale<double>((items[0].translation - items[1].translation).cast<double>().norm());
    };
    const arrangement::ArrangePolygons apart = arranged(false), merged = arranged(true);
    INFO("centres " << distance(apart) << " mm apart without merging, " << distance(merged) << " mm with");
    CHECK(distance(merged) < distance(apart) - 2.);

    for (size_t i = 0; i < merged.size(); ++i)
        object->instances[i]->set_offset(Vec3d(unscale<double>(merged[i].translation.x()), unscale<double>(merged[i].translation.y()), 0.));
    object->ensure_on_bed();
    Print print;
    print.apply(model, config);
    print.process();
    CHECK_FALSE(print.shared_supports().empty());
    CHECK_FALSE(print.get_conflict_result().has_value());
}

TEST_CASE("Supports of different objects merge, as their layers follow the object layers", "[SupportMerge]")
{
    // Mushrooms of different heights 2 mm apart, their support grown 3 mm past the caps. With support
    // layers of their own height, the two objects' layers wouldn't line up and nothing would merge.
    const DynamicPrintConfig config = mushroom_config({ { "support_merge_across_objects", "1" } });
    REQUIRE(config.opt_bool("independent_support_layer_height"));
    Model        model;
    ModelObject *low = model.add_object();
    low->add_volume(mushroom(20.));
    low->add_instance()->set_offset(Vec3d(100., 100., 0.));
    ModelObject *high = model.add_object();
    high->add_volume(mushroom(27.));
    high->add_instance()->set_offset(Vec3d(132., 100., 0.));
    for (ModelObject *object : model.objects)
        object->ensure_on_bed();
    Print print;
    print.apply(model, config);
    print.process();

    CHECK_FALSE(print.config().independent_support_layer_height.value);
    size_t across = 0;
    for (const SharedSupportLayer &layer : print.shared_supports().layers())
        for (const SharedSupportRegion &region : layer.regions) {
            std::set<const PrintObject *> objects;
            for (const ReplacedSupport &replaced : region.replaced)
                objects.insert(replaced.instance->print_object);
            across += objects.size() == 2;
        }
    INFO(across << " layers merge the two objects' supports");
    CHECK(across > 50);
}
