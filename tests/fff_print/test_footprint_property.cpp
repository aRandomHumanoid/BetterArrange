#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>

#include "libslic3r/Arrange.hpp"
#include "libslic3r/FootprintArrange/FootprintArrange.hpp"
#include "libslic3r/FootprintArrange/FootprintPrint.hpp"
#include "libslic3r/FootprintArrange/RasterNester.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <cstdlib>
#include <random>
#include <sstream>
#include <string>
#include <vector>

using namespace Slic3r;

namespace {

TriangleMesh box(double x, double y, double z, double w, double d, double h)
{
    TriangleMesh mesh = make_cube(w, d, h);
    mesh.translate(float(x), float(y), float(z));
    return mesh;
}

// A random part: a box, a mushroom, an L-block or a T with a side arm. Its overhangs need support.
TriangleMesh random_part(std::mt19937 &rng, std::string &kind)
{
    std::uniform_real_distribution<double> size(6., 24.), height(4., 24.);
    TriangleMesh mesh;
    switch (rng() % 4) {
    case 0:
        kind = "box";
        mesh = box(0., 0., 0., size(rng), size(rng), height(rng));
        break;
    case 1: {
        kind = "mushroom";
        const double stem = size(rng) / 2., cap = stem + size(rng), h = height(rng);
        mesh = box(0., 0., 0., stem, stem, h);
        mesh.merge(box(-(cap - stem) / 2., -(cap - stem) / 2., h, cap, cap, 3.));
        break;
    }
    case 2: {
        kind = "L";
        const double w = size(rng) + 6., arm = w / 3.;
        mesh = box(0., 0., 0., w, arm, height(rng) / 2. + 2.);
        mesh.merge(box(0., arm, 0., arm, w - arm, height(rng) / 2. + 2.));
        break;
    }
    default: {
        kind = "T";
        const double pillar = size(rng) / 2. + 2., h = height(rng) + 4.;
        mesh = box(0., 0., 0., pillar, pillar, h);
        mesh.merge(box(pillar, 0., h - 3., size(rng), pillar, 3.));
        break;
    }
    }
    return mesh;
}

template<class T> const T &pick(std::mt19937 &rng, const std::vector<T> &values) { return values[rng() % values.size()]; }

} // namespace

// Design doc, section 9 ("Property test"): random parts and settings, arranged by their footprints
// and sliced, print without G-code conflicts. FOOTPRINT_PROPERTY_SEEDS sets how many seeds run, and
// FOOTPRINT_PROPERTY_FIRST the first.
TEST_CASE("Random parts arranged by their footprints print without conflicts", "[Footprint][Property]")
{
    const char *seeds_text = std::getenv("FOOTPRINT_PROPERTY_SEEDS");
    const int   seeds      = seeds_text != nullptr ? std::atoi(seeds_text) : 6;
    const char *first_text = std::getenv("FOOTPRINT_PROPERTY_FIRST");
    const int   first      = first_text != nullptr ? std::atoi(first_text) : 0;
    const int   seed       = GENERATE_COPY(range(first, first + seeds));
    std::mt19937 rng(unsigned(seed) * 7919u + 17u);

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    const std::string  support_type = pick<std::string>(rng, { "normal(auto)", "tree(auto)" });
    config.set_deserialize_strict({
        { "enable_support", pick<std::string>(rng, { "0", "1", "1" }) },
        { "support_type", support_type },
        { "raft_layers", pick<std::string>(rng, { "0", "0", "2" }) },
        { "brim_type", pick<std::string>(rng, { "no_brim", "outer_only", "auto_brim" }) },
        { "support_interface_top_layers", pick<std::string>(rng, { "0", "2" }) },
        { "support_expansion", pick<std::string>(rng, { "0", "2" }) },
        { "support_merge_across_objects", pick<std::string>(rng, { "0", "1" }) },
        { "layer_height", pick<std::string>(rng, { "0.2", "0.28" }) },
        { "initial_layer_print_height", "0.2" },
        { "skirt_loops", "0" },
    });
    std::ostringstream settings;
    settings << "seed " << seed << ": support " << config.opt_bool("enable_support") << " " << support_type << ", raft "
             << config.opt_int("raft_layers") << ", brim " << config.opt_serialize("brim_type") << ", merge "
             << config.opt_bool("support_merge_across_objects");

    Model model;
    const size_t num_objects = 3 + rng() % 4;
    for (size_t i = 0; i < num_objects; ++i) {
        std::string  kind;
        ModelObject *object = model.add_object();
        object->add_volume(random_part(rng, kind));
        object->name = kind + std::to_string(i);
        settings << ", " << object->name;
        for (size_t copies = 1 + rng() % 2; copies > 0; --copies)
            object->add_instance()->set_offset(Vec3d(100., 100., 0.));
        object->ensure_on_bed();
    }
    INFO(settings.str());

    // Profiles, one per object: instances share theirs.
    std::vector<footprint::FootprintProfile> profiles;
    for (const ModelObject *object : model.objects)
        profiles.push_back(footprint::FootprintSource(*object, *object->instances.front(), config).build({}));
    const footprint::FootprintOf footprint_of = [&profiles](int id) { return footprint::FootprintLookup{ &profiles[size_t(id)], 0. }; };

    footprint::LayerAware layer_aware;
    layer_aware.merge_supports    = config.opt_bool("support_merge_across_objects");
    layer_aware.several_filaments = false;
    arrangement::ArrangePolygons items;
    std::vector<ModelInstance *> instances;
    for (size_t i = 0; i < model.objects.size(); ++i)
        for (ModelInstance *instance : model.objects[i]->instances) {
            arrangement::ArrangePolygon item;
            item.footprint_id = int(i);
            item.itemid       = int(items.size());
            item.bed_idx      = 0;
            footprint::apply_footprint(item, profiles[i], &layer_aware);
            item.inflation = footprint::footprint_inflation(scaled<coord_t>(2.));
            items.push_back(std::move(item));
            instances.push_back(instance);
        }
    arrangement::ArrangeParams params;
    params.min_obj_distance = scaled<coord_t>(2.);
    const Polygon bed({ { 0, 0 }, { scaled<coord_t>(250.), 0 }, { scaled<coord_t>(250.), scaled<coord_t>(250.) }, { 0, scaled<coord_t>(250.) } });
    footprint::raster_arrange(items, {}, bed, params, footprint_of);
    CHECK(footprint::layout_collisions(items, {}, footprint_of, &layer_aware).empty());

    // Slice the first plate with the parts where the nester put them; the others leave the model.
    for (size_t k = 0; k < items.size(); ++k) {
        REQUIRE(items[k].is_arranged());
        if (items[k].bed_idx == 0)
            instances[k]->set_offset(Vec3d(unscale<double>(items[k].translation.x()), unscale<double>(items[k].translation.y()),
                                           instances[k]->get_offset(Z)));
        else
            instances[k]->set_offset(Vec3d(1000., 1000., 0.));
    }
    for (ModelObject *object : model.objects)
        for (size_t k = object->instances.size(); k > 0; --k)
            if (object->instances[k - 1]->get_offset(X) > 900.)
                object->delete_instance(k - 1);
    Print print;
    print.apply(model, config);
    print.process();
    const ConflictResultOpt conflict = print.get_conflict_result();
    INFO("conflict between " << (conflict ? conflict->_objName1 + " and " + conflict->_objName2 + " at " + std::to_string(conflict->_height) : std::string()));
    CHECK_FALSE(conflict.has_value());
}
