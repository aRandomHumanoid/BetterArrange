#include "FootprintPrint.hpp"

#include "libslic3r/Layer.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintBase.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <cstring>
#include <set>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace Slic3r::footprint {

namespace {

class Hasher
{
public:
    template<class T> void add(const T &value)
    {
        static_assert(std::is_arithmetic_v<T> || std::is_enum_v<T>);
        uint64_t bits = 0;
        if constexpr (std::is_floating_point_v<T>) {
            const double d = value == T(0) ? 0. : double(value); // +0 and -0 hash alike
            std::memcpy(&bits, &d, sizeof bits);
        } else
            bits = static_cast<uint64_t>(value);
        mix(bits);
    }
    void add(std::string_view text)
    {
        mix(std::hash<std::string_view>{}(text));
        mix(text.size());
    }
    void add(const Transform3d &trafo)
    {
        for (int i = 0; i < 16; ++i)
            add(trafo.data()[i]);
    }
    uint64_t value() const { return m_state; }

private:
    static uint64_t splitmix(uint64_t x)
    {
        x += 0x9E3779B97F4A7C15ull;
        x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
        x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
        return x ^ (x >> 31);
    }
    void mix(uint64_t v) { m_state = splitmix(m_state ^ (v + 0x9E3779B97F4A7C15ull + (m_state << 6) + (m_state >> 2))); }

    uint64_t m_state = 0;
};

// Keys that only place things on the bed, or that the footprint print overrides.
const std::set<std::string> &placement_keys()
{
    static const std::set<std::string> keys{
        "printable_area", "extruder_printable_area", "bed_exclude_area", "bed_exclude_volumes",
        "extruder_bed_exclude_volumes", "wipe_tower_x", "wipe_tower_y", "wipe_tower_rotation_angle",
        "skirt_loops", "skirt_distance", "skirt_height", "skirt_type", "draft_shield", "enable_prime_tower",
    };
    return keys;
}

constexpr double bed_margin = 250.; // room around the part for any support or brim

// Moves the part away from the origin onto a bed of its own, and returns that bed's size.
Vec2d place_on_own_bed(const ModelObject &object, ModelInstance &instance)
{
    const BoundingBoxf3 box = object.instance_bounding_box(instance, true /* dont_translate */);
    instance.set_offset(Vec3d(bed_margin - box.min.x(), bed_margin - box.min.y(), instance.get_offset(Z)));
    return { box.size().x() + 2. * bed_margin, box.size().y() + 2. * bed_margin };
}

// Leaves nothing for the part's support or brim to be clipped against. Clipping on a real plate only
// ever removes geometry, so the result contains what prints at any position.
void isolate(DynamicPrintConfig &config, const Vec2d &bed_size, const PlateInputs &inputs)
{
    // Turning the prime tower off below must not change how the plate normalizes support layers.
    if (inputs.prime_tower_printed)
        config.set_key_value("independent_support_layer_height", new ConfigOptionBool(false));

    const std::vector<Vec2d> bed{ { 0., 0. }, { bed_size.x(), 0. }, bed_size, { 0., bed_size.y() } };
    const size_t             nozzles = config.option<ConfigOptionFloats>("nozzle_diameter")->values.size();
    config.set_key_value("printable_area", new ConfigOptionPoints(bed));
    // The brim clips against the per-extruder areas when they are set, otherwise against the
    // scene's bed, which this print isn't on.
    config.set_key_value("extruder_printable_area", new ConfigOptionPointsGroups(std::vector<std::vector<Vec2d>>(nozzles, bed)));
    config.set_key_value("bed_exclude_area", new ConfigOptionPoints{ Vec2d(0., 0.) });
    config.set_key_value("bed_exclude_volumes", new ConfigOptionString());
    config.set_key_value("extruder_bed_exclude_volumes", new ConfigOptionStrings(nozzles, std::string()));
    config.set_key_value("skirt_loops", new ConfigOptionInt(0));
    config.set_key_value("enable_prime_tower", new ConfigOptionBool(false));
    config.set_deserialize_strict("draft_shield", "disabled");
}

} // namespace

// ModelConfigObject hides the timestamp of the ModelConfig it is.
static auto timestamp(const ModelConfig &config) { return config.timestamp(); }

uint64_t object_key(const ModelObject &object, const Geometry::Transformation &trafo)
{
    Hasher h;
    h.add(object.id().id);
    h.add(timestamp(object.config));
    h.add(object.layer_height_profile.timestamp());
    for (const auto &[range, config] : object.layer_config_ranges) {
        h.add(range.first);
        h.add(range.second);
        h.add(config.timestamp());
    }
    for (const ModelVolume *volume : object.volumes) {
        h.add(volume->id().id);
        h.add(volume->type());
        h.add(timestamp(volume->config));
        h.add(volume->get_matrix());
        // Print::apply() keys a volume's mesh by the volume's id; the statistics also catch a
        // mesh replaced under the same id.
        const TriangleMesh &mesh = volume->mesh();
        h.add(mesh.facets_count());
        h.add(mesh.its.vertices.size());
        h.add(mesh.stats().volume);
        const BoundingBoxf3 box = mesh.bounding_box();
        for (int i = 0; i < 3; ++i) {
            h.add(box.min[i]);
            h.add(box.max[i]);
        }
        for (const FacetsAnnotation *facets : { &volume->supported_facets, &volume->mmu_segmentation_facets,
                                                &volume->fuzzy_skin_facets, &volume->painted_modifier_facets })
            h.add(facets->timestamp());
        for (int i = 0; i < int(TEXTURE_DISPLACEMENT_MAX_LAYERS); ++i)
            h.add(volume->texture_displacement_facet(i).timestamp());
    }
    h.add(trafo.get_matrix_no_offset());
    h.add(trafo.get_offset(Z));
    return h.value();
}

uint64_t config_key(const DynamicPrintConfig &config)
{
    Hasher h;
    for (const std::string &key : config.keys())
        if (placement_keys().count(key) == 0) {
            h.add(std::string_view(key));
            h.add(std::string_view(config.opt_serialize(key)));
        }
    return h.value();
}

PlateContext::PlateContext(DynamicPrintConfig config_in, PlateInputs inputs_in) : config(std::move(config_in)), inputs(std::move(inputs_in))
{
    Hasher h;
    h.add(config_key(config));
    h.add(inputs.prime_tower_printed);
    h.add(inputs.bbl_printer);
    for (const std::vector<DynamicPrintConfig> &extruder : inputs.extruder_filament_info)
        for (const DynamicPrintConfig &filament : extruder)
            h.add(config_key(filament));
    key = h.value();
}

uint64_t FootprintSource::key(const ModelObject &object, const Geometry::Transformation &trafo, const PlateContext &plate)
{
    Hasher h;
    h.add(object_key(object, trafo));
    h.add(plate.key);
    return h.value();
}

namespace {

// The filament that prints an object's brim, as Print::process() picks it (getObjectExtruderMap()),
// hashed with the brim's line width.
uint64_t brim_signature(const Print &print, const PrintObject &object)
{
    unsigned int filament = unsigned(std::max(object.config().brim_filament_id.value, 0));
    if (filament == 0 && !object.object_first_layer_wall_extruders.empty())
        filament = object.object_first_layer_wall_extruders.front();
    else if (filament == 0 && !object.layers().empty())
        for (const LayerRegion *region : object.layers().front()->regions())
            if (region->has_extrusions())
                filament = filament == 0 ? region->region().extruder(frExternalPerimeter) :
                                           std::min(filament, region->region().extruder(frExternalPerimeter));
    Hasher hash;
    hash.add(filament);
    hash.add(print.brim_flow().width());
    return hash.value() | 1;
}

} // namespace

FootprintSource::FootprintSource(const ModelObject &object, const Geometry::Transformation &trafo, std::shared_ptr<const PlateContext> plate)
    : m_plate(std::move(plate)), m_key(key(object, trafo, *m_plate))
{
    ModelObject *copy = m_model.add_object(object);
    // As the GUI does before slicing: painted modifiers have no geometry in the scene.
    copy->sync_painted_modifiers();
    copy->clear_instances();
    ModelInstance *copy_instance = copy->add_instance();
    copy_instance->set_transformation(trafo);
    copy_instance->printable = true;
    m_bed_size               = place_on_own_bed(*copy, *copy_instance);
}

FootprintSource::FootprintSource(const ModelObject &object, const ModelInstance &instance, const DynamicPrintConfig &plate_config,
                                 PlateInputs inputs)
    : FootprintSource(object, instance.get_transformation(), std::make_shared<const PlateContext>(plate_config, std::move(inputs)))
{}

FootprintProfile FootprintSource::build(const BandParams &params, const std::function<bool()> &canceled) const
{
    DynamicPrintConfig config = m_plate->config;
    isolate(config, m_bed_size, m_plate->inputs);

    Print print;
    print.is_BBL_printer() = m_plate->inputs.bbl_printer;
    if (!m_plate->inputs.extruder_filament_info.empty())
        print.set_extruder_filament_info(m_plate->inputs.extruder_filament_info);
    // Print checks for cancellation between steps; status updates are where we can ask for it.
    print.set_status_callback([&print, &canceled](const PrintBase::SlicingStatus &) {
        if (canceled && canceled())
            print.cancel();
    });
    print.apply(m_model, std::move(config));
    if (canceled && canceled())
        throw CanceledException();
    print.process();
    if (print.objects().empty())
        return {};
    const PrintObject &object  = *print.objects().front();
    FootprintProfile   profile = make_profile(extract_layers(object), extract_brim(object), params);
    profile.merge_signature    = support_merge_signature(object);
    profile.flush_into_support = object.config().flush_into_support.value;
    if (!profile.bands.empty() && !profile.bands.front().brim.empty())
        profile.brim_signature = brim_signature(print, object);
    if (const size_t raft = object.slicing_parameters().raft_layers(); raft > 0 && raft <= object.support_layers().size())
        profile.merge_floor = scaled_z(object.support_layers()[raft - 1]->print_z);
    return profile;
}

} // namespace Slic3r::footprint
