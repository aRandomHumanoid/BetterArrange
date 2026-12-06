#include "Footprint.hpp"

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintConfig.hpp"

#include <tbb/parallel_for.h>

#include <algorithm>
#include <cassert>
#include <cmath>

namespace Slic3r::footprint {

coord_t scaled_z(double z) { return coord_t(std::llround(z / SCALING_FACTOR)); }

float support_gap_closing(const PrintObject &object)
{
    const PrintObjectConfig &config = object.config();
    const double             gap    = std::max({ config.support_base_pattern_spacing.value, config.support_interface_spacing.value,
                                                 config.support_bottom_interface_spacing.value });
    return float(scaled<double>(0.5 * gap + 0.05));
}

void append_coverage(const ExtrusionEntity &extrusion, Polygons &out)
{
    append(out, union_(extrusion.polygons_covered_by_width(0.f)));
}

bool is_plain_support_base(const ExtrusionEntity &extrusion, double layer_height)
{
    if (extrusion.role() != erSupportMaterial)
        return false;
    const auto at_height = [layer_height](const ExtrusionPath &path) { return std::abs(path.height - layer_height) < EPSILON; };
    if (const auto *path = dynamic_cast<const ExtrusionPath *>(&extrusion))
        return at_height(*path);
    if (const auto *multipath = dynamic_cast<const ExtrusionMultiPath *>(&extrusion))
        return std::all_of(multipath->paths.begin(), multipath->paths.end(), at_height);
    if (const auto *loop = dynamic_cast<const ExtrusionLoop *>(&extrusion))
        return std::all_of(loop->paths.begin(), loop->paths.end(), at_height);
    return false;
}

namespace {

double total_area(const ExPolygons &expolygons)
{
    double area = 0.;
    for (const ExPolygon &expolygon : expolygons)
        area += expolygon.area();
    return area;
}

// Offset from an object's local coordinates to the frame of its instance.
Point local_to_frame(const PrintInstance &instance)
{
    const Vec3d offset = instance.model_instance->get_offset();
    return instance.shift - Point(scaled<coord_t>(offset.x()), scaled<coord_t>(offset.y()));
}

// Adds the area an extrusion covers to `soft` when it is plain support base, otherwise to `hard`.
void append_support_coverage(const ExtrusionEntity &entity, double layer_height, Polygons &hard, Polygons &soft)
{
    if (const auto *collection = dynamic_cast<const ExtrusionEntityCollection *>(&entity)) {
        for (const ExtrusionEntity *child : collection->entities)
            append_support_coverage(*child, layer_height, hard, soft);
        return;
    }
    append_coverage(entity, is_plain_support_base(entity, layer_height) ? soft : hard);
}

// Fuzzy skin moves the outer wall off the slice outline by up to its thickness.
coord_t fuzzy_skin_growth(const PrintObject &object)
{
    const bool painted = object.is_fuzzy_skin_painted();
    double     growth  = 0.;
    for (size_t i = 0; i < object.num_printing_regions(); ++i) {
        const PrintRegionConfig &config = object.printing_region(i).config();
        if (painted || config.fuzzy_skin.value != FuzzySkinType::None)
            growth = std::max(growth, config.fuzzy_skin_thickness.value);
    }
    return scaled<coord_t>(growth);
}

FootprintBand make_band(const std::vector<LayerOutline> &layers, size_t begin, size_t end)
{
    FootprintBand band;
    band.z_lo = layers[begin].z_lo;
    band.z_hi = layers[begin].z_hi;
    ExPolygons hard, soft;
    for (size_t i = begin; i < end; ++i) {
        band.z_lo = std::min(band.z_lo, layers[i].z_lo);
        band.z_hi = std::max(band.z_hi, layers[i].z_hi);
        append(hard, layers[i].hard);
        append(soft, layers[i].soft);
    }
    band.hard = union_ex(hard);
    band.soft = union_ex(soft);
    return band;
}

void finish_band(FootprintBand &band)
{
    ExPolygons hard_and_brim = band.hard;
    append(hard_and_brim, band.brim);
    band.hard_hull = Geometry::convex_hull(hard_and_brim);
    band.soft_hull = Geometry::convex_hull(band.soft);
}

// One greedy pass over layers sorted bottom up. `combined` holds union(hard, soft) of each layer
// and `areas` its area.
std::vector<FootprintBand> group_layers(const std::vector<LayerOutline> &layers, const std::vector<ExPolygons> &combined,
                                        const std::vector<double> &areas, double tolerance, coord_t max_height)
{
    std::vector<FootprintBand> bands;
    size_t                     first_end = 1;
    while (first_end < layers.size() && layers[first_end].z_lo == layers.front().z_lo)
        ++first_end;
    bands.push_back(make_band(layers, 0, first_end));

    for (size_t begin = first_end; begin < layers.size();) {
        ExPolygons outline  = combined[begin];
        double     smallest = areas[begin];
        coord_t    z_lo     = layers[begin].z_lo;
        coord_t    z_hi     = layers[begin].z_hi;
        size_t     end      = begin + 1;
        for (; end < layers.size(); ++end) {
            const coord_t new_z_hi = std::max(z_hi, layers[end].z_hi);
            if (new_z_hi - z_lo > max_height)
                break;
            ExPolygons   merged       = union_ex(outline, combined[end]);
            const double merged_area  = total_area(merged);
            const double new_smallest = std::min(smallest, areas[end]);
            if (merged_area - new_smallest > tolerance * merged_area)
                break;
            outline  = std::move(merged);
            smallest = new_smallest;
            z_hi     = new_z_hi;
        }
        bands.push_back(make_band(layers, begin, end));
        begin = end;
    }
    return bands;
}

} // namespace

std::vector<FootprintBand> compress_bands(std::vector<LayerOutline> layers, const ExPolygons &first_layer_brim,
                                          const BandParams &params)
{
    std::vector<FootprintBand> bands;
    if (layers.empty())
        return bands;

    std::sort(layers.begin(), layers.end(), [](const LayerOutline &a, const LayerOutline &b) {
        return a.z_lo < b.z_lo || (a.z_lo == b.z_lo && a.z_hi < b.z_hi);
    });
    std::vector<ExPolygons> combined(layers.size());
    std::vector<double>     areas(layers.size());
    tbb::parallel_for(size_t(0), layers.size(), [&](size_t i) {
        combined[i] = union_ex(layers[i].hard, layers[i].soft);
        areas[i]    = total_area(combined[i]);
    });

    // The first band plus at least one band above it must always fit.
    const size_t max_bands  = std::max<size_t>(params.max_bands, 2);
    double       tolerance  = params.tolerance;
    coord_t      max_height = params.max_height;
    for (;;) {
        bands = group_layers(layers, combined, areas, tolerance, max_height);
        if (bands.size() <= max_bands)
            break;
        // Past a tolerance of 1 every layer may join, so only the height limit can still split bands.
        if (tolerance < 1.)
            tolerance = std::min(1., tolerance * 1.5);
        else
            max_height *= 2;
    }

    bands.front().brim = first_layer_brim;
    for (FootprintBand &band : bands)
        finish_band(band);
    return bands;
}

FootprintProfile make_profile(std::vector<LayerOutline> layers, const ExPolygons &first_layer_brim, const BandParams &params)
{
    FootprintProfile profile;
    for (const LayerOutline &layer : layers) {
        if (layer.support)
            profile.support_layers.emplace_back(layer.z_lo, layer.z_hi);
        else // support layers beside a support gap can be thicker; they don't print the part
            profile.max_layer_height = std::max(profile.max_layer_height, layer.z_hi - layer.z_lo);
    }
    std::sort(profile.support_layers.begin(), profile.support_layers.end());

    profile.bands = compress_bands(std::move(layers), first_layer_brim, params);
    ExPolygons all;
    for (const FootprintBand &band : profile.bands) {
        append(all, band.hard);
        append(all, band.soft);
        append(all, band.brim);
    }
    profile.shadow = union_ex(all);
    profile.bbox   = get_extents(profile.shadow);
    return profile;
}

std::vector<LayerOutline> extract_layers(const PrintObject &object)
{
    assert(!object.instances().empty());
    const Point   shift   = local_to_frame(object.instances().front());
    const coord_t growth  = fuzzy_skin_growth(object);
    const float   closing = support_gap_closing(object);

    const size_t              num_layers = object.layers().size();
    std::vector<LayerOutline> layers(num_layers + object.support_layers().size());
    tbb::parallel_for(size_t(0), layers.size(), [&](size_t i) {
        LayerOutline &out = layers[i];
        if (i < num_layers) {
            const Layer &layer = *object.layers()[i];
            out.z_lo = scaled_z(layer.print_z - layer.height);
            out.z_hi = scaled_z(layer.print_z);
            out.hard = growth > 0 ? offset_ex(layer.lslices, float(growth)) : layer.lslices;
        } else {
            const SupportLayer &layer = *object.support_layers()[i - num_layers];
            Polygons            hard, soft;
            append_support_coverage(layer.support_fills, layer.height, hard, soft);
            out.z_lo    = scaled_z(layer.print_z - layer.height);
            out.z_hi    = scaled_z(layer.print_z);
            out.hard    = closing_ex(hard, closing);
            out.soft    = closing_ex(soft, closing);
            out.support = true;
        }
        translate(out.hard, shift);
        translate(out.soft, shift);
    });
    // A support layer without toolpaths prints nothing.
    layers.erase(std::remove_if(layers.begin(), layers.end(),
                                [](const LayerOutline &l) { return l.support && l.hard.empty() && l.soft.empty(); }),
                 layers.end());
    return layers;
}

ExPolygons extract_brim(const PrintObject &object)
{
    assert(!object.instances().empty());
    const PrintInstance &instance = object.instances().front();
    const auto          &brims    = object.print()->brim_map_by_instance();
    const auto           it       = brims.find(ObjectInstanceID{object.id(), instance.id});
    if (it == brims.end())
        return {};

    Polygons covered;
    it->second.polygons_covered_by_width(covered, 0.f);
    ExPolygons brim = union_ex(covered);
    // Brims are stored in plate coordinates without the plate offset.
    translate(brim, local_to_frame(instance) - instance.shift_without_plate_offset());
    return brim;
}

} // namespace Slic3r::footprint
