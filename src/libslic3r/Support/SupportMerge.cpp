#include "SupportMerge.hpp"

#include "SupportCommon.hpp"
#include "SupportParameters.hpp"

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Fill/FillBase.hpp"
#include "libslic3r/FootprintArrange/Footprint.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/Print.hpp"

#include <tbb/parallel_for.h>

#include <cmath>
#include <cstring>
#include <map>
#include <memory>
#include <numeric>
#include <optional>
#include <utility>

namespace Slic3r {

namespace {

uint64_t mix(uint64_t seed, uint64_t value)
{
    uint64_t x = seed ^ (value + 0x9E3779B97F4A7C15ull + (seed << 6) + (seed >> 2));
    x          = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x          = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

uint64_t bits(double value)
{
    uint64_t out;
    std::memcpy(&out, &value, sizeof(out));
    return out;
}

template<class Visit> void for_each_extrusion(const ExtrusionEntityCollection &collection, Visit &&visit)
{
    for (const ExtrusionEntity *entity : collection.entities)
        if (const auto *child = dynamic_cast<const ExtrusionEntityCollection *>(entity))
            for_each_extrusion(*child, visit);
        else
            visit(*entity);
}

// A point well inside the area an extrusion covers. Not an end of an open path, which lies on the
// edge of that area.
Point inner_point(const ExtrusionEntity &extrusion)
{
    Points points;
    extrusion.collect_points(points);
    for (size_t i = 1; i < points.size(); ++i)
        if (points[i] != points[i - 1])
            return Point((points[i - 1] + points[i]) / 2);
    return points.front();
}

// What merging needs of one support layer of one object, in the object's coordinates.
struct LayerSupport
{
    struct Island
    {
        ExPolygon                            area; // plain base, closed over the gaps between its lines
        BoundingBox                          box;
        std::vector<const ExtrusionEntity *> extrusions;
    };
    std::vector<Island> islands;
    ExPolygons          rest; // everything else on the layer, closed likewise
};

LayerSupport analyze(const PrintObject &object, const SupportLayer &layer)
{
    std::vector<const ExtrusionEntity *> base;
    Polygons                             base_coverage, rest_coverage;
    for_each_extrusion(layer.support_fills, [&](const ExtrusionEntity &extrusion) {
        if (footprint::is_plain_support_base(extrusion, layer.height)) {
            base.push_back(&extrusion);
            footprint::append_coverage(extrusion, base_coverage);
        } else
            footprint::append_coverage(extrusion, rest_coverage);
    });

    const float  closing = footprint::support_gap_closing(object);
    LayerSupport out;
    out.rest = closing_ex(rest_coverage, closing);
    for (ExPolygon &area : closing_ex(base_coverage, closing)) {
        const BoundingBox box = get_extents(area);
        out.islands.push_back({ std::move(area), box, {} });
    }
    // Each extrusion lies inside the closing of its own coverage, so inside one island.
    for (const ExtrusionEntity *extrusion : base) {
        const Point point = inner_point(*extrusion);
        for (LayerSupport::Island &island : out.islands)
            if (island.box.contains(point) && island.area.contains(point)) {
                island.extrusions.push_back(extrusion);
                break;
            }
    }
    return out;
}

// Fills `area`, in the object's coordinates, as the object's support generator fills its base on this
// layer (SupportCommon.cpp, generate_support_toolpaths()), so the lines stack on its own support.
ExtrusionEntityCollection fill_like_base(const PrintObject &object, const SupportLayer &layer, size_t layer_id, const ExPolygons &area)
{
    SupportParameters params(object);
    if (params.support_style == smsTreeOrganic)
        params.with_sheath = true; // as TreeSupport3D.cpp sets it
    const PrintObjectConfig &config      = object.config();
    const bool               first_layer = layer.bottom_z() < EPSILON;

    ExtrusionEntityCollection fills;
    if (!first_layer && params.support_style == smsTreeOrganic &&
        (config.support_base_pattern == smpNone || config.support_base_pattern == smpDefault)) {
        tree_supports_generate_paths(fills.entities, to_polygons(area), params.support_material_flow.with_height(float(layer.height)), params);
        return fills;
    }

    std::unique_ptr<Fill> filler(Fill::new_from_type(first_layer ? ipRectilinear : params.base_fill_pattern));
    filler->set_bounding_box(BoundingBox(Point(-scale_(1.), -scale_(1.)), Point(scale_(1.), scale_(1.))));
    filler->link_max_length = 0;
    Flow  flow;
    float density;
    bool  sheath  = params.with_sheath;
    bool  no_sort = false;
    if (first_layer) {
        // The base flange.
        filler->angle   = Geometry::deg2rad(float(config.support_angle.value + 90.));
        density         = float(config.raft_first_layer_density.value * 0.01);
        flow            = params.first_layer_flow;
        filler->spacing = flow.spacing();
        sheath          = true;
        no_sort         = true;
    } else {
        std::vector<float> angles{ params.base_angle };
        if (config.support_base_pattern == smpRectilinearGrid)
            angles.push_back(params.interface_angle);
        filler->angle   = angles[layer_id % angles.size()];
        density         = float(params.support_density);
        flow            = params.support_material_flow.with_height(float(layer.height));
        filler->spacing = params.support_material_flow.spacing();
    }
    fill_expolygons_with_sheath_generate_paths(fills.entities, to_polygons(area), filler.get(), density, erSupportMaterial, flow, params,
                                               sheath, no_sort);
    return fills;
}

// One object's support layer at one instance.
struct Candidate
{
    const PrintObject   *object   = nullptr;
    const PrintInstance *instance = nullptr;
    const SupportLayer  *layer    = nullptr;
    size_t               layer_id = 0; // among the object's support layers
    uint64_t             signature = 0;
    BoundingBox          box;          // of its support, on the plate
};

// An island of a candidate, on the plate.
struct PlacedIsland
{
    size_t                      candidate = 0;
    const LayerSupport::Island *island    = nullptr;
    ExPolygon                   area;
    BoundingBox                 box;
    ExPolygons                  reach; // area grown by half of touch_distance, for finding neighbours
};

// Islands of different instances closer than this print as one: lines that merely touch end to end
// would overlap by less than Clipper keeps of an intersection.
const float touch_distance = scaled<float>(0.1);

size_t find(std::vector<size_t> &parent, size_t i)
{
    while (parent[i] != i)
        i = parent[i] = parent[parent[i]];
    return i;
}

// Calls `meet(i, j)`, i < j, for every two boxes that overlap.
template<class Meet> void for_each_overlap(const std::vector<BoundingBox> &boxes, Meet &&meet)
{
    std::vector<size_t> order(boxes.size());
    std::iota(order.begin(), order.end(), size_t(0));
    std::sort(order.begin(), order.end(), [&boxes](size_t a, size_t b) { return boxes[a].min.x() < boxes[b].min.x(); });
    for (size_t a = 0; a < order.size(); ++a)
        for (size_t b = a + 1; b < order.size() && boxes[order[b]].min.x() <= boxes[order[a]].max.x(); ++b)
            if (boxes[order[a]].overlap(boxes[order[b]]))
                meet(std::min(order[a], order[b]), std::max(order[a], order[b]));
}

struct Extrusion
{
    size_t                 candidate = 0;
    const ExtrusionEntity *entity    = nullptr;
};

Polylines placed_polylines(const ExtrusionEntity &entity, const Point &shift)
{
    Polylines polylines = entity.as_polylines();
    for (Polyline &polyline : polylines)
        polyline.translate(shift);
    return polylines;
}

// One fill for the islands of a cluster, or nothing when it would replace no extrusion.
std::optional<SharedSupportRegion> make_region(const std::vector<Candidate> &candidates, const std::map<const SupportLayer *, LayerSupport> &analyses,
                                               const std::vector<PlacedIsland> &islands, const std::vector<size_t> &members)
{
    std::vector<size_t> member_candidates;
    ExPolygons          areas;
    std::vector<Extrusion> extrusions;
    for (const size_t i : members) {
        areas.push_back(islands[i].area);
        member_candidates.push_back(islands[i].candidate);
        for (const ExtrusionEntity *entity : islands[i].island->extrusions)
            extrusions.push_back({ islands[i].candidate, entity });
    }
    sort_remove_duplicates(member_candidates);

    // The refill keeps off everything else the member instances print on the layer.
    Polygons rest;
    for (const size_t c : member_candidates) {
        Polygons placed = to_polygons(analyses.at(candidates[c].layer).rest);
        translate(placed, candidates[c].instance->shift);
        append(rest, std::move(placed));
    }
    ExPolygons area = diff_ex(union_ex(areas), rest);

    // An extrusion is replaced only when the refill covers it, so no support goes missing. One just
    // short of the refill area, as a sheath around rounded island corners can be, widens the area by
    // what it covers. One well outside is kept, and the refill keeps off it too, which may uncover
    // others.
    const Candidate     &first     = candidates[islands[members.front()].candidate];
    const float          closing   = footprint::support_gap_closing(*first.object);
    const float          tolerance = scaled<float>(0.1);
    const float          reach     = scaled<float>(0.5);
    std::vector<bool>    kept(extrusions.size(), false);
    {
        const ExPolygons grown = offset_ex(area, tolerance), near = offset_ex(area, reach);
        Polygons         widen;
        for (const Extrusion &extrusion : extrusions) {
            const Point    &shift = candidates[extrusion.candidate].instance->shift;
            const Polylines lines = placed_polylines(*extrusion.entity, shift);
            if (!diff_pl(lines, grown).empty() && diff_pl(lines, near).empty()) {
                Polygons coverage;
                footprint::append_coverage(*extrusion.entity, coverage);
                translate(coverage, shift);
                append(widen, std::move(coverage));
            }
        }
        if (!widen.empty()) {
            append(widen, to_polygons(area));
            area = union_ex(widen);
        }
    }
    for (bool changed = true; changed && !area.empty();) {
        changed                 = false;
        const ExPolygons grown  = offset_ex(area, tolerance);
        Polygons         kept_coverage;
        for (size_t i = 0; i < extrusions.size(); ++i) {
            const Point &shift = candidates[extrusions[i].candidate].instance->shift;
            if (!kept[i] && !diff_pl(placed_polylines(*extrusions[i].entity, shift), grown).empty()) {
                kept[i] = true;
                changed = true;
            }
            if (kept[i]) {
                Polygons coverage;
                footprint::append_coverage(*extrusions[i].entity, coverage);
                translate(coverage, shift);
                append(kept_coverage, std::move(coverage));
            }
        }
        if (changed)
            area = diff_ex(area, closing_ex(kept_coverage, closing));
    }
    if (area.empty())
        return std::nullopt;

    SharedSupportRegion region;
    region.object   = first.object;
    region.instance = first.instance;
    region.area     = std::move(area);
    for (ExPolygon &expolygon : region.area)
        expolygon.translate(-first.instance->shift);
    region.fills = fill_like_base(*first.object, *first.layer, first.layer_id, region.area);
    if (region.fills.empty())
        return std::nullopt;

    for (const size_t c : member_candidates) {
        ReplacedSupport replaced{ candidates[c].instance, {} };
        for (size_t i = 0; i < extrusions.size(); ++i)
            if (!kept[i] && extrusions[i].candidate == c)
                replaced.extrusions.push_back(extrusions[i].entity);
        if (!replaced.extrusions.empty()) {
            std::sort(replaced.extrusions.begin(), replaced.extrusions.end(), std::less<>());
            region.replaced.push_back(std::move(replaced));
        }
    }
    if (region.replaced.empty())
        return std::nullopt;
    return region;
}

// The shared support of the layers of `candidates`, which all start and end at the same heights.
SharedSupportLayer merge_layer(const std::vector<Candidate> &candidates)
{
    SharedSupportLayer shared;
    shared.print_z = candidates.front().layer->print_z;

    const auto may_merge = [&candidates](size_t a, size_t b) {
        return candidates[a].instance != candidates[b].instance && candidates[a].signature == candidates[b].signature;
    };

    // Only the support of instances whose boxes meet another's needs a closer look.
    std::vector<bool> near(candidates.size(), false);
    {
        std::vector<BoundingBox> boxes;
        boxes.reserve(candidates.size());
        for (const Candidate &candidate : candidates)
            boxes.push_back(candidate.box);
        for_each_overlap(boxes, [&](size_t a, size_t b) {
            if (may_merge(a, b))
                near[a] = near[b] = true;
        });
    }

    std::map<const SupportLayer *, LayerSupport> analyses;
    std::vector<PlacedIsland>                    islands;
    for (size_t c = 0; c < candidates.size(); ++c) {
        if (!near[c])
            continue;
        const Candidate &candidate = candidates[c];
        auto             it        = analyses.find(candidate.layer);
        if (it == analyses.end())
            it = analyses.emplace(candidate.layer, analyze(*candidate.object, *candidate.layer)).first;
        for (const LayerSupport::Island &island : it->second.islands) {
            PlacedIsland placed{ c, &island, island.area, island.box, {} };
            placed.area.translate(candidate.instance->shift);
            placed.box.translate(candidate.instance->shift);
            placed.reach = offset_ex(placed.area, 0.5f * touch_distance);
            placed.box.offset(coord_t(touch_distance));
            islands.push_back(std::move(placed));
        }
    }

    // Islands of different instances that overlap or touch, with matching settings, print as one.
    std::vector<size_t> parent(islands.size());
    std::iota(parent.begin(), parent.end(), size_t(0));
    {
        std::vector<BoundingBox> boxes;
        boxes.reserve(islands.size());
        for (const PlacedIsland &island : islands)
            boxes.push_back(island.box);
        for_each_overlap(boxes, [&](size_t a, size_t b) {
            if (may_merge(islands[a].candidate, islands[b].candidate) && !intersection_ex(islands[a].reach, islands[b].reach).empty())
                parent[find(parent, a)] = find(parent, b);
        });
    }

    std::map<size_t, std::vector<size_t>> clusters;
    for (size_t i = 0; i < islands.size(); ++i)
        clusters[find(parent, i)].push_back(i);
    for (const auto &[root, members] : clusters) {
        const PrintInstance *instance = candidates[islands[members.front()].candidate].instance;
        if (std::none_of(members.begin(), members.end(), [&](size_t i) { return candidates[islands[i].candidate].instance != instance; }))
            continue;
        if (std::optional<SharedSupportRegion> region = make_region(candidates, analyses, islands, members))
            shared.regions.push_back(std::move(*region));
    }
    return shared;
}

BoundingBox support_extents(const SupportLayer &layer)
{
    return layer.support_islands.empty() ? get_extents(layer.support_fills.polygons_covered_by_width()) : get_extents(layer.support_islands);
}

} // namespace

const SharedSupportLayer *SharedSupports::at(double print_z) const
{
    const auto it = std::lower_bound(m_layers.begin(), m_layers.end(), print_z - EPSILON,
                                     [](const SharedSupportLayer &l, double z) { return l.print_z < z; });
    return it != m_layers.end() && std::abs(it->print_z - print_z) < EPSILON ? &*it : nullptr;
}

ExtrusionSet suppressed_support(const SharedSupportLayer &layer, const PrintInstance &instance, const std::vector<bool> *printed)
{
    ExtrusionSet out;
    for (size_t i = 0; i < layer.regions.size(); ++i)
        if (printed == nullptr || (*printed)[i])
            for (const ReplacedSupport &replaced : layer.regions[i].replaced)
                if (replaced.instance == &instance)
                    append(out, replaced.extrusions);
    std::sort(out.begin(), out.end(), std::less<>());
    return out;
}

uint64_t support_merge_signature(const PrintObject &object)
{
    const PrintObjectConfig &config = object.config();
    if (!object.has_support_material() || std::abs(object.slicing_parameters().belt_floor_shear_factor) > EPSILON)
        return 0;
    const SupportParameters params(object);
    if (params.has_base_interfaces() ||
        (params.support_style != smsGrid && params.support_style != smsSnug && params.support_style != smsTreeOrganic))
        return 0;
    uint64_t h = mix(1, uint64_t(config.support_filament.value));
    h          = mix(h, uint64_t(config.support_interface_filament.value));
    h          = mix(h, uint64_t(params.support_style));
    h          = mix(h, uint64_t(config.support_base_pattern.value));
    h          = mix(h, uint64_t(params.base_fill_pattern));
    h          = mix(h, uint64_t(config.tree_support_wall_count.value));
    h          = mix(h, bits(params.base_angle));
    h          = mix(h, bits(params.support_density));
    h          = mix(h, uint64_t(params.support_material_flow.scaled_width()));
    return h == 0 ? 1 : h;
}

SharedSupports merge_supports(const Print &print)
{
    SharedSupports out;
    if (!print.config().support_merge_across_objects.value || print.config().print_sequence == PrintSequence::ByObject)
        return out;

    // Wiping into support plans its purge volume per object; it happens only on tool changes.
    const bool several_filaments = print.extruders().size() > 1;

    // The support layers of every instance, by layer bottom and top.
    std::map<std::pair<coord_t, coord_t>, std::vector<Candidate>> by_height;
    for (const PrintObject *object : print.objects()) {
        const uint64_t signature = support_merge_signature(*object);
        if (signature == 0 || (several_filaments && object->config().flush_into_support.value))
            continue;
        const auto layers = object->support_layers();
        // Raft layers are filled with their own spacing and flow.
        for (size_t layer_id = object->slicing_parameters().raft_layers(); layer_id < layers.size(); ++layer_id) {
            const SupportLayer &layer = *layers[layer_id];
            if (layer.support_fills.empty())
                continue;
            const BoundingBox box = support_extents(layer);
            auto &group = by_height[{ footprint::scaled_z(layer.bottom_z()), footprint::scaled_z(layer.print_z) }];
            for (const PrintInstance &instance : object->instances()) {
                Candidate candidate{ object, &instance, &layer, layer_id, signature, box };
                candidate.box.translate(instance.shift);
                group.push_back(candidate);
            }
        }
    }

    std::vector<const std::vector<Candidate> *> groups;
    for (const auto &[height, candidates] : by_height)
        if (candidates.size() > 1)
            groups.push_back(&candidates);
    std::vector<SharedSupportLayer> layers(groups.size());
    tbb::parallel_for(size_t(0), groups.size(), [&](size_t i) {
        if (print.canceled())
            throw CanceledException();
        layers[i] = merge_layer(*groups[i]);
    });

    for (SharedSupportLayer &layer : layers)
        if (!layer.regions.empty())
            out.m_layers.push_back(std::move(layer));
    std::sort(out.m_layers.begin(), out.m_layers.end(), [](const SharedSupportLayer &a, const SharedSupportLayer &b) { return a.print_z < b.print_z; });
    return out;
}

} // namespace Slic3r
