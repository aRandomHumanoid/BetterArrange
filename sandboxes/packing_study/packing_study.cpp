// FORK: packing study (sandboxes/packing_study/README.md). Fills a plate with copies of each part, as
// Fill Bed does, and reports how many fit, how densely and how fast.
//
//   packing_study --parts <dir> --out <dir> --ids <id,id,...> [--set key=value]... [--rotate] [--raster] [--obstacles] [--png] [--verify]
//
// Parts are `<dir>/part_<id>.stl`, with `<dir>/parts.tsv` from make_parts.py. Settings start from the
// full default print config with a 256 mm bed, support on and merged, no skirt; --set overrides
// any key. --rotate allows rotations, --raster fills by the raster nester instead, for comparison.
// --obstacles puts what a plate often has in the way: a prime tower and a calibration area.
// --png draws each filled plate, --verify slices it and checks for G-code conflicts.

#include "libslic3r/FootprintArrange/FootprintArrange.hpp"
#include "libslic3r/FootprintArrange/FootprintFill.hpp"
#include "libslic3r/FootprintArrange/FootprintPrint.hpp"

#include "libslic3r/Arrange.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/PNGReadWrite.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/Utils.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace Slic3r;

namespace {

struct PartInfo
{
    std::string kind;
    bool        needs_support = false;
};

std::map<int, PartInfo> read_manifest(const std::filesystem::path &file)
{
    std::map<int, PartInfo> out;
    std::ifstream           in(file);
    std::string             line;
    std::getline(in, line); // header
    while (std::getline(in, line)) {
        std::istringstream fields(line);
        int                id = 0, needs = 0;
        PartInfo           info;
        if (fields >> id >> info.kind >> needs) {
            info.needs_support = needs != 0;
            out[id]            = info;
        }
    }
    return out;
}

double seconds_since(std::chrono::steady_clock::time_point start)
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

double mm2(double scaled_area) { return scaled_area * SCALING_FACTOR * SCALING_FACTOR; }

// --- Drawing --------------------------------------------------------------------------------------

struct Canvas
{
    size_t               w = 0, h = 0;
    double               px_per_mm = 3.;
    BoundingBox          bed;
    std::vector<uint8_t> rgb;

    Canvas(const BoundingBox &bed_box, double scale) : px_per_mm(scale), bed(bed_box)
    {
        w = size_t(unscale<double>(bed.size().x()) * px_per_mm) + 1;
        h = size_t(unscale<double>(bed.size().y()) * px_per_mm) + 1;
        rgb.assign(w * h * 3, 245);
    }

    // Fills `shapes` even-odd, row by row.
    void fill(const ExPolygons &shapes, std::array<uint8_t, 3> color)
    {
        std::vector<Line> edges;
        for (const ExPolygon &shape : shapes)
            for (const Polygon *poly : { &shape.contour })
                append(edges, poly->lines());
        for (const ExPolygon &shape : shapes)
            for (const Polygon &hole : shape.holes)
                append(edges, hole.lines());
        std::vector<double> xs;
        for (size_t row = 0; row < h; ++row) {
            const double y = double(bed.min.y()) + (double(h - 1 - row) + 0.5) / px_per_mm / SCALING_FACTOR;
            xs.clear();
            for (const Line &e : edges) {
                const double y0 = double(e.a.y()), y1 = double(e.b.y());
                if ((y0 <= y) != (y1 <= y))
                    xs.push_back(double(e.a.x()) + (y - y0) / (y1 - y0) * double(e.b.x() - e.a.x()));
            }
            std::sort(xs.begin(), xs.end());
            for (size_t k = 0; k + 1 < xs.size(); k += 2) {
                const long c0 = std::max(0L, long(std::ceil((xs[k] - double(bed.min.x())) * SCALING_FACTOR * px_per_mm - 0.5)));
                const long c1 = std::min(long(w) - 1, long(std::floor((xs[k + 1] - double(bed.min.x())) * SCALING_FACTOR * px_per_mm - 0.5)));
                for (long c = c0; c <= c1; ++c)
                    std::copy(color.begin(), color.end(), rgb.begin() + (row * w + size_t(c)) * 3);
            }
        }
    }
};

ExPolygons placed(const ExPolygons &shapes, double rotation, const Point &translation)
{
    ExPolygons out = shapes;
    for (ExPolygon &shape : out) {
        shape.rotate(rotation);
        shape.translate(translation);
    }
    return out;
}

void draw_plate(const std::filesystem::path &file, const Polygon &bed, const arrangement::ArrangePolygons &items,
                const footprint::FootprintProfile &profile)
{
    Canvas     canvas(bed.bounding_box(), 3.);
    ExPolygons soft, hard, brim;
    for (const footprint::FootprintBand &band : profile.bands) {
        append(soft, band.soft);
        append(hard, band.hard);
        append(brim, band.brim);
    }
    soft = union_ex(soft);
    hard = union_ex(hard);
    brim = union_ex(brim);
    for (const arrangement::ArrangePolygon &item : items) {
        if (item.bed_idx != 0)
            continue;
        canvas.fill(placed(soft, item.rotation, item.translation), { 232, 170, 50 });
        canvas.fill(placed(brim, item.rotation, item.translation), { 150, 190, 240 });
        canvas.fill(placed(hard, item.rotation, item.translation), { 50, 100, 190 });
    }
    png::write_rgb_to_file(file.string(), canvas.w, canvas.h, canvas.rgb);
}

// --- One part -------------------------------------------------------------------------------------

struct Result
{
    int    id = 0;
    size_t copies = 0;
    double profile_s = 0., fill_s = 0., verify_s = 0.;
    double shadow_mm2 = 0., covered = 0.;
    bool   has_support = false, valid = true, conflict = false, verified = false;
};

struct Options
{
    bool rotate = false, raster = false, obstacles = false, png = false, verify = false;
};

// Fill Bed by the raster nester alone, as before lattices: as many copies as the footprint's area
// allows, the nester placing what fits.
arrangement::ArrangePolygons raster_fill(const footprint::FillRequest &request, const footprint::FootprintProfile &profile)
{
    arrangement::ArrangePolygons items{ request.prototype };
    const double part_area = area(offset_ex(profile.shadow, float(request.params.min_obj_distance / 2)));
    const size_t wanted    = part_area > 0. ? size_t(request.bed.area() / part_area) : 0;
    arrangement::ArrangePolygon copy = request.prototype;
    copy.priority = 0;
    while (items.size() < std::min(1 + wanted, request.max_copies))
        items.push_back(copy);
    for (arrangement::ArrangePolygon &ap : items)
        ap.inflation = footprint::footprint_inflation(request.params.min_obj_distance);
    footprint::raster_arrange(items, request.fixed, request.bed, request.params, request.footprint_of, request.options);
    return items;
}

Result study_part(int id, const PartInfo &info, const std::filesystem::path &parts, const std::filesystem::path &out,
                  const DynamicPrintConfig &config, const Polygon &bed, const Options &options)
{
    Result result;
    result.id   = id;
    char name[32];
    std::snprintf(name, sizeof(name), "part_%03d", id);

    Model        model  = Model::read_from_file((parts / (std::string(name) + ".stl")).string());
    ModelObject *object = model.objects.front();
    object->name        = name;
    object->center_around_origin();
    if (object->instances.empty())
        object->add_instance();
    const BoundingBox bed_box = bed.bounding_box();
    object->instances.front()->set_offset(Vec3d(unscale<double>(bed_box.center().x()), unscale<double>(bed_box.center().y()), 0.));
    object->ensure_on_bed();

    auto start = std::chrono::steady_clock::now();
    const footprint::FootprintProfile profile = footprint::FootprintSource(*object, *object->instances.front(), config).build({});
    result.profile_s   = seconds_since(start);
    result.shadow_mm2  = mm2(area(profile.shadow));
    result.has_support = !profile.support_layers.empty();

    footprint::LayerAware layer_aware;
    layer_aware.merge_supports    = config.opt_bool("support_merge_across_objects");
    layer_aware.several_filaments = false;
    const footprint::FootprintOf footprint_of = [&profile](int) { return footprint::FootprintLookup{ &profile, 0. }; };

    footprint::FillRequest request;
    request.prototype.footprint_id = 0;
    request.prototype.translation  = Point(scaled<coord_t>(object->instances.front()->get_offset(X)), scaled<coord_t>(object->instances.front()->get_offset(Y)));
    request.prototype.priority     = 1;
    footprint::apply_footprint(request.prototype, profile, &layer_aware);
    // The bed and inflation as Fill Bed sets them, with automatic spacing.
    {
        arrangement::ArrangePolygons selected{ request.prototype };
        update_selected_items_inflation(selected, &config, request.params);
        request.bed = Polygon(get_shrink_bedpts(&config, request.params));
    }
    request.footprint_of = footprint_of;
    request.layer_aware  = &layer_aware;
    request.params.allow_rotations = options.rotate;
    request.options      = footprint::raster_options(1, options.rotate);
    if (options.obstacles) {
        // A 35 mm prime tower near the back right corner, and an 18 by 28 mm calibration area in the
        // front left one, each kept 1 mm clear.
        const BoundingBox box = request.bed.bounding_box();
        const auto        add = [&](double x, double y, double w, double h) {
            arrangement::ArrangePolygon fixed;
            fixed.poly.contour = Polygon({ { 0, 0 }, { scaled<coord_t>(w), 0 }, { scaled<coord_t>(w), scaled<coord_t>(h) }, { 0, scaled<coord_t>(h) } });
            fixed.translation = Point(scaled<coord_t>(x), scaled<coord_t>(y));
            fixed.bed_idx     = 0;
            fixed.inflation   = scaled<coord_t>(1.);
            request.fixed.push_back(fixed);
        };
        add(unscale<double>(box.max.x()) - 60., unscale<double>(box.max.y()) - 60., 35., 35.);
        add(unscale<double>(box.min.x()), unscale<double>(box.min.y()), 18., 28.);
    }

    start = std::chrono::steady_clock::now();
    arrangement::ArrangePolygons items = options.raster ? raster_fill(request, profile) : footprint::fill_bed(request);
    result.fill_s = seconds_since(start);

    arrangement::ArrangePolygons on_plate;
    ExPolygons                   covered;
    for (const arrangement::ArrangePolygon &item : items)
        if (item.bed_idx == 0) {
            on_plate.push_back(item);
            append(covered, placed(profile.shadow, item.rotation, item.translation));
        }
    result.copies  = on_plate.size();
    result.covered = mm2(area(union_ex(covered))) / mm2(bed.area());
    result.valid   = footprint::layout_collisions(on_plate, request.fixed, footprint_of, &layer_aware).empty();

    if (options.png)
        draw_plate(out / (std::string(name) + ".png"), bed, on_plate, profile);

    if (options.verify && !on_plate.empty()) {
        start = std::chrono::steady_clock::now();
        ModelInstance *first = object->instances.front();
        const double   z     = first->get_offset(Z);
        for (size_t k = 1; k < on_plate.size(); ++k)
            object->add_instance(*first);
        for (size_t k = 0; k < on_plate.size(); ++k) {
            ModelInstance *instance = object->instances[k];
            instance->set_offset(Vec3d(unscale<double>(on_plate[k].translation.x()), unscale<double>(on_plate[k].translation.y()), z));
            instance->set_rotation(Z, on_plate[k].rotation);
        }
        Print print;
        print.apply(model, config);
        print.process();
        result.conflict = print.get_conflict_result().has_value();
        result.verified = true;
        result.verify_s = seconds_since(start);
    }
    return result;
}

} // namespace

int main(int argc, char **argv)
{
    std::filesystem::path parts, out;
    std::vector<int>      ids;
    std::vector<std::pair<std::string, std::string>> overrides;
    Options options;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto              next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : std::string(); };
        if (arg == "--parts")
            parts = next();
        else if (arg == "--out")
            out = next();
        else if (arg == "--ids") {
            std::stringstream list(next());
            for (std::string id; std::getline(list, id, ',');)
                ids.push_back(std::stoi(id));
        } else if (arg == "--set") {
            const std::string kv = next();
            const size_t      eq = kv.find('=');
            overrides.emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
        } else if (arg == "--rotate")
            options.rotate = true;
        else if (arg == "--raster")
            options.raster = true;
        else if (arg == "--obstacles")
            options.obstacles = true;
        else if (arg == "--png")
            options.png = true;
        else if (arg == "--verify")
            options.verify = true;
    }
    if (parts.empty() || out.empty() || ids.empty()) {
        std::cerr << "usage: packing_study --parts <dir> --out <dir> --ids <id,...> [--set key=value]... [--rotate] [--raster] [--obstacles] [--png] [--verify]\n";
        return 2;
    }
    std::filesystem::create_directories(out);
    const std::map<int, PartInfo> manifest = read_manifest(parts / "parts.tsv");

    DynamicPrintConfig config = DynamicPrintConfig::full_print_config();
    config.set_deserialize_strict({
        { "printable_area", "0x0,256x0,256x256,0x256" },
        { "enable_support", "1" },
        { "support_merge_across_objects", "1" },
        { "skirt_loops", "0" },
    });
    for (const auto &[key, value] : overrides)
        config.set_deserialize_strict(key, value);
    const Polygon bed({ { 0, 0 }, { scaled<coord_t>(256.), 0 }, { scaled<coord_t>(256.), scaled<coord_t>(256.) }, { 0, scaled<coord_t>(256.) } });

    std::printf("| Part | Kind | Support | Footprint (mm2) | Copies | Covered | Profile (s) | Fill (s) | Valid | Sliced |\n");
    std::printf("| ---: | --- | --- | ---: | ---: | ---: | ---: | ---: | --- | --- |\n");
    size_t total = 0;
    double profile_s = 0., fill_s = 0.;
    for (int id : ids) {
        const auto it = manifest.find(id);
        if (it == manifest.end()) {
            std::cerr << "no part " << id << "\n";
            continue;
        }
        const Result r = study_part(id, it->second, parts, out, config, bed, options);
        total += r.copies;
        profile_s += r.profile_s;
        fill_s += r.fill_s;
        std::printf("| %d | %s | %s | %.0f | %zu | %.1f%% | %.2f | %.2f | %s | %s |\n", r.id, it->second.kind.c_str(),
                    r.has_support ? "yes" : (it->second.needs_support ? "MISSING" : "no"), r.shadow_mm2, r.copies, 100. * r.covered,
                    r.profile_s, r.fill_s, r.valid ? "yes" : "NO", !r.verified ? "-" : r.conflict ? "CONFLICT" : "ok");
        std::fflush(stdout);
    }
    std::printf("\nTotal copies %zu; profiles %.1f s, fills %.1f s\n", total, profile_s, fill_s);
    return 0;
}
