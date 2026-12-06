// FORK: M3 engine benchmark (docs/fork/footprint-arrange-design.md, section 6.4, "Choosing the engine").
//
// Packs the same part outlines with each candidate engine and scores every layout with one exact
// check. Engines run in process: A, OrcaSlicer's libnest2d arrange on convex hulls, as backend A does
// for one band; and C, the raster nester of Bambu Studio #13037 on real outlines. Engines run
// elsewhere, such as the sparrow candidate in Rust, read `<scenario>.instance.txt` and write
// `<scenario>.<engine>.out.txt`, which this program scores too.
//
//   arrange_benchmark <directory> [<scenario name filter>]
//
// Instance file, in mm: `bed <width> <depth>`, `spacing <mm>`, `rotations <0 or 1>`, then per part `item <n> x y ...` with
// its outline grown by half the spacing and counter-clockwise, followed by `hole <n> x y ...` for each
// of its holes, shrunk likewise. Output file: optional `time_s <seconds>`, then one line per part in
// input order, `<bed> <x> <y> <rotation>`, with bed -1 for unplaced; a part lands at
// rotate(outline, rotation) + (x, y).

#include "RasterCandidate.hpp"

#include "libslic3r/FootprintArrange/RasterNester.hpp"

#include "libslic3r/Arrange.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Geometry/ConvexHull.hpp"

#include "printer_parts.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

using namespace Slic3r;

namespace {

struct Scenario
{
    std::string name;
    ExPolygons  parts; // real outlines, scaled, centred on their bounding box
    double      bed_w = 0.;
    double      bed_h = 0.;
    bool        rotations = false; // whether engines may rotate parts
    double      spacing = 2.;
};

struct Placement
{
    int    bed = -1;
    Point  translation;
    double rotation = 0.;
};

struct Layout
{
    std::vector<Placement> placements;
    double                 seconds = 0.;
};

ExPolygon normalized(ExPolygon part)
{
    if (part.contour.is_clockwise())
        part.contour.reverse();
    for (Polygon &hole : part.holes)
        if (hole.is_counter_clockwise())
            hole.reverse();
    const BoundingBox box = get_extents(part);
    part.translate(-box.center());
    return part;
}

ExPolygons from_paths(const TestData &paths)
{
    ExPolygons out;
    for (const libnest2d::PathImpl &path : paths)
        out.push_back(normalized(ExPolygon(Polygon(path.points))));
    return out;
}

ExPolygons from_shapes(const TestDataEx &shapes)
{
    ExPolygons out;
    for (const libnest2d::PolygonImpl &shape : shapes)
        out.push_back(normalized(shape));
    return out;
}

ExPolygons repeated(const ExPolygons &parts, size_t times)
{
    ExPolygons out;
    for (size_t i = 0; i < times; ++i)
        append(out, parts);
    return out;
}

// L, U and C shapes of a few sizes, which nest only into each other's concavities.
ExPolygons concave_shapes(size_t count)
{
    const auto poly = [](std::initializer_list<std::pair<double, double>> pts) {
        Polygon p;
        for (const auto &[x, y] : pts)
            p.points.emplace_back(scaled<coord_t>(x), scaled<coord_t>(y));
        return normalized(ExPolygon(std::move(p)));
    };
    ExPolygons out;
    for (size_t i = 0; i < count; ++i) {
        const double s = 20. + 10. * double(i % 4);
        switch (i % 3) {
        case 0: out.push_back(poly({ { 0, 0 }, { s, 0 }, { s, 0.3 * s }, { 0.3 * s, 0.3 * s }, { 0.3 * s, s }, { 0, s } })); break;
        case 1: out.push_back(poly({ { 0, 0 }, { s, 0 }, { s, s }, { 0.7 * s, s }, { 0.7 * s, 0.3 * s }, { 0.3 * s, 0.3 * s }, { 0.3 * s, s }, { 0, s } })); break;
        default: out.push_back(poly({ { 0, 0 }, { s, 0 }, { s, 0.25 * s }, { 0.3 * s, 0.25 * s }, { 0.3 * s, 0.75 * s }, { s, 0.75 * s }, { s, s }, { 0, s } })); break;
        }
    }
    return out;
}

std::vector<Scenario> scenarios()
{
    return {
        { "printer_parts", from_paths(PRINTER_PART_POLYGONS), 220., 220. },
        { "printer_parts_x3", repeated(from_paths(PRINTER_PART_POLYGONS), 3), 256., 256. },
        { "stegosaur", from_paths(STEGOSAUR_POLYGONS), 220., 220. },
        { "parts_with_holes", from_shapes(PRINTER_PART_POLYGONS_EX), 220., 220. },
        { "concave_60", concave_shapes(60), 180., 180. },
        { "stegosaur_rotating", from_paths(STEGOSAUR_POLYGONS), 220., 220., true },
        { "concave_60_rotating", concave_shapes(60), 180., 180., true },
        { "printer_parts_x3_rotating", repeated(from_paths(PRINTER_PART_POLYGONS), 3), 256., 256., true },
    };
}

coord_t half_spacing(const Scenario &s) { return scaled<coord_t>(s.spacing / 2.); }

Polygon bed_polygon(const Scenario &s)
{
    return Polygon({ { 0, 0 }, { scaled<coord_t>(s.bed_w), 0 }, { scaled<coord_t>(s.bed_w), scaled<coord_t>(s.bed_h) }, { 0, scaled<coord_t>(s.bed_h) } });
}

template<class Item> Layout layout_of(const std::vector<Item> &items, double seconds)
{
    Layout layout{ {}, seconds };
    for (const Item &item : items)
        layout.placements.push_back({ item.is_arranged() ? item.bed_idx : -1, item.translation, item.rotation });
    return layout;
}

double seconds_since(std::chrono::steady_clock::time_point start)
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// Engine A: OrcaSlicer's arrange, on convex hulls.
Layout run_hulls(const Scenario &s)
{
    arrangement::ArrangePolygons items;
    for (size_t i = 0; i < s.parts.size(); ++i) {
        arrangement::ArrangePolygon item;
        item.poly      = ExPolygon(Geometry::convex_hull(s.parts[i].contour.points));
        item.inflation = half_spacing(s);
        item.itemid    = int(i);
        item.bed_idx   = 0; // as ArrangeJob hands items over
        items.push_back(std::move(item));
    }
    arrangement::ArrangeParams params;
    params.min_obj_distance = scaled<coord_t>(s.spacing);
    params.allow_rotations  = s.rotations;
    params.progressind      = [](unsigned, std::string) {};
    const auto start        = std::chrono::steady_clock::now();
    arrangement::arrange(items, BoundingBox(Point(0, 0), Point(scaled<coord_t>(s.bed_w), scaled<coord_t>(s.bed_h))), params);
    return layout_of(items, seconds_since(start));
}

// Engine C: the raster nester of Bambu Studio #13037, on real outlines with holes.
Layout run_raster(const Scenario &s)
{
    raster_candidate::RasterItems items;
    for (size_t i = 0; i < s.parts.size(); ++i) {
        raster_candidate::RasterItem item;
        item.poly      = ExPolygon(Geometry::convex_hull(s.parts[i].contour.points));
        item.footprint = { s.parts[i] };
        item.inflation = half_spacing(s);
        item.itemid    = int(i);
        items.push_back(std::move(item));
    }
    raster_candidate::RasterParams params;
    params.min_obj_distance = scaled<coord_t>(s.spacing);
    params.allow_rotations  = s.rotations;
    params.progressind      = [](unsigned, std::string) {};
    const auto start        = std::chrono::steady_clock::now();
    raster_candidate::raster_arrange(items, {}, bed_polygon(s), params);
    return layout_of(items, seconds_since(start));
}

// Backend B as built: the raster nester in FootprintArrange, on single-band footprints.
Layout run_backend_b(const Scenario &s, size_t cells)
{
    std::vector<footprint::FootprintProfile> profiles(s.parts.size());
    arrangement::ArrangePolygons             items;
    for (size_t i = 0; i < s.parts.size(); ++i) {
        footprint::FootprintBand band;
        band.z_hi            = footprint::scaled_z(10.);
        band.hard            = { s.parts[i] };
        profiles[i].bands    = { band };
        profiles[i].shadow   = { s.parts[i] };
        arrangement::ArrangePolygon item;
        item.poly          = ExPolygon(Geometry::convex_hull(s.parts[i].contour.points));
        item.has_footprint = true;
        item.footprint_id  = int(i);
        item.inflation     = half_spacing(s);
        item.itemid        = int(i);
        item.bed_idx       = 0;
        items.push_back(std::move(item));
    }
    arrangement::ArrangeParams params;
    params.min_obj_distance = scaled<coord_t>(s.spacing);
    params.allow_rotations  = s.rotations;
    footprint::RasterOptions options;
    options.cells           = cells;
    const auto start        = std::chrono::steady_clock::now();
    footprint::raster_arrange(items, {}, bed_polygon(s), params,
                              [&profiles](int id) { return footprint::FootprintLookup{ &profiles[size_t(id)], 0. }; }, options);
    return layout_of(items, seconds_since(start));
}

void write_points(std::ostream &out, const char *tag, const Polygon &polygon)
{
    out << tag << ' ' << polygon.size();
    for (const Point &p : polygon.points)
        out << ' ' << unscale<double>(p.x()) << ' ' << unscale<double>(p.y());
    out << '\n';
}

void write_instance(const Scenario &s, const std::filesystem::path &file)
{
    std::ofstream out(file);
    out.precision(9);
    out << "bed " << s.bed_w << ' ' << s.bed_h << "\nspacing " << s.spacing << "\nrotations " << (s.rotations ? 1 : 0) << '\n';
    for (const ExPolygon &part : s.parts) {
        // One outline per part: the grown part, and its holes shrunk by as much.
        ExPolygons grown = offset_ex(part, float(half_spacing(s)), jtSquare);
        const ExPolygon &outline = *std::max_element(grown.begin(), grown.end(), [](const ExPolygon &a, const ExPolygon &b) { return a.area() < b.area(); });
        write_points(out, "item", outline.contour);
        for (Polygon hole : outline.holes) {
            hole.reverse();
            write_points(out, "hole", hole);
        }
    }
}

std::optional<Layout> read_layout(const std::filesystem::path &file, size_t num_parts)
{
    std::ifstream in(file);
    if (!in)
        return std::nullopt;
    Layout      layout;
    std::string line;
    while (std::getline(in, line)) {
        std::istringstream fields(line);
        if (line.rfind("time_s", 0) == 0) {
            std::string tag;
            fields >> tag >> layout.seconds;
            continue;
        }
        Placement p;
        double    x = 0., y = 0.;
        if (fields >> p.bed >> x >> y >> p.rotation) {
            p.translation = Point(scaled<coord_t>(x), scaled<coord_t>(y));
            layout.placements.push_back(p);
        }
    }
    if (layout.placements.size() != num_parts)
        return std::nullopt;
    return layout;
}

struct Score
{
    bool   valid = true;
    size_t overlaps = 0, outside = 0, unplaced = 0;
    int    plates = 0;
    double first_fill = 0.;  // part area on the first plate, share of the bed
    double plate_score = 0.; // plates used, the last counted by its fill: lower is better
    double seconds = 0.;
};

std::string box_text(const BoundingBox &box)
{
    char text[128];
    std::snprintf(text, sizeof(text), "[%.2f, %.2f]-[%.2f, %.2f]", unscale<double>(box.min.x()), unscale<double>(box.min.y()),
                  unscale<double>(box.max.x()), unscale<double>(box.max.y()));
    return text;
}

// Every placed part, grown by half the spacing less a tolerance, must lie inside the bed and not
// overlap another part on its plate.
Score score(const Scenario &s, const Layout &layout)
{
    const double tolerance = 0.1; // libnest2d leaves inflated hulls touching within about this
    const float  grow      = float(scaled<double>(s.spacing / 2. - tolerance));
    const double bed_area  = s.bed_w * s.bed_h;
    Score        result;
    result.seconds = layout.seconds;

    struct Placed { int bed; ExPolygons shape; BoundingBox box; double area; size_t index; };
    std::vector<Placed> placed;
    const ExPolygons    bed{ ExPolygon(bed_polygon(s)) };
    std::map<int, double> area_by_plate;
    for (size_t i = 0; i < s.parts.size(); ++i) {
        const Placement &p = layout.placements[i];
        if (p.bed < 0) {
            ++result.unplaced;
            continue;
        }
        ExPolygon part = s.parts[i];
        part.rotate(p.rotation);
        part.translate(p.translation);
        Placed item{ p.bed, offset_ex(part, grow), {}, unscale<double>(unscale<double>(part.area())), i };
        item.box = get_extents(item.shape);
        if (!diff_ex(item.shape, bed).empty() && area(diff_ex(item.shape, bed)) > scaled<double>(0.01) * scaled<double>(0.01))
            ++result.outside;
        area_by_plate[p.bed] += item.area;
        result.plates = std::max(result.plates, p.bed + 1);
        placed.push_back(std::move(item));
    }
    for (size_t i = 0; i < placed.size(); ++i)
        for (size_t j = i + 1; j < placed.size(); ++j)
            if (placed[i].bed == placed[j].bed && placed[i].box.overlap(placed[j].box) &&
                area(intersection_ex(placed[i].shape, placed[j].shape)) > scaled<double>(0.1) * scaled<double>(0.1)) {
                if (result.overlaps == 0 && std::getenv("ARRANGE_BENCH_DEBUG") != nullptr)
                    std::fprintf(stderr, "overlap: parts %zu and %zu on plate %d, %.3f mm2, boxes %s / %s\n", placed[i].index, placed[j].index,
                                 placed[i].bed, unscale<double>(unscale<double>(area(intersection_ex(placed[i].shape, placed[j].shape)))),
                                 box_text(placed[i].box).c_str(), box_text(placed[j].box).c_str());
                ++result.overlaps;
            }
    result.valid      = result.overlaps == 0 && result.outside == 0;
    result.first_fill = area_by_plate[0] / bed_area;
    result.plate_score = result.plates == 0 ? 0. : double(result.plates - 1) + area_by_plate[result.plates - 1] / bed_area;
    return result;
}

} // namespace

int main(int argc, char **argv)
{
    if (argc < 2) {
        std::cerr << "usage: arrange_benchmark <directory> [<scenario name filter>]\n";
        return 2;
    }
    const std::filesystem::path dir = argv[1];
    const std::string           filter = argc > 2 ? argv[2] : "";
    std::filesystem::create_directories(dir);

    std::printf("| Scenario | Parts | Engine | Valid | Unplaced | Plates | First plate fill | Plate score | Time (s) |\n");
    std::printf("| --- | ---: | --- | --- | ---: | ---: | ---: | ---: | ---: |\n");
    for (const Scenario &s : scenarios()) {
        if (!filter.empty() && s.name.find(filter) == std::string::npos)
            continue;
        write_instance(s, dir / (s.name + ".instance.txt"));
        std::vector<std::pair<std::string, Layout>> layouts{ { "A hulls (libnest2d)", run_hulls(s) },
                                                             { "C raster (#13037)", run_raster(s) },
                                                             { "backend B, 960 cells", run_backend_b(s, 960) },
                                                             { "backend B, 1280 cells", run_backend_b(s, 1280) } };
        for (const auto &entry : std::filesystem::directory_iterator(dir)) {
            const std::string file = entry.path().filename().string();
            const std::string prefix = s.name + ".", suffix = ".out.txt";
            if (file.rfind(prefix, 0) == 0 && file.size() > prefix.size() + suffix.size() &&
                file.compare(file.size() - suffix.size(), suffix.size(), suffix) == 0)
                if (std::optional<Layout> layout = read_layout(entry.path(), s.parts.size()))
                    layouts.emplace_back(file.substr(prefix.size(), file.size() - prefix.size() - suffix.size()), std::move(*layout));
        }
        for (const auto &[engine, layout] : layouts) {
            const Score sc = score(s, layout);
            std::printf("| %s | %zu | %s | %s | %zu | %d | %.1f%% | %.3f | %.2f |\n", s.name.c_str(), s.parts.size(), engine.c_str(),
                        sc.valid ? "yes" : (std::to_string(sc.overlaps) + " overlaps, " + std::to_string(sc.outside) + " outside").c_str(),
                        sc.unplaced, sc.plates, 100. * sc.first_fill, sc.plate_score, sc.seconds);
            std::fflush(stdout);
        }
    }
    return 0;
}
