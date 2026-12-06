#include "FootprintRequests.hpp"

#include <tbb/task_arena.h>

#include "libslic3r/FilamentMixer.hpp"
#include "libslic3r/GCode/WipeTowerEstimate.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/PresetBundle.hpp"
#include "libslic3r/PrintBase.hpp"

#include "slic3r/GUI/GUI_App.hpp"
#include "slic3r/GUI/PartPlate.hpp"
#include "slic3r/GUI/Plater.hpp"

#include <boost/log/trivial.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <exception>
#include <thread>

namespace Slic3r::GUI {

namespace {

// Each footprint print already runs in parallel inside; two at once keeps the cores busy on small
// parts without doubling peak memory on big ones.
constexpr size_t max_concurrent_builds = 2;

} // namespace

std::unordered_map<size_t, InstanceFootprint> &instance_footprints()
{
    static std::unordered_map<size_t, InstanceFootprint> footprints;
    return footprints;
}

footprint::FootprintCache &footprint_cache()
{
    static footprint::FootprintCache cache;
    return cache;
}

std::shared_ptr<const footprint::PlateContext> FootprintRequests::plate_context(PartPlate &plate)
{
    if (const auto it = m_plates.find(&plate); it != m_plates.end())
        return it->second;

    // The config the plate is sliced with, built as Plater::priv::update_background_process() and
    // BackgroundSlicingProcess::apply() do.
    PresetBundle          &bundle = *wxGetApp().preset_bundle;
    footprint::PlateInputs inputs;
    inputs.bbl_printer = bundle.is_bbl_vendor();
    DynamicPrintConfig config;
    if (bundle.get_printer_extruder_count() > 1) {
        std::vector<int> filament_maps = plate.get_real_filament_maps(bundle.project_config);
        std::vector<int> volume_maps   = plate.get_filament_volume_maps();
        if (volume_maps.empty())
            volume_maps = bundle.get_default_nozzle_volume_types_for_filaments(filament_maps);
        config                        = bundle.full_config(false, filament_maps, volume_maps);
        inputs.extruder_filament_info = bundle.get_extruder_filament_info();
    } else
        config = bundle.full_config(false);
    config.apply(*plate.config());

    const auto *mixed          = bundle.project_config.option<ConfigOptionBools>("filament_is_mixed");
    inputs.prime_tower_printed = prime_tower_is_printed(config, config.opt_enum<PrintSequence>("print_sequence"),
                                                        int(plate.get_extruders().size()), 1,
                                                        mixed != nullptr && has_any_mixed_filament(mixed->values));

    auto context = std::make_shared<const footprint::PlateContext>(std::move(config), std::move(inputs));
    m_plates.emplace(&plate, context);
    return context;
}

int FootprintRequests::request(const ModelInstance &instance, PartPlate &plate, bool may_slice)
{
    return request(instance, instance.get_transformation(), plate_context(plate), may_slice);
}

int FootprintRequests::request_turned(int id, double rotation)
{
    const Request           &original = m_requests[id];
    Geometry::Transformation trafo    = original.instance->get_transformation();
    trafo.set_rotation(Z, rotation);
    return request(*original.instance, trafo, original.plate, true);
}

int FootprintRequests::request(const ModelInstance &instance, const Geometry::Transformation &trafo,
                               std::shared_ptr<const footprint::PlateContext> plate, bool may_slice)
{
    const ModelObject &object = *instance.get_object();
    const uint64_t     key    = footprint::FootprintSource::key(object, trafo, *plate);
    instance_footprints()[instance.id().id] = { key, footprint::object_key(object, trafo) };
    if (const auto it = m_ids.find(key); it != m_ids.end())
        return it->second;

    Request request;
    request.key      = key;
    request.rotation = trafo.get_rotation(Z);
    request.instance = &instance;
    request.name     = object.name;
    request.profile  = footprint_cache().find(key);
    if (!request.profile && may_slice)
        request.source = std::make_unique<footprint::FootprintSource>(object, trafo, plate);
    request.plate = std::move(plate);

    const int id = int(m_requests.size());
    m_requests.push_back(std::move(request));
    m_ids.emplace(key, id);
    return id;
}

bool FootprintRequests::build(const std::function<bool()> &canceled, const std::function<void(size_t, size_t)> &progress, bool background)
{
    std::vector<Request *> missing;
    for (Request &request : m_requests)
        if (!request.profile && request.source)
            missing.push_back(&request);
    if (missing.empty())
        return true;

    std::atomic<size_t> next{ 0 }, done{ 0 };
    std::atomic<bool>   stop{ false };
    auto                stopped = [&stop] { return stop.load(); };
    auto                work    = [&] {
        for (size_t i = next++; i < missing.size() && !stop; i = next++) {
            Request &request = *missing[i];
            try {
                std::shared_ptr<const footprint::FootprintProfile> profile;
                const auto slice = [&] {
                    profile = std::make_shared<const footprint::FootprintProfile>(request.source->build(footprint::BandParams{}, stopped));
                };
                if (background)
                    tbb::task_arena(1).execute(slice);
                else
                    slice();
                footprint_cache().insert(request.key, profile);
                request.profile = std::move(profile);
            } catch (const CanceledException &) {
                stop = true;
            } catch (const std::exception &e) {
                BOOST_LOG_TRIVIAL(warning) << "Footprint of \"" << request.name << "\" failed, arranging it by its hull: " << e.what();
            }
            ++done;
        }
    };

    const auto               start = std::chrono::steady_clock::now();
    std::vector<std::thread> threads;
    for (size_t i = 0; i < std::min(background ? size_t(1) : max_concurrent_builds, missing.size()); ++i)
        threads.emplace_back(work);
    // This thread watches for cancellation and reports progress while the others slice.
    while (done < missing.size() && !stop) {
        if (canceled())
            stop = true;
        progress(done, missing.size());
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    for (std::thread &thread : threads)
        thread.join();
    BOOST_LOG_TRIVIAL(info) << "Footprints: sliced " << missing.size() << " of " << m_requests.size() << " in "
                            << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() << " s"
                            << (stop ? ", canceled" : "");
    return !stop;
}

void FootprintRequests::apply(arrangement::ArrangePolygons &items, const footprint::LayerAware *layer_aware) const
{
    for (arrangement::ArrangePolygon &item : items)
        if (const footprint::FootprintLookup footprint = lookup(item.footprint_id); footprint.profile != nullptr)
            footprint::apply_footprint(item, *footprint.profile, layer_aware);
}

footprint::FootprintLookup FootprintRequests::lookup(int id) const
{
    if (id < 0 || size_t(id) >= m_requests.size() || !m_requests[id].profile)
        return {};
    return { m_requests[id].profile.get(), m_requests[id].rotation };
}

void FootprintRequests::clear()
{
    m_requests.clear();
    m_ids.clear();
    m_plates.clear();
}

FootprintPrefetch::FootprintPrefetch()
{
    m_timer.SetOwner(this);
    Bind(wxEVT_TIMER, [this](wxTimerEvent &) { start(); });
}

FootprintPrefetch::~FootprintPrefetch() { cancel(); }

void FootprintPrefetch::schedule()
{
    cancel();
    if (wxGetApp().app_config->get("arrange", "background_profiles") == "1")
        m_timer.StartOnce(2000);
}

void FootprintPrefetch::cancel()
{
    m_timer.Stop();
    m_stop = true;
    if (m_thread.joinable())
        m_thread.join();
    m_stop = false;
    m_requests.reset();
}

void FootprintPrefetch::start()
{
    Plater *plater = wxGetApp().plater();
    if (plater == nullptr || wxGetApp().is_closing())
        return;
    // Footprints are for by-layer printing on flat beds, as ArrangeJob uses them.
    const DynamicPrintConfig &config = wxGetApp().preset_bundle->full_config();
    if (config.opt_enum<PrintSequence>("print_sequence") == PrintSequence::ByObject || config.opt_bool("belt_printer"))
        return;
    PartPlateList &plates = plater->get_partplate_list();
    const Model   &model  = plater->model();
    m_requests            = std::make_unique<FootprintRequests>();
    for (size_t oidx = 0; oidx < model.objects.size(); ++oidx)
        for (size_t inst_idx = 0; inst_idx < model.objects[oidx]->instances.size(); ++inst_idx) {
            const ModelInstance &instance = *model.objects[oidx]->instances[inst_idx];
            const int            plate    = plates.find_instance(int(oidx), int(inst_idx));
            if (instance.printable && plate >= 0)
                m_requests->request(instance, *plates.get_plate(plate), true);
        }
    m_thread = std::thread([this] { m_requests->build([this] { return m_stop.load(); }, [](size_t, size_t) {}, true); });
}

} // namespace Slic3r::GUI
