#ifndef slic3r_FootprintRequests_hpp_
#define slic3r_FootprintRequests_hpp_

// FORK: the footprints one arrange needs (docs/fork/footprint-arrange-design.md, section 6.1).

#include "libslic3r/Arrange.hpp"
#include "libslic3r/FootprintArrange/FootprintArrange.hpp"
#include "libslic3r/FootprintArrange/FootprintCache.hpp"
#include "libslic3r/FootprintArrange/FootprintPrint.hpp"

#include <wx/event.h>
#include <wx/timer.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

namespace Slic3r {

class ModelInstance;

namespace GUI {

class PartPlate;

// Profiles survive between arranges for the whole session.
footprint::FootprintCache &footprint_cache();

// The footprint each instance last asked for, by instance id: what the Prepare view's footprint overlay
// draws, while the instance's object_key still matches. Main thread only.
struct InstanceFootprint
{
    uint64_t key        = 0; // in footprint_cache()
    uint64_t object_key = 0; // footprint::object_key() of the instance when it asked
};
std::unordered_map<size_t, InstanceFootprint> &instance_footprints();

// Gathered on the main thread while arrange builds its items, built on the arrange worker, then
// applied to the items. Instances with the same object, rotation and plate config share a footprint.
class FootprintRequests
{
public:
    // Main thread. The id to store in ArrangePolygon::footprint_id. Without `may_slice`, only a
    // footprint the cache already holds will be used.
    int request(const ModelInstance &instance, PartPlate &plate, bool may_slice);
    // Main thread. The footprint of request `id`'s part turned to Z rotation `rotation`.
    int request_turned(int id, double rotation);

    // Worker thread. Slices the footprints the cache doesn't hold, a few at a time, reporting
    // progress(done, total). Returns false if canceled. A part that fails to slice keeps its usual
    // outline. In the background, one at a time on one core.
    bool build(const std::function<bool()> &canceled, const std::function<void(size_t done, size_t total)> &progress,
               bool background = false);

    // Gives every item with an available footprint that footprint's outline, and with `layer_aware`
    // its height bands.
    void apply(arrangement::ArrangePolygons &items, const footprint::LayerAware *layer_aware) const;

    footprint::FootprintLookup lookup(int id) const;
    bool                       empty() const { return m_requests.empty(); }
    void                       clear();

private:
    struct Request
    {
        uint64_t                                           key      = 0;
        double                                             rotation = 0.; // Z rotation the footprint is built at
        const ModelInstance                               *instance = nullptr; // the first to ask for it; main thread only
        std::string                                        name;               // its object's, for the log
        std::shared_ptr<const footprint::PlateContext>     plate;
        std::unique_ptr<footprint::FootprintSource>        source; // only when the cache didn't have it
        std::shared_ptr<const footprint::FootprintProfile> profile;
    };

    std::shared_ptr<const footprint::PlateContext> plate_context(PartPlate &plate);
    int request(const ModelInstance &instance, const Geometry::Transformation &trafo,
                std::shared_ptr<const footprint::PlateContext> plate, bool may_slice);

    std::vector<Request>                                              m_requests;
    std::unordered_map<uint64_t, int>                                 m_ids;
    std::map<const PartPlate *, std::shared_ptr<const footprint::PlateContext>> m_plates;
};

// Slices footprints in the background while the app is idle, so an explicit arrange finds them in the
// cache (design doc, section 6.1, "Background profiles"). Works only with the arrange setting on.
class FootprintPrefetch : public wxEvtHandler
{
public:
    FootprintPrefetch();
    ~FootprintPrefetch() override;

    // Main thread, after the model or the settings change: starts once they have been quiet a while.
    void schedule();
    // Main thread: stops the background work and waits for it.
    void cancel();

private:
    void start();

    wxTimer                            m_timer;
    std::thread                        m_thread;
    std::atomic<bool>                  m_stop{ false };
    std::unique_ptr<FootprintRequests> m_requests;
};

} // namespace GUI
} // namespace Slic3r

#endif // slic3r_FootprintRequests_hpp_
