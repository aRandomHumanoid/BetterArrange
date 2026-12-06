#ifndef ARRANGEJOB_HPP
#define ARRANGEJOB_HPP


#include <map>
#include "libslic3r/Polygon.hpp"
#include <exception>
#include <optional>
#include <vector>

#include "Job.hpp"
#include "FootprintRequests.hpp"
#include "libslic3r/Arrange.hpp"
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/IMEXArrange.hpp"

namespace Slic3r {

class ModelInstance;
class ModelObject;

namespace GUI {

class Plater;
class PartPlate;

void set_arrange_polygon_bed_exclusion_extruders(arrangement::ArrangePolygon &polygon,
                                                  const ModelObject &object,
                                                  const PartPlate &plate,
                                                  const DynamicPrintConfig &config);

class ArrangeJob : public Job
{
public:
    // FORK: re-arrange to fix a G-code conflict (docs/fork/footprint-arrange-design.md, section 6.8):
    // the instances move, the other parts on their plate stay, and the moved parts keep extra spacing.
    struct FixRequest
    {
        std::vector<ObjectID> instances;
        coord_t               extra_spacing = 0;
    };

private:
    using ArrangePolygon = arrangement::ArrangePolygon;
    using ArrangePolygons = arrangement::ArrangePolygons;

    //BBS: add locked logic
    ArrangePolygons m_selected, m_unselected, m_unprintable, m_locked;
    std::vector<ModelInstance*> m_unarranged;
    std::map<int, ArrangePolygons> m_selected_groups;   // groups of selected items for sequential printing
    std::vector<int> m_uncompatible_plates;  // plate indices with different printing sequence than global

    // IMEX zone snapshot, taken on the main thread in prepare().
    //
    // process() runs on the worker thread (see Job::process). PartPlate::imex_primary_zone() is
    // non-const and calls ensure_imex_zones(), which reads wxGetApp().preset_bundle -- main-thread
    // GUI state -- on every call, and on a cache miss calls calc_imex_zones(), which destroys and
    // rebuilds std::vector<GLModel> members. ~GLModel issues glDeleteBuffers/glDeleteVertexArrays,
    // and no GL context is current on the worker, while the GUI thread may be painting those same
    // vectors from GLCanvas3D::on_paint. (imex_collision_zones() is itself const and merely reads
    // the member -- but it is only valid once imex_primary_zone() has warmed the cache, so it
    // cannot be moved off the main thread on its own.) Snapshotting plain geometry here keeps
    // every one of those touches on the main thread.
    //
    // The zones are stored already converted to plate-local coordinates, which is the space the
    // arranger works in.
    ImexArrangeInput m_imex;

    arrangement::ArrangeParams params;
    int current_plate_index = 0;
    Polygon bed_poly;
    Plater *m_plater;

    // BBS: add flag for whether on current part plate
    bool only_on_partplate{false};

    // FORK: footprint arrange (docs/fork/footprint-arrange-design.md).
    FootprintRequests m_footprints;
    bool              m_use_footprints{false};
    bool              m_concave_nesting{false};    // footprints go to the raster nester
    int               m_nesting_effort{1};         // the raster nester's effort, 0 to 2
    std::optional<footprint::LayerAware> m_layer_aware; // set when parts may stand under overhangs
    bool              m_automatic{false};          // started by cloning or adding a part: slice nothing new
    bool              m_footprint_fallback{false}; // the footprint layout failed its check
    std::optional<FixRequest> m_fix;               // set when re-arranging to fix a conflict
    // Arranges the fix's instances on their plate around its other parts.
    void prepare_fix();

    PartPlate *plate_of(const ModelInstance &instance);
    // Slices the footprints not in the cache, with progress. Returns false if canceled.
    bool build_footprints(Ctl &ctl);
    // Slices the footprints not in the cache and gives the items their outlines. Returns whether any
    // item now has a footprint.
    bool use_footprints(Ctl &ctl);
    // Gives the items the nester turned the footprint at their new rotation. Returns false if canceled.
    bool refresh_turned_footprints(Ctl &ctl);
    bool footprint_layout_valid() const;

    // clear m_selected and m_unselected, reserve space for next usage
    void clear_input();

    // Prepare the selected and unselected items separately. If nothing is
    // selected, behaves as if everything would be selected.
    void prepare_selected();

    void prepare_all();

    //BBS:prepare the items from current selected partplate
    void prepare_partplate();
    void prepare_wipe_tower();
    void prepare_belt_regions(int num_plates);
    void prepare_imex_zones();

    ArrangePolygon prepare_arrange_polygon(void *instance, const PartPlate *mapping_plate = nullptr);

protected:

    void check_unprintable();

public:

    void prepare();

    void process(Ctl &ctl) override;

    // FORK: `automatic` for arranges the user didn't ask for, which use only cached footprints.
    explicit ArrangeJob(bool automatic = false);

    explicit ArrangeJob(FixRequest fix); // FORK

    int status_range() const
    {
        // ensure finalize() is called after all operations in process() is finished.
        return int(m_selected.size() + m_unprintable.size() + 1);
    }

    void finalize(bool canceled, std::exception_ptr &e) override;
};

// The prime tower of the plate being sliced, to arrange around. A tower compacted by "No sparse
// layers" comes grown by the clearance the objects in placed need from it, which is then recorded in
// params; the inflation they will get counts towards it, so leave placed empty when they get none,
// and the tower keeps the whole toolhead radius.
std::optional<arrangement::ArrangePolygon> get_wipe_tower_arrangepoly(const Plater &, arrangement::ArrangeParams &params,
                                                                      const arrangement::ArrangePolygons &placed = {});

// The gap between logical beds in the x axis expressed in ratio of
// the current bed width.
static const constexpr double LOGICAL_BED_GAP = 1. / 5.;

//BBS: add sudoku-style strides for x and y
// Stride between logical beds
double bed_stride_x(const Plater* plater);
double bed_stride_y(const Plater* plater);

arrangement::ArrangeParams init_arrange_params(Plater *p);

}} // namespace Slic3r::GUI

#endif // ARRANGEJOB_HPP
