#ifndef FILLBEDJOB_HPP
#define FILLBEDJOB_HPP

#include "ArrangeJob.hpp"
#include "slic3r/GUI/Jobs/Job.hpp"
#include "libslic3r/Arrange.hpp"
#include "libslic3r/Point.hpp"
#include <exception>
#include <optional>

namespace Slic3r { namespace GUI {

class Plater;

class FillBedJob : public Job
{
    int     m_object_idx = -1;
    // ORCA: Source instance of the copies.
    int     m_instance_idx = 0;

    using ArrangePolygon  = arrangement::ArrangePolygon;
    using ArrangePolygons = arrangement::ArrangePolygons;

    ArrangePolygons m_selected;
    ArrangePolygons m_unselected;
    //BBS: add partplate related logic
    ArrangePolygons m_locked;;

    Points m_bedpts;

    arrangement::ArrangeParams params;

    int m_status_range = 0;
    Plater *m_plater;

    bool m_instances;

    // FORK: fill by footprints (docs/fork/footprint-arrange-design.md, section 6.5). The other parts
    // on the plate are fixed items with footprints of their own.
    FootprintRequests                    m_footprints;
    bool                                 m_use_footprints{false};
    bool                                 m_concave_nesting{false};
    int                                  m_nesting_effort{1};
    std::optional<footprint::LayerAware> m_layer_aware;
    // What each copy starts as; filling by footprints adds as many as fit.
    std::optional<ArrangePolygon>        m_copy;
    // Whether the placed items are relative to the plate, rather than where they go in the scene.
    bool                                 m_plate_local{true};

    // Places the instances and as many copies as fit by footprints. Returns false when that didn't work
    // out (canceled, nothing to fill by footprints, or a layout that fails the independent check), and
    // the items are then to be filled by hulls.
    bool fill_by_footprints(Ctl &ctl);

public:

    void prepare();
    void process(Ctl &ctl) override;

    FillBedJob(bool instances = false);

    int status_range() const
    {
        return m_status_range;
    }

    void finalize(bool canceled, std::exception_ptr &e) override;
};

}} // namespace Slic3r::GUI

#endif // FILLBEDJOB_HPP
