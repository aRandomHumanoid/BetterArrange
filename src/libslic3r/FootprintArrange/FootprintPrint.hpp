#pragma once

#include "Footprint.hpp"

#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"

#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace Slic3r::footprint {

// What the plate decides for every object on it, and so can't be seen from one object alone.
struct PlateInputs
{
    // A printed prime tower turns independent support layer height off (normalize_fdm_2()).
    bool prime_tower_printed = false;
    // Print::is_BBL_printer(), which picks nozzles on multi-nozzle printers.
    bool bbl_printer = false;
    // Print::set_extruder_filament_info(), for printers with more than one extruder.
    std::vector<std::vector<DynamicPrintConfig>> extruder_filament_info;
};

// The config a plate slices its objects with, made once per plate and shared by their sources.
struct PlateContext
{
    PlateContext(DynamicPrintConfig config, PlateInputs inputs = {});

    DynamicPrintConfig config; // the full config, plate settings applied
    PlateInputs        inputs;
    uint64_t           key = 0; // of everything above that can change geometry
};

// One object copied out of the scene, to be sliced with its plate's config. Made on the thread that
// owns the model; build() may then run on any thread, concurrently with other sources.
class FootprintSource
{
public:
    // `trafo` places the object as an instance would; only its rotation, scale, mirror and Z offset
    // matter, not its XY offset.
    FootprintSource(const ModelObject &object, const Geometry::Transformation &trafo, std::shared_ptr<const PlateContext> plate);
    FootprintSource(const ModelObject &object, const ModelInstance &instance, const DynamicPrintConfig &plate_config,
                    PlateInputs inputs = {});

    // Equal keys slice to equal profiles. Cheap enough to look up the cache before copying anything.
    static uint64_t key(const ModelObject &object, const Geometry::Transformation &trafo, const PlateContext &plate);
    uint64_t        key() const { return m_key; }

    // Slices the object on its own, with bed clipping, skirt and prime tower turned off, and
    // extracts its profile in the instance frame. Throws CanceledException once `canceled`
    // returns true, and SlicingError if the object can't be sliced.
    FootprintProfile build(const BandParams &params, const std::function<bool()> &canceled = {}) const;

private:
    Model                               m_model; // exactly one object with one instance, on a bed of its own
    Vec2d                               m_bed_size{ 0., 0. };
    std::shared_ptr<const PlateContext> m_plate;
    uint64_t                            m_key = 0;
};

// Hash of everything about an object placed by `trafo` that can change its slices, supports or
// brim, except the XY offset. Uses the same change markers Print::apply() does.
uint64_t object_key(const ModelObject &object, const Geometry::Transformation &trafo);

// Hash of a full config, leaving out keys that only place things on the bed.
uint64_t config_key(const DynamicPrintConfig &config);

} // namespace Slic3r::footprint
