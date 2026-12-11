#ifndef slic3r_LayerInterlocking_ContactColumnTracker_hpp_
#define slic3r_LayerInterlocking_ContactColumnTracker_hpp_

#include <vector>

#include "Layer.hpp"
#include "ContactField.hpp"

namespace Slic3r {
namespace LayerInterlocking {

struct ContactSliceSample
{
    size_t         match_idx { 0 };
    size_t         layer_a { 0 };
    size_t         layer_b { 0 };
    ContactMetrics metrics;
};

struct ColumnLayerNode
{
    size_t           match_idx { 0 };
    size_t           layer_a { 0 };
    size_t           layer_b { 0 };
    ExPolygon        zone;
    BoundingBox      zone_bbox;
    Point            center { 0, 0 };
    Vec2d            normal_a_to_b { 1., 0. };
    Vec2d            tangent { 0., 1. };
    double           depth_a_mm { 0. };
    double           depth_b_mm { 0. };
    double           total_thickness_mm { 0. };
    double           seam_span_mm { 0. };
    double           local_gap_mm { 0. };
    InterlockingTier tier { InterlockingTier::None };
    bool             thin_is_a { false };
    double           ramp_factor { 1.0 };
    int              phase { 0 };
};

struct ContactColumn
{
    size_t                       id { 0 };
    size_t                       z_start { 0 };
    size_t                       z_end { 0 };
    double                       median_gap_mm { 0. };
    std::vector<ColumnLayerNode> nodes;
};

// Cluster per-layer contact zones into 3D contact columns, apply 5-layer sliding median
// filtering, normal direction smoothing (< 5 deg jitter), hysteresis tier classification,
// start/end linear depth ramping, and column-local deterministic phase indexing.
std::vector<ContactColumn> track_and_regularize_columns(
    const std::vector<std::vector<ContactSliceSample>> &samples_per_layer,
    coord_t                                             xy_link_tolerance);

} // namespace LayerInterlocking
} // namespace Slic3r

#endif // slic3r_LayerInterlocking_ContactColumnTracker_hpp_
