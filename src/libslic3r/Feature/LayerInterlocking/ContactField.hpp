#ifndef slic3r_LayerInterlocking_ContactField_hpp_
#define slic3r_LayerInterlocking_ContactField_hpp_

#include <vector>

#include "BoundingBox.hpp"
#include "ExPolygon.hpp"
#include "Point.hpp"

namespace Slic3r {
namespace LayerInterlocking {

struct PairLayerField
{
    ExPolygons  u_closed;
    ExPolygons  raw_contact;
    BoundingBox contact_bbox;
    bool        valid { false };
};

struct ContactMetrics
{
    ExPolygon zone;
    Point     center { 0, 0 };
    Vec2d     normal_a_to_b { 1., 0. };
    Vec2d     tangent { 0., 1. };
    double    depth_a_mm { 0. };
    double    depth_b_mm { 0. };
    double    total_thickness_mm { 0. };
    double    seam_span_mm { 0. };
    double    local_gap_mm { 0. }; // Measured minimum local CAD gap between slices_a and slices_b across zone
};

// Build a locally bridged closed union that only keeps bridge fill pieces pinched between >= 2 distinct members.
ExPolygons build_safe_closed_union(const std::vector<ExPolygons> &members,
                                   const ExPolygons              &contacts,
                                   coord_t                        effective_gap_distance);

// Build the coordinate-free contact field and locally gap-bridged closed union for one layer pair.
PairLayerField build_pair_layer_field(const ExPolygons &slices_a,
                                      const ExPolygons &slices_b,
                                      coord_t           contact_distance);

// True 3D Z-shell safe interior mask M_Z(z) = intersection_{k=-bot}^{+top} U_closed(z+k),
// clipped to a local window around contact_bbox for O(local) speed across 500+ layers.
ExPolygons compute_local_z_safe_mask(size_t                         layer_idx,
                                     const std::vector<ExPolygons> &closed_unions,
                                     const BoundingBox             &contact_bbox,
                                     int                            top_layers,
                                     int                            bottom_layers,
                                     coord_t                        window_pad);

// Check whether the first inner wall (Wall 1, or fill cavity when wall_loops <= 1) of `u_closed`
// forms a continuous connected passage directly across `zone` linking both `slices_a` and `slices_b`.
// Mirrors PerimeterGenerator::process_classic() Loop 0 (-outer_half_w) -> Loop 1 (-inner_pass_erode).
bool contact_zone_connects_inner_walls(const ExPolygons &slices_a,
                                       const ExPolygons &slices_b,
                                       const ExPolygons &u_closed,
                                       const ExPolygon  &zone,
                                       coord_t           outer_half_w,
                                       coord_t           inner_pass_erode);

// Measure local material depths D_A, D_B, total seam wall thickness T_total, curved seam span,
// and directed distance-field normal n_{A->B} without any PCA / bounding-box axis fitting.
ContactMetrics measure_contact_zone(const ExPolygons &slices_a,
                                    const ExPolygons &slices_b,
                                    const ExPolygons &u_closed,
                                    const ExPolygon  &zone,
                                    double            max_probe_mm = 6.0);

// Partition the closed cluster silhouette `u_closed` into exact mutually disjoint base domains
// {D_i^(0)} whose union equals `u_closed`. CAD overlaps are resolved deterministically by member
// order, and small contact gaps (<= contact_distance) are split symmetrically at their midpoint.
std::vector<ExPolygons> compute_disjoint_base_partition(const std::vector<ExPolygons> &member_slices,
                                                        const ExPolygons              &u_closed,
                                                        coord_t                        contact_distance);

} // namespace LayerInterlocking
} // namespace Slic3r

#endif // slic3r_LayerInterlocking_ContactField_hpp_
