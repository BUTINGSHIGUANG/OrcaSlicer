#include "CanonicalTierPlanner.hpp"

#include <algorithm>
#include <cmath>

#include "ClipperUtils.hpp"
#include "ContactField.hpp"

namespace Slic3r {
namespace LayerInterlocking {
namespace {

ExPolygons simplify_clean_ex(ExPolygons polys, double min_diam_mm)
{
    if (polys.empty())
        return {};
    polys = opening_ex(polys, float(scale_(0.5 * min_diam_mm)));
    if (polys.empty())
        return {};
    Polygons simp;
    for (const ExPolygon &ex : polys) {
        Polygons p = ex.simplify_p(scale_(0.02));
        simp.insert(simp.end(), std::make_move_iterator(p.begin()), std::make_move_iterator(p.end()));
    }
    return simp.empty() ? ExPolygons{} : union_ex(simp);
}

} // namespace

ExPolygons filter_rooted_transfer_pieces(ExPolygons      &&core,
                                         const ExPolygons &owner,
                                         coord_t           min_width)
{
    if (core.empty() || owner.empty())
        return {};
    core = opening_ex(core, float(std::max<coord_t>(1, min_width / 2)));
    if (core.empty())
        return {};
    const ExPolygons owner_near = offset_ex(owner, float(std::max<coord_t>(1, scale_(INTERLOCKING_ROOT_TOLERANCE))));
    ExPolygons attached;
    attached.reserve(core.size());
    for (ExPolygon &piece : core)
        if (! intersection_ex(piece, owner_near).empty())
            attached.emplace_back(std::move(piece));
    return attached;
}

CandidateShiftTransfer plan_column_shift(const ExPolygons          &slices_a,
                                         const ExPolygons          &slices_b,
                                         const ExPolygons          &u_closed,
                                         const ExPolygons          &m_z,
                                         const ColumnLayerNode     &node,
                                         const PairParticipantMeta &meta_a,
                                         const PairParticipantMeta &meta_b,
                                         const PlannerSettings     &settings)
{
    CandidateShiftTransfer out;
    out.body_a_idx = meta_a.body_idx;
    out.body_b_idx = meta_b.body_idx;
    out.layer_a    = node.layer_a;
    out.layer_b    = node.layer_b;
    out.tier       = node.tier;

    // Outermost visible skin layers (where M_Z is empty) and micro point contacts keep exact CAD seam.
    if (m_z.empty() || node.seam_span_mm < 1.0)
        return out;

    const int  lps    = std::max(1, settings.layers_per_side);
    const bool a_owns = ((node.phase / lps) % 2) == 0;
    out.a_owns        = a_owns;

    const ExPolygons &owner = a_owns ? slices_a : slices_b;
    const ExPolygons &recv  = a_owns ? slices_b : slices_a;

    // Depth-guarded shift distance:
    // - Ultra-thin receiver (< 1.15 mm): no inner-wall backing; keep CAD seam on this phase.
    // - Tight receiver (1.15 .. 2.4 mm): shallow interlock well inside receiver thickness
    //   (Wall 0 remains 100% locked to base_domains so thin straps/trims are never severed).
    // - Moderate receiver (2.4 .. 4.0 mm): preserve >= 1.0 mm opposite-wall backing so Wall 1 isn't grazed.
    // - Wide receiver (>= 4.0 mm): full configured extension * 3-layer boundary ramp.
    const double ext_mm        = std::max(0.4, unscale<double>(settings.extension));
    const double recv_depth_mm = a_owns ? node.depth_b_mm : node.depth_a_mm;
    double       d_lap_mm      = 0.;
    if (recv_depth_mm < 1.15) {
        return out;
    } else if (recv_depth_mm < 2.4) {
        d_lap_mm = std::min(ext_mm, std::max(0.85, 0.72 * recv_depth_mm)) * node.ramp_factor;
    } else if (recv_depth_mm < 4.0) {
        d_lap_mm = std::min(ext_mm, std::max(1.5, recv_depth_mm - 1.0)) * node.ramp_factor;
    } else {
        d_lap_mm = ext_mm * node.ramp_factor;
    }

    const coord_t line_w = std::max<coord_t>(coord_t(scale_(0.40)), std::max(meta_a.outer_line_width, meta_b.outer_line_width));

    const float win_pad   = float(coord_t(scale_(d_lap_mm)) + coord_t(scale_(1.5)));
    ExPolygons  local_win = offset_ex(node.zone, win_pad);
    ExPolygons  u_local   = intersection_ex(u_closed, local_win);
    if (u_local.empty())
        return out;

    const coord_t outer_half_w = std::max<coord_t>(
        coord_t(scale_(0.20)),
        std::max(meta_a.outer_line_width, meta_b.outer_line_width) / 2);
    coord_t inner_pass_erode = std::max(meta_a.inner_pass_erode, meta_b.inner_pass_erode);
    if (inner_pass_erode <= 0)
        inner_pass_erode = std::max<coord_t>(coord_t(scale_(0.40)), std::max(meta_a.inner_line_width, meta_b.inner_line_width));
    if (! contact_zone_connects_inner_walls(slices_a, slices_b, u_local, node.zone, outer_half_w, inner_pass_erode))
        return out;

    // Wall 0 exterior is kept 100% locked via base_domains (outer_clip_domain), while m_z
    // protects the outermost 1 visible top/bottom skin layer. Leaving m_core un-eroded in XY
    // eliminates any 0.46 mm outer collar sliver that could nick Wall 1 near concave corners.
    ExPolygons m_core = intersection_ex(u_local, m_z);
    if (m_core.empty())
        return out;

    // Pure smooth rounded offset envelope (no square sawtooth lobes!) with root-preserving cleanup
    // so the root edge against `owner` is never eroded into a trapped CAD-seam moat.
    ExPolygons lap        = offset_ex(node.zone, float(scale_(d_lap_mm)));
    ExPolygons raw_core   = intersection_ex(intersection_ex(lap, recv), m_core);
    ExPolygons owner_root = intersection_ex(offset_ex(node.zone, float(scale_(0.60))), owner);
    ExPolygons joined     = owner_root.empty() ? raw_core : union_ex(raw_core, owner_root);
    joined                = simplify_clean_ex(std::move(joined), 0.44);
    ExPolygons core       = intersection_ex(joined, recv);
    core                  = filter_rooted_transfer_pieces(std::move(core), owner, line_w);
    if (core.empty() || area(core) < double(line_w) * double(line_w))
        return out;

    out.transfer_core = std::move(core);
    return out;
}

} // namespace LayerInterlocking
} // namespace Slic3r
