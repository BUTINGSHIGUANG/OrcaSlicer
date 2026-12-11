#include "ContactColumnTracker.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "ClipperUtils.hpp"

namespace Slic3r {
namespace LayerInterlocking {
namespace {

double sliding_median(const std::vector<double> &vals, size_t idx, size_t half_win)
{
    const size_t lo = (idx > half_win) ? (idx - half_win) : 0;
    const size_t hi = std::min(vals.size() - 1, idx + half_win);
    std::vector<double> buf;
    buf.reserve(hi - lo + 1);
    for (size_t i = lo; i <= hi; ++i)
        buf.push_back(vals[i]);
    std::sort(buf.begin(), buf.end());
    return buf[buf.size() / 2];
}

InterlockingTier classify_with_hysteresis(InterlockingTier prev_tier,
                                          double           da,
                                          double           db,
                                          double           t_total,
                                          double           w_seam,
                                          bool            &thin_is_a)
{
    const double d_min = std::min(da, db);
    const double d_max = std::max(da, db);
    thin_is_a          = (da < db);

    // Check Tier 1 (wide contact) with [2.6, 3.2] mm depth & [4.0, 5.0] mm span hysteresis.
    if (prev_tier == InterlockingTier::Tier1Wide) {
        if (d_min >= 2.6 && w_seam >= 4.0)
            return InterlockingTier::Tier1Wide;
    } else {
        if (d_min >= 3.2 && w_seam >= 5.0)
            return InterlockingTier::Tier1Wide;
    }

    // Check Tier 2 (asymmetric: one thin side, one thick side >= 3.2 mm).
    if (prev_tier == InterlockingTier::Tier2Asymmetric) {
        if (d_max >= 2.8 && d_min >= 1.2 && d_min < 3.4 && w_seam >= 1.8)
            return InterlockingTier::Tier2Asymmetric;
    } else {
        if (d_max >= 3.2 && d_min >= 1.4 && d_min < 3.2 && w_seam >= 2.0)
            return InterlockingTier::Tier2Asymmetric;
    }

    // Check Tier 3A (medium-narrow thin wall, [2.6, 3.0] mm hysteresis).
    if (prev_tier == InterlockingTier::Tier3AMediumNarrow) {
        if (t_total >= 2.6 && w_seam >= 1.3)
            return InterlockingTier::Tier3AMediumNarrow;
    } else {
        if (t_total >= 3.0 && w_seam >= 1.5)
            return InterlockingTier::Tier3AMediumNarrow;
    }

    // Check Tier 3B (narrow thin wall, [1.6, 1.8] mm hysteresis).
    if (prev_tier == InterlockingTier::Tier3BNarrow) {
        if (t_total >= 1.6 && w_seam >= 1.3)
            return InterlockingTier::Tier3BNarrow;
    } else {
        if (t_total >= 1.8 && w_seam >= 1.5)
            return InterlockingTier::Tier3BNarrow;
    }

    return InterlockingTier::Tier3CUltraNarrow;
}

} // namespace

std::vector<ContactColumn> track_and_regularize_columns(
    const std::vector<std::vector<ContactSliceSample>> &samples_per_layer,
    coord_t                                             xy_link_tolerance)
{
    std::vector<ContactColumn> columns;
    const coord_t link_pad = std::max<coord_t>(xy_link_tolerance, coord_t(scale_(0.8)));

    // Track active columns by their latest node's match_idx and zone bbox/polygon.
    std::vector<size_t> active_col_indices;

    for (size_t layer_pos = 0; layer_pos < samples_per_layer.size(); ++layer_pos) {
        const auto &layer_samples = samples_per_layer[layer_pos];
        if (layer_samples.empty())
            continue;

        // Prune columns that missed more than 1 matched layer.
        const size_t cur_match = layer_samples.front().match_idx;
        active_col_indices.erase(
            std::remove_if(active_col_indices.begin(), active_col_indices.end(),
                           [&](size_t col_idx) {
                               return cur_match > columns[col_idx].z_end + 2;
                           }),
            active_col_indices.end());

        std::vector<bool> col_claimed(active_col_indices.size(), false);
        std::vector<size_t> newly_active;

        for (const ContactSliceSample &sample : layer_samples) {
            const BoundingBox s_bb = get_extents(sample.metrics.zone);
            const BoundingBox s_bb_pad = s_bb.inflated(coordf_t(link_pad));

            size_t best_active_pos = size_t(-1);
            double best_score      = std::numeric_limits<double>::max();
            for (size_t a_i = 0; a_i < active_col_indices.size(); ++a_i) {
                if (col_claimed[a_i])
                    continue;
                const ContactColumn   &col  = columns[active_col_indices[a_i]];
                const ColumnLayerNode &prev = col.nodes.back();
                if (! s_bb_pad.overlap(prev.zone_bbox))
                    continue;
                // Confirm true XY proximity via polygon intersection after half-pad inflation.
                ExPolygons overlap = intersection_ex(
                    offset_ex(sample.metrics.zone, float(link_pad / 2)),
                    offset_ex(prev.zone, float(link_pad / 2)));
                if (overlap.empty())
                    continue;
                const double dist_sq = (sample.metrics.center - prev.center).cast<double>().squaredNorm();
                if (dist_sq < best_score) {
                    best_score      = dist_sq;
                    best_active_pos = a_i;
                }
            }

            ColumnLayerNode node;
            node.match_idx          = sample.match_idx;
            node.layer_a            = sample.layer_a;
            node.layer_b            = sample.layer_b;
            node.zone               = sample.metrics.zone;
            node.zone_bbox          = s_bb;
            node.center             = sample.metrics.center;
            node.normal_a_to_b      = sample.metrics.normal_a_to_b;
            node.tangent            = sample.metrics.tangent;
            node.depth_a_mm         = sample.metrics.depth_a_mm;
            node.depth_b_mm         = sample.metrics.depth_b_mm;
            node.total_thickness_mm = sample.metrics.total_thickness_mm;
            node.seam_span_mm       = sample.metrics.seam_span_mm;
            node.local_gap_mm       = sample.metrics.local_gap_mm;

            if (best_active_pos != size_t(-1)) {
                col_claimed[best_active_pos] = true;
                ContactColumn &col = columns[active_col_indices[best_active_pos]];
                col.z_end          = sample.match_idx;
                col.nodes.emplace_back(std::move(node));
            } else {
                ContactColumn col;
                col.id      = columns.size();
                col.z_start = sample.match_idx;
                col.z_end   = sample.match_idx;
                col.nodes.emplace_back(std::move(node));
                newly_active.push_back(columns.size());
                columns.emplace_back(std::move(col));
            }
        }
        active_col_indices.insert(active_col_indices.end(), newly_active.begin(), newly_active.end());
    }

    // Smooth metrics & normals, classify tiers with hysteresis, and compute ramp + phase.
    for (ContactColumn &col : columns) {
        const size_t n = col.nodes.size();
        if (n == 0)
            continue;

        std::vector<double> raw_da(n), raw_db(n), raw_t(n), raw_w(n), raw_gap(n);
        for (size_t i = 0; i < n; ++i) {
            raw_da[i]  = col.nodes[i].depth_a_mm;
            raw_db[i]  = col.nodes[i].depth_b_mm;
            raw_t[i]   = col.nodes[i].total_thickness_mm;
            raw_w[i]   = col.nodes[i].seam_span_mm;
            raw_gap[i] = col.nodes[i].local_gap_mm;
        }
        std::sort(raw_gap.begin(), raw_gap.end());
        col.median_gap_mm = raw_gap[n / 2];
        for (size_t i = 0; i < n; ++i) {
            col.nodes[i].depth_a_mm         = sliding_median(raw_da, i, 2);
            col.nodes[i].depth_b_mm         = sliding_median(raw_db, i, 2);
            col.nodes[i].total_thickness_mm = sliding_median(raw_t, i, 2);
            col.nodes[i].seam_span_mm       = sliding_median(raw_w, i, 2);
        }

        // Align normals against predecessor and smooth across a 5-layer window.
        std::vector<Vec2d> aligned_n(n);
        aligned_n[0] = col.nodes[0].normal_a_to_b;
        for (size_t i = 1; i < n; ++i) {
            Vec2d v = col.nodes[i].normal_a_to_b;
            if (v.dot(aligned_n[i - 1]) < 0.)
                v = -v;
            aligned_n[i] = v;
        }
        for (size_t i = 0; i < n; ++i) {
            const size_t lo = (i > 2) ? (i - 2) : 0;
            const size_t hi = std::min(n - 1, i + 2);
            Vec2d sum(0., 0.);
            for (size_t k = lo; k <= hi; ++k)
                sum += aligned_n[k];
            if (sum.norm() >= 1e-6)
                col.nodes[i].normal_a_to_b = sum.normalized();
            else
                col.nodes[i].normal_a_to_b = aligned_n[i];
            col.nodes[i].tangent = Vec2d(-col.nodes[i].normal_a_to_b.y(), col.nodes[i].normal_a_to_b.x());
        }

        InterlockingTier prev_tier = InterlockingTier::None;
        for (size_t i = 0; i < n; ++i) {
            ColumnLayerNode &node = col.nodes[i];
            bool thin_is_a        = false;
            node.tier             = classify_with_hysteresis(
                prev_tier, node.depth_a_mm, node.depth_b_mm,
                node.total_thickness_mm, node.seam_span_mm, thin_is_a);
            node.thin_is_a = thin_is_a;
            prev_tier      = node.tier;

            // Smooth linear ramp over first/last 3 layers when column spans >= 6 layers.
            if (n >= 6) {
                const size_t edge_dist = std::min(i, n - 1 - i);
                if (edge_dist == 0)
                    node.ramp_factor = 0.45;
                else if (edge_dist == 1)
                    node.ramp_factor = 0.70;
                else if (edge_dist == 2)
                    node.ramp_factor = 0.90;
                else
                    node.ramp_factor = 1.0;
            } else {
                node.ramp_factor = 1.0;
            }

            // Deterministic column-local phase strictly from (match_idx - z_start).
            node.phase = int(node.match_idx - col.z_start);
        }
    }

    return columns;
}

} // namespace LayerInterlocking
} // namespace Slic3r
