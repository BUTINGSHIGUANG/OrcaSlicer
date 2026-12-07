#include "ContactField.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "ClipperUtils.hpp"

namespace Slic3r {
namespace LayerInterlocking {
namespace {

Point closest_point_on_polygons(const Polygons &polys, const Point &query, double &best_dist_sq)
{
    best_dist_sq = std::numeric_limits<double>::max();
    Point best   = query;
    for (const Polygon &poly : polys) {
        const size_t n = poly.points.size();
        if (n == 0)
            continue;
        for (size_t i = 0; i < n; ++i) {
            const Point &a  = poly.points[i];
            const Point &b  = poly.points[(i + 1) % n];
            const Vec2d  ab = (b - a).cast<double>();
            const double len_sq = ab.squaredNorm();
            Vec2d        proj = a.cast<double>();
            if (len_sq > 1e-6) {
                const double t = std::clamp((query - a).cast<double>().dot(ab) / len_sq, 0.0, 1.0);
                proj += ab * t;
            }
            const double d_sq = (query.cast<double>() - proj).squaredNorm();
            if (d_sq < best_dist_sq) {
                best_dist_sq = d_sq;
                best         = Point(coord_t(std::llround(proj.x())), coord_t(std::llround(proj.y())));
            }
        }
    }
    return best;
}

Vec2d polygon_area_centroid(const ExPolygons &polys)
{
    double sum_x = 0., sum_y = 0., total_a = 0.;
    for (const ExPolygon &ex : polys) {
        const double a = ex.area();
        if (a <= 0.)
            continue;
        const Point c = ex.contour.centroid();
        sum_x += double(c.x()) * a;
        sum_y += double(c.y()) * a;
        total_a += a;
    }
    if (total_a > 0.)
        return Vec2d(sum_x / total_a, sum_y / total_a);
    const BoundingBox bb = get_extents(polys);
    return bb.defined ? bb.center().cast<double>() : Vec2d(0., 0.);
}

// Measure local thickness (2 * max erosion radius before disappearing near `zone`) in mm.
double probe_local_thickness_mm(const ExPolygons &local_body, const ExPolygon &zone, double max_probe_mm)
{
    if (local_body.empty())
        return 0.;
    double lo = 0.05;
    double hi = std::max(0.5, max_probe_mm * 0.5);
    auto exists_at = [&](double r_mm) -> bool {
        const float r = float(scale_(r_mm));
        ExPolygons eroded = offset_ex(local_body, -r);
        if (eroded.empty())
            return false;
        ExPolygons zone_reach = offset_ex(zone, r + float(scale_(0.45)));
        return ! intersection_ex(eroded, zone_reach).empty();
    };
    if (! exists_at(lo))
        return 0.;
    if (exists_at(hi))
        return 2.0 * hi;
    for (int iter = 0; iter < 7; ++iter) {
        const double mid = 0.5 * (lo + hi);
        if (exists_at(mid))
            lo = mid;
        else
            hi = mid;
    }
    return 2.0 * lo;
}

} // namespace

PairLayerField build_pair_layer_field(const ExPolygons &slices_a,
                                      const ExPolygons &slices_b,
                                      coord_t           contact_distance)
{
    PairLayerField field;
    if (slices_a.empty() || slices_b.empty())
        return field;

    const coord_t d_half = std::max<coord_t>(contact_distance / 2 + coord_t(scale_(0.02)), coord_t(scale_(0.02)));
    field.raw_contact    = intersection_ex(offset_ex(slices_a, float(d_half)), offset_ex(slices_b, float(d_half)));
    if (field.raw_contact.empty())
        return field;

    field.contact_bbox = get_extents(field.raw_contact);

    ExPolygons ab_union = union_ex(slices_a, slices_b);
    const coord_t win_r = std::max<coord_t>(contact_distance, coord_t(scale_(0.5)));
    ExPolygons local_win  = offset_ex(field.raw_contact, float(win_r));
    ExPolygons ab_local   = intersection_ex(ab_union, local_win);
    ExPolygons closed_loc = closing_ex(ab_local, float(d_half));
    closed_loc            = intersection_ex(closed_loc, offset_ex(field.raw_contact, float(scale_(0.5))));
    if (! closed_loc.empty()) {
        expolygons_append(ab_union, std::move(closed_loc));
        field.u_closed = union_ex(ab_union);
    } else {
        field.u_closed = std::move(ab_union);
    }
    field.valid = ! field.u_closed.empty();
    return field;
}

ExPolygons compute_local_z_safe_mask(size_t                         layer_idx,
                                     const std::vector<ExPolygons> &closed_unions,
                                     const BoundingBox             &contact_bbox,
                                     int                            top_layers,
                                     int                            bottom_layers,
                                     coord_t                        window_pad)
{
    if (layer_idx >= closed_unions.size() || ! contact_bbox.defined)
        return {};
    if (bottom_layers > 0 && layer_idx < size_t(bottom_layers))
        return {};
    if (top_layers > 0 && layer_idx + size_t(top_layers) >= closed_unions.size())
        return {};

    BoundingBox win_bb = contact_bbox;
    win_bb.offset(coordf_t(window_pad));
    Polygon win_poly;
    win_poly.points = {
        Point(win_bb.min.x(), win_bb.min.y()),
        Point(win_bb.max.x(), win_bb.min.y()),
        Point(win_bb.max.x(), win_bb.max.y()),
        Point(win_bb.min.x(), win_bb.max.y())
    };
    ExPolygons win_ex { ExPolygon(std::move(win_poly)) };

    ExPolygons mask = intersection_ex(closed_unions[layer_idx], win_ex);
    if (mask.empty())
        return {};

    for (int k = 1; k <= bottom_layers; ++k) {
        ExPolygons other = intersection_ex(closed_unions[layer_idx - size_t(k)], win_ex);
        if (other.empty())
            return {};
        mask = intersection_ex(mask, other);
        if (mask.empty())
            return {};
    }
    for (int k = 1; k <= top_layers; ++k) {
        ExPolygons other = intersection_ex(closed_unions[layer_idx + size_t(k)], win_ex);
        if (other.empty())
            return {};
        mask = intersection_ex(mask, other);
        if (mask.empty())
            return {};
    }
    return mask;
}

ContactMetrics measure_contact_zone(const ExPolygons &slices_a,
                                    const ExPolygons &slices_b,
                                    const ExPolygons &u_closed,
                                    const ExPolygon  &zone,
                                    double            max_probe_mm)
{
    ContactMetrics m;
    m.zone = zone;
    const BoundingBox zbb = get_extents(zone);
    m.center              = zbb.defined ? zbb.center() : Point(0, 0);

    const float pad = float(scale_(max_probe_mm + 1.0));
    ExPolygons  local_win = offset_ex(zone, pad);
    ExPolygons  local_a   = intersection_ex(slices_a, local_win);
    ExPolygons  local_b   = intersection_ex(slices_b, local_win);
    ExPolygons  local_u   = intersection_ex(u_closed, local_win);

    m.depth_a_mm         = probe_local_thickness_mm(local_a, zone, max_probe_mm);
    m.depth_b_mm         = probe_local_thickness_mm(local_b, zone, max_probe_mm);
    m.total_thickness_mm = probe_local_thickness_mm(local_u, zone, max_probe_mm);

    double total_perimeter_mm = unscale<double>(zone.contour.length());
    for (const Polygon &hole : zone.holes)
        total_perimeter_mm += unscale<double>(hole.length());
    m.seam_span_mm = 0.5 * total_perimeter_mm;

    // Distance-field directed normal n_{A->B} sampled along the contact boundary.
    const Polygons polys_a = to_polygons(local_a);
    const Polygons polys_b = to_polygons(local_b);
    Vec2d          acc_n(0., 0.);
    if (! polys_a.empty() && ! polys_b.empty() && ! zone.contour.points.empty()) {
        const Points &pts    = zone.contour.points;
        const size_t  n_pts  = pts.size();
        const size_t  stride = std::max<size_t>(1, n_pts / 48);
        for (size_t i = 0; i < n_pts; i += stride) {
            double      da_sq = 0., db_sq = 0.;
            const Point pa = closest_point_on_polygons(polys_a, pts[i], da_sq);
            const Point pb = closest_point_on_polygons(polys_b, pts[i], db_sq);
            const Vec2d v  = (pb - pa).cast<double>();
            const double norm = v.norm();
            if (norm > 1e-3)
                acc_n += v / norm;
        }
    }
    if (acc_n.norm() < 1e-3) {
        const ExPolygons near_win = offset_ex(zone, float(scale_(1.5)));
        const Vec2d      ca       = polygon_area_centroid(intersection_ex(local_a, near_win));
        const Vec2d      cb       = polygon_area_centroid(intersection_ex(local_b, near_win));
        acc_n                     = cb - ca;
    }
    if (acc_n.norm() >= 1e-6)
        m.normal_a_to_b = acc_n.normalized();
    else
        m.normal_a_to_b = Vec2d(1., 0.);
    m.tangent = Vec2d(-m.normal_a_to_b.y(), m.normal_a_to_b.x());
    return m;
}

std::vector<ExPolygons> compute_disjoint_base_partition(const std::vector<ExPolygons> &member_slices,
                                                        const ExPolygons              &u_closed,
                                                        coord_t                        contact_distance)
{
    const size_t k = member_slices.size();
    std::vector<ExPolygons> base(k);
    if (k == 0 || u_closed.empty())
        return base;

    ExPolygons assigned;
    for (size_t i = 0; i < k; ++i) {
        if (member_slices[i].empty())
            continue;
        ExPolygons mine = intersection_ex(member_slices[i], u_closed);
        if (! assigned.empty() && ! mine.empty())
            mine = diff_ex(mine, assigned);
        if (! mine.empty()) {
            expolygons_append(assigned, mine);
            assigned = union_ex(assigned);
            base[i]  = std::move(mine);
        }
    }

    ExPolygons rem = assigned.empty() ? u_closed : diff_ex(u_closed, assigned);
    if (! rem.empty()) {
        const coord_t step = std::max<coord_t>(coord_t(scale_(0.025)), contact_distance / 4 + coord_t(scale_(0.01)));
        for (int round = 0; round < 4 && ! rem.empty(); ++round) {
            std::vector<ExPolygons> candidates(k);
            for (size_t i = 0; i < k; ++i) {
                if (! base[i].empty())
                    candidates[i] = intersection_ex(offset_ex(base[i], float(step)), rem);
            }
            ExPolygons round_claimed;
            for (size_t i = 0; i < k; ++i) {
                if (candidates[i].empty())
                    continue;
                ExPolygons claim = round_claimed.empty() ? candidates[i] : diff_ex(candidates[i], round_claimed);
                if (! claim.empty()) {
                    expolygons_append(round_claimed, claim);
                    round_claimed = union_ex(round_claimed);
                    expolygons_append(base[i], std::move(claim));
                    base[i] = union_ex(base[i]);
                }
            }
            if (round_claimed.empty())
                break;
            rem = diff_ex(rem, round_claimed);
        }

        if (! rem.empty()) {
            const float touch_pad = float(std::max<coord_t>(contact_distance, coord_t(scale_(0.25))));
            for (ExPolygon &piece : rem) {
                size_t owner_idx = 0;
                double best_area = -1.0;
                ExPolygons grown = offset_ex(piece, touch_pad);
                for (size_t i = 0; i < k; ++i) {
                    if (base[i].empty())
                        continue;
                    const double a = area(intersection_ex(base[i], grown));
                    if (a > best_area) {
                        best_area = a;
                        owner_idx = i;
                    }
                }
                base[owner_idx].emplace_back(std::move(piece));
            }
            for (size_t i = 0; i < k; ++i)
                if (base[i].size() > 1)
                    base[i] = union_ex(base[i]);
        }
    }

    return base;
}

bool contact_zone_connects_inner_walls(const ExPolygons &slices_a,
                                       const ExPolygons &slices_b,
                                       const ExPolygons &u_closed,
                                       const ExPolygon  &zone,
                                       coord_t           outer_half_w,
                                       coord_t           inner_pass_erode)
{
    if (slices_a.empty() || slices_b.empty() || u_closed.empty() || zone.contour.points.empty())
        return false;

    const coord_t r_outer = std::max<coord_t>(1, outer_half_w);
    const coord_t r_inner = std::max<coord_t>(1, inner_pass_erode);
    const coord_t r_total = r_outer + r_inner;

    // Generous clipping window so artificial window cuts never erode into the probe area.
    const ExPolygons clip_win = offset_ex(zone, float(2 * r_total + coord_t(scale_(1.5))));
    const ExPolygons u_local  = intersection_ex(u_closed, clip_win);
    if (u_local.empty())
        return false;

    // Exact two-step erosion mirroring PerimeterGenerator::process_classic() Loop 0 -> Loop 1.
    const ExPolygons last_0 = offset_ex(u_local, -float(r_outer));
    if (last_0.empty())
        return false;
    const ExPolygons iw_core = offset_ex(last_0, -float(r_inner));
    if (iw_core.empty())
        return false;

    const ExPolygons probe_win = offset_ex(zone, float(r_total + coord_t(scale_(0.60))));
    const ExPolygons iw_near   = intersection_ex(iw_core, probe_win);
    if (iw_near.empty())
        return false;

    const ExPolygons local_a     = intersection_ex(slices_a, probe_win);
    const ExPolygons local_b_raw = intersection_ex(slices_b, probe_win);
    const ExPolygons local_b     = local_a.empty() ? local_b_raw : diff_ex(local_b_raw, local_a);
    if (local_a.empty() || local_b.empty())
        return false;

    const ExPolygons zone_touch = offset_ex(zone, float(scale_(0.08)));
    for (const ExPolygon &comp : iw_near) {
        if (! intersection_ex(comp, zone_touch).empty() &&
            ! intersection_ex(comp, local_a).empty() &&
            ! intersection_ex(comp, local_b).empty())
            return true;
    }
    return false;
}

} // namespace LayerInterlocking
} // namespace Slic3r
