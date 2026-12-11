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

double probe_zone_gap_mm(const ExPolygons &local_a,
                         const ExPolygons &local_b,
                         const ExPolygon  &zone,
                         double            max_gap_mm)
{
    if (local_a.empty() || local_b.empty() || zone.contour.points.empty())
        return max_gap_mm;

    const ExPolygons zone_pad = offset_ex(zone, float(scale_(0.05)));
    auto touches_at = [&](double g_mm) -> bool {
        const float r = float(scale_(0.5 * g_mm + 0.005));
        const ExPolygons hit = intersection_ex(offset_ex(local_a, r), offset_ex(local_b, r));
        return ! hit.empty() && ! intersection_ex(hit, zone_pad).empty();
    };

    if (touches_at(0.025))
        return 0.0;
    if (! touches_at(max_gap_mm))
        return max_gap_mm;

    double lo = 0.025;
    double hi = max_gap_mm;
    for (int iter = 0; iter < 5; ++iter) {
        const double mid = 0.5 * (lo + hi);
        if (touches_at(mid))
            hi = mid;
        else
            lo = mid;
    }
    return 0.5 * (lo + hi);
}

} // namespace

ExPolygons build_safe_closed_union(const std::vector<ExPolygons> &members,
                                   const ExPolygons              &contacts,
                                   coord_t                        effective_gap_distance)
{
    ExPolygons all_m;
    for (const ExPolygons &m : members)
        expolygons_append(all_m, m);
    if (all_m.empty())
        return {};
    ExPolygons ab_union = union_ex(all_m);
    if (ab_union.empty() || contacts.empty())
        return ab_union;

    const coord_t    d_half      = std::max<coord_t>(effective_gap_distance / 2 + coord_t(scale_(0.02)), coord_t(scale_(0.02)));
    const coord_t    win_r       = std::max<coord_t>(effective_gap_distance, coord_t(scale_(0.50)));
    const ExPolygons local_win   = offset_ex(contacts, float(win_r));
    const BoundingBox local_win_bb = get_extents(local_win);
    auto clip_local = [&](const ExPolygons &src) -> ExPolygons {
        ExPolygons sub;
        for (const ExPolygon &ex : src)
            if (get_extents(ex).overlap(local_win_bb))
                sub.push_back(ex);
        return sub.empty() ? ExPolygons{} : intersection_ex(sub, local_win);
    };
    const ExPolygons ab_local    = clip_local(ab_union);
    const ExPolygons closed_loc  = closing_ex(ab_local, float(d_half));
    const ExPolygons bridge_clip = offset_ex(contacts, float(std::max<coord_t>(d_half + coord_t(scale_(0.04)), coord_t(scale_(0.45)))));
    ExPolygons       bridge_fill = diff_ex(closed_loc, ab_local);
    if (bridge_fill.empty())
        return ab_union;

    std::vector<ExPolygons> member_touch;
    member_touch.reserve(members.size());
    for (const ExPolygons &m : members) {
        if (m.empty())
            continue;
        ExPolygons m_loc = clip_local(m);
        if (! m_loc.empty())
            member_touch.emplace_back(offset_ex(m_loc, float(scale_(0.04))));
    }
    if (member_touch.size() < 2)
        return ab_union;

    ExPolygons kept_bridge;
    kept_bridge.reserve(bridge_fill.size());
    std::vector<BoundingBox> mt_bbs;
    mt_bbs.reserve(member_touch.size());
    for (const ExPolygons &mt : member_touch)
        mt_bbs.push_back(get_extents(mt));
    for (ExPolygon &piece : bridge_fill) {
        const BoundingBox pbb = get_extents(piece);
        int touch_cnt = 0;
        for (size_t m = 0; m < member_touch.size(); ++m) {
            if (pbb.overlap(mt_bbs[m]) && ! intersection_ex(piece, member_touch[m]).empty()) {
                ++touch_cnt;
                if (touch_cnt >= 2)
                    break;
            }
        }
        if (touch_cnt >= 2)
            kept_bridge.emplace_back(std::move(piece));
    }

    if (kept_bridge.empty())
        return ab_union;
    ExPolygons safe_patch = intersection_ex(offset_ex(kept_bridge, float(scale_(0.025))), closed_loc);
    safe_patch            = intersection_ex(safe_patch, bridge_clip);
    if (safe_patch.empty())
        return ab_union;
    expolygons_append(ab_union, std::move(safe_patch));
    return union_ex(ab_union);
}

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
    field.u_closed     = build_safe_closed_union({ slices_a, slices_b }, field.raw_contact, contact_distance);
    field.valid        = ! field.u_closed.empty();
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

    const ExPolygons gap_win = offset_ex(zone, float(scale_(1.5)));
    m.local_gap_mm = probe_zone_gap_mm(
        intersection_ex(local_a, gap_win),
        intersection_ex(local_b, gap_win),
        zone,
        1.0);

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
        const ExPolygons  rem_win    = offset_ex(rem, float(std::max<coord_t>(contact_distance, coord_t(scale_(0.25))) + coord_t(scale_(0.20))));
        const BoundingBox rem_win_bb = get_extents(rem_win);
        auto clip_to_rem = [&](const ExPolygons &src) -> ExPolygons {
            ExPolygons sub;
            for (const ExPolygon &ex : src)
                if (get_extents(ex).overlap(rem_win_bb))
                    sub.push_back(ex);
            return sub.empty() ? ExPolygons{} : intersection_ex(sub, rem_win);
        };
        std::vector<ExPolygons>  local_base(k);
        std::vector<Polygons>    orig_polys(k);
        std::vector<BoundingBox> orig_poly_bbs(k);
        for (size_t i = 0; i < k; ++i) {
            if (! base[i].empty())
                local_base[i] = clip_to_rem(base[i]);
            if (! member_slices[i].empty())
                orig_polys[i] = to_polygons(clip_to_rem(member_slices[i]));
        }
        std::vector<std::vector<BoundingBox>> orig_each_bbs(k);
        for (size_t i = 0; i < k; ++i) {
            orig_each_bbs[i].reserve(orig_polys[i].size());
            for (const Polygon &p : orig_polys[i]) {
                BoundingBox bb = get_extents(p);
                orig_poly_bbs[i].merge(bb);
                orig_each_bbs[i].push_back(bb);
            }
        }
        auto closest_dist2 = [&](size_t i, const Point &c, const BoundingBox &win_bb) -> std::pair<bool, double> {
            if (! orig_polys[i].empty()) {
                double best = std::numeric_limits<double>::max();
                bool   any  = false;
                if (orig_poly_bbs[i].overlap(win_bb)) {
                    Polygons near_p;
                    for (size_t pi = 0; pi < orig_polys[i].size(); ++pi)
                        if (orig_each_bbs[i][pi].overlap(win_bb))
                            near_p.push_back(orig_polys[i][pi]);
                    if (! near_p.empty()) {
                        closest_point_on_polygons(near_p, c, best);
                        any = true;
                    }
                }
                if (! any) {
                    closest_point_on_polygons(orig_polys[i], c, best);
                    any = true;
                }
                return { any, best };
            }
            const Polygons fb = to_polygons(local_base[i]);
            if (fb.empty())
                return { false, std::numeric_limits<double>::max() };
            double best = std::numeric_limits<double>::max();
            closest_point_on_polygons(fb, c, best);
            return { true, best };
        };

        const coord_t step       = std::max<coord_t>(contact_distance / 6, coord_t(scale_(0.05)));
        const int     max_rounds = 4;
        std::vector<ExPolygons> claimed_local(k);
        for (int round = 0; round < max_rounds && ! rem.empty(); ++round) {
            std::vector<ExPolygons> candidates(k);
            ExPolygons              round_union;
            for (size_t i = 0; i < k; ++i) {
                if (! local_base[i].empty()) {
                    candidates[i] = intersection_ex(offset_ex(local_base[i], float(step)), rem);
                    if (! candidates[i].empty() && k > 2)
                        expolygons_append(round_union, candidates[i]);
                }
            }

            std::vector<ExPolygons> exclusive(k);
            ExPolygons              contested;
            if (k == 2) {
                if (candidates[0].empty() && candidates[1].empty())
                    break;
                exclusive[0] = candidates[1].empty() ? candidates[0] : diff_ex(candidates[0], candidates[1]);
                exclusive[1] = candidates[0].empty() ? candidates[1] : diff_ex(candidates[1], candidates[0]);
                if (! candidates[0].empty() && ! candidates[1].empty())
                    contested = intersection_ex(candidates[0], candidates[1]);
                round_union = candidates[0];
                if (! candidates[1].empty()) {
                    expolygons_append(round_union, candidates[1]);
                    round_union = union_ex(round_union);
                }
            } else {
                if (round_union.empty())
                    break;
                round_union = union_ex(round_union);

                ExPolygons all_exclusive;
                for (size_t i = 0; i < k; ++i) {
                    if (candidates[i].empty())
                        continue;
                    ExPolygons others;
                    for (size_t j = 0; j < k; ++j)
                        if (j != i && ! candidates[j].empty())
                            expolygons_append(others, candidates[j]);
                    exclusive[i] = others.empty() ? candidates[i] : diff_ex(candidates[i], union_ex(others));
                    if (! exclusive[i].empty())
                        expolygons_append(all_exclusive, exclusive[i]);
                }
                contested = all_exclusive.empty() ? round_union : diff_ex(round_union, union_ex(all_exclusive));
            }
            for (size_t i = 0; i < k; ++i) {
                if (! exclusive[i].empty()) {
                    expolygons_append(claimed_local[i], exclusive[i]);
                    expolygons_append(local_base[i], std::move(exclusive[i]));
                    local_base[i] = union_ex(local_base[i]);
                }
            }

            if (! contested.empty()) {
                const double min_contested_area = double(scale_(0.005)) * double(scale_(0.005));
                std::vector<ExPolygons> cand_grown(k);
                for (size_t i = 0; i < k; ++i)
                    if (! candidates[i].empty())
                        cand_grown[i] = offset_ex(candidates[i], float(scale_(0.005)));

                std::vector<bool> touched_dirty(k, false);
                for (ExPolygon &piece : contested) {
                    const double p_area = piece.area();
                    if (p_area < min_contested_area) {
                        size_t fast_i = 0;
                        for (size_t i = 0; i < k; ++i) {
                            if (! cand_grown[i].empty() && ! intersection_ex(piece, cand_grown[i]).empty()) {
                                fast_i = i;
                                break;
                            }
                        }
                        claimed_local[fast_i].push_back(piece);
                        local_base[fast_i].emplace_back(std::move(piece));
                        touched_dirty[fast_i] = true;
                        continue;
                    }
                    const Point       c      = piece.contour.centroid();
                    const BoundingBox win_bb = get_extents(piece).inflated(coordf_t(contact_distance + coord_t(scale_(0.5))));
                    size_t best_i = 0;
                    double best_d2 = std::numeric_limits<double>::max();
                    bool   found   = false;
                    for (size_t i = 0; i < k; ++i) {
                        if (cand_grown[i].empty() || intersection_ex(piece, cand_grown[i]).empty())
                            continue;
                        const auto [ok, d2] = closest_dist2(i, c, win_bb);
                        if (ok && d2 < best_d2) {
                            best_d2 = d2;
                            best_i  = i;
                            found   = true;
                        }
                    }
                    if (! found) {
                        for (size_t i = 0; i < k; ++i) {
                            const auto [ok, d2] = closest_dist2(i, c, win_bb);
                            if (ok && d2 < best_d2) {
                                best_d2 = d2;
                                best_i  = i;
                            }
                        }
                    }
                    claimed_local[best_i].push_back(piece);
                    local_base[best_i].emplace_back(std::move(piece));
                    touched_dirty[best_i] = true;
                }
                for (size_t i = 0; i < k; ++i)
                    if (touched_dirty[i] && local_base[i].size() > 1)
                        local_base[i] = union_ex(local_base[i]);
            }

            rem = diff_ex(rem, round_union);
        }

        for (size_t i = 0; i < k; ++i) {
            if (! claimed_local[i].empty()) {
                expolygons_append(base[i], std::move(claimed_local[i]));
                base[i] = union_ex(base[i]);
            }
        }

        if (! rem.empty()) {
            const float touch_pad = float(std::max<coord_t>(contact_distance, coord_t(scale_(0.25))));
            for (ExPolygon &piece : rem) {
                const Point       c      = piece.contour.centroid();
                const BoundingBox win_bb = get_extents(piece).inflated(coordf_t(contact_distance + coord_t(scale_(0.5))));
                size_t owner_idx = 0;
                double best_d2   = std::numeric_limits<double>::max();
                bool   has_dist  = false;
                for (size_t i = 0; i < k; ++i) {
                    const auto [ok, d2] = closest_dist2(i, c, win_bb);
                    if (ok && d2 < best_d2) {
                        best_d2   = d2;
                        owner_idx = i;
                        has_dist  = true;
                    }
                }
                if (! has_dist) {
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
