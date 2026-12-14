#include "Layer.hpp"
#include "BridgeDetector.hpp"
#include "ClipperUtils.hpp"
#include "Exception.hpp"
#include "Geometry.hpp"
#include "PerimeterGenerator.hpp"
#include "Print.hpp"
#include "Surface.hpp"
#include "BoundingBox.hpp"
#include "SVG.hpp"
#include "Algorithm/RegionExpansion.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <map>

#include <boost/log/trivial.hpp>
#include <boost/algorithm/clamp.hpp>

namespace Slic3r {

namespace {

unsigned int effective_layer_filament_id(const Layer &layer, unsigned int filament_id)
{
    if (filament_id == 0)
        return filament_id;

    const PrintObject *object = layer.object();
    const Print       *print  = object ? object->print() : nullptr;
    if (print == nullptr)
        return filament_id;

    const size_t num_physical = print->config().filament_diameter.size();
    if (num_physical == 0)
        return filament_id;

    // Ordinary mixed rows still print with one physical filament per layer even
    // when region collapse is disabled, so geometry / flow decisions must use
    // that effective physical filament to avoid per-layer thin-feature drift.
    return print->mixed_filament_manager().effective_painted_region_filament_id(filament_id,
                                                                                num_physical,
                                                                                int(layer.id()),
                                                                                float(layer.print_z),
                                                                                float(layer.height));
}

unsigned int effective_infill_filament_id(const Layer &layer, const PrintRegionConfig &config, unsigned int filament_id)
{
    const unsigned int effective = effective_layer_filament_id(layer, filament_id);
    if (effective != filament_id || filament_id == 0)
        return effective;

    const PrintObject *object = layer.object();
    const Print       *print  = object ? object->print() : nullptr;
    if (print == nullptr)
        return filament_id;

    const size_t num_physical = print->config().filament_diameter.size();
    if (num_physical == 0)
        return filament_id;

    const MixedFilamentManager &mixed_mgr = print->mixed_filament_manager();
    const MixedFilament *mixed_row = mixed_mgr.mixed_filament_from_id(filament_id, num_physical);
    if (mixed_row == nullptr)
        return filament_id;

    const std::string normalized_pattern = MixedFilamentManager::normalize_manual_pattern(mixed_row->manual_pattern);
    if (normalized_pattern.find(',') == std::string::npos)
        return filament_id;

    const int innermost_perimeter_index = std::max(0, config.wall_loops.value - 1);
    return mixed_mgr.resolve_perimeter(filament_id,
                                       num_physical,
                                       int(layer.id()),
                                       innermost_perimeter_index,
                                       float(layer.print_z),
                                       float(layer.height),
                                       false,
                                       object);
}

bool entity_is_outer_wall(const ExtrusionEntity *entity)
{
    if (entity->inset_idx == 0)
        return true;
    if (entity->inset_idx > 0)
        return false;
    return entity->role() == erExternalPerimeter;
}

bool paths_can_coalesce(const ExtrusionPath &a, const ExtrusionPath &b)
{
    return a.role() == b.role() &&
           a.inset_idx == b.inset_idx &&
           std::abs(a.width - b.width) < 1e-4f &&
           std::abs(a.height - b.height) < 1e-4f &&
           std::abs(a.mm3_per_mm - b.mm3_per_mm) < 1e-5;
}

struct ClusterDomainSeg
{
    Point   a;
    Point   b;
    coord_t minx { 0 };
    coord_t miny { 0 };
    coord_t maxx { 0 };
    coord_t maxy { 0 };
};

struct ClusterDomainEntry
{
    int                      target_slot { -1 }; // >= 0 if member belongs to current sub_group, else -1
    ExPolygons               polys;
    std::vector<BoundingBox> poly_bbs;
    BoundingBox              total_bb;
};

struct ClusterDomainSet
{
    std::vector<ClusterDomainEntry> entries;
    std::vector<ClusterDomainSeg>   boundary_segs;
    BoundingBox                     seam_bb;
};

void build_cluster_domain_set(ClusterDomainSet &ds, const ExPolygons &seam_lines)
{
    ds.boundary_segs.clear();
    ds.seam_bb = BoundingBox();
    for (const ExPolygon &ex : seam_lines)
        ds.seam_bb.merge(get_extents(ex));
    if (ds.seam_bb.defined)
        ds.seam_bb.offset(coordf_t(scale_(0.60)));

    auto add_ring = [&](const Polygon &ring) {
        if (ring.points.size() < 2)
            return;
        for (size_t i = 0; i < ring.points.size(); ++i) {
            const Point &a = ring.points[i];
            const Point &b = ring.points[(i + 1) % ring.points.size()];
            if (a == b)
                continue;
            ClusterDomainSeg seg;
            seg.a    = a;
            seg.b    = b;
            seg.minx = std::min(a.x(), b.x());
            seg.miny = std::min(a.y(), b.y());
            seg.maxx = std::max(a.x(), b.x());
            seg.maxy = std::max(a.y(), b.y());
            ds.boundary_segs.emplace_back(seg);
        }
    };

    for (ClusterDomainEntry &entry : ds.entries) {
        entry.poly_bbs.clear();
        entry.poly_bbs.reserve(entry.polys.size());
        entry.total_bb = BoundingBox();
        for (const ExPolygon &ex : entry.polys) {
            BoundingBox bb = get_extents(ex);
            entry.poly_bbs.push_back(bb);
            entry.total_bb.merge(bb);
            add_ring(ex.contour);
            for (const Polygon &h : ex.holes)
                add_ring(h);
        }
    }
}

double point_to_seg_dist2(const Point &p, const Point &a, const Point &b)
{
    const double vx = double(b.x() - a.x());
    const double vy = double(b.y() - a.y());
    const double wx = double(p.x() - a.x());
    const double wy = double(p.y() - a.y());
    const double vv = vx * vx + vy * vy;
    double t = (vv > 1e-12) ? ((wx * vx + wy * vy) / vv) : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    const double dx = double(a.x()) + t * vx - double(p.x());
    const double dy = double(a.y()) + t * vy - double(p.y());
    return dx * dx + dy * dy;
}

int classify_domain_point(const ClusterDomainSet &ds, const Point &p)
{
    for (size_t idx = 0; idx < ds.entries.size(); ++idx) {
        const ClusterDomainEntry &entry = ds.entries[idx];
        if (! entry.total_bb.defined || ! entry.total_bb.contains(p))
            continue;
        for (size_t k = 0; k < entry.polys.size(); ++k) {
            if (entry.poly_bbs[k].contains(p) && entry.polys[k].contains(p))
                return int(idx);
        }
    }

    int    best_idx   = -1;
    double best_dist2 = std::numeric_limits<double>::max();
    for (size_t idx = 0; idx < ds.entries.size(); ++idx) {
        const ClusterDomainEntry &entry = ds.entries[idx];
        for (const ExPolygon &ex : entry.polys) {
            auto check_ring = [&](const Polygon &ring) {
                if (ring.points.empty())
                    return;
                if (ring.points.size() == 1) {
                    const double d2 = point_to_seg_dist2(p, ring.points[0], ring.points[0]);
                    if (d2 < best_dist2) {
                        best_dist2 = d2;
                        best_idx   = int(idx);
                    }
                    return;
                }
                for (size_t i = 0; i < ring.points.size(); ++i) {
                    const double d2 = point_to_seg_dist2(p, ring.points[i], ring.points[(i + 1) % ring.points.size()]);
                    if (d2 < best_dist2) {
                        best_dist2 = d2;
                        best_idx   = int(idx);
                    }
                }
            };
            check_ring(ex.contour);
            for (const Polygon &h : ex.holes)
                check_ring(h);
        }
    }
    return best_idx;
}

std::vector<double> segment_boundary_params(const ClusterDomainSet &ds, const Point &a, const Point &b)
{
    std::vector<double> ts { 0.0, 1.0 };
    const coord_t sminx = std::min(a.x(), b.x()) - 4;
    const coord_t sminy = std::min(a.y(), b.y()) - 4;
    const coord_t smaxx = std::max(a.x(), b.x()) + 4;
    const coord_t smaxy = std::max(a.y(), b.y()) + 4;

    const double dx = double(b.x() - a.x());
    const double dy = double(b.y() - a.y());
    const double len2 = dx * dx + dy * dy;
    if (len2 < 1.0)
        return ts;

    const double collinear_tol = double(scale_(0.005));
    for (const ClusterDomainSeg &seg : ds.boundary_segs) {
        if (seg.maxx < sminx || seg.minx > smaxx || seg.maxy < sminy || seg.miny > smaxy)
            continue;
        const double ex = double(seg.b.x() - seg.a.x());
        const double ey = double(seg.b.y() - seg.a.y());
        const double denom = dx * ey - dy * ex;
        const double acx = double(seg.a.x() - a.x());
        const double acy = double(seg.a.y() - a.y());
        if (std::abs(denom) > 1e-6) {
            const double t = (acx * ey - acy * ex) / denom;
            const double u = (acx * dy - acy * dx) / denom;
            if (t > 1e-6 && t < 1.0 - 1e-6 && u >= -1e-4 && u <= 1.0 + 1e-4)
                ts.push_back(t);
        } else {
            // Nearly collinear boundary segment: project its endpoints onto AB if within tolerance.
            const double perp = std::abs(acx * dy - acy * dx) / std::sqrt(len2);
            if (perp <= collinear_tol) {
                const double tc = (acx * dx + acy * dy) / len2;
                const double td = (double(seg.b.x() - a.x()) * dx + double(seg.b.y() - a.y()) * dy) / len2;
                if (tc > 1e-6 && tc < 1.0 - 1e-6)
                    ts.push_back(tc);
                if (td > 1e-6 && td < 1.0 - 1e-6)
                    ts.push_back(td);
            }
        }
    }

    std::sort(ts.begin(), ts.end());
    std::vector<double> uniq;
    uniq.reserve(ts.size());
    for (double t : ts) {
        if (uniq.empty() || t - uniq.back() > 1e-6)
            uniq.push_back(t);
    }
    if (! uniq.empty())
        uniq.back() = 1.0;
    return uniq;
}

void trim_paths_front(ExtrusionPaths &paths, double trim_len)
{
    if (trim_len <= 0. || paths.empty())
        return;
    double rem = trim_len;
    while (! paths.empty() && rem > 1e-6) {
        Points &pts = paths.front().polyline.points;
        while (pts.size() >= 2 && rem > 1e-6) {
            const double seg_len = std::hypot(double(pts[1].x() - pts[0].x()), double(pts[1].y() - pts[0].y()));
            if (seg_len <= rem + 1e-6) {
                rem -= seg_len;
                pts.erase(pts.begin());
            } else {
                const double f = rem / seg_len;
                pts[0] = Point(
                    coord_t(std::llround(double(pts[0].x()) + f * double(pts[1].x() - pts[0].x()))),
                    coord_t(std::llround(double(pts[0].y()) + f * double(pts[1].y() - pts[0].y()))));
                rem = 0.;
            }
        }
        if (pts.size() < 2)
            paths.erase(paths.begin());
    }
}

void trim_paths_back(ExtrusionPaths &paths, double trim_len)
{
    if (trim_len <= 0. || paths.empty())
        return;
    double rem = trim_len;
    while (! paths.empty() && rem > 1e-6) {
        Points &pts = paths.back().polyline.points;
        while (pts.size() >= 2 && rem > 1e-6) {
            const size_t n = pts.size();
            const double seg_len = std::hypot(double(pts[n - 1].x() - pts[n - 2].x()), double(pts[n - 1].y() - pts[n - 2].y()));
            if (seg_len <= rem + 1e-6) {
                rem -= seg_len;
                pts.pop_back();
            } else {
                const double f = rem / seg_len;
                pts[n - 1] = Point(
                    coord_t(std::llround(double(pts[n - 1].x()) + f * double(pts[n - 2].x() - pts[n - 1].x()))),
                    coord_t(std::llround(double(pts[n - 1].y()) + f * double(pts[n - 2].y() - pts[n - 1].y()))));
                rem = 0.;
            }
        }
        if (pts.size() < 2)
            paths.pop_back();
    }
}

struct SubSeg1D
{
    size_t subpath_idx { 0 };
    Point  a;
    Point  b;
    double len { 0.0 };
    int    owner { -1 };
};

struct OwnerRun1D
{
    int                   owner { -1 };
    std::vector<SubSeg1D> segs;
    double                total_len { 0.0 };
};

void merge_adjacent_runs_1d(std::vector<OwnerRun1D> &runs, bool is_loop)
{
    if (runs.empty())
        return;
    std::vector<OwnerRun1D> merged;
    merged.reserve(runs.size());
    for (OwnerRun1D &r : runs) {
        if (! merged.empty() && merged.back().owner == r.owner) {
            merged.back().total_len += r.total_len;
            merged.back().segs.insert(merged.back().segs.end(),
                                      std::make_move_iterator(r.segs.begin()),
                                      std::make_move_iterator(r.segs.end()));
        } else {
            merged.emplace_back(std::move(r));
        }
    }
    if (is_loop && merged.size() >= 2 && merged.back().owner == merged.front().owner) {
        OwnerRun1D &front = merged.front();
        OwnerRun1D &back  = merged.back();
        back.segs.insert(back.segs.end(),
                         std::make_move_iterator(front.segs.begin()),
                         std::make_move_iterator(front.segs.end()));
        back.total_len += front.total_len;
        front = std::move(back);
        merged.pop_back();
    }
    runs = std::move(merged);
}

void snap_outer_transitions_to_concave_corners(std::vector<OwnerRun1D> &runs,
                                             const ExtrusionPaths    &subpaths,
                                             bool                     is_loop,
                                             const ExPolygons        &silhouette)
{
    if (runs.size() < 2 || silhouette.empty())
        return;

    std::vector<SubSeg1D> segs;
    size_t                total_segs = 0;
    for (const OwnerRun1D &r : runs)
        total_segs += r.segs.size();
    segs.reserve(total_segs);
    for (const OwnerRun1D &r : runs) {
        for (SubSeg1D s : r.segs) {
            s.owner = r.owner;
            segs.emplace_back(std::move(s));
        }
    }

    const size_t N = segs.size();
    if (N < 3)
        return;

    const double max_conn_gap = double(scale_(0.05));
    for (size_t i = 0; i + 1 < N; ++i) {
        if (std::hypot(double(segs[i + 1].a.x() - segs[i].b.x()), double(segs[i + 1].a.y() - segs[i].b.y())) > max_conn_gap)
            return;
    }
    if (is_loop && std::hypot(double(segs[0].a.x() - segs[N - 1].b.x()), double(segs[0].a.y() - segs[N - 1].b.y())) > max_conn_gap)
        return;

    std::vector<double> cum_s(N + 1, 0.0);
    for (size_t i = 0; i < N; ++i)
        cum_s[i + 1] = cum_s[i] + segs[i].len;
    const double total_L = cum_s[N];
    if (total_L < double(scale_(2.0)))
        return;

    std::vector<BoundingBox> sil_bbs;
    sil_bbs.reserve(silhouette.size());
    for (const ExPolygon &ex : silhouette)
        sil_bbs.push_back(get_extents(ex));
    auto sil_contains = [&](const Point &p) -> bool {
        for (size_t i = 0; i < silhouette.size(); ++i)
            if (sil_bbs[i].contains(p) && silhouette[i].contains(p))
                return true;
        return false;
    };

    auto sample_arc = [&](double s, Point &out) -> bool {
        if (is_loop) {
            s = std::fmod(s, total_L);
            if (s < 0.0)
                s += total_L;
        } else if (s < 0.0 || s > total_L) {
            return false;
        }
        auto   it  = std::upper_bound(cum_s.begin(), cum_s.end(), s);
        size_t idx = (it == cum_s.begin()) ? 0 : size_t((it - cum_s.begin()) - 1);
        if (idx >= N)
            idx = N - 1;
        const double seg_l = segs[idx].len;
        const double f     = (seg_l > 1e-9) ? std::clamp((s - cum_s[idx]) / seg_l, 0.0, 1.0) : 0.0;
        out = Point(coord_t(std::llround(double(segs[idx].a.x()) + f * double(segs[idx].b.x() - segs[idx].a.x()))),
                    coord_t(std::llround(double(segs[idx].a.y()) + f * double(segs[idx].b.y() - segs[idx].a.y()))));
        return true;
    };

    struct TransitionInfo
    {
        size_t t_idx { 0 };
        int    owner_prev { -1 };
        int    owner_next { -1 };
        double prev_len { 0.0 };
        double next_len { 0.0 };
    };
    std::vector<TransitionInfo> transitions;
    const size_t                start_i = is_loop ? 0 : 1;
    for (size_t i = start_i; i < N; ++i) {
        const size_t prev_i = (i + N - 1) % N;
        if (segs[prev_i].owner == segs[i].owner)
            continue;
        const int ow_prev = segs[prev_i].owner;
        const int ow_next = segs[i].owner;
        double    p_len   = 0.0;
        for (size_t step = 0, k = prev_i; step < N && segs[k].owner == ow_prev; ++step, k = (k + N - 1) % N)
            p_len += segs[k].len;
        double n_len = 0.0;
        for (size_t step = 0, k = i; step < N && segs[k].owner == ow_next; ++step, k = (k + 1) % N)
            n_len += segs[k].len;
        transitions.push_back(TransitionInfo { i, ow_prev, ow_next, p_len, n_len });
    }
    if (transitions.empty())
        return;

    const double chord     = double(scale_(0.35));
    const double min_seg_d = double(scale_(0.08));
    const double min_ang   = 0.488692; // 28 deg

    struct SnapEdit
    {
        size_t t_idx { 0 };
        size_t best_v { 0 };
        double delta_s { 0.0 };
        int    owner_prev { -1 };
        int    owner_next { -1 };
    };
    std::vector<SnapEdit> edits;
    for (const TransitionInfo &tr : transitions) {
        const double max_snap = std::min(double(scale_(0.60)), 0.40 * std::min(tr.prev_len, tr.next_len));
        if (max_snap < double(scale_(0.05)))
            continue;

        const double s_t          = cum_s[tr.t_idx];
        size_t       best_v       = tr.t_idx;
        double       best_ang     = min_ang;
        double       best_delta_s = 0.0;
        bool         found        = false;

        for (size_t v_idx = start_i; v_idx < N; ++v_idx) {
            double delta_s = cum_s[v_idx] - s_t;
            if (is_loop) {
                if (delta_s > 0.5 * total_L)
                    delta_s -= total_L;
                else if (delta_s < -0.5 * total_L)
                    delta_s += total_L;
            }
            if (std::abs(delta_s) > max_snap)
                continue;

            const double s_v = cum_s[v_idx];
            Point        p_before, p_after;
            if (! sample_arc(s_v - chord, p_before) || ! sample_arc(s_v + chord, p_after))
                continue;

            const Point  &P   = segs[v_idx].a;
            const double  v1x = double(P.x() - p_before.x());
            const double  v1y = double(P.y() - p_before.y());
            const double  v2x = double(p_after.x() - P.x());
            const double  v2y = double(p_after.y() - P.y());
            const double  n1  = std::hypot(v1x, v1y);
            const double  n2  = std::hypot(v2x, v2y);
            if (n1 < min_seg_d || n2 < min_seg_d)
                continue;

            const double u1x = v1x / n1;
            const double u1y = v1y / n1;
            const double u2x = v2x / n2;
            const double u2y = v2y / n2;
            const double ang = std::acos(std::clamp(u1x * u2x + u1y * u2y, -1.0, 1.0));
            if (ang < min_ang)
                continue;

            const double bx    = -u1x + u2x;
            const double by    = -u1y + u2y;
            const double bnorm = std::hypot(bx, by);
            if (bnorm < 1e-6)
                continue;
            const double ux = bx / bnorm;
            const double uy = by / bnorm;

            const double half_w  = std::max(double(scale_(0.15)), 0.5 * double(scale_(subpaths[segs[v_idx].subpath_idx].width)));
            const double probe_d = half_w / std::max(0.35, std::cos(0.5 * ang)) + double(scale_(0.12));
            const double in_d    = double(scale_(0.12));
            const Point  q_out(coord_t(std::llround(double(P.x()) + ux * probe_d)), coord_t(std::llround(double(P.y()) + uy * probe_d)));
            const Point  q_in(coord_t(std::llround(double(P.x()) - ux * in_d)), coord_t(std::llround(double(P.y()) - uy * in_d)));
            if (sil_contains(q_out) || ! sil_contains(q_in))
                continue;

            const bool better = ! found || (ang > best_ang + 0.03) ||
                (std::abs(ang - best_ang) <= 0.03 && std::abs(delta_s) < std::abs(best_delta_s));
            if (better) {
                found        = true;
                best_ang     = ang;
                best_v       = v_idx;
                best_delta_s = delta_s;
            }
        }

        if (found && best_v != tr.t_idx)
            edits.push_back(SnapEdit { tr.t_idx, best_v, best_delta_s, tr.owner_prev, tr.owner_next });
    }

    if (edits.empty())
        return;

    for (const SnapEdit &ed : edits) {
        if (ed.delta_s < 0.0) {
            size_t k = ed.best_v;
            for (size_t step = 0; step < N && k != ed.t_idx; ++step, k = (k + 1) % N)
                segs[k].owner = ed.owner_next;
        } else if (ed.delta_s > 0.0) {
            size_t k = ed.t_idx;
            for (size_t step = 0; step < N && k != ed.best_v; ++step, k = (k + 1) % N)
                segs[k].owner = ed.owner_prev;
        }
    }

    std::vector<OwnerRun1D> snapped;
    snapped.reserve(runs.size());
    for (SubSeg1D &seg : segs) {
        if (! snapped.empty() && snapped.back().owner == seg.owner) {
            snapped.back().total_len += seg.len;
            snapped.back().segs.emplace_back(std::move(seg));
        } else {
            OwnerRun1D run;
            run.owner     = seg.owner;
            run.total_len = seg.len;
            run.segs.emplace_back(std::move(seg));
            snapped.emplace_back(std::move(run));
        }
    }
    merge_adjacent_runs_1d(snapped, is_loop);
    runs = std::move(snapped);
}

// Partition every extrusion entity in `src` exactly ONCE across all cluster regions using
// 1D boundary intersection, A-B-A short-fragment absorption, and angle-independent 1D trim.
void partition_cluster_extrusions_1d(const ExtrusionEntityCollection        &src,
                                      const ClusterDomainSet                 &outer_ds,
                                      const ClusterDomainSet                 &inner_ds,
                                      bool                                    use_inner_for_all,
                                      std::vector<ExtrusionEntityCollection*> &out_by_slot,
                                      const ExPolygons                       *silhouette = nullptr)
{
    auto same_point_approx = [](const Point &a, const Point &b) -> bool {
        return std::abs(a.x() - b.x()) <= 4 && std::abs(a.y() - b.y()) <= 4;
    };

    auto split_entity_1d = [&](const ExtrusionEntity   *orig_entity,
                               const ExtrusionPaths    &subpaths,
                               int                      fallback_inset,
                               bool                     is_loop,
                               bool                     is_outer,
                               const ClusterDomainSet  &ds) {
        if (subpaths.empty() || ds.entries.empty())
            return;

        BoundingBox entity_bb;
        Point sample_pt;
        bool has_sample = false;
        for (const ExtrusionPath &sub : subpaths) {
            if (! sub.polyline.points.empty()) {
                entity_bb.merge(get_extents(sub.polyline));
                if (! has_sample) {
                    const Points &pts = sub.polyline.points;
                    sample_pt  = (pts.size() >= 2) ?
                        Point((pts[0].x() + pts[1].x()) / 2, (pts[0].y() + pts[1].y()) / 2) :
                        pts[0];
                    has_sample = true;
                }
            }
        }
        if (! has_sample)
            return;

        // Fast path: entity is far away from any seam transition -> classify once and keep intact.
        if (ds.entries.size() == 1 || ! ds.seam_bb.defined || ! entity_bb.overlap(ds.seam_bb)) {
            const int dom_idx = (ds.entries.size() == 1) ? 0 : classify_domain_point(ds, sample_pt);
            if (dom_idx >= 0) {
                const int slot = ds.entries[size_t(dom_idx)].target_slot;
                if (slot >= 0 && slot < int(out_by_slot.size()))
                    out_by_slot[size_t(slot)]->entities.push_back(orig_entity->clone());
            }
            return;
        }

        // Exact 1D interval ownership along all segments of the entity.
        std::vector<OwnerRun1D> runs;
        for (size_t sp_idx = 0; sp_idx < subpaths.size(); ++sp_idx) {
            const Points &pts = subpaths[sp_idx].polyline.points;
            if (pts.size() < 2)
                continue;
            for (size_t k = 0; k + 1 < pts.size(); ++k) {
                const Point &a = pts[k];
                const Point &b = pts[k + 1];
                if (a == b)
                    continue;
                const std::vector<double> ts = segment_boundary_params(ds, a, b);
                Point prev_pt = a;
                for (size_t ti = 0; ti + 1 < ts.size(); ++ti) {
                    const double t1 = ts[ti + 1];
                    const Point  next_pt = (ti + 2 == ts.size()) ? b : Point(
                        coord_t(std::llround(double(a.x()) + t1 * double(b.x() - a.x()))),
                        coord_t(std::llround(double(a.y()) + t1 * double(b.y() - a.y()))));
                    if (prev_pt == next_pt)
                        continue;
                    const Point mid((prev_pt.x() + next_pt.x()) / 2, (prev_pt.y() + next_pt.y()) / 2);
                    const double seg_len = std::hypot(double(next_pt.x() - prev_pt.x()), double(next_pt.y() - prev_pt.y()));
                    const int owner = classify_domain_point(ds, mid);

                    SubSeg1D seg;
                    seg.subpath_idx = sp_idx;
                    seg.a           = prev_pt;
                    seg.b           = next_pt;
                    seg.len         = seg_len;
                    seg.owner       = owner;
                    if (! runs.empty() && runs.back().owner == owner) {
                        runs.back().total_len += seg_len;
                        runs.back().segs.emplace_back(seg);
                    } else {
                        OwnerRun1D run;
                        run.owner     = owner;
                        run.total_len = seg_len;
                        run.segs.emplace_back(seg);
                        runs.emplace_back(std::move(run));
                    }
                    prev_pt = next_pt;
                }
            }
        }
        if (runs.empty())
            return;

        merge_adjacent_runs_1d(runs, is_loop);
        if (runs.size() == 1) {
            const int dom_idx = runs[0].owner;
            if (dom_idx >= 0) {
                const int slot = ds.entries[size_t(dom_idx)].target_slot;
                if (slot >= 0 && slot < int(out_by_slot.size()))
                    out_by_slot[size_t(slot)]->entities.push_back(orig_entity->clone());
            }
            return;
        }

        // 1D short-fragment & A-B-A dash absorption so thin B slivers inside A never survive.
        const double aba_max_len  = double(scale_(is_outer ? 0.18 : 3.00));
        const double stub_max_len = double(scale_(is_outer ? 0.18 : 0.80));
        while (runs.size() >= 2) {
            bool changed = false;
            const size_t n = runs.size();

            // Priority 1: absorb any A - B(short) - A sandwich back into A.
            for (size_t i = 0; i < n; ++i) {
                if (! is_loop && (i == 0 || i + 1 == n))
                    continue;
                const size_t prev_i = (i + n - 1) % n;
                const size_t next_i = (i + 1) % n;
                if (runs[prev_i].owner == runs[next_i].owner && runs[i].total_len < aba_max_len) {
                    runs[i].owner = runs[prev_i].owner;
                    merge_adjacent_runs_1d(runs, is_loop);
                    changed = true;
                    break;
                }
            }
            if (changed)
                continue;

            // Priority 2: absorb ultra-short dangling stubs into the longer adjacent run.
            for (size_t i = 0; i < n; ++i) {
                if (runs[i].total_len >= stub_max_len)
                    continue;
                int new_owner = runs[i].owner;
                if (is_loop) {
                    const size_t prev_i = (i + n - 1) % n;
                    const size_t next_i = (i + 1) % n;
                    new_owner = (runs[prev_i].total_len >= runs[next_i].total_len) ? runs[prev_i].owner : runs[next_i].owner;
                } else if (i == 0) {
                    new_owner = runs[1].owner;
                } else if (i + 1 == n) {
                    new_owner = runs[n - 2].owner;
                } else {
                    new_owner = (runs[i - 1].total_len >= runs[i + 1].total_len) ? runs[i - 1].owner : runs[i + 1].owner;
                }
                if (new_owner != runs[i].owner) {
                    runs[i].owner = new_owner;
                    merge_adjacent_runs_1d(runs, is_loop);
                    changed = true;
                    break;
                }
            }
            if (! changed)
                break;
        }

        if (is_outer && runs.size() >= 2 && silhouette != nullptr && ! silhouette->empty())
            snap_outer_transitions_to_concave_corners(runs, subpaths, is_loop, *silhouette);

        if (runs.size() == 1) {
            const int dom_idx = runs[0].owner;
            if (dom_idx >= 0) {
                const int slot = ds.entries[size_t(dom_idx)].target_slot;
                if (slot >= 0 && slot < int(out_by_slot.size()))
                    out_by_slot[size_t(slot)]->entities.push_back(orig_entity->clone());
            }
            return;
        }

        // Angle-independent 1D arc-length trim ONLY at cross-owner transitions:
        //   0.02 mm per side -> 0.040 mm exact total centerline flush kiss at ALL angles
        //   (matches standard 10% seam_gap: endpoints touch cleanly with zero gap & zero overlap).
        const double trim_dist = double(scale_(0.02));
        const double min_emit  = double(scale_(0.05));

        for (size_t ri = 0; ri < runs.size(); ++ri) {
            const OwnerRun1D &run = runs[ri];
            if (run.owner < 0 || run.segs.empty())
                continue;
            const int slot = ds.entries[size_t(run.owner)].target_slot;
            if (slot < 0 || slot >= int(out_by_slot.size()))
                continue;

            ExtrusionPaths raw_paths;
            for (const SubSeg1D &seg : run.segs) {
                if (! raw_paths.empty() &&
                    paths_can_coalesce(raw_paths.back(), subpaths[seg.subpath_idx]) &&
                    same_point_approx(raw_paths.back().last_point(), seg.a)) {
                    raw_paths.back().polyline.points.push_back(seg.b);
                } else {
                    Polyline pl;
                    pl.points.push_back(seg.a);
                    pl.points.push_back(seg.b);
                    ExtrusionPath ep(std::move(pl), subpaths[seg.subpath_idx]);
                    if (ep.inset_idx < 0 && fallback_inset >= 0)
                        ep.inset_idx = fallback_inset;
                    raw_paths.emplace_back(std::move(ep));
                }
            }

            const bool trim_s = is_loop || (ri > 0);
            const bool trim_e = is_loop || (ri + 1 < runs.size());
            if (trim_s)
                trim_paths_front(raw_paths, trim_dist);
            if (trim_e)
                trim_paths_back(raw_paths, trim_dist);

            double final_len = 0.0;
            for (const ExtrusionPath &ep : raw_paths)
                final_len += ep.polyline.length();
            if (raw_paths.empty() || final_len <= min_emit)
                continue;

            if (raw_paths.size() == 1) {
                out_by_slot[size_t(slot)]->entities.push_back(new ExtrusionPath(std::move(raw_paths.front())));
            } else {
                ExtrusionMultiPath *mp = new ExtrusionMultiPath(std::move(raw_paths));
                if (mp->inset_idx < 0 && fallback_inset >= 0)
                    mp->inset_idx = fallback_inset;
                out_by_slot[size_t(slot)]->entities.push_back(mp);
            }
        }
    };

    for (const ExtrusionEntity *entity : src.entities) {
        if (const ExtrusionEntityCollection *sub_coll = dynamic_cast<const ExtrusionEntityCollection *>(entity)) {
            std::vector<ExtrusionEntityCollection *> child_cols(out_by_slot.size(), nullptr);
            for (size_t s = 0; s < out_by_slot.size(); ++s) {
                child_cols[s]          = new ExtrusionEntityCollection();
                child_cols[s]->no_sort = sub_coll->no_sort;
            }
            partition_cluster_extrusions_1d(*sub_coll, outer_ds, inner_ds, use_inner_for_all, child_cols, silhouette);
            for (size_t s = 0; s < out_by_slot.size(); ++s) {
                if (child_cols[s]->empty())
                    delete child_cols[s];
                else
                    out_by_slot[s]->entities.push_back(child_cols[s]);
            }
            continue;
        }

        const bool               is_outer = ! use_inner_for_all && entity_is_outer_wall(entity);
        const ClusterDomainSet  &ds       = is_outer ? outer_ds : inner_ds;

        if (const ExtrusionLoop *loop = dynamic_cast<const ExtrusionLoop *>(entity)) {
            if (! loop->paths.empty())
                split_entity_1d(entity, loop->paths, loop->inset_idx, true, is_outer, ds);
        } else if (const ExtrusionMultiPath *mp = dynamic_cast<const ExtrusionMultiPath *>(entity)) {
            if (! mp->paths.empty())
                split_entity_1d(entity, mp->paths, mp->inset_idx, false, is_outer, ds);
        } else if (const ExtrusionPath *path = dynamic_cast<const ExtrusionPath *>(entity)) {
            if (path->polyline.points.size() >= 2) {
                ExtrusionPaths single { *path };
                split_entity_1d(entity, single, path->inset_idx, path->is_closed(), is_outer, ds);
            }
        }
    }
}

bool cluster_perimeter_config_compatible(const PrintRegionConfig &a, const PrintRegionConfig &b)
{
    return a.wall_loops                      == b.wall_loops &&
           a.wall_sequence                   == b.wall_sequence &&
           a.alternate_extra_wall            == b.alternate_extra_wall &&
           a.only_one_wall_top               == b.only_one_wall_top &&
           a.only_one_wall_first_layer       == b.only_one_wall_first_layer &&
           a.is_infill_first                 == b.is_infill_first &&
           a.detect_thin_wall                == b.detect_thin_wall &&
           a.detect_overhang_wall            == b.detect_overhang_wall &&
           a.precise_outer_wall              == b.precise_outer_wall &&
           a.fuzzy_skin                      == b.fuzzy_skin &&
           a.filter_out_gap_fill.value       == b.filter_out_gap_fill.value &&
           a.opt_serialize("inner_wall_line_width") == b.opt_serialize("inner_wall_line_width") &&
           a.opt_serialize("outer_wall_line_width") == b.opt_serialize("outer_wall_line_width") &&
           a.infill_wall_overlap             == b.infill_wall_overlap &&
           a.top_bottom_infill_wall_overlap  == b.top_bottom_infill_wall_overlap;
}

} // namespace

unsigned int LayerRegion::extruder(FlowRole role) const
{
    const PrintRegionConfig &config = this->region().config();
    unsigned int             filament_id = 0;
    if (role == frInfill)
        filament_id = config.sparse_infill_filament.value;
    else if (role == frSolidInfill && std::abs(config.sparse_infill_density.value - 100.) < EPSILON)
        filament_id = config.sparse_infill_filament.value;
    else
        filament_id = this->region().extruder(role);

    return (role == frInfill || role == frSolidInfill) ?
        effective_infill_filament_id(*m_layer, config, filament_id) :
        effective_layer_filament_id(*m_layer, filament_id);
}

Flow LayerRegion::flow(FlowRole role) const
{
    return this->flow(role, m_layer->height);
}

Flow LayerRegion::flow(FlowRole role, double layer_height) const
{
    return this->flow(role, layer_height, m_layer->id() == 0);
}

Flow LayerRegion::flow(FlowRole role, double layer_height, bool use_initial_layer_width) const
{
    const PrintConfig          &print_config = m_layer->object()->print()->config();
    ConfigOptionFloatOrPercent config_width;
    if (use_initial_layer_width && print_config.initial_layer_line_width.value > 0) {
        config_width = print_config.initial_layer_line_width;
    } else if (role == frExternalPerimeter) {
        config_width = m_region->config().outer_wall_line_width;
    } else if (role == frPerimeter) {
        config_width = m_region->config().inner_wall_line_width;
    } else if (role == frInfill) {
        config_width = m_region->config().sparse_infill_line_width;
    } else if (role == frSolidInfill) {
        config_width = m_region->config().internal_solid_infill_line_width;
    } else if (role == frTopSolidInfill) {
        config_width = m_region->config().top_surface_line_width;
    } else {
        BOOST_LOG_TRIVIAL(error) << "Unknown role in LayerRegion::flow: " << int(role);
        assert(false);
        return Flow();
    }

    if (config_width.value == 0)
        config_width = m_layer->object()->config().line_width;

    const auto nozzle_diameter = float(print_config.nozzle_diameter.get_at(this->extruder(role) - 1));
    return Flow::new_from_config_width(role, config_width, nozzle_diameter, float(layer_height));
}

Flow LayerRegion::bridging_flow(FlowRole role, bool thick_bridge) const
{
    const PrintRegion       &region         = this->region();
    const PrintRegionConfig &region_config  = region.config();
    const PrintObject       &print_object   = *this->layer()->object();
    Flow bridge_flow;
    auto nozzle_diameter = float(print_object.print()->config().nozzle_diameter.get_at(this->extruder(role) - 1));
    if (thick_bridge) {
        // The old Slic3r way (different from all other slicers): Use rounded extrusions.
        // Get the configured nozzle_diameter for the extruder associated to the flow role requested.
        // Here this->extruder(role) - 1 may underflow to MAX_INT, but then the get_at() will follback to zero'th element, so everything is all right.
        // Applies default bridge spacing.
        bridge_flow = Flow::bridging_flow(float(sqrt(region_config.bridge_flow)) * nozzle_diameter, nozzle_diameter);
    } else {
        // The same way as other slicers: Use normal extrusions. Apply bridge_flow while maintaining the original spacing.
        bridge_flow = this->flow(role).with_flow_ratio(region_config.bridge_flow);
    }
    return bridge_flow;

}

// Fill in layerm->fill_surfaces by trimming the layerm->slices by the cummulative layerm->fill_surfaces.
void LayerRegion::slices_to_fill_surfaces_clipped()
{
    // Note: this method should be idempotent, but fill_surfaces gets modified 
    // in place. However we're now only using its boundaries (which are invariant)
    // so we're safe. This guarantees idempotence of prepare_infill() also in case
    // that combine_infill() turns some fill_surface into VOID surfaces.
    // Collect polygons per surface type.
    std::array<SurfacesPtr, size_t(stCount)> by_surface;
    for (Surface &surface : this->slices.surfaces)
        by_surface[size_t(surface.surface_type)].emplace_back(&surface);
    // Trim surfaces by the fill_boundaries.
    this->fill_surfaces.surfaces.clear();
    for (size_t surface_type = 0; surface_type < size_t(stCount); ++ surface_type) {
        const SurfacesPtr &this_surfaces = by_surface[surface_type];
        if (! this_surfaces.empty())
            this->fill_surfaces.append(intersection_ex(this_surfaces, this->fill_expolygons), SurfaceType(surface_type));
    }
}

void LayerRegion::make_perimeters(const SurfaceCollection &slices, const LayerRegionPtrs &compatible_regions, SurfaceCollection* fill_surfaces, ExPolygons* fill_no_overlap)
{
    this->perimeters.clear();
    this->thin_fills.clear();

    const PrintConfig       &print_config  = this->layer()->object()->print()->config();
    const PrintRegionConfig &region_config = this->region().config();
    const PrintObjectConfig& object_config = this->layer()->object()->config();
    PrintRegionConfig        perimeter_config = region_config;
    perimeter_config.wall_filament.value = int(effective_layer_filament_id(*this->layer(), unsigned(std::max(0, region_config.wall_filament.value))));
    perimeter_config.sparse_infill_filament.value = int(effective_layer_filament_id(*this->layer(), unsigned(std::max(0, region_config.sparse_infill_filament.value))));
    perimeter_config.solid_infill_filament.value = int(effective_layer_filament_id(*this->layer(), unsigned(std::max(0, region_config.solid_infill_filament.value))));
    // This needs to be in sync with PrintObject::_slice() slicing_mode_normal_below_layer!
    bool spiral_mode = print_config.spiral_mode &&
        //FIXME account for raft layers.
        (this->layer()->id() >= size_t(region_config.bottom_shell_layers.value) &&
         this->layer()->print_z >= region_config.bottom_shell_thickness - EPSILON);

    const int region_id = this->region().print_object_region_id();
    const LayerInterlockingDelta &delta = this->layer()->layer_interlocking;

    PerimeterGenerator g(
        // input:
        &slices,
        &compatible_regions,
        this->layer()->height,
        this->layer()->slice_z,
        this->flow(frPerimeter),
        &perimeter_config,
        &this->layer()->object()->config(),
        &print_config,
        spiral_mode,
        // output:
        &this->perimeters,
        &this->thin_fills,
        fill_surfaces,
        //BBS
        fill_no_overlap
    );

    const bool        interlocked_layer = delta.has_geometry();
    ExPolygons        lower_slices_pristine;
    ExPolygons        upper_slices_pristine;
    SurfaceCollection upper_slices_same_region_aug;

    if (const Layer *lower_layer = this->layer()->lower_layer; lower_layer != nullptr) {
        if (interlocked_layer && lower_layer->layer_interlocking.has_coverage())
            g.lower_slices = &lower_layer->lslices_with_corridor();
        else if (! interlocked_layer && lower_layer->layer_interlocking.has_geometry()) {
            lower_slices_pristine = lower_layer->pristine_lslices();
            g.lower_slices        = &lower_slices_pristine;
        } else
            g.lower_slices = &lower_layer->lslices;
    }
    if (const Layer *upper_layer = this->layer()->upper_layer; upper_layer != nullptr) {
        if (interlocked_layer && upper_layer->layer_interlocking.has_coverage())
            g.upper_slices = &upper_layer->lslices_with_corridor();
        else if (! interlocked_layer && upper_layer->layer_interlocking.has_geometry()) {
            upper_slices_pristine = upper_layer->pristine_lslices();
            g.upper_slices        = &upper_slices_pristine;
        } else
            g.upper_slices = &upper_layer->lslices;
    }

    if (const Layer *upper_layer = this->layer()->upper_layer; upper_layer != nullptr) {
        const SurfaceCollection &upper_same_region = upper_layer->get_region(region_id)->slices;
        if (! object_config.interface_shells) {
            g.upper_slices_same_region = &upper_same_region;
        } else if (! interlocked_layer && upper_layer->layer_interlocking.has_geometry()) {
            upper_slices_same_region_aug.set(upper_layer->get_region(region_id)->raw_slices, stInternal);
            g.upper_slices_same_region = &upper_slices_same_region_aug;
        } else if (interlocked_layer && upper_layer->layer_interlocking.has_coverage()) {
            upper_slices_same_region_aug.set(upper_layer->get_region(region_id)->slices_with_corridor(), stInternal);
            g.upper_slices_same_region = &upper_slices_same_region_aug;
        } else
            g.upper_slices_same_region = &upper_same_region;
    }

    g.layer_id              = (int)this->layer()->id();
    g.ext_perimeter_flow    = this->flow(frExternalPerimeter);
    g.overhang_flow         = this->bridging_flow(frPerimeter, object_config.thick_bridges);
    g.solid_infill_flow     = this->flow(frSolidInfill);

    if (this->layer()->object()->config().wall_generator.value == PerimeterGeneratorType::Arachne && !spiral_mode)
        g.process_arachne();
    else
        g.process_classic();
}

void LayerRegion::make_perimeters_for_silhouette_cluster(Layer &layer, const std::vector<int> &region_indices)
{
    if (region_indices.empty())
        return;

    LayerInterlockingDelta &delta         = layer.layer_interlocking;
    const PrintObject      &object        = *layer.object();
    const PrintConfig      &print_config  = object.print()->config();
    const PrintObjectConfig &object_config = object.config();

    std::vector<int> valid_regions;
    valid_regions.reserve(region_indices.size());
    for (int r_idx : region_indices) {
        if (r_idx < 0 || size_t(r_idx) >= layer.regions().size())
            continue;
        LayerInterlockingDelta::SilhouettePartition *part = delta.find_partition_mut(r_idx);
        if (part == nullptr)
            continue;
        LayerRegion *layerm = layer.regions()[size_t(r_idx)];
        layerm->perimeters.clear();
        layerm->fills.clear();
        layerm->thin_fills.clear();
        layerm->fill_surfaces.surfaces.clear();
        layerm->fill_expolygons.clear();
        layerm->fill_no_overlap_expolygons.clear();

        if (! part->non_contact_slices.empty()) {
            SurfaceCollection nc_col;
            nc_col.set(part->non_contact_slices, stInternal);
            layerm->make_perimeters(nc_col, { layerm }, &layerm->fill_surfaces, &layerm->fill_no_overlap_expolygons);
        }
        if (! part->combined_silhouette.empty())
            valid_regions.push_back(r_idx);
        else
            layerm->fill_expolygons = to_expolygons(layerm->fill_surfaces.surfaces);
    }
    if (valid_regions.empty())
        return;

    // Partition valid_regions by compatible perimeter generation config so homogeneous
    // multi-color parts run PerimeterGenerator strictly ONCE on combined_silhouette.
    std::vector<std::vector<int>> sub_groups;
    for (int r_idx : valid_regions) {
        const PrintRegionConfig &rc = layer.regions()[size_t(r_idx)]->region().config();
        bool placed = false;
        for (std::vector<int> &grp : sub_groups) {
            if (cluster_perimeter_config_compatible(rc, layer.regions()[size_t(grp.front())]->region().config())) {
                grp.push_back(r_idx);
                placed = true;
                break;
            }
        }
        if (! placed)
            sub_groups.push_back({ r_idx });
    }

    const ExPolygons *cluster_lower = nullptr;
    if (const Layer *lower_layer = layer.lower_layer; lower_layer != nullptr)
        cluster_lower = lower_layer->layer_interlocking.has_coverage() ?
            &lower_layer->lslices_with_corridor() : &lower_layer->lslices;
    const ExPolygons *cluster_upper = nullptr;
    if (const Layer *upper_layer = layer.upper_layer; upper_layer != nullptr)
        cluster_upper = upper_layer->layer_interlocking.has_coverage() ?
            &upper_layer->lslices_with_corridor() : &upper_layer->lslices;

    for (const std::vector<int> &grp : sub_groups) {
        LayerRegion *rep = layer.regions()[size_t(grp.front())];
        const LayerInterlockingDelta::SilhouettePartition *rep_part = delta.find_partition(grp.front());
        if (rep_part == nullptr || rep_part->combined_silhouette.empty())
            continue;

        const PrintRegionConfig &region_config = rep->region().config();
        PrintRegionConfig        perimeter_config = region_config;
        perimeter_config.wall_filament.value = int(effective_layer_filament_id(layer, unsigned(std::max(0, region_config.wall_filament.value))));
        perimeter_config.sparse_infill_filament.value = int(effective_layer_filament_id(layer, unsigned(std::max(0, region_config.sparse_infill_filament.value))));
        perimeter_config.solid_infill_filament.value = int(effective_layer_filament_id(layer, unsigned(std::max(0, region_config.solid_infill_filament.value))));

        const bool spiral_mode = print_config.spiral_mode &&
            (layer.id() >= size_t(region_config.bottom_shell_layers.value) &&
             layer.print_z >= region_config.bottom_shell_thickness - EPSILON);

        SurfaceCollection u_col;
        u_col.set(rep_part->combined_silhouette, stInternal);
        LayerRegionPtrs compat_one { rep };
        ExtrusionEntityCollection u_perimeters;
        ExtrusionEntityCollection u_thin_fills;
        SurfaceCollection         u_fill_surfaces;
        ExPolygons                u_fill_no_overlap;

        PerimeterGenerator g(
            &u_col,
            &compat_one,
            layer.height,
            layer.slice_z,
            rep->flow(frPerimeter),
            &perimeter_config,
            &object_config,
            &print_config,
            spiral_mode,
            &u_perimeters,
            &u_thin_fills,
            &u_fill_surfaces,
            &u_fill_no_overlap
        );
        g.lower_slices       = cluster_lower;
        g.upper_slices       = cluster_upper;
        SurfaceCollection upper_same_corridor;
        if (const Layer *upper_layer = layer.upper_layer; upper_layer != nullptr) {
            if (! object_config.interface_shells) {
                g.upper_slices_same_region = &upper_layer->regions()[size_t(grp.front())]->slices;
            } else {
                upper_same_corridor.set(upper_layer->regions()[size_t(grp.front())]->slices_with_corridor(), stInternal);
                g.upper_slices_same_region = &upper_same_corridor;
            }
        }
        g.layer_id           = int(layer.id());
        g.ext_perimeter_flow = rep->flow(frExternalPerimeter);
        g.overhang_flow      = rep->bridging_flow(frPerimeter, object_config.thick_bridges);
        g.solid_infill_flow  = rep->flow(frSolidInfill);

        if (object_config.wall_generator.value == PerimeterGeneratorType::Arachne && ! spiral_mode)
            g.process_arachne();
        else
            g.process_classic();

        const ExPolygons u_fill_cavity = to_expolygons(u_fill_surfaces.surfaces);
        const ExPolygons u_inner       = u_fill_cavity.empty() ? ExPolygons{} : offset_ex(u_fill_cavity, -float(scale_(0.15)));

        // Build cluster-wide 1D domain sets across all members of this cluster (with target_slot = -1
        // for members belonging to other perimeter sub_groups so walls are never duplicated).
        ClusterDomainSet outer_ds, inner_ds;
        ExPolygons all_outer_seam, all_inner_seam;
        std::vector<int> region_slot(layer.regions().size(), -1);
        std::vector<ExtrusionEntityCollection *> grp_perim_out(grp.size(), nullptr);
        std::vector<ExtrusionEntityCollection *> grp_thin_out(grp.size(), nullptr);
        for (size_t gi = 0; gi < grp.size(); ++gi) {
            LayerRegion *layerm = layer.regions()[size_t(grp[gi])];
            region_slot[size_t(grp[gi])] = int(gi);
            grp_perim_out[gi] = &layerm->perimeters;
            grp_thin_out[gi]  = &layerm->thin_fills;
        }
        for (const LayerInterlockingDelta::SilhouettePartition &p : delta.partitions) {
            if (p.cluster_id != rep_part->cluster_id)
                continue;
            const int slot = (p.region_index >= 0 && size_t(p.region_index) < region_slot.size()) ?
                region_slot[size_t(p.region_index)] : -1;
            if (! p.outer_clip_domain.empty())
                outer_ds.entries.push_back(ClusterDomainEntry { slot, p.outer_clip_domain, {}, {} });
            if (! p.inner_clip_domain.empty())
                inner_ds.entries.push_back(ClusterDomainEntry { slot, p.inner_clip_domain, {}, {} });
            if (! p.base_seam_line.empty())
                expolygons_append(all_outer_seam, p.base_seam_line);
            if (! p.shifted_seam_line.empty())
                expolygons_append(all_inner_seam, p.shifted_seam_line);
        }
        build_cluster_domain_set(outer_ds, all_outer_seam);
        build_cluster_domain_set(inner_ds, all_inner_seam);

        partition_cluster_extrusions_1d(u_perimeters, outer_ds, inner_ds, false, grp_perim_out, &rep_part->combined_silhouette);
        if (! u_thin_fills.entities.empty())
            partition_cluster_extrusions_1d(u_thin_fills, outer_ds, inner_ds, true, grp_thin_out, nullptr);

        for (int r_idx : grp) {
            LayerRegion *layerm = layer.regions()[size_t(r_idx)];
            LayerInterlockingDelta::SilhouettePartition *part = delta.find_partition_mut(r_idx);
            if (part == nullptr)
                continue;

            if (! part->fill_domain.empty()) {
                for (size_t st = 0; st < size_t(stCount); ++st) {
                    SurfacesPtr by_st;
                    for (Surface &s : u_fill_surfaces.surfaces)
                        if (s.surface_type == SurfaceType(st))
                            by_st.push_back(&s);
                    if (! by_st.empty()) {
                        ExPolygons clipped = intersection_ex(by_st, part->fill_domain);
                        if (! clipped.empty())
                            layerm->fill_surfaces.append(std::move(clipped), SurfaceType(st));
                    }
                }
                if (! u_fill_no_overlap.empty()) {
                    ExPolygons clipped_no = intersection_ex(u_fill_no_overlap, part->fill_domain);
                    expolygons_append(layerm->fill_no_overlap_expolygons, std::move(clipped_no));
                }
            }
            layerm->fill_expolygons = to_expolygons(layerm->fill_surfaces.surfaces);

            part->u_fill_cavity = u_fill_cavity;
            if (! u_fill_cavity.empty() && ! part->shifted_seam_line.empty()) {
                const double  sparse_w = std::max(0.40, double(layerm->flow(frInfill).width()));
                const coord_t r_sparse = coord_t(scale_(0.5 * sparse_w + 0.30));

                // V3.3: solid infill stops cleanly at its natural -0.45*w boundary (zero vertical turnaround
                // interference), while sparse infill overshoots fill_domain in Fill.cpp and is 1D-clipped
                // back to exact ∂fill_domain[m] with 0.015 mm kiss trim (0.030 mm total endpoint spacing).
                part->fill_overlap_solid.clear();
                part->fill_overlap_sparse = intersection_ex(
                    offset_ex(part->shifted_seam_line, float(r_sparse + coord_t(scale_(0.10)))),
                    u_fill_cavity);

                if (! u_inner.empty()) {
                    ExPolygons na = intersection_ex(
                        offset_ex(part->shifted_seam_line, float(r_sparse + coord_t(scale_(0.25)))),
                        u_inner);
                    expolygons_append(delta.no_anchor_zones, std::move(na));
                }
            }
        }
    }
}

#if 0

// Extract surfaces of given type from surfaces, extract fill (layer) thickness of one of the surfaces.
static ExPolygons fill_surfaces_extract_expolygons(Surfaces &surfaces, std::initializer_list<SurfaceType> surface_types, double &thickness)
{
    size_t cnt = 0;
    for (const Surface &surface : surfaces)
        if (std::find(surface_types.begin(), surface_types.end(), surface.surface_type) != surface_types.end()) {
            ++cnt;
            thickness = surface.thickness;
        }
    if (cnt == 0)
        return {};

    ExPolygons out;
    out.reserve(cnt);
    for (Surface &surface : surfaces)
        if (std::find(surface_types.begin(), surface_types.end(), surface.surface_type) != surface_types.end())
            out.emplace_back(std::move(surface.expolygon));
    return out;
}

struct ExpansionZone
{
    ExPolygons                           expolygons;
    Algorithm::RegionExpansionParameters parameters;
    bool                                 expanded_into = false;
};

// Cache for detecting bridge orientation and merging regions with overlapping expansions.
struct Bridge {
    ExPolygon expolygon;
    uint32_t group_id;
    std::vector<Algorithm::RegionExpansionEx>::const_iterator bridge_expansion_begin;
    std::optional<double> angle{std::nullopt};
};

// Group the bridge surfaces by overlaps.
uint32_t group_id(std::vector<Bridge> &bridges, uint32_t src_id) {
    uint32_t group_id = bridges[src_id].group_id;
    while (group_id != src_id) {
        src_id = group_id;
        group_id = bridges[src_id].group_id;
    }
    bridges[src_id].group_id = group_id;
    return group_id;
};

std::vector<Bridge> get_grouped_bridges(
    ExPolygons&& bridge_expolygons,
    const std::vector<Algorithm::RegionExpansionEx>& bridge_expansions
) {
    using namespace Algorithm;

    std::vector<Bridge> result;
    {
        result.reserve(bridge_expansions.size());
        uint32_t group_id = 0;
        using std::move_iterator;
        for (ExPolygon& expolygon : bridge_expolygons)
            result.push_back({ std::move(expolygon), group_id ++, bridge_expansions.end() });
    }


    // Detect overlaps of bridge anchors inside their respective shell regions.
    // bridge_expansions are sorted by boundary id and source id.
    for (auto expansion_iterator = bridge_expansions.begin(); expansion_iterator != bridge_expansions.end();) {
        auto boundary_region_begin = expansion_iterator;
        auto boundary_region_end = std::find_if(
            next(expansion_iterator),
            bridge_expansions.end(),
            [&](const RegionExpansionEx& expansion){
                return expansion.boundary_id != expansion_iterator->boundary_id;
            }
        );

        // Cache of bboxes per expansion boundary.
        std::vector<BoundingBox> bounding_boxes;
        bounding_boxes.reserve(std::distance(boundary_region_begin, boundary_region_end));
        std::transform(
            boundary_region_begin,
            boundary_region_end,
            std::back_inserter(bounding_boxes),
            [](const RegionExpansionEx& expansion){
                return get_extents(expansion.expolygon.contour);
            }
        );

        // For each bridge anchor of the current source:
        for (;expansion_iterator != boundary_region_end; ++expansion_iterator) {
            auto candidate_iterator = std::next(expansion_iterator);
            for (;candidate_iterator != boundary_region_end; ++candidate_iterator) {
                const BoundingBox& current_bounding_box{
                    bounding_boxes[expansion_iterator - boundary_region_begin]
                };
                const BoundingBox& candidate_bounding_box{
                    bounding_boxes[candidate_iterator - boundary_region_begin]
                };
                if (
                    expansion_iterator->src_id != candidate_iterator->src_id
                    && current_bounding_box.overlap(candidate_bounding_box)
                    // One may ignore holes, they are irrelevant for intersection test.
                    && !intersection(expansion_iterator->expolygon.contour, candidate_iterator->expolygon.contour).empty()
                ) {
                    // The two bridge regions intersect. Give them the same (lower) group id.
                    uint32_t id  = group_id(result, expansion_iterator->src_id);
                    uint32_t id2 = group_id(result, candidate_iterator->src_id);
                    if (id < id2)
                        result[id2].group_id = id;
                    else
                        result[id].group_id = id2;
                }
            }
        }
    }
    return result;
}

void detect_bridge_directions(
    const Algorithm::WaveSeeds& bridge_anchors,
    std::vector<Bridge>& bridges,
    const std::vector<ExpansionZone>& expansion_zones
) {
    if (expansion_zones.empty()) {
        throw std::runtime_error("At least one expansion zone must exist!");
    }
    auto it_bridge_anchor = bridge_anchors.begin();
    for (uint32_t bridge_id = 0; bridge_id < uint32_t(bridges.size()); ++ bridge_id) {
        Bridge &bridge = bridges[bridge_id];
        Polygons anchor_areas;
        int32_t last_anchor_id = -1;
        for (; it_bridge_anchor != bridge_anchors.end() && it_bridge_anchor->src == bridge_id; ++ it_bridge_anchor) {
            if (last_anchor_id != int(it_bridge_anchor->boundary)) {
                last_anchor_id = int(it_bridge_anchor->boundary);

                unsigned start_index{};
                unsigned end_index{};
                for (const ExpansionZone& expansion_zone: expansion_zones) {
                    end_index += expansion_zone.expolygons.size();
                    if (last_anchor_id < static_cast<int64_t>(end_index)) {
                        append(anchor_areas, to_polygons(expansion_zone.expolygons[last_anchor_id - start_index]));
                        break;
                    }
                    start_index += expansion_zone.expolygons.size();
                }
            }
        }
        Lines lines{to_lines(diff_pl(to_polylines(bridge.expolygon), expand(anchor_areas, float(SCALED_EPSILON))))};
        auto [bridging_dir, unsupported_dist] = detect_bridging_direction(lines, to_polygons(bridge.expolygon));
        bridge.angle = M_PI + std::atan2(bridging_dir.y(), bridging_dir.x());

        if constexpr (false) {
            coordf_t    stroke_width = scale_(0.06);
            BoundingBox bbox         = get_extents(anchor_areas);
            bbox.merge(get_extents(bridge.expolygon));
            bbox.offset(scale_(1.));
            ::Slic3r::SVG
                svg(debug_out_path(("bridge" + std::to_string(*bridge.angle) + "_" /* + std::to_string(this->layer()->bottom_z())*/).c_str()),
                bbox);
            svg.draw(bridge.expolygon, "cyan");
            svg.draw(lines, "green", stroke_width);
            svg.draw(anchor_areas, "red");
        }
    }
}

Surfaces merge_bridges(
    std::vector<Bridge>& bridges,
    const std::vector<Algorithm::RegionExpansionEx>& bridge_expansions,
    const float closing_radius
) {
    for (auto it = bridge_expansions.begin(); it != bridge_expansions.end(); ) {
        bridges[it->src_id].bridge_expansion_begin = it;
        uint32_t src_id = it->src_id;
        for (++ it; it != bridge_expansions.end() && it->src_id == src_id; ++ it) ;
    }

    Surfaces result;
    for (uint32_t bridge_id = 0; bridge_id < uint32_t(bridges.size()); ++ bridge_id) {
        if (group_id(bridges, bridge_id) == bridge_id) {
            // Head of the group.
            Polygons acc;
            for (uint32_t bridge_id2 = bridge_id; bridge_id2 < uint32_t(bridges.size()); ++ bridge_id2)
                if (group_id(bridges, bridge_id2) == bridge_id) {
                    append(acc, to_polygons(std::move(bridges[bridge_id2].expolygon)));
                    auto it_bridge_expansion = bridges[bridge_id2].bridge_expansion_begin;
                    assert(it_bridge_expansion == bridge_expansions.end() || it_bridge_expansion->src_id == bridge_id2);
                    for (; it_bridge_expansion != bridge_expansions.end() && it_bridge_expansion->src_id == bridge_id2; ++ it_bridge_expansion)
                        append(acc, to_polygons(it_bridge_expansion->expolygon));
                }
            //FIXME try to be smart and pick the best bridging angle for all?
            if (!bridges[bridge_id].angle) {
                assert(false && "Bridge angle must be pre-calculated!");
            }
            Surface templ{ stBottomBridge, {} };
            templ.bridge_angle = bridges[bridge_id].angle ? *bridges[bridge_id].angle : -1;
            //NOTE: The current regularization of the shells can create small unasigned regions in the object (E.G. benchy)
            // without the following closing operation, those regions will stay unfilled and cause small holes in the expanded surface.
            // look for narrow_ensure_vertical_wall_thickness_region_radius filter.
            ExPolygons final = closing_ex(acc, closing_radius);
            // without safety offset, artifacts are generated (GH #2494)
            // union_safety_offset_ex(acc)
            for (ExPolygon &ex : final)
                result.emplace_back(templ, std::move(ex));
        }
    }
    return result;
}

struct ExpansionResult {
    Algorithm::WaveSeeds anchors;
    std::vector<Algorithm::RegionExpansionEx> expansions;
};

ExpansionResult expand_expolygons(
    const ExPolygons& expolygons,
    std::vector<ExpansionZone>& expansion_zones
) {
    using namespace Algorithm;
    WaveSeeds bridge_anchors;
    std::vector<RegionExpansionEx> bridge_expansions;

    unsigned processed_bridges_count = 0;
    for (ExpansionZone& expansion_zone : expansion_zones) {
        WaveSeeds seeds{wave_seeds(
            expolygons,
            expansion_zone.expolygons,
            expansion_zone.parameters.tiny_expansion,
            true
        )};
        std::vector<RegionExpansionEx> expansions{propagate_waves_ex(
            seeds,
            expansion_zone.expolygons,
            expansion_zone.parameters
        )};

        for (WaveSeed &seed : seeds)
            seed.boundary += processed_bridges_count;
        for (RegionExpansionEx &expansion : expansions)
            expansion.boundary_id += processed_bridges_count;

        expansion_zone.expanded_into = ! expansions.empty();

        append(bridge_anchors, std::move(seeds));
        append(bridge_expansions, std::move(expansions));

        processed_bridges_count += expansion_zone.expolygons.size();
    }
    return {bridge_anchors, bridge_expansions};
}

// Extract bridging surfaces from "surfaces", expand them into "shells" using expansion_params,
// detect bridges.
// Trim "shells" by the expanded bridges.
Surfaces expand_bridges_detect_orientations(
    Surfaces &surfaces,
    std::vector<ExpansionZone>& expansion_zones,
    const float closing_radius
)
{
    using namespace Slic3r::Algorithm;

    double thickness;
    ExPolygons bridge_expolygons = fill_surfaces_extract_expolygons(surfaces, {stBottomBridge}, thickness);
    if (bridge_expolygons.empty())
        return {};

    // Calculate bridge anchors and their expansions in their respective shell region.
    ExpansionResult expansion_result{expand_expolygons(
        bridge_expolygons,
        expansion_zones
    )};

    std::vector<Bridge> bridges{get_grouped_bridges(
        std::move(bridge_expolygons),
        expansion_result.expansions
    )};
    bridge_expolygons.clear();

    std::sort(expansion_result.anchors.begin(), expansion_result.anchors.end(), Algorithm::lower_by_src_and_boundary);
    detect_bridge_directions(expansion_result.anchors, bridges, expansion_zones);

    // Merge the groups with the same group id, produce surfaces by merging source overhangs with their newly expanded anchors.
    std::sort(expansion_result.expansions.begin(), expansion_result.expansions.end(), [](auto &l, auto &r) {
        return l.src_id < r.src_id || (l.src_id == r.src_id && l.boundary_id < r.boundary_id);
    });
    Surfaces out{merge_bridges(bridges, expansion_result.expansions, closing_radius)};

    // Clip by the expanded bridges.
    for (ExpansionZone& expansion_zone : expansion_zones)
        if (expansion_zone.expanded_into)
            expansion_zone.expolygons = diff_ex(expansion_zone.expolygons, out);
    return out;
}

Surfaces expand_merge_surfaces(
    Surfaces &surfaces,
    SurfaceType surface_type,
    std::vector<ExpansionZone>& expansion_zones,
    const float closing_radius,
    const double bridge_angle = -1
)
{
    using namespace Slic3r::Algorithm;

    double thickness;
    ExPolygons src = fill_surfaces_extract_expolygons(surfaces, {surface_type}, thickness);
    if (src.empty())
        return {};

    unsigned processed_expolygons_count = 0;
    std::vector<RegionExpansion> expansions;
    for (ExpansionZone& expansion_zone : expansion_zones) {
        std::vector<RegionExpansion> zone_expansions = propagate_waves(src, expansion_zone.expolygons, expansion_zone.parameters);
        expansion_zone.expanded_into = !zone_expansions.empty();

        for (RegionExpansion &expansion : zone_expansions)
            expansion.boundary_id += processed_expolygons_count;

        processed_expolygons_count += expansion_zone.expolygons.size();
        append(expansions, std::move(zone_expansions));
    }

    std::vector<ExPolygon> expanded = merge_expansions_into_expolygons(std::move(src), std::move(expansions));
    //NOTE: The current regularization of the shells can create small unasigned regions in the object (E.G. benchy)
    // without the following closing operation, those regions will stay unfilled and cause small holes in the expanded surface.
    // look for narrow_ensure_vertical_wall_thickness_region_radius filter.
    expanded = closing_ex(expanded, closing_radius);
    // Trim the zones by the expanded expolygons.
    for (ExpansionZone& expansion_zone : expansion_zones)
        if (expansion_zone.expanded_into)
            expansion_zone.expolygons = diff_ex(expansion_zone.expolygons, expanded);

    Surface templ{ surface_type, {} };
    templ.bridge_angle = bridge_angle;
    Surfaces out;
    out.reserve(expanded.size());
    for (auto &expoly : expanded)
        out.emplace_back(templ, std::move(expoly));
    return out;
}

void LayerRegion::process_external_surfaces(const Layer *lower_layer, const Polygons *lower_layer_covered)
{
    using namespace Slic3r::Algorithm;

#ifdef SLIC3R_DEBUG_SLICE_PROCESSING
    export_region_fill_surfaces_to_svg_debug("4_process_external_surfaces-initial");
#endif /* SLIC3R_DEBUG_SLICE_PROCESSING */

    // Width of the perimeters.
    float shell_width = 0;
    float expansion_min = 0;
    if (int num_perimeters = this->region().config().wall_loops; num_perimeters > 0) {
        Flow external_perimeter_flow = this->flow(frExternalPerimeter);
        Flow perimeter_flow          = this->flow(frPerimeter);
        shell_width  = 0.5f * external_perimeter_flow.scaled_width() + external_perimeter_flow.scaled_spacing();
        shell_width += perimeter_flow.scaled_spacing() * (num_perimeters - 1);
        expansion_min = perimeter_flow.scaled_spacing();
    } else {
        // TODO: Maybe there is better solution when printing with zero perimeters, but this works reasonably well, given the situation
        shell_width   = float(SCALED_EPSILON);
        expansion_min = float(SCALED_EPSILON);;
    }

    // Scaled expansions of the respective external surfaces.
    float                           expansion_top           = shell_width * sqrt(2.);
    float                           expansion_bottom        = expansion_top;
    float                           expansion_bottom_bridge = expansion_top;
    // Expand by waves of expansion_step size (expansion_step is scaled), but with no more steps than max_nr_expansion_steps.
    const float                     expansion_step          = scaled<float>(0.1);
    // Don't take more than max_nr_steps for small expansion_step.
    static constexpr const size_t   max_nr_expansion_steps  = 5;
    // Radius (with added epsilon) to absorb empty regions emering from regularization of ensuring, viz  const float narrow_ensure_vertical_wall_thickness_region_radius = 0.5f * 0.65f * min_perimeter_infill_spacing;
    const float closing_radius = 0.55f * 0.65f * 1.05f * this->flow(frSolidInfill).scaled_spacing();

    // Expand the top / bottom / bridge surfaces into the shell thickness solid infills.
    double     layer_thickness;
    ExPolygons shells = union_ex(fill_surfaces_extract_expolygons(this->fill_surfaces.surfaces, { stInternalSolid }, layer_thickness));
    ExPolygons sparse = union_ex(fill_surfaces_extract_expolygons(this->fill_surfaces.surfaces, {stInternal}, layer_thickness));
    ExPolygons top_expolygons = union_ex(fill_surfaces_extract_expolygons(this->fill_surfaces.surfaces, {stTop}, layer_thickness));
    const auto expansion_params_into_sparse_infill = RegionExpansionParameters::build(expansion_min, expansion_step, max_nr_expansion_steps);
    const auto expansion_params_into_solid_infill  = RegionExpansionParameters::build(expansion_bottom_bridge, expansion_step, max_nr_expansion_steps);

    std::vector<ExpansionZone> expansion_zones{
        ExpansionZone{std::move(shells), expansion_params_into_solid_infill},
        ExpansionZone{std::move(sparse), expansion_params_into_sparse_infill},
        ExpansionZone{std::move(top_expolygons), expansion_params_into_solid_infill},
    };

    SurfaceCollection bridges;
    {
        BOOST_LOG_TRIVIAL(trace) << "Processing external surface, detecting bridges. layer" << this->layer()->print_z;
        const double custom_angle = this->region().config().bridge_angle.value;
        bridges.surfaces = custom_angle > 0 ?
            expand_merge_surfaces(this->fill_surfaces.surfaces, stBottomBridge, expansion_zones, closing_radius, Geometry::deg2rad(custom_angle)) :
            expand_bridges_detect_orientations(this->fill_surfaces.surfaces, expansion_zones, closing_radius);
        BOOST_LOG_TRIVIAL(trace) << "Processing external surface, detecting bridges - done";
#ifdef SLIC3R_DEBUG_SLICE_PROCESSING
        {
            static int iRun = 0;
            bridges.export_to_svg(debug_out_path("bridges-after-grouping-%d.svg", iRun++).c_str(), true);
        }
#endif
    }

    this->fill_surfaces.remove_types({stTop});
    {
        Surface top_templ(stTop, {});
        top_templ.thickness = layer_thickness;
        this->fill_surfaces.append(std::move(expansion_zones.back().expolygons), top_templ);
    }

    expansion_zones.pop_back();

    expansion_zones.at(0).parameters = RegionExpansionParameters::build(expansion_bottom, expansion_step, max_nr_expansion_steps);
    Surfaces bottoms = expand_merge_surfaces(this->fill_surfaces.surfaces, stBottom, expansion_zones, closing_radius);

    expansion_zones.at(0).parameters = RegionExpansionParameters::build(expansion_top, expansion_step, max_nr_expansion_steps);
    Surfaces tops = expand_merge_surfaces(this->fill_surfaces.surfaces, stTop, expansion_zones, closing_radius);

    // turn too small internal regions into solid regions according to the user setting
    if (!this->layer()->object()->print()->config().spiral_mode && this->region().config().sparse_infill_density.value > 0) {
        // scaling an area requires two calls!
        double min_area = scale_(scale_(this->region().config().minimum_sparse_infill_area.value));
        const LayerInterlockingDelta::SilhouettePartition *part =
            this->layer()->layer_interlocking.find_partition(this->region().print_object_region_id());
        const bool guard_cluster_sparse = (part != nullptr && part->combined_area_scaled2 > min_area);
        BoundingBox part_bb;
        if (guard_cluster_sparse)
            part_bb = get_extents(part->combined_silhouette);

        ExPolygons small_regions{};
        expansion_zones[1].expolygons.erase(std::remove_if(expansion_zones[1].expolygons.begin(), expansion_zones[1].expolygons.end(), [&](ExPolygon& ex_polygon) {
            if (ex_polygon.area() <= min_area) {
                // Keep partitioned sparse infill zones inside large flexible clusters sparse
                // rather than hardening them into 100% solid bricks.
                if (guard_cluster_sparse && part_bb.overlap(get_extents(ex_polygon)) &&
                    ! intersection_ex(ex_polygon, part->combined_silhouette).empty())
                    return false;
                small_regions.push_back(ex_polygon);
                return true;
            }
            return false;
        }), expansion_zones[1].expolygons.end());

        if (!small_regions.empty()) {
            expansion_zones[0].expolygons = union_ex(expansion_zones[0].expolygons, small_regions);
        }
    }

//    this->fill_surfaces.remove_types({ stBottomBridge, stBottom, stTop, stInternal, stInternalSolid });
    this->fill_surfaces.clear();
    unsigned zones_expolygons_count = 0;
    for (const ExpansionZone& zone : expansion_zones)
        zones_expolygons_count += zone.expolygons.size();
    reserve_more(this->fill_surfaces.surfaces, zones_expolygons_count + bridges.size() + bottoms.size() + tops.size());
    {
        Surface solid_templ(stInternalSolid, {});
        solid_templ.thickness = layer_thickness;
        this->fill_surfaces.append(std::move(expansion_zones[0].expolygons), solid_templ);
    }
    {
        Surface sparse_templ(stInternal, {});
        sparse_templ.thickness = layer_thickness;
        this->fill_surfaces.append(std::move(expansion_zones[1].expolygons), sparse_templ);
    }
    this->fill_surfaces.append(std::move(bridges.surfaces));
    this->fill_surfaces.append(std::move(bottoms));
    this->fill_surfaces.append(std::move(tops));

#ifdef SLIC3R_DEBUG_SLICE_PROCESSING
    export_region_fill_surfaces_to_svg_debug("4_process_external_surfaces-final");
#endif /* SLIC3R_DEBUG_SLICE_PROCESSING */
}
#else

//#define EXTERNAL_SURFACES_OFFSET_PARAMETERS jtMiter, 3.
//#define EXTERNAL_SURFACES_OFFSET_PARAMETERS jtMiter, 1.5
#define EXTERNAL_SURFACES_OFFSET_PARAMETERS jtSquare, 0.

void LayerRegion::process_external_surfaces(const Layer* lower_layer, const Polygons* lower_layer_covered)
{
    const double infill_density = this->region().config().sparse_infill_density.value;
    coord_t max_margin = 0;
    coord_t default_margin = 0;
    if (int wall_loops = this->region().config().wall_loops; wall_loops > 0) {
        const Flow  external_perimeter_flow = this->flow(frExternalPerimeter);
        const Flow  perimeter_flow = this->flow(frPerimeter);
        const float shell_width = 0.5f * external_perimeter_flow.scaled_width() + external_perimeter_flow.scaled_spacing() +
            perimeter_flow.scaled_spacing() * (wall_loops - 1);
        max_margin = coord_t(shell_width * sqrt(2.));
        default_margin = max_margin;
        if (fabs(infill_density - 100.) < EPSILON) {
            // A fully solid region has no sparse infill to anchor the external surfaces into. Keep the
            // smaller legacy default here to avoid reclassifying large internal-solid areas as top surfaces.
            default_margin = (external_perimeter_flow.scaled_width() + perimeter_flow.scaled_spacing()) / 2 +
                perimeter_flow.scaled_spacing() * (wall_loops - 1);
        }
    }
    else {
        max_margin = default_margin = SCALED_EPSILON;
    }
    const bool has_infill = infill_density > 0.;
    //BBS
    auto nozzle_diameter = this->region().nozzle_dmr_avg(this->layer()->object()->print()->config());
    coord_t margin = float(scale_(this->region().config().external_infill_margin.get_abs_value(unscaled(max_margin))));
    coord_t bridge_margin = std::min(float(scale_(BRIDGE_INFILL_MARGIN)), float(scale_(nozzle_diameter * BRIDGE_INFILL_MARGIN / 0.4)));
    // if no infill, reduce the margin for everything to only the perimeter
    if (!has_infill) {
        margin = std::min(margin, max_margin);
        bridge_margin = std::min(bridge_margin, max_margin);
    }
    coord_t infill_margin = margin;
    if (margin < SCALED_EPSILON) {
        margin = default_margin;
    }

    // BBS
    const PrintObjectConfig& object_config = this->layer()->object()->config();

#ifdef SLIC3R_DEBUG_SLICE_PROCESSING
    export_region_fill_surfaces_to_svg_debug("3_process_external_surfaces-initial");
#endif /* SLIC3R_DEBUG_SLICE_PROCESSING */

    // 1) Collect bottom and bridge surfaces, each of them grown by a fixed 3mm offset
    // for better anchoring.
    // Bottom surfaces, grown.
    Surfaces                    bottom;
    // Bridge surfaces, initialy not grown.
    Surfaces                    bridges;
    // Top surfaces, grown.
    Surfaces                    top;
    // Internal surfaces, not grown.
    Surfaces                    internal;
    // Areas, where an infill of various types (top, bottom, bottom bride, sparse, void) could be placed.
    Polygons                    fill_boundaries = to_polygons(this->fill_expolygons);
    Polygons  					lower_layer_covered_tmp;

    // Collect top surfaces and internal surfaces.
    // Collect fill_boundaries: If we're slicing with no infill, we can't extend external surfaces over non-existent infill.
    // This loop destroys the surfaces (aliasing this->fill_surfaces.surfaces) by moving into top/internal/fill_boundaries!

    {
        // Voids are sparse infills if infill rate is zero.
        Polygons voids;

        double max_grid_area = -1;
        if (this->layer()->lower_layer != nullptr)
            max_grid_area = this->layer()->lower_layer->get_sparse_infill_max_void_area();
        for (const Surface& surface : this->fill_surfaces.surfaces) {
            if (surface.is_top()) {
                // Collect the top surfaces, inflate them and trim them by the bottom surfaces.
                // This gives the priority to bottom surfaces.
                if (max_grid_area < 0 || surface.expolygon.area() < max_grid_area)
                    surfaces_append(top, offset_ex(surface.expolygon, margin, EXTERNAL_SURFACES_OFFSET_PARAMETERS), surface);
                else
                    //BBS: Don't need to expand too much in this situation. Expand 3mm to eliminate hole and 1mm for contour
                    surfaces_append(top, intersection_ex(offset(surface.expolygon.contour, margin, EXTERNAL_SURFACES_OFFSET_PARAMETERS),
                        offset_ex(surface.expolygon, margin, EXTERNAL_SURFACES_OFFSET_PARAMETERS)), surface);
            }
            else if (surface.surface_type == stBottom || (surface.surface_type == stBottomBridge && lower_layer == nullptr)) {
                // Grown by 3mm.
                surfaces_append(bottom, offset_ex(surface.expolygon, margin, EXTERNAL_SURFACES_OFFSET_PARAMETERS), surface);
            }
            else if (surface.surface_type == stBottomBridge) {
                if (!surface.empty())
                    bridges.emplace_back(surface);
            }
            if (surface.is_internal()) {
                assert(surface.surface_type == stInternal || surface.surface_type == stInternalSolid);
                //             	if (! has_infill && lower_layer != nullptr)
                //             		polygons_append(voids, surface.expolygon);
                if (surface.surface_type == stInternalSolid)
                    surfaces_append(internal,
                        intersection_ex(offset(surface.expolygon.contour, infill_margin, EXTERNAL_SURFACES_OFFSET_PARAMETERS),
                            offset_ex(surface.expolygon, infill_margin, EXTERNAL_SURFACES_OFFSET_PARAMETERS)),
                        surface);
                else
                    internal.emplace_back(std::move(surface));
            }
        }
        if (!has_infill && lower_layer != nullptr && !voids.empty()) {
            // Remove voids from fill_boundaries, that are not supported by the layer below.
            if (lower_layer_covered == nullptr) {
                lower_layer_covered = &lower_layer_covered_tmp;
                lower_layer_covered_tmp = to_polygons(lower_layer->lslices);
            }
            if (!lower_layer_covered->empty())
                voids = diff(voids, *lower_layer_covered);
            fill_boundaries = diff(fill_boundaries, voids);
        }
    }

#if 0
    {
        static int iRun = 0;
        bridges.export_to_svg(debug_out_path("bridges-before-grouping-%d.svg", iRun++), true);
    }
#endif

    if (bridges.empty())
    {
        fill_boundaries = union_safety_offset(fill_boundaries);
    }
    else
    {
        // 1) Calculate the inflated bridge regions, each constrained to its island.
        ExPolygons               fill_boundaries_ex = union_safety_offset_ex(fill_boundaries);
        std::vector<Polygons>    bridges_grown;
        std::vector<BoundingBox> bridge_bboxes;

#ifdef SLIC3R_DEBUG_SLICE_PROCESSING
        {
            static int iRun = 0;
            SVG svg(debug_out_path("3_process_external_surfaces-fill_regions-%d.svg", iRun++).c_str(), get_extents(fill_boundaries_ex));
            svg.draw(fill_boundaries_ex);
            svg.draw_outline(fill_boundaries_ex, "black", "blue", scale_(0.05));
            svg.Close();
        }

        //        export_region_fill_surfaces_to_svg_debug("3_process_external_surfaces-initial");
#endif /* SLIC3R_DEBUG_SLICE_PROCESSING */

        {
            // Bridge expolygons, grown, to be tested for intersection with other bridge regions.
            std::vector<BoundingBox> fill_boundaries_ex_bboxes = get_extents_vector(fill_boundaries_ex);
            bridges_grown.reserve(bridges.size());
            bridge_bboxes.reserve(bridges.size());
            for (size_t i = 0; i < bridges.size(); ++i) {
                // Find the island of this bridge.
                const Point pt = bridges[i].expolygon.contour.points.front();
                int idx_island = -1;
                for (int j = 0; j < int(fill_boundaries_ex.size()); ++j)
                    if (fill_boundaries_ex_bboxes[j].contains(pt) &&
                        fill_boundaries_ex[j].contains(pt)) {
                        idx_island = j;
                        break;
                    }
                // Grown by 3mm.
                //BBS: eliminate too narrow area to avoid generating bridge on top layer when wall loop is 1
                //Polygons polys = offset(bridges[i].expolygon, bridge_margin, EXTERNAL_SURFACES_OFFSET_PARAMETERS);
                Polygons polys = offset2({ bridges[i].expolygon }, -scale_(nozzle_diameter * 0.1), bridge_margin, EXTERNAL_SURFACES_OFFSET_PARAMETERS);
                if (idx_island == -1) {
                    BOOST_LOG_TRIVIAL(trace) << "Bridge did not fall into the source region!";
                }
                else {
                    // Found an island, to which this bridge region belongs. Trim it,
                    polys = intersection(polys, fill_boundaries_ex[idx_island]);
                }
                bridge_bboxes.push_back(get_extents(polys));
                bridges_grown.push_back(std::move(polys));
            }
        }

        // 2) Group the bridge surfaces by overlaps.
        std::vector<size_t> bridge_group(bridges.size(), (size_t)-1);
        size_t n_groups = 0;
        for (size_t i = 0; i < bridges.size(); ++i) {
            // A grup id for this bridge.
            size_t group_id = (bridge_group[i] == size_t(-1)) ? (n_groups++) : bridge_group[i];
            bridge_group[i] = group_id;
            // For all possibly overlaping bridges:
            for (size_t j = i + 1; j < bridges.size(); ++j) {
                if (!bridge_bboxes[i].overlap(bridge_bboxes[j]))
                    continue;
                if (intersection(bridges_grown[i], bridges_grown[j]).empty())
                    continue;
                // The two bridge regions intersect. Give them the same group id.
                if (bridge_group[j] != size_t(-1)) {
                    // The j'th bridge has been merged with some other bridge before.
                    size_t group_id_new = bridge_group[j];
                    for (size_t k = 0; k < j; ++k)
                        if (bridge_group[k] == group_id)
                            bridge_group[k] = group_id_new;
                    group_id = group_id_new;
                }
                bridge_group[j] = group_id;
            }
        }

        // 3) Merge the groups with the same group id, detect bridges.
        {
            BOOST_LOG_TRIVIAL(trace) << "Processing external surface, detecting bridges. layer" << this->layer()->print_z << ", bridge groups: " << n_groups;
            for (size_t group_id = 0; group_id < n_groups; ++group_id) {
                size_t n_bridges_merged = 0;
                size_t idx_last = (size_t)-1;
                for (size_t i = 0; i < bridges.size(); ++i) {
                    if (bridge_group[i] == group_id) {
                        ++n_bridges_merged;
                        idx_last = i;
                    }
                }
                if (n_bridges_merged == 0)
                    // This group has no regions assigned as these were moved into another group.
                    continue;
                // Collect the initial ungrown regions and the grown polygons.
                ExPolygons  initial;
                Polygons    grown;
                for (size_t i = 0; i < bridges.size(); ++i) {
                    if (bridge_group[i] != group_id)
                        continue;
                    initial.push_back(std::move(bridges[i].expolygon));
                    polygons_append(grown, bridges_grown[i]);
                }
                // detect bridge direction before merging grown surfaces otherwise adjacent bridges
                // would get merged into a single one while they need different directions
                // also, supply the original expolygon instead of the grown one, because in case
                // of very thin (but still working) anchors, the grown expolygon would go beyond them
                double custom_angle = Geometry::deg2rad(this->region().config().bridge_angle.value);
                if (custom_angle > 0.0) {
                    bridges[idx_last].bridge_angle = custom_angle;
                }
                else {
                    auto [bridging_dir, unsupported_dist] = detect_bridging_direction(to_polygons(initial), to_polygons(lower_layer->lslices));
                    bridges[idx_last].bridge_angle = PI + std::atan2(bridging_dir.y(), bridging_dir.x());
                }

                /*
                BridgeDetector bd(initial, lower_layer->lslices, this->bridging_flow(frInfill, object_config.thick_bridges).scaled_width());
                #ifdef SLIC3R_DEBUG
                printf("Processing bridge at layer %zu:\n", this->layer()->id());
                #endif
                //BBS: use 0 as custom angle to enable auto detection all the time
                double custom_angle = Geometry::deg2rad(this->region().config().bridge_angle.value);
                if(custom_angle > 0)
                        bridges[idx_last].bridge_angle = custom_angle;
                else if (bd.detect_angle(custom_angle)) {
                    bridges[idx_last].bridge_angle = bd.angle;
                    if (this->layer()->object()->has_support()) {
//                        polygons_append(this->bridged, bd.coverage());
                        append(this->unsupported_bridge_edges, bd.unsupported_edges());
                    }
                } else if (custom_angle > 0) {
                    // Bridge was not detected (likely it is only supported at one side). Still it is a surface filled in
                    // using a bridging flow, therefore it makes sense to respect the custom bridging direction.
                    bridges[idx_last].bridge_angle = custom_angle;
                }
                */
                // without safety offset, artifacts are generated (GH #2494)
                surfaces_append(bottom, union_safety_offset_ex(grown), bridges[idx_last]);
            }

            fill_boundaries = to_polygons(fill_boundaries_ex);
            BOOST_LOG_TRIVIAL(trace) << "Processing external surface, detecting bridges - done";
        }

#if 0
        {
            static int iRun = 0;
            bridges.export_to_svg(debug_out_path("bridges-after-grouping-%d.svg", iRun++), true);
        }
#endif
    }

    Surfaces new_surfaces;
    {
        // Intersect the grown surfaces with the actual fill boundaries.
        Polygons bottom_polygons = to_polygons(bottom);
        // Merge top and bottom in a single collection.
        surfaces_append(top, std::move(bottom));
        for (size_t i = 0; i < top.size(); ++i) {
            Surface& s1 = top[i];
            if (s1.empty())
                continue;
            Polygons polys;
            polygons_append(polys, to_polygons(std::move(s1)));
            for (size_t j = i + 1; j < top.size(); ++j) {
                Surface& s2 = top[j];
                if (!s2.empty() && surfaces_could_merge(s1, s2)) {
                    polygons_append(polys, to_polygons(std::move(s2)));
                    s2.clear();
                }
            }
            if (s1.is_top())
                // Trim the top surfaces by the bottom surfaces. This gives the priority to the bottom surfaces.
                polys = diff(polys, bottom_polygons);
            surfaces_append(
                new_surfaces,
                // Don't use a safety offset as fill_boundaries were already united using the safety offset.
                intersection_ex(polys, fill_boundaries),
                s1);
        }
    }

    // Subtract the new top surfaces from the other non-top surfaces and re-add them.
    Polygons new_polygons = to_polygons(new_surfaces);
    auto     it = std::find_if(internal.begin(), internal.end(), [](const Surface& s) { return s.surface_type == stInternalSolid; });
    if (it != internal.end() && it != internal.begin())
        std::swap(*internal.begin(), *it);
    for (size_t i = 0; i < internal.size(); ++i) {
        Surface& s1 = internal[i];
        if (s1.empty())
            continue;
        Polygons polys;
        polygons_append(polys, to_polygons(std::move(s1)));
        for (size_t j = i + 1; j < internal.size(); ++j) {
            Surface& s2 = internal[j];
            if (!s2.empty() && surfaces_could_merge(s1, s2)) {
                polygons_append(polys, to_polygons(std::move(s2)));
                s2.clear();
            }
        }
        ExPolygons new_expolys = diff_ex(polys, new_polygons);
        polygons_append(new_polygons, to_polygons(new_expolys));
        surfaces_append(new_surfaces, intersection_ex(new_expolys, fill_boundaries), s1);
    }

    this->fill_surfaces.surfaces = std::move(new_surfaces);

#ifdef SLIC3R_DEBUG_SLICE_PROCESSING
    export_region_fill_surfaces_to_svg_debug("3_process_external_surfaces-final");
#endif /* SLIC3R_DEBUG_SLICE_PROCESSING */
}

#endif

void LayerRegion::prepare_fill_surfaces()
{
#ifdef SLIC3R_DEBUG_SLICE_PROCESSING
    export_region_slices_to_svg_debug("2_prepare_fill_surfaces-initial");
    export_region_fill_surfaces_to_svg_debug("2_prepare_fill_surfaces-initial");
#endif /* SLIC3R_DEBUG_SLICE_PROCESSING */ 

    /*  Note: in order to make the psPrepareInfill step idempotent, we should never
        alter fill_surfaces boundaries on which our idempotency relies since that's
        the only meaningful information returned by psPerimeters. */
    
    bool spiral_mode = this->layer()->object()->print()->config().spiral_mode;

    // if no solid layers are requested, turn top/bottom surfaces to internal
    if (! spiral_mode && this->region().config().top_shell_layers == 0) {
        for (Surface &surface : this->fill_surfaces.surfaces)
            if (surface.is_top())
                //BBS
                //surface.surface_type = this->layer()->object()->config().infill_only_where_needed ? stInternalVoid : stInternal;
                surface.surface_type = PrintObject::infill_only_where_needed ? stInternalVoid : stInternal;
    }
    if (this->region().config().bottom_shell_layers == 0) {
        for (Surface &surface : this->fill_surfaces.surfaces)
            if (surface.is_bottom()) // (surface.surface_type == stBottom)
                surface.surface_type = stInternal;
    }

    if (!spiral_mode && this->region().config().sparse_infill_density.value > 0) {
        // Turn too small internal regions into solid regions according to the user setting
        // scaling an area requires two calls!
        double min_area = scale_(scale_(this->region().config().minimum_sparse_infill_area.value));
        const bool is_full_infill = fabs(this->region().config().sparse_infill_density.value - 100.) < EPSILON;
        const LayerInterlockingDelta::SilhouettePartition *part =
            is_full_infill ? nullptr : this->layer()->layer_interlocking.find_partition(this->region().print_object_region_id());
        const bool guard_cluster_sparse = (part != nullptr && part->combined_area_scaled2 > min_area);
        BoundingBox part_bb;
        if (guard_cluster_sparse)
            part_bb = get_extents(part->combined_silhouette);
        // Turn all internal sparse infill into solid infill, if sparse_infill_density is 100%
        for (Surface& surface : this->fill_surfaces.surfaces) {
            if (surface.surface_type != stInternal)
                continue;
            if (is_full_infill) {
                surface.surface_type = stInternalSolid;
            } else if (surface.area() <= min_area) {
                if (guard_cluster_sparse && part_bb.overlap(get_extents(surface.expolygon)) &&
                    ! intersection_ex(surface.expolygon, part->combined_silhouette).empty())
                    continue;
                surface.surface_type = stInternalSolid;
            }
        }
    }

#ifdef SLIC3R_DEBUG_SLICE_PROCESSING
    export_region_slices_to_svg_debug("2_prepare_fill_surfaces-final");
    export_region_fill_surfaces_to_svg_debug("2_prepare_fill_surfaces-final");
#endif /* SLIC3R_DEBUG_SLICE_PROCESSING */
}

double LayerRegion::infill_area_threshold() const
{
    double ss = this->flow(frSolidInfill).scaled_spacing();
    return ss*ss;
}

void LayerRegion::trim_surfaces(const Polygons &trimming_polygons)
{
#ifndef NDEBUG
    for (const Surface &surface : this->slices.surfaces)
        assert(surface.surface_type == stInternal);
#endif /* NDEBUG */
	this->slices.set(intersection_ex(this->slices.surfaces, trimming_polygons), stInternal);
}

void LayerRegion::elephant_foot_compensation_step(const float elephant_foot_compensation_perimeter_step, const Polygons &trimming_polygons)
{
#ifndef NDEBUG
    for (const Surface &surface : this->slices.surfaces)
        assert(surface.surface_type == stInternal);
#endif /* NDEBUG */
    Polygons tmp = intersection(this->slices.surfaces, trimming_polygons);
    append(tmp, diff(this->slices.surfaces, opening(this->slices.surfaces, elephant_foot_compensation_perimeter_step)));
    this->slices.set(union_ex(tmp), stInternal);
}

void LayerRegion::export_region_slices_to_svg(const char *path) const
{
    BoundingBox bbox;
    for (Surfaces::const_iterator surface = this->slices.surfaces.begin(); surface != this->slices.surfaces.end(); ++surface)
        bbox.merge(get_extents(surface->expolygon));
    Point legend_size = export_surface_type_legend_to_svg_box_size();
    Point legend_pos(bbox.min(0), bbox.max(1));
    bbox.merge(Point(std::max(bbox.min(0) + legend_size(0), bbox.max(0)), bbox.max(1) + legend_size(1)));

    SVG svg(path, bbox);
    const float transparency = 0.5f;
    for (Surfaces::const_iterator surface = this->slices.surfaces.begin(); surface != this->slices.surfaces.end(); ++surface)
        svg.draw(surface->expolygon, surface_type_to_color_name(surface->surface_type), transparency);
    for (Surfaces::const_iterator surface = this->fill_surfaces.surfaces.begin(); surface != this->fill_surfaces.surfaces.end(); ++surface)
        svg.draw(surface->expolygon.lines(), surface_type_to_color_name(surface->surface_type));
    export_surface_type_legend_to_svg(svg, legend_pos);
    svg.Close();
}

// Export to "out/LayerRegion-name-%d.svg" with an increasing index with every export.
void LayerRegion::export_region_slices_to_svg_debug(const char *name) const
{
    static std::map<std::string, size_t> idx_map;
    size_t &idx = idx_map[name];
    this->export_region_slices_to_svg(debug_out_path("LayerRegion-slices-%s-%d.svg", name, idx ++).c_str());
}

void LayerRegion::export_region_fill_surfaces_to_svg(const char *path) const
{
    BoundingBox bbox;
    for (Surfaces::const_iterator surface = this->fill_surfaces.surfaces.begin(); surface != this->fill_surfaces.surfaces.end(); ++surface)
        bbox.merge(get_extents(surface->expolygon));
    Point legend_size = export_surface_type_legend_to_svg_box_size();
    Point legend_pos(bbox.min(0), bbox.max(1));
    bbox.merge(Point(std::max(bbox.min(0) + legend_size(0), bbox.max(0)), bbox.max(1) + legend_size(1)));

    SVG svg(path, bbox);
    const float transparency = 0.5f;
    for (const Surface &surface : this->fill_surfaces.surfaces) {
        svg.draw(surface.expolygon, surface_type_to_color_name(surface.surface_type), transparency);
        svg.draw_outline(surface.expolygon, "black", "blue", scale_(0.05)); 
    }
    export_surface_type_legend_to_svg(svg, legend_pos);
    svg.Close();
}

// Export to "out/LayerRegion-name-%d.svg" with an increasing index with every export.
void LayerRegion::export_region_fill_surfaces_to_svg_debug(const char *name) const
{
    static std::map<std::string, size_t> idx_map;
    size_t &idx = idx_map[name];
    this->export_region_fill_surfaces_to_svg(debug_out_path("LayerRegion-fill_surfaces-%s-%d.svg", name, idx ++).c_str());
}

void LayerRegion::simplify_entity_collection(ExtrusionEntityCollection* entity_collection)
{
    for (size_t i = 0; i < entity_collection->entities.size(); i++) {
        if (ExtrusionEntityCollection* collection = dynamic_cast<ExtrusionEntityCollection*>(entity_collection->entities[i]))
            this->simplify_entity_collection(collection);
        else if (ExtrusionPath* path = dynamic_cast<ExtrusionPath*>(entity_collection->entities[i]))
            this->simplify_path(path);
        else if (ExtrusionMultiPath* multipath = dynamic_cast<ExtrusionMultiPath*>(entity_collection->entities[i]))
            this->simplify_multi_path(multipath);
        else if (ExtrusionLoop* loop = dynamic_cast<ExtrusionLoop*>(entity_collection->entities[i]))
            this->simplify_loop(loop);
        else
            throw Slic3r::InvalidArgument("Invalid extrusion entity supplied to simplify_entity_collection()");
    }
}

void LayerRegion::simplify_path(ExtrusionPath* path)
{
    const auto print_config = this->layer()->object()->print()->config();
    const bool spiral_mode = print_config.spiral_mode;
    const bool enable_arc_fitting = print_config.enable_arc_fitting;
    const auto scaled_resolution = scaled<double>(print_config.resolution.value);

    if (enable_arc_fitting &&
        !spiral_mode) {
        if (path->role() == erInternalInfill)
            path->simplify_by_fitting_arc(SCALED_SPARSE_INFILL_RESOLUTION);
        else
            path->simplify_by_fitting_arc(scaled_resolution);
    } else {
        path->simplify(scaled_resolution);
    }
}

void LayerRegion::simplify_multi_path(ExtrusionMultiPath* multipath)
{
    const auto print_config = this->layer()->object()->print()->config();
    const bool spiral_mode = print_config.spiral_mode;
    const bool enable_arc_fitting = print_config.enable_arc_fitting;
    const auto scaled_resolution = scaled<double>(print_config.resolution.value);

    for (size_t i = 0; i < multipath->paths.size(); ++i) {
        if (enable_arc_fitting &&
            !spiral_mode) {
            if (multipath->paths[i].role() == erInternalInfill)
                multipath->paths[i].simplify_by_fitting_arc(SCALED_SPARSE_INFILL_RESOLUTION);
            else
                multipath->paths[i].simplify_by_fitting_arc(scaled_resolution);
        } else {
            multipath->paths[i].simplify(scaled_resolution);
        }
    }
}

void LayerRegion::simplify_loop(ExtrusionLoop* loop)
{
    const auto print_config = this->layer()->object()->print()->config();
    const bool spiral_mode = print_config.spiral_mode;
    const bool enable_arc_fitting = print_config.enable_arc_fitting;
    const auto scaled_resolution = scaled<double>(print_config.resolution.value);

    for (size_t i = 0; i < loop->paths.size(); ++i) {
        if (enable_arc_fitting &&
            !spiral_mode) {
            if (loop->paths[i].role() == erInternalInfill)
                loop->paths[i].simplify_by_fitting_arc(SCALED_SPARSE_INFILL_RESOLUTION);
            else
                loop->paths[i].simplify_by_fitting_arc(scaled_resolution);
        } else {
            loop->paths[i].simplify(scaled_resolution);
        }
    }
}

}
 
