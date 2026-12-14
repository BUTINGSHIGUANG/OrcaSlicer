// Contact-face layer interlocking (V3 - Silhouette-Shell & Seam-Free Partitioning):
//   - Compatible material clusters form unified closed silhouettes U_C per layer.
//   - PerimeterGenerator runs ONCE per cluster on U_C -> zero buried seam walls, zero jagged lobes.
//   - Wall 0 stays strictly along the CAD seam D_i^(0) (-0.375*w0 kiss).
//   - Wall 1..W-1 & fills shift smoothly along D_i^(1) (-0.25*w1) with 1-layer visible skin Z protection.
//   - Global cluster bbox aligns infill lines co-linearly across the seam with short longitudinal overlaps.

#include "LayerInterlocking.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <unordered_set>
#include <utility>
#include <vector>

#include <boost/log/trivial.hpp>

#include "ClipperUtils.hpp"
#include "Layer.hpp"
#include "Print.hpp"
#include "CanonicalTierPlanner.hpp"
#include "ContactColumnTracker.hpp"
#include "ContactField.hpp"

namespace Slic3r {
namespace LayerInterlocking {
namespace {

constexpr double LAYER_MATCH_OVERLAP = 0.75;
constexpr double MIN_FEATURE_MM      = 0.40;

struct Body
{
    PrintObject           *object { nullptr };
    int                    region_index { -1 };
    Point                  shift;
    BoundingBox            bbox;
    MaterialClassification material;
};

bool bbox_overlaps(const BoundingBox &a, const BoundingBox &b)
{
    if (! a.defined || ! b.defined)
        return false;
    return a.min.x() <= b.max.x() && b.min.x() <= a.max.x() &&
           a.min.y() <= b.max.y() && b.min.y() <= a.max.y();
}

std::string to_upper_ascii(std::string s)
{
    for (char &c : s)
        c = char(std::toupper(static_cast<unsigned char>(c)));
    return s;
}

void classify_body_material(const Print &print, Body &body)
{
    const PrintRegionConfig &rc = body.object->printing_region(body.region_index).config();
    const int ext_1based = std::max(1, rc.wall_filament.value);
    const size_t ext_idx = size_t(ext_1based - 1);
    const PrintConfig &pc = print.config();

    const bool is_sup = (ext_idx < pc.filament_is_support.size() && pc.filament_is_support.get_at(ext_idx));
    const bool is_sol = (ext_idx < pc.filament_soluble.size() && pc.filament_soluble.get_at(ext_idx));
    const std::string ftype = (ext_idx < pc.filament_type.size()) ? pc.filament_type.get_at(ext_idx) : std::string();
    body.material = classify_filament_material(ftype, is_sup, is_sol);
}

bool materials_compatible(const Body &a, const Body &b)
{
    return material_families_compatible(a.material, b.material);
}

size_t body_layer_count(const Body &body) { return body.object->layer_count(); }

Layer *body_layer(const Body &body, size_t layer_index)
{
    return body.object->get_layer(int(layer_index));
}

bool body_has_layer_region(const Body &body, const Layer &layer)
{
    return body.region_index >= 0 && body.region_index < int(layer.regions().size());
}

ExPolygons body_slices(const Body &body, const Layer &layer)
{
    ExPolygons slices;
    if (! body_has_layer_region(body, layer))
        return slices;
    slices = layer.get_region(body.region_index)->raw_slices;
    translate(slices, body.shift);
    return slices;
}

coord_t region_flow_width(const Layer &layer, const Body &body, FlowRole role)
{
    double mm = MIN_FEATURE_MM;
    if (body_has_layer_region(body, layer)) {
        try {
            const double width = layer.get_region(body.region_index)->flow(role).width();
            if (width > 0.)
                mm = width;
        } catch (const std::exception &) {
        }
    }
    return coord_t(scale_(mm));
}

coord_t region_inner_pass_erode(const Layer &layer, const Body &body)
{
    if (! body_has_layer_region(body, layer))
        return coord_t(scale_(0.50));
    try {
        const LayerRegion       *lr         = layer.get_region(body.region_index);
        const PrintRegionConfig &rc         = lr->region().config();
        const Flow               ext_flow   = lr->flow(frExternalPerimeter);
        const Flow               inner_flow = lr->flow(frPerimeter);
        const coord_t            ext_sp     = ext_flow.scaled_spacing();
        const coord_t            inner_sp   = inner_flow.scaled_spacing();
        if (rc.wall_loops.value <= 1)
            return std::max<coord_t>(coord_t(scale_(0.20)), ext_sp / 2);
        const coord_t ext_sp2 = (rc.precise_outer_wall.value && rc.wall_sequence.value == WallSequence::InnerOuter) ?
            scaled<coord_t>(0.5f * (ext_flow.width() + inner_flow.width())) :
            scaled<coord_t>(0.5f * (ext_flow.spacing() + inner_flow.spacing()));
        const coord_t min_sp = coord_t(double(inner_sp) * (1.0 - INSET_OVERLAP_TOLERANCE));
        return std::max<coord_t>(coord_t(scale_(0.35)), ext_sp2 + min_sp / 2);
    } catch (const std::exception &) {
        return coord_t(scale_(0.50));
    }
}

int body_shell_layers(const Body &body, const Layer &layer, bool top)
{
    if (! body_has_layer_region(body, layer))
        return 1;
    const PrintRegionConfig &config = layer.get_region(body.region_index)->region().config();
    int layers = top ? config.top_shell_layers.value : config.bottom_shell_layers.value;
    const double thickness = top ? config.top_shell_thickness.value : config.bottom_shell_thickness.value;
    if (thickness > 0. && layer.height > 0.)
        layers = std::max(layers, int(std::ceil(thickness / layer.height - EPSILON)));
    return std::max(layers, 0);
}

std::vector<std::pair<size_t, size_t>> match_layers(const PrintObject &a, const PrintObject &b)
{
    std::vector<std::pair<size_t, size_t>> matched;
    size_t i = 0, j = 0;
    while (i < a.layer_count() && j < b.layer_count()) {
        const Layer &la         = *a.get_layer(int(i));
        const Layer &lb         = *b.get_layer(int(j));
        const double min_height = std::min(la.height, lb.height);
        const double overlap    = std::min(la.print_z, lb.print_z) - std::max(la.bottom_z(), lb.bottom_z());
        if (min_height > 0. && overlap >= LAYER_MATCH_OVERLAP * min_height &&
            std::abs(la.height - lb.height) <= 0.25 * min_height) {
            matched.emplace_back(i, j);
            ++i;
            ++j;
        } else if (la.print_z < lb.print_z) {
            ++i;
        } else {
            ++j;
        }
    }
    return matched;
}

void capture_base_lslices(Layer &layer)
{
    LayerInterlockingDelta &delta = layer.layer_interlocking;
    if (! delta.base_lslices.empty() || ! delta.partitions.empty() ||
        ! delta.additions.empty() || ! delta.removals.empty())
        return;
    ExPolygons reconstructed;
    if (layer.regions().size() == 1) {
        reconstructed = layer.regions().front()->raw_slices;
    } else {
        Polygons polygons;
        for (const LayerRegion *region : layer.regions())
            polygons_append(polygons, to_polygons(region->raw_slices));
        reconstructed = union_safety_offset_ex(polygons);
    }
    ExPolygons difference = diff_ex(layer.lslices, reconstructed);
    expolygons_append(difference, diff_ex(reconstructed, layer.lslices));
    const double eps = double(scale_(0.01));
    if (area(difference) > eps * eps)
        delta.base_lslices = layer.lslices;
}

void append_expolygons_union(ExPolygons &dst, ExPolygons src)
{
    if (src.empty())
        return;
    if (dst.empty())
        dst = std::move(src);
    else {
        expolygons_append(dst, std::move(src));
        dst = union_ex(dst);
    }
}

using BodyLayerKey = std::pair<size_t, size_t>; // (body_idx, layer_idx)

struct PairContactRecord
{
    BodyLayerKey a_key;
    BodyLayerKey b_key;
    ExPolygons   raw_contact;
    coord_t      eff_distance { 0 };
};

struct ColumnShiftRequest
{
    size_t              body_a_idx { 0 };
    size_t              body_b_idx { 0 };
    size_t              layer_a { 0 };
    size_t              layer_b { 0 };
    ColumnLayerNode     node;
    PairParticipantMeta meta_a;
    PairParticipantMeta meta_b;
    ExPolygons          m_z;
};

struct WorldSliceContext
{
    std::vector<BodyLayerKey>       nodes;
    std::map<BodyLayerKey, size_t>  node_pos;
    std::vector<PairContactRecord>  pair_contacts;
    std::vector<ColumnShiftRequest> shift_requests;
};

size_t ensure_node(WorldSliceContext &ctx, const BodyLayerKey &key)
{
    auto it = ctx.node_pos.find(key);
    if (it != ctx.node_pos.end())
        return it->second;
    const size_t idx = ctx.nodes.size();
    ctx.nodes.push_back(key);
    ctx.node_pos[key] = idx;
    return idx;
}

} // namespace

MaterialClassification classify_filament_material(const std::string &filament_type,
                                                  bool               is_support,
                                                  bool               is_soluble)
{
    MaterialClassification mc;
    mc.is_support_material = is_support || is_soluble;
    const std::string ftype = to_upper_ascii(filament_type);

    if (ftype.find("SUPPORT") != std::string::npos ||
        ftype.find("PVA") != std::string::npos ||
        ftype.find("BVOH") != std::string::npos ||
        ftype.find("HIPS") != std::string::npos) {
        mc.is_support_material = true;
        mc.family              = "SUPPORT";
        return mc;
    }
    if (ftype.find("TPU") != std::string::npos ||
        ftype.find("TPE") != std::string::npos ||
        ftype.find("FLEX") != std::string::npos) {
        mc.is_elastomer = true;
        mc.family       = "ELASTOMER";
        return mc;
    }
    mc.family = ftype.empty() ? "UNKNOWN" : ftype;
    return mc;
}

bool material_families_compatible(const MaterialClassification &a,
                                  const MaterialClassification &b)
{
    if (a.is_support_material || b.is_support_material)
        return false;
    if (a.family == "UNKNOWN" || b.family == "UNKNOWN")
        return true;
    if (a.is_elastomer != b.is_elastomer)
        return false;
    return a.family == b.family;
}

bool apply(Print &print, const std::function<void()> &throw_if_canceled)
{
    const PrintConfig &config = print.config();
    if (! config.layer_interlocking_enable.value)
        return false;

    if (config.print_sequence.value == PrintSequence::ByObject) {
        BOOST_LOG_TRIVIAL(warning) << "Layer interlocking: skipped, objects are printed sequentially.";
        return false;
    }
    if (config.spiral_mode.value) {
        BOOST_LOG_TRIVIAL(warning) << "Layer interlocking: skipped in spiral vase mode.";
        return false;
    }

    PlannerSettings settings;
    settings.distance          = coord_t(scale_(std::max(0., config.layer_interlocking_distance.value)));
    settings.extension         = coord_t(scale_(std::max(0., config.layer_interlocking_extension.value)));
    settings.layers_per_side   = std::max(1, config.layer_interlocking_layer_count.value);
    settings.weld_boost        = config.layer_interlocking_weld_boost.value;
    if (settings.extension <= 0) {
        BOOST_LOG_TRIVIAL(warning) << "Layer interlocking: extension length must be positive, skipped.";
        return false;
    }

    std::vector<Body> bodies;
    for (PrintObject *object : print.objects_mutable()) {
        if (object->config().interlocking_beam.value) {
            BOOST_LOG_TRIVIAL(warning) << "Layer interlocking: object " << object->model_object()->name
                                       << " uses beam interlocking, skipped.";
            continue;
        }
        if (object->instances().size() != 1) {
            BOOST_LOG_TRIVIAL(warning) << "Layer interlocking: object " << object->model_object()->name
                                       << " has " << object->instances().size()
                                       << " instances; only single-instance objects are supported, skipped.";
            continue;
        }
        if (object->layer_count() == 0)
            continue;

        const Point shift = object->instances().front().shift_without_plate_offset();
        BoundingBox bbox  = object->bounding_box();
        bbox.translate(shift);
        bbox.offset(coordf_t(settings.distance));

        const size_t region_count = std::min<size_t>(
            object->num_printing_regions(),
            object->layer_count() > 0 ? object->get_layer(0)->regions().size() : 0);
        for (size_t region_index = 0; region_index < region_count; ++region_index) {
            if (! object->printing_region(region_index).config().layer_interlocking_participate.value)
                continue;
            Body body;
            body.object       = object;
            body.region_index = int(region_index);
            body.shift        = shift;
            body.bbox         = bbox;
            classify_body_material(print, body);
            if (body.material.is_support_material) {
                BOOST_LOG_TRIVIAL(info) << "Layer interlocking: skipping support-material region "
                                        << region_index << " of " << object->model_object()->name;
                continue;
            }
            bodies.push_back(std::move(body));
        }
    }
    if (bodies.size() < 2)
        return false;

    std::sort(bodies.begin(), bodies.end(), [](const Body &lhs, const Body &rhs) {
        const size_t lhs_id = lhs.object->model_object()->id().id;
        const size_t rhs_id = rhs.object->model_object()->id().id;
        return lhs_id != rhs_id ? lhs_id < rhs_id : lhs.region_index < rhs.region_index;
    });

    // Reset any prior overlay cleanly so re-planning is idempotent.
    for (PrintObject *object : print.objects_mutable()) {
        for (Layer *layer : object->layers())
            if (! layer->layer_interlocking.empty())
                layer->reset_layer_interlocking_overlay();
    }

    const auto t_start = std::chrono::steady_clock::now();
    const coord_t detect_distance  = std::max<coord_t>(settings.distance, coord_t(SCALED_EPSILON));
    const coord_t contact_distance = std::max<coord_t>(settings.distance, coord_t(scale_(0.04)));

    // Bucket all active contacting pairs & smooth column shifts by canonical Z key (in tenths of um).
    // Same-object pairs share exact `print_z`; cross-object matched pairs share a common Z bucket.
    std::map<long long, WorldSliceContext> z_buckets;
    auto z_bucket_key = [](double print_z_mm) -> long long {
        return std::llround(print_z_mm * 20.0); // 0.05 mm bins cleanly group matched layers
    };

    size_t pair_count    = 0;
    size_t total_columns = 0;
    size_t shift_count   = 0;

    for (size_t first = 0; first + 1 < bodies.size(); ++first) {
        for (size_t second = first + 1; second < bodies.size(); ++second) {
            const Body &body_a = bodies[first];
            const Body &body_b = bodies[second];
            if (! materials_compatible(body_a, body_b))
                continue;

            const bool same_object = (body_a.object == body_b.object);
            if (! same_object && ! bbox_overlaps(body_a.bbox, body_b.bbox))
                continue;

            const InfillPattern pat_a = body_a.object->printing_region(body_a.region_index).config().sparse_infill_pattern.value;
            const InfillPattern pat_b = body_b.object->printing_region(body_b.region_index).config().sparse_infill_pattern.value;
            if (pat_a != pat_b) {
                BOOST_LOG_TRIVIAL(warning) << "Layer interlocking: proceeding with different sparse_infill_pattern ("
                                           << body_a.object->model_object()->name << " vs "
                                           << body_b.object->model_object()->name
                                           << "); co-linear sparse infill alignment may be reduced.";
            }

            std::vector<std::pair<size_t, size_t>> matched;
            if (same_object) {
                matched.reserve(body_layer_count(body_a));
                for (size_t layer_index = 0; layer_index < body_layer_count(body_a); ++layer_index)
                    matched.emplace_back(layer_index, layer_index);
            } else {
                matched = match_layers(*body_a.object, *body_b.object);
            }
            if (matched.empty())
                continue;

            const size_t n_matched = matched.size();
            std::vector<ExPolygons> slices_a_all(n_matched), slices_b_all(n_matched), u_closed_all(n_matched);
            std::vector<PairLayerField> fields(n_matched);
            std::vector<std::vector<ContactSliceSample>> samples_per_layer(n_matched);

            auto clip_with_bbox = [](const ExPolygons &src, const BoundingBox &win_bb, const ExPolygons &win) -> ExPolygons {
                if (src.empty() || win.empty() || ! win_bb.defined)
                    return {};
                ExPolygons sub;
                for (const ExPolygon &ex : src)
                    if (get_extents(ex).overlap(win_bb))
                        sub.push_back(ex);
                return sub.empty() ? ExPolygons{} : intersection_ex(sub, win);
            };

            bool any_contact = false;
            BoundingBox pair_contact_bb;
            for (size_t m_idx = 0; m_idx < n_matched; ++m_idx) {
                throw_if_canceled();
                const Layer &la = *body_layer(body_a, matched[m_idx].first);
                const Layer &lb = *body_layer(body_b, matched[m_idx].second);
                slices_a_all[m_idx] = body_slices(body_a, la);
                slices_b_all[m_idx] = body_slices(body_b, lb);
                if (slices_a_all[m_idx].empty() || slices_b_all[m_idx].empty())
                    continue;
                const BoundingBox bb_a = get_extents(slices_a_all[m_idx]);
                const BoundingBox bb_b = get_extents(slices_b_all[m_idx]);
                if (! bbox_overlaps(bb_a.inflated(coordf_t(detect_distance)), bb_b))
                    continue;

                fields[m_idx] = build_pair_layer_field(slices_a_all[m_idx], slices_b_all[m_idx], contact_distance);
                if (! fields[m_idx].valid)
                    continue;
                // Keep full closed union for adjacent layers' M_Z visibility check even if this layer's
                // contact zones fail inner-wall connectivity.
                u_closed_all[m_idx] = fields[m_idx].u_closed;

                const coord_t outer_half_w = std::max(
                    region_flow_width(la, body_a, frExternalPerimeter),
                    region_flow_width(lb, body_b, frExternalPerimeter)) / 2;
                const coord_t inner_pass_erode = std::max(
                    region_inner_pass_erode(la, body_a),
                    region_inner_pass_erode(lb, body_b));
                ExPolygons connected_zones;
                connected_zones.reserve(fields[m_idx].raw_contact.size());
                for (const ExPolygon &zone : fields[m_idx].raw_contact) {
                    if (contact_zone_connects_inner_walls(
                            slices_a_all[m_idx], slices_b_all[m_idx], fields[m_idx].u_closed,
                            zone, outer_half_w, inner_pass_erode))
                        connected_zones.push_back(zone);
                }
                if (connected_zones.empty()) {
                    fields[m_idx].raw_contact.clear();
                    fields[m_idx].valid = false;
                    continue;
                }
                fields[m_idx].raw_contact  = std::move(connected_zones);
                fields[m_idx].contact_bbox = get_extents(fields[m_idx].raw_contact);
                pair_contact_bb.merge(fields[m_idx].contact_bbox);
                any_contact                = true;

                for (const ExPolygon &zone : fields[m_idx].raw_contact) {
                    ContactSliceSample sample;
                    sample.match_idx = m_idx;
                    sample.layer_a   = matched[m_idx].first;
                    sample.layer_b   = matched[m_idx].second;
                    sample.metrics   = measure_contact_zone(
                        slices_a_all[m_idx], slices_b_all[m_idx], fields[m_idx].u_closed, zone, 6.0);
                    samples_per_layer[m_idx].emplace_back(std::move(sample));
                }
            }
            if (! any_contact)
                continue;

            BoundingBox pair_win_bb = pair_contact_bb;
            if (pair_win_bb.defined)
                pair_win_bb.offset(coordf_t(std::max(contact_distance, settings.extension) + coord_t(scale_(2.5))));
            ExPolygons pair_win_ex;
            if (pair_win_bb.defined) {
                Polygon p;
                p.points = {
                    Point(pair_win_bb.min.x(), pair_win_bb.min.y()),
                    Point(pair_win_bb.max.x(), pair_win_bb.min.y()),
                    Point(pair_win_bb.max.x(), pair_win_bb.max.y()),
                    Point(pair_win_bb.min.x(), pair_win_bb.max.y())
                };
                pair_win_ex.emplace_back(std::move(p));
            }
            std::vector<bool>       raw_near_computed(n_matched, false);
            std::vector<ExPolygons> raw_near_cache(n_matched);
            auto get_raw_near = [&](size_t idx) -> const ExPolygons& {
                if (! raw_near_computed[idx]) {
                    raw_near_computed[idx] = true;
                    if (! pair_win_ex.empty()) {
                        ExPolygons a_loc = clip_with_bbox(slices_a_all[idx], pair_win_bb, pair_win_ex);
                        ExPolygons b_loc = clip_with_bbox(slices_b_all[idx], pair_win_bb, pair_win_ex);
                        if (! b_loc.empty())
                            expolygons_append(a_loc, std::move(b_loc));
                        if (! a_loc.empty())
                            raw_near_cache[idx] = union_ex(a_loc);
                    }
                }
                return raw_near_cache[idx];
            };
            auto local_raw_union = [&](size_t idx, const BoundingBox &win_bb, const ExPolygons &win) -> ExPolygons {
                if (idx >= n_matched || win.empty())
                    return {};
                return clip_with_bbox(get_raw_near(idx), win_bb, win);
            };
            auto local_pair_union = [&](size_t idx, const BoundingBox &win_bb, const ExPolygons &win) -> ExPolygons {
                if (idx >= n_matched || win.empty())
                    return {};
                if (! u_closed_all[idx].empty())
                    return clip_with_bbox(u_closed_all[idx], win_bb, win);
                return clip_with_bbox(get_raw_near(idx), win_bb, win);
            };

            ++pair_count;
            std::vector<ContactColumn> columns = track_and_regularize_columns(samples_per_layer, contact_distance);
            total_columns += columns.size();

            // Cache 1-layer visible skin Z-protection mask M_Z and slope guard per matched layer.
            std::vector<bool>       mz_computed(n_matched, false);
            std::vector<ExPolygons> mz_cache(n_matched);
            std::vector<bool>       slope_computed(n_matched, false);
            std::vector<ExPolygons> slope_guard_cache(n_matched);

            const bool has_one_wall_top =
                body_a.object->printing_region(body_a.region_index).config().only_one_wall_top.value ||
                body_b.object->printing_region(body_b.region_index).config().only_one_wall_top.value;

            for (const ContactColumn &col : columns) {
                const bool    zero_gap_col    = (col.median_gap_mm <= 0.03);
                const double  max_node_gap_mm = zero_gap_col ? 0.05 : (col.median_gap_mm + 0.20);
                const coord_t col_eff_dist    = contact_distance;

                std::unordered_set<size_t> active_m_idxs;
                active_m_idxs.reserve(col.nodes.size());
                for (const ColumnLayerNode &node : col.nodes) {
                    if (node.local_gap_mm <= max_node_gap_mm)
                        active_m_idxs.insert(node.match_idx);
                }

                for (const ColumnLayerNode &node : col.nodes) {
                    throw_if_canceled();
                    if (node.local_gap_mm > max_node_gap_mm)
                        continue;

                    const size_t m_idx = node.match_idx;
                    const Layer &la    = *body_layer(body_a, node.layer_a);
                    const Layer &lb    = *body_layer(body_b, node.layer_b);

                    // V3.5.1 Per-zone exposed top/bottom skin detection:
                    // Check adjacent layers using active closed unions when contiguous (preserving
                    // interior STL facet bridges), and raw silhouettes with a tight 0.02 mm pad
                    // when the adjacent layer has an air gap or terminates.
                    const ExPolygons  zone_win     = offset_ex(node.zone, float(col_eff_dist + coord_t(scale_(0.80))));
                    const BoundingBox zone_win_bb  = get_extents(zone_win);
                    const bool has_active_below    = (m_idx > 0) && (active_m_idxs.count(m_idx - 1) > 0);
                    const bool has_active_above    = (m_idx + 1 < n_matched) && (active_m_idxs.count(m_idx + 1) > 0);
                    const ExPolygons u_below_chk   = (m_idx > 0) ?
                        (has_active_below ? local_pair_union(m_idx - 1, zone_win_bb, zone_win) : local_raw_union(m_idx - 1, zone_win_bb, zone_win)) :
                        ExPolygons{};
                    const ExPolygons u_above_chk   = (m_idx + 1 < n_matched) ?
                        (has_active_above ? local_pair_union(m_idx + 1, zone_win_bb, zone_win) : local_raw_union(m_idx + 1, zone_win_bb, zone_win)) :
                        ExPolygons{};
                    const coord_t pad_below        = has_active_below ? coord_t(scale_(0.10)) : coord_t(scale_(0.02));
                    const coord_t pad_above        = has_active_above ? coord_t(scale_(0.10)) : coord_t(scale_(0.02));
                    const double  zone_area        = area(node.zone);
                    const double  exp_ratio_bot    = has_active_below ? 0.35 : 0.12;
                    const double  exp_ratio_top    = has_active_above ? 0.35 : 0.12;
                    const bool    zone_exposed_bot = u_below_chk.empty() ||
                        (zone_area > 0.0 && area(diff_ex(ExPolygons { node.zone }, offset_ex(u_below_chk, float(pad_below)))) >= exp_ratio_bot * zone_area);
                    const bool    zone_exposed_top = u_above_chk.empty() ||
                        (zone_area > 0.0 && area(diff_ex(ExPolygons { node.zone }, offset_ex(u_above_chk, float(pad_above)))) >= exp_ratio_top * zone_area);

                    if (zone_exposed_bot || zone_exposed_top) {
                        if (zero_gap_col)
                            continue;
                        const long long zb = z_bucket_key(0.5 * (la.print_z + lb.print_z));
                        WorldSliceContext &ctx = z_buckets[zb];
                        const BodyLayerKey ka(first, node.layer_a);
                        const BodyLayerKey kb(second, node.layer_b);
                        ensure_node(ctx, ka);
                        ensure_node(ctx, kb);
                        ctx.pair_contacts.push_back(PairContactRecord { ka, kb, ExPolygons { node.zone }, col_eff_dist });
                        continue;
                    }

                    const long long zb = z_bucket_key(0.5 * (la.print_z + lb.print_z));
                    WorldSliceContext &ctx = z_buckets[zb];
                    const BodyLayerKey ka(first, node.layer_a);
                    const BodyLayerKey kb(second, node.layer_b);
                    ensure_node(ctx, ka);
                    ensure_node(ctx, kb);
                    ctx.pair_contacts.push_back(PairContactRecord { ka, kb, ExPolygons { node.zone }, col_eff_dist });

                    if (! mz_computed[m_idx]) {
                        mz_computed[m_idx] = true;
                        // Protect ONLY the outermost 1 visible top/bottom surface layer so
                        // sub-surface solid shell layers interlock cleanly across the seam.
                        const int top_k = std::min(1, std::max(body_shell_layers(body_a, la, true),
                                                               body_shell_layers(body_b, lb, true)));
                        const int bot_k = std::min(1, std::max(body_shell_layers(body_a, la, false),
                                                               body_shell_layers(body_b, lb, false)));
                        const coord_t win_pad = settings.extension + coord_t(scale_(2.0));
                        mz_cache[m_idx] = compute_local_z_safe_mask(
                            m_idx, u_closed_all, fields[m_idx].contact_bbox, top_k, bot_k, win_pad);
                    }

                    PairParticipantMeta meta_a;
                    meta_a.body_idx         = first;
                    meta_a.region_index     = body_a.region_index;
                    meta_a.outer_line_width = region_flow_width(la, body_a, frExternalPerimeter);
                    meta_a.inner_line_width = region_flow_width(la, body_a, frPerimeter);
                    meta_a.inner_pass_erode = region_inner_pass_erode(la, body_a);

                    PairParticipantMeta meta_b;
                    meta_b.body_idx         = second;
                    meta_b.region_index     = body_b.region_index;
                    meta_b.outer_line_width = region_flow_width(lb, body_b, frExternalPerimeter);
                    meta_b.inner_line_width = region_flow_width(lb, body_b, frPerimeter);
                    meta_b.inner_pass_erode = region_inner_pass_erode(lb, body_b);

                    if (! mz_cache[m_idx].empty() && node.seam_span_mm >= 1.0) {
                        if (! slope_computed[m_idx]) {
                            slope_computed[m_idx] = true;
                            // V3.5 Slope-aware XY skin guard: computed once per layer around contact_bbox.
                            // Only triggers on sloped/curved exterior steps where adjacent layers shift horizontally;
                            // zero effect on vertical walls.
                            BoundingBox zwin_bb = fields[m_idx].contact_bbox;
                            zwin_bb.offset(coordf_t(settings.extension + coord_t(scale_(2.0))));
                            Polygon zwin_poly;
                            zwin_poly.points = {
                                Point(zwin_bb.min.x(), zwin_bb.min.y()),
                                Point(zwin_bb.max.x(), zwin_bb.min.y()),
                                Point(zwin_bb.max.x(), zwin_bb.max.y()),
                                Point(zwin_bb.min.x(), zwin_bb.max.y())
                            };
                            const ExPolygons zwin_ex { ExPolygon(std::move(zwin_poly)) };
                            const ExPolygons u_cur_loc  = local_pair_union(m_idx, zwin_bb, zwin_ex);
                            const ExPolygons u_prev_loc = (m_idx > 0) ? local_pair_union(m_idx - 1, zwin_bb, zwin_ex) : ExPolygons{};
                            const ExPolygons u_next_loc = (m_idx + 1 < n_matched) ? local_pair_union(m_idx + 1, zwin_bb, zwin_ex) : ExPolygons{};
                            if (! u_cur_loc.empty() && ! u_prev_loc.empty() && ! u_next_loc.empty()) {
                                const coord_t outer_w = std::max(meta_a.outer_line_width, meta_b.outer_line_width);
                                const coord_t inner_w = std::max(meta_a.inner_line_width, meta_b.inner_line_width);
                                // Wall 0 (locked to base_domains) already covers [0, outer_w] from ∂u_cur.
                                // Only guard shallow slopes (< ~30° from horizontal) where the exposed shelf
                                // penetrates deeper than Wall 0 and would expose Wall 1 or Top surface to air.
                                const ExPolygons u_inner_cur = offset_ex(u_cur_loc, -float(0.85 * double(outer_w)));
                                if (! u_inner_cur.empty()) {
                                    const ExPolygons top_inner_exp = opening_ex(diff_ex(u_inner_cur, u_next_loc), float(scale_(0.04)));
                                    const ExPolygons bot_inner_exp = opening_ex(diff_ex(u_inner_cur, u_prev_loc), float(scale_(0.04)));
                                    ExPolygons guard;
                                    if (! bot_inner_exp.empty())
                                        expolygons_append(guard, offset_ex(bot_inner_exp, float(0.5 * double(inner_w) + scale_(0.12))));
                                    if (! top_inner_exp.empty()) {
                                        const float r_top = has_one_wall_top ?
                                            float(double(inner_w) + scale_(0.18)) :
                                            float(0.5 * double(inner_w) + scale_(0.12));
                                        expolygons_append(guard, offset_ex(top_inner_exp, r_top));
                                    }
                                    if (! guard.empty())
                                        slope_guard_cache[m_idx] = union_ex(guard);
                                }
                            }
                        }

                        ExPolygons effective_mz = slope_guard_cache[m_idx].empty() ?
                            mz_cache[m_idx] : diff_ex(mz_cache[m_idx], slope_guard_cache[m_idx]);

                        if (! effective_mz.empty()) {
                            ColumnShiftRequest req;
                            req.body_a_idx = first;
                            req.body_b_idx = second;
                            req.layer_a    = node.layer_a;
                            req.layer_b    = node.layer_b;
                            req.node       = node;
                            req.meta_a     = meta_a;
                            req.meta_b     = meta_b;
                            req.m_z        = std::move(effective_mz);
                            ctx.shift_requests.emplace_back(std::move(req));
                        }
                    }
                }
            }
        }
    }

    if (z_buckets.empty())
        return false;

    const auto t_stage1 = std::chrono::steady_clock::now();
    BOOST_LOG_TRIVIAL(info) << "Layer interlocking V3 Stage 1 finished in "
                            << std::chrono::duration<double>(t_stage1 - t_start).count()
                            << "s (pairs=" << pair_count << ", cols=" << total_columns << ").";

    // Stage 2: Per Z-bucket Connected Silhouette Cluster Partitioning & Single-Pass Apply.
    size_t cluster_total = 0;

    for (auto &z_entry : z_buckets) {
        throw_if_canceled();
        const WorldSliceContext &ctx = z_entry.second;
        const size_t N = ctx.nodes.size();
        if (N < 2 || ctx.pair_contacts.empty())
            continue;

        // Union-Find connected components across compatible touching bodies on this Z slice.
        std::vector<size_t> parent(N);
        std::iota(parent.begin(), parent.end(), 0);
        auto find_root = [&parent](size_t x) {
            while (parent[x] != x) {
                parent[x] = parent[parent[x]];
                x         = parent[x];
            }
            return x;
        };
        auto unite = [&find_root, &parent](size_t a, size_t b) {
            a = find_root(a);
            b = find_root(b);
            if (a != b) {
                if (b < a)
                    std::swap(a, b);
                parent[b] = a;
            }
        };

        for (const PairContactRecord &rec : ctx.pair_contacts) {
            auto ia = ctx.node_pos.find(rec.a_key);
            auto ib = ctx.node_pos.find(rec.b_key);
            if (ia != ctx.node_pos.end() && ib != ctx.node_pos.end())
                unite(ia->second, ib->second);
        }

        std::map<size_t, std::vector<size_t>> comp_nodes;
        for (size_t i = 0; i < N; ++i)
            comp_nodes[find_root(i)].push_back(i);

        int local_cluster_id = 0;
        for (const auto &comp_kv : comp_nodes) {
            const std::vector<size_t> &m_indices = comp_kv.second;
            const size_t K = m_indices.size();
            if (K < 2)
                continue;

            const size_t comp_root = comp_kv.first;
            std::map<size_t, size_t> global_to_local;
            for (size_t m = 0; m < K; ++m)
                global_to_local[m_indices[m]] = m;

            ExPolygons cluster_contacts;
            coord_t    cluster_eff_dist = coord_t(scale_(0.04));
            for (const PairContactRecord &rec : ctx.pair_contacts) {
                const size_t ga = ctx.node_pos.at(rec.a_key);
                if (find_root(ga) == comp_root) {
                    expolygons_append(cluster_contacts, rec.raw_contact);
                    if (rec.eff_distance > cluster_eff_dist)
                        cluster_eff_dist = rec.eff_distance;
                }
            }
            if (cluster_contacts.empty())
                continue;
            cluster_contacts              = union_ex(cluster_contacts);
            cluster_eff_dist              = std::min(cluster_eff_dist, contact_distance);
            const BoundingBox contacts_bb = get_extents(cluster_contacts);
            const ExPolygons contact_reach = offset_ex(cluster_contacts, float(cluster_eff_dist));

            // Split each member's raw slices into contacting islands vs untouched non_contact_slices.
            std::vector<ExPolygons> member_contact(K);
            std::vector<ExPolygons> member_non_contact(K);
            std::vector<coord_t>    member_w0(K, coord_t(scale_(MIN_FEATURE_MM)));
            std::vector<coord_t>    member_w1(K, coord_t(scale_(MIN_FEATURE_MM)));

            for (size_t m = 0; m < K; ++m) {
                const BodyLayerKey &key = ctx.nodes[m_indices[m]];
                const Body         &b   = bodies[key.first];
                const Layer        &l   = *body_layer(b, key.second);
                member_w0[m]            = region_flow_width(l, b, frExternalPerimeter);
                member_w1[m]            = region_flow_width(l, b, frPerimeter);

                ExPolygons all_m = body_slices(b, l);
                for (ExPolygon &island : all_m) {
                    const BoundingBox ibb = get_extents(island).inflated(coordf_t(contact_distance));
                    if (bbox_overlaps(ibb, contacts_bb) && ! intersection_ex(island, contact_reach).empty())
                        member_contact[m].emplace_back(std::move(island));
                    else
                        member_non_contact[m].emplace_back(std::move(island));
                }
            }

            // Build closed cluster silhouette U_C in world coordinates with pinch-guarded bridging.
            ExPolygons u_closed = build_safe_closed_union(member_contact, cluster_contacts, cluster_eff_dist);
            if (u_closed.empty())
                continue;

            // Exact mutually disjoint base partition {D_m^(0)} summing to U_C.
            std::vector<ExPolygons> base_domains    = compute_disjoint_base_partition(member_contact, u_closed, cluster_eff_dist);

            // V3.3: On exposed top or bottom exterior layers ONLY, each region prints its full closed
            // outer wall along the exact gap-free CAD seam (`base_domains[m]`), giving clean visual seams
            // with zero vertical-turnaround interference and negligible overall stiffness change.
            const ExPolygons seam_win = offset_ex(cluster_contacts, float(scale_(1.0)));
            ExPolygons       u_below, u_above;
            for (size_t m = 0; m < K; ++m) {
                const BodyLayerKey &key  = ctx.nodes[m_indices[m]];
                const Body         &b    = bodies[key.first];
                const size_t        lidx = key.second;
                if (lidx > 0) {
                    if (const Layer *prev_l = body_layer(b, lidx - 1)) {
                        ExPolygons sl = body_slices(b, *prev_l);
                        if (! sl.empty())
                            expolygons_append(u_below, intersection_ex(sl, seam_win));
                    }
                }
                if (lidx + 1 < body_layer_count(b)) {
                    if (const Layer *next_l = body_layer(b, lidx + 1)) {
                        ExPolygons sl = body_slices(b, *next_l);
                        if (! sl.empty())
                            expolygons_append(u_above, intersection_ex(sl, seam_win));
                    }
                }
            }
            if (! u_below.empty())
                u_below = union_ex(u_below);
            if (! u_above.empty())
                u_above = union_ex(u_above);
            const double contact_area = area(cluster_contacts);
            const bool exposed_bot = u_below.empty() ||
                area(diff_ex(cluster_contacts, offset_ex(u_below, float(scale_(0.25))))) >= 0.50 * contact_area;
            const bool exposed_top = u_above.empty() ||
                area(diff_ex(cluster_contacts, offset_ex(u_above, float(scale_(0.25))))) >= 0.50 * contact_area;
            const bool is_top_or_bot_skin = (contact_area > 0.0) && (exposed_bot || exposed_top);

            if (is_top_or_bot_skin) {
                const ExPolygons skin_corridor = intersection_ex(offset_ex(cluster_contacts, float(scale_(0.80))), u_closed);
                for (size_t m = 0; m < K; ++m) {
                    const BodyLayerKey &key   = ctx.nodes[m_indices[m]];
                    const Body         &b     = bodies[key.first];
                    Layer              &layer = *body_layer(b, key.second);
                    const Point         inv_shift(-b.shift.x(), -b.shift.y());

                    capture_base_lslices(layer);

                    ExPolygons full_skin = member_non_contact[m];
                    expolygons_append(full_skin, base_domains[m]);
                    if (! full_skin.empty())
                        full_skin = union_ex(full_skin);
                    translate(full_skin, inv_shift);

                    LayerInterlockingDelta::SilhouettePartition part;
                    part.region_index       = b.region_index;
                    part.cluster_id         = local_cluster_id;
                    part.non_contact_slices = std::move(full_skin);
                    layer.layer_interlocking.partitions.emplace_back(std::move(part));

                    if (! skin_corridor.empty()) {
                        ExPolygons corr_loc = skin_corridor;
                        translate(corr_loc, inv_shift);
                        append_expolygons_union(layer.layer_interlocking.corridor, std::move(corr_loc));
                    }
                }
                ++local_cluster_id;
                ++cluster_total;
                continue;
            }

            std::vector<ExPolygons> shifted_domains = base_domains;

            // Multi-party junction conflict mask J_{ijk} when >= 3 bodies meet on this slice.
            ExPolygons junction_conflict;
            if (K >= 3) {
                std::vector<BoundingBox> m_bbs(K);
                for (size_t m = 0; m < K; ++m)
                    m_bbs[m] = get_extents(member_contact[m]).inflated(coordf_t(contact_distance));
                const float j_inflate = float(contact_distance);
                for (size_t i = 0; i + 2 < K; ++i) {
                    for (size_t j = i + 1; j + 1 < K; ++j) {
                        if (! bbox_overlaps(m_bbs[i], m_bbs[j]))
                            continue;
                        ExPolygons ij = intersection_ex(offset_ex(member_contact[i], j_inflate), offset_ex(member_contact[j], j_inflate));
                        if (ij.empty())
                            continue;
                        for (size_t k = j + 1; k < K; ++k) {
                            if (! bbox_overlaps(m_bbs[i], m_bbs[k]) || ! bbox_overlaps(m_bbs[j], m_bbs[k]))
                                continue;
                            ExPolygons ijk = intersection_ex(ij, offset_ex(member_contact[k], j_inflate));
                            if (! ijk.empty())
                                expolygons_append(junction_conflict, offset_ex(ijk, float(scale_(0.80))));
                        }
                    }
                }
                if (! junction_conflict.empty())
                    junction_conflict = union_ex(junction_conflict);
            }

            // Apply smooth column shifts directly on gap-free base_domains so no CAD moat is trapped.
            ExPolygons claimed_transfers;
            for (const ColumnShiftRequest &req : ctx.shift_requests) {
                const BodyLayerKey ka(req.body_a_idx, req.layer_a);
                const BodyLayerKey kb(req.body_b_idx, req.layer_b);
                auto it_ga = ctx.node_pos.find(ka);
                auto it_gb = ctx.node_pos.find(kb);
                if (it_ga == ctx.node_pos.end() || it_gb == ctx.node_pos.end())
                    continue;
                if (find_root(it_ga->second) != comp_root)
                    continue;

                const size_t ma = global_to_local.at(it_ga->second);
                const size_t mb = global_to_local.at(it_gb->second);

                CandidateShiftTransfer tr = plan_column_shift(
                    base_domains[ma], base_domains[mb],
                    u_closed, req.m_z,
                    req.node, req.meta_a, req.meta_b, settings);
                if (tr.transfer_core.empty())
                    continue;

                const size_t owner_m = tr.a_owns ? ma : mb;
                const size_t recv_m  = tr.a_owns ? mb : ma;
                const coord_t min_w  = std::max(member_w0[owner_m], member_w0[recv_m]);

                ExPolygons T = std::move(tr.transfer_core);
                if (! junction_conflict.empty() && ! T.empty())
                    T = diff_ex(T, junction_conflict);
                if (! claimed_transfers.empty() && ! T.empty())
                    T = diff_ex(T, claimed_transfers);
                if (! T.empty())
                    T = intersection_ex(T, shifted_domains[recv_m]);
                T = filter_rooted_transfer_pieces(std::move(T), shifted_domains[owner_m], min_w);
                if (T.empty() || area(T) < double(min_w) * double(min_w))
                    continue;

                shifted_domains[recv_m]  = diff_ex(shifted_domains[recv_m], T);
                shifted_domains[owner_m] = union_ex(shifted_domains[owner_m], T);
                append_expolygons_union(claimed_transfers, T);

                // Post-transfer moat absorber: absorb any sub-0.44mm thin sliver of recv_m
                // trapped near the contact zone and touching owner_m directly into owner_m.
                ExPolygons seam_nb = T;
                seam_nb.push_back(req.node.zone);
                seam_nb            = union_ex(seam_nb);
                ExPolygons near_recv = intersection_ex(shifted_domains[recv_m], offset_ex(seam_nb, float(scale_(0.40))));
                if (! near_recv.empty()) {
                    ExPolygons slivers = diff_ex(near_recv, opening_ex(shifted_domains[recv_m], float(scale_(0.22))));
                    if (! slivers.empty()) {
                        const ExPolygons owner_touch = offset_ex(shifted_domains[owner_m], float(scale_(0.05)));
                        ExPolygons       absorb;
                        for (ExPolygon &sliver : slivers) {
                            if (! intersection_ex(sliver, owner_touch).empty() &&
                                area(sliver) < double(scale_(2.0)) * double(scale_(2.0)))
                                absorb.emplace_back(std::move(sliver));
                        }
                        if (! absorb.empty()) {
                            absorb                   = union_ex(absorb);
                            shifted_domains[recv_m]  = diff_ex(shifted_domains[recv_m], absorb);
                            shifted_domains[owner_m] = union_ex(shifted_domains[owner_m], absorb);
                            append_expolygons_union(claimed_transfers, std::move(absorb));
                        }
                    }
                }
                ++shift_count;
            }

            const BoundingBox cluster_world_bb = get_extents(u_closed);
            const ExPolygons  corridor_cover   = claimed_transfers.empty() ?
                intersection_ex(offset_ex(cluster_contacts, float(scale_(0.80))), u_closed) :
                intersection_ex(offset_ex(union_ex(claimed_transfers, cluster_contacts), float(scale_(0.80))), u_closed);
            const double u_area_s2             = area(u_closed);

            for (size_t m = 0; m < K; ++m) {
                const BodyLayerKey &key   = ctx.nodes[m_indices[m]];
                const Body         &b     = bodies[key.first];
                Layer              &layer = *body_layer(b, key.second);
                const Point         inv_shift(-b.shift.x(), -b.shift.y());

                capture_base_lslices(layer);

                const ExPolygons other_base    = diff_ex(u_closed, base_domains[m]);
                const ExPolygons other_shifted = diff_ex(u_closed, shifted_domains[m]);

                ExPolygons base_seam = other_base.empty() ? ExPolygons{} :
                    intersection_ex(offset_ex(base_domains[m], float(scale_(0.08))), offset_ex(other_base, float(scale_(0.08))));
                ExPolygons shifted_seam = other_shifted.empty() ? ExPolygons{} :
                    intersection_ex(offset_ex(shifted_domains[m], float(scale_(0.08))), offset_ex(other_shifted, float(scale_(0.08))));

                LayerInterlockingDelta::SilhouettePartition part;
                part.region_index           = b.region_index;
                part.cluster_id             = local_cluster_id;
                part.combined_silhouette    = u_closed;
                part.non_contact_slices     = member_non_contact[m];
                part.outer_clip_domain      = base_domains[m];
                part.inner_clip_domain      = shifted_domains[m];
                part.fill_domain            = shifted_domains[m];
                part.base_seam_line         = base_seam;
                part.shifted_seam_line      = shifted_seam;
                part.shared_infill_bbox     = cluster_world_bb;
                part.has_shared_infill_bbox = cluster_world_bb.defined;
                part.combined_area_scaled2  = u_area_s2;

                translate(part.combined_silhouette, inv_shift);
                translate(part.non_contact_slices, inv_shift);
                translate(part.outer_clip_domain, inv_shift);
                translate(part.inner_clip_domain, inv_shift);
                translate(part.fill_domain, inv_shift);
                translate(part.base_seam_line, inv_shift);
                translate(part.shifted_seam_line, inv_shift);
                if (part.has_shared_infill_bbox)
                    part.shared_infill_bbox.translate(inv_shift);

                layer.layer_interlocking.partitions.emplace_back(std::move(part));

                if (! corridor_cover.empty()) {
                    ExPolygons corr_loc = corridor_cover;
                    translate(corr_loc, inv_shift);
                    append_expolygons_union(layer.layer_interlocking.corridor, std::move(corr_loc));
                }

                if (settings.weld_boost) {
                    ExPolygons weld_loc;
                    if (! base_seam.empty()) {
                        coord_t max_w0 = coord_t(scale_(MIN_FEATURE_MM));
                        for (coord_t w : member_w0)
                            max_w0 = std::max(max_w0, w);
                        const ExPolygons interior_mask = offset_ex(u_closed, -float(max_w0 + coord_t(scale_(0.04))));
                        if (! interior_mask.empty()) {
                            ExPolygons base_weld = intersection_ex(offset_ex(base_seam, float(scale_(0.85))), interior_mask);
                            if (! base_weld.empty())
                                expolygons_append(weld_loc, std::move(base_weld));
                        }
                    }
                    if (! shifted_seam.empty())
                        expolygons_append(weld_loc, offset_ex(shifted_seam, float(scale_(1.00))));
                    if (! claimed_transfers.empty())
                        expolygons_append(weld_loc, offset_ex(claimed_transfers, float(scale_(0.40))));
                    if (! weld_loc.empty()) {
                        weld_loc = intersection_ex(union_ex(weld_loc), u_closed);
                        if (! weld_loc.empty()) {
                            translate(weld_loc, inv_shift);
                            append_expolygons_union(layer.layer_interlocking.interface_weld_zones, std::move(weld_loc));
                        }
                    }
                }
            }

            ++local_cluster_id;
            ++cluster_total;
        }
    }

    if (cluster_total == 0)
        return false;

    size_t layer_count = 0;
    for (PrintObject *object : print.objects_mutable()) {
        for (Layer *layer : object->layers()) {
            if (layer->layer_interlocking.has_geometry()) {
                layer->apply_layer_interlocking_overlay();
                ++layer_count;
            } else if (! layer->layer_interlocking.empty()) {
                layer->cache_interlocking_coverage();
            }
        }
    }

    const auto t_end = std::chrono::steady_clock::now();
    BOOST_LOG_TRIVIAL(info) << "Layer interlocking V3: " << cluster_total << " silhouette clusters, "
                            << shift_count << " shifted nodes across " << layer_count << " layers, "
                            << pair_count << " region pairs, " << total_columns << " 3D columns; Stage 2+overlay in "
                            << std::chrono::duration<double>(t_end - t_stage1).count() << "s.";
    return true;
}

} // namespace LayerInterlocking
} // namespace Slic3r
