#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <vector>

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Feature/LayerInterlocking/CanonicalTierPlanner.hpp"
#include "libslic3r/Feature/LayerInterlocking/ContactColumnTracker.hpp"
#include "libslic3r/Feature/LayerInterlocking/ContactField.hpp"
#include "libslic3r/Geometry.hpp"

using namespace Slic3r;
using namespace Slic3r::LayerInterlocking;

namespace {

ExPolygon make_box_ex(double x0, double y0, double x1, double y1)
{
    Polygon poly;
    poly.points = {
        Point(scale_(x0), scale_(y0)),
        Point(scale_(x1), scale_(y0)),
        Point(scale_(x1), scale_(y1)),
        Point(scale_(x0), scale_(y1))
    };
    return ExPolygon(std::move(poly));
}

} // namespace

TEST_CASE("ContactField builds exact disjoint base partition and 1-layer Z skin mask", "[LayerInterlocking][V3]")
{
    const ExPolygons a { make_box_ex(0.0, 0.0, 10.0, 12.0) };
    const ExPolygons b { make_box_ex(10.4, 0.0, 20.4, 12.0) };

    const PairLayerField field = build_pair_layer_field(a, b, scale_(0.5));
    REQUIRE(field.valid);
    REQUIRE(! field.raw_contact.empty());

    const std::vector<ExPolygons> base = compute_disjoint_base_partition({ a, b }, field.u_closed, scale_(0.5));
    REQUIRE(base.size() == 2);
    REQUIRE(! base[0].empty());
    REQUIRE(! base[1].empty());
    REQUIRE(intersection_ex(base[0], base[1]).empty());

    const ExPolygons reconstructed = union_ex(base[0], base[1]);
    REQUIRE(diff_ex(field.u_closed, reconstructed).empty());
    REQUIRE(diff_ex(reconstructed, field.u_closed).empty());

    // 1-layer Z-skin protection leaves layer 0 empty and unlocks layer 1+.
    std::vector<ExPolygons> unions(5, field.u_closed);
    REQUIRE(compute_local_z_safe_mask(0, unions, field.contact_bbox, 1, 1, scale_(2.0)).empty());
    REQUIRE(! compute_local_z_safe_mask(1, unions, field.contact_bbox, 1, 1, scale_(2.0)).empty());
    REQUIRE(! compute_local_z_safe_mask(3, unions, field.contact_bbox, 1, 1, scale_(2.0)).empty());
    REQUIRE(compute_local_z_safe_mask(4, unions, field.contact_bbox, 1, 1, scale_(2.0)).empty());
}

TEST_CASE("ContactColumnTracker smooths metrics, suppresses tier chatter, and preserves phase across 1-layer gap", "[LayerInterlocking][V3]")
{
    std::vector<std::vector<ContactSliceSample>> layers(8);
    for (size_t idx = 0; idx < 8; ++idx) {
        if (idx == 4)
            continue;
        ContactSliceSample s;
        s.match_idx = idx;
        s.layer_a   = idx;
        s.layer_b   = idx;
        s.metrics.zone               = make_box_ex(9.8, 0.0, 10.2, 4.0);
        s.metrics.center             = Point(scale_(10.0), scale_(2.0));
        const double ang             = (idx % 2 == 0) ? 0.0 : 0.25;
        s.metrics.normal_a_to_b      = Vec2d(std::cos(ang), std::sin(ang));
        s.metrics.tangent            = Vec2d(-std::sin(ang), std::cos(ang));
        s.metrics.depth_a_mm         = 3.4;
        s.metrics.depth_b_mm         = 3.4;
        s.metrics.total_thickness_mm = (idx == 3) ? 2.75 : 3.4;
        s.metrics.seam_span_mm       = 3.5;
        layers[idx].push_back(s);
    }

    const std::vector<ContactColumn> cols = track_and_regularize_columns(layers, scale_(0.5));
    REQUIRE(cols.size() == 1);
    const ContactColumn &col = cols.front();
    REQUIRE(col.nodes.size() == 7);
    REQUIRE(col.z_start == 0);
    REQUIRE(col.z_end == 7);

    bool found_idx5 = false;
    for (size_t i = 0; i < col.nodes.size(); ++i) {
        REQUIRE(col.nodes[i].tier == InterlockingTier::Tier3AMediumNarrow);
        if (col.nodes[i].match_idx == 5) {
            REQUIRE(col.nodes[i].phase == 5);
            found_idx5 = true;
        }
        if (i > 0) {
            const double dot = std::clamp(col.nodes[i].normal_a_to_b.dot(col.nodes[i - 1].normal_a_to_b), -1.0, 1.0);
            const double deg = std::acos(dot) * 180.0 / M_PI;
            REQUIRE(deg < 5.0);
        }
    }
    REQUIRE(found_idx5);
}

TEST_CASE("CanonicalTierPlanner V3 creates smooth rounded transfers and protects thin receivers", "[LayerInterlocking][V3]")
{
    PlannerSettings settings;
    settings.distance          = scale_(0.5);
    settings.extension         = scale_(2.5);
    settings.layers_per_side   = 1;
    settings.preserve_softness = true;
    settings.narrow_cadence    = 4;
    settings.weld_boost        = true;

    PairParticipantMeta meta_a { 0, 0, scale_(0.42), scale_(0.45) };
    PairParticipantMeta meta_b { 1, 1, scale_(0.42), scale_(0.45) };

    // Wide blocks: smooth rounded shift spans full m_z height while Wall 0 is preserved via base_domains.
    {
        const ExPolygons a { make_box_ex(0.0, 0.0, 13.5, 26.0) };
        const ExPolygons b { make_box_ex(13.5, 0.0, 27.0, 26.0) };
        const PairLayerField field = build_pair_layer_field(a, b, settings.distance);
        ColumnLayerNode node;
        node.zone         = field.raw_contact.front();
        node.center       = Point(scale_(13.5), scale_(13.0));
        node.depth_a_mm   = 13.5;
        node.depth_b_mm   = 13.5;
        node.seam_span_mm = 26.0;
        node.phase        = 2; // A owns B

        const CandidateShiftTransfer tr = plan_column_shift(a, b, field.u_closed, field.u_closed, node, meta_a, meta_b, settings);
        REQUIRE(tr.a_owns);
        REQUIRE(! tr.transfer_core.empty());
        const BoundingBox tbb = get_extents(tr.transfer_core);
        REQUIRE(unscale<double>(tbb.max.x()) > 15.70);
    }

    // Asymmetric thin (1.2 mm) vs thick (12.0 mm): thin extends into thick; thick never cuts into <1.6 mm thin.
    {
        const ExPolygons thin_a  { make_box_ex(0.0, 5.0, 10.0, 6.2) };
        const ExPolygons thick_b { make_box_ex(10.0, 0.0, 22.0, 12.0) };
        const PairLayerField field = build_pair_layer_field(thin_a, thick_b, settings.distance);
        ColumnLayerNode node;
        node.zone         = field.raw_contact.front();
        node.center       = Point(scale_(10.0), scale_(5.6));
        node.depth_a_mm   = 1.2;
        node.depth_b_mm   = 12.0;
        node.seam_span_mm = 1.2;

        node.phase = 0; // Thin owns thick
        const CandidateShiftTransfer tr0 = plan_column_shift(thin_a, thick_b, field.u_closed, field.u_closed, node, meta_a, meta_b, settings);
        REQUIRE(tr0.a_owns);
        REQUIRE(! tr0.transfer_core.empty());

        node.phase = 1; // Thick attempts to own <1.6 mm thin -> Z-Cap (empty transfer)
        const CandidateShiftTransfer tr1 = plan_column_shift(thin_a, thick_b, field.u_closed, field.u_closed, node, meta_a, meta_b, settings);
        REQUIRE(! tr1.a_owns);
        REQUIRE(tr1.transfer_core.empty());
    }
}
