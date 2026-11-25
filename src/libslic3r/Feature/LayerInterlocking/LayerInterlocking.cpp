// Contact-face layer interlocking: plate-level stage behind the "layer_interlocking_*" options.
//
// The stage works on the pristine per-layer slices of the participating printing regions (the
// smallest bodies of an object, i.e. its parts/volumes) and stores its result as a small overlay on
// each Layer (see LayerInterlockingDelta). The overlay is re-applied on top of
// LayerRegion::raw_slices whenever the untyped slices are restored, so walls and infill both see it
// while the pristine slices stay available for the next planning run.
//
// A participant is one printing region, so separate objects as well as the parts of a single object
// are covered. Each region may opt out individually.

#include "LayerInterlocking.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <memory>
#include <sstream>
#include <utility>
#include <vector>

#include <boost/log/trivial.hpp>

#include "ClipperUtils.hpp"
#include "Layer.hpp"
#include "Print.hpp"

namespace Slic3r {
namespace LayerInterlocking {
namespace {

// Smallest tongue feature that is still printable, in mm. Used when the local extrusion width is unknown.
constexpr double MIN_FEATURE_MM = 0.4;
// Two layers take part in a contact only when their Z ranges match at least this well.
constexpr double LAYER_MATCH_OVERLAP = 0.75;

struct Settings
{
    coord_t distance { 0 };
    coord_t extension { 0 };
    int     layers_per_side { 1 };
};

// One printing region (part) of one PrintObject.
struct Body
{
    PrintObject *object { nullptr };
    // Index into Layer::regions() and PrintObject::printing_region().
    int          region_index { -1 };
    // Plate position of the object's single instance.
    Point        shift;
    // Plate bounding box of the whole object, already inflated by the contact distance.
    BoundingBox  bbox;
};

// Local frame of one contact band: its dominant direction (axis) and the extents of the band along
// the axis (t) and its normal (n).
struct ZoneFrame
{
    Vec2d  center { 0., 0. };
    Vec2d  axis { 1., 0. };
    double t_min { 0. };
    double t_max { 0. };
    double n_min { 0. };
    double n_max { 0. };
};

bool bbox_overlaps(const BoundingBox &a, const BoundingBox &b)
{
    if (! a.defined || ! b.defined)
        return false;
    return a.min.x() <= b.max.x() && b.min.x() <= a.max.x() &&
           a.min.y() <= b.max.y() && b.min.y() <= a.max.y();
}

// Number of layers and the layer accessor of the object the body belongs to.
size_t body_layer_count(const Body &body) { return body.object->layer_count(); }

Layer *body_layer(const Body &body, size_t layer_index)
{
    return body.object->get_layer(int(layer_index));
}

bool body_has_layer_region(const Body &body, const Layer &layer)
{
    return body.region_index >= 0 && body.region_index < int(layer.regions().size());
}

// Pristine slices of the region on this layer, in plate coordinates.
ExPolygons body_slices(const Body &body, const Layer &layer)
{
    ExPolygons slices;
    if (! body_has_layer_region(body, layer))
        return slices;
    slices = layer.get_region(body.region_index)->raw_slices;
    translate(slices, body.shift);
    return slices;
}

// Wall thickness of one region: the outer wall plus the inner walls. The thicker of the regions
// involved decides how much of the contact band is kept free at its ends and how far the tongue
// stays away from every free surface.
coord_t region_wall_protection(const Layer &layer, const Body &body)
{
    if (! body_has_layer_region(body, layer))
        return 0;
    const LayerRegion *region = layer.get_region(body.region_index);
    const int loops = region->region().config().wall_loops.value;
    if (loops <= 0)
        return 0;
    try {
        const double outer = region->flow(frExternalPerimeter).width();
        const double inner = region->flow(frPerimeter).width();
        double       width = 0.;
        if (outer > 0.)
            width = outer;
        if (loops > 1 && inner > 0.)
            width += double(loops - 1) * inner;
        if (width > 0.)
            return coord_t(scale_(width));
    } catch (const std::exception &) {
    }
    return 0;
}

// Sparse infill density (percent) of one region. A wide tongue with no sparse infill configured
// would be empty, so it falls back to the solid tenon.
double region_sparse_density(const Layer &layer, const Body &body)
{
    if (! body_has_layer_region(body, layer))
        return 0.;
    return double(layer.get_region(body.region_index)->region().config().sparse_infill_density.value);
}

// Width of one printed line of this region, used as the smallest printable tongue feature.
coord_t region_min_width(const Layer &layer, const Body &body)
{
    double mm = 0.;
    if (body_has_layer_region(body, layer)) {
        try {
            const double width = layer.get_region(body.region_index)->flow(frExternalPerimeter).width();
            if (width > 0.)
                mm = width;
        } catch (const std::exception &) {
        }
    }
    if (mm <= 0.)
        mm = MIN_FEATURE_MM;
    return coord_t(scale_(mm));
}

// Number of solid shell layers of one body, honouring both the layer count and the minimum
// thickness. The top and bottom outer surfaces must keep printing exactly as without this feature.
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

bool body_in_shell_layers(const Body &body, const Layer &layer, size_t layer_index)
{
    const int bottom = body_shell_layers(body, layer, false);
    const int top    = body_shell_layers(body, layer, true);
    const size_t count = body_layer_count(body);
    if (bottom > 0 && layer_index < size_t(bottom))
        return true;
    if (top > 0 && layer_index + size_t(top) >= count)
        return true;
    return false;
}

// Principal direction and extents of a contact band.
bool zone_frame(const ExPolygon &zone, ZoneFrame &frame)
{
    double sum_x = 0., sum_y = 0.;
    size_t count = 0;
    auto accumulate = [&sum_x, &sum_y, &count](const Polygon &polygon) {
        for (const Point &point : polygon.points) {
            sum_x += double(point.x());
            sum_y += double(point.y());
            ++count;
        }
    };
    accumulate(zone.contour);
    for (const Polygon &hole : zone.holes)
        accumulate(hole);
    if (count < 3)
        return false;

    const double cx = sum_x / double(count);
    const double cy = sum_y / double(count);
    double cxx = 0., cxy = 0., cyy = 0.;
    auto accumulate_covariance = [&cx, &cy, &cxx, &cxy, &cyy](const Polygon &polygon) {
        for (const Point &point : polygon.points) {
            const double dx = double(point.x()) - cx;
            const double dy = double(point.y()) - cy;
            cxx += dx * dx;
            cxy += dx * dy;
            cyy += dy * dy;
        }
    };
    accumulate_covariance(zone.contour);
    for (const Polygon &hole : zone.holes)
        accumulate_covariance(hole);

    const double angle = 0.5 * std::atan2(2. * cxy, cxx - cyy);
    frame.center      = Vec2d(cx, cy);
    frame.axis        = Vec2d(std::cos(angle), std::sin(angle));
    const Vec2d normal(-frame.axis.y(), frame.axis.x());

    frame.t_min = frame.n_min = std::numeric_limits<double>::max();
    frame.t_max = frame.n_max = -std::numeric_limits<double>::max();
    auto project = [&frame, &normal](const Polygon &polygon) {
        for (const Point &point : polygon.points) {
            const double dx = double(point.x()) - frame.center.x();
            const double dy = double(point.y()) - frame.center.y();
            const double t = dx * frame.axis.x() + dy * frame.axis.y();
            const double n = dx * normal.x() + dy * normal.y();
            frame.t_min = std::min(frame.t_min, t);
            frame.t_max = std::max(frame.t_max, t);
            frame.n_min = std::min(frame.n_min, n);
            frame.n_max = std::max(frame.n_max, n);
        }
    };
    project(zone.contour);
    for (const Polygon &hole : zone.holes)
        project(hole);
    return frame.t_max > frame.t_min;
}

// Rectangle around the trimmed contact interval, used to keep the tongue inside the contact band.
Polygon make_slab(const ZoneFrame &frame, double t0, double t1, double n0, double n1)
{
    const Vec2d normal(-frame.axis.y(), frame.axis.x());
    auto point = [&frame, &normal](double t, double n) {
        const Vec2d p = frame.center + frame.axis * t + normal * n;
        return Point(coord_t(std::llround(p.x())), coord_t(std::llround(p.y())));
    };
    Polygon slab;
    slab.points.reserve(4);
    slab.points.emplace_back(point(t0, n0));
    slab.points.emplace_back(point(t1, n0));
    slab.points.emplace_back(point(t1, n1));
    slab.points.emplace_back(point(t0, n1));
    return slab;
}

// Center and principal direction of the polygons (same construction as zone_frame()).
bool frame_of(const ExPolygons &polys, ZoneFrame &frame)
{
    double sum_x = 0., sum_y = 0.;
    size_t count = 0;
    for (const ExPolygon &poly : polys) {
        auto accumulate = [&sum_x, &sum_y, &count](const Polygon &polygon) {
            for (const Point &point : polygon.points) {
                sum_x += double(point.x());
                sum_y += double(point.y());
                ++count;
            }
        };
        accumulate(poly.contour);
        for (const Polygon &hole : poly.holes)
            accumulate(hole);
    }
    if (count < 3)
        return false;

    const double cx = sum_x / double(count);
    const double cy = sum_y / double(count);
    double cxx = 0., cxy = 0., cyy = 0.;
    for (const ExPolygon &poly : polys) {
        auto accumulate_covariance = [&cx, &cy, &cxx, &cxy, &cyy](const Polygon &polygon) {
            for (const Point &point : polygon.points) {
                const double dx = double(point.x()) - cx;
                const double dy = double(point.y()) - cy;
                cxx += dx * dx;
                cxy += dx * dy;
                cyy += dy * dy;
            }
        };
        accumulate_covariance(poly.contour);
        for (const Polygon &hole : poly.holes)
            accumulate_covariance(hole);
    }
    const double angle = 0.5 * std::atan2(2. * cxy, cxx - cyy);
    frame.center = Vec2d(cx, cy);
    frame.axis   = Vec2d(std::cos(angle), std::sin(angle));
    return true;
}

// Extent of the polygons along the axis of a contact frame.
bool frame_extent(const ExPolygons &polys, const ZoneFrame &frame, double &t_min, double &t_max)
{
    t_min = std::numeric_limits<double>::max();
    t_max = std::numeric_limits<double>::lowest();
    bool any = false;
    auto project = [&frame, &t_min, &t_max, &any](const Polygon &polygon) {
        for (const Point &point : polygon.points) {
            const double dx = double(point.x()) - frame.center.x();
            const double dy = double(point.y()) - frame.center.y();
            const double t  = dx * frame.axis.x() + dy * frame.axis.y();
            t_min = std::min(t_min, t);
            t_max = std::max(t_max, t);
            any   = true;
        }
    };
    for (const ExPolygon &poly : polys) {
        project(poly.contour);
        for (const Polygon &hole : poly.holes)
            project(hole);
    }
    return any && t_max > t_min;
}

// Result of one contact band: `core` is the material taken from the receiver, `addition` is the
// same region grown by a tiny rim inside the owner so that the union with the owner's slice is
// robust (the rim is owner material already, so the union of both bodies does not change).
struct Tongue
{
    ExPolygons core;
    ExPolygons addition;
    // Walls that must be clipped away so the tongue is not enclosed by its own perimeters.
    // The owner side stays empty for a narrow tongue; the receiver cut is always opened up.
    ExPolygons owner_wall_gap;
    ExPolygons receiver_wall_gap;
    // Fill added back over the freed band so the infill is continuous across the contact.
    ExPolygons owner_fill;
    ExPolygons receiver_fill;
    // Contact width along the band after trimming one wall thickness per side (scaled units).
    double     width { 0. };
    // True when the usable (trimmed) contact width allows treating the tongue as a wide,
    // load-spreading connection instead of a narrow tenon.
    bool       wide { false };
};

// Tongue of the owner that reaches into the receiver across one contact band.
//
// The tongue only ever takes material from the receiver's own solid. Filling the air gap between
// the bodies would raise the joined silhouette on the interlocked layers and leave it grooved on
// the others, which shows up as a bulge and as a staggered outer surface. Gapped contacts are
// therefore not bridged; the tongue is rooted on the owner by a rim that lies inside the owner.
//
// `safe_union` is the union of both bodies eroded by one wall thickness. Keeping the tongue inside
// it guarantees that no free surface of the joined bodies is cut or covered: the visible outline is
// identical on interlocked and untouched layers.
bool make_tongue(const ExPolygons &owner, const ExPolygons &receiver, const ExPolygon &zone,
                 const ExPolygons &safe_union, const Settings &settings, coord_t protection,
                 coord_t min_width, Tongue &result)
{
    ZoneFrame frame;
    if (! zone_frame(zone, frame))
        return false;

    // Wide contact: the tongue is as wide as the overlapping face minus one wall thickness per side,
    // which keeps it off the free surfaces. Narrow contact (a thin strip): trim much less so the
    // bond uses the whole overlap width.
    const double raw_width = frame.t_max - frame.t_min;
    const bool   wide      = (raw_width - 2. * double(protection)) >= 4. * double(protection);
    const double lateral_trim = wide ? double(protection) : 0.25 * double(protection);
    if (raw_width - 2. * lateral_trim < double(min_width))
        return false;
    const double t0 = frame.t_min + lateral_trim;
    const double t1 = frame.t_max - lateral_trim;
    if (t1 <= t0)
        return false;

    const coord_t extension = wide ? settings.extension :
        std::max<coord_t>(settings.extension, coord_t(1.5 * double(protection)));
    const double  margin = double(extension) + double(min_width);
    ExPolygons    slab { ExPolygon(make_slab(frame, t0, t1, frame.n_min - margin, frame.n_max + margin)) };

    ExPolygons core;
    if (wide) {
        // The tongue stays inside the receiver's solid and one wall away from every free surface:
        // the union of the two bodies is unchanged and the outline is identical.
        ExPolygons candidate = intersection_ex(offset_ex(owner, float(extension)), slab);
        if (candidate.empty())
            return false;
        core = intersection_ex(candidate, receiver);
        if (core.empty())
            return false;
        if (! safe_union.empty())
            core = intersection_ex(core, safe_union);
        if (core.empty())
            return false;
        // A receiver that is thinner than two wall thicknesses has no room for such a tongue.
        if (protection > 0 && offset_ex(receiver, -float(protection)).empty())
            return false;
    } else {
        // Narrow contact. The owner's outer and inner walls continue straight through the seam into
        // the receiver's interior for `extension`, over the height of the contact face; on the next
        // layer the receiver extends into the owner instead. The receiver's walls are cut back
        // around the tongue and run along it, so the bond is wall against wall over the whole
        // tongue instead of the single wall pair of a plain butt joint.
        //
        // Only interior material changes hands. The receiver keeps the rim of its outer wall along
        // every free edge, so the outer wall loops of both bodies keep exactly their original paths
        // on the visible surface. The rim along the seam itself is handed over as well; otherwise
        // that wall would separate the tongue from the owner's body.
        ExPolygons interior = offset_ex(receiver, -float(min_width));
        if (interior.empty())
            return false;
        // The real contact face: where both bodies meet, inside the joined silhouette far enough
        // to exclude the free edges at both ends of the face. Normally the receiver keeps both of
        // its walls along those edges (`safe_union` is one wall thickness inside the silhouette).
        // On a face too short for that the receiver keeps only its outer wall and the tongue is
        // reduced to its own outer walls. The tongue follows the direction of the real face, which
        // on a short contact can differ from the principal direction of the whole contact zone.
        const float      contact_tol = float(scale_(0.2));
        const ExPolygons near_both   = intersection_ex(offset_ex(owner, contact_tol), offset_ex(receiver, contact_tol));
        const ExPolygons vicinity    = offset_ex(zone, float(min_width));
        // Height of the face along its own direction; the extent across the face is only the
        // tolerance band of the contact and carries no information.
        auto measure = [&near_both, &vicinity, &min_width, &frame](const ExPolygons &inside, ExPolygons &face_core,
                                                                   ZoneFrame &face_frame, double &face_t0, double &face_t1,
                                                                   double &face_n0, double &face_n1) {
            ExPolygons candidate = intersection_ex(intersection_ex(near_both, inside), vicinity);
            if (! frame_of(candidate, face_frame))
                return false;
            // A short face is nearly square, so its principal direction is unreliable; the face
            // runs along the contact zone.
            if (std::abs(face_frame.axis.dot(frame.axis)) < 0.7071)
                face_frame.axis = frame.axis;
            ZoneFrame normal_frame = face_frame;
            normal_frame.axis      = Vec2d(-face_frame.axis.y(), face_frame.axis.x());
            if (! frame_extent(candidate, face_frame, face_t0, face_t1) ||
                ! frame_extent(candidate, normal_frame, face_n0, face_n1) ||
                face_t1 - face_t0 < double(min_width))
                return false;
            face_core = std::move(candidate);
            return true;
        };
        ExPolygons face_core;
        ZoneFrame  face_frame;
        double     face_t0 = 0., face_t1 = 0., face_n0 = 0., face_n1 = 0.;
        if (! measure(safe_union, face_core, face_frame, face_t0, face_t1, face_n0, face_n1) &&
            ! measure(offset_ex(union_ex(owner, receiver), -float(min_width)),
                      face_core, face_frame, face_t0, face_t1, face_n0, face_n1))
            return false;
        const ExPolygons face_slab { ExPolygon(make_slab(face_frame, face_t0, face_t1,
                                                         face_n0 - margin, face_n1 + margin)) };
        // The receiver's wall along the seam, over the height of the face only.
        ExPolygons seam_rim = intersection_ex(receiver, offset_ex(face_core, float(min_width) + float(SCALED_EPSILON)));
        seam_rim             = intersection_ex(seam_rim, face_slab);
        const ExPolygons allowed = union_ex(interior, seam_rim);
        core = intersection_ex(allowed, offset_ex(zone, float(extension)));
        core = intersection_ex(core, face_slab);
        if (core.empty())
            return false;
    }

    // Drop sub-line-width slivers at the tapering ends of the band instead of printing wedges.
    core = opening_ex(core, float(std::max<coord_t>(1, min_width / 2)));
    if (core.empty())
        return false;

    // Keep only the pieces that are still rooted on the owner: a piece that the opening cut loose
    // would be printed as an island floating in the gap. The owner's slices are merged with the same
    // tolerance, so a rooted piece really connects to the owner.
    const ExPolygons owner_near = offset_ex(owner, float(std::max<coord_t>(1, scale_(INTERLOCKING_ROOT_TOLERANCE))));
    ExPolygons     attached;
    attached.reserve(core.size());
    for (ExPolygon &piece : core)
        if (! intersection_ex(piece, owner_near).empty())
            attached.emplace_back(std::move(piece));
    core = std::move(attached);
    if (core.empty())
        return false;

    const double min_area = wide ?
        double(min_width) * double(std::max<coord_t>(min_width, extension / 2)) :
        double(min_width) * double(std::max<coord_t>(min_width, protection));
    if (area(core) < min_area)
        return false;

    // A small rim inside the owner guarantees that the tongue and the owner's slice merge into one
    // island. It lies inside the owner's original solid, therefore it does not change the union.
    ExPolygons rim = intersection_ex(offset_ex(core, float(std::max<coord_t>(1, min_width / 2))), owner);
    result.core = std::move(core);
    if (rim.empty())
        result.addition = result.core;
    else
        result.addition = union_ex(result.core, rim);

    result.width = raw_width - 2. * lateral_trim;
    result.wide  = wide;

    // Wide tongue: the walls around the tongue are opened up on both sides and the freed band is
    // filled so the two bodies' infill is continuous. A narrow tongue is the opposite: both its own
    // walls and the receiver's cut wall stay in place, so the walls themselves are stacked against
    // each other on every layer and carry the bond instead of a few sparse infill lines.
    const double clip_radius = double(protection) + 0.5 * double(min_width);
    if (result.wide && clip_radius > 0.) {
        ExPolygons band = offset_ex(result.core, float(clip_radius));
        // Never reach the free surfaces: the outer wall must stay exactly in place.
        if (! safe_union.empty())
            band = intersection_ex(band, safe_union);
        // Keep a short folded wall segment at both ends of the contact band, close to the outer
        // surface / seam, so the outer wall keeps its bond to the tongue.
        ExPolygons fold {
            ExPolygon(make_slab(frame, t0 - 2. * double(protection), t0 + double(protection),
                                frame.n_min - margin, frame.n_max + margin)),
            ExPolygon(make_slab(frame, t1 - double(protection), t1 + 2. * double(protection),
                                frame.n_min - margin, frame.n_max + margin)) };
        fold = intersection_ex(fold, band);
        ExPolygons gap = fold.empty() ? band : diff_ex(band, fold);
        result.owner_wall_gap    = gap;
        result.receiver_wall_gap = gap;
        // Extend the fills into the freed band. The core itself is added as well, because the wall
        // generator no longer leaves any infill room inside the tongue.
        ExPolygons owner_band    = intersection_ex(gap, owner);
        ExPolygons receiver_band = diff_ex(intersection_ex(gap, receiver), result.core);
        result.owner_fill    = owner_band.empty() ? result.core : union_ex(result.core, owner_band);
        result.receiver_fill = std::move(receiver_band);
    }
    return true;
}

// Remember the pristine lslices of a layer that is modified for the first time, when they cannot be
// reconstructed from the region raw slices (elephant foot compensation stores uncompensated slices).
void capture_base_lslices(Layer &layer)
{
    LayerInterlockingDelta &delta = layer.layer_interlocking;
    if (! delta.base_lslices.empty() || ! delta.additions.empty() || ! delta.removals.empty())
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
    const double epsilon_length = double(scale_(0.01));
    if (area(difference) > epsilon_length * epsilon_length)
        delta.base_lslices = layer.lslices;
}

void add_tongue(Layer &owner_layer, int owner_region, ExPolygons tongue, ExPolygons core,
                ExPolygons wall_gap, ExPolygons fill_band, bool wide)
{
    capture_base_lslices(owner_layer);
    LayerInterlockingDelta::Addition addition;
    addition.region_index = owner_region;
    addition.polygons     = std::move(tongue);
    addition.core         = std::move(core);
    addition.wall_gap     = std::move(wall_gap);
    addition.fill_band    = std::move(fill_band);
    addition.wide         = wide;
    owner_layer.layer_interlocking.additions.emplace_back(std::move(addition));
}

void add_removal(Layer &receiver_layer, int receiver_region, ExPolygons removal,
                 ExPolygons wall_gap, ExPolygons fill_band, bool wide)
{
    capture_base_lslices(receiver_layer);
    LayerInterlockingDelta::Removal entry;
    entry.region_index = receiver_region;
    entry.polygons     = std::move(removal);
    entry.wall_gap     = std::move(wall_gap);
    entry.fill_band    = std::move(fill_band);
    entry.wide         = wide;
    receiver_layer.layer_interlocking.removals.emplace_back(std::move(entry));
}

// Pristine slices of a body with the overlay that other contact faces have already written on this
// layer: what earlier faces handed to it is added, what they took from it is gone. A body that is
// touched by several others therefore keeps a single owner per spot; a face that is planned later
// works with what is left instead of with slices that have already been handed out.
ExPolygons body_slices_now(const Body &body, const Layer &layer, ExPolygons &&pristine)
{
    if (! layer.layer_interlocking.has_geometry())
        return std::move(pristine);

    ExPolygons added, removed;
    for (const LayerInterlockingDelta::Addition &addition : layer.layer_interlocking.additions)
        if (addition.region_index == body.region_index)
            expolygons_append(added, addition.polygons);
    for (const LayerInterlockingDelta::Removal &removal : layer.layer_interlocking.removals)
        if (removal.region_index == body.region_index)
            expolygons_append(removed, removal.polygons);
    if (added.empty() && removed.empty())
        return std::move(pristine);

    // The overlay is stored in object coordinates.
    translate(added, body.shift);
    translate(removed, body.shift);
    ExPolygons out = std::move(pristine);
    if (! added.empty()) {
        expolygons_append(out, std::move(added));
        out = union_ex(out);
    }
    if (! removed.empty())
        out = diff_ex(out, removed);
    return out;
}

// Extend the interlocking corridor of one layer. The corridor is the union of the tongues of a
// whole contact run and is used by surface typing and wall generation as internal coverage.
void add_corridor(Layer &layer, const ExPolygons &corridor)
{
    if (corridor.empty())
        return;
    ExPolygons &target = layer.layer_interlocking.corridor;
    if (target.empty())
        target = corridor;
    else {
        expolygons_append(target, corridor);
        target = union_ex(target);
    }
}

// Record the contact zone of one layer on both bodies that share it. A layer that takes part in
// several contacts merges the zones; the zone is only backing information and never changes
// geometry.
void add_contact_zone(Layer &layer, const std::shared_ptr<const ExPolygons> &zone)
{
    if (! zone || zone->empty())
        return;
    const std::shared_ptr<const ExPolygons> &current = layer.layer_interlocking.contact_zone;
    if (! current)
        layer.layer_interlocking.contact_zone = zone;
    else if (current != zone)
        layer.layer_interlocking.contact_zone = std::make_shared<const ExPolygons>(union_ex(*current, *zone));
}

// Matching layers of two objects, by overlapping Z range and similar layer height.
std::vector<std::pair<size_t, size_t>> match_layers(const PrintObject &a, const PrintObject &b)
{
    std::vector<std::pair<size_t, size_t>> matched;
    size_t i = 0, j = 0;
    while (i < a.layer_count() && j < b.layer_count()) {
        const Layer &la = *a.get_layer(int(i));
        const Layer &lb = *b.get_layer(int(j));
        const double min_height = std::min(la.height, lb.height);
        const double overlap    = std::min(la.print_z, lb.print_z) - std::max(la.bottom_z(), lb.bottom_z());
        if (min_height > 0. && overlap >= LAYER_MATCH_OVERLAP * min_height &&
            std::abs(la.height - lb.height) <= 0.25 * min_height) {
            matched.emplace_back(i, j);
            ++i;
            ++j;
        } else if (la.print_z < lb.print_z)
            ++i;
        else
            ++j;
    }
    return matched;
}

} // namespace

bool apply(Print &print, const std::function<void()> &throw_if_canceled)
{
    const PrintConfig &config = print.config();
    if (! config.layer_interlocking_enable.value)
        return false;

    // The alternating tongues rely on both bodies being printed side by side on the same layer.
    if (config.print_sequence.value == PrintSequence::ByObject) {
        BOOST_LOG_TRIVIAL(warning) << "Layer interlocking: skipped, objects are printed sequentially.";
        return false;
    }
    // A spiral vase is one continuous wall; there are no top / bottom shells to protect.
    if (config.spiral_mode.value) {
        BOOST_LOG_TRIVIAL(warning) << "Layer interlocking: skipped in spiral vase mode.";
        return false;
    }

    Settings settings;
    settings.distance        = coord_t(scale_(std::max(0., config.layer_interlocking_distance.value)));
    settings.extension       = coord_t(scale_(std::max(0., config.layer_interlocking_extension.value)));
    settings.layers_per_side = std::max(1, config.layer_interlocking_layer_count.value);
    if (settings.extension <= 0) {
        BOOST_LOG_TRIVIAL(warning) << "Layer interlocking: the extension length must be positive, skipped.";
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

        const size_t region_count = std::min<size_t>(object->num_printing_regions(), object->layer_count() > 0 ? object->get_layer(0)->regions().size() : 0);
        for (size_t region_index = 0; region_index < region_count; ++ region_index) {
            // Every part (printing region) opts in individually.
            if (! object->printing_region(region_index).config().layer_interlocking_participate.value)
                continue;
            Body body;
            body.object       = object;
            body.region_index = int(region_index);
            body.shift        = shift;
            body.bbox         = bbox;
            bodies.push_back(body);
        }
    }
    if (bodies.size() < 2)
        return false;

    // Stable order by (model object ID, region index): the starting direction of every pair must not
    // depend on the traversal order. PrintObject::get_id() cannot be used here, it is only assigned
    // when the G-code is exported and is uninitialized while slicing.
    std::sort(bodies.begin(), bodies.end(), [](const Body &lhs, const Body &rhs) {
        const size_t lhs_id = lhs.object->model_object()->id().id;
        const size_t rhs_id = rhs.object->model_object()->id().id;
        return lhs_id != rhs_id ? lhs_id < rhs_id : lhs.region_index < rhs.region_index;
    });

    // Plan from the pristine slices every time. Removing the previous overlay first makes the stage
    // idempotent: disabling and re-enabling the feature never accumulates material. Every object is
    // reset, not only the current participants: a part that just opted out or whose partner was
    // deleted must not keep tongues into a body that no longer takes part.
    for (PrintObject *object : print.objects_mutable()) {
        for (Layer *layer : object->layers())
            if (! layer->layer_interlocking.empty())
                layer->reset_layer_interlocking_overlay();
    }

    size_t tongue_count       = 0;
    size_t layer_count        = 0;
    size_t pair_count         = 0;
    size_t overlapping_layers = 0;
    size_t shell_layers       = 0;
    size_t no_tongue_total    = 0;
    size_t first_layer_index  = std::numeric_limits<size_t>::max();
    size_t last_layer_index   = 0;
    // A zero contact distance still has to join contours that touch exactly; one scaled epsilon of
    // tolerance keeps that case working while behaving like "touching only".
    const coord_t detect_distance = std::max<coord_t>(settings.distance, coord_t(SCALED_EPSILON));
    // The configured contact distance only decides which bodies are paired. The interlocking band
    // and the wide / narrow decision are measured where the bodies really touch: with a large
    // detection distance a small butt joint would otherwise grow into a "wide" contact.
    const coord_t contact_distance = settings.distance > 0 ?
        std::min<coord_t>(settings.distance, coord_t(scale_(0.15))) : coord_t(SCALED_EPSILON);

    for (size_t first = 0; first + 1 < bodies.size(); ++ first) {
        for (size_t second = first + 1; second < bodies.size(); ++ second) {
            Body &body_a = bodies[first];
            Body &body_b = bodies[second];
            const bool same_object = body_a.object == body_b.object;
            if (! same_object && ! bbox_overlaps(body_a.bbox, body_b.bbox))
                continue;

            // Layers to compare: the same layer for parts of one object, matched layers otherwise.
            std::vector<std::pair<size_t, size_t>> matched;
            if (same_object) {
                matched.reserve(body_layer_count(body_a));
                for (size_t layer_index = 0; layer_index < body_layer_count(body_a); ++ layer_index)
                    matched.emplace_back(layer_index, layer_index);
            } else {
                matched = match_layers(*body_a.object, *body_b.object);
            }
            if (matched.empty())
                continue;

            bool pair_used     = false;
            int  contact_layers = 0;
            size_t no_tongue_layers = 0;
            // Compressed list of the layer indices that really received a tongue. Layers outside
            // these ranges are never touched by the overlay; this is the Z-section contract.
            std::vector<std::pair<size_t, size_t>> modified_ranges;
            double width_min = std::numeric_limits<double>::max();
            double width_max = 0.;
            double width_sum = 0.;
            double protection_first = 0.;
            size_t wide_count = 0, narrow_count = 0;

            // Tongues of the previous contact layer, in world coordinates. Together with the tongues
            // of the current layer they form the contact zone of this layer (see
            // LayerInterlockingDelta::contact_zone).
            ExPolygons previous_cores;

            for (const std::pair<size_t, size_t> &layer_pair : matched) {
                throw_if_canceled();
                Layer &layer_a = *body_layer(body_a, layer_pair.first);
                Layer &layer_b = *body_layer(body_b, layer_pair.second);

                // Never touch the top / bottom shell layers of either body: their outer surfaces
                // must print exactly as without this feature.
                if (body_in_shell_layers(body_a, layer_a, layer_pair.first) ||
                    body_in_shell_layers(body_b, layer_b, layer_pair.second)) {
                    previous_cores.clear();
                    ++shell_layers;
                    continue;
                }

                ExPolygons slices_a = body_slices(body_a, layer_a);
                ExPolygons slices_b = body_slices(body_b, layer_b);
                if (slices_a.empty() || slices_b.empty()) {
                    previous_cores.clear();
                    continue;
                }

                const BoundingBox bbox_a = get_extents(slices_a);
                const BoundingBox bbox_b = get_extents(slices_b);
                if (! bbox_overlaps(bbox_a.inflated(coordf_t(detect_distance)), bbox_b)) {
                    previous_cores.clear();
                    continue;
                }

                ExPolygons contact = intersection_ex(offset_ex(slices_a, float(contact_distance)),
                                                     offset_ex(slices_b, float(contact_distance)));
                if (contact.empty()) {
                    previous_cores.clear();
                    continue;
                }

                // Already overlapping bodies are a modelling error for this feature: the receiver
                // keeps material inside the owner and any boundary of the cut would cross the
                // owner's walls. Leave such layers untouched.
                const ExPolygons overlap  = intersection_ex(slices_a, slices_b);
                const double     eps_area = double(scale_(0.02)) * double(scale_(0.02));
                if (area(overlap) > eps_area) {
                    ++overlapping_layers;
                    previous_cores.clear();
                    continue;
                }

                // The direction alternates over the contact layers of this contact face only, and
                // nothing outside the two bodies of this face takes part in the count: a body that
                // touches two others on two separate faces runs two independent two-sided
                // alternations. The count is not reset where the contact is interrupted, so the two
                // bodies keep taking turns in Z across a few layers without contact as well.
                const bool a_owns = ((contact_layers / settings.layers_per_side) % 2) == 0;
                ++contact_layers;

                const coord_t protection = std::max(region_wall_protection(layer_a, body_a), region_wall_protection(layer_b, body_b));
                const coord_t min_width  = std::max(region_min_width(layer_a, body_a), region_min_width(layer_b, body_b));

                // One wall thickness inside the joined silhouette. A tongue that touches a free
                // surface would replace the outer wall; a tongue that fills the gap between the
                // bodies would raise the silhouette. Both are forbidden, so the visible outline is
                // identical on every layer.
                Body  &owner       = a_owns ? body_a : body_b;
                Body  &receiver    = a_owns ? body_b : body_a;
                Layer &owner_layer = a_owns ? layer_a : layer_b;
                Layer &recv_layer  = a_owns ? layer_b : layer_a;
                ExPolygons owner_world    = body_slices_now(owner, owner_layer, ExPolygons(a_owns ? slices_a : slices_b));
                ExPolygons receiver_world = body_slices_now(receiver, recv_layer, ExPolygons(a_owns ? slices_b : slices_a));

                ExPolygons safe_union = union_ex(owner_world, receiver_world);
                if (protection > 0)
                    safe_union = offset_ex(safe_union, -float(protection));
                if (safe_union.empty()) {
                    ++no_tongue_layers;
                    previous_cores.clear();
                    continue;
                }

                ExPolygons layer_tongues_world;
                for (const ExPolygon &zone : contact) {
                    Tongue tongue;
                    if (! make_tongue(owner_world, receiver_world, zone, safe_union, settings, protection, min_width, tongue))
                        continue;
                    // A wide tongue is filled with the region's sparse infill. Without any sparse
                    // infill the tongue would stay empty, so keep the solid tenon instead.
                    if (tongue.wide && region_sparse_density(owner_layer, owner) <= 0.)
                        tongue.wide = false;

                    const Point owner_inv(-owner.shift.x(), -owner.shift.y());
                    const Point receiver_inv(-receiver.shift.x(), -receiver.shift.y());
                    ExPolygons owner_tongue    = tongue.addition;
                    ExPolygons owner_core      = tongue.core;
                    ExPolygons owner_gap       = tongue.owner_wall_gap;
                    ExPolygons owner_fill      = tongue.owner_fill;
                    ExPolygons receiver_loss   = tongue.core;
                    ExPolygons receiver_gap    = tongue.receiver_wall_gap;
                    ExPolygons receiver_fill   = tongue.receiver_fill;
                    translate(owner_tongue,  owner_inv);
                    translate(owner_core,    owner_inv);
                    translate(owner_gap,     owner_inv);
                    translate(owner_fill,    owner_inv);
                    translate(receiver_loss, receiver_inv);
                    translate(receiver_gap,  receiver_inv);
                    translate(receiver_fill, receiver_inv);

                    expolygons_append(layer_tongues_world, tongue.core);
                    add_tongue(owner_layer, owner.region_index, std::move(owner_tongue), std::move(owner_core),
                               std::move(owner_gap), std::move(owner_fill), tongue.wide);
                    add_removal(recv_layer, receiver.region_index, std::move(receiver_loss),
                                std::move(receiver_gap), std::move(receiver_fill), tongue.wide);
                    ++tongue_count;
                    pair_used = true;
                    if (wide_count + narrow_count == 0)
                        protection_first = double(protection);
                    width_min = std::min(width_min, tongue.width);
                    width_max = std::max(width_max, tongue.width);
                    width_sum += tongue.width;
                    (tongue.wide ? wide_count : narrow_count) ++;
                }

                // The corridor describes exactly the contact volume of this layer: material
                // provided by the neighbouring body. Keeping it per layer (instead of per contact
                // run) means layers that do not take part in a contact are never touched, neither
                // by the slice overlay nor by the surface typing of their neighbours.
                if (! layer_tongues_world.empty()) {
                    ExPolygons corridor_world = union_ex(layer_tongues_world);
                    ExPolygons corridor_a = corridor_world;
                    ExPolygons corridor_b = corridor_world;
                    translate(corridor_a, Point(-body_a.shift.x(), -body_a.shift.y()));
                    translate(corridor_b, Point(-body_b.shift.x(), -body_b.shift.y()));
                    add_corridor(layer_a, corridor_a);
                    add_corridor(layer_b, corridor_b);
                } else
                    ++no_tongue_layers;

                // The contact zone of this layer is made of the tongues of this and of the previous
                // layer: the two alternate, so together they cover both sides of the seam. It is
                // kept inside the joined silhouette, therefore it never covers an outer wall or an
                // overhang of either body.
                ExPolygons zone_cores = previous_cores;
                expolygons_append(zone_cores, layer_tongues_world);
                if (! zone_cores.empty()) {
                    ExPolygons joined = union_ex(slices_a, slices_b);
                    if (min_width > 0)
                        joined = offset_ex(joined, -float(min_width));
                    ExPolygons zone_world = intersection_ex(offset_ex(union_ex(zone_cores), float(protection + min_width)), joined);
                    if (! zone_world.empty()) {
                        ExPolygons zone_a = zone_world;
                        ExPolygons zone_b = zone_world;
                        translate(zone_a, Point(-body_a.shift.x(), -body_a.shift.y()));
                        translate(zone_b, Point(-body_b.shift.x(), -body_b.shift.y()));
                        add_contact_zone(layer_a, std::make_shared<const ExPolygons>(std::move(zone_a)));
                        add_contact_zone(layer_b, std::make_shared<const ExPolygons>(std::move(zone_b)));
                    }
                }
                previous_cores = union_ex(layer_tongues_world);

                if (! layer_tongues_world.empty()) {
                    first_layer_index = std::min(first_layer_index, std::min(layer_pair.first, layer_pair.second));
                    last_layer_index  = std::max(last_layer_index,  std::max(layer_pair.first, layer_pair.second));
                    if (modified_ranges.empty() || modified_ranges.back().second + 1 != layer_pair.first)
                        modified_ranges.emplace_back(layer_pair.first, layer_pair.first);
                    else
                        modified_ranges.back().second = layer_pair.first;
                }
            }
            no_tongue_total += no_tongue_layers;
            if (pair_used)
                ++pair_count;
            if (! modified_ranges.empty()) {
                std::ostringstream ranges;
                const size_t shown = std::min<size_t>(modified_ranges.size(), 8);
                for (size_t i = 0; i < shown; ++i) {
                    if (i > 0)
                        ranges << ", ";
                    ranges << modified_ranges[i].first << ".." << modified_ranges[i].second;
                }
                if (modified_ranges.size() > shown)
                    ranges << ", ... (" << modified_ranges.size() << " ranges)";
                BOOST_LOG_TRIVIAL(info) << "Layer interlocking: " << body_a.object->model_object()->name
                                        << " region " << body_a.region_index << " <-> "
                                        << body_b.object->model_object()->name << " region " << body_b.region_index
                                        << " modified layer ranges: " << ranges.str();
                BOOST_LOG_TRIVIAL(info) << "Layer interlocking: " << body_a.object->model_object()->name
                                        << " regions " << body_a.region_index << "/" << body_b.region_index
                                        << " tongue width mm: min " << double(width_min) / double(scale_(1.))
                                        << ", max " << double(width_max) / double(scale_(1.))
                                        << ", avg " << (narrow_count + wide_count > 0 ? width_sum / double(narrow_count + wide_count) : 0.) / double(scale_(1.))
                                        << "; wide " << wide_count << ", narrow " << narrow_count
                                        << "; threshold mm " << 4. * protection_first / double(scale_(1.))
                                        << " (wall thickness " << protection_first / double(scale_(1.)) << ")";
            }
        }
    }

    if (overlapping_layers > 0)
        BOOST_LOG_TRIVIAL(warning) << "Layer interlocking: skipped " << overlapping_layers
                                   << " layers where the bodies already overlap.";

    if (tongue_count == 0)
        return false;

    // Rewrite lslices and the region slices of every modified layer from the pristine slices plus
    // the new overlay.
    for (PrintObject *object : print.objects_mutable()) {
        for (Layer *layer : object->layers()) {
            if (layer->layer_interlocking.has_geometry()) {
                layer->apply_layer_interlocking_overlay();
                ++layer_count;
            } else if (layer->layer_interlocking.has_coverage())
                // A layer of a contact run without a tongue of its own carries the contact zone.
                layer->cache_interlocking_coverage();
        }
    }

    BOOST_LOG_TRIVIAL(info) << "Layer interlocking: " << tongue_count << " tongues on " << layer_count
                            << " layers between " << pair_count << " region pairs; "
                            << shell_layers << " layers left to the top / bottom shells, "
                            << no_tongue_total << " contact layers skipped (no printable tongue)";
    if (first_layer_index <= last_layer_index)
        BOOST_LOG_TRIVIAL(info) << "Layer interlocking: modified layers " << first_layer_index << ".." << last_layer_index
                                << " (object layers start at 0).";
    return true;
}

} // namespace LayerInterlocking
} // namespace Slic3r
