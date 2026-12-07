#ifndef slic3r_LayerInterlocking_CanonicalTierPlanner_hpp_
#define slic3r_LayerInterlocking_CanonicalTierPlanner_hpp_

#include <vector>

#include "ExPolygon.hpp"
#include "Layer.hpp"
#include "Point.hpp"
#include "ContactColumnTracker.hpp"

namespace Slic3r {
namespace LayerInterlocking {

struct PlannerSettings
{
    coord_t distance { 0 };
    coord_t extension { 0 };
    int     layers_per_side { 1 };
    bool    preserve_softness { true };
    int     narrow_cadence { 4 };
    bool    weld_boost { true };
};

struct PairParticipantMeta
{
    size_t  body_idx { 0 };
    int     region_index { -1 };
    coord_t outer_line_width { 0 };
    coord_t inner_line_width { 0 };
    coord_t inner_pass_erode { 0 };
};

// V3 pairwise smooth shift transfer in world coordinates prior to cluster resolution.
struct CandidateShiftTransfer
{
    size_t           body_a_idx { 0 };
    size_t           body_b_idx { 0 };
    size_t           layer_a { 0 };
    size_t           layer_b { 0 };
    InterlockingTier tier { InterlockingTier::None };
    bool             a_owns { true };
    ExPolygons       transfer_core; // Smooth rounded domain inside M_Z and M_core transferred from recv to owner
};

CandidateShiftTransfer plan_column_shift(const ExPolygons          &slices_a,
                                         const ExPolygons          &slices_b,
                                         const ExPolygons          &u_closed,
                                         const ExPolygons          &m_z,
                                         const ColumnLayerNode     &node,
                                         const PairParticipantMeta &meta_a,
                                         const PairParticipantMeta &meta_b,
                                         const PlannerSettings     &settings);

// Filter pieces that are sub-printable or disconnected from `owner`.
ExPolygons filter_rooted_transfer_pieces(ExPolygons        &&core,
                                         const ExPolygons   &owner,
                                         coord_t             min_width);

} // namespace LayerInterlocking
} // namespace Slic3r

#endif // slic3r_LayerInterlocking_CanonicalTierPlanner_hpp_
