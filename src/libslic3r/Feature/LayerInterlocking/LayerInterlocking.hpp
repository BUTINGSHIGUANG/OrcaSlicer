#ifndef slic3r_LayerInterlocking_hpp_
#define slic3r_LayerInterlocking_hpp_

#include <functional>
#include <string>

#include "libslic3r.h"

namespace Slic3r {

class Print;

// Contact-face layer interlocking.
//
// Objects placed on the same plate whose contours come closer than the configured contact distance
// are joined layer by layer: on one layer one side grows a tongue across the contact face and the
// other side gives the same volume up, after the configured number of layers the directions swap.
// The ownership of every contact volume is exclusive, so the two objects never extrude the same
// volume twice. The stage rewrites the slices themselves, before walls and infill are generated.
namespace LayerInterlocking {

struct MaterialClassification
{
    std::string family;
    bool        is_elastomer { false };
    bool        is_support_material { false };
};

MaterialClassification classify_filament_material(const std::string &filament_type,
                                                  bool               is_support = false,
                                                  bool               is_soluble = false);

bool material_families_compatible(const MaterialClassification &a,
                                  const MaterialClassification &b);

// Plans and applies the interlocking overlay to every participating object of the plate.
// Must run after PrintObject::slice() of all participating objects and before their walls are made.
// `throw_if_canceled` is polled between layers so the stage can be cancelled like the other steps.
// Returns true when at least one layer was modified.
bool apply(Print &print, const std::function<void()> &throw_if_canceled);

} // namespace LayerInterlocking
} // namespace Slic3r

#endif // slic3r_LayerInterlocking_hpp_
