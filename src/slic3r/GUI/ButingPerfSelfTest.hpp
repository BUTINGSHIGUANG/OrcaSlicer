#ifndef slic3r_GUI_ButingPerfSelfTest_hpp_
#define slic3r_GUI_ButingPerfSelfTest_hpp_

namespace Slic3r {
namespace GUI {

class Plater;

namespace ButingPerfSelfTest {

// Runs one direct-call performance/verification case when BUTING_PERF_SELFTEST is set.
// The environment variable selects the case name; BUTING_PERF_SELFTEST_MODEL points at
// the input 3MF/STL. This is a local test harness only and is inert without the env var.
void run_if_requested(Plater* plater);

} // namespace ButingPerfSelfTest
} // namespace GUI
} // namespace Slic3r

#endif // slic3r_GUI_ButingPerfSelfTest_hpp_
