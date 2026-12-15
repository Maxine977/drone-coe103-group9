#ifndef G9_FLIGHT_API_HPP
#define G9_FLIGHT_API_HPP

#include "Core/Mission.hpp"

namespace g9 {
namespace flight {
// Only the C adapter translates FC_Plan_t. Link works on native plans.
bool set_plan (const MissionPlan& src);
const MissionPlan& get_plan ();
}
}
#endif
