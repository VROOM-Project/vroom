#ifndef OSRM_ERRORS_H
#define OSRM_ERRORS_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <string>
#include <vector>

#include "structures/vroom/location.h"

namespace vroom::routing {

// Shared by osrm-routed and libosrm: if code and message describe a
// location OSRM failed to snap, throws a RoutingException naming
// that location, else does nothing.
void throw_if_snapping_error(const std::string& code,
                             const std::string& message,
                             const std::vector<Location>& locs);

} // namespace vroom::routing

#endif
