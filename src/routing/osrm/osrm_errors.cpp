/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <charconv>
#include <format>
#include <string_view>

#include "routing/osrm/osrm_errors.h"
#include "utils/exception.h"

namespace vroom::routing {

void throw_if_snapping_error(const std::string& code,
                             const std::string& message,
                             const std::vector<Location>& locs) {
  const std::string snapping_error_base =
    "Could not find a matching segment for coordinate ";
  if (code == "NoSegment" && message.starts_with(snapping_error_base)) {
    auto error_loc =
      std::stoul(message.substr(snapping_error_base.size(),
                                message.size() - snapping_error_base.size()));
    assert(error_loc < locs.size());
    throw RoutingException(
      std::format("Could not find route near location [{:.6f},{:.6f}]",
                  locs[error_loc].lon(),
                  locs[error_loc].lat()));
  }
}

} // namespace vroom::routing
