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
  constexpr std::string_view snapping_error_base =
    "Could not find a matching segment for coordinate ";
  if (code != "NoSegment" || !message.starts_with(snapping_error_base)) {
    return;
  }
  std::size_t error_loc = 0;
  const char* const index_first = message.data() + snapping_error_base.size();
  const char* const index_last = message.data() + message.size();
  if (const auto [ptr, ec] =
        std::from_chars(index_first, index_last, error_loc);
      ec != std::errc() || error_loc >= locs.size()) {
    return;
  }
  throw RoutingException(
    std::format("Could not find route near location [{:.6f},{:.6f}]",
                locs[error_loc].lon(),
                locs[error_loc].lat()));
}

} // namespace vroom::routing
