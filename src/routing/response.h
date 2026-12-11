#ifndef RESPONSE_H
#define RESPONSE_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <cstddef>
#include <optional>
#include <string>
#include <utility>

#include "structures/typedefs.h"

namespace vroom::routing {

struct MatrixResponse {
  virtual ~MatrixResponse() = default;

  // Returns std::nullopt if no route is found from i to j.
  virtual std::optional<std::pair<UserDuration, UserDistance>>
  get_entry(std::size_t i, std::size_t j) const = 0;
};

struct RouteResponse {
  virtual ~RouteResponse() = default;

  virtual std::size_t get_legs_size() const = 0;

  virtual std::pair<UserDuration, UserDistance>
  get_leg(std::size_t i) const = 0;

  virtual std::string get_geometry() const = 0;
};

} // namespace vroom::routing

#endif
