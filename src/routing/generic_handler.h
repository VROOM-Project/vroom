#ifndef GENERIC_HANDLER_H
#define GENERIC_HANDLER_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <any>
#include <memory>

#include "routing/response.h"
#include "structures/vroom/location.h"

namespace vroom::routing {

// Kind of request a response comes from.
enum class Service { ROUTE, MATRIX };

class GenericHandler {

public:
  GenericHandler() = default;

  virtual ~GenericHandler() = default;

  virtual std::unique_ptr<MatrixResponse>
  parse_matrix(std::any&& response,
               const std::vector<Location>& locations) const = 0;

  virtual std::unique_ptr<RouteResponse>
  parse_route(std::any&& response,
              const std::vector<Location>& locations) const = 0;
};
} // namespace vroom::routing

#endif