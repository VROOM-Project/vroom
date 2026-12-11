#ifndef LIBOSRM_HANDLER_H
#define LIBOSRM_HANDLER_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "routing/generic_handler.h"

namespace vroom::routing {

class LibosrmHandler : public GenericHandler {
public:
  LibosrmHandler() = default;

  ~LibosrmHandler() override = default;

  std::unique_ptr<MatrixResponse>
  parse_matrix(std::any&& response,
               const std::vector<Location>& locations) const override;

  std::unique_ptr<RouteResponse>
  parse_route(std::any&& response,
              const std::vector<Location>& locations) const override;
};
} // namespace vroom::routing

#endif
