#ifndef VALHALLA_JSON_HANDLER_H
#define VALHALLA_JSON_HANDLER_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "routing/json/json_handler.h"

namespace vroom::routing {
class ValhallaJsonHandler : public JsonHandler {
public:
  ValhallaJsonHandler() = default;

  ~ValhallaJsonHandler() override = default;

private:
  void check_response(const rapidjson::Document& json_result,
                      const std::vector<Location>& locs,
                      Service service) const override;

  std::unique_ptr<MatrixResponse>
  make_matrix_response(std::unique_ptr<rapidjson::Document> json_result,
                       std::size_t m_size) const override;

  std::unique_ptr<RouteResponse>
  make_route_response(std::unique_ptr<rapidjson::Document> json_result,
                      std::size_t legs_size) const override;
};
} // namespace vroom::routing

#endif
