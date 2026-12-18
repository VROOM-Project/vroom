/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <string>

#include "routing/ors/ors_json_handler.h"
#include "utils/exception.h"

namespace vroom::routing {

void OrsJsonHandler::check_response(const rapidjson::Document& json_result,
                                    const std::vector<Location>&,
                                    Service) const {
  if (json_result.HasMember("error")) {
    if (json_result["error"].IsObject() &&
        json_result["error"].HasMember("message") &&
        json_result["error"]["message"].IsString()) {
      // Normal ORS error syntax.
      throw RoutingException(
        std::string(json_result["error"]["message"].GetString()));
    }
    if (json_result["error"].IsString()) {
      // Web framework error uses another convention, see #1083.
      auto error = std::string(json_result["error"].GetString());

      if (json_result.HasMember("path") && json_result["path"].IsString()) {
        error += " " + std::string(json_result["path"].GetString());
      }
      throw RoutingException(error);
    }
  }
}

std::unique_ptr<MatrixResponse> OrsJsonHandler::make_matrix_response(
  std::unique_ptr<rapidjson::Document> json_result,
  std::size_t m_size) const {
  return make_number_matrix_response(std::move(json_result), m_size);
}

std::unique_ptr<RouteResponse> OrsJsonHandler::make_route_response(
  std::unique_ptr<rapidjson::Document> json_result,
  std::size_t legs_size) const {
  // ORS calls legs "segments".
  return make_legs_route_response(std::move(json_result),
                                  "segments",
                                  legs_size);
}
} // namespace vroom::routing
