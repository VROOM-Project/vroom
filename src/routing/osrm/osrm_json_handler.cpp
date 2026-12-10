/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <string>

#include "routing/osrm/osrm_errors.h"
#include "routing/osrm/osrm_json_handler.h"
#include "utils/exception.h"

namespace vroom::routing {

void OsrmJsonHandler::check_response(const rapidjson::Document& json_result,
                                     const std::vector<Location>& locs,
                                     Service) const {
  const rapidjson::Value& code_value = get_member(json_result, "code");
  if (!code_value.IsString()) {
    throw RoutingException("Invalid code.");
  }
  const std::string code = code_value.GetString();
  if (code != "Ok") {
    const std::string message =
      (json_result.HasMember("message") && json_result["message"].IsString())
        ? json_result["message"].GetString()
        : code;
    throw_if_snapping_error(code, message, locs);
    // Other error in response.
    throw RoutingException(message);
  }
}

std::unique_ptr<MatrixResponse> OsrmJsonHandler::make_matrix_response(
  std::unique_ptr<rapidjson::Document> json_result,
  std::size_t m_size) const {
  return make_number_matrix_response(std::move(json_result), m_size);
}

std::unique_ptr<RouteResponse> OsrmJsonHandler::make_route_response(
  std::unique_ptr<rapidjson::Document> json_result,
  std::size_t legs_size) const {
  return make_legs_route_response(std::move(json_result), "legs", legs_size);
}
} // namespace vroom::routing
