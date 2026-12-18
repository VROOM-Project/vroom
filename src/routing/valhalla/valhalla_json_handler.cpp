/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <string>

#include "routing/valhalla/valhalla_json_handler.h"
#include "routing/valhalla/valhalla_response.h"
#include "utils/exception.h"

namespace vroom::routing {

void ValhallaJsonHandler::check_response(const rapidjson::Document& json_result,
                                         const std::vector<Location>&,
                                         Service service) const {
  if (constexpr unsigned HTTP_OK = 200;
      json_result.HasMember("status_code") &&
      json_result["status_code"].IsUint() &&
      json_result["status_code"].GetUint() != HTTP_OK) {
    // Valhalla responses seem to only have a status_code key when a
    // problem is encountered. In that case it's not really clear what
    // keys can be expected so we're playing guesses. This happens
    // e.g. when requested matrix/route size goes over the server
    // limit.
    const std::string service_str =
      (service == Service::ROUTE) ? "route" : "matrix";
    std::string error = "Valhalla " + service_str + " error (";

    if (json_result.HasMember("error") && json_result["error"].IsString()) {
      error += json_result["error"].GetString();
      error += ").";
    }
    throw RoutingException(error);
  }

  if (service == Service::ROUTE) {
    const rapidjson::Value& trip = get_member(json_result, "trip");
    if (const rapidjson::Value& status = get_member(trip, "status");
        !status.IsInt() || status.GetInt() != 0) {
      throw RoutingException(
        (trip.HasMember("status_message") && trip["status_message"].IsString())
          ? std::string(trip["status_message"].GetString())
          : "Valhalla route error.");
    }
  }
}

std::unique_ptr<MatrixResponse> ValhallaJsonHandler::make_matrix_response(
  std::unique_ptr<rapidjson::Document> json_result,
  std::size_t m_size) const {
  // Durations and distances are both stored in each entry.
  const rapidjson::Value& sources_to_targets =
    get_matrix(*json_result, "sources_to_targets", m_size);

  // Null values are allowed and mean that no route was found.
  for (const auto& line : sources_to_targets.GetArray()) {
    for (const auto& entry : line.GetArray()) {
      const rapidjson::Value& time = get_member(entry, "time");
      const rapidjson::Value& distance = get_member(entry, "distance");
      if ((!time.IsNull() && !time.IsUint()) ||
          (!distance.IsNull() && !distance.IsNumber())) {
        throw RoutingException("Invalid matrix value.");
      }
    }
  }

  return std::make_unique<ValhallaMatrixResponse>(std::move(json_result),
                                                  sources_to_targets);
}

std::unique_ptr<RouteResponse> ValhallaJsonHandler::make_route_response(
  std::unique_ptr<rapidjson::Document> json_result,
  std::size_t legs_size) const {
  const rapidjson::Value& legs =
    get_array(get_member(*json_result, "trip"), "legs", legs_size);
  if (legs.Empty()) {
    throw RoutingException("Missing route.");
  }

  for (const auto& leg : legs.GetArray()) {
    if (const rapidjson::Value& summary = get_member(leg, "summary");
        !get_member(summary, "time").IsNumber() ||
        !get_member(summary, "length").IsNumber()) {
      throw RoutingException("Invalid leg value.");
    }
    if (!get_member(leg, "shape").IsString()) {
      throw RoutingException("Invalid route geometry.");
    }
  }

  return std::make_unique<ValhallaRouteResponse>(std::move(json_result), legs);
}
} // namespace vroom::routing
