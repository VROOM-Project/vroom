/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "routing/valhalla/valhalla_wrapper.h"
#include "routing/http/http_utils.h"
#include "routing/valhalla/valhalla_json_handler.h"
#include "utils/output_json.h"

namespace vroom::routing {

ValhallaWrapper::ValhallaWrapper(const std::string& profile,
                                 const Server& server)
  : HttpWrapper(profile,
                server,
                "sources_to_targets",
                "route",
                std::make_unique<ValhallaJsonHandler>()) {
}

rapidjson::Document ValhallaWrapper::build_matrix_body(
  const std::vector<Location>& locations) const {
  rapidjson::Document body;
  body.SetObject();
  auto& allocator = body.GetAllocator();
  auto to_json = [&](const Location& location) {
    rapidjson::Value j_location(rapidjson::kObjectType);
    j_location.AddMember("lon", location.lon(), allocator);
    j_location.AddMember("lat", location.lat(), allocator);
    return j_location;
  };

  auto build_locations = [&](const std::vector<Location>& locations) {
    rapidjson::Value j_locations(rapidjson::kArrayType);
    for (const Location& location : locations) {
      j_locations.PushBack(to_json(location), allocator);
    }

    return j_locations;
  };
  body.AddMember("sources", build_locations(locations), allocator);
  body.AddMember("targets", build_locations(locations), allocator);
  body.AddMember("costing",
                 rapidjson::Value(profile.c_str(), allocator),
                 allocator);
  return body;
}

rapidjson::Document ValhallaWrapper::build_route_body(
  const std::vector<Location>& locations) const {
  rapidjson::Document body;
  body.SetObject();
  auto& allocator = body.GetAllocator();

  rapidjson::Value j_locations(rapidjson::kArrayType);
  for (const auto& location : locations) {
    rapidjson::Value j_location(rapidjson::kObjectType);
    j_location.AddMember("lon", location.lon(), allocator);
    j_location.AddMember("lat", location.lat(), allocator);
    j_location.AddMember("type", "break", allocator);
    j_locations.PushBack(j_location, allocator);
  }

  body.AddMember("locations", j_locations, allocator);
  body.AddMember("costing",
                 rapidjson::Value(profile.c_str(), allocator),
                 allocator);
  body.AddMember("directions_type", "none", allocator);

  return body;
}

std::string ValhallaWrapper::build_query(const std::vector<Location>& locations,
                                         Service service) const {
  const rapidjson::Document body = (service == Service::MATRIX)
                                     ? build_matrix_body(locations)
                                     : build_route_body(locations);
  return build_get_query(service_name(service) + "?json=",
                         io::json_to_string(body, COORDINATES_PRECISION),
                         _server);
}

} // namespace vroom::routing
