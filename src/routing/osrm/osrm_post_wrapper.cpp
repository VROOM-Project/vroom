/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "routing/osrm/osrm_post_wrapper.h"
#include "routing/http/http_utils.h"
#include "routing/osrm/osrm_json_handler.h"
#include "utils/output_json.h"

namespace vroom::routing {

OsrmPostWrapper::OsrmPostWrapper(const std::string& profile,
                                 const Server& server)
  : HttpWrapper(profile,
                server,
                "table",
                "route",
                std::make_unique<OsrmJsonHandler>()) {
}

std::string OsrmPostWrapper::build_query(const std::vector<Location>& locations,
                                         Service service) const {
  return build_post_query(
    service_name(service) + "/v1/" + profile,
    io::json_to_string(build_request_rapidjson_body(locations, service),
                       COORDINATES_PRECISION),
    _server);
}

rapidjson::Document OsrmPostWrapper::build_request_rapidjson_body(
  const std::vector<Location>& locations,
  Service service) const {
  rapidjson::Document body;
  body.SetObject();
  auto& allocator = body.GetAllocator();
  rapidjson::Value coordinates(rapidjson::kArrayType);
  rapidjson::Value radiuses(rapidjson::kArrayType);
  for (const auto& location : locations) {
    rapidjson::Value coord(rapidjson::kArrayType);
    coord.PushBack(location.lon(), allocator);
    coord.PushBack(location.lat(), allocator);
    coordinates.PushBack(coord, allocator);
    radiuses.PushBack(DEFAULT_POST_OSRM_SNAPPING_RADIUS, allocator);
  }
  body.AddMember("coordinates", coordinates, allocator);
  body.AddMember("radiuses", radiuses, allocator);
  if (service == Service::ROUTE) {
    body.AddMember("alternatives", false, allocator);
    body.AddMember("steps", false, allocator);
    body.AddMember("overview", "full", allocator);
    body.AddMember("continue_straight", false, allocator);
  } else {
    assert(service == Service::MATRIX);
    rapidjson::Value annotations(rapidjson::kArrayType);
    annotations.PushBack("duration", allocator);
    annotations.PushBack("distance", allocator);
    body.AddMember("annotations", annotations, allocator);
  }
  return body;
}

} // namespace vroom::routing
