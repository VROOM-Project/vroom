/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "routing/ors/ors_wrapper.h"
#include "routing/http/http_utils.h"
#include "routing/ors/ors_json_handler.h"
#include "utils/output_json.h"

namespace vroom::routing {

OrsWrapper::OrsWrapper(const std::string& profile, const Server& server)
  : HttpWrapper(profile,
                server,
                "matrix",
                "directions",
                std::make_unique<OrsJsonHandler>()) {
}

rapidjson::Document
OrsWrapper::build_request_body(const std::vector<Location>& locations,
                               Service service) const {
  rapidjson::Document body;
  body.SetObject();
  auto& allocator = body.GetAllocator();
  rapidjson::Value coordinates(rapidjson::kArrayType);
  for (const auto& location : locations) {
    rapidjson::Value coord(rapidjson::kArrayType);
    coord.PushBack(location.lon(), allocator);
    coord.PushBack(location.lat(), allocator);
    coordinates.PushBack(coord, allocator);
  }

  if (service == Service::ROUTE) {
    body.AddMember("coordinates", coordinates, allocator);
    body.AddMember("geometry_simplify", "false", allocator);
    body.AddMember("continue_straight", "false", allocator);
  } else {
    assert(service == Service::MATRIX);
    body.AddMember("locations", coordinates, allocator);
    rapidjson::Value metrics(rapidjson::kArrayType);
    metrics.PushBack("duration", allocator);
    metrics.PushBack("distance", allocator);
    body.AddMember("metrics", metrics, allocator);
  }
  return body;
}

std::string OrsWrapper::build_query(const std::vector<Location>& locations,
                                    Service service) const {
  return build_post_query(service_name(service) + "/" + profile,
                          io::json_to_string(build_request_body(locations,
                                                                service),
                                             COORDINATES_PRECISION),
                          _server);
}

} // namespace vroom::routing
