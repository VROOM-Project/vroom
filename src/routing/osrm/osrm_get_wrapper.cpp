/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <format>

#include "routing/http/http_utils.h"
#include "routing/osrm/osrm_get_wrapper.h"
#include "routing/osrm/osrm_json_handler.h"

namespace vroom::routing {

OsrmGetWrapper::OsrmGetWrapper(const std::string& profile, const Server& server)
  : HttpWrapper(profile,
                server,
                "table",
                "route",
                std::make_unique<OsrmJsonHandler>()) {
}

std::string OsrmGetWrapper::build_query(const std::vector<Location>& locations,
                                        Service service) const {

  return build_get_query(service_name(service) + "/v1/" + profile + '/',
                         this->build_query_body(locations, service),
                         _server);
}

std::string
OsrmGetWrapper::build_query_body(const std::vector<Location>& locations,
                                 Service service) const {
  std::string query_body;
  std::string radiuses = "radiuses=";
  radiuses.reserve(radiuses.size() +
                   locations.size() *
                     (DEFAULT_OSRM_SNAPPING_RADIUS.size() + 1));

  // Adding locations and radiuses values.
  for (const Location& location : locations) {
    query_body += std::format("{:.6f},{:.6f};", location.lon(), location.lat());
    radiuses += DEFAULT_OSRM_SNAPPING_RADIUS + ';';
  }
  query_body.pop_back();
  radiuses.pop_back();

  if (service == Service::ROUTE) {
    query_body += "?" + _routing_args;
  } else {
    assert(service == Service::MATRIX);
    query_body += "?annotations=duration,distance";
  }
  query_body += "&" + radiuses;
  return query_body;
}

} // namespace vroom::routing
