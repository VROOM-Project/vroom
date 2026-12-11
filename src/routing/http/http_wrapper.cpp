/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <format>
#include <utility>

#include "routing/http/http_utils.h"
#include "routing/http/http_wrapper.h"

namespace vroom::routing {

HttpWrapper::HttpWrapper(const std::string& profile,
                         Server server,
                         std::string matrix_service,
                         std::string route_service,
                         std::unique_ptr<GenericHandler> handler)
  : Wrapper(profile, std::move(handler)),
    _server(std::move(server)),
    _matrix_service(std::move(matrix_service)),
    _route_service(std::move(route_service)) {
}

const std::string& HttpWrapper::service_name(Service service) const {
  return (service == Service::ROUTE) ? _route_service : _matrix_service;
}

std::unique_ptr<RouteResponse>
HttpWrapper::get_route(const std::vector<Location>& locations) const {
  return _response_handler
    ->parse_route(run_query(this->build_query(locations, Service::ROUTE),
                            _server),
                  locations);
}

std::unique_ptr<MatrixResponse>
HttpWrapper::get_matrix(const std::vector<Location>& locations) const {
  return _response_handler
    ->parse_matrix(run_query(this->build_query(locations, Service::MATRIX),
                             _server),
                   locations);
}

} // namespace vroom::routing
