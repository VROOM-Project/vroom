/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <cassert>

#include "osrm/coordinate.hpp"
#include "osrm/json_container.hpp"
#include "osrm/route_parameters.hpp"
#include "osrm/status.hpp"
#include "osrm/table_parameters.hpp"
#include "routing/osrm/libosrm/libosrm_handler.h"
#include "routing/osrm/libosrm/libosrm_wrapper.h"

namespace vroom::routing {

osrm::EngineConfig LibosrmWrapper::get_config(const std::string& profile) {
  osrm::EngineConfig config;

  // Only update non-default values.
  config.max_alternatives = 1;
  config.dataset_name = profile;
  return config;
}

LibosrmWrapper::LibosrmWrapper(const std::string& profile)
  : Wrapper(profile, std::make_unique<LibosrmHandler>()),
    _config(get_config(profile)),
    _osrm(_config) {
}

std::pair<osrm::Status, osrm::json::Object>
LibosrmWrapper::run_table_query(const std::vector<Location>& locations) const {
  osrm::TableParameters params;
  params.annotations = osrm::engine::api::TableParameters::AnnotationsType::All;
  params.coordinates.reserve(locations.size());
  params.radiuses.reserve(locations.size());
  for (auto const& location : locations) {
    params.coordinates
      .emplace_back(osrm::util::FloatLongitude({location.lon()}),
                    osrm::util::FloatLatitude({location.lat()}));
    params.radiuses.emplace_back(DEFAULT_LIBOSRM_SNAPPING_RADIUS);
  }
  osrm::json::Object result;
  osrm::Status status = _osrm.Table(params, result);
  return std::make_pair<osrm::Status, osrm::json::Object>(std::move(status),
                                                          std::move(result));
}

std::unique_ptr<MatrixResponse>
LibosrmWrapper::get_matrix(const std::vector<Location>& locations) const {
  return _response_handler->parse_matrix(this->run_table_query(locations),
                                         locations);
}

std::pair<osrm::Status, osrm::json::Object>
LibosrmWrapper::run_route_query(const std::vector<Location>& locations) const {
  std::vector<osrm::util::Coordinate> coords;
  coords.reserve(locations.size());
  for (const auto& loc : locations) {
    coords.emplace_back(osrm::util::FloatLongitude({loc.lon()}),
                        osrm::util::FloatLatitude({loc.lat()}));
  }
  // Default options for routing.
  osrm::RouteParameters
    params(false, // steps
           false, // alternatives
           osrm::RouteParameters::GeometriesType::Polyline,
           osrm::RouteParameters::OverviewType::Full,
           false, // continue_straight,
           std::move(coords),
           std::vector<std::optional<osrm::engine::Hint>>(),
           std::vector<std::optional<double>>(coords.size(),
                                              DEFAULT_LIBOSRM_SNAPPING_RADIUS));
  osrm::json::Object result;
  osrm::Status status = _osrm.Route(params, result);
  return std::make_pair<osrm::Status, osrm::json::Object>(std::move(status),
                                                          std::move(result));
}

std::unique_ptr<RouteResponse>
LibosrmWrapper::get_route(const std::vector<Location>& locations) const {
  return _response_handler->parse_route(this->run_route_query(locations),
                                        locations);
}

} // namespace vroom::routing
