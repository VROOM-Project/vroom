/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "routing/osrm/libosrm/libosrm_response.h"
#include "utils/helpers.h"

namespace vroom::routing {

LibosrmMatrixResponse::LibosrmMatrixResponse(
  std::unique_ptr<osrm::json::Object> result,
  const osrm::json::Array& durations,
  const osrm::json::Array& distances)
  : _result(std::move(result)), _durations(durations), _distances(distances) {
}

std::optional<std::pair<UserDuration, UserDistance>>
LibosrmMatrixResponse::get_entry(std::size_t i, std::size_t j) const {
  const auto& duration =
    std::get<osrm::json::Array>(_durations.values[i]).values[j];
  const auto& distance =
    std::get<osrm::json::Array>(_distances.values[i]).values[j];

  // OSRM raises 'null' when no route is found between i and j.
  if (std::holds_alternative<osrm::json::Null>(duration) ||
      std::holds_alternative<osrm::json::Null>(distance)) {
    return std::nullopt;
  }

  return std::make_pair(utils::round<UserDuration>(
                          std::get<osrm::json::Number>(duration).value),
                        utils::round<UserDistance>(
                          std::get<osrm::json::Number>(distance).value));
}

LibosrmRouteResponse::LibosrmRouteResponse(
  std::unique_ptr<osrm::json::Object> result,
  const osrm::json::Array& legs,
  const osrm::json::String& geometry)
  : _result(std::move(result)), _legs(legs), _geometry(geometry) {
}

std::size_t LibosrmRouteResponse::get_legs_size() const {
  return _legs.values.size();
}

std::pair<UserDuration, UserDistance>
LibosrmRouteResponse::get_leg(std::size_t i) const {
  const auto& leg = std::get<osrm::json::Object>(_legs.values[i]);
  const auto& duration =
    std::get<osrm::json::Number>(leg.values.at("duration"));
  const auto& distance =
    std::get<osrm::json::Number>(leg.values.at("distance"));
  return std::make_pair(utils::round<UserDuration>(duration.value),
                        utils::round<UserDistance>(distance.value));
}

std::string LibosrmRouteResponse::get_geometry() const {
  return _geometry.value;
}

} // namespace vroom::routing
