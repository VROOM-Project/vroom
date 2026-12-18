/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "routing/json/json_response.h"
#include "utils/helpers.h"

namespace vroom::routing {

JsonMatrixResponse::JsonMatrixResponse(
  std::unique_ptr<rapidjson::Document> json_result,
  const rapidjson::Value& durations,
  const rapidjson::Value& distances)
  : _json_result(std::move(json_result)),
    _durations(durations),
    _distances(distances) {
}

std::optional<std::pair<UserDuration, UserDistance>>
JsonMatrixResponse::get_entry(std::size_t i, std::size_t j) const {
  const auto row = static_cast<rapidjson::SizeType>(i);
  const auto column = static_cast<rapidjson::SizeType>(j);
  const rapidjson::Value& duration = _durations[row][column];
  const rapidjson::Value& distance = _distances[row][column];
  if (duration.IsNull() || distance.IsNull()) {
    return std::nullopt;
  }
  return std::make_pair(utils::round<UserDuration>(duration.GetDouble()),
                        utils::round<UserDistance>(distance.GetDouble()));
}

JsonRouteResponse::JsonRouteResponse(
  std::unique_ptr<rapidjson::Document> json_result,
  const rapidjson::Value& legs,
  const rapidjson::Value& geometry)
  : _json_result(std::move(json_result)), _legs(legs), _geometry(geometry) {
}

std::size_t JsonRouteResponse::get_legs_size() const {
  return _legs.Size();
}

std::pair<UserDuration, UserDistance>
JsonRouteResponse::get_leg(std::size_t i) const {
  const rapidjson::Value& leg = _legs[static_cast<rapidjson::SizeType>(i)];
  return std::make_pair(utils::round<UserDuration>(leg["duration"].GetDouble()),
                        utils::round<UserDistance>(
                          leg["distance"].GetDouble()));
}

std::string JsonRouteResponse::get_geometry() const {
  return _geometry.GetString();
}

} // namespace vroom::routing
