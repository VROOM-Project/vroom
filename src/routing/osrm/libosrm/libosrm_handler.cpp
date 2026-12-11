/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <format>
#include <string>
#include <string_view>

#include "osrm/osrm.hpp"
#include "routing/osrm/libosrm/libosrm_handler.h"
#include "routing/osrm/libosrm/libosrm_response.h"
#include "routing/osrm/osrm_errors.h"
#include "utils/exception.h"

namespace vroom::routing {

namespace {

// Validation helpers, throwing a RoutingException on failure.
const osrm::json::Value& get_member(const osrm::json::Object& object,
                                    std::string_view key) {
  const auto it = object.values.find(key);
  if (it == object.values.end()) {
    throw RoutingException(std::format("Missing {}.", key));
  }
  return it->second;
}

template <typename T>
const T& get_as(const osrm::json::Value& value, std::string_view name) {
  const T* const typed_value = std::get_if<T>(&value);
  if (typed_value == nullptr) {
    throw RoutingException(std::format("Invalid {}.", name));
  }
  return *typed_value;
}

const osrm::json::Array& get_array(const osrm::json::Object& object,
                                   std::string_view key,
                                   std::size_t size) {
  const auto& array = get_as<osrm::json::Array>(get_member(object, key), key);
  if (array.values.size() != size) {
    throw RoutingException(
      std::format("Invalid {} size: expected {}.", key, size));
  }
  return array;
}

const osrm::json::Array& get_matrix(const osrm::json::Object& object,
                                    std::string_view key,
                                    std::size_t m_size) {
  const auto& matrix = get_as<osrm::json::Array>(get_member(object, key), key);
  if (matrix.values.size() != m_size) {
    throw RoutingException(
      std::format("Invalid {} size: expected {} rows.", key, m_size));
  }
  for (const auto& line_value : matrix.values) {
    const auto* const line = std::get_if<osrm::json::Array>(&line_value);
    if (line == nullptr || line->values.size() != m_size) {
      throw RoutingException(
        std::format("Invalid matrix row size: expected {} columns.", m_size));
    }
    for (const auto& value : line->values) {
      if (!std::holds_alternative<osrm::json::Number>(value) &&
          !std::holds_alternative<osrm::json::Null>(value)) {
        throw RoutingException("Invalid matrix value.");
      }
    }
  }
  return matrix;
}

std::string get_string_or_empty(const osrm::json::Object& object,
                                std::string_view key) {
  const auto it = object.values.find(key);
  if (it == object.values.end()) {
    return "";
  }
  const auto* const value = std::get_if<osrm::json::String>(&it->second);
  return (value == nullptr) ? "" : value->value;
}

void throw_error(const osrm::json::Object& result,
                 const std::vector<Location>& locs) {
  const std::string code = get_string_or_empty(result, "code");
  const std::string message = get_string_or_empty(result, "message");

  throw_if_snapping_error(code, message, locs);

  // Other error in response.
  throw RoutingException("libOSRM: " + code + ": " + message);
}

// Throws if libosrm reported an error, else returns its result.
std::unique_ptr<osrm::json::Object>
get_result(std::any&& response, const std::vector<Location>& locations) {
  auto [status, result] =
    std::any_cast<std::pair<osrm::Status, osrm::json::Object>>(
      std::move(response));
  if (status == osrm::Status::Error) {
    throw_error(result, locations);
  }
  return std::make_unique<osrm::json::Object>(std::move(result));
}
} // namespace

std::unique_ptr<MatrixResponse>
LibosrmHandler::parse_matrix(std::any&& response,
                             const std::vector<Location>& locations) const {
  auto result = get_result(std::move(response), locations);
  const std::size_t m_size = locations.size();
  const auto& durations = get_matrix(*result, "durations", m_size);
  const auto& distances = get_matrix(*result, "distances", m_size);
  return std::make_unique<LibosrmMatrixResponse>(std::move(result),
                                                 durations,
                                                 distances);
}

std::unique_ptr<RouteResponse>
LibosrmHandler::parse_route(std::any&& response,
                            const std::vector<Location>& locations) const {
  assert(!locations.empty());
  auto result = get_result(std::move(response), locations);

  const auto& routes =
    get_as<osrm::json::Array>(get_member(*result, "routes"), "routes");
  if (routes.values.empty()) {
    throw RoutingException("Missing route.");
  }
  const auto& route = get_as<osrm::json::Object>(routes.values[0], "route");

  const auto& legs = get_array(route, "legs", locations.size() - 1);
  for (const auto& leg_value : legs.values) {
    const auto& leg = get_as<osrm::json::Object>(leg_value, "leg value");
    if (!std::holds_alternative<osrm::json::Number>(
          get_member(leg, "duration")) ||
        !std::holds_alternative<osrm::json::Number>(
          get_member(leg, "distance"))) {
      throw RoutingException("Invalid leg value.");
    }
  }

  const auto& geometry =
    get_as<osrm::json::String>(get_member(route, "geometry"), "route geometry");

  return std::make_unique<LibosrmRouteResponse>(std::move(result),
                                                legs,
                                                geometry);
}
} // namespace vroom::routing
