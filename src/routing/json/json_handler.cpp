/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <format>
#include <string>

#include "routing/json/json_handler.h"
#include "routing/json/json_response.h"
#include "utils/exception.h"

namespace vroom::routing {

namespace {
std::unique_ptr<rapidjson::Document> parse_json(std::any&& response) {
  const auto body = std::any_cast<std::string>(std::move(response));
  auto j_result = std::make_unique<rapidjson::Document>();
  j_result->Parse(body.c_str());
  if (j_result->HasParseError()) {
    throw RoutingException("Failed to parse routing response.");
  }
  return j_result;
}
} // namespace

std::unique_ptr<MatrixResponse>
JsonHandler::parse_matrix(std::any&& response,
                          const std::vector<Location>& locations) const {
  auto json_result = parse_json(std::move(response));
  this->check_response(*json_result, locations, Service::MATRIX);
  return this->make_matrix_response(std::move(json_result), locations.size());
}

std::unique_ptr<RouteResponse>
JsonHandler::parse_route(std::any&& response,
                         const std::vector<Location>& locations) const {
  assert(!locations.empty());
  auto json_result = parse_json(std::move(response));
  this->check_response(*json_result, locations, Service::ROUTE);
  return this->make_route_response(std::move(json_result),
                                   locations.size() - 1);
}

const rapidjson::Value& JsonHandler::get_member(const rapidjson::Value& object,
                                                const char* key) {
  if (!object.IsObject() || !object.HasMember(key)) {
    throw RoutingException(std::format("Missing {}.", key));
  }
  return object[key];
}

const rapidjson::Value& JsonHandler::get_array(const rapidjson::Value& object,
                                               const char* key,
                                               std::size_t size) {
  const rapidjson::Value& array = get_member(object, key);
  if (!array.IsArray() || array.Size() != size) {
    throw RoutingException(
      std::format("Invalid {} size: expected {}.", key, size));
  }
  return array;
}

const rapidjson::Value& JsonHandler::get_matrix(const rapidjson::Value& object,
                                                const char* key,
                                                std::size_t m_size) {
  const rapidjson::Value& matrix = get_member(object, key);
  if (!matrix.IsArray() || matrix.Size() != m_size) {
    throw RoutingException(
      std::format("Invalid {} size: expected {} rows.", key, m_size));
  }
  for (const auto& line : matrix.GetArray()) {
    if (!line.IsArray() || line.Size() != m_size) {
      throw RoutingException(
        std::format("Invalid matrix row size: expected {} columns.", m_size));
    }
  }
  return matrix;
}

std::unique_ptr<MatrixResponse> JsonHandler::make_number_matrix_response(
  std::unique_ptr<rapidjson::Document> json_result,
  std::size_t m_size) {
  const rapidjson::Value& durations =
    get_matrix(*json_result, "durations", m_size);
  const rapidjson::Value& distances =
    get_matrix(*json_result, "distances", m_size);
  // Null values are allowed and mean that no route was found.
  for (const auto* matrix : {&durations, &distances}) {
    for (const auto& line : matrix->GetArray()) {
      for (const auto& value : line.GetArray()) {
        if (!value.IsNull() && !value.IsNumber()) {
          throw RoutingException("Invalid matrix value.");
        }
      }
    }
  }
  return std::make_unique<JsonMatrixResponse>(std::move(json_result),
                                              durations,
                                              distances);
}

std::unique_ptr<RouteResponse> JsonHandler::make_legs_route_response(
  std::unique_ptr<rapidjson::Document> json_result,
  const char* legs_key,
  std::size_t legs_size) {
  const rapidjson::Value& routes = get_member(*json_result, "routes");
  if (!routes.IsArray() || routes.Empty()) {
    throw RoutingException("Missing route.");
  }
  const rapidjson::Value& route = routes[0];
  const rapidjson::Value& legs = get_array(route, legs_key, legs_size);
  for (const auto& leg : legs.GetArray()) {
    if (!get_member(leg, "duration").IsNumber() ||
        !get_member(leg, "distance").IsNumber()) {
      throw RoutingException("Invalid leg value.");
    }
  }
  const rapidjson::Value& geometry = get_member(route, "geometry");
  if (!geometry.IsString()) {
    throw RoutingException("Invalid route geometry.");
  }
  return std::make_unique<JsonRouteResponse>(std::move(json_result),
                                             legs,
                                             geometry);
}
} // namespace vroom::routing
