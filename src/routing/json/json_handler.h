#ifndef JSON_HANDLER_H
#define JSON_HANDLER_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <cstddef>
#include <memory>
#include <vector>

#include "routing/generic_handler.h"
#include "structures/vroom/location.h"

#include "../include/rapidjson/include/rapidjson/document.h"

namespace vroom::routing {

// Parses JSON response bodies. Errors reported by the routing engine
// and the whole layout are checked here, so that responses only read
// already validated data. Every failure throws a RoutingException.
class JsonHandler : public GenericHandler {
public:
  JsonHandler() = default;

  ~JsonHandler() override = default;

  std::unique_ptr<MatrixResponse>
  parse_matrix(std::any&& response,
               const std::vector<Location>& locations) const final;

  std::unique_ptr<RouteResponse>
  parse_route(std::any&& response,
              const std::vector<Location>& locations) const final;

protected:
  // Throws if json_result describes an error.
  virtual void check_response(const rapidjson::Document& json_result,
                              const std::vector<Location>& locs,
                              Service service) const = 0;

  // Validate the layout of json_result and build the matching response.
  virtual std::unique_ptr<MatrixResponse>
  make_matrix_response(std::unique_ptr<rapidjson::Document> json_result,
                       std::size_t m_size) const = 0;

  virtual std::unique_ptr<RouteResponse>
  make_route_response(std::unique_ptr<rapidjson::Document> json_result,
                      std::size_t legs_size) const = 0;

  // Validation helpers.
  static const rapidjson::Value& get_member(const rapidjson::Value& object,
                                            const char* key);

  static const rapidjson::Value& get_array(const rapidjson::Value& object,
                                           const char* key,
                                           std::size_t size);

  // Square matrix with m_size rows and columns.
  static const rapidjson::Value& get_matrix(const rapidjson::Value& object,
                                            const char* key,
                                            std::size_t m_size);

  // Layout shared by OSRM and ORS.
  static std::unique_ptr<MatrixResponse>
  make_number_matrix_response(std::unique_ptr<rapidjson::Document> json_result,
                              std::size_t m_size);

  static std::unique_ptr<RouteResponse>
  make_legs_route_response(std::unique_ptr<rapidjson::Document> json_result,
                           const char* legs_key,
                           std::size_t legs_size);
};
} // namespace vroom::routing

#endif
