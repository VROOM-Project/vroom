#ifndef JSON_RESPONSE_H
#define JSON_RESPONSE_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <memory>

#include "../include/rapidjson/include/rapidjson/document.h"

#include "routing/response.h"

namespace vroom::routing {

// Layout shared by OSRM and ORS. Data is validated by the handler
// before construction, so responses only read it.
//
// The document is held by std::unique_ptr so that the references to its
// content, taken by the handler during validation, stay valid: nothing
// guarantees they would survive moving the object itself. Moving it
// and binding the references in the constructor would also work, but
// would repeat the key lookups already done by the handler.

// Matrices of numbers, null meaning no route found.
class JsonMatrixResponse : public MatrixResponse {
  std::unique_ptr<rapidjson::Document> _json_result;
  const rapidjson::Value& _durations;
  const rapidjson::Value& _distances;

public:
  JsonMatrixResponse(std::unique_ptr<rapidjson::Document> json_result,
                     const rapidjson::Value& durations,
                     const rapidjson::Value& distances);

  std::optional<std::pair<UserDuration, UserDistance>>
  get_entry(std::size_t i, std::size_t j) const override;
};

// Legs with duration and distance keys, plus an encoded polyline.
class JsonRouteResponse : public RouteResponse {
  std::unique_ptr<rapidjson::Document> _json_result;
  const rapidjson::Value& _legs;
  const rapidjson::Value& _geometry;

public:
  JsonRouteResponse(std::unique_ptr<rapidjson::Document> json_result,
                    const rapidjson::Value& legs,
                    const rapidjson::Value& geometry);

  std::size_t get_legs_size() const override;

  std::pair<UserDuration, UserDistance> get_leg(std::size_t i) const override;

  std::string get_geometry() const override;
};
} // namespace vroom::routing

#endif
