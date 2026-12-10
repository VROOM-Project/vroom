#ifndef VALHALLA_RESPONSE_H
#define VALHALLA_RESPONSE_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <memory>

#include "../include/rapidjson/include/rapidjson/document.h"

#include "routing/response.h"

namespace vroom::routing {

// Data is validated by ValhallaJsonHandler before construction, so
// responses only read it.

// Matrix of {"time", "distance"} objects, distances in kilometers.
class ValhallaMatrixResponse : public MatrixResponse {
  std::unique_ptr<rapidjson::Document> _json_result;
  const rapidjson::Value& _sources_to_targets;

public:
  ValhallaMatrixResponse(std::unique_ptr<rapidjson::Document> json_result,
                         const rapidjson::Value& sources_to_targets);

  std::optional<std::pair<UserDuration, UserDistance>>
  get_entry(std::size_t i, std::size_t j) const override;
};

// Legs with a summary and their own polyline.
class ValhallaRouteResponse : public RouteResponse {
  std::unique_ptr<rapidjson::Document> _json_result;
  const rapidjson::Value& _legs;

public:
  ValhallaRouteResponse(std::unique_ptr<rapidjson::Document> json_result,
                        const rapidjson::Value& legs);

  std::size_t get_legs_size() const override;

  std::pair<UserDuration, UserDistance> get_leg(std::size_t i) const override;

  std::string get_geometry() const override;
};
} // namespace vroom::routing

#endif
