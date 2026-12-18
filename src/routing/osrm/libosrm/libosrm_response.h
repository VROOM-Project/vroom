#ifndef LIBOSRM_RESPONSE_H
#define LIBOSRM_RESPONSE_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <memory>

#include "osrm/json_container.hpp"
#include "routing/response.h"

namespace vroom::routing {

// Data is validated by LibosrmHandler before construction, so
// responses only read it.
//
// The result is held by std::unique_ptr so that the references to its
// content, taken by the handler during validation, stay valid: nothing
// guarantees they would survive moving the object itself. Moving it
// and binding the references in the constructor would also work, but
// would repeat the key lookups already done by the handler.

// Matrices of numbers, null meaning no route found.
class LibosrmMatrixResponse : public MatrixResponse {
  std::unique_ptr<osrm::json::Object> _result;
  const osrm::json::Array& _durations;
  const osrm::json::Array& _distances;

public:
  LibosrmMatrixResponse(std::unique_ptr<osrm::json::Object> result,
                        const osrm::json::Array& durations,
                        const osrm::json::Array& distances);

  std::optional<std::pair<UserDuration, UserDistance>>
  get_entry(std::size_t i, std::size_t j) const override;
};

// Legs with duration and distance keys, plus an encoded polyline.
class LibosrmRouteResponse : public RouteResponse {
  std::unique_ptr<osrm::json::Object> _result;
  const osrm::json::Array& _legs;
  const osrm::json::String& _geometry;

public:
  LibosrmRouteResponse(std::unique_ptr<osrm::json::Object> result,
                       const osrm::json::Array& legs,
                       const osrm::json::String& geometry);

  std::size_t get_legs_size() const override;

  std::pair<UserDuration, UserDistance> get_leg(std::size_t i) const override;

  std::string get_geometry() const override;
};

} // namespace vroom::routing

#endif
