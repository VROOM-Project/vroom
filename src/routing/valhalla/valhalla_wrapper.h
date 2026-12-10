#ifndef VALHALLA_WRAPPER_H
#define VALHALLA_WRAPPER_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "../include/rapidjson/include/rapidjson/document.h"

#include "routing/http/http_wrapper.h"

namespace vroom::routing {

class ValhallaWrapper : public HttpWrapper {
private:
  // Empty sources or destinations means using all locations.
  rapidjson::Document
  build_matrix_body(const std::vector<Location>& locations) const;

  rapidjson::Document
  build_route_body(const std::vector<Location>& locations) const;

  std::string build_query(const std::vector<Location>& locations,
                          Service service) const override;

public:
  ValhallaWrapper(const std::string& profile, const Server& server);
};

} // namespace vroom::routing

#endif
