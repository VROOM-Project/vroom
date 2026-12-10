#ifndef OSRM_POST_WRAPPER_H
#define OSRM_POST_WRAPPER_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "../include/rapidjson/include/rapidjson/document.h"

#include "routing/http/http_wrapper.h"

namespace vroom::routing {

class OsrmPostWrapper : public HttpWrapper {
private:
  std::string build_query(const std::vector<Location>& locations,
                          Service service) const override;

  rapidjson::Document
  build_request_rapidjson_body(const std::vector<Location>& locations,
                               Service service) const;

public:
  OsrmPostWrapper(const std::string& profile, const Server& server);
};

} // namespace vroom::routing

#endif
