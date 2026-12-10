#ifndef LIBOSRM_WRAPPER_H
#define LIBOSRM_WRAPPER_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "osrm/engine_config.hpp"
#include "osrm/osrm.hpp"
#include "routing/wrapper.h"

namespace vroom::routing {

class LibosrmWrapper : public Wrapper {
private:
  osrm::EngineConfig _config;
  const osrm::OSRM _osrm;

  static osrm::EngineConfig get_config(const std::string& profile);

  std::pair<osrm::Status, osrm::json::Object>
  run_table_query(const std::vector<Location>& locations) const;

  std::pair<osrm::Status, osrm::json::Object>
  run_route_query(const std::vector<Location>& locations) const;

  std::unique_ptr<RouteResponse>
  get_route(const std::vector<Location>& locations) const override;

  std::unique_ptr<MatrixResponse>
  get_matrix(const std::vector<Location>& locations) const override;

public:
  explicit LibosrmWrapper(const std::string& profile);
};

} // namespace vroom::routing

#endif
