#ifndef HTTP_WRAPPER_H
#define HTTP_WRAPPER_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "routing/wrapper.h"
#include "structures/typedefs.h"

namespace vroom::routing {

// Transport layer: builds and sends queries, then hands the JSON
// document extracted from the response to the handler.
class HttpWrapper : public Wrapper {
protected:
  const Server _server;
  const std::string _matrix_service;
  const std::string _route_service;

  HttpWrapper(const std::string& profile,
              Server server,
              std::string matrix_service,
              std::string route_service,
              std::unique_ptr<GenericHandler> handler);

  // Name of the service in query paths.
  const std::string& service_name(Service service) const;

  virtual std::string build_query(const std::vector<Location>& locations,
                                  Service service) const = 0;

  std::unique_ptr<RouteResponse>
  get_route(const std::vector<Location>& locations) const override;

  std::unique_ptr<MatrixResponse>
  get_matrix(const std::vector<Location>& locations) const override;
};

} // namespace vroom::routing

#endif
