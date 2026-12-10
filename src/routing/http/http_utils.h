#ifndef HTTP_UTILS_H
#define HTTP_UTILS_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <string>

#include "structures/typedefs.h"

namespace vroom::routing {
constexpr int COORDINATES_PRECISION = 6;

std::string build_post_query(const std::string& path,
                             const std::string& body,
                             const Server& server);

std::string build_get_query(const std::string& path,
                            const std::string& body,
                            const Server& server);

// Sends query to server and returns the JSON document found in the
// response, i.e. from its first '{' to its last '}'.
std::string run_query(const std::string& query, const Server& server);
} // namespace vroom::routing

#endif
