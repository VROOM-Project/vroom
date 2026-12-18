/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include "../include/polylineencoder/src/polylineencoder.h"

#include "routing/valhalla/valhalla_response.h"
#include "utils/helpers.h"

namespace vroom::routing {

namespace {
constexpr unsigned km_to_m = 1000;
constexpr unsigned polyline_precision = 5;
constexpr unsigned valhalla_polyline_precision = 6;
} // namespace

ValhallaMatrixResponse::ValhallaMatrixResponse(
  std::unique_ptr<rapidjson::Document> json_result,
  const rapidjson::Value& sources_to_targets)
  : _json_result(std::move(json_result)),
    _sources_to_targets(sources_to_targets) {
}

std::optional<std::pair<UserDuration, UserDistance>>
ValhallaMatrixResponse::get_entry(std::size_t i, std::size_t j) const {
  const rapidjson::Value& entry =
    _sources_to_targets[static_cast<rapidjson::SizeType>(i)]
                       [static_cast<rapidjson::SizeType>(j)];
  const rapidjson::Value& time = entry["time"];
  const rapidjson::Value& distance = entry["distance"];
  if (time.IsNull() || distance.IsNull()) {
    return std::nullopt;
  }
  return std::make_pair(UserDuration(time.GetUint()),
                        utils::round<UserDistance>(km_to_m *
                                                   distance.GetDouble()));
}

ValhallaRouteResponse::ValhallaRouteResponse(
  std::unique_ptr<rapidjson::Document> json_result,
  const rapidjson::Value& legs)
  : _json_result(std::move(json_result)), _legs(legs) {
}

std::size_t ValhallaRouteResponse::get_legs_size() const {
  return _legs.Size();
}

std::pair<UserDuration, UserDistance>
ValhallaRouteResponse::get_leg(std::size_t i) const {
  const rapidjson::Value& summary =
    _legs[static_cast<rapidjson::SizeType>(i)]["summary"];
  return std::make_pair(utils::round<UserDuration>(summary["time"].GetDouble()),
                        utils::round<UserDistance>(
                          km_to_m * summary["length"].GetDouble()));
}

std::string ValhallaRouteResponse::get_geometry() const {
  // Valhalla returns one polyline per route leg so we need to merge
  // them. Also taking the opportunity to adjust the encoding
  // precision as Valhalla uses 6 and we use 5 based on other routing
  // engine output. Note: getting directly a single polyline (e.g. by
  // not sending type=break for the route request) is not an option
  // since we have to force allowing u-turns in order to get a
  // geometry that is consistent with the time/distance values in
  // matrices.
  auto full_polyline =
    gepaf::PolylineEncoder<valhalla_polyline_precision>::decode(
      _legs[0]["shape"].GetString());
  for (rapidjson::SizeType i = 1; i < _legs.Size(); ++i) {
    auto decoded_pts =
      gepaf::PolylineEncoder<valhalla_polyline_precision>::decode(
        _legs[i]["shape"].GetString());

    if (!full_polyline.empty()) {
      full_polyline.pop_back();
    }
    full_polyline.insert(full_polyline.end(),
                         std::make_move_iterator(decoded_pts.begin()),
                         std::make_move_iterator(decoded_pts.end()));
  }
  gepaf::PolylineEncoder<polyline_precision> encoder;
  for (const auto& p : full_polyline) {
    encoder.addPoint(p.latitude(), p.longitude());
  }
  return encoder.encode();
}

} // namespace vroom::routing
