#ifndef WRAPPER_H
#define WRAPPER_H

/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <memory>
#include <mutex>
#include <thread>
#include <vector>

#include "routing/generic_handler.h"
#include "routing/response.h"
#include "structures/generic/matrix.h"
#include "structures/vroom/location.h"
#include "structures/vroom/matrices.h"
#include "structures/vroom/solution/route.h"
#include "structures/vroom/vehicle.h"
#include "utils/exception.h"

namespace vroom::routing {

class Wrapper {
protected:
  std::unique_ptr<GenericHandler> _response_handler;

public:
  std::string profile;

  Matrices
  get_sparse_matrices(const std::vector<Location>& locs,
                      const std::vector<Vehicle>& vehicles,
                      const std::vector<Job>& jobs,
                      std::vector<std::string>& vehicles_geometry) const {
    const std::size_t m_size = locs.size();
    Matrices m(m_size);
    std::exception_ptr ep = nullptr;
    std::mutex ep_m;
    std::mutex matrix_m;
    auto run_on_vehicle_at_rank =
      [this, &vehicles, &jobs, &matrix_m, &m, &vehicles_geometry, &ep_m, &ep](
        Index v_rank) {
        try {
          const Vehicle& v = vehicles[v_rank];
          std::vector<Location> route_locs;
          route_locs.reserve(v.steps.size());
          bool has_job_steps = false;
          if (v.has_start()) {
            route_locs.push_back(v.start.value());
          }
          for (const auto& step : v.steps) {
            if (step.type == STEP_TYPE::JOB) {
              has_job_steps = true;
              route_locs.push_back(jobs[step.rank].location);
            }
          }
          if (v.has_end()) {
            route_locs.push_back(v.end.value());
          }
          if (has_job_steps) {
            assert(route_locs.size() >= 2);

            this->update_sparse_matrix(route_locs,
                                       m,
                                       matrix_m,
                                       vehicles_geometry[v_rank]);
          }
        } catch (...) {
          const std::scoped_lock<std::mutex> lock(ep_m);
          ep = std::current_exception();
        }
      };
    std::vector<std::jthread> vehicles_threads;
    vehicles_threads.reserve(vehicles.size());

    for (Index v_rank = 0; v_rank < vehicles.size(); ++v_rank) {
      if (vehicles[v_rank].profile == this->profile) {
        vehicles_threads.emplace_back(run_on_vehicle_at_rank, v_rank);
      }
    }
    for (auto& t : vehicles_threads) {
      t.join();
    }
    if (ep != nullptr) {
      std::rethrow_exception(ep);
    }
    return m;
  };

  virtual Matrices get_matrices(const std::vector<Location>& locs) const {
    const std::unique_ptr<MatrixResponse> m_r = this->get_matrix(locs);
    size_t m_size = locs.size();
    Matrices m(m_size);
    std::vector<unsigned> nb_unfound_from_loc(m_size, 0);
    std::vector<unsigned> nb_unfound_to_loc(m_size, 0);
    for (size_t i = 0; i < m_size; ++i) {
      for (size_t j = 0; j < m_size; ++j) {
        std::optional<std::pair<UserDuration, UserDistance>> duration_distance =
          m_r->get_entry(i, j);
        if (!duration_distance) {
          ++nb_unfound_from_loc[i];
          ++nb_unfound_to_loc[j];
        } else {
          m.durations[i][j] = duration_distance->first;
          m.distances[i][j] = duration_distance->second;
        }
      }
    }
    check_unfound(locs, nb_unfound_from_loc, nb_unfound_to_loc);
    return m;
  }

  // Updates matrices with data from a single route request and stores
  // corresponding route geometry.
  virtual void update_sparse_matrix(const std::vector<Location>& route_locs,
                                    Matrices& m,
                                    std::mutex& matrix_m,
                                    std::string& vehicle_geometry) const {
    const std::unique_ptr<RouteResponse> r = this->get_route(route_locs);
    size_t legs_size = r->get_legs_size();
    for (size_t i = 0; i < legs_size; ++i) {
      const auto [duration, distance] = r->get_leg(i);
      const std::scoped_lock<std::mutex> lock(matrix_m);
      m.durations[route_locs[i].index()][route_locs[i + 1].index()] = duration;
      m.distances[route_locs[i].index()][route_locs[i + 1].index()] = distance;
    }
    vehicle_geometry = r->get_geometry();
  }

  virtual void add_geometry(Route& route) const {
    // Ordering locations for the given steps, excluding
    // breaks.
    std::vector<Location> non_break_locations;
    non_break_locations.reserve(route.steps.size());
    for (const auto& step : route.steps) {
      if (step.step_type != STEP_TYPE::BREAK) {
        assert(step.location.has_value());
        non_break_locations.push_back(step.location.value());
      }
    }
    assert(!non_break_locations.empty());
    const std::unique_ptr<RouteResponse> r =
      this->get_route(non_break_locations);
    route.geometry = r->get_geometry();
  }

  virtual ~Wrapper() = default;

protected:
  explicit Wrapper(std::string profile, std::unique_ptr<GenericHandler> handler)
    : _response_handler(std::move(handler)), profile(std::move(profile)) {
  }

  static void check_unfound(const std::vector<Location>& locs,
                            const std::vector<unsigned>& nb_unfound_from_loc,
                            const std::vector<unsigned>& nb_unfound_to_loc) {
    assert(nb_unfound_from_loc.size() == nb_unfound_to_loc.size());
    unsigned max_unfound_routes_for_a_loc = 0;
    unsigned error_loc = 0; // Initial value never actually used.
    std::string error_direction;
    // Finding the "worst" location for unfound routes.
    for (unsigned i = 0; i < nb_unfound_from_loc.size(); ++i) {
      if (nb_unfound_from_loc[i] > max_unfound_routes_for_a_loc) {
        max_unfound_routes_for_a_loc = nb_unfound_from_loc[i];
        error_loc = i;
        error_direction = "from ";
      }
      if (nb_unfound_to_loc[i] > max_unfound_routes_for_a_loc) {
        max_unfound_routes_for_a_loc = nb_unfound_to_loc[i];
        error_loc = i;
        error_direction = "to ";
      }
    }
    if (max_unfound_routes_for_a_loc > 0) {
      std::string error_msg = "Unfound route(s) ";
      error_msg += error_direction;
      error_msg += std::format("location [{:.6f},{:.6f}]",
                               locs[error_loc].lon(),
                               locs[error_loc].lat());

      throw RoutingException(error_msg);
    }
  }

  virtual std::unique_ptr<RouteResponse>
  get_route(const std::vector<Location>& locations) const = 0;

  virtual std::unique_ptr<MatrixResponse>
  get_matrix(const std::vector<Location>& locations) const = 0;
};

} // namespace vroom::routing

#endif
