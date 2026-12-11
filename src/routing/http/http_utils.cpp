/*

This file is part of VROOM.

Copyright (c) 2015-2025, Julien Coupey.
All rights reserved (see LICENSE).

*/

#include <string_view>

#include <asio.hpp>
#include <asio/ssl.hpp>

#include "routing/http/http_utils.h"
#include "utils/exception.h"

using asio::ip::tcp;

namespace vroom::routing {
namespace {

constexpr int BUFFER_SIZE = 512;
constexpr std::string_view HTTPS_PORT = "443";

void set_response(auto& socket, std::string& response) {
  std::array<char, BUFFER_SIZE> buf;
  std::error_code error;
  for (;;) {
    const std::size_t len = socket.read_some(asio::buffer(buf), error);
    response.append(buf.data(), len); // NOLINT
    if (error == asio::error::eof) {
      // Connection closed cleanly.
      break;
    }
    if (error) {
      throw std::system_error(error);
    }
  }
}

std::string send_then_receive(const std::string& query, const Server& server) {
  std::string response;
  try {
    asio::io_context io_context;
    tcp::resolver r(io_context);
    tcp::socket s(io_context);
    asio::connect(s, r.resolve(server.host, server.port));
    asio::write(s, asio::buffer(query));
    set_response(s, response);
  } catch (std::system_error&) {
    throw RoutingException("Failed to connect to " + server.host + ":" +
                           server.port);
  }
  return response;
}

std::string ssl_send_then_receive(const std::string& query,
                                  const Server& server) {
  std::string response;
  try {
    asio::io_context io_context;
    asio::ssl::context ctx(asio::ssl::context::method::sslv23_client);
    asio::ssl::stream<asio::ip::tcp::socket> ssock(io_context, ctx);
    tcp::resolver r(io_context);
    asio::connect(ssock.lowest_layer(), r.resolve(server.host, server.port));
    ssock.handshake(asio::ssl::stream_base::handshake_type::client);
    asio::write(ssock, asio::buffer(query));
    set_response(ssock, response);
  } catch (std::system_error&) {
    throw RoutingException("Failed to connect to " + server.host + ":" +
                           server.port);
  }
  return response;
}

std::string extract_json(const std::string& response) {
  auto start = response.find('{'); // Removing headers.
  if (start == std::string::npos) {
    throw RoutingException("Invalid routing response: " + response);
  }
  auto end = response.rfind('}');
  if (end == std::string::npos) {
    throw RoutingException("Invalid routing response: " + response);
  }
  return response.substr(start, end - start + 1);
}
} // namespace

std::string build_post_query(const std::string& path,
                             const std::string& body,
                             const Server& server) {
  std::string query = "POST /" + server.path + path + " HTTP/1.0\r\n";
  query += "Accept: */*\r\n";
  query += "Content-Type: application/json\r\n";
  query += std::format("Content-Length: {}\r\n", body.size());
  query += "Host: " + server.host + ":" + server.port + "\r\n";
  query += "Connection: close\r\n";
  query += "\r\n" + body;
  return query;
}

std::string build_get_query(const std::string& path,
                            const std::string& body,
                            const Server& server) {
  std::string query = "GET /" + server.path + path;
  query += body;
  query += " HTTP/1.1\r\n";
  query += "Host: " + server.host + "\r\n";
  query += "Accept: */*\r\n";
  query += "Connection: close\r\n\r\n";
  return query;
}

std::string run_query(const std::string& query, const Server& server) {
  const std::string response = (server.port == HTTPS_PORT)
                                 ? ssl_send_then_receive(query, server)
                                 : send_then_receive(query, server);
  return extract_json(response);
}
} // namespace vroom::routing
