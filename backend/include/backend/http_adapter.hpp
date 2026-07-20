#pragma once

#include "backend/types.hpp"

#include <optional>
#include <string>
#include <string_view>

namespace robozon::backend {

struct HttpRequest {
  std::string method;
  std::string target;
  std::string content_type;
  std::string body;
};

struct HttpResponse {
  int status_code {500};
  std::string status_text {"Internal Server Error"};
  std::string content_type {"application/json"};
  std::string body;
};

struct HttpRequestParseResult {
  std::optional<HttpRequest> request;
  std::string error;
};

[[nodiscard]] HttpRequestParseResult parse_http_request(
    std::string_view raw_request);

[[nodiscard]] HttpResponse handle_http_request(
    const HttpRequest& request,
    const RoutingPolicy& policy,
    const StageLayout& layout,
    const TimingParameters& timing);

[[nodiscard]] std::string serialize_http_response(
    const HttpResponse& response);

}  // namespace robozon::backend
