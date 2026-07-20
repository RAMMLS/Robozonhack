#include "backend/http_adapter.hpp"

#include "backend/backend_response.hpp"
#include "backend/json_codec.hpp"
#include "backend/pipeline.hpp"

#include <charconv>
#include <cctype>
#include <cstddef>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace robozon::backend {
namespace {

[[nodiscard]] std::string trim_copy(std::string_view value) {
  std::size_t start = 0;
  while (start < value.size() &&
         std::isspace(static_cast<unsigned char>(value[start])) != 0) {
    ++start;
  }

  std::size_t end = value.size();
  while (end > start &&
         std::isspace(static_cast<unsigned char>(value[end - 1])) != 0) {
    --end;
  }

  return std::string {value.substr(start, end - start)};
}

[[nodiscard]] std::string lowercase_copy(std::string_view value) {
  std::string result;
  result.reserve(value.size());
  for (const char character : value) {
    result.push_back(static_cast<char>(
        std::tolower(static_cast<unsigned char>(character))));
  }
  return result;
}

[[nodiscard]] bool starts_with_case_insensitive(
    std::string_view value,
    std::string_view prefix) {
  if (value.size() < prefix.size()) {
    return false;
  }

  for (std::size_t index = 0; index < prefix.size(); ++index) {
    if (std::tolower(static_cast<unsigned char>(value[index])) !=
        std::tolower(static_cast<unsigned char>(prefix[index]))) {
      return false;
    }
  }
  return true;
}

[[nodiscard]] std::vector<std::string_view> split_lines(
    std::string_view text) {
  std::vector<std::string_view> lines;

  std::size_t cursor = 0;
  while (cursor <= text.size()) {
    const std::size_t line_end = text.find("\r\n", cursor);
    if (line_end == std::string_view::npos) {
      lines.push_back(text.substr(cursor));
      break;
    }

    lines.push_back(text.substr(cursor, line_end - cursor));
    cursor = line_end + 2;

    if (cursor == text.size()) {
      lines.emplace_back();
      break;
    }
  }

  return lines;
}

[[nodiscard]] bool parse_content_length(
    std::string_view value,
    std::size_t& content_length) {
  const std::string trimmed = trim_copy(value);
  if (trimmed.empty()) {
    return false;
  }

  content_length = 0;
  const char* begin = trimmed.data();
  const char* end = trimmed.data() + trimmed.size();
  const std::from_chars_result parse_result =
      std::from_chars(begin, end, content_length);
  return parse_result.ec == std::errc() && parse_result.ptr == end;
}

[[nodiscard]] const char* status_text_for_code(const int status_code) {
  switch (status_code) {
    case 200:
      return "OK";
    case 400:
      return "Bad Request";
    case 404:
      return "Not Found";
    case 405:
      return "Method Not Allowed";
    case 415:
      return "Unsupported Media Type";
    default:
      return "Internal Server Error";
  }
}

[[nodiscard]] HttpResponse make_error_response(
    const int status_code,
    std::string reason) {
  return HttpResponse {
      .status_code = status_code,
      .status_text = status_text_for_code(status_code),
      .content_type = "application/json",
      .body = to_json(invalid_backend_response(std::move(reason))),
  };
}

}  // namespace

HttpRequestParseResult parse_http_request(std::string_view raw_request) {
  const std::size_t header_end = raw_request.find("\r\n\r\n");
  if (header_end == std::string_view::npos) {
    return HttpRequestParseResult {.error = "missing HTTP header terminator"};
  }

  const std::string_view header_block = raw_request.substr(0, header_end);
  const std::string_view body =
      raw_request.substr(header_end + 4, raw_request.size() - header_end - 4);
  const std::vector<std::string_view> lines = split_lines(header_block);
  if (lines.empty() || lines.front().empty()) {
    return HttpRequestParseResult {.error = "missing HTTP request line"};
  }

  const std::string request_line(lines.front());
  const std::size_t first_space = request_line.find(' ');
  const std::size_t second_space = request_line.find(' ', first_space + 1);
  if (first_space == std::string::npos || second_space == std::string::npos) {
    return HttpRequestParseResult {.error = "invalid HTTP request line"};
  }

  HttpRequest request {};
  request.method = request_line.substr(0, first_space);
  request.target =
      request_line.substr(first_space + 1, second_space - first_space - 1);
  const std::string_view http_version =
      std::string_view(request_line).substr(second_space + 1);

  if (request.method.empty() || request.target.empty()) {
    return HttpRequestParseResult {.error = "invalid HTTP request line"};
  }

  if (http_version != "HTTP/1.1" && http_version != "HTTP/1.0") {
    return HttpRequestParseResult {
        .error = "unsupported HTTP version in request line"};
  }

  std::optional<std::size_t> content_length;
  for (std::size_t index = 1; index < lines.size(); ++index) {
    const std::string_view line = lines[index];
    if (line.empty()) {
      continue;
    }

    const std::size_t separator = line.find(':');
    if (separator == std::string_view::npos) {
      return HttpRequestParseResult {.error = "invalid HTTP header line"};
    }

    const std::string header_name = lowercase_copy(line.substr(0, separator));
    const std::string header_value = trim_copy(line.substr(separator + 1));

    if (header_name == "content-type") {
      request.content_type = header_value;
    } else if (header_name == "content-length") {
      std::size_t parsed_length = 0;
      if (!parse_content_length(header_value, parsed_length)) {
        return HttpRequestParseResult {
            .error = "invalid Content-Length header"};
      }
      content_length = parsed_length;
    }
  }

  if (content_length.has_value() && body.size() != *content_length) {
    return HttpRequestParseResult {
        .error = "HTTP body size does not match Content-Length"};
  }

  request.body = std::string {body};
  return HttpRequestParseResult {.request = std::move(request)};
}

HttpResponse handle_http_request(
    const HttpRequest& request,
    const RoutingPolicy& policy,
    const StageLayout& layout,
    const TimingParameters& timing) {
  if (request.method != "POST") {
    return make_error_response(405, "only POST method is supported");
  }

  if (request.target != "/predict") {
    return make_error_response(404, "only /predict endpoint is supported");
  }

  if (!request.content_type.empty() &&
      !starts_with_case_insensitive(
          request.content_type, "application/json")) {
    return make_error_response(
        415, "Content-Type must be application/json");
  }

  const BackendResponse response =
      process_prediction_json(request.body, policy, layout, timing);
  const int status_code =
      response.status == DecisionStatus::invalid_input ? 400 : 200;

  return HttpResponse {
      .status_code = status_code,
      .status_text = status_text_for_code(status_code),
      .content_type = "application/json",
      .body = to_json(response),
  };
}

std::string serialize_http_response(const HttpResponse& response) {
  std::string wire;
  wire.reserve(response.body.size() + 128);
  wire.append("HTTP/1.1 ");
  wire.append(std::to_string(response.status_code));
  wire.push_back(' ');
  wire.append(response.status_text);
  wire.append("\r\nContent-Type: ");
  wire.append(response.content_type);
  wire.append("\r\nContent-Length: ");
  wire.append(std::to_string(response.body.size()));
  wire.append("\r\nConnection: close\r\n\r\n");
  wire.append(response.body);
  return wire;
}

}  // namespace robozon::backend
