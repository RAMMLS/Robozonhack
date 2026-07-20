#include "backend/http_adapter.hpp"

#include "backend/backend_response.hpp"
#include "backend/json_codec.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <charconv>
#include <cctype>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#if defined(__unix__) || defined(__APPLE__)
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace {

using robozon::backend::HttpRequestParseResult;

struct RuntimeOptions {
  std::uint16_t port {8081};
  bool once {false};
};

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

[[nodiscard]] std::optional<RuntimeOptions> parse_options(
    int argc,
    char** argv) {
  RuntimeOptions options {};

  for (int index = 1; index < argc; ++index) {
    const std::string_view argument(argv[index]);
    if (argument == "--once") {
      options.once = true;
      continue;
    }

    if (argument == "--port") {
      if (index + 1 >= argc) {
        std::cerr << "missing value after --port\n";
        return std::nullopt;
      }

      const char* port_text = argv[++index];
      const long parsed_port = std::strtol(port_text, nullptr, 10);
      if (parsed_port <= 0 || parsed_port > 65535) {
        std::cerr << "invalid port: " << port_text << '\n';
        return std::nullopt;
      }

      options.port = static_cast<std::uint16_t>(parsed_port);
      continue;
    }

    std::cerr << "unknown argument: " << argument << '\n';
    return std::nullopt;
  }

  return options;
}

#if defined(__unix__) || defined(__APPLE__)

[[nodiscard]] std::optional<std::size_t> content_length_from_headers(
    std::string_view raw_request) {
  const std::size_t header_end = raw_request.find("\r\n\r\n");
  if (header_end == std::string_view::npos) {
    return std::nullopt;
  }

  const std::string_view header_block = raw_request.substr(0, header_end);
  std::size_t cursor = 0;
  while (cursor < header_block.size()) {
    const std::size_t line_end = header_block.find("\r\n", cursor);
    const std::string_view line =
        line_end == std::string_view::npos
            ? header_block.substr(cursor)
            : header_block.substr(cursor, line_end - cursor);

    const std::size_t separator = line.find(':');
    if (separator != std::string_view::npos) {
      const std::string name = lowercase_copy(line.substr(0, separator));
      const std::string_view value = line.substr(separator + 1);
      if (name == "content-length") {
        const std::string trimmed = trim_copy(value);
        if (trimmed.empty()) {
          return std::nullopt;
        }

        std::size_t parsed_length = 0;
        const char* begin = trimmed.data();
        const char* end = trimmed.data() + trimmed.size();
        const std::from_chars_result parse_result =
            std::from_chars(begin, end, parsed_length);
        if (parse_result.ec == std::errc() && parse_result.ptr == end) {
          return parsed_length;
        }
        return std::nullopt;
      }
    }

    if (line_end == std::string_view::npos) {
      break;
    }
    cursor = line_end + 2;
  }

  return std::nullopt;
}

[[nodiscard]] std::string make_error_wire(
    const int status_code,
    std::string reason) {
  const char* status_text =
      status_code == 400 ? "Bad Request" : "Internal Server Error";
  const robozon::backend::HttpResponse response {
      .status_code = status_code,
      .status_text = status_text,
      .content_type = "application/json",
      .body = robozon::backend::to_json(
          robozon::backend::invalid_backend_response(std::move(reason))),
  };
  return robozon::backend::serialize_http_response(response);
}

[[nodiscard]] std::optional<std::string> read_http_request(
    const int client_fd) {
  std::string raw_request;
  raw_request.reserve(4096);

  char buffer[2048];
  while (true) {
    const ssize_t received =
        ::recv(client_fd, buffer, sizeof(buffer), 0);
    if (received < 0) {
      std::perror("recv");
      return std::nullopt;
    }

    if (received == 0) {
      if (raw_request.empty()) {
        return std::nullopt;
      }
      return raw_request;
    }

    raw_request.append(buffer, static_cast<std::size_t>(received));

    const std::size_t header_end = raw_request.find("\r\n\r\n");
    if (header_end == std::string::npos) {
      continue;
    }

    const std::optional<std::size_t> expected_body_size =
        content_length_from_headers(raw_request);
    if (!expected_body_size.has_value()) {
      if (raw_request.size() == header_end + 4) {
        return raw_request;
      }
      continue;
    }

    const std::size_t actual_body_size =
        raw_request.size() - header_end - 4;
    if (actual_body_size >= *expected_body_size) {
      return raw_request.substr(
          0, header_end + 4 + *expected_body_size);
    }
  }
}

[[nodiscard]] int open_listen_socket(const std::uint16_t port) {
  const int listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (listen_fd < 0) {
    std::perror("socket");
    return -1;
  }

  const int reuse = 1;
  if (::setsockopt(
          listen_fd,
          SOL_SOCKET,
          SO_REUSEADDR,
          &reuse,
          sizeof(reuse)) != 0) {
    std::perror("setsockopt");
    ::close(listen_fd);
    return -1;
  }

  sockaddr_in address {};
  address.sin_family = AF_INET;
  address.sin_port = htons(port);
  address.sin_addr.s_addr = htonl(INADDR_ANY);

  if (::bind(
          listen_fd,
          reinterpret_cast<const sockaddr*>(&address),
          sizeof(address)) != 0) {
    std::perror("bind");
    ::close(listen_fd);
    return -1;
  }

  if (::listen(listen_fd, 16) != 0) {
    std::perror("listen");
    ::close(listen_fd);
    return -1;
  }

  return listen_fd;
}

void serve_loop(const RuntimeOptions& options) {
  const int listen_fd = open_listen_socket(options.port);
  if (listen_fd < 0) {
    std::exit(1);
  }

  std::cout << "backend_http_server listening on port " << options.port
            << '\n';

  const robozon::backend::RoutingPolicy policy {};
  const robozon::backend::StageLayout layout {};
  const robozon::backend::TimingParameters timing {};

  bool keep_running = true;
  while (keep_running) {
    const int client_fd = ::accept(listen_fd, nullptr, nullptr);
    if (client_fd < 0) {
      std::perror("accept");
      break;
    }

    const std::optional<std::string> raw_request = read_http_request(client_fd);
    std::string wire;
    if (!raw_request.has_value()) {
      wire = make_error_wire(400, "failed to read HTTP request");
    } else {
      const HttpRequestParseResult parsed =
          robozon::backend::parse_http_request(*raw_request);
      if (!parsed.request.has_value()) {
        wire = make_error_wire(400, parsed.error);
      } else {
        const robozon::backend::HttpResponse response =
            robozon::backend::handle_http_request(
                *parsed.request, policy, layout, timing);
        wire = robozon::backend::serialize_http_response(response);
      }
    }

    const char* bytes = wire.data();
    std::size_t remaining = wire.size();
    while (remaining > 0) {
      const ssize_t written =
          ::send(client_fd, bytes, remaining, 0);
      if (written < 0) {
        std::perror("send");
        break;
      }
      bytes += written;
      remaining -= static_cast<std::size_t>(written);
    }

    ::close(client_fd);
    keep_running = !options.once;
  }

  ::close(listen_fd);
}

#endif

}  // namespace

int main(int argc, char** argv) {
  const std::optional<RuntimeOptions> options = parse_options(argc, argv);
  if (!options.has_value()) {
    return 1;
  }

#if defined(__unix__) || defined(__APPLE__)
  serve_loop(*options);
  return 0;
#else
  (void)argc;
  (void)argv;
  std::cerr << "backend_http_server is supported only on Unix-like platforms\n";
  return 1;
#endif
}
