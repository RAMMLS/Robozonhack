#include "backend/json_codec.hpp"

#include "backend/input_adapter.hpp"

#include <cctype>
#include <cstdlib>
#include <iomanip>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>

namespace robozon::backend {

namespace {

struct JsonValue {
  enum class Type {
    null_value,
    boolean,
    number,
    string,
    object,
  };

  using Object = std::map<std::string, JsonValue>;

  Type type {Type::null_value};
  bool boolean_value {false};
  double number_value {0.0};
  std::string string_value;
  Object object_value;
};

struct JsonParseState {
  std::string_view text;
  std::size_t position {0};
  std::string error;
};

void skip_whitespace(JsonParseState& state) {
  while (state.position < state.text.size() &&
         std::isspace(static_cast<unsigned char>(state.text[state.position])) != 0) {
    ++state.position;
  }
}

bool consume(JsonParseState& state, char expected) {
  skip_whitespace(state);
  if (state.position >= state.text.size() || state.text[state.position] != expected) {
    return false;
  }
  ++state.position;
  return true;
}

void set_error(JsonParseState& state, std::string message) {
  if (state.error.empty()) {
    std::ostringstream stream;
    stream << message << " at position " << state.position;
    state.error = stream.str();
  }
}

std::optional<std::string> parse_string(JsonParseState& state) {
  skip_whitespace(state);
  if (state.position >= state.text.size() || state.text[state.position] != '"') {
    set_error(state, "expected string");
    return std::nullopt;
  }

  ++state.position;
  std::string result;

  while (state.position < state.text.size()) {
    const char current = state.text[state.position++];
    if (current == '"') {
      return result;
    }
    if (current == '\\') {
      if (state.position >= state.text.size()) {
        set_error(state, "unterminated escape sequence");
        return std::nullopt;
      }

      const char escaped = state.text[state.position++];
      switch (escaped) {
        case '"':
        case '\\':
        case '/':
          result.push_back(escaped);
          break;
        case 'b':
          result.push_back('\b');
          break;
        case 'f':
          result.push_back('\f');
          break;
        case 'n':
          result.push_back('\n');
          break;
        case 'r':
          result.push_back('\r');
          break;
        case 't':
          result.push_back('\t');
          break;
        default:
          set_error(state, "unsupported escape sequence");
          return std::nullopt;
      }
      continue;
    }

    result.push_back(current);
  }

  set_error(state, "unterminated string");
  return std::nullopt;
}

std::optional<double> parse_number(JsonParseState& state) {
  skip_whitespace(state);
  const std::size_t start = state.position;

  if (state.position < state.text.size() &&
      (state.text[state.position] == '-' || state.text[state.position] == '+')) {
    ++state.position;
  }

  bool has_digits = false;
  while (state.position < state.text.size() &&
         std::isdigit(static_cast<unsigned char>(state.text[state.position])) != 0) {
    has_digits = true;
    ++state.position;
  }

  if (state.position < state.text.size() && state.text[state.position] == '.') {
    ++state.position;
    while (state.position < state.text.size() &&
           std::isdigit(static_cast<unsigned char>(state.text[state.position])) != 0) {
      has_digits = true;
      ++state.position;
    }
  }

  if (state.position < state.text.size() &&
      (state.text[state.position] == 'e' || state.text[state.position] == 'E')) {
    ++state.position;
    if (state.position < state.text.size() &&
        (state.text[state.position] == '-' || state.text[state.position] == '+')) {
      ++state.position;
    }
    while (state.position < state.text.size() &&
           std::isdigit(static_cast<unsigned char>(state.text[state.position])) != 0) {
      has_digits = true;
      ++state.position;
    }
  }

  if (!has_digits) {
    set_error(state, "expected number");
    return std::nullopt;
  }

  const std::string token {state.text.substr(start, state.position - start)};
  char* end_ptr = nullptr;
  const double value = std::strtod(token.c_str(), &end_ptr);
  if (end_ptr == nullptr || *end_ptr != '\0') {
    set_error(state, "invalid number");
    return std::nullopt;
  }

  return value;
}

std::optional<bool> parse_boolean(JsonParseState& state) {
  skip_whitespace(state);
  if (state.text.substr(state.position, 4) == "true") {
    state.position += 4;
    return true;
  }
  if (state.text.substr(state.position, 5) == "false") {
    state.position += 5;
    return false;
  }
  set_error(state, "expected boolean");
  return std::nullopt;
}

bool parse_null(JsonParseState& state) {
  skip_whitespace(state);
  if (state.text.substr(state.position, 4) == "null") {
    state.position += 4;
    return true;
  }
  set_error(state, "expected null");
  return false;
}

std::optional<JsonValue> parse_value(JsonParseState& state);

std::optional<JsonValue> parse_object(JsonParseState& state) {
  if (!consume(state, '{')) {
    set_error(state, "expected object");
    return std::nullopt;
  }

  JsonValue value {};
  value.type = JsonValue::Type::object;

  skip_whitespace(state);
  if (state.position < state.text.size() && state.text[state.position] == '}') {
    ++state.position;
    return value;
  }

  while (state.position < state.text.size()) {
    const std::optional<std::string> key = parse_string(state);
    if (!key.has_value()) {
      return std::nullopt;
    }

    if (!consume(state, ':')) {
      set_error(state, "expected ':' after object key");
      return std::nullopt;
    }

    const std::optional<JsonValue> member = parse_value(state);
    if (!member.has_value()) {
      return std::nullopt;
    }

    value.object_value[*key] = *member;

    skip_whitespace(state);
    if (state.position < state.text.size() && state.text[state.position] == '}') {
      ++state.position;
      return value;
    }

    if (!consume(state, ',')) {
      set_error(state, "expected ',' between object members");
      return std::nullopt;
    }
  }

  set_error(state, "unterminated object");
  return std::nullopt;
}

std::optional<JsonValue> parse_value(JsonParseState& state) {
  skip_whitespace(state);
  if (state.position >= state.text.size()) {
    set_error(state, "unexpected end of input");
    return std::nullopt;
  }

  const char current = state.text[state.position];
  if (current == '{') {
    return parse_object(state);
  }
  if (current == '"') {
    JsonValue value {};
    value.type = JsonValue::Type::string;
    const std::optional<std::string> parsed = parse_string(state);
    if (!parsed.has_value()) {
      return std::nullopt;
    }
    value.string_value = *parsed;
    return value;
  }
  if (current == '-' || current == '+' ||
      std::isdigit(static_cast<unsigned char>(current)) != 0) {
    JsonValue value {};
    value.type = JsonValue::Type::number;
    const std::optional<double> parsed = parse_number(state);
    if (!parsed.has_value()) {
      return std::nullopt;
    }
    value.number_value = *parsed;
    return value;
  }
  if (current == 't' || current == 'f') {
    JsonValue value {};
    value.type = JsonValue::Type::boolean;
    const std::optional<bool> parsed = parse_boolean(state);
    if (!parsed.has_value()) {
      return std::nullopt;
    }
    value.boolean_value = *parsed;
    return value;
  }
  if (current == 'n') {
    if (!parse_null(state)) {
      return std::nullopt;
    }
    JsonValue value {};
    value.type = JsonValue::Type::null_value;
    return value;
  }

  set_error(state, "unsupported JSON token");
  return std::nullopt;
}

std::optional<JsonValue> parse_root(std::string_view text, std::string& error) {
  JsonParseState state {.text = text};
  const std::optional<JsonValue> value = parse_value(state);
  if (!value.has_value()) {
    error = state.error;
    return std::nullopt;
  }

  skip_whitespace(state);
  if (state.position != state.text.size()) {
    set_error(state, "unexpected trailing data");
    error = state.error;
    return std::nullopt;
  }

  return value;
}

const JsonValue* find_member(
    const JsonValue::Object& object,
    std::string_view key) {
  const auto it = object.find(std::string {key});
  if (it == object.end()) {
    return nullptr;
  }
  return &it->second;
}

bool require_object(
    const JsonValue& value,
    std::string_view key,
    const JsonValue*& out_value,
    std::string& error) {
  if (value.type != JsonValue::Type::object) {
    error = "top-level JSON value must be an object";
    return false;
  }

  out_value = find_member(value.object_value, key);
  if (out_value == nullptr) {
    error = "missing required field '" + std::string {key} + "'";
    return false;
  }
  return true;
}

bool read_required_string(
    const JsonValue& root,
    std::string_view key,
    std::string& out_value,
    std::string& error) {
  const JsonValue* value = nullptr;
  if (!require_object(root, key, value, error)) {
    return false;
  }
  if (value->type != JsonValue::Type::string) {
    error = "field '" + std::string {key} + "' must be a string";
    return false;
  }
  out_value = value->string_value;
  return true;
}

bool read_required_number(
    const JsonValue& root,
    std::string_view key,
    double& out_value,
    std::string& error) {
  const JsonValue* value = nullptr;
  if (!require_object(root, key, value, error)) {
    return false;
  }
  if (value->type != JsonValue::Type::number) {
    error = "field '" + std::string {key} + "' must be a number";
    return false;
  }
  out_value = value->number_value;
  return true;
}

std::optional<DimensionsMm> read_optional_dimensions(
    const JsonValue& root,
    std::string& error) {
  if (root.type != JsonValue::Type::object) {
    error = "top-level JSON value must be an object";
    return std::nullopt;
  }

  const JsonValue* value = find_member(root.object_value, "dimensions_mm");
  if (value == nullptr) {
    return std::optional<DimensionsMm> {};
  }

  if (value->type == JsonValue::Type::null_value) {
    return std::optional<DimensionsMm> {};
  }

  if (value->type != JsonValue::Type::object) {
    error = "field 'dimensions_mm' must be an object";
    return std::nullopt;
  }

  const JsonValue* x = find_member(value->object_value, "x");
  const JsonValue* y = find_member(value->object_value, "y");
  const JsonValue* z = find_member(value->object_value, "z");
  if (x == nullptr || y == nullptr || z == nullptr) {
    error = "field 'dimensions_mm' must contain x, y, z";
    return std::nullopt;
  }
  if (x->type != JsonValue::Type::number ||
      y->type != JsonValue::Type::number ||
      z->type != JsonValue::Type::number) {
    error = "dimensions_mm.x, dimensions_mm.y, dimensions_mm.z must be numbers";
    return std::nullopt;
  }

  return DimensionsMm {
      .x = x->number_value,
      .y = y->number_value,
      .z = z->number_value,
  };
}

std::optional<bool> read_optional_boolean(
    const JsonValue& root,
    std::string_view key,
    std::string& error) {
  if (root.type != JsonValue::Type::object) {
    error = "top-level JSON value must be an object";
    return std::nullopt;
  }

  const JsonValue* value = find_member(root.object_value, key);
  if (value == nullptr || value->type == JsonValue::Type::null_value) {
    return std::optional<bool> {};
  }
  if (value->type != JsonValue::Type::boolean) {
    error = "field '" + std::string {key} + "' must be a boolean";
    return std::nullopt;
  }
  return value->boolean_value;
}

std::string escape_json(std::string_view value) {
  std::string escaped;
  escaped.reserve(value.size() + 8);

  for (const char character : value) {
    switch (character) {
      case '"':
        escaped += "\\\"";
        break;
      case '\\':
        escaped += "\\\\";
        break;
      case '\b':
        escaped += "\\b";
        break;
      case '\f':
        escaped += "\\f";
        break;
      case '\n':
        escaped += "\\n";
        break;
      case '\r':
        escaped += "\\r";
        break;
      case '\t':
        escaped += "\\t";
        break;
      default:
        escaped.push_back(character);
        break;
    }
  }

  return escaped;
}

void append_number(std::ostringstream& stream, double value) {
  stream << std::setprecision(15) << value;
}

void append_optional_zone(
    std::ostringstream& stream,
    const std::optional<TargetZone>& zone) {
  if (!zone.has_value()) {
    stream << "null";
    return;
  }
  stream << '"' << to_string(*zone) << '"';
}

}  // namespace

CvPayloadParseResult parse_cv_prediction_json(std::string_view json_text) {
  CvPayloadParseResult result {};
  std::string error;
  const std::optional<JsonValue> root = parse_root(json_text, error);
  if (!root.has_value()) {
    result.error = error;
    return result;
  }

  CvPredictionPayload payload {};
  std::string route_text;
  if (!read_required_string(*root, "item_id", payload.item_id, error) ||
      !read_required_string(*root, "run_id", payload.run_id, error) ||
      !read_required_number(*root, "observed_at_s", payload.observed_at_s, error) ||
      !read_required_number(
          *root,
          "position_along_conveyor_m",
          payload.position_along_conveyor_m,
          error) ||
      !read_required_number(*root, "belt_speed_mps", payload.belt_speed_mps, error) ||
      !read_required_number(
          *root,
          "inference_latency_s",
          payload.inference_latency_s,
          error) ||
      !read_required_number(*root, "confidence", payload.confidence, error) ||
      !read_required_string(*root, "route", route_text, error)) {
    result.error = error;
    return result;
  }

  payload.route = parse_target_zone(route_text);
  if (!payload.route.has_value()) {
    result.error = "field 'route' must be one of B, C, D";
    return result;
  }

  if (payload.belt_speed_mps <= 0.0) {
    result.error = "field 'belt_speed_mps' must be positive";
    return result;
  }
  if (payload.inference_latency_s < 0.0) {
    result.error = "field 'inference_latency_s' must be non-negative";
    return result;
  }
  if (payload.confidence < 0.0 || payload.confidence > 1.0) {
    result.error = "field 'confidence' must be between 0.0 and 1.0";
    return result;
  }

  const std::optional<DimensionsMm> dimensions = read_optional_dimensions(*root, error);
  if (!error.empty()) {
    result.error = error;
    return result;
  }
  payload.dimensions_mm = dimensions;

  const std::optional<bool> round_section =
      read_optional_boolean(*root, "has_round_section", error);
  if (!error.empty()) {
    result.error = error;
    return result;
  }
  payload.has_round_section = round_section;

  result.payload = payload;
  return result;
}

std::string to_json(const BackendResponse& response) {
  std::ostringstream stream;
  stream << '{';
  stream << "\"item_id\":\"" << escape_json(response.item_id) << "\",";
  stream << "\"run_id\":\"" << escape_json(response.run_id) << "\",";
  stream << "\"confidence\":";
  append_number(stream, response.confidence);
  stream << ',';
  stream << "\"requested_route\":";
  append_optional_zone(stream, response.requested_route);
  stream << ',';
  stream << "\"target_zone\":";
  append_optional_zone(stream, response.target_zone);
  stream << ',';
  stream << "\"status\":\"" << escape_json(to_string(response.status)) << "\",";
  stream << "\"reason\":\"" << escape_json(response.reason) << "\",";
  stream << "\"observed_at_s\":";
  append_number(stream, response.observed_at_s);
  stream << ',';
  stream << "\"decision_ready_time_s\":";
  append_number(stream, response.decision_ready_time_s);
  stream << ',';
  stream << "\"stage_position_m\":";
  append_number(stream, response.stage_position_m);
  stream << ',';
  stream << "\"predicted_arrival_time_s\":";
  append_number(stream, response.predicted_arrival_time_s);
  stream << ',';
  stream << "\"command_time_s\":";
  append_number(stream, response.command_time_s);
  stream << ',';
  stream << "\"slack_time_s\":";
  append_number(stream, response.slack_time_s);
  stream << '}';
  return stream.str();
}

}  // namespace robozon::backend
