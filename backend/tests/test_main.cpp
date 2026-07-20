#include "backend/json_codec.hpp"
#include "backend/http_adapter.hpp"
#include "backend/input_adapter.hpp"
#include "backend/pipeline.hpp"
#include "backend/router.hpp"
#include "backend/scheduler.hpp"

#include <cstdlib>
#include <iostream>
#include <string>

namespace {

void require(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "test failure: " << message << '\n';
    std::exit(1);
  }
}

[[nodiscard]] std::string make_http_request(std::string_view json_body) {
  std::string request = "POST /predict HTTP/1.1\r\n";
  request.append("Host: localhost\r\n");
  request.append("Content-Type: application/json\r\n");
  request.append("Content-Length: ");
  request.append(std::to_string(json_body.size()));
  request.append("\r\n\r\n");
  request.append(json_body);
  return request;
}

}  // namespace

int main() {
  using namespace robozon::backend;

  const RoutingPolicy policy {};

  {
    const std::string body = R"json(
{
  "item_id": "http-parse",
  "run_id": "test-http-001",
  "observed_at_s": 1.0,
  "position_along_conveyor_m": 0.30,
  "belt_speed_mps": 1.0,
  "inference_latency_s": 0.12,
  "confidence": 0.90,
  "route": "D"
}
)json";
    const HttpRequestParseResult parsed =
        parse_http_request(make_http_request(body));
    require(parsed.request.has_value(), "valid HTTP request must parse");
    require(parsed.request->method == "POST", "HTTP method must be POST");
    require(parsed.request->target == "/predict", "HTTP target must be /predict");
    require(
        parsed.request->content_type == "application/json",
        "HTTP parser must keep Content-Type");
    require(parsed.request->body == body, "HTTP parser must preserve JSON body");
  }

  {
    const HttpRequestParseResult parsed = parse_http_request(
        "POST /predict HTTP/1.1\r\nContent-Length: nope\r\n\r\n{}");
    require(
        !parsed.request.has_value(),
        "invalid Content-Length must fail HTTP parsing");
    require(
        parsed.error.find("invalid Content-Length") != std::string::npos,
        "HTTP parser should report invalid Content-Length");
  }

  {
    const HttpRequestParseResult parsed = parse_http_request(
        "POST /predict FTP/1.0\r\nContent-Length: 2\r\n\r\n{}");
    require(
        !parsed.request.has_value(),
        "unsupported HTTP version must fail parsing");
    require(
        parsed.error.find("unsupported HTTP version") != std::string::npos,
        "HTTP parser should report unsupported HTTP version");
  }

  {
    const HttpRequest request {
        .method = "POST",
        .target = "/predict",
        .content_type = "application/json",
        .body = R"json(
{
  "item_id": "http-route",
  "run_id": "test-http-002",
  "observed_at_s": 3.0,
  "position_along_conveyor_m": 0.25,
  "belt_speed_mps": 1.0,
  "inference_latency_s": 0.10,
  "confidence": 0.93,
  "route": "D"
}
)json",
    };
    const HttpResponse response = handle_http_request(
        request,
        policy,
        StageLayout {},
        TimingParameters {});
    require(response.status_code == 200, "valid HTTP request must return 200");
    require(
        response.body.find("\"target_zone\":\"D\"") != std::string::npos,
        "HTTP handler must return unified backend JSON");
    const std::string wire = serialize_http_response(response);
    require(
        wire.find("HTTP/1.1 200 OK\r\n") == 0,
        "serialized HTTP response must start with status line");
    require(
        wire.find("Content-Type: application/json\r\n") != std::string::npos,
        "serialized HTTP response must contain JSON content type");
  }

  {
    const HttpResponse response = handle_http_request(
        HttpRequest {
            .method = "GET",
            .target = "/predict",
            .content_type = "application/json",
            .body = "{}",
        },
        policy,
        StageLayout {},
        TimingParameters {});
    require(response.status_code == 405, "GET must be rejected with 405");
    require(
        response.body.find("only POST method is supported") != std::string::npos,
        "405 response must explain supported method");
  }

  {
    const HttpResponse response = handle_http_request(
        HttpRequest {
            .method = "POST",
            .target = "/unknown",
            .content_type = "application/json",
            .body = "{}",
        },
        policy,
        StageLayout {},
        TimingParameters {});
    require(response.status_code == 404, "unknown endpoint must return 404");
    require(
        response.body.find("only /predict endpoint is supported") != std::string::npos,
        "404 response must explain supported endpoint");
  }

  {
    const HttpResponse response = handle_http_request(
        HttpRequest {
            .method = "POST",
            .target = "/predict",
            .content_type = "text/plain",
            .body = "{}",
        },
        policy,
        StageLayout {},
        TimingParameters {});
    require(
        response.status_code == 415,
        "non-JSON content type must be rejected with 415");
  }

  {
    const HttpResponse response = handle_http_request(
        HttpRequest {
            .method = "POST",
            .target = "/predict",
            .content_type = "application/json",
            .body = R"json(
{
  "item_id": "http-invalid",
  "run_id": "test-http-003",
  "observed_at_s": 3.0,
  "position_along_conveyor_m": 0.25,
  "belt_speed_mps": 1.0,
  "inference_latency_s": 0.10,
  "confidence": 0.93
}
)json",
        },
        policy,
        StageLayout {},
        TimingParameters {});
    require(
        response.status_code == 400,
        "business invalid_input must map to HTTP 400");
    require(
        response.body.find("missing required field 'route'") != std::string::npos,
        "HTTP 400 body must keep backend parse reason");
  }

  {
    const CvPayloadParseResult parsed = parse_cv_prediction_json(
        R"json(
{
  "item_id": "json-route",
  "run_id": "test-json-001",
  "observed_at_s": 1.5,
  "position_along_conveyor_m": 0.40,
  "belt_speed_mps": 1.0,
  "inference_latency_s": 0.10,
  "confidence": 0.88,
  "route": "C"
}
)json");
    require(parsed.payload.has_value(), "valid JSON payload must parse");
    require(parsed.payload->route.has_value(), "parsed payload should contain route");
    require(
        *parsed.payload->route == TargetZone::c_oversize,
        "JSON route C must map to target zone C");
  }

  {
    const CvPredictionPayload payload {
        .item_id = "payload-route",
        .run_id = "test-000",
        .observed_at_s = 1.0,
        .position_along_conveyor_m = 0.25,
        .belt_speed_mps = 1.0,
        .inference_latency_s = 0.12,
        .confidence = 0.91,
        .route = parse_target_zone("D"),
    };
    const DetectionInput input = detection_input_from_payload(payload);
    const RouteSelection selection = select_target_zone(input, policy);
    require(selection.target_zone.has_value(), "payload route should produce a zone");
    require(
        *selection.target_zone == TargetZone::d_repack,
        "adapter must map route D into predicted_route");
  }

  {
    const BackendResponse response = process_prediction_json(
        R"json(
{
  "item_id": "response-route",
  "run_id": "test-response-001",
  "observed_at_s": 5.0,
  "position_along_conveyor_m": 0.20,
  "belt_speed_mps": 1.0,
  "inference_latency_s": 0.12,
  "confidence": 0.91,
  "route": "D"
}
)json",
        policy,
        StageLayout {},
        TimingParameters {.actuator_latency_s = 0.08, .angle_settle_time_s = 0.12, .safety_margin_s = 0.05});
    require(
        response.status == DecisionStatus::ok,
        "valid JSON pipeline should yield ok status");
    require(response.target_zone.has_value(), "valid JSON pipeline should emit target zone");
    require(
        *response.target_zone == TargetZone::d_repack,
        "JSON pipeline should preserve target route D");
    const std::string json_output = to_json(response);
    require(
        json_output.find("\"target_zone\":\"D\"") != std::string::npos,
        "serialized output must contain target zone D");
  }

  {
    const BackendResponse response = process_prediction_json(
        R"json(
{
  "item_id": "missing-route",
  "run_id": "test-response-002",
  "observed_at_s": 2.0,
  "position_along_conveyor_m": 0.20,
  "belt_speed_mps": 1.0,
  "inference_latency_s": 0.12,
  "confidence": 0.91
}
)json",
        policy,
        StageLayout {},
        TimingParameters {});
    require(
        response.status == DecisionStatus::invalid_input,
        "missing route in JSON should produce invalid_input");
    require(
        response.reason.find("missing required field 'route'") != std::string::npos,
        "invalid input should keep parse error reason");
  }

  {
    const ClassificationResult result = classify_by_pdf_rules(
        DimensionsMm {9.0, 10.0, 10.0},
        true,
        policy);
    require(
        result == ClassificationResult::oversize,
        "oversize must win over round-section route");
  }

  {
    const DetectionInput input {
        .item_id = "round-ok",
        .run_id = "test-001",
        .observed_at_s = 0.0,
        .position_along_conveyor_m = 0.10,
        .belt_speed_mps = 1.0,
        .inference_latency_s = 0.05,
        .confidence = 0.95,
        .dimensions_mm = {100.0, 100.0, 120.0},
        .has_round_section = true,
    };
    const RouteSelection selection = select_target_zone(input, policy);
    require(selection.target_zone.has_value(), "round object should have a zone");
    require(
        *selection.target_zone == TargetZone::d_repack,
        "round object inside dimensions must go to D");
  }

  {
    const DetectionInput input {
        .item_id = "low-confidence",
        .run_id = "test-002",
        .observed_at_s = 0.0,
        .position_along_conveyor_m = 0.10,
        .belt_speed_mps = 1.0,
        .inference_latency_s = 0.05,
        .confidence = 0.20,
        .dimensions_mm = {100.0, 100.0, 120.0},
        .has_round_section = false,
    };
    const RouteSelection selection = select_target_zone(input, policy);
    require(
        selection.status == DecisionStatus::low_confidence,
        "low confidence must block route selection");
    require(
        !selection.target_zone.has_value(),
        "low confidence should not emit a target zone");
  }

  {
    const DetectionInput input {
        .item_id = "late-item",
        .run_id = "test-003",
        .observed_at_s = 10.0,
        .position_along_conveyor_m = 1.15,
        .belt_speed_mps = 1.0,
        .inference_latency_s = 0.30,
        .confidence = 0.90,
        .dimensions_mm = {500.0, 100.0, 100.0},
        .has_round_section = false,
    };
    const RouteSelection selection = select_target_zone(input, policy);
    const ScheduledCommand command = schedule_command(
        input,
        selection,
        StageLayout {.zone_b_position_m = 2.20, .zone_c_position_m = 1.40, .zone_d_position_m = 1.80},
        TimingParameters {.actuator_latency_s = 0.15, .angle_settle_time_s = 0.10, .safety_margin_s = 0.05});
    require(
        command.status == DecisionStatus::late_decision,
        "late command must be marked as late_decision");
    require(
        command.command_time_s == command.decision_ready_time_s,
        "late decision should clamp command_time to decision_ready_time");
  }

  std::cout << "backend_tests: ok\n";
  return 0;
}
