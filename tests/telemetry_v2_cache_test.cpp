#include <cstdint>
#include <stdexcept>

#include "telemetry_v2_cache.hpp"

using pico_telemetry_v2::Cache;
using pico_telemetry_v2::json;

namespace {

void check(bool condition, const char* expression) {
    if (!condition) {
        throw std::runtime_error(expression);
    }
}

#define CHECK(expression) check((expression), #expression)

json enterprise_payload(std::int64_t timestamp_ns) {
    const json left_imu = {
        {"schema_version", 2},
        {"pico_pose_timestamp_ns", timestamp_ns},
        {"linear_velocity_mps", {1.0, 2.0, 3.0}},
        {"angular_velocity_rad_s", {4.0, 5.0, 6.0}},
        {"linear_acceleration_mps2", {7.0, 8.0, 9.0}},
        {"angular_acceleration_rad_s2", {10.0, 11.0, 12.0}},
    };
    return {
        {"Head",
         {
             {"pose", "0,1,2,0,0,0,1"},
             {"poseTimeStampNs", timestamp_ns - 2},
             {"status", 0},
             {"poseSource", "pxr_sensor_state2"},
             {"native_pose_pair_v1",
              {
                  {"schema_version", 1},
                  {"local", {{"available", true}, {"pose", "0,1,2,0,0,0,1"}}},
                  {"global", {{"available", true}, {"pose", "10,11,12,0,0,0,1"}}},
              }},
             {"sdk_pose_v1",
              {
                  {"schema_version", 1},
                  {"pose", "0,1,2,0,0,0,1"},
                  {"timestamp_ns", timestamp_ns - 1},
                  {"confidence", 2},
                  {"pose_error", 0},
              }},
             {"sdk_imu_v1",
              {
                  {"schema_version", 1},
                  {"timestamp_ns", timestamp_ns - 1},
                  {"linear_velocity_native", {0.01, 0.02, 0.03}},
                  {"linear_acceleration_native", {0.04, 0.05, 0.06}},
                  {"angular_velocity_native", {0.07, 0.08, 0.09}},
                  {"angular_acceleration_native", {0.10, 0.11, 0.12}},
              }},
             {"imu_v1",
              {
                  {"schema_version", 2},
                  {"pico_pose_timestamp_ns", timestamp_ns - 2},
                  {"linear_velocity_mps", {0.1, 0.2, 0.3}},
                  {"angular_velocity_rad_s", {0.4, 0.5, 0.6}},
                  {"linear_acceleration_mps2", {0.7, 0.8, 0.9}},
                  {"angular_acceleration_rad_s2", {1.0, 1.1, 1.2}},
              }},
         }},
        {"sdk_release", "3.4.0"},
        {"sdk_package_version", "com.unity.xr.picoxr@3.4.0"},
        {"schema_version", 3},
        {"controller_pose_backend", "enterprise_only"},
        {"controller_predict_time_ns", 0},
        {"controller_fallback_enabled", false},
        {"controller_native_call_count", 0},
        {"controller_fallback_call_count", 0},
        {"controller_pose_api_latency_ns", 42000},
        {"controller_poll_rate_hz", 240},
        {"controller_pose_api_call_count", 99},
        {"controller_pose_api_error_count", 0},
        {"active_input_device", 2},
        {"tracking_origin_v1",
         {
             {"schema_version", 1},
             {"runtime_mode", "floor"},
         }},
        {"large_space_v1",
         {
             {"schema_version", 1},
             {"large_space_scene_status", "on"},
         }},
        {"aruco_marker_status_v1",
         {
             {"schema_version", 1},
             {"registration_state", "registered"},
             {"registered", true},
             {"tracking_mode_requested", "floor"},
             {"camera_y_offset_m", 0.0},
             {"latest_callback_sequence", 7},
         }},
        {"aruco_markers_v1",
         {
             {"schema_version", 1},
             {"callback_sequence", 7},
             {"callback_receive_timestamp_ns", timestamp_ns - 3},
             {"reported_marker_count", 1},
             {"serialized_marker_count", 1},
             {"markers_truncated", false},
             {"markers",
              {{{"id", 42},
                {"marker_type", 1},
                {"sdk_valid_flag", 1},
                {"numeric_valid", true},
                {"source_timestamp_raw", 123.5},
                {"source_timestamp_valid", true},
                {"quaternion_norm", 1.0},
                {"position", {1.0, 2.0, 3.0}},
                {"rotation_xyzw", {0.0, 0.0, 0.0, 1.0}}}}},
         }},
        {"Controller",
         {
             {"left",
              {
                  {"pose", "1,2,3,0,0,0,1"},
                  {"poseTimeStampNs", timestamp_ns},
                  {"status", 2},
                  {"poseValid", true},
                  {"poseFresh", true},
                  {"poseSource", "pico_enterprise_get_controller_pose"},
                  {"native_pose_pair_v1",
                   {
                       {"schema_version", 1},
                       {"local", {{"available", true}, {"pose", "1,2,3,0,0,0,1"}}},
                       {"global", {{"available", true}, {"pose", "11,12,13,0,0,0,1"}}},
                   }},
                  {"imu_v1", left_imu},
                  {"tob_controller_imu_v1",
                   {
                       {"schema_version", 1},
                       {"timestamp_ns", timestamp_ns - 1},
                       {"linear_velocity_native", {2.0, 3.0, 4.0}},
                   }},
              }},
             {"right",
              {
                  {"pose", "4,5,6,0,0,0,1"},
                  {"poseTimeStampNs", timestamp_ns},
                  {"status", 3},
                  {"hasPose", true},
                  {"poseValid", true},
                  {"poseFresh", false},
                  {"poseSource", "pico_enterprise_get_controller_pose"},
              }},
         }},
    };
}

void test_controller_validity_contract() {
    // Keep nanosecond timestamps exact even beyond double's integer precision.
    constexpr std::int64_t timestamp_ns = 9007199254740993LL;
    for (const char* invalid_side : {"left", "right"}) {
        auto payload = enterprise_payload(timestamp_ns);
        auto& controller = payload["Controller"][invalid_side];
        controller["pose"] = "0,0,0,0,0,0,1";
        controller["hasPose"] = true;
        controller["poseValid"] = false;
        controller["poseFresh"] = false;
        controller["poseError"] = 7;
        controller["status"] = 3;
        payload["active_input_device"] = 0;

        Cache cache;
        CHECK(cache.update(payload));
        const auto frame = cache.frame();
        const auto& invalid = frame.at("devices").at(invalid_side);
        const char* valid_side = std::string(invalid_side) == "left" ? "right" : "left";
        CHECK(!invalid.at("pose_valid").get<bool>());
        CHECK(!invalid.at("pose_fresh").get<bool>());
        CHECK(invalid.at("pose_timestamp_ns").get<std::int64_t>() == timestamp_ns);
        CHECK(invalid.at("pose_source").get<std::string>() ==
              "pico_enterprise_get_controller_pose");
        CHECK(invalid.at("pose_confidence").get<double>() == 3.0);
        CHECK(invalid.at("pose_error").get<double>() == 7.0);
        CHECK(frame.at("devices").at(valid_side).at("pose_valid").get<bool>());

        controller.erase("poseValid");
        CHECK(cache.update(payload));
        CHECK(!cache.frame().at("devices").at(invalid_side).at("pose_valid").get<bool>());
        for (const json& malformed : {json(nullptr), json(1), json("true")}) {
            controller["poseValid"] = malformed;
            CHECK(cache.update(payload));
            CHECK(!cache.frame().at("devices").at(invalid_side)
                       .at("pose_valid").get<bool>());
        }

        controller.erase("poseValid");
        controller.erase("poseFresh");
        controller["pose_valid"] = true;
        controller["pose_fresh"] = true;
        CHECK(cache.update(payload));
        CHECK(cache.frame().at("devices").at(invalid_side).at("pose_valid").get<bool>());
        CHECK(cache.frame().at("devices").at(invalid_side).at("pose_fresh").get<bool>());

        // Only legacy schema 2 may derive validity from hasPose.
        controller.erase("pose_valid");
        payload.erase("schema_version");
        CHECK(cache.update(payload));
        CHECK(cache.frame().at("schema_version").get<int>() == 2);
        CHECK(cache.frame().at("devices").at(invalid_side).at("pose_valid").get<bool>());
    }
}

void test_duplicate_poses_preserve_button_edges() {
    Cache cache(2);
    auto payload = enterprise_payload(1234567890123LL);
    payload["Controller"]["left"]["poseValid"] = false;
    payload["Controller"]["left"]["poseFresh"] = false;
    payload["Controller"]["left"]["primaryButton"] = false;
    CHECK(cache.update(payload));
    payload["Controller"]["left"]["primaryButton"] = true;
    CHECK(cache.update(payload));
    const auto frames = cache.drain(2);
    CHECK(frames.size() == 2);
    CHECK(!frames.at(0).at("input_state").at("buttons").at("left_primary").get<bool>());
    CHECK(frames.at(1).at("input_state").at("buttons").at("left_primary").get<bool>());
    CHECK(frames.at(1).at("input_state").at("validity").at("left_primary").get<bool>());
    CHECK(frames.at(0).at("devices").at("left") == frames.at(1).at("devices").at("left"));
    CHECK(frames.at(0).at("sample_sequence").get<std::uint64_t>() == 1);
    CHECK(frames.at(1).at("sample_sequence").get<std::uint64_t>() == 2);
    CHECK(cache.queue_stats().at("overflow_count").get<std::uint64_t>() == 0);
    CHECK(cache.queue_stats().at("queued_frames").get<std::size_t>() == 0);
}

void test_preformatted_telemetry() {
    Cache source;
    CHECK(source.update(enterprise_payload(1234567890123LL)));
    auto telemetry = source.frame();
    telemetry["devices"]["left"]["pose_valid"] = false;
    for (const char* wrapper : {"telemetry_v2", "telemetry_v3"}) {
        for (const int schema : {2, 3}) {
            telemetry["schema_version"] = schema;
            Cache cache;
            CHECK(cache.update(json{{wrapper, telemetry}}, 456, 789));
            const auto frames = cache.drain(1);
            CHECK(frames.size() == 1);
            const auto& frame = frames.front();
            CHECK(frame.at("schema_version").get<int>() == schema);
            CHECK(frame.at("devices") == telemetry.at("devices"));
            CHECK(frame.at("input_state") == telemetry.at("input_state"));
            CHECK(frame.at("controller_pose_backend") == telemetry.at("controller_pose_backend"));
            CHECK(frame.at("client_monotonic_ns") == telemetry.at("client_monotonic_ns"));
            CHECK(frame.at("host_receive_timestamp_ns").get<std::int64_t>() == 456);
            CHECK(frame.at("payload_size_bytes").get<std::size_t>() == 789);
        }
    }
}

}  // namespace

int main() {
    test_controller_validity_contract();
    test_duplicate_poses_preserve_button_edges();
    test_preformatted_telemetry();
    for (int confidence = 0; confidence <= 3; ++confidence) {
        const json device = {
            {"pose", "0,0,0,0,0,0,1"},
            {"status", confidence},
            {"hasPose", confidence != 3},
        };
        CHECK(pico_telemetry_v2::pose_device(device, 123)
                  .at("pose_confidence").get<double>() == confidence);
    }
    const json explicit_confidence = {
        {"status", 0},
        {"confidence", 3},
        {"hasPose", true},
    };
    CHECK(pico_telemetry_v2::pose_device(explicit_confidence, 123)
              .at("pose_confidence").get<double>() == 3.0);
    const json missing_schema3_validity = {
        {"pose", "0,0,0,0,0,0,1"}, {"hasPose", true}};
    CHECK(!pico_telemetry_v2::pose_device(
              missing_schema3_validity, 123, 3, true)
              .at("pose_valid").get<bool>());
    CHECK(pico_telemetry_v2::pose_device(
              missing_schema3_validity, 123, 2, true)
              .at("pose_valid").get<bool>());

    Cache cache(2);
    CHECK(cache.update(enterprise_payload(100), 1000, 900));
    CHECK(cache.update(enterprise_payload(200), 2000, 901));
    CHECK(cache.update(enterprise_payload(300), 3000, 902));

    const auto latest = cache.frame();
    CHECK(latest.at("sample_sequence").get<std::uint64_t>() == 3);
    CHECK(latest.at("host_receive_timestamp_ns").get<std::int64_t>() == 3000);
    CHECK(latest.at("queue_overflow_count").get<std::uint64_t>() == 1);
    CHECK(latest.at("schema_version").get<int>() == 3);
    CHECK(latest.at("controller_pose_backend").get<std::string>() ==
          "enterprise_only");
    CHECK(!latest.at("controller_fallback_enabled").get<bool>());
    CHECK(latest.at("controller_native_call_count").get<std::uint64_t>() == 0);
    CHECK(latest.at("controller_pose_api_latency_ns").get<std::int64_t>() == 42000);
    CHECK(latest.at("controller_poll_rate_hz").get<int>() == 240);
    CHECK(latest.at("controller_pose_api_call_count").get<std::uint64_t>() == 99);
    CHECK(latest.at("controller_pose_api_error_count").get<std::uint64_t>() == 0);
    CHECK(latest.at("active_input_device").get<int>() == 2);
    const auto& devices = latest.at("devices");
    CHECK(devices.at("head").at("pose_timestamp_ns").get<std::int64_t>() == 298);
    CHECK(devices.at("head").at("pose_confidence").get<double>() == 0.0);
    CHECK(devices.at("head").at("pose_source").get<std::string>() ==
          "pxr_sensor_state2");
    CHECK(devices.at("head").at("imu_v1").at("pico_pose_timestamp_ns").get<std::int64_t>() == 298);
    CHECK(devices.at("head").at("imu_v1").at("schema_version").get<int>() == 2);
    CHECK(devices.at("head").at("sdk_pose_v1").at("timestamp_ns").get<std::int64_t>() == 299);
    CHECK(devices.at("head").at("sdk_pose_v1").at("confidence").get<int>() == 2);
    CHECK(devices.at("head").at("sdk_imu_v1").at("timestamp_ns").get<std::int64_t>() == 299);
    CHECK(devices.at("head").at("sdk_imu_v1").at("linear_velocity_native").at(2).get<double>() == 0.03);
    CHECK(devices.at("head").at("native_pose_pair_v1").at("global")
              .at("pose").get<std::string>() == "10,11,12,0,0,0,1");
    CHECK(latest.at("sdk_release").get<std::string>() == "3.4.0");
    CHECK(latest.at("sdk_package_version").get<std::string>() ==
          "com.unity.xr.picoxr@3.4.0");
    CHECK(latest.at("tracking_origin_v1").at("runtime_mode").get<std::string>() ==
          "floor");
    CHECK(latest.at("large_space_v1").at("large_space_scene_status")
              .get<std::string>() == "on");
    CHECK(latest.at("aruco_marker_status_v1").at("registered").get<bool>());
    CHECK(latest.at("aruco_marker_status_v1").at("latest_callback_sequence")
              .get<int>() == 7);
    CHECK(latest.at("aruco_markers_v1").at("callback_sequence").get<int>() == 7);
    CHECK(latest.at("aruco_markers_v1").at("markers").at(0).at("id")
              .get<int>() == 42);
    CHECK(latest.at("aruco_markers_v1").at("markers").at(0).at("position").at(2)
              .get<double>() == 3.0);
    CHECK(devices.at("left").at("pose_timestamp_ns").get<std::int64_t>() == 300);
    CHECK(devices.at("left").at("pose_valid").get<bool>());
    CHECK(devices.at("left").at("pose_fresh").get<bool>());
    CHECK(devices.at("left").at("pose_source").get<std::string>() ==
          "pico_enterprise_get_controller_pose");
    CHECK(devices.at("left").at("pose_confidence").get<double>() == 2.0);
    CHECK(devices.at("left").at("imu_v1").at("linear_velocity_mps").at(2).get<double>() == 3.0);
    CHECK(devices.at("left").at("tob_controller_imu_v1")
              .at("linear_velocity_native").at(2).get<double>() == 4.0);
    CHECK(!devices.at("right").contains("imu_v1"));
    CHECK(devices.at("right").at("pose_confidence").get<double>() == 3.0);
    CHECK(devices.at("right").at("pose_valid").get<bool>());
    CHECK(!devices.at("right").at("pose_fresh").get<bool>());

    auto stats = cache.queue_stats();
    CHECK(stats.at("capacity").get<std::size_t>() == 2);
    CHECK(stats.at("queued_frames").get<std::size_t>() == 2);
    CHECK(stats.at("overflow_count").get<std::uint64_t>() == 1);
    CHECK(stats.at("oldest_sequence").get<std::uint64_t>() == 2);
    CHECK(stats.at("newest_sequence").get<std::uint64_t>() == 3);

    auto first = cache.drain(1);
    CHECK(first.size() == 1);
    CHECK(first.front().at("sample_sequence").get<std::uint64_t>() == 2);
    auto remainder = cache.drain(16);
    CHECK(remainder.size() == 1);
    CHECK(remainder.front().at("sample_sequence").get<std::uint64_t>() == 3);
    CHECK(cache.queue_stats().at("queued_frames").get<std::size_t>() == 0);
    return 0;
}
