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
              }},
         }},
    };
}

}  // namespace

int main() {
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

    Cache cache(2);
    CHECK(cache.update(enterprise_payload(100), 1000, 900));
    CHECK(cache.update(enterprise_payload(200), 2000, 901));
    CHECK(cache.update(enterprise_payload(300), 3000, 902));

    const auto latest = cache.frame();
    CHECK(latest.at("sample_sequence").get<std::uint64_t>() == 3);
    CHECK(latest.at("host_receive_timestamp_ns").get<std::int64_t>() == 3000);
    CHECK(latest.at("queue_overflow_count").get<std::uint64_t>() == 1);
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
    CHECK(devices.at("left").at("pose_confidence").get<double>() == 2.0);
    CHECK(devices.at("left").at("imu_v1").at("linear_velocity_mps").at(2).get<double>() == 3.0);
    CHECK(devices.at("left").at("tob_controller_imu_v1")
              .at("linear_velocity_native").at(2).get<double>() == 4.0);
    CHECK(!devices.at("right").contains("imu_v1"));
    CHECK(devices.at("right").at("pose_confidence").get<double>() == 3.0);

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
