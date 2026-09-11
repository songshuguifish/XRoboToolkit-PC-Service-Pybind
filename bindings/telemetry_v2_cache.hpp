#pragma once

// Atomic pose, input, and native-kinematics telemetry snapshot cache.
//
// The Enterprise callback delivers one JSON payload containing Head and the two
// controllers.  This cache builds a complete frame in a local object and only
// publishes it after construction under one mutex.  Python therefore never
// combines three independently changing legacy caches.

#include <algorithm>
#include <cstdint>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>
#include <pybind11/pybind11.h>

namespace pico_telemetry_v2 {

using json = nlohmann::json;

inline int64_t read_timestamp_ns(const json& object,
                                 const char* primary,
                                 const char* secondary = nullptr) {
    const char* keys[2] = {primary, secondary};
    for (const char* key : keys) {
        if (key == nullptr || !object.contains(key)) {
            continue;
        }
        const auto& value = object[key];
        try {
            if (value.is_number_integer()) {
                return value.get<int64_t>();
            }
            if (value.is_number_unsigned()) {
                return static_cast<int64_t>(value.get<uint64_t>());
            }
            if (value.is_number_float()) {
                return static_cast<int64_t>(value.get<double>());
            }
            if (value.is_string()) {
                return static_cast<int64_t>(std::stoll(value.get<std::string>()));
            }
        } catch (...) {
            return 0;
        }
    }
    return 0;
}

inline int64_t device_pose_timestamp_ns(const json& device) {
    const int64_t pose_ts = read_timestamp_ns(device, "pose_timestamp_ns", "poseTimeStampNs");
    if (pose_ts > 0) {
        return pose_ts;
    }
    const int64_t legacy_ts = read_timestamp_ns(device, "timeStampNs", "timestamp_ns");
    if (legacy_ts > 0) {
        return legacy_ts;
    }
    const auto imu = device.find("imu_v1");
    return imu != device.end() && imu->is_object()
               ? read_timestamp_ns(*imu, "pico_pose_timestamp_ns")
               : 0;
}

inline json pose_device(const json& device,
                        int64_t timestamp_ns,
                        int schema_version = 2,
                        bool require_explicit_validity = false,
                        const char* source = "enterprise_pose") {
    json result = json::object();
    result["pose"] = device.value("pose", "0,0,0,0,0,0,1");
    result["pose_timestamp_ns"] = timestamp_ns;
    result["pose_source"] = device.value("poseSource", std::string(source));
    const bool has_snake_valid = device.contains("pose_valid") &&
                                 device["pose_valid"].is_boolean();
    const bool has_camel_valid = device.contains("poseValid") &&
                                 device["poseValid"].is_boolean();
    const bool explicit_valid = has_snake_valid
                                    ? device["pose_valid"].get<bool>()
                                    : (has_camel_valid
                                           ? device["poseValid"].get<bool>()
                                           : false);
    // Schema 3 is an explicit-validity contract. Missing validity fails closed for
    // controller hands; schema 2 remains available for offline legacy recordings.
    result["pose_valid"] = (has_snake_valid || has_camel_valid)
                               ? explicit_valid
                               : ((!require_explicit_validity || schema_version < 3) &&
                                  device.value("hasPose", schema_version < 3));
    result["pose_fresh"] = device.contains("pose_fresh")
                               ? device.value("pose_fresh", false)
                               : device.value("poseFresh", false);
    // Current Unity payloads expose the SDK's 0/1/2/3 tracking confidence as
    // `status`.  Preserve it instead of collapsing it to the binary hasPose
    // flag.  `confidence` is accepted for future explicit producers, while
    // hasPose remains only as a legacy-payload fallback.
    const double legacy_confidence = device.value("hasPose", true) ? 1.0 : 0.0;
    result["pose_confidence"] = device.contains("confidence")
                                    ? device.value("confidence", legacy_confidence)
                                    : device.value("status", legacy_confidence);
    result["pose_error"] = device.value("poseError", 0.0);
    const auto imu = device.find("imu_v1");
    if (imu != device.end() && imu->is_object()) {
        result["imu_v1"] = *imu;
    }
    // SDK 3.4 exposes an independent headset pose and IMU snapshot through
    // Enterprise APIs. Keep these nested, versioned payloads intact while the
    // established high-rate pose remains the primary compatibility path.
    for (const char* key : {"sdk_pose_v1", "sdk_imu_v1", "native_pose_pair_v1"}) {
        const auto value = device.find(key);
        if (value != device.end() && value->is_object()) {
            result[key] = *value;
        }
    }
    const auto tob_controller_imu = device.find("tob_controller_imu_v1");
    if (tob_controller_imu != device.end() && tob_controller_imu->is_object()) {
        result["tob_controller_imu_v1"] = *tob_controller_imu;
    }
    return result;
}

class Cache {
public:
    static constexpr std::size_t kDefaultQueueCapacity = 4096;

    explicit Cache(std::size_t queue_capacity = kDefaultQueueCapacity)
        : queue_capacity_(std::max<std::size_t>(1, queue_capacity)) {}

    bool update(const json& root,
                int64_t host_receive_timestamp_ns = 0,
                std::size_t payload_size_bytes = 0) {
        json frame;

        // A future producer may already provide telemetry_v2. Keep it intact,
        // while ensuring the metadata needed by the recorder is present.
        auto telemetry = root.find("telemetry_v3");
        if (telemetry == root.end()) {
            telemetry = root.find("telemetry_v2");
        }
        if (telemetry != root.end() && telemetry->is_object() &&
            telemetry->value("schema_version", 0) >= 2 &&
            telemetry->value("schema_version", 0) <= 3) {
            frame = *telemetry;
            normalize_metadata(frame);
            frame["host_receive_timestamp_ns"] = host_receive_timestamp_ns;
            frame["payload_size_bytes"] = payload_size_bytes;
            const int64_t source_ts = frame.value("client_monotonic_ns", 0);
            commit(std::move(frame), source_ts);
            return true;
        }

        // Current Enterprise payload: Head + Controller.{left,right}.
        const auto controller_it = root.find("Controller");
        if (controller_it == root.end() || !controller_it->is_object()) {
            return false;
        }
        const auto& controller = *controller_it;

        const json empty = json::object();
        const json& left = controller.value("left", empty);
        const json& right = controller.value("right", empty);
        const auto head_it = root.find("Head");
        const json& head = head_it != root.end() && head_it->is_object() ? *head_it : empty;

        const int64_t left_ts = device_pose_timestamp_ns(left);
        const int64_t right_ts = device_pose_timestamp_ns(right);
        const int64_t head_ts = device_pose_timestamp_ns(head);
        const int64_t packet_ts = read_timestamp_ns(root, "client_monotonic_ns", "timeStampNs");
        const int64_t source_ts = std::max({packet_ts, left_ts, right_ts, head_ts});
        if (source_ts <= 0) {
            return false;
        }

        const int schema_version = root.value("schema_version", 2);
        frame["schema_version"] = schema_version;
        frame["transport"] = "pico_usb_enterprise";
        frame["sdk_release"] = root.value("sdk_release", "");
        frame["sdk_package_version"] = root.value("sdk_package_version", "");
        const auto tracking_origin = root.find("tracking_origin_v1");
        if (tracking_origin != root.end() && tracking_origin->is_object()) {
            frame["tracking_origin_v1"] = *tracking_origin;
        }
        const auto large_space = root.find("large_space_v1");
        if (large_space != root.end() && large_space->is_object()) {
            frame["large_space_v1"] = *large_space;
        }
        const auto aruco_status = root.find("aruco_marker_status_v1");
        if (aruco_status != root.end() && aruco_status->is_object()) {
            frame["aruco_marker_status_v1"] = *aruco_status;
        }
        // Marker callbacks are sparse events. Unity attaches one callback to one tracking
        // packet instead of repeating the complete marker array at the pose rate.
        const auto aruco_markers = root.find("aruco_markers_v1");
        if (aruco_markers != root.end() && aruco_markers->is_object()) {
            frame["aruco_markers_v1"] = *aruco_markers;
        }
        frame["client_monotonic_ns"] = source_ts;
        frame["host_receive_timestamp_ns"] = host_receive_timestamp_ns;
        frame["payload_size_bytes"] = payload_size_bytes;
        frame["controller_pose_backend"] =
            root.value("controller_pose_backend", "");
        frame["controller_predict_time_ns"] =
            read_timestamp_ns(root, "controller_predict_time_ns");
        frame["controller_fallback_enabled"] =
            root.value("controller_fallback_enabled", schema_version < 3);
        frame["controller_native_call_count"] =
            root.value("controller_native_call_count", 0ULL);
        frame["controller_fallback_call_count"] =
            root.value("controller_fallback_call_count", 0ULL);
        frame["controller_pose_api_latency_ns"] =
            read_timestamp_ns(root, "controller_pose_api_latency_ns");
        frame["controller_poll_rate_hz"] = root.value("controller_poll_rate_hz", 0);
        frame["controller_pose_api_call_count"] =
            root.value("controller_pose_api_call_count", 0ULL);
        frame["controller_pose_api_error_count"] =
            root.value("controller_pose_api_error_count", 0ULL);
        frame["active_input_device"] = root.contains("active_input_device")
                                             ? root.value("active_input_device", -1)
                                             : root.value("Input", -1);
        frame["predict_time_ns"] = frame["controller_predict_time_ns"];
        frame["devices"] = json::object();
        if (!left.empty()) {
            frame["devices"]["left"] = pose_device(
                left, left_ts, schema_version, schema_version >= 3);
        }
        if (!right.empty()) {
            frame["devices"]["right"] = pose_device(
                right, right_ts, schema_version, schema_version >= 3);
        }
        if (!head.empty()) {
            frame["devices"]["head"] = pose_device(
                head, head_ts, schema_version, false);
        }

        json input_state = json::object();
        input_state["buttons"] = json::object();
        input_state["analogs"] = json::object();
        input_state["axes"] = json::object();
        input_state["validity"] = json::object();
        add_controller_input(input_state, left, "left");
        add_controller_input(input_state, right, "right");
        frame["input_state"] = std::move(input_state);

        commit(std::move(frame), source_ts);
        return true;
    }

    json frame() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return frame_;
    }

    std::vector<json> drain(std::size_t max_frames) {
        std::vector<json> result;
        if (max_frames == 0) {
            return result;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        const std::size_t count = std::min(max_frames, queue_.size());
        result.reserve(count);
        for (std::size_t i = 0; i < count; ++i) {
            result.push_back(std::move(queue_.front()));
            queue_.pop_front();
        }
        return result;
    }

    json queue_stats() const {
        std::lock_guard<std::mutex> lock(mutex_);
        json result = {
            {"capacity", queue_capacity_},
            {"queued_frames", queue_.size()},
            {"overflow_count", queue_overflow_count_},
            {"total_committed", total_committed_},
            {"oldest_sequence", 0},
            {"newest_sequence", 0},
        };
        if (!queue_.empty()) {
            result["oldest_sequence"] = queue_.front().value("sample_sequence", 0ULL);
            result["newest_sequence"] = queue_.back().value("sample_sequence", 0ULL);
        }
        return result;
    }

    void set_queue_capacity(std::size_t capacity) {
        if (capacity == 0) {
            throw std::invalid_argument("tracking queue capacity must be positive");
        }
        std::lock_guard<std::mutex> lock(mutex_);
        queue_capacity_ = capacity;
        while (queue_.size() > queue_capacity_) {
            queue_.pop_front();
            ++queue_overflow_count_;
        }
    }

private:
    void commit(json&& frame, int64_t source_ts) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++sample_sequence_;
        ++total_committed_;
        frame["client_boot_id"] = boot_id_for(source_ts);
        frame["sample_sequence"] = sample_sequence_;

        if (queue_.size() >= queue_capacity_) {
            queue_.pop_front();
            ++queue_overflow_count_;
        }
        frame["queue_overflow_count"] = queue_overflow_count_;
        frame_ = frame;
        queue_.push_back(std::move(frame));
    }

    static void add_controller_input(json& input_state,
                                     const json& controller,
                                     const char* side) {
        if (controller.empty()) {
            return;
        }
        const std::string prefix(side);
        auto& buttons = input_state["buttons"];
        auto& analogs = input_state["analogs"];
        auto& axes = input_state["axes"];
        auto& validity = input_state["validity"];
        buttons[prefix + "_menu"] = controller.value("menuButton", false);
        buttons[prefix + "_primary"] = controller.value("primaryButton", false);
        buttons[prefix + "_secondary"] = controller.value("secondaryButton", false);
        buttons[prefix + "_axis_click"] = controller.value("axisClick", false);
        analogs[prefix + "_trigger"] = controller.value("trigger", 0.0);
        analogs[prefix + "_grip"] = controller.value("grip", 0.0);
        axes[prefix + "_axis"] = {
            controller.value("axisX", 0.0),
            controller.value("axisY", 0.0),
        };
        const bool device_valid = controller.value("inputDeviceValid", true);
        validity[prefix + "_menu"] =
            device_valid && controller.value("menuButtonValid", true);
        validity[prefix + "_primary"] =
            device_valid && controller.value("primaryButtonValid", true);
        validity[prefix + "_secondary"] =
            device_valid && controller.value("secondaryButtonValid", true);
        validity[prefix + "_axis_click"] =
            device_valid && controller.value("axisClickValid", true);
        validity[prefix + "_trigger"] =
            device_valid && controller.value("triggerValid", true);
        validity[prefix + "_grip"] =
            device_valid && controller.value("gripValid", true);
        validity[prefix + "_axis"] =
            device_valid && controller.value("axisValid", true);
    }

    std::string boot_id_for(int64_t source_ts) {
        if (boot_id_.empty()) {
            boot_id_ = "enterprise_" + std::to_string(source_ts);
        }
        return boot_id_;
    }

    static void normalize_metadata(json& frame) {
        if (!frame.contains("schema_version")) {
            frame["schema_version"] = 2;
        }
        if (!frame.contains("transport")) {
            frame["transport"] = "pico_usb_enterprise";
        }
        if (!frame.contains("devices") || !frame["devices"].is_object()) {
            frame["devices"] = json::object();
        }
        const auto& devices = frame["devices"];
        int64_t source_ts = read_timestamp_ns(frame, "client_monotonic_ns", "timestamp_ns");
        for (const char* name : {"head", "left", "right"}) {
            const auto it = devices.find(name);
            if (it == devices.end() || !it->is_object()) {
                continue;
            }
            source_ts = std::max(source_ts, device_pose_timestamp_ns(*it));
        }
        frame["client_monotonic_ns"] = source_ts;
    }

    mutable std::mutex mutex_;
    json frame_ = json::object();
    std::deque<json> queue_;
    std::size_t queue_capacity_;
    std::string boot_id_;
    uint64_t sample_sequence_ = 0;
    uint64_t queue_overflow_count_ = 0;
    uint64_t total_committed_ = 0;
};

inline pybind11::object json_to_python(const json& value) {
    return pybind11::module_::import("json").attr("loads")(value.dump());
}

inline pybind11::dict to_dict(const json& value) {
    if (!value.is_object()) {
        return pybind11::dict();
    }
    return json_to_python(value).cast<pybind11::dict>();
}

}  // namespace pico_telemetry_v2
