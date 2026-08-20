#include <pybind11/pybind11.h>
#include <pybind11/chrono.h>
#include <pybind11/stl.h>
#include <chrono>
#include <atomic>
#include <cstring>
#include <thread>
#include <iostream>
#include <mutex>
#include <sstream>
#include <array>
#include <algorithm>
#include <nlohmann/json.hpp>
#include "PXREARobotSDK.h"
#include "telemetry_v2_cache.hpp"


using json = nlohmann::json;

std::array<double, 7> LeftControllerPose;
std::array<double, 7> RightControllerPose;
std::array<double, 7> HeadsetPose;

std::array<std::array<double, 7>, 26> LeftHandTrackingState;
double LeftHandScale = 1.0;
int LeftHandIsActive = 0;
std::array<std::array<double, 7>, 26> RightHandTrackingState;
double RightHandScale = 1.0;
int RightHandIsActive = 0;

// Whole body motion data - 24 joints for body tracking
std::array<std::array<double, 7>, 24> BodyJointsPose;  // Position and rotation for each joint
std::array<std::array<double, 6>, 24> BodyJointsVelocity;  // Velocity and angular velocity for each joint
std::array<std::array<double, 6>, 24> BodyJointsAcceleration;  // Acceleration and angular acceleration for each joint
std::array<int64_t, 24> BodyJointsTimestamp;  // IMU timestamp for each joint
int64_t BodyTimeStampNs = 0;  // Body data timestamp
bool BodyDataAvailable = false;  // Flag to indicate if body data is available

std::array<std::array<double, 7>, 3> MotionTrackerPose;  // Position and rotation for each joint
std::array<std::array<double, 6>, 3> MotionTrackerVelocity;  // Velocity and angular velocity for each joint
std::array<std::array<double, 6>, 3> MotionTrackerAcceleration;  // Acceleration and angular acceleration for each joint
std::array<std::string, 3> MotionTrackerSerialNumbers;  // Serial numbers of the motion trackers
int64_t MotionTimeStampNs = 0;  // Motion data timestamp
int NumMotionDataAvailable = 0;  // number of motion trackers


bool LeftMenuButton;
double LeftTrigger;
double LeftGrip;
std::array<double, 2> LeftAxis{0.0, 0.0};
bool LeftAxisClick;
bool LeftPrimaryButton;
bool LeftSecondaryButton;

bool RightMenuButton;
double RightTrigger;
double RightGrip;
std::array<double, 2> RightAxis{0.0, 0.0};
bool RightAxisClick;
bool RightPrimaryButton;
bool RightSecondaryButton;

int64_t TimeStampNs = 0;

// Host arrival time for the most recent complete payload. This is only a
// transport/recorder diagnostic; pose timestamps remain device source clocks.
int64_t HostRecvTimeNs = 0;

// Per-device pose source timestamps copied from the same callback payload.
int64_t LeftPoseTimeStampNs = 0;
int64_t RightPoseTimeStampNs = 0;
int64_t HeadPoseTimeStampNs = 0;

// Transport diagnostics for the fixed PXREADevStateJson buffer. A missing
// terminator means the SDK/service truncated a payload at the ABI boundary.
std::atomic<std::uint64_t> StateJsonTruncatedCount{0};
std::atomic<std::uint64_t> JsonParseFailureCount{0};
std::atomic<std::uint64_t> CallbackPayloadCount{0};
std::atomic<std::uint64_t> LastPayloadSizeBytes{0};

std::mutex leftMutex;
std::mutex rightMutex;
std::mutex headsetPoseMutex;
std::mutex timestampMutex;
std::mutex leftHandMutex;
std::mutex rightHandMutex;
std::mutex bodyMutex;  // Mutex for body tracking data
std::mutex motionMutex;
std::mutex deviceIdMutex;
std::string PicoDeviceId;

pico_telemetry_v2::Cache TelemetryV2;

void observeDeviceId(const char* value) {
    if (value == nullptr || value[0] == '\0') {
        return;
    }
    std::lock_guard<std::mutex> lock(deviceIdMutex);
    PicoDeviceId = value;
}

void clearDeviceIdIfMatching(const char* value) {
    std::lock_guard<std::mutex> lock(deviceIdMutex);
    if (value == nullptr || PicoDeviceId == value) {
        PicoDeviceId.clear();
    }
}

std::string getDeviceId() {
    std::lock_guard<std::mutex> lock(deviceIdMutex);
    return PicoDeviceId;
}


std::array<double, 7> stringToPoseArray(const std::string& poseStr) {
    std::array<double, 7> result{0};
    std::stringstream ss(poseStr);
    std::string value;
    int i = 0;
    while (std::getline(ss, value, ',') && i < 7) {
        result[i++] = std::stod(value);
    }
    return result;
}

std::array<double, 6> stringToVelocityArray(const std::string& velocityStr) {
    std::array<double, 6> result{0};
    std::stringstream ss(velocityStr);
    std::string value;
    int i = 0;
    while (std::getline(ss, value, ',') && i < 6) {
        result[i++] = std::stod(value);
    }
    return result;
}

void OnPXREAClientCallback(void* context, PXREAClientCallbackType type, int status, void* userData)
{
    switch (type)
    {
    case PXREAServerConnect:
        std::cout << "server connect\n" << std::endl;
        break;
    case PXREAServerDisconnect:
        std::cout << "server disconnect\n" << std::endl;
        break;
    case PXREADeviceFind:
        observeDeviceId((const char*)userData);
        std::cout << "device found\n" << (const char*)userData << std::endl;
        break;
    case PXREADeviceMissing:
        clearDeviceIdIfMatching((const char*)userData);
        std::cout << "device missing\n" << (const char*)userData << std::endl;
        break;
    case PXREADeviceConnect:
        std::cout << "device connect\n" << (const char*)userData << status << std::endl;
        break;
    case PXREADeviceStateJson: {
        auto& dsj = *((PXREADevStateJson*)userData);
        observeDeviceId(dsj.devID);
        ++CallbackPayloadCount;

        // PXREADevStateJson is a fixed-size C ABI buffer. Do not hand it to
        // nlohmann::json as a C string until we have proved that it contains a
        // terminating NUL; strncpy-based service code can otherwise leave an
        // unterminated/truncated payload and trigger an out-of-bounds read.
        const std::size_t state_json_capacity = sizeof(dsj.stateJson);
        const void* terminator = std::memchr(dsj.stateJson, '\0', state_json_capacity);
        if (terminator == nullptr) {
            LastPayloadSizeBytes.store(state_json_capacity, std::memory_order_relaxed);
            ++StateJsonTruncatedCount;
            std::cerr << "PICO state JSON truncated: no NUL within "
                      << state_json_capacity << " bytes\n";
            {
                std::lock_guard<std::mutex> lock(timestampMutex);
                TimeStampNs = 0;
            }
            break;
        }
        const std::size_t payload_size =
            static_cast<const char*>(terminator) - dsj.stateJson;
        LastPayloadSizeBytes.store(payload_size, std::memory_order_relaxed);

        const int64_t host_recv_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();

        // Legacy getters are independently locked caches. Mark them as being
        // updated while this callback parses the payload. The v2 cache below is
        // the authoritative pose path and is committed as one complete frame.
        {
            std::lock_guard<std::mutex> lock(timestampMutex);
            TimeStampNs = -1;
            HostRecvTimeNs = host_recv_ns;
        }

        bool committed = false;
        try {
            json data = json::parse(std::string(dsj.stateJson, payload_size));
            if (data.contains("value")) {
                json value;
                if (data["value"].is_string()) {
                    value = json::parse(data["value"].get<std::string>());
                } else if (data["value"].is_object()) {
                    value = data["value"];
                } else {
                    throw std::runtime_error("PICO state JSON value is neither string nor object");
                }

                // Build and publish the complete head/left/right telemetry frame
                // before best-effort legacy cache decoding. Host arrival and
                // payload size are part of the same mutex-protected snapshot.
                committed = TelemetryV2.update(value, host_recv_ns, payload_size);

                int64_t left_pose_timestamp_ns = 0;
                int64_t right_pose_timestamp_ns = 0;
                int64_t head_pose_timestamp_ns = 0;
                const auto controller_it = value.find("Controller");
                if (controller_it != value.end() && controller_it->is_object()) {
                    const auto& controller = *controller_it;
                    if (controller.contains("left")) {
                        auto& left = controller["left"];
                        left_pose_timestamp_ns = pico_telemetry_v2::device_pose_timestamp_ns(left);
                        std::lock_guard<std::mutex> lock(leftMutex);
                        LeftControllerPose = stringToPoseArray(left["pose"].get<std::string>());
                        LeftTrigger = left["trigger"].get<double>();
                        LeftGrip = left["grip"].get<double>();
                        LeftMenuButton = left["menuButton"].get<bool>();
                        LeftAxis[0] = left["axisX"].get<double>();
                        LeftAxis[1] = left["axisY"].get<double>();
                        LeftAxisClick = left["axisClick"].get<bool>();
                        LeftPrimaryButton = left["primaryButton"].get<bool>();
                        LeftSecondaryButton = left["secondaryButton"].get<bool>();
                        LeftPoseTimeStampNs = left_pose_timestamp_ns;
                    } else {
                        std::lock_guard<std::mutex> lock(leftMutex);
                        LeftPoseTimeStampNs = 0;
                    }
                    if (controller.contains("right")) {
                        auto& right = controller["right"];
                        right_pose_timestamp_ns = pico_telemetry_v2::device_pose_timestamp_ns(right);
                        std::lock_guard<std::mutex> lock(rightMutex);
                        RightControllerPose = stringToPoseArray(right["pose"].get<std::string>());
                        RightTrigger = right["trigger"].get<double>();
                        RightGrip = right["grip"].get<double>();
                        RightMenuButton = right["menuButton"].get<bool>();
                        RightAxis[0] = right["axisX"].get<double>();
                        RightAxis[1] = right["axisY"].get<double>();
                        RightAxisClick = right["axisClick"].get<bool>();
                        RightPrimaryButton = right["primaryButton"].get<bool>();
                        RightSecondaryButton = right["secondaryButton"].get<bool>();
                        RightPoseTimeStampNs = right_pose_timestamp_ns;
                    } else {
                        std::lock_guard<std::mutex> lock(rightMutex);
                        RightPoseTimeStampNs = 0;
                    }
                } else {
                    std::lock_guard<std::mutex> left_lock(leftMutex);
                    std::lock_guard<std::mutex> right_lock(rightMutex);
                    LeftPoseTimeStampNs = 0;
                    RightPoseTimeStampNs = 0;
                }

                if (value.contains("Head")) {
                    auto& headset = value["Head"];
                    head_pose_timestamp_ns = pico_telemetry_v2::device_pose_timestamp_ns(headset);
                    std::lock_guard<std::mutex> lock(headsetPoseMutex);
                    HeadsetPose = stringToPoseArray(headset["pose"].get<std::string>());
                    HeadPoseTimeStampNs = head_pose_timestamp_ns;
                } else {
                    std::lock_guard<std::mutex> lock(headsetPoseMutex);
                    HeadPoseTimeStampNs = 0;
                }

                int64_t packet_timestamp_ns =
                    pico_telemetry_v2::read_timestamp_ns(value, "client_monotonic_ns", "timeStampNs");
                packet_timestamp_ns = std::max({
                    packet_timestamp_ns,
                    left_pose_timestamp_ns,
                    right_pose_timestamp_ns,
                    head_pose_timestamp_ns,
                });
                {
                    std::lock_guard<std::mutex> lock(timestampMutex);
                    TimeStampNs = packet_timestamp_ns;
                }

                // The remaining legacy caches are kept for API compatibility.
                if (value.contains("Hand") && value["Hand"].is_object()) {
                    auto& hands = value["Hand"];
                    if (hands.contains("leftHand")) {
                        auto& leftHand = hands["leftHand"];
                        std::lock_guard<std::mutex> lock(leftHandMutex);
                        LeftHandScale = leftHand["scale"].get<double>();
                        LeftHandIsActive = leftHand["isActive"].get<int>();
                        for (int i = 0; i < 26; i++) {
                            LeftHandTrackingState[i] = stringToPoseArray(
                                leftHand["HandJointLocations"][i]["p"].get<std::string>());
                        }
                    }
                    if (hands.contains("rightHand")) {
                        auto& rightHand = hands["rightHand"];
                        std::lock_guard<std::mutex> lock(rightHandMutex);
                        RightHandScale = rightHand["scale"].get<double>();
                        RightHandIsActive = rightHand["isActive"].get<int>();
                        for (int i = 0; i < 26; i++) {
                            RightHandTrackingState[i] = stringToPoseArray(
                                rightHand["HandJointLocations"][i]["p"].get<std::string>());
                        }
                    }
                }

                // Preserve the existing body and motion tracker compatibility
                // getters. They are not part of the pose snapshot contract.
                if (value.contains("Body")) {
                    auto& body = value["Body"];
                    std::lock_guard<std::mutex> lock(bodyMutex);
                    if (body.contains("timeStampNs")) {
                        BodyTimeStampNs = body["timeStampNs"].get<int64_t>();
                    }
                    if (body.contains("joints") && body["joints"].is_array()) {
                        const auto& joints = body["joints"];
                        const int joint_count = std::min(static_cast<int>(joints.size()), 24);
                        for (int i = 0; i < joint_count; i++) {
                            const auto& joint = joints[i];
                            if (joint.contains("p")) {
                                BodyJointsPose[i] = stringToPoseArray(joint["p"].get<std::string>());
                            }
                            if (joint.contains("va")) {
                                BodyJointsVelocity[i] = stringToVelocityArray(joint["va"].get<std::string>());
                            }
                            if (joint.contains("wva")) {
                                BodyJointsAcceleration[i] = stringToVelocityArray(joint["wva"].get<std::string>());
                            }
                            if (joint.contains("t")) {
                                BodyJointsTimestamp[i] = joint["t"].get<int64_t>();
                            }
                        }
                        BodyDataAvailable = true;
                    }
                }
                if (value.contains("Motion")) {
                    auto& motion = value["Motion"];
                    std::lock_guard<std::mutex> lock(motionMutex);
                    if (motion.contains("timeStampNs")) {
                        MotionTimeStampNs = motion["timeStampNs"].get<int64_t>();
                    }
                    if (motion.contains("joints") && motion["joints"].is_array()) {
                        const auto& joints = motion["joints"];
                        NumMotionDataAvailable = std::min(static_cast<int>(joints.size()), 3);
                        for (int i = 0; i < NumMotionDataAvailable; i++) {
                            const auto& joint = joints[i];
                            if (joint.contains("p")) {
                                MotionTrackerPose[i] = stringToPoseArray(joint["p"].get<std::string>());
                            }
                            if (joint.contains("va")) {
                                MotionTrackerVelocity[i] = stringToVelocityArray(joint["va"].get<std::string>());
                            }
                            if (joint.contains("wva")) {
                                MotionTrackerAcceleration[i] = stringToVelocityArray(joint["wva"].get<std::string>());
                            }
                            if (joint.contains("sn")) {
                                MotionTrackerSerialNumbers[i] = joint["sn"].get<std::string>();
                            }
                        }
                    }
                }
                committed = true;
            }
        } catch (const json::exception& e) {
            ++JsonParseFailureCount;
            std::cerr << "JSON parsing error: " << e.what() << std::endl;
        } catch (const std::exception& e) {
            ++JsonParseFailureCount;
            std::cerr << "PICO callback error: " << e.what() << std::endl;
        }

        if (!committed) {
            std::lock_guard<std::mutex> lock(timestampMutex);
            TimeStampNs = 0;
        }
        break;
    }
    }
}

void init() {
    if (PXREAInit(NULL, OnPXREAClientCallback, PXREAFullMask) != 0) {
        throw std::runtime_error("PXREAInit failed");
    }
}

void deinit() {
    PXREADeinit();
}

std::array<double, 7> getLeftControllerPose() {
    std::lock_guard<std::mutex> lock(leftMutex);
    return LeftControllerPose;
}

std::array<double, 7> getRightControllerPose() {
    std::lock_guard<std::mutex> lock(rightMutex);
    return RightControllerPose;
}

std::array<double, 7> getHeadsetPose() {
    std::lock_guard<std::mutex> lock(headsetPoseMutex);
    return HeadsetPose;
}

double getLeftTrigger() {
    std::lock_guard<std::mutex> lock(leftMutex);
    return LeftTrigger;
}

double getLeftGrip() {
    std::lock_guard<std::mutex> lock(leftMutex);
    return LeftGrip;
}

double getRightTrigger() {
    std::lock_guard<std::mutex> lock(rightMutex);
    return RightTrigger;
}

double getRightGrip() {
    std::lock_guard<std::mutex> lock(rightMutex);
    return RightGrip;
}

bool getLeftMenuButton() {
    std::lock_guard<std::mutex> lock(leftMutex);
    return LeftMenuButton;
}

bool getRightMenuButton() {
    std::lock_guard<std::mutex> lock(rightMutex);
    return RightMenuButton;
}

bool getLeftAxisClick() {
    std::lock_guard<std::mutex> lock(leftMutex);
    return LeftAxisClick;
}

bool getRightAxisClick() {
    std::lock_guard<std::mutex> lock(rightMutex);
    return RightAxisClick;
}

std::array<double, 2> getLeftAxis() {
    std::lock_guard<std::mutex> lock(leftMutex);
    return LeftAxis;
}


std::array<double, 2> getRightAxis() {
    std::lock_guard<std::mutex> lock(rightMutex);
    return RightAxis;
}

bool getLeftPrimaryButton() {
    std::lock_guard<std::mutex> lock(leftMutex);
    return LeftPrimaryButton;
}

bool getRightPrimaryButton() {
    std::lock_guard<std::mutex> lock(rightMutex);
    return RightPrimaryButton;
}

bool getLeftSecondaryButton() {
    std::lock_guard<std::mutex> lock(leftMutex);
    return LeftSecondaryButton;
}

bool getRightSecondaryButton() {
    std::lock_guard<std::mutex> lock(rightMutex);
    return RightSecondaryButton;
}

int64_t getTimeStampNs() {
    std::lock_guard<std::mutex> lock(timestampMutex);
    return TimeStampNs;
}

pybind11::dict getTrackingFrameV2() {
    return pico_telemetry_v2::to_dict(TelemetryV2.frame());
}

pybind11::dict getDeviceImuV1(const char* device_name) {
    const json frame = TelemetryV2.frame();
    const auto devices = frame.find("devices");
    if (devices == frame.end() || !devices->is_object()) {
        return pybind11::dict();
    }
    const auto device = devices->find(device_name);
    if (device == devices->end() || !device->is_object()) {
        return pybind11::dict();
    }
    const auto imu = device->find("imu_v1");
    return imu != device->end() && imu->is_object()
               ? pico_telemetry_v2::to_dict(*imu)
               : pybind11::dict();
}

pybind11::dict getHeadImuV1() { return getDeviceImuV1("head"); }
pybind11::dict getLeftControllerImuV1() { return getDeviceImuV1("left"); }
pybind11::dict getRightControllerImuV1() { return getDeviceImuV1("right"); }

pybind11::list drainTrackingFramesV2(std::size_t max_frames) {
    auto frames = TelemetryV2.drain(max_frames);
    json batch = json::array();
    for (auto& frame : frames) {
        batch.push_back(std::move(frame));
    }
    return pico_telemetry_v2::json_to_python(batch).cast<pybind11::list>();
}

pybind11::dict getTrackingQueueStatsV2() {
    return pico_telemetry_v2::to_dict(TelemetryV2.queue_stats());
}

void setTrackingQueueCapacityV2(std::size_t capacity) {
    TelemetryV2.set_queue_capacity(capacity);
}

int64_t getHostSteadyTimeNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

int64_t getHostRecvTimeNs() {
    std::lock_guard<std::mutex> lock(timestampMutex);
    return HostRecvTimeNs;
}

int64_t getLeftControllerPoseTimeStampNs() {
    std::lock_guard<std::mutex> lock(leftMutex);
    return LeftPoseTimeStampNs;
}

int64_t getRightControllerPoseTimeStampNs() {
    std::lock_guard<std::mutex> lock(rightMutex);
    return RightPoseTimeStampNs;
}

int64_t getHeadPoseTimeStampNs() {
    std::lock_guard<std::mutex> lock(headsetPoseMutex);
    return HeadPoseTimeStampNs;
}

std::uint64_t getStateJsonTruncatedCount() {
    return StateJsonTruncatedCount.load(std::memory_order_relaxed);
}

std::uint64_t getJsonParseFailureCount() {
    return JsonParseFailureCount.load(std::memory_order_relaxed);
}

std::uint64_t getCallbackPayloadCount() {
    return CallbackPayloadCount.load(std::memory_order_relaxed);
}

std::uint64_t getLastPayloadSizeBytes() {
    return LastPayloadSizeBytes.load(std::memory_order_relaxed);
}

std::array<std::array<double, 7>, 26> getLeftHandTrackingState() {
    std::lock_guard<std::mutex> lock(leftHandMutex);
    return LeftHandTrackingState;
}

int getLeftHandScale() {
    std::lock_guard<std::mutex> lock(leftHandMutex);
    return LeftHandScale;
}

int getLeftHandIsActive() {
    std::lock_guard<std::mutex> lock(leftHandMutex);
    return LeftHandIsActive;
}

std::array<std::array<double, 7>, 26> getRightHandTrackingState() {
    std::lock_guard<std::mutex> lock(rightHandMutex);
    return RightHandTrackingState;
}

int getRightHandScale() {
    std::lock_guard<std::mutex> lock(rightHandMutex);
    return RightHandScale;
}

int getRightHandIsActive() {
    std::lock_guard<std::mutex> lock(rightHandMutex);
    return RightHandIsActive;
}

// Body tracking functions
bool isBodyDataAvailable() {
    std::lock_guard<std::mutex> lock(bodyMutex);
    return BodyDataAvailable;
}

std::array<std::array<double, 7>, 24> getBodyJointsPose() {
    std::lock_guard<std::mutex> lock(bodyMutex);
    return BodyJointsPose;
}

std::array<std::array<double, 6>, 24> getBodyJointsVelocity() {
    std::lock_guard<std::mutex> lock(bodyMutex);
    return BodyJointsVelocity;
}

std::array<std::array<double, 6>, 24> getBodyJointsAcceleration() {
    std::lock_guard<std::mutex> lock(bodyMutex);
    return BodyJointsAcceleration;
}

std::array<int64_t, 24> getBodyJointsTimestamp() {
    std::lock_guard<std::mutex> lock(bodyMutex);
    return BodyJointsTimestamp;
}

int64_t getBodyTimeStampNs() {
    std::lock_guard<std::mutex> lock(bodyMutex);
    return BodyTimeStampNs;
}

int numMotionDataAvailable() {
    std::lock_guard<std::mutex> lock(motionMutex);
    return NumMotionDataAvailable;
}

std::vector<std::array<double, 7>> getMotionTrackerPose() {
    std::lock_guard<std::mutex> lock(motionMutex);
    std::vector<std::array<double, 7>> result;
    for (int i = 0; i < NumMotionDataAvailable; i++) {
        result.push_back(MotionTrackerPose[i]);
    }
    return result;
}

std::vector<std::array<double, 6>> getMotionTrackerVelocity() {
    std::lock_guard<std::mutex> lock(motionMutex);
    std::vector<std::array<double, 6>> result;
    for (int i = 0; i < NumMotionDataAvailable; i++) {
        result.push_back(MotionTrackerVelocity[i]);
    }
    return result;
}

std::vector<std::array<double, 6>> getMotionTrackerAcceleration() {
    std::lock_guard<std::mutex> lock(motionMutex);
    std::vector<std::array<double, 6>> result;
    for (int i = 0; i < NumMotionDataAvailable; i++) {
        result.push_back(MotionTrackerAcceleration[i]);
    }
    return result;
}

std::vector<std::string> getMotionTrackerSerialNumbers() {
    std::lock_guard<std::mutex> lock(motionMutex);
    std::vector<std::string> result;
    for (int i = 0; i < NumMotionDataAvailable; i++) {
        result.push_back(MotionTrackerSerialNumbers[i]);
    }
    return result;
}

int64_t getMotionTimeStampNs() {
    std::lock_guard<std::mutex> lock(motionMutex);
    return MotionTimeStampNs;
}

int DeviceControlJsonWrapper(const std::string& dev_id, const std::string& json_str) {
    const int rc = PXREADeviceControlJson(dev_id.c_str(), json_str.c_str());
    if (rc != 0) {
        throw std::runtime_error("device_control_json failed");
    }
    return rc; // 0
}

int SendBytesToDeviceWrapper(const std::string& dev_id, pybind11::bytes blob) {
    std::string s = blob;  // copy Python bytes to std::string
    const int rc = PXREASendBytesToDevice(dev_id.c_str(), s.data(), static_cast<unsigned>(s.size()));
    if (rc != 0) {
        throw std::runtime_error("send_bytes_to_device failed");
    }
    return rc; // 0
}


PYBIND11_MODULE(xrobotoolkit_sdk, m) {
    m.def("init", &init, "Initialize the PXREARobot SDK.");
    m.def("get_device_id", &getDeviceId, "Get the active PICO device ID.");
    m.def("close", &deinit, "Deinitialize the PXREARobot SDK.");
    m.def("get_left_controller_pose", &getLeftControllerPose, "Get the left controller pose.");
    m.def("get_right_controller_pose", &getRightControllerPose, "Get the right controller pose.");
    m.def("get_headset_pose", &getHeadsetPose, "Get the headset pose.");
    m.def("get_left_trigger", &getLeftTrigger, "Get the left trigger value.");
    m.def("get_left_grip", &getLeftGrip, "Get the left grip value.");
    m.def("get_right_trigger", &getRightTrigger, "Get the right trigger value.");
    m.def("get_right_grip", &getRightGrip, "Get the right grip value.");
    m.def("get_left_menu_button", &getLeftMenuButton, "Get the left menu button state.");
    m.def("get_right_menu_button", &getRightMenuButton, "Get the right menu button state.");
    m.def("get_left_axis_click", &getLeftAxisClick, "Get the left axis click state.");
    m.def("get_right_axis_click", &getRightAxisClick, "Get the right axis click state.");
    m.def("get_left_axis", &getLeftAxis, "Get the left axis values (x, y).");
    m.def("get_right_axis", &getRightAxis, "Get the right axis values (x, y).");
    m.def("get_X_button", &getLeftPrimaryButton, "Get the left primary button state.");
    m.def("get_A_button", &getRightPrimaryButton, "Get the right primary button state.");
    m.def("get_Y_button", &getLeftSecondaryButton, "Get the left secondary button state.");
    m.def("get_B_button", &getRightSecondaryButton, "Get the right secondary button state.");
    m.def("get_time_stamp_ns", &getTimeStampNs, "Get the timestamp in nanoseconds.");
    m.def("get_head_imu_v1", &getHeadImuV1,
          "Get the latest headset native kinematics bundle.");
    m.def("get_left_controller_imu_v1", &getLeftControllerImuV1,
          "Get the latest left-controller native kinematics bundle.");
    m.def("get_right_controller_imu_v1", &getRightControllerImuV1,
          "Get the latest right-controller native kinematics bundle.");
    m.def("get_tracking_frame_v2", &getTrackingFrameV2,
          "Atomically get the complete head/left/right pose frame.");
    m.def("drain_tracking_frames_v2", &drainTrackingFramesV2,
          pybind11::arg("max_frames") = 256,
          "Drain complete tracking frames in callback commit order.");
    m.def("get_tracking_queue_stats_v2", &getTrackingQueueStatsV2,
          "Get tracking callback queue capacity, backlog, and overflow counters.");
    m.def("set_tracking_queue_capacity_v2", &setTrackingQueueCapacityV2,
          pybind11::arg("capacity"),
          "Set the bounded tracking callback queue capacity.");
    m.def("get_host_steady_time_ns", &getHostSteadyTimeNs,
          "Read the steady clock used for callback host receive timestamps.");
    m.def("get_host_recv_time_ns", &getHostRecvTimeNs,
          "Get host arrival timestamp for the most recent payload.");
    m.def("get_left_controller_pose_timestamp_ns", &getLeftControllerPoseTimeStampNs,
          "Get left controller pose source timestamp.");
    m.def("get_right_controller_pose_timestamp_ns", &getRightControllerPoseTimeStampNs,
          "Get right controller pose source timestamp.");
    m.def("get_head_pose_timestamp_ns", &getHeadPoseTimeStampNs,
          "Get head pose source timestamp.");
    m.def("get_state_json_truncated_count", &getStateJsonTruncatedCount,
          "Get count of state JSON payloads truncated at the fixed ABI buffer.");
    m.def("get_json_parse_failure_count", &getJsonParseFailureCount,
          "Get count of state JSON parse/callback failures.");
    m.def("get_callback_payload_count", &getCallbackPayloadCount,
          "Get count of received state JSON callbacks.");
    m.def("get_last_payload_size_bytes", &getLastPayloadSizeBytes,
          "Get size of the last NUL-terminated state JSON payload.");
    m.def("get_left_hand_tracking_state", &getLeftHandTrackingState, "Get the left hand state.");
    m.def("get_right_hand_tracking_state", &getRightHandTrackingState, "Get the right hand state.");
    m.def("get_left_hand_is_active", &getLeftHandIsActive, "Get the left hand tracking quality (0 = low, 1 = high).");
    m.def("get_right_hand_is_active", &getRightHandIsActive, "Get the right hand tracking quality (0 = low, 1 = high).");
    
    // Body tracking functions
    m.def("is_body_data_available", &isBodyDataAvailable, "Check if body tracking data is available.");
    m.def("get_body_joints_pose", &getBodyJointsPose, "Get the body joints pose data (24 joints, 7 values each: x,y,z,qx,qy,qz,qw).");
    m.def("get_body_joints_velocity", &getBodyJointsVelocity, "Get the body joints velocity data (24 joints, 6 values each: vx,vy,vz,wx,wy,wz).");
    m.def("get_body_joints_acceleration", &getBodyJointsAcceleration, "Get the body joints acceleration data (24 joints, 6 values each: ax,ay,az,wax,way,waz).");
    m.def("get_body_joints_timestamp", &getBodyJointsTimestamp, "Get the body joints IMU timestamp data (24 joints).");
    m.def("get_body_timestamp_ns", &getBodyTimeStampNs, "Get the body data timestamp in nanoseconds.");

    // Motion tracker functions
    m.def("num_motion_data_available", &numMotionDataAvailable, "Check if motion tracker data is available.");
    m.def("get_motion_tracker_pose", &getMotionTrackerPose, "Get the motion tracker pose data (3 trackers, 7 values each: x,y,z,qx,qy,qz,qw).");
    m.def("get_motion_tracker_velocity", &getMotionTrackerVelocity, "Get the motion tracker velocity data (3 trackers, 6 values each: vx,vy,vz,wx,wy,wz).");
    m.def("get_motion_tracker_acceleration", &getMotionTrackerAcceleration, "Get the motion tracker acceleration data (3 trackers, 6 values each: ax,ay,az,wax,way,waz).");
    m.def("get_motion_tracker_serial_numbers", &getMotionTrackerSerialNumbers, "Get the serial numbers of the motion trackers.");
    m.def("get_motion_timestamp_ns", &getMotionTimeStampNs, "Get the motion data timestamp in nanoseconds.");
    

    // send json bytes functions
    m.def("device_control_json", &DeviceControlJsonWrapper, "Send a JSON control command to a device");
    m.def("send_bytes_to_device", &SendBytesToDeviceWrapper, "Send raw bytes to a device");
    
    m.doc() = "Python bindings for PXREARobot SDK using pybind11.";
}
