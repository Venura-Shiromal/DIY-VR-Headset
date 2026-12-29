#define _CRT_SECURE_NO_WARNINGS
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>

#pragma warning(push)
#pragma warning(disable : 4100 4265 4458 4996)
#include <openvr_driver.h>
#pragma warning(pop)

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>

namespace {

struct PoseState {
    double roll_deg = 0.0;
    double pitch_deg = 0.0;
    double yaw_deg = 0.0;
    double x = 0.0;
    double y = 1.6;
    double z = 0.0;
    bool has_packet = false;
};

vr::HmdQuaternion_t QuatConjugate(const vr::HmdQuaternion_t& q) {
    return {q.w, -q.x, -q.y, -q.z};
}

vr::HmdQuaternion_t RpyDegToQuatZYX(double roll_deg, double pitch_deg, double yaw_deg) {
    constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
    const double r = roll_deg * kDeg2Rad * 0.5;
    const double p = pitch_deg * kDeg2Rad * 0.5;
    const double y = yaw_deg * kDeg2Rad * 0.5;

    const double cr = std::cos(r), sr = std::sin(r);
    const double cp = std::cos(p), sp = std::sin(p);
    const double cy = std::cos(y), sy = std::sin(y);

    vr::HmdQuaternion_t q{};
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;

    const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (norm > 0.0) {
        q.w /= norm;
        q.x /= norm;
        q.y /= norm;
        q.z /= norm;
    } else {
        q = {1.0, 0.0, 0.0, 0.0};
    }
    return q;
}

// Multiply two quaternions (a * b), both in (w, x, y, z) order.
vr::HmdQuaternion_t QuatMultiply(const vr::HmdQuaternion_t& a, const vr::HmdQuaternion_t& b) {
    vr::HmdQuaternion_t q{};
    q.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    q.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    q.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    q.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (norm > 0.0) {
        q.w /= norm;
        q.x /= norm;
        q.y /= norm;
        q.z /= norm;
    } else {
        q = {1.0, 0.0, 0.0, 0.0};
    }
    return q;
}

class UdpPoseReceiver {
public:
    UdpPoseReceiver(uint16_t port, double default_y, const char* err_msg)
        : port_(port), default_y_(default_y), err_msg_(err_msg) {
        pose_.y = default_y_;
    }

    ~UdpPoseReceiver() {
        Stop();
    }

    void Start() {
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (running_.load(std::memory_order_acquire)) {
            return;
        }
        Stop();
        running_.store(true, std::memory_order_release);
        thread_ = std::thread(&UdpPoseReceiver::Loop, this);
    }

    void Stop() {
        running_.store(false, std::memory_order_release);
        {
            std::lock_guard<std::mutex> sock_lock(sock_mutex_);
            if (sock_ != INVALID_SOCKET) {
                shutdown(sock_, SD_BOTH);
                closesocket(sock_);
                sock_ = INVALID_SOCKET;
            }
        }
        if (thread_.joinable()) {
            thread_.join();
        }
    }

    PoseState Snapshot() const {
        std::lock_guard<std::mutex> lock(pose_mutex_);
        return pose_;
    }

private:
    void Loop() {
        WSADATA wsa{};
        if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
            vr::VRDriverLog()->Log(err_msg_);
            return;
        }

        SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (s == INVALID_SOCKET) {
            vr::VRDriverLog()->Log(err_msg_);
            WSACleanup();
            return;
        }

        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port_);
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

        u_long non_blocking = 1;
        ioctlsocket(s, FIONBIO, &non_blocking);

        if (bind(s, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == SOCKET_ERROR) {
            vr::VRDriverLog()->Log(err_msg_);
            closesocket(s);
            WSACleanup();
            return;
        }

        {
            std::lock_guard<std::mutex> sock_lock(sock_mutex_);
            if (!running_.load(std::memory_order_acquire)) {
                closesocket(s);
                WSACleanup();
                return;
            }
            sock_ = s;
        }

        char buf[256];
        while (running_.load(std::memory_order_acquire)) {
            sockaddr_in from{};
            int from_len = static_cast<int>(sizeof(from));
            int n = recvfrom(s, buf, static_cast<int>(sizeof(buf) - 1), 0,
                             reinterpret_cast<sockaddr*>(&from), &from_len);
            if (n > 0) {
                buf[n] = '\0';
                double r = 0.0, p = 0.0, y = 0.0;
                double x = 0.0, py = default_y_, z = 0.0;
                int parsed = std::sscanf(buf, "%lf,%lf,%lf,%lf,%lf,%lf",
                                         &r, &p, &y, &x, &py, &z);
                if ((parsed == 3 || parsed == 6) &&
                    std::isfinite(r) && std::isfinite(p) && std::isfinite(y)) {
                    PoseState updated{};
                    updated.has_packet = true;
                    updated.roll_deg = r;
                    updated.pitch_deg = p;
                    updated.yaw_deg = y;
                    if (parsed == 6 &&
                        std::isfinite(x) && std::isfinite(py) && std::isfinite(z)) {
                        updated.x = x;
                        updated.y = py;
                        updated.z = z;
                    } else if (parsed == 3) {
                        updated.x = 0.0;
                        updated.y = default_y_;
                        updated.z = 0.0;
                    }
                    {
                        std::lock_guard<std::mutex> lock(pose_mutex_);
                        pose_ = updated;
                    }
                }
            } else {
                Sleep(2);
            }
        }

        {
            std::lock_guard<std::mutex> sock_lock(sock_mutex_);
            if (sock_ != INVALID_SOCKET) {
                closesocket(sock_);
                sock_ = INVALID_SOCKET;
            }
        }
        WSACleanup();
    }

    uint16_t port_;
    double default_y_;
    const char* err_msg_;

    std::atomic<bool> running_{false};
    std::mutex state_mutex_;
    std::mutex sock_mutex_;
    SOCKET sock_ = INVALID_SOCKET;

    mutable std::mutex pose_mutex_;
    PoseState pose_{};

    std::thread thread_;
};

class AprilTagHmd final : public vr::ITrackedDeviceServerDriver, public vr::IVRDisplayComponent {
public:
    AprilTagHmd() : udp_(9009, 1.6, "apriltag_hmd: UDP init failed") {}

    vr::EVRInitError Activate(uint32_t unObjectId) override {
        object_id_ = unObjectId;
        auto props = vr::VRProperties()->TrackedDeviceToPropertyContainer(object_id_);

        vr::VRProperties()->SetStringProperty(props, vr::Prop_ModelNumber_String, "AprilTag-HMD");
        vr::VRProperties()->SetStringProperty(props, vr::Prop_SerialNumber_String, "APRILTAG-HMD-001");
        vr::VRProperties()->SetStringProperty(props, vr::Prop_ManufacturerName_String, "DIY");
        vr::VRProperties()->SetStringProperty(props, vr::Prop_TrackingSystemName_String, "apriltag");
        vr::VRProperties()->SetBoolProperty(props, vr::Prop_NeverTracked_Bool, false);
        vr::VRProperties()->SetInt32Property(props, vr::Prop_DeviceClass_Int32, vr::TrackedDeviceClass_HMD);

        vr::VRProperties()->SetFloatProperty(props, vr::Prop_UserIpdMeters_Float, 0.063f);
        vr::VRProperties()->SetFloatProperty(props, vr::Prop_UserHeadToEyeDepthMeters_Float, 0.015f);
        vr::VRProperties()->SetFloatProperty(props, vr::Prop_DisplayFrequency_Float, 90.0f);
        vr::VRProperties()->SetFloatProperty(props, vr::Prop_SecondsFromVsyncToPhotons_Float, 0.011f);
        vr::VRProperties()->SetBoolProperty(props, vr::Prop_IsOnDesktop_Bool, true);
        vr::VRProperties()->SetBoolProperty(props, vr::Prop_DisplaySuppressed_Bool, false);
        vr::VRProperties()->SetBoolProperty(props, vr::Prop_WillDriftInYaw_Bool, false);

        udp_.Start();
        return vr::VRInitError_None;
    }

    void Deactivate() override {
        udp_.Stop();
        object_id_ = vr::k_unTrackedDeviceIndexInvalid;
    }

    void EnterStandby() override {}
    void LeaveStandby() override {}

    void* GetComponent(const char* pchComponentNameAndVersion) override {
        if (std::strcmp(pchComponentNameAndVersion, vr::IVRDisplayComponent_Version) == 0) {
            return static_cast<vr::IVRDisplayComponent*>(this);
        }
        return nullptr;
    }

    void DebugRequest(const char*, char*, uint32_t) override {}

    vr::DriverPose_t GetPose() override {
        const PoseState snap = udp_.Snapshot();

        vr::DriverPose_t pose{};
        pose.deviceIsConnected = true;
        pose.poseIsValid = true;
        pose.result = snap.has_packet ? vr::TrackingResult_Running_OK : vr::TrackingResult_Calibrating_InProgress;
        pose.willDriftInYaw = false;
        pose.shouldApplyHeadModel = false;
        pose.poseTimeOffset = 0.0;
        pose.qWorldFromDriverRotation = {1.0, 0.0, 0.0, 0.0};
        pose.qDriverFromHeadRotation = {1.0, 0.0, 0.0, 0.0};

        // Driver reports OpenCV camera axes: +X right, +Y down, +Z forward.
        // SteamVR expects: +X right, +Y up, -Z forward.
        // Convert position: (x, -y, -z).
        // Convert rotation: apply a 180 deg X-axis basis quaternion (0,1,0,0) to the
        // camera-frame quaternion so the result is expressed in SteamVR axes.
        vr::HmdQuaternion_t q_cam = RpyDegToQuatZYX(snap.roll_deg, snap.pitch_deg, snap.yaw_deg);
        const vr::HmdQuaternion_t q_basis_x180 = {0.0, 1.0, 0.0, 0.0};
        pose.qRotation = QuatMultiply(QuatMultiply(q_basis_x180, q_cam), QuatConjugate(q_basis_x180));
        const double yaw_offset = yaw_offset_deg_ * (3.14159265358979323846 / 180.0);
        const double cy = std::cos(yaw_offset), sy = std::sin(yaw_offset);
        const double cx = snap.x;
        const double cy_ = -snap.y;
        const double cz = -snap.z;
        pose.vecPosition[0] = cx * cy + cz * sy;
        pose.vecPosition[1] = cy_;
        pose.vecPosition[2] = -cx * sy + cz * cy;
        return pose;
    }

    void GetWindowBounds(int32_t* pnX, int32_t* pnY, uint32_t* pnWidth, uint32_t* pnHeight) override {
        if (pnX) *pnX = 0;
        if (pnY) *pnY = 0;
        if (pnWidth) *pnWidth = 1920;
        if (pnHeight) *pnHeight = 1080;
    }

    bool IsDisplayOnDesktop() override { return true; }
    bool IsDisplayRealDisplay() override { return false; }

    void GetRecommendedRenderTargetSize(uint32_t* pnWidth, uint32_t* pnHeight) override {
        if (pnWidth) *pnWidth = 1920;
        if (pnHeight) *pnHeight = 1080;
    }

    void GetEyeOutputViewport(
        vr::EVREye eEye,
        uint32_t* pnX,
        uint32_t* pnY,
        uint32_t* pnWidth,
        uint32_t* pnHeight) override {
        if (pnY) *pnY = 0;
        if (pnWidth) *pnWidth = 960;
        if (pnHeight) *pnHeight = 1080;
        if (pnX) *pnX = (eEye == vr::Eye_Left) ? 0 : 960;
    }

    void GetProjectionRaw(
        vr::EVREye /*eEye*/,
        float* pfLeft,
        float* pfRight,
        float* pfTop,
        float* pfBottom) override {
        if (pfLeft) *pfLeft = -1.0f;
        if (pfRight) *pfRight = 1.0f;
        if (pfTop) *pfTop = -1.0f;
        if (pfBottom) *pfBottom = 1.0f;
    }

    vr::DistortionCoordinates_t ComputeDistortion(vr::EVREye /*eEye*/, float fU, float fV) override {
        vr::DistortionCoordinates_t c{};
        c.rfRed[0] = fU;   c.rfRed[1] = fV;
        c.rfGreen[0] = fU; c.rfGreen[1] = fV;
        c.rfBlue[0] = fU;  c.rfBlue[1] = fV;
        return c;
    }

    bool ComputeInverseDistortion(
        vr::HmdVector2_t* pResult,
        vr::EVREye /*eEye*/,
        uint32_t /*unChannel*/,
        float fU,
        float fV) override {
        if (!pResult) return false;
        pResult->v[0] = fU;
        pResult->v[1] = fV;
        return true;
    }

    void RunFrame() override {
        if (object_id_ != vr::k_unTrackedDeviceIndexInvalid) {
            vr::VRServerDriverHost()->TrackedDevicePoseUpdated(object_id_, GetPose(), sizeof(vr::DriverPose_t));
        }
    }

    void SetYawOffsetDeg(double degrees) {
        yaw_offset_deg_ = degrees;
    }

private:
    uint32_t object_id_ = vr::k_unTrackedDeviceIndexInvalid;
    UdpPoseReceiver udp_;
    double yaw_offset_deg_ = 0.0;
};

class DriverProvider final : public vr::IServerTrackedDeviceProvider {
public:
    vr::EVRInitError Init(vr::IVRDriverContext* pDriverContext) override {
        VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

        if (!vr::VRServerDriverHost()->TrackedDeviceAdded(
                "apriltag_hmd_0",
                vr::TrackedDeviceClass_HMD,
                &hmd_)) {
            vr::VRDriverLog()->Log("apriltag_hmd: TrackedDeviceAdded failed");
            return vr::VRInitError_Driver_Failed;
        }

        return vr::VRInitError_None;
    }

    void Cleanup() override {
        hmd_.Deactivate();
        VR_CLEANUP_SERVER_DRIVER_CONTEXT();
    }

    const char* const* GetInterfaceVersions() override {
        return vr::k_InterfaceVersions;
    }

    void RunFrame() override {
        hmd_.RunFrame();
    }

    bool ShouldBlockStandbyMode() override { return false; }
    void EnterStandby() override {}
    void LeaveStandby() override {}

private:
    AprilTagHmd hmd_;
};

DriverProvider g_provider;

} // namespace

extern "C" __declspec(dllexport)
void* HmdDriverFactory(const char* pInterfaceName, int* pReturnCode) {
    if (std::strcmp(pInterfaceName, vr::IServerTrackedDeviceProvider_Version) == 0) {
        if (pReturnCode) *pReturnCode = vr::VRInitError_None;
        return &g_provider;
    }
    if (pReturnCode) *pReturnCode = vr::VRInitError_Init_InterfaceNotFound;
    return nullptr;
}