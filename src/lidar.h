#pragma once
#include "tinycsocket.h"
#include <glm/glm.hpp>
#include <vector>
#include <deque>
#include <mutex>
#include <thread>
#include <atomic>
#include <cstdint>
#include "trig_fixed.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

class LidarSystem {
public:
    using Frame = std::vector<glm::vec3>;

    struct LidarPoint {
        glm::vec3 pos;
        int32_t   motor_angle;
        uint16_t  azimuth_cdeg;
    };

    LidarSystem() = default;
    ~LidarSystem();

    bool connect(uint16_t port);
    void disconnect();
    bool isConnected() const { return running_; }

    static std::vector<LidarPoint> decodeModifiedPacket(const uint8_t* data, size_t len);

    std::vector<Frame> getFrames() const;
    std::vector<Frame> drainFrames();
    bool pollNewFrame();

    uint32_t latestTimestamp() const { return latestTimestamp_.load(); }

    // Settings — set before connect()
    int      bufferDepth       = 1024;
    int      maxPointsPerFrame = 2000;
    uint16_t port              = 9000;

    float zadjust          = 0 * M_PI / 180.f;
    float motor_gear_ratio = 1.47435294f;
    unwrap_state_t gl_unwrapper = {0};

    // Motor angle EMA smoothing — keep at 0; filtering is done in the frame shaper.
    float motorEmaAlpha = 0.0f;

private:
    TcsSocket           socket_      = TCS_SOCKET_INVALID;
    std::thread         recvThread_;
    std::atomic<bool>   running_     = false;

    mutable std::mutex  framesMutex_;
    std::deque<Frame>   frames_;
    Frame               pending_;
    float               lastAzimuth_ = -1.f;
    std::atomic<bool>     newFrameFlag_    = false;
    std::atomic<uint32_t> latestTimestamp_ = 0;

    float smoothedMotorRad_ = 0.f;   // EMA state for motor angle

    void recvLoop();
    void receivePacket(const uint8_t* data, size_t len);
    void commitPending();
};
