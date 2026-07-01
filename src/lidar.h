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

    // ── Gear ratio self-calibration ───────────────────────────────────────────
    // Records range profiles over two consecutive LiDAR-plate revolutions, then
    // cross-correlates them to find the angular offset caused by a wrong gear
    // ratio.  Formula: true_ratio = current_ratio * (BINS - lag) / BINS
    enum class CalibState : uint8_t { IDLE, WAIT_WRAP, PROFILE1, PROFILE2, DONE };
    static constexpr int CALIB_BINS = 720;  // 0.5° per bin

    void       startCalibration();
    CalibState calibState()          const { return calibState_.load(); }
    float      calibSuggestedRatio() const { return calibResult_; }
    int        calibProgress()       const;   // 0–100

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

    // Calibration internals
    struct CalibProfile {
        float sumRange[CALIB_BINS]{};
        int   count   [CALIB_BINS]{};
        void  clear() { memset(sumRange, 0, sizeof(sumRange));
                        memset(count,    0, sizeof(count)); }
        float mean(int b) const { return count[b] > 0 ? sumRange[b] / count[b] : 0.f; }
        int   filledBins() const {
            int n = 0; for (int i = 0; i < CALIB_BINS; ++i) n += (count[i] > 0); return n;
        }
    };

    std::atomic<CalibState> calibState_    { CalibState::IDLE };
    float                   calibResult_   = 0.f;
    float                   calibRatioSnap_= 0.f;  // gear ratio captured at calib start
    float                   lastMotorRad_  = 0.f;
    bool                    motorRadInit_  = false;
    CalibProfile            calibProf1_;
    CalibProfile            calibProf2_;
    mutable std::mutex      calibMutex_;

    void runCrossCorr();

    void recvLoop();
    void receivePacket(const uint8_t* data, size_t len);
    void commitPending();
};
