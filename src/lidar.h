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
        int32_t   motor_angle;   // wrap_2pi_14b result restored from 3 packed bytes
        uint16_t  azimuth_cdeg;
    };

    LidarSystem() = default;
    ~LidarSystem();

    bool connect(uint16_t port);
    void disconnect();
    bool isConnected() const { return running_; }

    // Decode a 1242-byte modified packet to LidarPoints (includes motor_angle)
    static std::vector<LidarPoint> decodeModifiedPacket(const uint8_t* data, size_t len);

    // Thread-safe snapshot of all buffered frames (non-destructive)
    std::vector<Frame> getFrames() const;

    // Moves all buffered frames out of the internal deque and returns them.
    // More efficient than getFrames() when frames will only be consumed once.
    std::vector<Frame> drainFrames();

    // Returns true and consumes the flag if a new frame arrived since last call
    bool pollNewFrame();

    // ── Scan registration interface ───────────────────────────────────────────
    //
    // drainRevolutions() returns point clouds for complete VLP-16 revolutions
    // (detected by azimuth wraparound).  Each revolution is one full horizontal
    // sweep — call this from the main thread each frame and feed non-empty
    // results into the GICP aligner in scene.cpp.
    //
    // setScanCorrection() lets scene.cpp push a corrected cumulative transform
    // back to the lidar thread.  It is applied to every incoming point so the
    // display automatically reflects the latest alignment.
    using Revolution = std::vector<glm::vec3>;
    std::vector<Revolution> drainRevolutions();
    void setScanCorrection(const glm::mat4& T);

    // Latest packet timestamp (microseconds since top of hour), 0 if none received
    uint32_t latestTimestamp() const { return latestTimestamp_.load(); }

    // Settings — set before connect()
    int      bufferDepth       = 1024;
    int      maxPointsPerFrame = 2000;
    uint16_t port              = 9000;

	float zadjust = 0*M_PI/180.f;
	float motor_gear_ratio = 1.47435294f;	//this is off - want to correct
	unwrap_state_t gl_unwrapper = {0};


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

    // Revolution accumulation — one entry per full horizontal sweep
    mutable std::mutex       revMutex_;
    std::deque<Revolution>   revolutions_;   // completed revolutions, max 5
    Revolution               revPending_;    // points accumulating in current revolution

    // Scan correction — written by scene.cpp (main thread) after GICP,
    // read by receivePacket() (receive thread).  Protected by its own mutex
    // so the two locks never nest and there is no deadlock risk.
    mutable std::mutex scanCorrectionMutex_;
    glm::mat4          scanCorrection_ = glm::mat4(1.f);  // identity until first GICP

    void recvLoop();
    void receivePacket(const uint8_t* data, size_t len);
    void commitPending();
    void commitRevolution();  // called when azimuth wraps — packages revPending_
};
