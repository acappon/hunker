#ifndef RUNLOGGER_H
#define RUNLOGGER_H

// Per-run data log, for untethered tests started from the controller.
//
// A run starts when the robot is enabled (B) and ends 1 s after it is disabled (X, link loss,
// e-stop), so the fall after a cutoff is captured too. Each run is one CSV file in
// ~/hunker_logs/, one row per 5 ms control cycle, plus a few '#' header lines (gains, build).
//
// The robot loop only copies a fixed-size Row into a memory queue (one short mutex hold).
// A separate low-priority thread formats and writes the rows, so a slow SD card write can
// never stall the control loop. If the writer falls far behind, rows are dropped and counted
// (reported in the file and the log), never blocked on.
//
// Fetch over the tether:  scp 'viking@10.42.76.111:hunker_logs/*.csv' .

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "PiMutex.h"

class RunLogger
{
public:
    struct Row
    {
        double t = 0;              // s since run start (steady clock)
        double loopDtMs = 0;       // time since the previous robot cycle
        int state = 0;             // Robot::ROBOT_STATE
        bool enabled = false;      // robot enabled (armed)
        bool drive = false;        // heartbeat actually enabling the SPARKs this cycle
        bool imuOk = false;        // fresh, valid IMU data
        double imuAgeMs = 0;
        double linkAgeMs = 0;      // controller link probe: time since last reply
        double tiltDeg = 0, tiltRateDps = 0;   // tilt used for control (our filter), its rate
        double tiltFusedDeg = NAN;             // BNO085 fused tilt, for comparison
        double tiltAccelDeg = NAN;             // accelerometer direction alone, for comparison
        double tiltAccCompDeg = NAN;           // accel direction minus wheel-derived acceleration
        double aFwd = 0;                       // forward acceleration from the encoders, m/s²
        double accelNorm = NAN;                // |accelerometer|, m/s² (≈ 9.8 at rest; ~0 in free fall)
        int accelGated = 0;                    // 1 = tilt filter ignoring the accel (accelerating/braking)
        long badAccel = 0;                     // implausible accel samples skipped so far (cumulative)
        double errDeg = 0, errRateDps = 0;     // balance error (+ = tipped forward), its rate
        double pTerm = 0, dTerm = 0, bal = 0;  // PD terms and clamped balance output (duty)
        double dutyL = 0, dutyR = 0;           // commanded (right is inverted: − = forward)
        float applL = 0, applR = 0;            // applied output reported by the SPARK
        bool speedOk = false;
        double vL = 0, vR = 0;                 // wheel ground speed m/s, + = forward
        float posL = 0, posR = 0;              // motor rotations (raw encoder)
        float curL = 0, curR = 0;              // A
        float busVL = 0, busVR = 0;            // V
        uint8_t tempL = 0, tempR = 0;          // °C
        uint8_t faultsL = 0, faultsR = 0, warnL = 0, warnR = 0;   // Status 1 active bits
        long s0AgeL = -1, s0AgeR = -1;         // Status 0 age, ms
        double headingDeg = 0, yawRateDps = 0; // integrated IMU yaw (+ = left), its rate
        double steer = 0;                      // heading-hold duty (left +, right −)
        double vTarget = 0;                    // driving: speed target, m/s
        double headingRefDeg = 0;              // heading target (same zero as heading_deg)
        char event[96] = {};                   // non-empty on rows where something happened
    };

    RunLogger();
    ~RunLogger();   // finishes the current run and stops the writer

    // Called once per robot cycle. Starts a run on the rising edge of `enabled`, stops it
    // kPostRollSec after the falling edge. Cheap: copies the row into the queue.
    void cycle(bool enabled, Row& row);

    // Attach a note to the next row (e.g. "Y start", "TILT CUTOFF"). Thread-safe.
    void note(const char* text);

    bool isRecording() const { return m_recording; }

    // One line written as a '#' comment at the top of every run file (gains, limits). Set
    // before the first run.
    void setHeader(const std::string& header);

    static constexpr double kPostRollSec = 1.0;
    static constexpr uint64_t kMinFreeBytes = 1ull << 30;   // don't start a run below 1 GB free
    static constexpr size_t kMaxQueued = 20000;             // ~140 s of rows; beyond that, drop

private:
    struct Cmd
    {
        enum Kind { ROW, START, STOP } kind;
        Row row;
        std::string path;   // START only
    };

    void startRun(double now);
    void stopRun();
    void writerLoop();
    static std::string logDir();

    // PiMutex (priority inheritance): the real-time control thread takes these too.
    PiMutex m_mutex;
    std::condition_variable_any m_cv;
    std::deque<Cmd> m_queue;
    bool m_quit = false;
    std::thread m_writer;

    PiMutex m_noteMutex;
    std::string m_pendingNote;

    std::atomic<bool> m_recording{false};
    bool m_prevEnabled = false;
    bool m_inPostRoll = false;
    double m_postRollEnd = 0;
    double m_runStart = 0;
    double m_lastCycle = 0;
    unsigned m_runNumber = 0;
    uint64_t m_dropped = 0;   // rows dropped this run (queue full)

    std::string m_header;   // set before the writer first reads it (at START)

    // Writer-thread state
    FILE* m_file = nullptr;
    std::atomic<bool> m_writeError{false};   // writer → loop thread, which logs it
    std::string m_writeErrorText;            // written before m_writeError is set
};

#endif   // RUNLOGGER_H
