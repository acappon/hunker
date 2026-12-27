#include "common.h"

#include <cerrno>
#include <cstdlib>
#include <ctime>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/statvfs.h>

extern std::shared_ptr<RobotNode> g_myRobotNode;

#ifndef HUNKER_GIT_REV
#define HUNKER_GIT_REV "unknown"
#endif

static double steadyNow()
{
    using namespace std::chrono;
    return duration<double>(steady_clock::now().time_since_epoch()).count();
}

RunLogger::RunLogger()
{
    m_writer = std::thread(&RunLogger::writerLoop, this);
}

RunLogger::~RunLogger()
{
    if (m_recording)
    {
        stopRun();
    }
    {
        std::lock_guard<PiMutex> lock(m_mutex);
        m_quit = true;
    }
    m_cv.notify_one();
    if (m_writer.joinable())
    {
        m_writer.join();
    }
}

std::string RunLogger::logDir()
{
    const char* home = std::getenv("HOME");
    return std::string(home ? home : "/home/viking") + "/hunker_logs";
}

void RunLogger::setHeader(const std::string& header)
{
    m_header = header;
}

void RunLogger::note(const char* text)
{
    std::lock_guard<PiMutex> lock(m_noteMutex);
    if (!m_pendingNote.empty())
    {
        m_pendingNote += "; ";
    }
    m_pendingNote += text;
}

void RunLogger::startRun(double now)
{
    const std::string dir = logDir();
    mkdir(dir.c_str(), 0755);   // EEXIST is fine

    struct statvfs fs{};
    if (statvfs(dir.c_str(), &fs) != 0)
    {
        g_myRobotNode->writeLog("RunLogger: cannot access %s (%s), run NOT recorded", dir.c_str(), std::strerror(errno));
        return;
    }
    const uint64_t freeBytes = static_cast<uint64_t>(fs.f_bavail) * fs.f_frsize;
    if (freeBytes < kMinFreeBytes)
    {
        g_myRobotNode->writeLog("RunLogger: only %.0f MB free, run NOT recorded", freeBytes / 1e6);
        return;
    }

    char stamp[32];
    const std::time_t wallNow = std::time(nullptr);
    std::tm tm{};
    localtime_r(&wallNow, &tm);
    std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", &tm);

    ++m_runNumber;
    m_dropped = 0;
    m_runStart = now;
    m_recording = true;

    Cmd cmd{Cmd::START, {}, dir + "/run_" + stamp + ".csv"};
    {
        std::lock_guard<PiMutex> lock(m_mutex);
        m_queue.push_back(std::move(cmd));
    }
    m_cv.notify_one();
    g_myRobotNode->writeLog("RunLogger: recording run %u to %s/run_%s.csv", m_runNumber, dir.c_str(), stamp);
}

void RunLogger::stopRun()
{
    m_recording = false;
    Cmd cmd{Cmd::STOP, {}, {}};
    std::snprintf(cmd.row.event, sizeof cmd.row.event, "%llu", static_cast<unsigned long long>(m_dropped));
    {
        std::lock_guard<PiMutex> lock(m_mutex);
        m_queue.push_back(std::move(cmd));
    }
    m_cv.notify_one();
    if (!g_myRobotNode)
    {
        return;   // program exit: the node is already being destroyed
    }
    if (m_dropped > 0)
    {
        g_myRobotNode->writeLog("RunLogger: run %u ended, %llu rows DROPPED (writer too slow)",
                                m_runNumber, static_cast<unsigned long long>(m_dropped));
    }
    else
    {
        g_myRobotNode->writeLog("RunLogger: run %u ended", m_runNumber);
    }
}

void RunLogger::cycle(bool enabled, Row& row)
{
    const double now = steadyNow();

    if (enabled && !m_prevEnabled)
    {
        if (m_recording)
        {
            m_inPostRoll = false;   // re-enabled within the post-roll: same run continues
        }
        else
        {
            startRun(now);
        }
    }
    else if (!enabled && m_prevEnabled && m_recording)
    {
        m_inPostRoll = true;
        m_postRollEnd = now + kPostRollSec;
    }
    m_prevEnabled = enabled;

    if (m_writeError.exchange(false))
    {
        std::string text;
        {
            std::lock_guard<PiMutex> lock(m_noteMutex);
            text = m_writeErrorText;
        }
        g_myRobotNode->writeLog("RunLogger: write error: %s", text.c_str());
    }

    if (!m_recording)
    {
        m_lastCycle = now;
        // Notes made while not recording are dropped, so the first row of a run carries
        // only what happened just before it started (e.g. "Robot ENABLED").
        std::lock_guard<PiMutex> lock(m_noteMutex);
        m_pendingNote.clear();
        return;
    }

    row.t = now - m_runStart;
    row.loopDtMs = (now - m_lastCycle) * 1000.0;
    m_lastCycle = now;
    {
        std::lock_guard<PiMutex> lock(m_noteMutex);
        if (!m_pendingNote.empty())
        {
            std::snprintf(row.event, sizeof row.event, "%s", m_pendingNote.c_str());
            m_pendingNote.clear();
        }
    }

    bool queued = false;
    {
        std::lock_guard<PiMutex> lock(m_mutex);
        if (m_queue.size() < kMaxQueued)
        {
            m_queue.push_back(Cmd{Cmd::ROW, row, {}});
            queued = true;
        }
    }
    if (!queued)
    {
        ++m_dropped;
    }
    // No notify per row: the writer wakes on its own every 200 ms and drains in a batch.

    if (m_inPostRoll && now >= m_postRollEnd)
    {
        m_inPostRoll = false;
        stopRun();
    }
}

// ---- Writer thread: everything below runs off the control loop ----

static void writeRow(FILE* f, const RunLogger::Row& r)
{
    // The event text is quoted; any quote inside it becomes an apostrophe.
    char ev[sizeof r.event];
    std::snprintf(ev, sizeof ev, "%s", r.event);
    for (char* p = ev; *p; ++p)
    {
        if (*p == '"') *p = '\'';
    }
    std::fprintf(f,
                 "%.4f,%.2f,%d,%d,%d,%d,%.1f,%.1f,"
                 "%.3f,%.2f,%.3f,%.2f,"
                 "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
                 "%d,%.3f,%.3f,%.3f,%.3f,"
                 "%.2f,%.2f,%.2f,%.2f,%u,%u,"
                 "%u,%u,%u,%u,%ld,%ld,%.2f,%.2f,%.4f,%.3f,%.2f,%.2f,%.2f,%.2f,%.3f,%.2f,%d,%ld,\"%s\"\n",
                 r.t, r.loopDtMs, r.state, r.enabled, r.drive, r.imuOk, r.imuAgeMs, r.linkAgeMs,
                 r.tiltDeg, r.tiltRateDps, r.errDeg, r.errRateDps,
                 r.pTerm, r.dTerm, r.bal, r.dutyL, r.dutyR, r.applL, r.applR,
                 r.speedOk, r.vL, r.vR, r.posL, r.posR,
                 r.curL, r.curR, r.busVL, r.busVR, r.tempL, r.tempR,
                 r.faultsL, r.faultsR, r.warnL, r.warnR, r.s0AgeL, r.s0AgeR,
                 r.headingDeg, r.yawRateDps, r.steer, r.vTarget, r.headingRefDeg, r.tiltFusedDeg, r.tiltAccelDeg, r.tiltAccCompDeg, r.aFwd, r.accelNorm, r.accelGated, r.badAccel, ev);
}

static const char* kColumns =
    "t_s,loop_dt_ms,state,enabled,drive,imu_ok,imu_age_ms,link_age_ms,"
    "tilt_deg,tilt_rate_dps,err_deg,err_rate_dps,"
    "p_term,d_term,bal,duty_L,duty_R,applied_L,applied_R,"
    "speed_ok,v_L_mps,v_R_mps,pos_L_rot,pos_R_rot,"
    "cur_L_A,cur_R_A,bus_L_V,bus_R_V,temp_L_C,temp_R_C,"
    "faults_L,faults_R,warn_L,warn_R,s0_age_L_ms,s0_age_R_ms,heading_deg,yaw_rate_dps,steer,v_target,heading_ref_deg,tilt_fused_deg,tilt_accel_deg,tilt_acc_comp_deg,a_fwd_mps2,accel_norm_mps2,accel_gated,bad_accel,event\n";

void RunLogger::writerLoop()
{
    // Lowest normal priority: the control loop and the IMU driver must always win.
    setpriority(PRIO_PROCESS, 0, 19);

    auto fail = [this](const std::string& what) {
        std::lock_guard<PiMutex> lock(m_noteMutex);
        m_writeErrorText = what + ": " + std::strerror(errno);
        m_writeError = true;
    };

    std::deque<Cmd> batch;
    double lastSync = steadyNow();
    for (;;)
    {
        {
            std::unique_lock<PiMutex> lock(m_mutex);
            m_cv.wait_for(lock, std::chrono::milliseconds(200), [this] { return m_quit || !m_queue.empty(); });
            batch.swap(m_queue);
            if (batch.empty() && m_quit)
            {
                break;
            }
        }

        for (const Cmd& c : batch)
        {
            switch (c.kind)
            {
            case Cmd::START:
            {
                if (m_file)
                {
                    std::fclose(m_file);
                }
                // "x": never overwrite; add a suffix if a file of that name already exists.
                m_file = std::fopen(c.path.c_str(), "wx");
                for (int n = 2; !m_file && errno == EEXIST && n < 100; ++n)
                {
                    std::string p = c.path.substr(0, c.path.size() - 4) + "_" + std::to_string(n) + ".csv";
                    m_file = std::fopen(p.c_str(), "wx");
                }
                if (!m_file)
                {
                    fail("open " + c.path);
                    break;
                }
                std::fprintf(m_file, "# hunker run log, build %s\n", HUNKER_GIT_REV);
                if (!m_header.empty())
                {
                    std::fprintf(m_file, "# %s\n", m_header.c_str());
                }
                std::fprintf(m_file, "# state: 0 disabled, 1 balancing, 2 landing (armed, duty 0), 3 hunkered, 4 airborne\n");
                std::fputs(kColumns, m_file);
                break;
            }
            case Cmd::ROW:
                if (m_file)
                {
                    writeRow(m_file, c.row);
                }
                break;
            case Cmd::STOP:
                if (m_file)
                {
                    std::fprintf(m_file, "# end of run, rows dropped: %s\n", c.row.event);
                    if (std::fflush(m_file) != 0 || fsync(fileno(m_file)) != 0)
                    {
                        fail("flush");
                    }
                    std::fclose(m_file);
                    m_file = nullptr;
                }
                break;
            }
        }
        batch.clear();

        // Push data to the card about once a second, so a battery pull loses at most ~1 s.
        const double now = steadyNow();
        if (m_file && now - lastSync >= 1.0)
        {
            lastSync = now;
            if (std::fflush(m_file) != 0 || fsync(fileno(m_file)) != 0)
            {
                fail("flush");
            }
        }
    }

    if (m_file)
    {
        std::fprintf(m_file, "# writer stopped (program exit)\n");
        std::fflush(m_file);
        fsync(fileno(m_file));
        std::fclose(m_file);
        m_file = nullptr;
    }
}
