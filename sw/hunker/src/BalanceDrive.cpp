#include "common.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <pthread.h>
#include <sched.h>
#include <sys/stat.h>

static constexpr double kRadToDeg = 180.0 / M_PI;

extern "C"
{
#include <lgpio.h>
}

extern std::shared_ptr<RobotNode> g_myRobotNode;

BalanceDrive::BalanceDrive()
{
}

BalanceDrive::~BalanceDrive()
{
}

int BalanceDrive::init()
{
    // Controller configuration (motor type, idle mode, CAN ID) is done once in
    // REV Hardware Client 2. No parameters are written here, and flash is never burned.
    // (Status 2 is switched on in periodic(): that is a telemetry request, not a parameter.)
    try
    {
        m_bus = std::make_unique<spark::CanBus>("can0");
        m_left = std::make_unique<spark::SparkMax>(*m_bus, kLeftMotorCanID);
        m_right = std::make_unique<spark::SparkMax>(*m_bus, kRightMotorCanID);
    }
    catch (const std::exception& e)
    {
        m_right.reset();
        m_left.reset();
        m_bus.reset();
        g_myRobotNode->writeLog("BalanceDrive: CAN init failed, motors stay disabled");
        g_myRobotNode->writeLog("%s", e.what());
        return -1;
    }

    // Wake the bus so the SPARKs start sending status (they stay silent until they see traffic).
    m_bus->sendWakeFrame();
    g_myRobotNode->writeLog("BalanceDrive: CAN open on can0, motors disabled until robot is enabled");
    return 0;
}

bool BalanceDrive::isEnabled()
{
    return m_isEnabled;
}

void BalanceDrive::setEnable(bool isEnabled)
{
    if (m_isEnabled == isEnabled)
    {
        return; // No change
    }

    m_isEnabled = isEnabled;
    m_dutyL = m_dutyR = 0.0;
    g_myRobotNode->writeLog(isEnabled ? "BalanceDrive: enabled" : "BalanceDrive: disabled, motors zeroed");
}

bool BalanceDrive::motorsAlive() const
{
    return m_left && m_right && m_left->isAlive() && m_right->isAlive();
}

// Tilt angle and tilt rate from the IMU's fused orientation and calibrated gyro.
// u = world "up" expressed in the sensor frame, from the rotation-vector quaternion
// (sensor→world): the third row of its rotation matrix. At rest the accelerometer reads
// ≈ 9.81·u, so tilt = asin(u.x) has the same sense as the old accel.x signal.
// For a world-fixed vector seen from the body, du/dt = u × ω, so
// d/dt asin(u.x) = (u.y·ω.z − u.z·ω.y) / sqrt(1 − u.x²).
// Returns false if the quaternion is not usable (e.g. all zeros before the first message).
static bool imuTilt(double& tilt, double& tiltRate)
{
    using A = RobotNode::IMU_AXES;
    const auto& q = g_myRobotNode->m_imu_orientation;
    const auto& w = g_myRobotNode->m_imu_angular_velocity;

    double qw = q[A::W], qx = q[A::X], qy = q[A::Y], qz = q[A::Z];
    const double n = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (!(n > 0.5))   // also catches NaN
    {
        return false;
    }
    qw /= n; qx /= n; qy /= n; qz /= n;

    const double ux = 2.0 * (qx * qz - qw * qy);
    const double uy = 2.0 * (qy * qz + qw * qx);
    const double uz = 1.0 - 2.0 * (qx * qx + qy * qy);

    tilt = std::asin(std::clamp(ux, -1.0, 1.0));
    tiltRate = (uy * w[A::Z] - uz * w[A::Y]) / std::max(std::sqrt(1.0 - ux * ux), 1e-3);
    return true;
}

bool BalanceDrive::getTiltError(double& error, double& rate) const
{
    double tilt = 0.0;
    if (!filterTilt(tilt, rate) || !g_myRobotNode->isImuFresh(0.1))
    {
        error = rate = 0.0;
        return false;
    }
    // tilt DECREASES when the robot tips forward (hand-tilt test, 2026-11-18), so the
    // error and rate are negated: + = tipped forward = need to drive forward to catch up.
    error = m_balanceAngle - tilt;
    rate = -rate;
    return true;
}

// IMU calibration (2026-12-20, tools/gyro_fit.py on 7 min of hand moves, held-out check:
// error after a ~110° turn at the balance angle 7-9° -> ~1°). See BalanceDrive.h.
static void correctedAccel(double out[3])
{
    using A = RobotNode::IMU_AXES;
    const auto& a = g_myRobotNode->m_imu_linear_acceleration;
    out[0] = a[A::X] / BalanceDrive::kAccelScale[0];
    out[1] = a[A::Y] / BalanceDrive::kAccelScale[1];
    out[2] = a[A::Z] / BalanceDrive::kAccelScale[2];
}

static void correctedGyro(double out[3])
{
    using A = RobotNode::IMU_AXES;
    const auto& w = g_myRobotNode->m_imu_angular_velocity;
    const double r[3] = {w[A::X], w[A::Y], w[A::Z]};
    for (int i = 0; i < 3; ++i)
    {
        out[i] = BalanceDrive::kGyroCorr[i][0] * r[0] + BalanceDrive::kGyroCorr[i][1] * r[1] +
                 BalanceDrive::kGyroCorr[i][2] * r[2];
    }
}

// Tilt from the (scale-corrected) accelerometer direction alone. Includes every linear
// acceleration: for logging and comparison only.
static double accelDirTilt()
{
    double a[3];
    correctedAccel(a);
    const double n = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    return n > 1.0 ? std::asin(std::clamp(a[0] / n, -1.0, 1.0)) : NAN;
}

void BalanceDrive::stepTiltFilter()
{
    if (m_tiltSteppedThisCycle)
    {
        return;
    }
    m_tiltSteppedThisCycle = true;

    const auto t = std::chrono::steady_clock::now();
    const double dt = std::min(std::chrono::duration<double>(t - m_lastTiltTime).count(), 0.02);
    m_lastTiltTime = t;

    double a[3], w[3];
    correctedAccel(a);
    correctedGyro(w);
    const double an = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    // The gyro (/imu, 0x2A) must be live; it carries the estimate. The accelerometer
    // (/imu/accel) only corrects it: a bad or missing accel sample just skips the correction.
    // (Until 2026-12-26 one accel sample under 1 m/s² invalidated the whole estimate, which
    // stopped balancing mid-stop and dropped the robot: run 20261226_191406, 55.27 s; the
    // re-start then took its direction from that same bad sample.) Only an accelerometer
    // silent for kAccelStaleSec invalidates it.
    if (!g_myRobotNode->isImuFresh(0.1) || !std::isfinite(w[0] + w[1] + w[2]) ||
        g_myRobotNode->accelAgeSec() > kAccelStaleSec)
    {
        m_upValid = false;   // next good sample restarts from the accelerometer
        return;
    }
    const bool accelOk = std::isfinite(an) && an > 0.5 * kGravity && an < 1.5 * kGravity &&
                         g_myRobotNode->accelAgeSec() <= 0.1;
    const double am[3] = {accelOk ? a[0] / an : 0.0, accelOk ? a[1] / an : 0.0, accelOk ? a[2] / an : 0.0};
    const uint64_t accelSeq = g_myRobotNode->m_accel_seq;

    if (!m_upValid)
    {
        if (!accelOk)
        {
            return;   // (re)start only from a plausible accelerometer sample
        }
        for (int i = 0; i < 3; ++i)
        {
            m_up[i] = am[i];
        }
        m_accelNormAvg = an;
        m_lastAccelSeq = accelSeq;
        m_lastAccelTime = t;
        m_upValid = true;
        return;
    }

    // Gyro: a world-fixed vector seen from the body turns as du/dt = u × ω.
    double* u = m_up;
    const double c[3] = {u[1] * w[2] - u[2] * w[1],
                         u[2] * w[0] - u[0] * w[2],
                         u[0] * w[1] - u[1] * w[0]};
    for (int i = 0; i < 3; ++i)
    {
        u[i] += c[i] * dt;
    }

    // Accelerometer: pull toward its direction unless this sample is a bump / free fall.
    // (Subtracting the AXLE acceleration was tried on 2026-12-20 and made it fall within 2 s:
    // the IMU sits high on the body, which stays fairly still while the axle darts ±5 m/s²
    // under it. Don't.)
    // Only a NEW accel sample corrects, weighted by the time since the previous one, so the
    // time constant stays kTiltFilterTau whatever the accelerometer's report rate is.
    if (accelSeq != m_lastAccelSeq && !accelOk)
    {
        m_lastAccelSeq = accelSeq;   // skip a bad sample (keep its time out of the next weight)
        m_lastAccelTime = t;
        ++m_badAccelSamples;
        // Logged (at most once a second) so the run log shows when and how it happens:
        // ~0 m/s² = free fall (fall, hop, jump), a wild value = more likely a link glitch.
        if (std::chrono::duration<double>(t - m_lastBadAccelLog).count() >= 1.0)
        {
            m_lastBadAccelLog = t;
            g_myRobotNode->writeLog("Accel sample skipped: |a| = %.2f m/s² (%ld so far)", an, m_badAccelSamples);
        }
    }
    else if (accelSeq != m_lastAccelSeq)
    {
        const double dtA = std::min(std::chrono::duration<double>(t - m_lastAccelTime).count(), 0.05);
        m_lastAccelSeq = accelSeq;
        m_lastAccelTime = t;
        m_accelNormAvg += (an - m_accelNormAvg) * (dtA / kAccelNormTau);
        // Also skip while the robot accelerates or brakes (2026-12-26). The accelerometer
        // can't tell acceleration from tilt: run 20261226_190200 braked at ~1.5-2 m/s² for
        // ~1 s and the filter ended ~5° off; the robot then leaned back ~3-5° while the
        // filter said upright, and rolled backward, speeding up for 2.6 s (a steady
        // acceleration keeps feeding the same error). Gyro-only meanwhile: < 1° in a few s.
        const bool accelerating = std::max(std::fabs(m_aFwd), std::fabs(m_aTarget)) > kAccelGateWheel ||
                                  (m_stopFirst && !m_stopBraked);
        m_accelGated = accelerating;
        if (accelerating)
        {
            m_accelGatedTime += dtA;
        }
        else if (std::fabs(an - m_accelNormAvg) < kAccelGate * m_accelNormAvg)
        {
            const double k = dtA / kTiltFilterTau;
            for (int i = 0; i < 3; ++i)
            {
                u[i] += k * (am[i] - u[i]);
            }
        }
    }

    const double n = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
    if (!(n > 0.5) || !std::isfinite(n))
    {
        m_upValid = false;
        return;
    }
    for (int i = 0; i < 3; ++i)
    {
        u[i] /= n;
    }
}

// Same definitions as imuTilt(), from the filter's up vector instead of the BNO's quaternion.
bool BalanceDrive::filterTilt(double& tilt, double& tiltRate) const
{
    if (!m_upValid)
    {
        return false;
    }
    double w[3];
    correctedGyro(w);
    const double ux = m_up[0], uy = m_up[1], uz = m_up[2];
    tilt = std::asin(std::clamp(ux, -1.0, 1.0));
    tiltRate = (uy * w[2] - uz * w[1]) / std::max(std::sqrt(1.0 - ux * ux), 1e-3);
    return std::isfinite(tilt) && std::isfinite(tiltRate);
}

// addLeftControl and addRightControl are joystick offsets in range -1.0 to 1.0, as raw
// driver intent (+ = that side forward). Motor inversion (right motor) is applied here.
void BalanceDrive::update(double addLeftControl, double addRightControl)
{
    m_updatedThisCycle = true;
    stepTiltFilter();

    if (!m_isEnabled)
    {
        m_dutyL = m_dutyR = 0.0;
        m_balanceOutput = m_pTerm = m_dTerm = m_vTerm = m_xTerm = m_steer = 0.0;
        m_xRefValid = m_headRefValid = false;
        resetDriveTargets();
        return;
    }

    double tilt_error = 0.0, tilt_rate = 0.0;
    const bool tiltOk = getTiltError(tilt_error, tilt_rate);

    // --- PD correction, clamped ---
    // Calibration: average the raw tilt over kCalSeconds of balancing.
    if (m_calActive)
    {
        double rawTilt = 0.0, rawRate = 0.0, vl = 0.0, vr = 0.0;
        const bool spd = getWheelSpeeds(vl, vr);
        const double v = 0.5 * (vl + vr);
        if (!tiltOk || !filterTilt(rawTilt, rawRate))
        {
            m_calActive = false;
            g_myRobotNode->writeLog("Calibration ABORTED: no IMU data");
            g_myRobotNode->requestRumble(3);
        }
        else if (std::fabs(tilt_error) > kCalMaxErr || (spd && std::fabs(v) > kCalMaxSpeed))
        {
            m_calActive = false;
            g_myRobotNode->writeLog("Calibration ABORTED: disturbed (err %.1f°, speed %.2f m/s); hands off and level ground",
                                    tilt_error * kRadToDeg, v);
            g_myRobotNode->requestRumble(3);
        }
        else
        {
            m_calSum += rawTilt;
            if (++m_calSamples >= static_cast<long>(kCalSeconds * 200.0))
            {
                finishCalibration();
            }
        }
    }


    constexpr double dt = 0.005;   // control period

    // Latch the references when balancing starts.
    double x = 0.0;
    const bool xOk = getGroundPosition(x);
    if (xOk && !m_xRefValid)
    {
        m_xRef = x;
        m_xRefValid = true;
    }
    if (m_headingValid && !m_headRefValid)
    {
        m_headRef = m_heading;
        m_headRefValid = true;
        if (!m_fieldZeroValid)
        {
            m_fieldZero = m_heading;
            m_fieldZeroValid = true;
            g_myRobotNode->writeLog("Field forward = the way the robot faces now (press View to set it)");
        }
    }

    // Driving: the right stick moves the speed, position and heading targets.
    double vDesired = 0.0;
    m_headRefRate = 0.0;
    const double mag = std::min(1.0, std::hypot(m_stickRight, m_stickUp));
    if (m_pivotDir != 0 && (mag > kStickDeadzone || !m_headingValid || !m_headRefValid))
    {
        stopPivot(mag > kStickDeadzone ? "stick moved" : "no IMU heading");
    }
    bool pivotDrive = false;
    if (m_pivotDir != 0)
    {
        // Pivot test: heading target turns at a trapezoidal rate (ramp up, cruise, ramp down
        // so it stops exactly at the total); the speed target follows so the LEFT wheel stays.
        const double total = kPivotTurns * 2.0 * M_PI;
        const double remaining = std::max(0.0, total - m_pivotDone);
        const double cap = std::min(kPivotRate, std::sqrt(2.0 * kPivotAccel * remaining));
        const double newRate = std::min(cap, m_pivotRate + kPivotAccel * dt);
        const double angAccel = (newRate - m_pivotRate) / dt;
        m_pivotRate = newRate;
        const double step = std::min(m_pivotRate * dt, remaining);
        m_pivotDone += step;
        m_headRef += m_pivotDir * step;
        m_headRefRate = m_pivotDir * step / dt;
        // Turning left (+) moves the right wheel forward, so the centre goes forward.
        // The acceleration target goes through the same jerk limit as driving: it feeds the
        // lean feed-forward and the D term (jerk/g), and an unlimited step spiked the duty to
        // the cap for one cycle at each rate ramp (run_20261225_153402).
        const double aOld = m_aTarget;
        const double aWanted = m_pivotDir * angAccel * 0.5 * kTrackWidth;
        m_vTarget = m_headRefRate * 0.5 * kTrackWidth;
        m_aTarget += std::clamp(aWanted - m_aTarget, -kDriveJerk * dt, kDriveJerk * dt);
        m_jTarget = (m_aTarget - aOld) / dt;
        pivotDrive = true;
        if (remaining - step <= 1e-9)
        {
            g_myRobotNode->writeLog("PIVOT test DONE: target turned %+.1f°, gyro heading moved %+.1f°, "
                                    "heading error now %+.1f°",
                                    m_pivotDir * total * kRadToDeg, (m_heading - m_pivotHeading0) * kRadToDeg,
                                    (m_heading - m_headRef) * kRadToDeg);
            g_myRobotNode->requestRumble(2);
            m_pivotDir = 0;
            m_pivotRate = 0.0;
            m_vTarget = 0.0;   // m_aTarget ramps to 0 through the normal (jerk-limited) path
        }
    }
    else if (m_headingValid && m_headRefValid && mag > kStickDeadzone)
    {
        auto wrap = [](double a) { return std::remainder(a, 2.0 * M_PI); };
        const double stickDir = std::atan2(-m_stickRight, m_stickUp);   // field frame, + = left
        const double h = m_heading - m_fieldZero;                       // field heading
        const double off = std::fabs(wrap(stickDir - h));
        if (!m_reverse && off > kSwitchToReverse)
        {
            m_reverse = true;
        }
        else if (m_reverse && off < kSwitchToForward)
        {
            m_reverse = false;
        }
        // From (near) standstill, always face the way to go, nose first (user, 2026-12-25):
        // before, a slight roll forward or back decided between forward and reverse, and so
        // which way it turned.
        // Exception (user, 2026-12-26), to back out of tight spaces: stick within kBackUpEnter
        // of straight back from the robot (robot frame) → back up; keeps backing while within
        // kBackUpStay.
        const bool slow = std::fabs(m_lastSpeed) < kSpotTurnSpeed && std::fabs(m_vTarget) < kSpotTurnSpeed;
        if (slow && !m_stopFirst)
        {
            const double offBack = M_PI - off;   // 0 = stick straight back from the robot
            m_reverse = m_reverse ? (offBack < kBackUpStay) : (offBack < kBackUpEnter);
        }
        if (m_reverse != m_prevReverse)
        {
            // Hard reversal (user, 2026-12-25): flipped while still moving → stop completely
            // (heading held) before driving the other way. See the stop-first block below.
            if (std::fabs(m_lastSpeed) > kStopFirstSpeed && !m_stopFirst)
            {
                m_stopFirst = true;
                m_stoppedTime = 0.0;
                g_myRobotNode->writeLog("Reversal at %.2f m/s: stopping first", m_lastSpeed);
            }
            m_prevReverse = m_reverse;
        }
        const double travelDir = m_reverse ? stickDir + M_PI : stickDir;   // direction the nose points
        const double s = (mag - kStickDeadzone) / (1.0 - kStickDeadzone);
        // Slow and facing more than kSpotTurnEnter away: turn on the spot (speed target 0)
        // until within kSpotTurnExit, then drive off. The hold point is reset to where it is
        // when it drives off, so the position term doesn't jump. Measured from the ACTUAL
        // heading. While driving, speed × cos(error) as before.
        const double travelErr = std::fabs(wrap(travelDir - h));
        if (!m_spotTurn && slow && !m_stopFirst && travelErr > kSpotTurnEnter)
        {
            m_spotTurn = true;
        }
        else if (m_spotTurn && travelErr < kSpotTurnExit)
        {
            m_spotTurn = false;
            if (xOk)
            {
                m_xRef = x;
            }
        }
        const double align = std::max(0.0, std::cos(wrap(travelDir - h)));
        vDesired = m_spotTurn ? 0.0 : (m_reverse ? -1.0 : 1.0) * levelTopSpeed() * s * align;

        // Heading target turns toward travelDir, rate-limited (held while stopping first).
        if (!m_stopFirst)
        {
            const double goal = m_headRef + wrap(m_fieldZero + travelDir - m_headRef);
            const double step = std::clamp(goal - m_headRef, -kTurnRateMax * dt, kTurnRateMax * dt);
            m_headRef += step;
            m_headRefRate = step / dt;
        }
    }
    else
    {
        m_spotTurn = false;   // stick released (or a pivot test): the next deflection decides afresh
    }
    // Stop first (hard reversal): speed target to 0 until the wheels have really stopped
    // (|speed| < kStoppedSpeed for kStoppedTime), whatever the stick does. Then the hold point
    // becomes where it stopped, so it doesn't roll back to where the target ended and the
    // position term doesn't jump when driving resumes.
    if (m_stopFirst)
    {
        vDesired = 0.0;
        if (std::fabs(m_lastSpeed) < kStoppedSpeed && std::fabs(m_vTarget) < 1e-3)
        {
            m_stoppedTime += dt;
            if (m_stoppedTime >= kStoppedTime)
            {
                m_stopFirst = false;
                m_stoppedTime = 0.0;
                if (xOk)
                {
                    m_xRef = x;
                }
                g_myRobotNode->writeLog(m_recovering ? "Disturbance: stopped, continuing"
                                                     : "Reversal: stopped, continuing");
                m_recovering = false;
                m_stopDir = 0;
                m_stopBraked = false;
            }
        }
        else
        {
            m_stoppedTime = 0.0;
        }
    }
    // Speed target: acceleration ~ speed error (time constant kDriveTau), limited to
    // kDriveAccel, and the acceleration itself changes at most kDriveJerk (so the lean
    // target below ramps instead of stepping).
    if (!pivotDrive)
    {
        // Hard-reversal stop (m_stopFirst): brake harder (kStopDecel, kStopJerk) and with a short
        // time constant, so the target reaches 0 about when the wheels do. With the normal
        // values the target's exponential tail took ~3 s to reach 0 while the wheels had
        // stopped in 0.6-1.5 s (run 20261225_192908: 3.0-4.2 s from flip to continuing).
        const double tau = m_stopFirst ? kStopTau : kDriveTau;
        // kStopDecel (1.0) is level 1's stop; higher levels brake at 2× their acceleration.
        const double aMax = m_stopFirst ? std::max(kStopDecel, 2.0 * levelAccel()) : levelAccel();
        const double jMax = m_stopFirst ? kLevelStopJerk[m_speedLevel - 1] : kDriveJerk;
        const double aWanted = std::clamp((vDesired - m_vTarget) / tau, -aMax, aMax);
        const double aOld = m_aTarget;
        m_aTarget += std::clamp(aWanted - m_aTarget, -jMax * dt, jMax * dt);
        m_jTarget = (m_aTarget - aOld) / dt;
        m_vTarget += m_aTarget * dt;
        const double vSettle = m_stopFirst ? 1e-2 : 1e-4;   // stop: snap to 0 sooner (longer taper)
        const double aSettle = m_stopFirst ? 5e-2 : 1e-3;
        if (std::fabs(m_vTarget) < vSettle && std::fabs(m_aTarget) < aSettle && vDesired == 0.0)
        {
            m_vTarget = m_aTarget = 0.0;   // settle exactly
        }
    }
    // Hard-reversal stop at speed (run 20261226_182058, level 4 from 1.32 m/s): the target
    // reached 0 in 0.8 s while the robot was still at 0.6 m/s, so the braking-lean
    // feed-forward ended and only the (capped) outer terms braked; then the position term
    // pulled it ~0.5 m back to where the target had stopped: 4-6 s from flip to continuing.
    // Now, while stopping: the speed target stays within kStopLead of the actual speed (so
    // the decel feed-forward keeps acting while the robot is still fast), and the position
    // target follows the robot (no pull-back; it holds where it actually stops).
    // Only while still BRAKING in the original direction (run 20261226_184733, 82-85 s:
    // applied both ways, the clamp dragged the target after the robot's overshoot past 0, and
    // it rocked ±13° / ±0.9 m/s for 3 s). Once the speed reaches 0 the stop is "braked": the
    // target stays at 0, the lean cap is back to normal and it holds where it stopped.
    if (m_stopFirst && !m_stopBraked)
    {
        if (m_stopDir == 0)
        {
            m_stopDir = (m_lastSpeed >= 0.0) ? 1 : -1;
        }
        if (m_lastSpeed * m_stopDir <= kStoppedSpeed)
        {
            m_stopBraked = true;
            if (xOk)
            {
                m_xRef = x;   // hold where it actually stopped
            }
        }
        else if (m_stopDir > 0)
        {
            m_vTarget = std::clamp(m_vTarget, std::max(0.0, m_lastSpeed - kStopLead), m_lastSpeed);
        }
        else
        {
            m_vTarget = std::clamp(m_vTarget, m_lastSpeed, std::min(0.0, m_lastSpeed + kStopLead));
        }
    }
    const bool stopBraking = m_stopFirst && !m_stopBraked;
    m_xRef += m_vTarget * dt;
    if (stopBraking && xOk)
    {
        m_xRef = x;
    }
    // The moving position target may lead or trail the robot by at most kMaxPosLead, so it
    // can't pile on while the robot is still getting going (run 14:37: it backed up).
    if (xOk && (vDesired != 0.0 || m_vTarget != 0.0))
    {
        m_xRef = std::clamp(m_xRef, x - kMaxPosLead, x + kMaxPosLead);
    }

    // Lean feed-forward: accelerating at a needs a forward lean of a/g (err + = forward),
    // and changing it needs a lean rate of jerk/g. Without these the target acceleration
    // shows up as error and the outer terms push the wheels backward.
    constexpr double g = 9.81;
    m_leanFF = std::atan(m_aTarget / g);
    m_pTerm = kP * (tilt_error - m_leanFF);
    // The jerk limiter switches between ±max jerk from one cycle to the next; fed straight
    // into the D term that stepped the duty by up to kD·2·jMax/g (0.03-0.065) in 5 ms, felt
    // as a shudder (run 20261225_191008). Smoothed over kJerkFFTau.
    m_jFilt += (m_jTarget - m_jFilt) * std::min(1.0, dt / kJerkFFTau);
    m_dTerm = kD * (tilt_rate - m_jFilt / g);

    double vL = 0.0, vR = 0.0;
    const bool spdOk = getWheelSpeeds(vL, vR);
    const double vRaw = spdOk ? kV * (0.5 * (vL + vR) - m_vTarget) : 0.0;   // 0 if encoders stale
    if (spdOk)
    {
        // Runaway guard. Time over kRunawaySpeed is not counted while the robot is braking
        // (|speed| fell by kRunawayBrakeDrop over the last kRunawayHistory cycles): run
        // 20261225_191653 tripped while braking from -0.74 to -0.62 m/s after a reversal,
        // because the target had already ramped back to 0. A real runaway keeps speeding up
        // (12-21: steadily to -0.69 m/s in 2.5 s) and still trips at the same moment. An error
        // over kRunawayHardSpeed trips after kRunawayTime regardless.
        m_lastSpeed = 0.5 * (vL + vR);
        // Duty cap / guard level: follows the speed level up at once, down one step at a
        // time once both the speed and its target fit the lower level.
        if (m_capLevel < m_speedLevel)
        {
            m_capLevel = m_speedLevel;
        }
        while (m_capLevel > m_speedLevel &&
               std::fabs(m_lastSpeed) < kLevelSpeed[m_capLevel - 2] + 0.05 &&
               std::fabs(m_vTarget) < kLevelSpeed[m_capLevel - 2] + 0.05)
        {
            --m_capLevel;
        }
        m_speedHist[m_speedHistIdx] = m_lastSpeed;
        m_speedHistIdx = (m_speedHistIdx + 1) % kRunawayHistory;   // now points at the oldest
        if (m_speedHistCount < kRunawayHistory)
        {
            ++m_speedHistCount;
        }
        const double vOld = m_speedHist[m_speedHistIdx];
        // Wheel (ground) acceleration over the last kRunawayHistory cycles, for the tilt
        // filter's accel gate (and the run log's a_fwd column).
        m_aFwd = (m_speedHistCount == kRunawayHistory) ? (m_lastSpeed - vOld) / (kRunawayHistory * dt) : 0.0;
        const bool braking = m_speedHistCount == kRunawayHistory && m_lastSpeed * vOld > 0.0 &&
                             std::fabs(m_lastSpeed) < std::fabs(vOld) - kRunawayBrakeDrop;
        const double err = std::fabs(m_lastSpeed - m_vTarget);
        if (err > runawaySoft())
        {
            if (!braking)
            {
                m_runawayTime += dt;
            }
        }
        else
        {
            m_runawayTime = 0.0;
        }
        m_runawayHardTime = (err > runawayHard()) ? m_runawayHardTime + dt : 0.0;
        // Two stages (2026-12-26). Run 20261226_171810: a bump knocked the robot back while the
        // stick still asked for +0.44 m/s; it drove backward to catch itself (correct, err
        // +1.5°), the guard saw -0.3 vs +0.44 and cut the motors, and it fell hard.
        //  1. First trip: treat it as a disturbance. Speed and position targets jump to what
        //     the robot is actually doing, then a stop like a hard reversal (kStopDecel,
        //     heading held, stick ignored until the wheels have stopped).
        //  2. Tripping again during that recovery, or the hard limit: stop balancing.
        // Cost: a real runaway (12-21) is caught ~0.4 s later (~-0.8 instead of -0.69 m/s).
        const bool soft = m_runawayTime >= kRunawayTime;
        const bool hard = m_runawayHardTime >= kRunawayTime;
        if (hard || (soft && m_recovering))
        {
            m_runaway = true;
        }
        else if (soft)
        {
            stopPivot("speed disturbance");
            g_myRobotNode->writeLog("Speed disturbance: %.2f m/s vs target %.2f; targets reset, stopping",
                                    m_lastSpeed, m_vTarget);
            m_recovering = true;
            m_stopFirst = true;
            m_stoppedTime = 0.0;
            m_vTarget = m_lastSpeed;
            m_aTarget = 0.0;
            if (xOk)
            {
                m_xRef = x;
            }
            m_runawayTime = 0.0;
        }
    }
    const double xRaw = xOk ? std::clamp(kX * (x - m_xRef), -kMaxPositionTerm, kMaxPositionTerm) : 0.0;

    // The speed and position terms act through the lean: their sum is the same as asking the
    // angle loop for an extra lean of -(sum)/kP. That demand is capped at ±kMaxOuterLean so a
    // speed error can't keep asking for more lean, which it gets by driving the wheels the
    // other way, which grows the speed error (run 15:17, 2026-12-20: after a turn it ran
    // backward at 0.7 m/s for 1 m, V+X = -0.20 vs P = +0.11). Same controller below the cap.
    const double outer = vRaw + xRaw;
    // While stopping from a hard reversal the cap grows with the speed level (3° at level 1,
    // +1° per level), so the speed term can ask for more braking lean at higher speeds.
    const double leanCap = (m_stopFirst && !m_stopBraked) ? kMaxOuterLean + (m_speedLevel - 1) * kStopLeanPerLevel : kMaxOuterLean;
    const double outerCapped = std::clamp(outer, -kP * leanCap, kP * leanCap);
    const double share = (outer != 0.0) ? outerCapped / outer : 1.0;
    m_vTerm = vRaw * share + kSpeedFF * m_vTarget;
    m_xTerm = xRaw * share;
    const double cap = capDuty();   // kMaxOutput/kDutyLimit at level 1
    double balance_output = std::clamp(m_pTerm + m_dTerm + m_vTerm + m_xTerm, -cap, cap);

    // No fresh, valid IMU data, or tilted past the cutoff: never balance on it.
    // Robot::periodic() leaves BALANCING in both cases; this is a second line of defence.
    if (!tiltOk)
    {
        balance_output = 0.0;
        g_myRobotNode->writeLog("BalanceDrive: no fresh IMU data, balance term held at 0");
    }
    else if (std::fabs(tilt_error) > kTiltCutoff)
    {
        balance_output = 0.0;
    }
    m_balanceOutput = balance_output;

    // --- Motor outputs ---
    // Right motor: NEGATIVE duty = wheel forward (gantry test 2026-11-25: R=-0.043 drove
    //              the right wheel forward). So right is inverted.
    // Left motor:  mirrored on the other leg, so positive = forward (confirmed in the
    //              repeat test once the left belt was loosened).
    // Heading hold: heading = integrated IMU yaw rate (see periodic()); reference latched
    // when balancing starts. Turned left (heading +) -> left wheel faster, right slower.
    // Differential only, so it doesn't change the balance push.
    if (m_headingValid && m_headRefValid)
    {
        // P + D on the heading error, plus feed-forward for the commanded turn rate
        // (turn left = rate + = right wheel faster = steer −).
        m_steer = std::clamp(kHeadingP * (m_heading - m_headRef) + kHeadingD * (m_yawRate - m_headRefRate)
                                 - kYawFF * m_headRefRate,
                             -kMaxSteer, kMaxSteer);
    }
    else
    {
        m_steer = 0.0;
    }
    addLeftControl += m_steer;
    addRightControl -= m_steer;

    // Per-wheel command in the "forward" sense, plus friction compensation in its direction.
    const double fwdL = balance_output + addLeftControl;
    const double fwdR = balance_output + addRightControl;
    const double fricL = kFriction * std::tanh(fwdL / kFrictionWidth);
    const double fricR = kFriction * std::tanh(fwdR / kFrictionWidth);

    m_dutyR = std::clamp(-(fwdR + fricR), -cap, cap);
    m_dutyL = std::clamp(fwdL + fricL, -cap, cap);
}

// Mean ground position from the encoder positions (motor rotations). Forward = left +,
// right − (same as speed). Motor rotations → metres: / gear ratio × wheel circumference.
bool BalanceDrive::getGroundPosition(double& x) const
{
    x = 0.0;
    if (!m_left || !m_right)
    {
        return false;
    }
    const long ageL = m_left->status2AgeMs(), ageR = m_right->status2AgeMs();
    const float pL = m_left->status2().positionRotations, pR = m_right->status2().positionRotations;
    if (ageL < 0 || ageL > 100 || ageR < 0 || ageR > 100 || !std::isfinite(pL) || !std::isfinite(pR))
    {
        return false;
    }
    x = 0.5 * (pL - pR) / kGearRatio * M_PI * kWheelDiameterM;
    return true;
}

// Wheel ground speed from the NEO hall encoders (Status 2), m/s, + = that wheel forward.
// Encoder signs (hand-turn test 2026-11-25): wheel forward = left +, right −, the same as duty.
bool BalanceDrive::getWheelSpeeds(double& left, double& right) const
{
    left = right = 0.0;
    if (!m_left || !m_right)
    {
        return false;
    }
    const long ageL = m_left->status2AgeMs(), ageR = m_right->status2AgeMs();
    const float rpmL = m_left->status2().velocityRpm, rpmR = m_right->status2().velocityRpm;
    if (ageL < 0 || ageL > 100 || ageR < 0 || ageR > 100 || !std::isfinite(rpmL) || !std::isfinite(rpmR))
    {
        return false;
    }
    left = rpmL * kMotorRpmToWheelMps;
    right = -rpmR * kMotorRpmToWheelMps;
    return true;
}

void BalanceDrive::logTilt()
{
    // Values change every cycle, so repeat-suppression can't help: limit to 10 lines/s.
    static auto nextLog = std::chrono::steady_clock::now();
    const auto now = std::chrono::steady_clock::now();
    if (now < nextLog)
    {
        return;
    }
    nextLog = now + std::chrono::milliseconds(100);

    double tilt = 0.0, tilt_rate = 0.0;
    if (!filterTilt(tilt, tilt_rate) || !g_myRobotNode->isImuFresh(0.1))
    {
        g_myRobotNode->writeLog("BalanceDrive: tilt unknown (no fresh IMU data)");
        return;
    }
    // Filter tilt vs the BNO085's fused tilt vs the raw accel direction: they should agree
    // when the robot is still.
    double fusedTilt = 0.0, fusedRate = 0.0;
    if (!imuTilt(fusedTilt, fusedRate))
    {
        fusedTilt = NAN;
    }
    const double accelTilt = accelDirTilt();
    double vL = 0.0, vR = 0.0;
    const bool speedOk = getWheelSpeeds(vL, vR);
    char speeds[64];
    if (speedOk)
        std::snprintf(speeds, sizeof speeds, "vL=%+.2f vR=%+.2f m/s", vL, vR);
    else
        std::snprintf(speeds, sizeof speeds, "wheel speed unknown");
    g_myRobotNode->writeLog("BalanceDrive: tilt=%.1f° rate=%.1f°/s fused=%.1f° accelTilt=%.1f° err=%.1f° bal=%.3f L=%.3f R=%.3f %s hdg=%+.1f° yaw=%+.1f°/s",
                            tilt * kRadToDeg, tilt_rate * kRadToDeg, fusedTilt * kRadToDeg, accelTilt * kRadToDeg,
                            (m_balanceAngle - tilt) * kRadToDeg, m_balanceOutput, m_dutyL, m_dutyR, speeds,
                            m_heading * kRadToDeg, m_yawRate * kRadToDeg);
}

void BalanceDrive::periodic()
{
    if (!m_bus)
    {
        return;   // CAN failed to open: no heartbeat is ever sent, so the SPARKs stay disabled
    }

    m_bus->poll();
    stepTiltFilter();   // no-op if update() already did it this cycle

    // Heading: integrate the IMU yaw rate every cycle (all states), so it is current when
    // balancing starts. Only with fresh IMU data; dt capped so a gap can't add a jump.
    {
        const auto t = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(t - m_lastHeadingTime).count();
        m_lastHeadingTime = t;
        double yr = 0.0;
        double wc[3];
        correctedGyro(wc);
        const bool yrOk = m_upValid && g_myRobotNode->isImuFresh(0.1) &&
                          std::isfinite(yr = m_up[0] * wc[0] + m_up[1] * wc[1] + m_up[2] * wc[2]);
        if (yrOk)
        {
            m_yawRate = yr;
            if (m_headingValid)
            {
                m_heading += yr * std::min(dt, 0.02);
            }
            m_headingValid = true;
        }
        else
        {
            m_yawRate = 0.0;
            m_headingValid = false;
            m_headRefValid = false;
        }
    }

    // Status 2 (encoder velocity/position) is off after every SPARK power-up. Ask for it
    // whenever it is missing, at most once a second (also covers a SPARK brownout/reboot).
    const auto now = std::chrono::steady_clock::now();
    if (now >= m_nextStatus2Request)
    {
        m_nextStatus2Request = now + std::chrono::seconds(1);
        for (auto* m : {m_left.get(), m_right.get()})
        {
            const long age = m->status2AgeMs();
            if (age < 0 || age > 200)
            {
                m->enableEncoderStatus();
            }
        }
    }

    // States that are enabled but don't drive the wheels yet (airborne, landing, hunkered)
    // never call update(); they get duty 0.
    if (!m_updatedThisCycle)
    {
        m_dutyL = m_dutyR = 0.0;
        m_balanceOutput = m_pTerm = m_dTerm = m_vTerm = m_xTerm = m_steer = 0.0;
        m_xRefValid = m_headRefValid = false;   // not balancing: next start takes new references
        resetDriveTargets();
        if (m_calActive)
        {
            m_calActive = false;
            g_myRobotNode->writeLog("Calibration CANCELLED: balancing stopped");
            g_myRobotNode->requestRumble(3);
        }
    }
    m_updatedThisCycle = false;

    // A newly calibrated balance point is moved in gradually, not as a step.
    {
        constexpr double step = kBalanceSlew * 0.005;
        m_balanceAngle += std::clamp(m_balanceTarget - m_balanceAngle, -step, step);
    }

    logTilt();

    const bool alive = motorsAlive();
    const bool drive = m_isEnabled && alive;
    m_driving = drive;
    if (m_isEnabled && !alive)
    {
        g_myRobotNode->writeLog("BalanceDrive: SPARK MAX status missing, motors held disabled");
    }

    const uint64_t enableBits =
        spark::CanBus::deviceBit(kLeftMotorCanID) | spark::CanBus::deviceBit(kRightMotorCanID);
    m_bus->sendHeartbeat(drive ? enableBits : 0);
    m_left->setDutyCycle(drive ? static_cast<float>(m_dutyL) : 0.0f);
    m_right->setDutyCycle(drive ? static_cast<float>(m_dutyR) : 0.0f);
    m_tiltSteppedThisCycle = false;
}

std::string BalanceDrive::describeConfig() const
{
    char buf[1024];
    std::snprintf(buf, sizeof buf,
                  "tilt filter tau=%.2f s (gate %.2f), kP=%.3f duty/rad, kD=%.3f duty/(rad/s), kV=%.3f duty/(m/s), kX=%.3f duty/m (max %.2f), outer lean cap %.1f deg, kHeadingP=%.3f duty/rad, kHeadingD=%.3f duty/(rad/s) (max %.2f), kFriction=%.3f (width %.3f), kBalanceAngle=%.4f rad (%.1f deg), "
                  "kMaxOutput=%.3f, kDutyLimit=%.3f, kStartWindow=%.1f deg, kTiltCutoff=%.1f deg",
                  kTiltFilterTau, kAccelGate, kP, kD, kV, kX, kMaxPositionTerm, kMaxOuterLean * kRadToDeg, kHeadingP, kHeadingD, kMaxSteer, kFriction, kFrictionWidth, m_balanceAngle, m_balanceAngle * kRadToDeg, kMaxOutput, kDutyLimit,
                  kStartWindow * kRadToDeg, kTiltCutoff * kRadToDeg);
    return buf;
}

void BalanceDrive::fillTelemetry(RunLogger::Row& r) const
{
    double tilt = 0.0, tiltRate = 0.0;
    if (filterTilt(tilt, tiltRate))
    {
        r.tiltDeg = tilt * kRadToDeg;
        r.tiltRateDps = tiltRate * kRadToDeg;
    }
    if (imuTilt(tilt, tiltRate))
    {
        r.tiltFusedDeg = tilt * kRadToDeg;
    }
    r.tiltAccelDeg = accelDirTilt() * kRadToDeg;
    r.tiltAccCompDeg = m_accCompValid ? std::asin(std::clamp(m_accComp[0], -1.0, 1.0)) * kRadToDeg : NAN;
    r.aFwd = m_aFwd;
    {
        double acc[3];
        correctedAccel(acc);
        r.accelNorm = std::sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    }
    r.accelGated = m_accelGated ? 1 : 0;
    r.badAccel = m_badAccelSamples;
    double err = 0.0, errRate = 0.0;
    r.imuOk = getTiltError(err, errRate);
    r.errDeg = err * kRadToDeg;
    r.errRateDps = errRate * kRadToDeg;
    r.imuAgeMs = g_myRobotNode->imuAgeSec() * 1000.0;

    r.pTerm = m_pTerm;
    r.dTerm = m_dTerm;
    r.bal = m_balanceOutput;
    r.dutyL = m_dutyL;
    r.dutyR = m_dutyR;
    r.drive = m_driving;
    r.headingDeg = m_heading * kRadToDeg;
    r.yawRateDps = m_yawRate * kRadToDeg;
    r.steer = m_steer;
    r.vTarget = m_vTarget;
    r.headingRefDeg = (m_headRefValid ? m_headRef : m_heading) * kRadToDeg;

    double vL = 0.0, vR = 0.0;
    r.speedOk = getWheelSpeeds(vL, vR);
    r.vL = vL;
    r.vR = vR;

    if (m_left && m_right)
    {
        const auto& s0L = m_left->status0();
        const auto& s0R = m_right->status0();
        r.applL = s0L.appliedOutput;
        r.applR = s0R.appliedOutput;
        r.curL = s0L.current;
        r.curR = s0R.current;
        r.busVL = s0L.busVoltage;
        r.busVR = s0R.busVoltage;
        r.tempL = s0L.motorTempC;
        r.tempR = s0R.motorTempC;
        r.s0AgeL = m_left->status0AgeMs();
        r.s0AgeR = m_right->status0AgeMs();
        r.faultsL = m_left->status1().activeFaults;
        r.faultsR = m_right->status1().activeFaults;
        r.warnL = m_left->status1().activeWarnings;
        r.warnR = m_right->status1().activeWarnings;
        r.posL = m_left->status2().positionRotations;
        r.posR = m_right->status2().positionRotations;
    }
}

// ---- Balance-point calibration ----

std::string BalanceDrive::balanceAngleFile()
{
    const char* home = std::getenv("HOME");
    return std::string(home ? home : "/home/viking") + "/hunker_config/balance_angle";
}

void BalanceDrive::loadBalanceAngle()
{
    const std::string path = balanceAngleFile();
    FILE* f = std::fopen(path.c_str(), "r");
    if (!f)
    {
        g_myRobotNode->writeLog("Balance point: no %s, using default %.2f°", path.c_str(),
                                kDefaultBalanceAngle * kRadToDeg);
        return;
    }
    double deg = 0.0;
    const int n = std::fscanf(f, "%lf", &deg);
    std::fclose(f);
    const double rad = deg / kRadToDeg;
    if (n != 1 || !std::isfinite(rad) || rad < kBalanceAngleMin || rad > kBalanceAngleMax)
    {
        g_myRobotNode->writeLog("Balance point: %s unreadable or out of range, using default %.2f°",
                                path.c_str(), kDefaultBalanceAngle * kRadToDeg);
        return;
    }
    m_balanceAngle = m_balanceTarget = rad;
    g_myRobotNode->writeLog("Balance point: %.2f° (from %s)", deg, path.c_str());
}

void BalanceDrive::startCalibration()
{
    m_calActive = true;
    m_calSum = 0.0;
    m_calSamples = 0;
    g_myRobotNode->writeLog("Calibration STARTED: hands off, %.0f s (current balance point %.2f°)",
                            kCalSeconds, m_balanceAngle * kRadToDeg);
    g_myRobotNode->requestRumble(1);
}

void BalanceDrive::finishCalibration()
{
    m_calActive = false;
    const double measured = m_calSum / static_cast<double>(m_calSamples);
    const double change = measured - m_balanceTarget;
    if (std::fabs(change) > kCalMaxChange)
    {
        g_myRobotNode->writeLog("Calibration REJECTED: measured %.2f° is %.1f° from %.2f° (limit %.0f°)",
                                measured * kRadToDeg, change * kRadToDeg, m_balanceTarget * kRadToDeg,
                                kCalMaxChange * kRadToDeg);
        g_myRobotNode->requestRumble(3);
        return;
    }
    m_balanceTarget = measured;   // slewed in by periodic()
    g_myRobotNode->writeLog("Calibration DONE: balance point %.2f° -> %.2f° (%+.2f°), saving",
                            m_balanceAngle * kRadToDeg, measured * kRadToDeg, change * kRadToDeg);
    g_myRobotNode->requestRumble(2);

    // Save from a background thread: the control thread must never touch the SD card.
    // Not std::thread: started from the SCHED_FIFO control thread it would inherit that
    // priority (an SD write at RT priority), and with mlockall its default 8 MB stack is
    // locked at creation (5.5 ms overrun, 2026-12-20). Small stack, normal priority.
    static double s_saveDeg;
    s_saveDeg = measured * kRadToDeg;
    auto save = [](void*) -> void* {
        const double deg = s_saveDeg;
        const std::string path = balanceAngleFile();
        const std::string dir = path.substr(0, path.rfind('/'));
        mkdir(dir.c_str(), 0755);
        const std::string tmp = path + ".tmp";
        if (FILE* f = std::fopen(tmp.c_str(), "w"))
        {
            std::fprintf(f, "%.3f\n# balance point, degrees (IMU tilt); written by the Menu calibration\n", deg);
            std::fflush(f);
            fsync(fileno(f));
            std::fclose(f);
            std::rename(tmp.c_str(), path.c_str());
        }
        return nullptr;
    };
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 256 * 1024);
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, SCHED_OTHER);
    sched_param sp{};
    sp.sched_priority = 0;
    pthread_attr_setschedparam(&attr, &sp);
    pthread_t th;
    if (pthread_create(&th, &attr, save, nullptr) != 0)
    {
        g_myRobotNode->writeLog("Calibration: could not start the save thread; value used but NOT saved");
    }
    pthread_attr_destroy(&attr);
}

// ---- Driving ----

void BalanceDrive::setDriveStick(double right, double up)
{
    m_stickRight = std::clamp(right, -1.0, 1.0);
    m_stickUp = std::clamp(up, -1.0, 1.0);
}

void BalanceDrive::resetDriveTargets()
{
    stopPivot("balancing stopped");   // no-op unless a pivot test is running
    m_vTarget = 0.0;
    m_aTarget = m_jTarget = m_leanFF = 0.0;
    m_runaway = false;
    m_runawayTime = 0.0;
    m_runawayHardTime = 0.0;
    m_speedHistCount = 0;
    m_headRefRate = 0.0;
    m_reverse = false;
    m_prevReverse = false;
    m_stopFirst = false;
    m_stoppedTime = 0.0;
    m_spotTurn = false;
    m_jFilt = 0.0;
    m_recovering = false;
    m_stopDir = 0;
    m_stopBraked = false;
    m_aFwd = 0.0;
}

void BalanceDrive::setFieldForward()
{
    if (!m_headingValid)
    {
        g_myRobotNode->writeLog("View ignored: no IMU heading");
        g_myRobotNode->requestRumble(3);
        return;
    }
    m_fieldZero = m_heading;
    m_fieldZeroValid = true;
    g_myRobotNode->writeLog("Field forward SET to the current heading");
    g_myRobotNode->requestRumble(1);
}

void BalanceDrive::startPivotTest(int dir)
{
    if (m_pivotDir != 0)
    {
        stopPivot("D-pad pressed");
        return;
    }
    const char* refuse = nullptr;
    if (!m_headingValid || !m_headRefValid)
        refuse = "no IMU heading";
    else if (std::hypot(m_stickRight, m_stickUp) > kStickDeadzone)
        refuse = "right stick not centred";
    else if (std::fabs(m_vTarget) > 0.05)
        refuse = "still driving; let it stop first";
    else if (m_calActive)
        refuse = "balance calibration running";
    if (refuse)
    {
        g_myRobotNode->writeLog("PIVOT test refused: %s", refuse);
        g_myRobotNode->requestRumble(3);
        return;
    }
    m_pivotDir = dir > 0 ? 1 : -1;
    m_pivotDone = 0.0;
    m_pivotRate = 0.0;
    m_pivotHeading0 = m_heading;
    g_myRobotNode->writeLog("PIVOT test START: %d turns %s about the left wheel (gyro heading %+.1f°)",
                            kPivotTurns, m_pivotDir > 0 ? "LEFT" : "RIGHT", m_heading * kRadToDeg);
    g_myRobotNode->requestRumble(1);
}

void BalanceDrive::stopPivot(const char* why)
{
    if (m_pivotDir == 0)
    {
        return;
    }
    g_myRobotNode->writeLog("PIVOT test ABORTED: %s (target had turned %+.1f° of %d turns)",
                            why, m_pivotDir * m_pivotDone * kRadToDeg, kPivotTurns);
    g_myRobotNode->requestRumble(3);
    m_pivotDir = 0;
    m_pivotRate = 0.0;
}

void BalanceDrive::speedLevelPress(int dir)
{
    const auto now = std::chrono::steady_clock::now();
    const bool recent = m_levelPressed &&
                        std::chrono::duration<double>(now - m_lastLevelPress).count() <= kLevelPressWindow;
    m_lastLevelPress = now;
    m_levelPressed = true;
    if (recent)
    {
        m_speedLevel = std::clamp(m_speedLevel + dir, 1, kNumSpeedLevels);
        if (m_speedLevel > m_capLevel)
        {
            m_capLevel = m_speedLevel;
        }
        g_myRobotNode->writeLog("Speed level %d: top speed %.2f m/s, accel %.2f m/s², duty cap %.2f (D-pad %s)",
                                m_speedLevel, levelTopSpeed(), levelAccel(), kLevelDutyCap[m_speedLevel - 1],
                                dir > 0 ? "UP" : "DOWN");
    }
    else
    {
        g_myRobotNode->writeLog("Speed level is %d (D-pad %s: press again within %.0f s to change)",
                                m_speedLevel, dir > 0 ? "UP" : "DOWN", kLevelPressWindow);
    }
    g_myRobotNode->setRumble(m_speedLevel);
}
