#ifndef BALANCEDRIVE_H
#define BALANCEDRIVE_H

#include <chrono>
#include <cmath>
#include <memory>

#include "SparkMaxCan.h"
#include "RunLogger.h"
#include <string>

class BalanceDrive
{
public:
    BalanceDrive();
    ~BalanceDrive();   // destroys motors then bus; the bus sends disable heartbeats if it ever enabled

    int init();   // opens can0; returns -1 (and leaves the motors disabled) on failure

    bool isEnabled();
    void setEnable(bool isEnabled);

    // Computes the wheel duty cycles for this cycle. Sends nothing; periodic() does.
    void update(double addLeftControl, double addRightControl);   // joystick offsets, -1..1

    // Call exactly once per robot cycle, after the state handlers. Reads CAN status, then
    // sends the heartbeat and both duty cycles. Missing this for ~100 ms disables the SPARKs.
    void periodic();

    // True when both SPARK MAX controllers have reported status within the last 100 ms.
    bool motorsAlive() const;

    // Tilt error from the balance point (rad, + = tipped forward) and its rate (rad/s, same sign).
    // Returns false if the IMU data is invalid or older than 100 ms.
    bool getTiltError(double& error, double& rate) const;

    // Wheel ground speeds (m/s, + = forward) from the motor encoders. False if Status 2 is
    // missing, older than 100 ms, or not a number.
    bool getWheelSpeeds(double& left, double& right) const;

    // Mean ground position of the two wheels (m, + = forward), from the encoders. False if
    // Status 2 is missing, stale or not a number.
    bool getGroundPosition(double& x) const;

    // Copies this cycle's controller and motor values into a run-log row. Call after periodic().
    void fillTelemetry(RunLogger::Row& row) const;

    // One line describing gains and limits, for the top of each run log.
    std::string describeConfig() const;

    // ---- Balance-point calibration (Menu while balancing) ----
    // While balancing, the time-average of the tilt IS the balance point (no net gravity
    // torque on average). Validated on try 9 (7.5 min): every 10 s window averaged 36.3-37.0°,
    // whole run 36.69°. Averages kCalSeconds of balancing; aborts on a disturbance (|err| >
    // kCalMaxErr, |v| > kCalMaxSpeed) or if balancing stops; rejects a result more than
    // kCalMaxChange from the current value. Accepted values are slewed in (no step) and saved
    // to kBalanceAngleFile by a background thread (never file I/O in the control thread).
    // Rumbles: 1 = started, 2 = accepted, 3 = refused/aborted/rejected.
    void startCalibration();
    void loadBalanceAngle();          // call once at start-up (not from the control thread)
    double balanceAngle() const { return m_balanceAngle; }
    static constexpr double kCalSeconds = 10.0;
    static constexpr double kCalMaxErr = 4.0 * M_PI / 180.0;
    static constexpr double kCalMaxSpeed = 0.4;                      // m/s
    static constexpr double kCalMaxChange = 3.0 * M_PI / 180.0;
    static constexpr double kBalanceSlew = 0.5 * M_PI / 180.0;       // rad/s toward a new value
    // Sanity range for the file. Was 25-50°; widened 2026-12-23 when the IMU changes (0x2A,
    // identity corrections, frozen sensor calibration) moved the reading to ~20°.
    static constexpr double kBalanceAngleMin = 10.0 * M_PI / 180.0;
    static constexpr double kBalanceAngleMax = 50.0 * M_PI / 180.0;
    static std::string balanceAngleFile();   // ~/hunker_config/balance_angle (degrees, text)

    // Balancing may only START within this much of the balance point (Y press).
    static constexpr double kStartWindow = 5.0 * M_PI / 180.0;    // rad
    // While balancing, a larger error than this stops balancing (duty 0, back to LANDING).
    static constexpr double kTiltCutoff = 20.0 * M_PI / 180.0;    // rad

private:
    bool m_isEnabled = false;
    bool m_updatedThisCycle = false;
    double m_balanceOutput = 0.0;   // last balance term, for the log

    double m_balanceAngle = kDefaultBalanceAngle;   // rad, in use (slews toward m_balanceTarget)
    double m_balanceTarget = kDefaultBalanceAngle;
    bool m_calActive = false;
    double m_calSum = 0.0;
    long m_calSamples = 0;
    void finishCalibration();
    double m_pTerm = 0.0, m_dTerm = 0.0;   // last PD terms (before clamping), for the run log
    double m_vTerm = 0.0;                 // last wheel-speed term
    double m_xTerm = 0.0;                 // last wheel-position term
    bool m_xRefValid = false;             // position reference latched at the start of balancing
    double m_heading = 0.0;               // rad, integrated yaw rate (+ = turned left); arbitrary zero
    double m_yawRate = 0.0;               // rad/s, + = turning left
    bool m_headingValid = false;
    std::chrono::steady_clock::time_point m_lastHeadingTime{};
    double m_headRef = 0.0;
    bool m_headRefValid = false;
    double m_steer = 0.0;                 // last steering duty (left +, right −)
    double m_stickRight = 0.0, m_stickUp = 0.0;
    double m_vTarget = 0.0;               // m/s, ramped
    double m_aTarget = 0.0;               // m/s², jerk-limited
    bool m_runaway = false;
    double m_runawayTime = 0.0;           // s the speed error has been over kRunawaySpeed (not braking)
    double m_runawayHardTime = 0.0;       // s the speed error has been over kRunawayHardSpeed
    double m_speedHist[40] = {};          // mean wheel speed, last kRunawayHistory (= 40) cycles
    int m_speedHistIdx = 0, m_speedHistCount = 0;
    double m_lastSpeed = 0.0;
    double m_jTarget = 0.0;               // m/s³, this cycle
    double m_leanFF = 0.0;                // rad, lean target from m_aTarget (+ = forward)
    double m_headRefRate = 0.0;           // rad/s, rate the heading target is moving
    bool m_reverse = false;
    bool m_prevReverse = false;           // m_reverse last cycle (to see a flip)
    bool m_stopFirst = false;             // hard reversal: stopping before going the other way
    double m_stoppedTime = 0.0;           // s the wheels have been stopped while m_stopFirst
    bool m_spotTurn = false;              // low speed: turning on the spot before driving off
    double m_jFilt = 0.0;                 // m/s³, smoothed m_jTarget for the D term
    bool m_recovering = false;            // runaway guard stage 1: stopping after a disturbance
    int m_stopDir = 0;                    // direction of travel when the stop began (+1/-1, 0 = not yet)
    bool m_stopBraked = false;            // stop: speed has reached 0 (no more target tracking)
    double m_fieldZero = 0.0;             // heading that counts as field "forward"
    bool m_fieldZeroValid = false;
    void resetDriveTargets();
    double m_xRef = 0.0;                  // m
    int m_pivotDir = 0;                   // pivot test: 0 = off, +1 = left, −1 = right
    double m_pivotDone = 0.0;             // rad the heading target has turned so far
    double m_pivotRate = 0.0;             // rad/s, current turn rate (unsigned)
    double m_pivotHeading0 = 0.0;         // gyro heading when the test started
    void stopPivot(const char* why);
    int m_speedLevel = 1;                 // 1..kNumSpeedLevels (D-pad up/down)
    int m_capLevel = 1;                   // level used for duty cap / runaway guard (lags a step down)
    std::chrono::steady_clock::time_point m_lastLevelPress{};
    bool m_levelPressed = false;          // any D-pad up/down press since start
    double levelTopSpeed() const { return kLevelSpeed[m_speedLevel - 1]; }
    double levelAccel() const { return kLevelAccel[m_speedLevel - 1]; }
    double capDuty() const { return kLevelDutyCap[m_capLevel - 1]; }
    // Runaway guard thresholds scale with the cap level's top speed (level 1: 0.6 / 1.0 as before).
    // Soft threshold from the TARGET speed (2026-12-26): 0.6 m/s at standstill at any level.
    // It was max(0.6, 1.2 × top speed), i.e. 1.2 m/s at level 3 even when standing still, so a
    // runaway from a stop got to -1.27 m/s before it was caught (run 20261226_190200).
    double runawaySoft() const { return kRunawaySpeed + kRunawayPerTarget * std::fabs(m_vTarget); }
    double runawayHard() const { return std::max(kRunawayHardSpeed, 2.0 * kLevelSpeed[m_capLevel - 1]); }
    bool m_driving = false;               // last heartbeat enabled the SPARKs

    void logTilt();   // 10 lines/s, in every state

    // ---- Tilt: our own complementary filter (2026-12-20) ----
    // m_up = world "up" in the IMU frame. Each cycle it is rotated by the gyro (du/dt = u × ω)
    // and pulled toward the accelerometer direction with time constant kTiltFilterTau (on each
    // NEW /imu/accel sample only, since 2026-12-23).
    // Why: the BNO085's fused orientation was off by 1-2.5° for 2-3 s after every quick turn
    // (tools/imu_up_check.py, with and without the magnetometer), and by ~4° for several
    // seconds while balancing, which drove the robot backward at 0.5 m/s while the raw
    // accelerometer showed the real lean unchanged. Here the accel correction rate is ours and
    // fixed. The accel direction is normalized, so its 1.36× scale error doesn't matter.
    // Accel samples whose magnitude is more than kAccelGate off its slow average (bumps,
    // hard acceleration) are not used for the correction.
    void stepTiltFilter();          // once per cycle; called from update() and periodic()
    bool filterTilt(double& tilt, double& rate) const;   // tilt = asin(u.x) as before
    double m_up[3] = {1.0, 0.0, 0.0};
    bool m_upValid = false;
    bool m_tiltSteppedThisCycle = false;
    double m_accelNormAvg = 0.0;    // slow average of |accel| (reads ~13.3, not 9.8)
    std::chrono::steady_clock::time_point m_lastTiltTime{};
    uint64_t m_lastAccelSeq = 0;    // RobotNode::m_accel_seq of the last accel sample used
    std::chrono::steady_clock::time_point m_lastAccelTime{};
public:
    // IMU corrections. 2026-12-23: IDENTITY (no correction).
    // History: on 2026-12-20 tools/gyro_fit.py fitted kAccelScale {1.335, 1.000, 1.078} and a
    // gyro matrix (diag 1.07/0.84/0.98, off-diagonals up to 0.20) for the old reports (0x02
    // gyro, 0x01 accel with the sensor's own accel calibration then reading x 13.0-13.3).
    // The sensor's dynamic accel calibration then changed by itself (x ~12.4 on 12-21, which
    // caused the 12-21 runaway; 9.7 after a 6-position test on 12-23). It is now FROZEN by the
    // driver, and the accel reads ~9.6-9.8 on every axis (6 poses on 12-23), so no scale.
    // With /imu = 0x2A, the raw gyro propagates "up" to within 0.73° mean / 1.29° max over 19
    // hand turns of ~95° (kickstand and balance angle, tools/gyro_fit.py on
    // ~/hunker_logs/imu/handmoves*_20261223.csv), while the old matrix gave 5.6-6.2° mean,
    // up to 21°. New fitted matrices didn't hold up on held-out moves, so none is used.
    // Keep the hooks: refit if the sensor or its calibration changes.
    static constexpr double kAccelScale[3] = {1.0, 1.0, 1.0};
    static constexpr double kGyroCorr[3][3] = {{1.0, 0.0, 0.0},
                                               {0.0, 1.0, 0.0},
                                               {0.0, 0.0, 1.0}};
private:
    static constexpr double kTiltFilterTau = 1.0;    // s (0.3 with axle-accel compensation fell over, 2026-12-20)
    static constexpr double kAccelFwdTau = 0.05;     // s, smoothing of d/dt wheel speed
    double m_aFwd = 0.0;            // m/s², wheel (ground) acceleration over the last 0.2 s
    double m_accelGatedTime = 0.0;  // s of accel samples skipped because the robot accelerated
    // Accel correction of the tilt filter is skipped while |wheel or target acceleration| is
    // above this, or while braking in a hard-reversal stop.
    static constexpr double kAccelGateWheel = 0.3;   // m/s²
    static constexpr double kAccelStaleSec = 0.5;    // s without accel samples → estimate invalid
    static constexpr double kGravity = 9.81;         // m/s²
    long m_badAccelSamples = 0;                      // implausible accel samples skipped
    std::chrono::steady_clock::time_point m_lastBadAccelLog{};
    bool m_accelGated = false;                       // last new accel sample was ignored (accelerating)
    double m_vPrev = 0.0;
    bool m_vPrevValid = false;
    double m_accComp[3] = {1.0, 0.0, 0.0};   // compensated accel direction (≈ up)
    bool m_accCompValid = false;
    static constexpr double kAccelNormTau = 5.0;     // s
    static constexpr double kAccelGate = 0.25;       // fraction of the average |accel|
    double m_dutyL = 0.0;
    double m_dutyR = 0.0;

    // Declaration order matters: the motors must be destroyed before the bus.
    std::unique_ptr<spark::CanBus> m_bus;
    std::unique_ptr<spark::SparkMax> m_left;
    std::unique_ptr<spark::SparkMax> m_right;

    std::chrono::steady_clock::time_point m_nextStatus2Request{};

    static constexpr int kLeftMotorCanID = 1;
    static constexpr int kRightMotorCanID = 2;

    // Tilt, from the BNO085's fused orientation (see imuTilt() in BalanceDrive.cpp).
    // tilt = asin(u.x), where u is world "up" expressed in the IMU frame.
    // Hand-tilt test, 2026-11-18 (battery off): resting on the kickstand tilt = 89.4°;
    // held at the balance point tilt = 36.6° (two holds, 35.6–37.3°); tipping FORWARD makes
    // tilt DECREASE, and the gyro tilt rate has the same sign as d(tilt)/dt.
    // (The old 0.779 rad = 44.6° came from accel.x, which reads 1.36× too high.)
    // Ground tests 2-3 (2026-12-15): at 36.6° it always crept backward, leaning further back as it
    // sped up = true balance point is forward of 36.6° (smaller tilt). Estimated ~2.5° from the
    // near-stationary start of test 3 (lean -0.9° with kP 1.6).
    // Test 4 at 34.1°: stood still ~0.6 s, then crept FORWARD, about 3x faster than test 3
    // crept back at 36.6° -> true point ~35.8-36.0°.
    // Test 5 at 35.8°: crept forward, a little slower -> true point between 35.8° and 36.6°.
    // Default only: the balance point in use is m_balanceAngle, loaded at start-up from
    // kBalanceAngleFile (written by the Menu calibration) when that file is valid.
    // rad, used only if ~/hunker_config/balance_angle is missing/invalid. 19.95° = hand-hold
    // on 2026-12-23 with the current IMU setup (was 0.632 rad = 36.2° with the old BNO fusion).
    static constexpr double kDefaultBalanceAngle = 19.95 * M_PI / 180.0;

    // Proportional gain, duty per radian of tilt error (error + = tipped forward).
    // Holding a tilt against gravity needs ≈ 0.37 duty/rad (9.6 kg, 5:1, 8" wheel,
    // NEO-class stall torque); 0.8 ≈ 2× that. 5° error → 0.07 duty.
    static constexpr double kP = 1.6;   // was 0.8; too weak in ground test 2 (2026-12-15)

    // Derivative gain, duty per rad/s of tilt rate (from the gyro, not differenced).
    // Same sign as kP (rate sign verified by the hand-tilt test). Wheel direction confirmed
    // 2026-11-25. 0.05: a 1 rad/s (57°/s) tip adds 0.05 duty.
    static constexpr double kD = 0.08;   // was 0.05

    // Wheel-speed gain, duty per m/s of mean wheel ground speed (+ = forward), added to the
    // balance output with the SAME sign as the speed: rolling forward -> drive a bit harder
    // forward, which gets the wheels under the body, tips it back, and the angle term then
    // brakes. Stops the steady drift seen in tests 2-5 (any balance-angle error made it creep
    // and speed up). Also cancels motor back-EMF (~0.075 duty per m/s at 13 V). Test 6, 2026-12-15.
    // Wheel-position gain, duty per metre from where balancing started (+ = forward of it),
    // same sign as the displacement, for the same reason as kV: forward of the spot ->
    // drive forward a bit -> body tips back -> it rolls back to the spot. kV/kX ~ 2 s is the
    // return time scale. Its contribution is limited to +-kMaxPositionTerm so being pushed
    // far away doesn't make it fight hard. Test 8, 2026-12-15.
    static constexpr double kX = 0.12;
    static constexpr double kMaxPositionTerm = 0.05;
    static constexpr double kV = 0.25;
    // Cap on the lean the speed + position terms may demand (their sum ≤ kP·this). 3° ≈ 0.08
    // duty ≈ 0.5 m/s² of braking. Added 2026-12-20 after a 1 m backward runaway.
    static constexpr double kMaxOuterLean = 3.0 * M_PI / 180.0;

    // Heading hold (yaw), from the integrated IMU yaw rate, not the wheels (they slip on dirt
    // and sand). Steering duty s = kHeadingP·(heading − start heading) + kHeadingD·yaw rate,
    // clamped to ±kMaxSteer; left gets +s, right −s. Try 8 turned ~43° in a minute with none.
    // Rough scale: 0.02 duty difference ≈ 0.2 m/s per wheel ≈ 50°/s of turn, so these are small.
    static constexpr double kHeadingP = 0.10;   // duty per rad (10° → 0.017); 0.05 until 2026-12-25
    static constexpr double kHeadingD = 0.02;   // duty per rad/s
    static constexpr double kMaxSteer = 0.05;   // was 0.03 before driving (2026-12-20)

public:
    // ---- Driving (right stick, field-relative), 2026-12-20 ----
    // The stick moves the TARGETS (speed, position, heading); the balance loops lean the robot
    // to follow. Never raw duty. Stick direction = desired direction over the ground (up =
    // field forward, set with View); deflection = speed. Within ±90° of the current heading →
    // drive forward while turning toward it (slower while far off: cos of the angle); beyond →
    // drive backward with the rear toward it. Hysteresis: reverse beyond 100°, forward below 80°.
    // Speed target is acceleration-limited (so a reversal first slows to a stop); the position
    // target integrates it; the heading target turns at most kTurnRateMax. Stick released →
    // speed target ramps to 0 and the robot holds where it stopped.
    void setDriveStick(double right, double up);   // -1..1, + = right / + = up (away from the driver)
    void setFieldForward();                        // View: current heading = field forward

    // Speed levels (user, 2026-12-26): D-pad up/down. A press more than kLevelPressWindow
    // after the previous one only rumbles the current level (pulses = level); within the
    // window each press moves one level and rumbles the new one. Starts at level 1 at every
    // program start. A level sets top speed, acceleration (the hard-reversal stop brakes at
    // 2×), duty cap and the runaway guard's thresholds together. When the level goes DOWN
    // while fast, the duty cap and guard keep the higher level's values until the speed is
    // within the lower level (so the cap never drops below what the current speed needs).
    void speedLevelPress(int dir);                 // +1 = up, -1 = down
    int speedLevel() const { return m_speedLevel; }
    static constexpr int kNumSpeedLevels = 5;
    static constexpr double kLevelSpeed[kNumSpeedLevels] = {0.5, 0.75, 1.0, 1.25, 1.5};      // m/s
    static constexpr double kLevelAccel[kNumSpeedLevels] = {0.5, 0.6, 0.75, 0.9, 1.0};       // m/s²
    static constexpr double kLevelDutyCap[kNumSpeedLevels] = {0.15, 0.20, 0.25, 0.30, 0.35};
    static constexpr double kLevelPressWindow = 10.0;   // s

    // Pivot test (2026-12-25): measures the gyro's scale at the balance pose. While balancing,
    // D-pad left/right turns the robot kPivotTurns full turns about its LEFT wheel: the right
    // wheel drives forward around it for a left turn, backward for a right turn, so left then
    // right ends where it started. Moves the heading and speed TARGETS only (like the stick):
    // turn rate up to kPivotRate, ramped at kPivotAccel; speed = turn rate × kTrackWidth/2.
    // Ends by itself after exactly kPivotTurns turns of the heading target. Stopped early by
    // the right stick, another D-pad press, or balancing stopping (A, X, LB/RB, cutoff,
    // runaway). Rumbles: 1 = started, 2 = done, 3 = refused/aborted.
    void startPivotTest(int dir);                  // +1 = turn left (CCW from above), −1 = right
    bool pivotActive() const { return m_pivotDir != 0; }
    static constexpr int kPivotTurns = 3;
    static constexpr double kPivotRate = 30.0 * M_PI / 180.0;    // rad/s
    static constexpr double kPivotAccel = 15.0 * M_PI / 180.0;   // rad/s²
    // Effective wheel spacing from the encoders vs the gyro in two turns of
    // run_20261223_184129 (72.9° and 65.1°): 0.51 m both times.
    static constexpr double kTrackWidth = 0.51;                  // m

    // Runaway guard (2026-12-20, after running backward into a wall at 1.2 m/s): true once the
    // mean wheel speed has been more than kRunawaySpeed off the speed target for kRunawayTime.
    // Robot then stops balancing: in a backward runaway the body leans back, so with the
    // motors off it drops onto the kickstand instead of driving on.
    bool runawayDetected() const { return m_runaway; }
    double lastSpeed() const { return m_lastSpeed; }
    double lastSpeedTarget() const { return m_vTarget; }
    static constexpr double kRunawaySpeed = 0.6;   // m/s
    static constexpr double kRunawayTime = 0.2;    // s
    static constexpr double kRunawayHardSpeed = 1.0;   // m/s: trips even while braking
    static constexpr double kRunawayPerTarget = 0.6;   // soft threshold grows by this × |target speed|
    static constexpr int kRunawayHistory = 40;         // cycles (0.2 s) to judge braking
    static constexpr double kRunawayBrakeDrop = 0.02;  // m/s fall in |speed| over that = braking
    static_assert(kRunawayHistory == 40, "m_speedHist is sized 40");
    static constexpr double kStickDeadzone = 0.15;
    static constexpr double kMaxDriveSpeed = 0.5;              // m/s at full stick
    static constexpr double kDriveAccel = 0.5;                 // m/s² on the speed target (lean ≤ 2.9°)
    static constexpr double kDriveJerk = 2.0;                  // m/s³: full accel in 0.25 s
    static constexpr double kDriveTau = 0.5;                   // s, speed target approach
    static constexpr double kMaxPosLead = 0.15;                // m, position target vs robot while driving
    static constexpr double kTurnRateMax = 45.0 * M_PI / 180.0; // rad/s on the heading target (60 until 2026-12-23, 30 until 2026-12-25)
    // Hard reversal (user, 2026-12-25): if the drive direction flips while the wheels move
    // faster than kStopFirstSpeed, stop completely (heading held) before continuing: speed
    // target 0 until |speed| < kStoppedSpeed for kStoppedTime; the hold point is then where
    // it stopped.
    static constexpr double kStopFirstSpeed = 0.15;   // m/s
    // Low speed (user, 2026-12-25): with |speed| and |speed target| below kSpotTurnSpeed the
    // robot always faces the stick direction nose first, turning on the spot while more than
    // kSpotTurnEnter off, driving off once within kSpotTurnExit.
    static constexpr double kSpotTurnSpeed = 0.15;    // m/s
    static constexpr double kSpotTurnEnter = 30.0 * M_PI / 180.0;
    static constexpr double kSpotTurnExit = 10.0 * M_PI / 180.0;
    static constexpr double kJerkFFTau = 0.05;        // s, smoothing of the jerk feed-forward
    // Backing up from slow (user, 2026-12-26): stick within kBackUpEnter of straight back from
    // the robot → reverse instead of turning round; stays reversing while within kBackUpStay.
    static constexpr double kBackUpEnter = 10.0 * M_PI / 180.0;
    static constexpr double kBackUpStay = 25.0 * M_PI / 180.0;
    static constexpr double kStoppedSpeed = 0.05;     // m/s
    static constexpr double kStoppedTime = 0.15;      // s (0.3 until the faster stop below)
    // Braking during that stop (2026-12-25, user: a sudden reversal means stop fast). Normal
    // stops (stick released) keep kDriveAccel/kDriveJerk/kDriveTau. 1.0 m/s² needs ~6° of lean.
    static constexpr double kStopDecel = 1.0;         // m/s²
    static constexpr double kStopJerk = 12.0;         // m/s³, top of kLevelStopJerk (was a flat 4, then a flat 12)
    // Stop jerk per speed level (2026-12-26): a flat 12 pushed level-1 stops onto the 0.15
    // duty cap (felt as shudder) without shortening level-3 stops.
    static constexpr double kLevelStopJerk[5] = {6.0, 8.0, 10.0, 12.0, 12.0};   // m/s³
    static constexpr double kStopTau = 0.25;          // s: braking tapers off over the last ~this (0.15 until 2026-12-26: still braking hard at 0, then a rebound)
    // While stopping (2026-12-26): speed target kept within kStopLead of the actual speed, and
    // the outer-loop lean cap raised by kStopLeanPerLevel per speed level above 1.
    static constexpr double kStopLead = 0.3;                          // m/s
    static constexpr double kStopLeanPerLevel = 1.0 * M_PI / 180.0;   // rad per level
    static constexpr double kSwitchToReverse = 100.0 * M_PI / 180.0;
    static constexpr double kSwitchToForward = 80.0 * M_PI / 180.0;
    // Feed-forwards so following a moving target doesn't need a big error:
    static constexpr double kSpeedFF = 0.075;   // duty per m/s of target speed (motor back-EMF)
    static constexpr double kYawFF = 0.017;     // steer duty per rad/s of target turn rate
private:

    // Friction (deadband) compensation, per wheel: + kFriction·tanh(cmd/kFrictionWidth) in the
    // direction of that wheel's command. Measured 2026-12-20 after calibration: the wheels stay
    // dead still while |duty| < ~0.015, the robot tips meanwhile, then lurches: a ~7.5 s
    // stick-slip limit cycle of ~0.45 m. kFriction is kept below that breakaway so it can't
    // overcompensate; tanh fades it in so it doesn't chatter around zero.
    static constexpr double kFriction = 0.010;
    static constexpr double kFrictionWidth = 0.004;   // was 0.15 (test 6: balanced 22 s, drift still slowly sped up)

    // Motor RPM → wheel m/s: 16T:80T belt (5:1), 8" (0.203 m) wheel.
    // Needs Position/Velocity Conversion Factor = 1.0 on both SPARKs (they were NaN until
    // 2026-11-25, which made Status 2 all 0xFF; fixed over CAN and persisted).
    static constexpr double kGearRatio = 5.0;
    static constexpr double kWheelDiameterM = 0.203;
    static constexpr double kMotorRpmToWheelMps = M_PI * kWheelDiameterM / (60.0 * kGearRatio);

    // Maximum motor output magnitude during balance (0.0 to 1.0)
    // Keep small until PD tuning is complete
    static constexpr double kMaxOutput = 0.15;

    // Hard limit on what is actually sent to each SPARK, balance + joystick combined.
    // Bench-test value. Motor type (brushless) and encoder are now confirmed (2026-11-25).
    static constexpr double kDutyLimit = 0.15;   // was 0.10 (ground test 3, 2026-12-15)
};

#endif   // BALANCEDRIVE_H
