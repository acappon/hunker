#include "common.h"

#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>

#include "sensor_msgs/msg/joy.hpp"

extern std::shared_ptr<RobotNode> g_myRobotNode;

Robot::Robot()
{
}

void Robot::init()
{
    m_driveType = TANK_ROBOT_FRAME;
    m_robotState = ROBOT_STATE_DISABLED;
    m_deck_pitch = 0.0;
    m_deck_roll = 0.0;
 
    m_myBalanceDrive.init();
}

Robot::~Robot()
{
}

// One control cycle. Called by RobotNode's real-time control thread every 5 ms, with
// RobotNode::m_stateMutex held. (The overrun watchdog is in RobotNode::controlThreadMain.)
void Robot::robotFunction()
{
    periodic();
    switch (m_robotState)
    {
    case ROBOT_STATE_DISABLED:
        disabledPeriodic();
        break;
    case ROBOT_STATE_BALANCING:
        balancingPeriodic();
        break;
    case ROBOT_STATE_AIRBORNE:
        airbornePeriodic();
        break;
    case ROBOT_STATE_LANDING:
        landingPeriodic();
        break;
    case ROBOT_STATE_HUNKERED:
        hunkeredPeriodic();
        break;
    default:
        g_myRobotNode->writeLog("Unknown robot state %d", m_robotState);
        g_myRobotNode->emergencyStop();
        break;
    }

    // Send heartbeat + wheel duty cycles every cycle, whatever the state
    m_myBalanceDrive.periodic();

    // Run log: one row per cycle while enabled (+1 s after). Only copies into a queue.
    RunLogger::Row row;
    row.state = m_robotState;
    row.enabled = g_myRobotNode->isRobotEnabled();
    row.linkAgeMs = g_myRobotNode->controllerLinkAgeSec() * 1000.0;
    m_myBalanceDrive.fillTelemetry(row);
    g_myRobotNode->m_runLogger.cycle(row.enabled, row);
}

std::string Robot::getRobotStateText()
{
    switch (m_robotState)
    {
    case ROBOT_STATE_DISABLED:
        return "Disabled";
    case ROBOT_STATE_BALANCING:
        return "Balancing";
    case ROBOT_STATE_AIRBORNE:
        return "Airborne";
    case ROBOT_STATE_LANDING:
        return "Landing";
    case ROBOT_STATE_HUNKERED:
        return "Hunkered";
    default:
        return "Unknown";
    }
}

void Robot::estimateDeckOrientation()
{
}

bool Robot::isBalancingPossible()
{
    // TODO:  After estimating deck orientation, robot is in a position that can't reach balance.
    //        For example, legs extended way out but laying flat on ground.
    //        For example, HUNKERED down, but upside down on the ground
    //        The idea is that instead of the wheels going nuts trying to balance, the robot will seek
    //        HUNKER position, and doing so might even flip it rightside up, (if the body is lighter than the legs)

    return true;
}

bool Robot::isFullyFolded()
{
    // TODO:  There will be limit switches at both extremes of leg position, or if not, at least an encoder position
    return false;
}

// Leaves BALANCING for LANDING or HUNKERED (whichever matches the legs).
void Robot::stopBalancing()
{
    m_robotState = isFullyFolded() ? ROBOT_STATE_HUNKERED : ROBOT_STATE_LANDING;
}

void Robot::periodic()
{
    // Take the latched Y/A presses every cycle, in every state, so a press made while
    // disabled (or outside the start window) can't act later.
    const bool pressedY = g_myRobotNode->takeButtonPress(RobotNode::JOY_Y);
    const bool pressedA = g_myRobotNode->takeButtonPress(RobotNode::JOY_A);
    const bool pressedMenu = g_myRobotNode->takeButtonPress(RobotNode::JOY_START);   // Menu (☰)
    const bool pressedView = g_myRobotNode->takeButtonPress(RobotNode::JOY_BACK);    // View (⧉)
    const bool pressedDpadL = g_myRobotNode->takeButtonPress(RobotNode::JOY_DPAD_LEFT);
    const bool pressedDpadR = g_myRobotNode->takeButtonPress(RobotNode::JOY_DPAD_RIGHT);
    const bool pressedDpadU = g_myRobotNode->takeButtonPress(RobotNode::JOY_DPAD_UP);
    const bool pressedDpadD = g_myRobotNode->takeButtonPress(RobotNode::JOY_DPAD_DOWN);
    if (pressedDpadU || pressedDpadD)
    {
        m_myBalanceDrive.speedLevelPress(pressedDpadU ? +1 : -1);   // any state
    }

    if (pressedDpadL || pressedDpadR)
    {
        // Pivot test (gyro scale at the balance pose), see BalanceDrive::startPivotTest().
        if (m_robotState == ROBOT_STATE_BALANCING)
        {
            m_myBalanceDrive.startPivotTest(pressedDpadL ? +1 : -1);
        }
        else
        {
            g_myRobotNode->writeLog("D-pad %s ignored: pivot test only while balancing",
                                    pressedDpadL ? "LEFT" : "RIGHT");
            g_myRobotNode->requestRumble(3);
        }
    }

    if (pressedView)
    {
        m_myBalanceDrive.setFieldForward();   // works in any state
    }

    if (pressedMenu)
    {
        if (m_robotState == ROBOT_STATE_BALANCING)
        {
            m_myBalanceDrive.startCalibration();
        }
        else
        {
            g_myRobotNode->writeLog("Menu ignored: balance calibration only while balancing");
            g_myRobotNode->requestRumble(3);
        }
    }

    double tiltError = 0.0, tiltRate = 0.0;
    const bool tiltOk = m_myBalanceDrive.getTiltError(tiltError, tiltRate);
    constexpr double kRadToDeg = 180.0 / M_PI;

    if (!g_myRobotNode->isRobotEnabled())
    {
        m_robotState = ROBOT_STATE_DISABLED;
    }
    else
    {
        estimateDeckOrientation();
        if (false)    //g_myRobotNode->m_imu.isAirborne())
        {
            m_robotState = ROBOT_STATE_AIRBORNE;
        }
        else if (m_robotState == ROBOT_STATE_DISABLED)
        {
            // Just enabled (B button): arm the motors but don't move. Balancing only starts
            // when Y is pressed. (Before 2026-11-16, DISABLED fell through to the BALANCING
            // branch below, so enabling started the balance controller at once.)
            stopBalancing();
        }
        else if ((m_robotState == ROBOT_STATE_LANDING) || (m_robotState == ROBOT_STATE_HUNKERED))
        {
            // Y starts balancing, but only near the balance point, with fresh IMU data.
            // (Fixed-leg testing: the user holds the robot near upright, then presses Y.)
            if (pressedY)
            {
                if (!tiltOk)
                {
                    g_myRobotNode->writeLog("Y ignored: no fresh IMU data");
                    g_myRobotNode->requestRumble();
                }
                else if (std::fabs(tiltError) > BalanceDrive::kStartWindow)
                {
                    g_myRobotNode->writeLog("Y ignored: tilt error %.1f° is outside ±%.0f°",
                                            tiltError * kRadToDeg, BalanceDrive::kStartWindow * kRadToDeg);
                    g_myRobotNode->requestRumble();   // tells the person holding the robot
                }
                else if (isBalancingPossible())
                {
                    g_myRobotNode->writeLog("BALANCING started, tilt error %.1f°", tiltError * kRadToDeg);
                    m_robotState = ROBOT_STATE_BALANCING;
                }
            }
            if (m_robotState != ROBOT_STATE_BALANCING)
            {
                stopBalancing();
            }
        }
        else // BALANCING
        {
            if (pressedA)
            {
                g_myRobotNode->writeLog("BALANCING stopped (A)");
                stopBalancing();
            }
            else if (!tiltOk)
            {
                g_myRobotNode->writeLog("BALANCING stopped: no fresh IMU data");
                stopBalancing();
            }
            else if (std::fabs(tiltError) > BalanceDrive::kTiltCutoff)
            {
                g_myRobotNode->writeLog("BALANCING stopped: TILT CUTOFF, error %.1f° beyond ±%.0f°",
                                        tiltError * kRadToDeg, BalanceDrive::kTiltCutoff * kRadToDeg);
                stopBalancing();
            }
            else if (m_myBalanceDrive.runawayDetected())
            {
                g_myRobotNode->writeLog("BALANCING stopped: RUNAWAY, wheel speed %.2f m/s vs target %.2f m/s",
                                        m_myBalanceDrive.lastSpeed(), m_myBalanceDrive.lastSpeedTarget());
                stopBalancing();
            }
            else if (!isBalancingPossible())
            {
                g_myRobotNode->writeLog("BALANCING stopped: balancing not possible");
                stopBalancing();
            }
        }
    }
}

void Robot::disabledPeriodic()
{
    m_myBalanceDrive.setEnable(false);
}

void Robot::balancingPeriodic()
{
    m_myBalanceDrive.setEnable(true);

    // Right stick = field-relative driving (2026-12-20). The stick only moves the targets
    // (speed / position / heading) inside BalanceDrive; never raw duty.
    // /joy axes from joy_node: up = +1 on the Y axes; the X axes are + to the LEFT
    // (joy_node negates SDL's +right), hence the minus. Checked by hand on 2026-12-20.
    // Was OFF 2026-12-20..23: after a turn the tilt estimate was biased 3-4° "forward" and
    // the robot ran backward into a wall (twice). Back ON 2026-12-23 after the IMU switch to
    // report 0x2A with frozen calibration (hand turns now leave ~0.7° of error).
    constexpr bool kStickDriving = true;
    const double right = -g_myRobotNode->m_joy_axes[RobotNode::RJOY_LEFT_RIGHT];
    const double up = g_myRobotNode->m_joy_axes[RobotNode::RJOY_FWD_BACK];
    m_myBalanceDrive.setDriveStick(kStickDriving ? right : 0.0, kStickDriving ? up : 0.0);

    m_myBalanceDrive.update(0.0, 0.0);
}

void Robot::airbornePeriodic()
{
    m_myBalanceDrive.setEnable(true);
    // TODO: Move leg toward middle of range of motion, if there, motor power == 0
}

void Robot::landingPeriodic()
{
     m_myBalanceDrive.setEnable(true);
   // TODO: Move leg toward fully folded, if there, motor power == 0
}

void Robot::hunkeredPeriodic()
{
     m_myBalanceDrive.setEnable(true);
   // TODO: Maintain sufficient power to keep springs from extending legs
    // Probably zero if upriight, but will need power if upside down
}
