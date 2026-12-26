#ifndef ROBOT_NODE_HPP
#define ROBOT_NODE_HPP

#define JOYSTICK_DEADZONE 0.05

class RobotNode : public rclcpp::Node
{
public:
    RobotNode();
    ~RobotNode();   // stops the control thread (if still running), the probe, then the log thread
    void init();    // sets everything up and starts the real-time control thread

    // Stops the control thread and waits for it. Must be called before g_myRobotNode is reset,
    // because the control code reaches the node through g_myRobotNode. Safe to call twice.
    void stopControlLoop();
    PiMutex& stateMutex() { return m_stateMutex; }   // for main()'s final emergencyStop()

    // Control loop: its own SCHED_FIFO thread, every kControlPeriodUs (200 Hz).
    static constexpr long kControlPeriodUs = 5000;
    static constexpr int kControlPriority = 80;   // SCHED_FIFO; viking's rtprio limit is 90

    // printf-style log. An exact repeat of the previous message is not printed, only counted.
    // Each printed line starts with how many repeats of the message before it were suppressed.
    // Thread-safe and non-blocking: the message is queued and printed by a normal-priority log
    // thread, so the control thread never waits on stdout/journald. If the queue is full the
    // message is dropped and counted.
    void writeLog(const char *fmt, ...) __attribute__((format(printf, 2, 3)));
    void writeLog(const std::string &msg) { writeLog("%s", msg.c_str()); }
    bool isRobotEnabled();
    bool isImuFresh(double maxAgeSec = 0.1);   // an /imu message arrived within maxAgeSec
    double imuAgeSec();                        // time since the last /imu message
    double accelAgeSec();                      // time since the last /imu/accel message
    void emergencyStop();

    typedef enum
    {
        LJOY_LEFT_RIGHT,
        LJOY_FWD_BACK,
        RJOY_LEFT_RIGHT,
        RJOY_FWD_BACK,
        RTRIGGER,
        LTRIGGER,
        NUMBER_OF_JOY_AXES,
    } JOY_AXES;
    double m_joy_axes[NUMBER_OF_JOY_AXES] = {};        // zero (centred) until the first /joy message

    typedef enum
    {
        JOY_A,
        JOY_B,
        JOY_X,
        JOY_Y,
        JOY_LB,
        JOY_RB,
        JOY_BACK,
        JOY_START,
        JOY_LOGITECH,
        JOY_L3,
        JOY_R3,
        JOY_DPAD_LEFT,    // D-pad (axis 7, + = left); treated as buttons (2026-12-25)
        JOY_DPAD_RIGHT,
        JOY_DPAD_UP,      // D-pad axis 8, + = up (2026-12-26)
        JOY_DPAD_DOWN,
        NUMBER_OF_JOY_BUTTONS,
    } JOY_BUTTONS;
    bool m_joy_buttons[NUMBER_OF_JOY_BUTTONS] = {};     // current state, from the last /joy message
    bool m_joy_pressed[NUMBER_OF_JOY_BUTTONS] = {};     // latched presses, see takeButtonPress()

    // True if the button was pressed since the last call (then clears it). The 250 ms safety
    // timer uses this so a quick click between two checks isn't lost.
    bool takeButtonPress(JOY_BUTTONS button);

    // No /joy message for this long = controller lost (joy_node autorepeats at 20 Hz).
    static constexpr double kControllerTimeoutSec = 0.5;

    // No reply to the controller link probe for this long = link stale: motors are
    // disabled (not e-stopped) and B is refused until replies return. Probe reads every
    // 100 ms with ~30 ms round trip, so normal age is <= ~0.15 s. See ControllerLinkProbe.h.
    static constexpr double kLinkStaleSec = 0.4;
    // Rumble the controller once (published by the safety timer, outside the lock).
    // Call with m_stateMutex held, e.g. from the control cycle.
    // Queue n short rumble pulses (one per 500 ms, played by the safety timer).
    void requestRumble(int pulses = 1) { m_rumblePulses += pulses; }
    void setRumble(int pulses) { m_rumblePulses = pulses; }   // replaces pending pulses (counts)

    bool isControllerLinkOk() const { return m_linkProbe.secondsSinceLastReply() <= kLinkStaleSec; }
    double controllerLinkAgeSec() const { return m_linkProbe.secondsSinceLastReply(); }

    // Per-run CSV data log (~/hunker_logs). Declared before m_robot so it outlives it.
    RunLogger m_runLogger;

    MyGpio m_myGpio;
    FaultIndicator m_faultIndicator;

    typedef enum{
        X,
        Y,
        Z,
        W,
        NUMBER_OF_AXES
    } IMU_AXES;

    // Written by the /imu and /imu/accel callbacks, read by the control thread: both hold
    // m_stateMutex. Orientation and angular velocity come from the same 0x2A sample (/imu);
    // the accelerometer arrives separately (/imu/accel), and m_accel_seq counts its samples
    // so the tilt filter uses each one exactly once.
    std::array<double, NUMBER_OF_AXES> m_imu_orientation{};        // zero = invalid until the first message
    std::array<double, NUMBER_OF_AXES> m_imu_linear_acceleration{};
    std::array<double, NUMBER_OF_AXES> m_imu_angular_velocity{};
    uint64_t m_accel_seq = 0;

private: // functions
    void safetyFunction();
    void robotFunction();         // one control cycle; called by the control thread with m_stateMutex held
    void controlThreadMain();
    void logThreadMain();
 
    void checkControllerConnection();
    void checkRobotEnableDisable();
    void updateLEDs();
    void flashEnableLED();

    void enableRobot(bool isEnabled);

    std::string getStackTrace();

    void joy_callback(const sensor_msgs::msg::Joy::SharedPtr msg);
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void accel_callback(const sensor_msgs::msg::Imu::SharedPtr msg);

    bool areAllJoysticksInDeadzone();
    void sendXboxRumble(double intensity = 0.5);

private: // data
    // Everything the control thread shares with the ROS callbacks (/joy, /imu, the 250 ms
    // safety timer) is accessed only with this held: the control thread holds it for a whole
    // cycle, the callbacks for their (short, non-blocking) bodies. Lock order: m_stateMutex,
    // then m_logMutex, then RunLogger's mutexes.
    PiMutex m_stateMutex;
    std::thread m_controlThread;
    std::atomic<bool> m_controlStop{false};
    uint64_t m_controlOverruns = 0;    // cycles that ran past their 5 ms slot (control thread only)

    Robot m_robot;
    ControllerLinkProbe m_linkProbe;
    std::string m_lastProbeStatus;     // logged when it changes
    bool m_lastLinkOk = false;         // logged when it changes
    std::string m_lastLedState;        // updateLEDs state, logged when it changes
    void logLedState(const std::string &state);

    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr m_joystick_sub;
    rclcpp::Publisher<sensor_msgs::msg::JoyFeedback>::SharedPtr m_feedback_publisher;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr m_imu_sub;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr m_accel_sub;

    // steady_clock, not rclcpp::Time: the control thread must not call into rclcpp.
    std::chrono::steady_clock::time_point m_last_joy_msg_time{};
    std::chrono::steady_clock::time_point m_last_imu_msg_time{};
    std::chrono::steady_clock::time_point m_last_accel_msg_time{};
    int m_rumblePulses = 0;            // queued pulses (under the lock); played after it is released
    bool m_rumbleOn = false;           // safety-timer thread only
    bool m_isControllerConnected;
    bool m_isRobotEnabled;
    bool m_isRobotEmergencyStopped;

    rclcpp::TimerBase::SharedPtr m_safetyTimer;

    // Log queue (see writeLog). m_logMutex also guards the repeat suppression state.
    PiMutex m_logMutex;
    std::condition_variable_any m_logCv;
    std::deque<std::string> m_logQueue;
    bool m_logStop = false;
    uint64_t m_logDropped = 0;
    std::thread m_logThread;
    static constexpr size_t kMaxLogQueue = 2000;

    std::string m_lastLogMsg;          // last message queued
    unsigned m_logRepeatCount = 0;     // exact repeats of it suppressed since
};

#endif // ROBOT_NODE_HPP