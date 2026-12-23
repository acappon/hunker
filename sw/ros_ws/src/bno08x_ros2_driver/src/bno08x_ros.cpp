#include <chrono>
#include <thread>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
#include "bno08x_ros2_driver/bno08x_ros.hpp"
#include "bno08x_ros2_driver/i2c_interface.hpp"
#include "bno08x_ros2_driver/uart_interface.hpp"


BNO08x_ROS::BNO08x_ROS()
    : Node("bno08x_ros")
{
    this->init_parameters();
    this->init_comms();
    this->init_sensor();
    init_gpio();

    if (publish_imu_)
    {
        imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
            "/imu",
            rclcpp::SensorDataQoS());
        accel_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(
            "/imu/accel",
            rclcpp::SensorDataQoS());
        // ROS convention: covariance[0] = -1 means "this field is not provided".
        imu_msg_.linear_acceleration_covariance[0] = -1.0;
        accel_msg_.orientation_covariance[0] = -1.0;
        accel_msg_.angular_velocity_covariance[0] = -1.0;
        RCLCPP_INFO(this->get_logger(), "IMU Publisher created");
        RCLCPP_INFO(this->get_logger(), "IMU Rate: %d", imu_rate_);
    }

    // Start interrupt service thread
    running_.store(true);
    interrupt_thread_ = std::thread(&BNO08x_ROS::interrupt_thread_func, this);

    // Boost thread priority
    sched_param sp;
    sp.sched_priority = 80;
    if (pthread_setschedparam(interrupt_thread_.native_handle(),
                              SCHED_FIFO, &sp) != 0)
    {
        RCLCPP_WARN(this->get_logger(),
                    "Could not set interrupt thread priority");
    }
}

BNO08x_ROS::~BNO08x_ROS()
{
    running_.store(false);
    if (interrupt_thread_.joinable())
    {
        interrupt_thread_.join();
    }
    delete bno08x_;
    delete comm_interface_;
}

/**
 * @brief Initialize the communication interface
 *
 * communication interface based on the parameters
 */
void BNO08x_ROS::init_comms()
{
    bool i2c_enabled, uart_enabled;
    this->get_parameter("i2c.enabled", i2c_enabled);
    this->get_parameter("uart.enabled", uart_enabled);

    if (i2c_enabled)
    {
        std::string device;
        std::string address;
        this->get_parameter("i2c.bus", device);
        this->get_parameter("i2c.address", address);
        RCLCPP_INFO(this->get_logger(), "Communication Interface: I2C");
        try
        {
            comm_interface_ = new I2CInterface(device, std::stoi(address, nullptr, 16));
        }
        catch (const std::bad_alloc &e)
        {
            RCLCPP_ERROR(this->get_logger(),
                         "Failed to allocate memory for I2CInterface object: %s", e.what());
            throw std::runtime_error("I2CInterface object allocation failed");
        }
    }
    else if (uart_enabled)
    {
        RCLCPP_INFO(this->get_logger(), "Communication Interface: UART");
        std::string device;
        this->get_parameter("uart.device", device);
        try
        {
            comm_interface_ = new UARTInterface(device);
        }
        catch (const std::bad_alloc &e)
        {
            RCLCPP_ERROR(this->get_logger(),
                         "Failed to allocate memory for UARTInterface object: %s", e.what());
            throw std::runtime_error("UARTInterface object allocation failed");
        }
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "No communication interface enabled!");
        throw std::runtime_error("Communication interface setup failed");
    }
}

/**
 * @brief Initialize the parameters
 *
 * This function initializes the parameters for the node
 *
 */
void BNO08x_ROS::init_parameters()
{
    this->declare_parameter<std::string>("frame_id", "bno085");

    this->declare_parameter<bool>("publish.imu.enabled", true);
    this->declare_parameter<int>("publish.imu.rate", 100);

    this->declare_parameter<bool>("i2c.enabled", true);
    this->declare_parameter<std::string>("i2c.bus", "/dev/i2c-1");
    this->declare_parameter<std::string>("i2c.address", "0x4A");
    this->declare_parameter<bool>("uart.enabled", false);
    this->declare_parameter<std::string>("uart.device", "/dev/ttyACM0");

    this->declare_parameter<std::string>("interrupt.gpio_chip", "gpiochip4");
    this->declare_parameter<int>("interrupt.gpio_line", 27);

    this->get_parameter("frame_id", frame_id_);

    this->get_parameter("publish.imu.enabled", publish_imu_);
    this->get_parameter("publish.imu.rate", imu_rate_);

    this->get_parameter("interrupt.gpio_chip", gpio_chip_name_);
    this->get_parameter("interrupt.gpio_line", gpio_line_num_);
}

void BNO08x_ROS::init_gpio()
{
    // Pi 5 uses gpiochip4 for header pins; fall back to gpiochip0 for other SBCs
    gpio_chip_ = gpiod_chip_open_by_name(gpio_chip_name_.c_str());
    if (!gpio_chip_ && gpio_chip_name_ == "gpiochip4")
    {
        RCLCPP_WARN(this->get_logger(),
                    "gpiochip4 not found, falling back to gpiochip0");
        gpio_chip_ = gpiod_chip_open_by_name("gpiochip0");
    }
    if (!gpio_chip_)
    {
        throw std::runtime_error("Failed to open GPIO chip: " + gpio_chip_name_);
    }

    int_line_ = gpiod_chip_get_line(gpio_chip_, gpio_line_num_);
    if (!int_line_)
    {
        gpiod_chip_close(gpio_chip_);
        throw std::runtime_error("Failed to get GPIO line: " + std::to_string(gpio_line_num_));
    }

    // Active-low interrupt: watch for falling edge
    // "bno085_int" is just a consumer label for debugging (shows in gpioinfo)
    int ret = gpiod_line_request_falling_edge_events(int_line_, "bno085_int");
    if (ret < 0)
    {
        gpiod_chip_close(gpio_chip_);
        throw std::runtime_error("Failed to request GPIO edge events");
    }

    RCLCPP_INFO(this->get_logger(), "GPIO interrupt configured: %s line %d",
                gpio_chip_name_.c_str(), gpio_line_num_);
}

/**
 * @brief Initialize the sensor
 *
 * This function initializes the sensor and enables the required sensor reports
 *
 */
void BNO08x_ROS::init_sensor()
{

    try
    {
        bno08x_ = new BNO08x(comm_interface_, std::bind(&BNO08x_ROS::sensor_callback, this, std::placeholders::_1, std::placeholders::_2), this);
    }
    catch (const std::bad_alloc &e)
    {
        RCLCPP_ERROR(this->get_logger(),
                     "Failed to allocate memory for BNO08x object: %s", e.what());
        throw std::runtime_error("BNO08x object allocation failed");
    }

    if (!bno08x_->begin())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize BNO08X sensor");
        throw std::runtime_error("BNO08x initialization failed");
    }

    uint8_t cal = 0;
    if (sh2_getCalConfig(&cal) == SH2_OK)
    {
        RCLCPP_INFO(this->get_logger(), "BNO085 dynamic calibration enabled for: accel %s, gyro %s, mag %s, planar %s",
                    (cal & SH2_CAL_ACCEL) ? "yes" : "no", (cal & SH2_CAL_GYRO) ? "yes" : "no",
                    (cal & SH2_CAL_MAG) ? "yes" : "no", (cal & SH2_CAL_PLANAR) ? "yes" : "no");
    }

    // One-shot: if ~/hunker_config/bno_clear_dcd exists, wipe the sensor's stored dynamic
    // calibration (DCD) back to factory, then delete the flag. Added 2026-12-20: the stored
    // calibration was suspected of the 1.36x accel error and ~1 % gyro cross-axis leak.
    const char* home = std::getenv("HOME");
    const std::string flag = std::string(home ? home : "/home/viking") + "/hunker_config/bno_clear_dcd";
    if (access(flag.c_str(), F_OK) == 0)
    {
        std::remove(flag.c_str());   // first, so a failure can't make it repeat on every start
        const int rc = sh2_clearDcdAndReset();
        RCLCPP_WARN(this->get_logger(), "BNO085: stored calibration CLEARED (sh2_clearDcdAndReset rc=%d); sensor resets to factory calibration", rc);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }

    // Log what 0x2A is integrated from (FRS GYRO_INTEGRATED_RV_CONFIG, word 0 = reference
    // sensor ID: 0x05 rotation vector, 0x08 game RV, 0x28 AR/VR rotation vector, 0x29 AR/VR game RV).
    uint32_t girv_cfg[8] = {0};
    uint16_t girv_words = 8;
    const int frs_rc = sh2_getFrs(GYRO_INTEGRATED_RV_CONFIG, girv_cfg, &girv_words);
    if (frs_rc == SH2_OK && girv_words > 0)
    {
        RCLCPP_INFO(this->get_logger(), "BNO085 0x2A config (FRS 0xA1A2, %u words): 0x%08X 0x%08X 0x%08X",
                    girv_words, girv_cfg[0], girv_cfg[1], girv_cfg[2]);
    }
    else
    {
        RCLCPP_INFO(this->get_logger(), "BNO085 0x2A config (FRS 0xA1A2): not set, sensor default in use (rc=%d, words=%u)",
                    frs_rc, girv_words);
    }

    enable_reports();
}

// Reports (changed 2026-12-23):
//  - /imu       = SH2_GYRO_INTEGRATED_RV (0x2A) ONLY: quaternion and angular velocity from the
//                 SAME sample, published on every report. Before, /imu combined the game
//                 rotation vector (0x08), accelerometer (0x01) and calibrated gyro (0x02),
//                 which arrive at different times, so a message could carry a stale gyro.
//                 linear_acceleration is not filled (covariance[0] = -1).
//  - /imu/accel = SH2_ACCELEROMETER (0x01) only, published on every report (orientation and
//                 angular_velocity not filled). RobotNode's tilt filter uses each new sample.
// 0x2A arrives on its own SHTP channel ("inputGyroRv") without the usual report header;
// the sh2 library decodes it (angular velocity Q10 rad/s, quaternion Q14).
// Earlier history: the orientation report became the GAME rotation vector (no magnetometer)
// on 2026-12-20, because the magnetometer (next to the motors and battery cables) put the
// fused "up" 1-2.5 deg off after quick turns. Which fusion output 0x2A integrates from is set
// by FRS record GYRO_INTEGRATED_RV_CONFIG, logged at start-up.
bool BNO08x_ROS::enable_reports()
{
    const uint32_t interval_us = 1000000 / this->imu_rate_;   // Hz to us
    bool ok = true;

    // Freeze the accelerometer (and gyro) calibration (2026-12-23). With the sensor's dynamic
    // calibration on, its accel scale changed by itself: x read 13.0-13.3 m/s^2 on 12-20, ~12.4
    // on 12-21, 9.7 after a 6-position test on 12-23. BalanceDrive's kAccelScale/kGyroCorr
    // are fitted to one calibration, so a silent change bends the tilt (the 12-21 runaway).
    // Not persistent in the sensor, so this runs after every reset (start-up, recovery,
    // sensor-reported reset). Auto-save off too, so the stored calibration can't change.
    uint8_t cal = 0;
    if (sh2_getCalConfig(&cal) == SH2_OK)
    {
        const uint8_t want = cal & ~(SH2_CAL_ACCEL | SH2_CAL_GYRO);
        const int rc1 = sh2_setCalConfig(want);
        const int rc2 = sh2_setDcdAutoSave(false);
        uint8_t now = 0xFF;
        sh2_getCalConfig(&now);
        if (rc1 != SH2_OK || rc2 != SH2_OK || (now & (SH2_CAL_ACCEL | SH2_CAL_GYRO)))
        {
            RCLCPP_ERROR(this->get_logger(), "BNO085: could not freeze calibration (setCalConfig rc=%d, autosave rc=%d, now 0x%02X)",
                         rc1, rc2, now);
            ok = false;
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "BNO085: accel/gyro dynamic calibration OFF, DCD auto-save OFF (cal config 0x%02X -> 0x%02X)",
                        cal, now);
        }
    }
    else
    {
        RCLCPP_ERROR(this->get_logger(), "BNO085: could not read calibration config");
        ok = false;
    }
    if (!this->bno08x_->enable_report(SH2_GYRO_INTEGRATED_RV, interval_us))
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to enable gyro-integrated rotation vector (0x2A)");
        ok = false;
    }
    if (!this->bno08x_->enable_report(SH2_ACCELEROMETER, interval_us))
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to enable accelerometer");
        ok = false;
    }
    return ok;
}

// Same sequence as startup: close, then begin() re-opens the I2C device, sends a soft
// reset (300 ms settle) and re-opens SH2; then enable the reports again.
bool BNO08x_ROS::recover_sensor()
{
    sh2_close();
    if (!this->bno08x_->begin())
    {
        return false;
    }
    return enable_reports();
}

/**
 * @brief Callback function for sensor events
 *
 * @param cookie Pointer to the object that called the function, not used here
 * @param sensor_value The sensor value from parsing the sensor event buffer
 *
 */
void BNO08x_ROS::sensor_callback(void *cookie, sh2_SensorValue_t *sensor_value)
{
    DEBUG_LOG("Sensor Callback");
    switch (sensor_value->sensorId)
    {
    case SH2_GYRO_INTEGRATED_RV:
    {
        const auto &g = sensor_value->un.gyroIntegratedRV;
        last_data_time_ = std::chrono::steady_clock::now();   // watchdog: sensor is alive
        imu_msg_.orientation.x = g.i;
        imu_msg_.orientation.y = g.j;
        imu_msg_.orientation.z = g.k;
        imu_msg_.orientation.w = g.real;
        imu_msg_.angular_velocity.x = g.angVelX;
        imu_msg_.angular_velocity.y = g.angVelY;
        imu_msg_.angular_velocity.z = g.angVelZ;
        imu_msg_.header.frame_id = frame_id_;
        imu_msg_.header.stamp = this->get_clock()->now();
        if (imu_publisher_)
            imu_publisher_->publish(imu_msg_);
        break;
    }
    case SH2_ACCELEROMETER:
        accel_msg_.linear_acceleration.x = sensor_value->un.accelerometer.x;
        accel_msg_.linear_acceleration.y = sensor_value->un.accelerometer.y;
        accel_msg_.linear_acceleration.z = sensor_value->un.accelerometer.z;
        accel_msg_.header.frame_id = frame_id_;
        accel_msg_.header.stamp = this->get_clock()->now();
        if (accel_publisher_)
            accel_publisher_->publish(accel_msg_);
        break;
    default:
        break;
    }
}

void BNO08x_ROS::interrupt_thread_func()
{
    RCLCPP_INFO(this->get_logger(), "Interrupt thread started");

    // Timeout so we can check running_ flag and exit cleanly on shutdown
    constexpr timespec timeout = {0, 50'000'000}; // 50ms watchdog

    // No 0x2A report for this long (normally every few ms) = stalled: reset the
    // sensor and set it up again. Retried at most once a second until it answers.
    constexpr auto kStallTimeout = std::chrono::milliseconds(200);
    constexpr auto kRetryInterval = std::chrono::seconds(1);
    last_data_time_ = std::chrono::steady_clock::now();
    auto next_recovery = last_data_time_;
    bool stalled = false;

    while (running_.load())
    {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_data_time_ > kStallTimeout && now >= next_recovery)
        {
            if (!stalled)
            {
                RCLCPP_ERROR(this->get_logger(),
                             "BNO085: no data for %lld ms, resetting the sensor",
                             static_cast<long long>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                 now - last_data_time_).count()));
                stalled = true;
            }
            next_recovery = now + kRetryInterval;
            if (recover_sensor())
            {
                ++recovery_count_;
                RCLCPP_WARN(this->get_logger(),
                            "BNO085: sensor re-initialised (recovery #%d), waiting for data",
                            recovery_count_);
            }
            else
            {
                RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                      "BNO085: re-initialisation failed, retrying every second");
            }
            continue;
        }
        if (stalled && now - last_data_time_ <= kStallTimeout)
        {
            RCLCPP_WARN(this->get_logger(), "BNO085: data flowing again");
            stalled = false;
        }

        // Block here until falling edge or timeout
        int ret = gpiod_line_event_wait(int_line_, &timeout);

        if (ret < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "GPIO event wait error: %d", ret);
            break;
        }

        if (ret == 0)
        {
            // Timeout: no interrupt in 50 ms. The stall watchdog at the top of the loop
            // logs and recovers if this goes on (> 200 ms without data).
            continue;
        }

        // Service the sensor — this calls sensor_callback() synchronously
        // We're in a regular thread so ROS2 publisher calls are safe
        // Consume the edge event. libgpiod v1 keeps an unread event queued, so without
        // this read every later event_wait() returns immediately and the loop
        // busy-polls the sensor over I2C (seen 2026-11-14: ~1650 empty reads/s).
        struct gpiod_line_event event;
        if (gpiod_line_event_read(int_line_, &event) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "GPIO event read error");
            break;
        }

        // Service the sensor. INT is level-active-low: if it is still low after a
        // read, another packet is already waiting, so service again (bounded).
        for (int i = 0; i < 4; ++i)
        {
            this->bno08x_->poll();
            if (gpiod_line_get_value(int_line_) != 0)
                break;
        }

        // The sensor reset itself (brown-out, glitch, watchdog): its report configuration
        // is gone, so re-enable the reports. (The reset at startup also lands here once;
        // re-enabling then is harmless.)
        if (this->bno08x_->was_reset())
        {
            RCLCPP_WARN(this->get_logger(), "BNO085: sensor reported a reset, re-enabling reports");
            enable_reports();
        }
    }

    RCLCPP_INFO(this->get_logger(), "Interrupt thread exiting");
}
