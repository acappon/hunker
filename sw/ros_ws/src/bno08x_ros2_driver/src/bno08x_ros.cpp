#include <chrono>
#include <thread>
#include <cstdio>
#include <cstdlib>
#include <unistd.h>
#include "bno08x_ros2_driver/bno08x_ros.hpp"
#include "bno08x_ros2_driver/i2c_interface.hpp"
#include "bno08x_ros2_driver/uart_interface.hpp"

constexpr uint8_t ROTATION_VECTOR_RECEIVED = 0x01;
constexpr uint8_t ACCELEROMETER_RECEIVED = 0x02;
constexpr uint8_t GYROSCOPE_RECEIVED = 0x04;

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

    enable_reports();
}

// Orientation report: GAME rotation vector = gyro + accelerometer, no magnetometer.
// Changed 2026-12-20 from SH2_ROTATION_VECTOR: with the magnetometer (next to the motors and
// battery cables) the fused "up" was off by 1-2.5 deg for 2-3 s after every quick turn, and
// 2-4 deg while balancing (tools/imu_up_check.py); that drove the robot backwards. Yaw in
// this report drifts slowly; the robot's heading is integrated from the gyro anyway.
static constexpr sh2_SensorId_t kOrientationReport = SH2_GAME_ROTATION_VECTOR;

bool BNO08x_ROS::enable_reports()
{
    const uint32_t interval_us = 1000000 / this->imu_rate_;   // Hz to us
    bool ok = true;
    if (!this->bno08x_->enable_report(kOrientationReport, interval_us))
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to enable rotation vector sensor");
        ok = false;
    }
    if (!this->bno08x_->enable_report(SH2_ACCELEROMETER, interval_us))
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to enable accelerometer sensor");
        ok = false;
    }
    if (!this->bno08x_->enable_report(SH2_GYROSCOPE_CALIBRATED, interval_us))
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to enable gyroscope sensor");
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
    case kOrientationReport:
        this->imu_msg_.orientation.x = sensor_value->un.gameRotationVector.i;
        this->imu_msg_.orientation.y = sensor_value->un.gameRotationVector.j;
        this->imu_msg_.orientation.z = sensor_value->un.gameRotationVector.k;
        this->imu_msg_.orientation.w = sensor_value->un.gameRotationVector.real;
        imu_received_flag_ |= ROTATION_VECTOR_RECEIVED;
        break;
    case SH2_ACCELEROMETER:
        this->imu_msg_.linear_acceleration.x = sensor_value->un.accelerometer.x;
        this->imu_msg_.linear_acceleration.y = sensor_value->un.accelerometer.y;
        this->imu_msg_.linear_acceleration.z = sensor_value->un.accelerometer.z;
        imu_received_flag_ |= ACCELEROMETER_RECEIVED;
        break;
    case SH2_GYROSCOPE_CALIBRATED:
        this->imu_msg_.angular_velocity.x = sensor_value->un.gyroscope.x;
        this->imu_msg_.angular_velocity.y = sensor_value->un.gyroscope.y;
        this->imu_msg_.angular_velocity.z = sensor_value->un.gyroscope.z;
        imu_received_flag_ |= GYROSCOPE_RECEIVED;
        break;
    default:
        break;
    }

    // Publish on every rotation-vector report (the fastest, ~300 Hz), carrying the latest
    // gyro and accel values. Waiting for one of each report capped /imu at the accelerometer's
    // rate (~70 Hz). Flags are never cleared: they only gate the first publish until every
    // field has real data.
    if (sensor_value->sensorId == kOrientationReport)
    {
        last_data_time_ = std::chrono::steady_clock::now();   // watchdog: sensor is alive
    }
    if (sensor_value->sensorId == kOrientationReport &&
        imu_received_flag_ == (ROTATION_VECTOR_RECEIVED | ACCELEROMETER_RECEIVED | GYROSCOPE_RECEIVED))
    {
        this->imu_msg_.header.frame_id = this->frame_id_;
        this->imu_msg_.header.stamp = this->get_clock()->now();
        this->imu_publisher_->publish(this->imu_msg_);
    }
}

void BNO08x_ROS::interrupt_thread_func()
{
    RCLCPP_INFO(this->get_logger(), "Interrupt thread started");

    // Timeout so we can check running_ flag and exit cleanly on shutdown
    constexpr timespec timeout = {0, 50'000'000}; // 50ms watchdog

    // No rotation-vector report for this long (normally every ~3 ms) = stalled: reset the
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
