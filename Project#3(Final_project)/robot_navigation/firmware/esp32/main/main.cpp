#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <geometry_msgs/msg/twist.h>
#include <lwip/ip4_addr.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <nav_msgs/msg/odometry.h>
#include "wheel_odometry.hpp"
#include <uros_network_interfaces.h>

#include "lidar_scan.hpp"

#if !CONFIG_MICRO_ROS_ESP_NETIF_WLAN || !CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE
#error "Final Project 5 uses the micro-ROS XRCE-DDS WLAN/UDP transport"
#endif

namespace {

constexpr char TAG[] = "final_project_esp32";
constexpr int64_t CMD_TIMEOUT_US = 350000;
constexpr int64_t SENSOR_TIMEOUT_US = 400000;
constexpr float MAX_LINEAR = 0.10f;
constexpr float MAX_ANGULAR = 0.50f;
constexpr float RAD_PER_DEG = 0.01745329252f;

constexpr ledc_mode_t MOTOR_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t MOTOR_TIMER = LEDC_TIMER_0;
constexpr uart_port_t LIDAR_UART = UART_NUM_2;
constexpr int LIDAR_BAUD = 230400;

// PCB GPIOs and direction convention from the motor teleop exercise. Verify on the stand.
constexpr std::array<int, 8> MOTOR_GPIOS = {26, 25, 19, 27, 23, 12, 0, 15};
constexpr std::array<ledc_channel_t, 8> MOTOR_CHANNELS = {
    LEDC_CHANNEL_0, LEDC_CHANNEL_1, LEDC_CHANNEL_2, LEDC_CHANNEL_3,
    LEDC_CHANNEL_4, LEDC_CHANNEL_5, LEDC_CHANNEL_6, LEDC_CHANNEL_7,
};

struct Encoder {
    int pin_a;
    int pin_b;
    int sign;
    uint32_t count;
    uint8_t previous;
};

Encoder left{CONFIG_ITEM5_LEFT_ENC_A, CONFIG_ITEM5_LEFT_ENC_B, CONFIG_ITEM5_LEFT_ENC_SIGN, 0, 0};
Encoder right{CONFIG_ITEM5_RIGHT_ENC_A, CONFIG_ITEM5_RIGHT_ENC_B, CONFIG_ITEM5_RIGHT_ENC_SIGN, 0, 0};
portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;

using TickSnapshot = item5::WheelOdometry;
QueueHandle_t tick_queue = nullptr;
QueueHandle_t scan_queue = nullptr;

struct DriveState {
    bool connected = false;
    int64_t ticks_us = 0;
    int64_t scan_us = 0;
    int64_t command_us = 0;
    float linear = 0.0f;
    float angular = 0.0f;
};

DriveState drive_state;
portMUX_TYPE drive_mux = portMUX_INITIALIZER_UNLOCKED;

constexpr bool MOTORS_ENABLED =
#ifdef CONFIG_ITEM5_ENABLE_MOTORS
    CONFIG_ITEM5_MOTOR_MAX_PWM > 0;
#else
    false;
#endif

constexpr bool LIDAR_CONFIRMED =
#ifdef CONFIG_ITEM5_CONFIRM_LIDAR_PROTOCOL
    true;
#else
    false;
#endif

void set_pwm(ledc_channel_t channel, unsigned duty)
{
    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_MODE, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_MODE, channel));
}

void set_motor(ledc_channel_t in1, ledc_channel_t in2, int pwm)
{
    // Clear the opposite input before changing direction.
    if (pwm > 0) {
        set_pwm(in2, 0);
        set_pwm(in1, static_cast<unsigned>(pwm));
    } else {
        set_pwm(in1, 0);
        set_pwm(in2, static_cast<unsigned>(-pwm));
    }
}

void drive(int left_pwm, int right_pwm)
{
    set_motor(MOTOR_CHANNELS[2], MOTOR_CHANNELS[3], left_pwm);
    set_motor(MOTOR_CHANNELS[6], MOTOR_CHANNELS[7], left_pwm);
    set_motor(MOTOR_CHANNELS[0], MOTOR_CHANNELS[1], right_pwm);
    set_motor(MOTOR_CHANNELS[4], MOTOR_CHANNELS[5], right_pwm);
}

void motor_init()
{
    ledc_timer_config_t timer{};
    timer.speed_mode = MOTOR_MODE;
    timer.timer_num = MOTOR_TIMER;
    timer.duty_resolution = LEDC_TIMER_8_BIT;
    timer.freq_hz = 5000;
    timer.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    for (std::size_t i = 0; i < MOTOR_GPIOS.size(); ++i) {
        ledc_channel_config_t channel{};
        channel.gpio_num = MOTOR_GPIOS[i];
        channel.speed_mode = MOTOR_MODE;
        channel.channel = MOTOR_CHANNELS[i];
        channel.timer_sel = MOTOR_TIMER;
        channel.duty = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&channel));
    }
    drive(0, 0);
}

bool fresh(int64_t sample_us, int64_t now_us, int64_t timeout_us)
{
    return sample_us > 0 && now_us >= sample_us && now_us - sample_us <= timeout_us;
}

// 마지막으로 전송에 성공한 오도메트리과 스캔을 모두 확인한다. 명령만 새로 도착해도 센서가 오래됐으면 정지한다.
bool sensors_ready(const DriveState &state, int64_t now_us)
{
    return state.connected && fresh(state.ticks_us, now_us, SENSOR_TIMEOUT_US) &&
           fresh(state.scan_us, now_us, SENSOR_TIMEOUT_US);
}

void motor_task(void *)
{
    TickType_t wake = xTaskGetTickCount();
    while (true) {
        portENTER_CRITICAL(&drive_mux);
        const DriveState state = drive_state;
        portEXIT_CRITICAL(&drive_mux);
        const int64_t now_us = esp_timer_get_time();
        if (MOTORS_ENABLED && sensors_ready(state, now_us) &&
            fresh(state.command_us, now_us, CMD_TIMEOUT_US)) {
            // 전진 성분에서 회전 성분을 빼면 왼쪽, 더하면 오른쪽이다. 같은 비율로 제한해 두 바퀴의 상대 세기를 유지한다.
            const float left_power = state.linear - state.angular;
            const float right_power = state.linear + state.angular;
            const float scale = std::max({1.0f, std::abs(left_power), std::abs(right_power)});
            drive(std::lround(left_power * CONFIG_ITEM5_MOTOR_MAX_PWM / scale),
                  std::lround(right_power * CONFIG_ITEM5_MOTOR_MAX_PWM / scale));
        } else {
            drive(0, 0);
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    }
}

void cmd_vel_callback(const void *input)
{
    const auto &cmd = *static_cast<const geometry_msgs__msg__Twist *>(input);
    const bool valid = std::isfinite(cmd.linear.x) && std::isfinite(cmd.angular.z) &&
                       cmd.linear.y == 0.0 && cmd.linear.z == 0.0 &&
                       cmd.angular.x == 0.0 && cmd.angular.y == 0.0;
    const int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&drive_mux);
    if (valid && sensors_ready(drive_state, now_us)) {
        drive_state.linear = std::clamp(cmd.linear.x / MAX_LINEAR, -0.5, 1.0);
        drive_state.angular = std::clamp(cmd.angular.z / MAX_ANGULAR, -1.0, 1.0);
        drive_state.command_us = now_us;
    } else {
        drive_state.command_us = 0;
    }
    portEXIT_CRITICAL(&drive_mux);
}

bool gpio_available(int pin)
{
    return pin >= 0 && pin < GPIO_NUM_MAX && GPIO_IS_VALID_GPIO(pin) && (pin < 6 || pin > 11) &&
           std::find(MOTOR_GPIOS.begin(), MOTOR_GPIOS.end(), pin) == MOTOR_GPIOS.end();
}

uint8_t encoder_state(const Encoder &encoder)
{
    return (gpio_get_level(static_cast<gpio_num_t>(encoder.pin_a)) << 1) |
           gpio_get_level(static_cast<gpio_num_t>(encoder.pin_b));
}

void encoder_isr(void *argument)
{
    // x4 decoding from the encoder exercise, with independent state for each wheel.
    static constexpr int8_t transitions[] = {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0,
    };
    auto &encoder = *static_cast<Encoder *>(argument);
    portENTER_CRITICAL_ISR(&encoder_mux);
    const uint8_t state = encoder_state(encoder);
    // 이전 AB 두 비트와 현재 AB 두 비트로 전이표의 행과 열을 고른다. 두 비트가 동시에 바뀐 경우는 세지 않는다.
    encoder.count += transitions[(encoder.previous << 2) | state] * encoder.sign;
    encoder.previous = state;
    portEXIT_CRITICAL_ISR(&encoder_mux);
}

bool encoder_init()
{
    const auto pins = std::array{left.pin_a, left.pin_b, right.pin_a, right.pin_b};
    uint64_t mask = 0;
    for (int pin : pins) {
        if (!gpio_available(pin) || pin == CONFIG_ITEM5_LIDAR_RX || (mask & (1ULL << pin))) {
            ESP_LOGE(TAG, "Set distinct, verified encoder GPIOs in menuconfig");
            return false;
        }
        mask |= 1ULL << pin;
    }
    if (left.sign == 0 || right.sign == 0) {
        ESP_LOGE(TAG, "Set both encoder signs in menuconfig");
        return false;
    }
    gpio_config_t config{};
    config.pin_bit_mask = mask;
    config.mode = GPIO_MODE_INPUT;
    config.intr_type = GPIO_INTR_ANYEDGE;
    ESP_ERROR_CHECK(gpio_config(&config));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    for (Encoder *encoder : {&left, &right}) {
        encoder->previous = encoder_state(*encoder);
        ESP_ERROR_CHECK(gpio_isr_handler_add(static_cast<gpio_num_t>(encoder->pin_a), encoder_isr, encoder));
        ESP_ERROR_CHECK(gpio_isr_handler_add(static_cast<gpio_num_t>(encoder->pin_b), encoder_isr, encoder));
    }
    return true;
}

void encoder_task(void *)
{
    TickType_t wake = xTaskGetTickCount();
    TickSnapshot pose{};
    while (true) {
        portENTER_CRITICAL(&encoder_mux);
        const uint32_t l = left.count, r = right.count;
        const int64_t sample_us = esp_timer_get_time();
        portEXIT_CRITICAL(&encoder_mux);
        // Integrate each sample on the MCU, even if the network drops a publication.
        if (pose.update(l, r, sample_us, CONFIG_ITEM5_RADIUS_UM * 1e-6,
                        CONFIG_ITEM5_TRACK_UM * 1e-6, CONFIG_ITEM5_TICKS_PER_REV,
                        CONFIG_ITEM5_MAX_TICK_RATE)) {
            xQueueOverwrite(tick_queue, &pose);
        } else {
            xQueueReset(tick_queue);
            portENTER_CRITICAL(&drive_mux);
            drive_state.command_us = 0;
            drive_state.ticks_us = 0;
            portEXIT_CRITICAL(&drive_mux);
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(25));
    }
}

bool lidar_uart_init()
{
    if (!LIDAR_CONFIRMED) {
        ESP_LOGW(TAG, "LiDAR disabled until the packet format has been confirmed in menuconfig");
        return false;
    }
    if (!gpio_available(CONFIG_ITEM5_LIDAR_RX) ||
        CONFIG_ITEM5_LIDAR_MIN_MM <= 0 || CONFIG_ITEM5_LIDAR_MAX_MM <= CONFIG_ITEM5_LIDAR_MIN_MM) {
        ESP_LOGE(TAG, "Set the verified LiDAR RX GPIO and min/max ranges in menuconfig");
        return false;
    }
    uart_config_t config{};
    config.baud_rate = LIDAR_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART, 4096, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(
        LIDAR_UART, UART_PIN_NO_CHANGE, CONFIG_ITEM5_LIDAR_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    return true;
}

void lidar_task(void *)
{
    item5::ScanAssembler assembler(CONFIG_ITEM5_LIDAR_MIN_MM, CONFIG_ITEM5_LIDAR_MAX_MM);
    item5::Scan scan;
    uint8_t packet[item5::PACKET_BYTES];
    std::size_t used = 0;
    uint8_t chunk[item5::PACKET_BYTES];
    while (true) {
        const int size = uart_read_bytes(LIDAR_UART, chunk, sizeof(chunk), pdMS_TO_TICKS(30));
        if (size <= 0) {
            used = 0;
            assembler.reset();
            continue;
        }
        const int64_t chunk_end_us = esp_timer_get_time();
        for (int i = 0; i < size; ++i) {
            const uint8_t byte = chunk[i];
            if ((used == 0 && byte != 0x54) || (used == 1 && byte != 0x2c)) {
                used = 0;
                if (byte != 0x54) {
                    continue;
                }
            }
            packet[used++] = byte;
            if (used == sizeof(packet)) {
                // UART 8N1: approximate the position of the packet end within this chunk.
                const int64_t tail_us = (size - 1 - i) * 10000000LL / LIDAR_BAUD;
                if (assembler.add_packet(packet, chunk_end_us - tail_us, scan)) {
                    xQueueOverwrite(scan_queue, &scan);
                }
                used = 0;
            }
        }
    }
}

void check_cleanup(rcl_ret_t result, const char *entity)
{
    if (result != RCL_RET_OK) {
        ESP_LOGW(TAG, "micro-ROS cleanup for %s returned %d", entity, static_cast<int>(result));
    }
}

struct RosSession {
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support{};
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_publisher_t odom = rcl_get_zero_initialized_publisher();
    rcl_publisher_t scan = rcl_get_zero_initialized_publisher();
    rcl_subscription_t command = rcl_get_zero_initialized_subscription();
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    geometry_msgs__msg__Twist command_message{};
    bool support_ready = false;
    bool executor_ready = false;

    bool open(rcl_init_options_t &options)
    {
        support_ready = rclc_support_init_with_options(
            &support, 0, nullptr, &options, &allocator) == RCL_RET_OK;
        if (!support_ready) {
            return false;
        }

        rmw_qos_profile_t command_qos = rmw_qos_profile_sensor_data;
        command_qos.depth = 1;
        const bool entities_ready = rclc_node_init_default(&node, "pcb_robot", "", &support) == RCL_RET_OK &&
               rclc_publisher_init_default(
                   &odom, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
                   "/odom") == RCL_RET_OK &&
               rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&odom), 60) == RMW_RET_OK &&
               rclc_publisher_init_default(
                   &scan, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan),
                   "/scan") == RCL_RET_OK &&
               rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(&scan), 60) == RMW_RET_OK &&
               rclc_subscription_init(
                   &command, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
                   "/cmd_vel", &command_qos) == RCL_RET_OK;
        executor_ready = entities_ready &&
            rclc_executor_init(&executor, &support.context, 1, &allocator) == RCL_RET_OK;
        return executor_ready && rclc_executor_add_subscription(
                   &executor, &command, &command_message, cmd_vel_callback, ON_NEW_DATA) == RCL_RET_OK;
    }

    ~RosSession()
    {
        if (!support_ready) {
            return;
        }
        rmw_uros_set_context_entity_destroy_session_timeout(
            rcl_context_get_rmw_context(&support.context), 0);
        if (executor_ready) {
            check_cleanup(rclc_executor_fini(&executor), "executor");
        }
        if (rcl_subscription_is_valid(&command)) {
            check_cleanup(rcl_subscription_fini(&command, &node), "command subscriber");
        }
        if (rcl_publisher_is_valid(&scan)) {
            check_cleanup(rcl_publisher_fini(&scan, &node), "scan publisher");
        }
        if (rcl_publisher_is_valid(&odom)) {
            check_cleanup(rcl_publisher_fini(&odom, &node), "odom publisher");
        }
        if (rcl_node_is_valid(&node)) {
            check_cleanup(rcl_node_fini(&node), "node");
        }
        check_cleanup(rclc_support_fini(&support), "context");
    }
};

bool sync_clock(int64_t &epoch_offset_ns)
{
    if (rmw_uros_sync_session(100) != RMW_RET_OK || !rmw_uros_epoch_synchronized()) {
        return false;
    }
    epoch_offset_ns = rmw_uros_epoch_nanos() - esp_timer_get_time() * 1000;
    return true;
}

void publish_sensors(RosSession &ros, int64_t epoch_offset_ns)
{
    TickSnapshot pose;
    if (xQueueReceive(tick_queue, &pose, 0) &&
        fresh(pose.stamp, esp_timer_get_time(), SENSOR_TIMEOUT_US)) {
        nav_msgs__msg__Odometry odom{};
        char parent[] = "odom";
        char child[] = "base_footprint";
        odom.header.frame_id.data = parent;
        odom.header.frame_id.size = sizeof(parent) - 1;
        odom.header.frame_id.capacity = sizeof(parent);
        odom.child_frame_id.data = child;
        odom.child_frame_id.size = sizeof(child) - 1;
        odom.child_frame_id.capacity = sizeof(child);
        const int64_t ns = pose.stamp * 1000 + epoch_offset_ns;
        odom.header.stamp.sec = ns / 1000000000;
        odom.header.stamp.nanosec = ns % 1000000000;
        odom.pose.pose.position.x = pose.x;
        odom.pose.pose.position.y = pose.y;
        odom.pose.pose.orientation.z = std::sin(pose.yaw / 2);
        odom.pose.pose.orientation.w = std::cos(pose.yaw / 2);
        odom.twist.twist.linear.x = pose.v;
        odom.twist.twist.angular.z = pose.w;
        if (rcl_publish(&ros.odom, &odom, nullptr) == RCL_RET_OK) {
            portENTER_CRITICAL(&drive_mux);
            drive_state.ticks_us = pose.stamp;
            portEXIT_CRITICAL(&drive_mux);
        }
    }
    item5::Scan scan;
    if (!xQueueReceive(scan_queue, &scan, 0) ||
        !fresh(scan.first_ray_us, esp_timer_get_time(), SENSOR_TIMEOUT_US)) {
        return;
    }

    sensor_msgs__msg__LaserScan message{};
    char frame[] = "base_scan";
    message.header.frame_id.data = frame;
    message.header.frame_id.size = sizeof(frame) - 1;
    message.header.frame_id.capacity = sizeof(frame);
    const int64_t stamp_ns = scan.first_ray_us * 1000 + epoch_offset_ns;
    message.header.stamp.sec = stamp_ns / 1000000000;
    message.header.stamp.nanosec = stamp_ns % 1000000000;
    message.angle_min = -359.0f * RAD_PER_DEG;
    message.angle_max = 0.0f;
    message.angle_increment = RAD_PER_DEG;
    message.scan_time = scan.scan_time;
    // Angle order is the reverse of the clockwise sensor acquisition order.
    // 시계 방향으로 받은 스캔을 ROS 각도 순으로 뒤집었다. 배열에서 뒤쪽의 광선일수록 실제 측정 시각은 이르다.
    message.time_increment = -scan.scan_time / item5::SCAN_BINS;
    message.range_min = CONFIG_ITEM5_LIDAR_MIN_MM / 1000.0f;
    message.range_max = CONFIG_ITEM5_LIDAR_MAX_MM / 1000.0f;
    message.ranges.data = scan.ranges.data();
    message.ranges.size = message.ranges.capacity = scan.ranges.size();
    if (rcl_publish(&ros.scan, &message, nullptr) == RCL_RET_OK) {
        portENTER_CRITICAL(&drive_mux);
        drive_state.scan_us = scan.first_ray_us;
        portEXIT_CRITICAL(&drive_mux);
    }
}

void service_session(RosSession &ros, int64_t epoch_offset_ns)
{
    portENTER_CRITICAL(&drive_mux);
    drive_state.connected = true;
    portEXIT_CRITICAL(&drive_mux);
    int64_t last_ping_us = esp_timer_get_time();
    int64_t last_sync_us = last_ping_us;
    while (true) {
        const rcl_ret_t result = rclc_executor_spin_some(&ros.executor, RCL_MS_TO_NS(5));
        if (result != RCL_RET_OK && result != RCL_RET_TIMEOUT) {
            break;
        }
        const int64_t now_us = esp_timer_get_time();
        if (now_us - last_ping_us > 200000) {
            if (rmw_uros_ping_agent(50, 1) != RMW_RET_OK) {
                break;
            }
            last_ping_us = now_us;
        }
        if (now_us - last_sync_us > 10000000) {
            if (!sync_clock(epoch_offset_ns)) {
                break;
            }
            last_sync_us = now_us;
        }
        publish_sensors(ros, epoch_offset_ns);
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    portENTER_CRITICAL(&drive_mux);
    drive_state = {};
    portEXIT_CRITICAL(&drive_mux);
}

void micro_ros_task(void *)
{
    rcl_allocator_t allocator = rcl_get_default_allocator();
    while (true) {
        rcl_init_options_t options = rcl_get_zero_initialized_init_options();
        if (rcl_init_options_init(&options, allocator) == RCL_RET_OK) {
            rmw_init_options_t *rmw = rcl_init_options_get_rmw_init_options(&options);
            if (rcl_init_options_set_domain_id(&options, CONFIG_ITEM5_ROS_DOMAIN_ID) == RCL_RET_OK &&
                rmw_uros_options_set_udp_address(
                    CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw) == RMW_RET_OK &&
                rmw_uros_ping_agent_options(100, 1, rmw) == RMW_RET_OK) {
                RosSession session;
                int64_t epoch_offset_ns = 0;
                if (session.open(options) && sync_clock(epoch_offset_ns)) {
                    ESP_LOGI(TAG, "micro-ROS Agent connected");
                    service_session(session, epoch_offset_ns);
                }
                ESP_LOGW(TAG, "micro-ROS session unavailable; motors disabled until a fresh command");
            }
            check_cleanup(rcl_init_options_fini(&options), "init options");
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void start_task(TaskFunction_t task, const char *name, uint32_t stack, UBaseType_t priority)
{
    if (xTaskCreate(task, name, stack, nullptr, priority, nullptr) != pdPASS) {
        ESP_LOGE(TAG, "Cannot start %s", name);
        std::abort();
    }
}

}  // namespace

extern "C" void app_main()
{
    motor_init();
    start_task(motor_task, "motor", 3072, 8);
    if (!MOTORS_ENABLED) {
        ESP_LOGW(TAG, "Motor PWM limited to zero by the project configuration");
    }

    tick_queue = xQueueCreate(1, sizeof(TickSnapshot));
    scan_queue = xQueueCreate(1, sizeof(item5::Scan));
    if (tick_queue == nullptr || scan_queue == nullptr) {
        ESP_LOGE(TAG, "Cannot allocate sensor queues");
        return;
    }
    if (CONFIG_ITEM5_RADIUS_UM > 0 && CONFIG_ITEM5_TRACK_UM > 0 &&
        CONFIG_ITEM5_TICKS_PER_REV > 0 && CONFIG_ITEM5_MAX_TICK_RATE > 0 && encoder_init()) {
        start_task(encoder_task, "encoder", 4096, 5);
    } else {
        ESP_LOGW(TAG, "Odometry disabled: check encoder calibration and GPIOs");
    }
    if (lidar_uart_init()) {
        start_task(lidar_task, "lidar", 6144, 6);
    }

    ip4_addr_t address{};
    if (CONFIG_ITEM5_ROS_DOMAIN_ID < 0 || !CONFIG_ESP_WIFI_SSID[0] ||
        !ip4addr_aton(CONFIG_MICRO_ROS_AGENT_IP, &address) || ip4_addr_isany_val(address)) {
        ESP_LOGW(TAG, "Set the ROS domain, Wi-Fi and UDP Agent address in menuconfig");
        return;
    }
    if (uros_network_interface_initialize() != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi initialization failed; check settings and restart the MCU");
        return;
    }
    start_task(micro_ros_task, "micro_ros", 12288, 5);
}
