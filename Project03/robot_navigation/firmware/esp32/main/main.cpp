#include <unistd.h>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_system.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "nvs.h"
#include "nvs_flash.h"

// micro-ROS 전송 방식: Wi-Fi(UDP) 또는 USB 시리얼(UART0). sdkconfig의 network interface 선택을 따른다
#if defined(CONFIG_MICRO_ROS_ESP_UART_TRANSPORT)
#define USE_SERIAL_TRANSPORT 1
#include <rmw_microros/custom_transport.h>
#else
#define USE_SERIAL_TRANSPORT 0
#include <uros_network_interfaces.h>
#endif

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <std_msgs/msg/string.h>

#include <rmw_microros/rmw_microros.h>

#include "calib.h"


/*
 * PCB 로봇 최종 펌웨어
 *
 * FreeRTOS task 3개로 나눈다.
 *
 *   control_task   (우선순위 7, core 1, 50 Hz 고정 주기)
 *     - 네 바퀴 encoder count로 odometry(x, y, theta, v, w)를 적분
 *     - cmd_vel 목표를 좌우 바퀴 속도로 바꾸고, 측정 속도로 PWM을 보정
 *
 *   lidar_task     (우선순위 6, core 1, UART 수신 대기)
 *     - LiDAR packet을 읽어 한 바퀴(360도) 거리 배열을 완성
 *
 *   micro_ros_task (우선순위 5, Kconfig 기본값)
 *     - rcl/rclc 호출은 이 task에서만 한다 (rclc는 여러 task에서 동시에 부르면 안전하지 않음)
 *     - /scan, /odom publish, /cmd_vel subscribe
 *
 *   console_task   (우선순위 2, USB 시리얼 수신 대기)
 *     - idf.py monitor에서 입력한 보정 명령(calib.h)을 받아 다시 빌드하지 않고 값을 바꿈
 *     - save로 NVS에 저장하면 재부팅 뒤에도 유지
 *
 * task 사이의 데이터는 FreeRTOS mutex로 보호한 공유 변수로 주고받는다.
 * encoder ISR과 control_task 사이는 spinlock(portMUX) critical section으로 보호한다.
 */


namespace
{

// ===================================================================
// GPIO (수업가이드 G. PCB–ESP32 GPIO 구성)
// ===================================================================

// Motor
#define FR_IN1 26
#define FR_IN2 25
#define FL_IN1 19
#define FL_IN2 27
#define RR_IN1 23
#define RR_IN2 12
#define RL_IN1 0
#define RL_IN2 15

// Encoder
#define FR_ENC_A 35
#define FR_ENC_B 34
#define FL_ENC_A 4
#define FL_ENC_B 14
#define RR_ENC_A 33
#define RR_ENC_B 32
#define RL_ENC_A 18
#define RL_ENC_B 13

// LiDAR
#define LIDAR_RX 16


constexpr char TAG[] = "pcb_robot";
constexpr size_t ROS_DOMAIN_ID = 8;


// ===================================================================
// 로봇 치수 (수업가이드 H. PCB 로봇 Dimensions, URDF와 같은 값)
// ===================================================================

constexpr float WHEEL_RADIUS = 0.0325f;   // 바퀴 반지름 R = 3.25 cm
constexpr float TRACK_WIDTH = 0.145f;     // 좌우 바퀴 간격 L = 14.5 cm

// 4륜 skid-steer는 회전할 때 바퀴가 옆으로 미끄러져
// 실제 회전량이 (dR - dL) / L보다 작다.
// 제자리 360도 회전 시험으로 보정한다: calib.yaw_scale (calib.h, 시리얼 명령 yaw)

// encoder 해상도: 바퀴 한 바퀴당 2083 pulse, 4X 디코딩이면 4배
constexpr int PULSE_PER_REV = 2083;
constexpr int COUNT_PER_REV = PULSE_PER_REV * 4;
constexpr float METERS_PER_COUNT =
    2.0f * static_cast<float>(M_PI) * WHEEL_RADIUS / static_cast<float>(COUNT_PER_REV);


// ===================================================================
// 모터 제어
// ===================================================================

constexpr int CONTROL_PERIOD_MS = 20;                 // 50 Hz
constexpr float CONTROL_DT = CONTROL_PERIOD_MS / 1000.0f;

constexpr float MAX_WHEEL_SPEED = 0.30f;              // m/s, 이보다 큰 목표는 자름
constexpr int MOTOR_MAX_PWM = 180;                    // 8 bit PWM 상한 (강사 teleop 코드와 같은 값)

// feedforward: 강사 teleop 코드는 0.30 m/s를 PWM 180으로 보냄 -> 1 m/s당 600
constexpr float FF_PWM_PER_MPS = MOTOR_MAX_PWM / MAX_WHEEL_SPEED;

// 정지 마찰을 넘기 위한 최소 PWM과 속도 PI 게인은 calib.h의 Calib에 있고
// 시리얼 명령 deadband, kp, ki로 바닥에서 시험하며 조정한다.

// 측정 속도로 PWM을 보정할지 (false면 feedforward만 사용)
constexpr bool USE_SPEED_FEEDBACK = true;
constexpr float SPEED_I_LIMIT = 0.10f;

// cmd_vel이 끊기면 정지
constexpr int64_t CMD_TIMEOUT_US = 500000;

constexpr ledc_mode_t MOTOR_LEDC_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t MOTOR_LEDC_TIMER = LEDC_TIMER_0;
constexpr ledc_timer_bit_t MOTOR_PWM_RESOLUTION = LEDC_TIMER_8_BIT;
constexpr uint32_t MOTOR_PWM_FREQUENCY = 5000;

constexpr ledc_channel_t FR_IN1_CH = LEDC_CHANNEL_0;
constexpr ledc_channel_t FR_IN2_CH = LEDC_CHANNEL_1;
constexpr ledc_channel_t FL_IN1_CH = LEDC_CHANNEL_2;
constexpr ledc_channel_t FL_IN2_CH = LEDC_CHANNEL_3;
constexpr ledc_channel_t RR_IN1_CH = LEDC_CHANNEL_4;
constexpr ledc_channel_t RR_IN2_CH = LEDC_CHANNEL_5;
constexpr ledc_channel_t RL_IN1_CH = LEDC_CHANNEL_6;
constexpr ledc_channel_t RL_IN2_CH = LEDC_CHANNEL_7;


// ===================================================================
// LiDAR
// ===================================================================

constexpr uart_port_t LIDAR_UART = UART_NUM_2;
constexpr int LIDAR_BAUD = 230400;

constexpr int SCAN_SIZE = 360;               // 1도 간격

// LiDAR 장착 방향: 기본은 LiDAR 각도 180도가 로봇 앞쪽, 각도는 시계 방향으로 증가
// (강사 lidar_check 코드: Front 180, Right 270, Back 0, Left 90)
// 실제 장착이 다르면 시리얼 명령 front로 바꾼다 (calib.lidar_front_deg)

constexpr float SCAN_RANGE_MIN = 0.02f;      // m
constexpr float SCAN_RANGE_MAX = 12.0f;      // m


// ===================================================================
// task 설정
// ===================================================================

constexpr int CONTROL_TASK_PRIO = 7;
constexpr int LIDAR_TASK_PRIO = 6;
constexpr int CONSOLE_TASK_PRIO = 2;
constexpr uint32_t CONSOLE_TASK_STACK = 4096;
constexpr uint32_t CONTROL_TASK_STACK = 6144;   // float printf 로그를 쓰므로 여유를 둠
constexpr uint32_t LIDAR_TASK_STACK = 4096;
constexpr BaseType_t SENSOR_CORE = 1;        // Wi-Fi는 core 0에서 돌므로 센서·제어는 core 1

constexpr unsigned int ODOM_PUBLISH_MS = 50; // 20 Hz
constexpr int64_t TIME_SYNC_PERIOD_US = 10 * 1000000LL;


/**
 * @brief rcl/rclc 함수의 반환값을 검사하는 치명적 오류 처리 매크로.
 *
 * 실패하면 어느 줄에서 실패했는지 로그를 남기고 3초 뒤 재부팅한다.
 * Wi-Fi나 Agent가 늦게 준비돼도 리셋 버튼 없이 다시 접속을 시도한다.
 */
#define RCCHECK(fn)                                                       \
    do {                                                                  \
        rcl_ret_t rc = (fn);                                              \
        if (rc != RCL_RET_OK) {                                           \
            ESP_LOGE(TAG, "rcl error %d at line %d, restart in 3s",       \
                     (int)rc, __LINE__);                                  \
            vTaskDelay(pdMS_TO_TICKS(3000));                              \
            esp_restart();                                                \
        }                                                                 \
    } while (0)


/**
 * @brief rcl/rclc 함수의 반환값을 무시하는 비치명적 오류 처리 매크로.
 *
 * publish처럼 일시적으로 실패해도 계속 실행해야 하는 함수에 사용한다.
 * 실패 횟수는 failure_counter에 더해 주기적으로 로그로 확인한다.
 */
#define RCSOFTCHECK(fn, failure_counter)                                  \
    do {                                                                  \
        rcl_ret_t rc = (fn);                                              \
        if (rc != RCL_RET_OK) {                                           \
            ++(failure_counter);                                          \
        }                                                                 \
    } while (0)


// ===================================================================
// 순수 계산 함수 (하드웨어와 무관, PC에서 단위 시험 가능)
// ===================================================================
// --- math begin ---

/**
 * @brief 각도를 -pi ~ pi 범위로 정규화한다.
 */
inline float normalize_angle(float angle)
{
    while (angle > static_cast<float>(M_PI)) {
        angle -= 2.0f * static_cast<float>(M_PI);
    }
    while (angle < -static_cast<float>(M_PI)) {
        angle += 2.0f * static_cast<float>(M_PI);
    }
    return angle;
}


/**
 * @brief ROS LaserScan 인덱스(앞 0도, 반시계 방향)를 LiDAR 각도(시계 방향)로 바꾼다.
 *
 * ROS 각도 i도 방향 = LiDAR 각도 (FRONT - i)도
 * 예: 왼쪽(ROS 90) -> LiDAR 90, 오른쪽(ROS 270 = -90) -> LiDAR 270
 */
inline int ros_index_to_lidar_degree(int ros_index, int lidar_front_deg)
{
    int degree = (lidar_front_deg - ros_index) % 360;
    if (degree < 0) {
        degree += 360;
    }
    return degree;
}


/**
 * @brief 4X 쿼드러처 디코딩 표.
 *
 * (이전 상태 << 2) | 현재 상태 를 인덱스로 쓰며, 상태는 (A << 1) | B 이다.
 * 정방향 순서 0 -> 2 -> 3 -> 1 -> 0 은 +1, 역방향은 -1, 변화 없음·건너뜀은 0.
 */
constexpr int8_t QUADRATURE_TABLE[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0
};


/**
 * @brief 2D 로봇 자세.
 */
struct Pose2D {
    float x;
    float y;
    float theta;
};


/**
 * @brief 좌우 바퀴 이동 거리로 차동 구동 odometry를 한 단계 적분한다.
 *
 * 로봇 중심 이동 거리 d = (dL + dR) / 2
 * 회전량           dθ = (dR - dL) / (L * yaw_scale)
 * 이동 중간 방향(θ + dθ/2)으로 d만큼 움직였다고 보고 x, y를 갱신한다 (호 근사).
 *
 * @return 이번 주기의 (d, dθ)를 out_distance, out_dtheta에 돌려준다.
 */
inline void integrate_odometry(
    Pose2D &pose,
    float left_distance,
    float right_distance,
    float track_width,
    float yaw_scale,
    float &out_distance,
    float &out_dtheta)
{
    float distance = 0.5f * (left_distance + right_distance);
    float dtheta = (right_distance - left_distance) / (track_width * yaw_scale);

    float heading = pose.theta + 0.5f * dtheta;
    pose.x += distance * std::cos(heading);
    pose.y += distance * std::sin(heading);
    pose.theta = normalize_angle(pose.theta + dtheta);

    out_distance = distance;
    out_dtheta = dtheta;
}


/**
 * @brief 로봇 선속도·각속도를 좌우 바퀴 속도로 바꾼다.
 *
 * vL = v - w * L / 2,  vR = v + w * L / 2
 * 한쪽이 max_wheel_speed를 넘으면 두 바퀴를 같은 비율로 줄여 회전 반경을 유지한다.
 */
inline void twist_to_wheel_speeds(
    float linear,
    float angular,
    float track_width,
    float max_wheel_speed,
    float &left,
    float &right)
{
    left = linear - angular * track_width * 0.5f;
    right = linear + angular * track_width * 0.5f;

    float largest = std::fmax(std::fabs(left), std::fabs(right));
    if (largest > max_wheel_speed) {
        float scale = max_wheel_speed / largest;
        left *= scale;
        right *= scale;
    }
}

// --- math end ---


// ===================================================================
// Encoder
// ===================================================================

/**
 * @brief 바퀴 하나의 encoder 상태.
 *
 * 방향 부호는 calib.wheel_sign에 있다. 좌우 모터가 거울처럼 달려 있어
 * 한쪽은 -1일 수 있으므로 손으로 로봇을 앞으로 밀어 보고 시리얼 명령 sign으로 정한다.
 */
struct Wheel {
    gpio_num_t pin_a;
    gpio_num_t pin_b;
    volatile int32_t count;
    volatile uint8_t previous_state;
};

enum WheelIndex { FL = 0, RL = 1, FR = 2, RR = 3, WHEEL_COUNT = 4 };

Wheel wheels[WHEEL_COUNT] = {
    {static_cast<gpio_num_t>(FL_ENC_A), static_cast<gpio_num_t>(FL_ENC_B), 0, 0},
    {static_cast<gpio_num_t>(RL_ENC_A), static_cast<gpio_num_t>(RL_ENC_B), 0, 0},
    {static_cast<gpio_num_t>(FR_ENC_A), static_cast<gpio_num_t>(FR_ENC_B), 0, 0},
    {static_cast<gpio_num_t>(RR_ENC_A), static_cast<gpio_num_t>(RR_ENC_B), 0, 0},
};

// ISR과 control_task가 count를 함께 쓰므로 spinlock으로 보호
portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;


/**
 * @brief encoder A 또는 B 핀의 상승·하강 edge마다 호출되는 ISR.
 *
 * 인자로 받은 바퀴의 현재 A/B 상태와 이전 상태로 표를 조회해
 * count를 +1, -1 또는 0만큼 바꾼다 (4X 디코딩).
 */
void IRAM_ATTR encoder_isr(void *argument)
{
    Wheel *wheel = static_cast<Wheel *>(argument);

    uint8_t current_state = static_cast<uint8_t>(
        (gpio_get_level(wheel->pin_a) << 1) | gpio_get_level(wheel->pin_b));

    uint8_t transition = static_cast<uint8_t>(
        (wheel->previous_state << 2) | current_state);

    portENTER_CRITICAL_ISR(&encoder_mux);
    wheel->count += QUADRATURE_TABLE[transition];
    wheel->previous_state = current_state;
    portEXIT_CRITICAL_ISR(&encoder_mux);
}


/**
 * @brief 네 바퀴 encoder 핀을 입력으로 설정하고 ISR을 등록한다.
 */
void encoder_init()
{
    gpio_config_t config = {};
    config.pin_bit_mask = 0;
    for (const Wheel &wheel : wheels) {
        config.pin_bit_mask |= (1ULL << wheel.pin_a) | (1ULL << wheel.pin_b);
    }
    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;     // GPIO 34, 35는 내부 pull-up이 없음
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_ANYEDGE;
    ESP_ERROR_CHECK(gpio_config(&config));

    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    for (Wheel &wheel : wheels) {
        wheel.previous_state = static_cast<uint8_t>(
            (gpio_get_level(wheel.pin_a) << 1) | gpio_get_level(wheel.pin_b));

        ESP_ERROR_CHECK(gpio_isr_handler_add(wheel.pin_a, encoder_isr, &wheel));
        ESP_ERROR_CHECK(gpio_isr_handler_add(wheel.pin_b, encoder_isr, &wheel));
    }
}


/**
 * @brief 네 바퀴 count를 한 번에 복사한다 (ISR과 겹치지 않게 critical section).
 */
void read_encoder_counts(int32_t counts[WHEEL_COUNT])
{
    portENTER_CRITICAL(&encoder_mux);
    for (int i = 0; i < WHEEL_COUNT; i++) {
        counts[i] = wheels[i].count;
    }
    portEXIT_CRITICAL(&encoder_mux);
}


// ===================================================================
// Motor (강사 motor_teleop 코드와 같은 LEDC 구성)
// ===================================================================

void set_pwm(ledc_channel_t channel, uint32_t duty)
{
    if (duty > 255) {
        duty = 255;
    }
    ESP_ERROR_CHECK(ledc_set_duty(MOTOR_LEDC_MODE, channel, duty));
    ESP_ERROR_CHECK(ledc_update_duty(MOTOR_LEDC_MODE, channel));
}


/**
 * @brief 모터 하나를 speed(-255 ~ 255)로 돌린다. 양수면 IN1, 음수면 IN2에 PWM.
 */
void set_motor(ledc_channel_t in1, ledc_channel_t in2, int speed)
{
    set_pwm(in1, 0);
    set_pwm(in2, 0);

    if (speed > 0) {
        set_pwm(in1, static_cast<uint32_t>(speed));
    }
    else if (speed < 0) {
        set_pwm(in2, static_cast<uint32_t>(-speed));
    }
}


/**
 * @brief 왼쪽 두 바퀴와 오른쪽 두 바퀴를 각각 같은 PWM으로 구동한다 (skid-steer).
 */
void drive(int left_pwm, int right_pwm)
{
    set_motor(FL_IN1_CH, FL_IN2_CH, left_pwm);
    set_motor(RL_IN1_CH, RL_IN2_CH, left_pwm);
    set_motor(FR_IN1_CH, FR_IN2_CH, right_pwm);
    set_motor(RR_IN1_CH, RR_IN2_CH, right_pwm);
}


void motor_init()
{
    ledc_timer_config_t timer_config = {};
    timer_config.speed_mode = MOTOR_LEDC_MODE;
    timer_config.timer_num = MOTOR_LEDC_TIMER;
    timer_config.duty_resolution = MOTOR_PWM_RESOLUTION;
    timer_config.freq_hz = MOTOR_PWM_FREQUENCY;
    timer_config.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&timer_config));

    struct MotorChannel {
        int gpio;
        ledc_channel_t channel;
    };

    const MotorChannel motor_channels[] = {
        {FR_IN1, FR_IN1_CH},
        {FR_IN2, FR_IN2_CH},
        {FL_IN1, FL_IN1_CH},
        {FL_IN2, FL_IN2_CH},
        {RR_IN1, RR_IN1_CH},
        {RR_IN2, RR_IN2_CH},
        {RL_IN1, RL_IN1_CH},
        {RL_IN2, RL_IN2_CH}
    };

    for (const auto &motor : motor_channels) {
        ledc_channel_config_t config = {};
        config.gpio_num = motor.gpio;
        config.speed_mode = MOTOR_LEDC_MODE;
        config.channel = motor.channel;
        config.intr_type = LEDC_INTR_DISABLE;
        config.timer_sel = MOTOR_LEDC_TIMER;
        config.duty = 0;
        config.hpoint = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&config));
    }

    drive(0, 0);
}


// ===================================================================
// task 사이 공유 데이터
// ===================================================================

/**
 * @brief control_task가 쓰고 micro_ros_task가 읽는 odometry.
 */
struct OdomState {
    Pose2D pose;
    float linear;    // m/s
    float angular;   // rad/s
};

/**
 * @brief micro_ros_task(cmd_vel callback)가 쓰고 control_task가 읽는 속도 명령.
 */
struct CommandState {
    float linear;
    float angular;
    int64_t stamp_us;
};

OdomState odom_state = {};
CommandState command_state = {};

// lidar_task가 쓰고 micro_ros_task가 읽는 한 바퀴 거리(mm), LiDAR 각도 기준
uint16_t latest_scan_mm[SCAN_SIZE] = {0};
float latest_scan_time = 0.1f;   // 한 바퀴 걸린 시간(s)
bool scan_ready = false;

SemaphoreHandle_t odom_mutex;
SemaphoreHandle_t command_mutex;
SemaphoreHandle_t scan_mutex;


// ===================================================================
// 보정값 (calib.h): console_task가 쓰고 control_task·micro_ros_task가 읽음
// ===================================================================

Calib calib = CALIB_DEFAULT;
portMUX_TYPE calib_mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool pose_reset_request = false;

constexpr char CALIB_NVS_NAMESPACE[] = "calib";
constexpr char CALIB_NVS_KEY[] = "v1";


Calib calib_snapshot()
{
    portENTER_CRITICAL(&calib_mux);
    Calib copy = calib;
    portEXIT_CRITICAL(&calib_mux);
    return copy;
}


void calib_store(const Calib &value)
{
    portENTER_CRITICAL(&calib_mux);
    calib = value;
    portEXIT_CRITICAL(&calib_mux);
}


/**
 * @brief NVS에 저장한 보정값을 읽는다. 없거나 크기가 다르면 기본값을 쓴다.
 */
void calib_load()
{
    nvs_handle_t handle;
    Calib stored = CALIB_DEFAULT;
    size_t size = sizeof(stored);
    bool loaded = false;
    if (nvs_open(CALIB_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        loaded = nvs_get_blob(handle, CALIB_NVS_KEY, &stored, &size) == ESP_OK && size == sizeof(stored);
        nvs_close(handle);
    }
    calib_store(loaded ? stored : CALIB_DEFAULT);

    char text[200];
    format_calib(calib_snapshot(), text, sizeof(text));
    ESP_LOGI(TAG, "calib %s: %s", loaded ? "loaded" : "default", text);
}


esp_err_t calib_save(const Calib &value, bool erase)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(CALIB_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = erase ? nvs_erase_key(handle, CALIB_NVS_KEY) : nvs_set_blob(handle, CALIB_NVS_KEY, &value, sizeof(value));
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        err = ESP_OK;
    }
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}


// ===================================================================
// control_task
// ===================================================================

/**
 * @brief 한쪽 바퀴의 PWM을 계산한다 (feedforward + PI).
 *
 * @param target   목표 바퀴 속도(m/s)
 * @param measured encoder로 측정한 바퀴 속도(m/s)
 * @param integral 누적 오차(호출 사이에 유지)
 */
int wheel_pwm(float target, float measured, float &integral, const Calib &cal)
{
    if (std::fabs(target) < 0.005f) {
        integral = 0.0f;
        return 0;
    }

    float pwm = target * FF_PWM_PER_MPS;
    pwm += (target > 0.0f ? 1.0f : -1.0f) * static_cast<float>(cal.pwm_deadband);

    if (USE_SPEED_FEEDBACK) {
        float error = target - measured;
        integral += error * CONTROL_DT;
        integral = std::fmax(-SPEED_I_LIMIT, std::fmin(SPEED_I_LIMIT, integral));
        pwm += cal.speed_kp * error + cal.speed_ki * integral;
    }

    // 목표와 반대 방향으로는 돌리지 않음 (감속은 PWM을 줄여서)
    if (target > 0.0f) {
        pwm = std::fmax(0.0f, std::fmin(static_cast<float>(MOTOR_MAX_PWM), pwm));
    }
    else {
        pwm = std::fmin(0.0f, std::fmax(-static_cast<float>(MOTOR_MAX_PWM), pwm));
    }

    return static_cast<int>(pwm);
}


/**
 * @brief 50 Hz 고정 주기로 odometry를 계산하고 모터를 제어하는 FreeRTOS task.
 *
 * vTaskDelayUntil로 깨어나는 시각을 고정하므로
 * 계산에 걸린 시간과 상관없이 20 ms마다 실행된다.
 */
// control_task가 1초마다 만드는 상태 한 줄. 보정 명령 status로 돌려준다 (시리얼 모드에는 로그가 없음)
char status_line[256] = "status not ready";
portMUX_TYPE status_mux = portMUX_INITIALIZER_UNLOCKED;

void status_copy(char *out, size_t n)
{
    taskENTER_CRITICAL(&status_mux);
    strncpy(out, status_line, n - 1);
    taskEXIT_CRITICAL(&status_mux);
    out[n - 1] = '\0';
}


void control_task(void *argument)
{
    (void)argument;

    int32_t previous_counts[WHEEL_COUNT];
    int32_t counts[WHEEL_COUNT];
    read_encoder_counts(previous_counts);

    Pose2D pose = {0.0f, 0.0f, 0.0f};
    float left_integral = 0.0f;
    float right_integral = 0.0f;

    int64_t last_log_us = esp_timer_get_time();

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(CONTROL_PERIOD_MS);

    // 보정용 누적값: 제자리 회전한 총 각도, 앞으로 간 총 거리 (시리얼 명령 zero로 0)
    float total_turn = 0.0f;
    float total_distance = 0.0f;

    while (true) {
        vTaskDelayUntil(&last_wake, period);

        const Calib cal = calib_snapshot();
        if (pose_reset_request) {
            pose_reset_request = false;
            pose = {0.0f, 0.0f, 0.0f};
            total_turn = 0.0f;
            total_distance = 0.0f;
        }

        // 1) encoder -> 바퀴별 이동 거리
        read_encoder_counts(counts);

        float distance[WHEEL_COUNT];
        for (int i = 0; i < WHEEL_COUNT; i++) {
            int32_t delta = counts[i] - previous_counts[i];
            previous_counts[i] = counts[i];
            distance[i] = static_cast<float>(cal.wheel_sign[i] * delta) * METERS_PER_COUNT;
        }

        // 같은 쪽 앞·뒤 바퀴 평균을 그쪽 바퀴 이동 거리로 사용
        float left_distance = 0.5f * (distance[FL] + distance[RL]);
        float right_distance = 0.5f * (distance[FR] + distance[RR]);

        // 2) odometry 적분
        float step_distance;
        float step_dtheta;
        integrate_odometry(
            pose, left_distance, right_distance,
            TRACK_WIDTH, cal.yaw_scale, step_distance, step_dtheta);
        total_turn += step_dtheta;
        total_distance += step_distance;

        float measured_left = left_distance / CONTROL_DT;
        float measured_right = right_distance / CONTROL_DT;

        if (xSemaphoreTake(odom_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            odom_state.pose = pose;
            odom_state.linear = step_distance / CONTROL_DT;
            odom_state.angular = step_dtheta / CONTROL_DT;
            xSemaphoreGive(odom_mutex);
        }

        // 3) 최신 cmd_vel 읽기 (끊겼으면 정지)
        float command_linear = 0.0f;
        float command_angular = 0.0f;
        if (xSemaphoreTake(command_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
            if (esp_timer_get_time() - command_state.stamp_us < CMD_TIMEOUT_US) {
                command_linear = command_state.linear;
                command_angular = command_state.angular;
            }
            xSemaphoreGive(command_mutex);
        }

        // 4) 목표 바퀴 속도 -> PWM
        float target_left;
        float target_right;
        twist_to_wheel_speeds(
            command_linear, command_angular,
            TRACK_WIDTH * cal.yaw_scale, MAX_WHEEL_SPEED,
            target_left, target_right);

        int left_pwm = wheel_pwm(target_left, measured_left, left_integral, cal);
        int right_pwm = wheel_pwm(target_right, measured_right, right_integral, cal);
        drive(cal.motor_sign[0] * left_pwm, cal.motor_sign[1] * right_pwm);

        // 1초마다 상태 로그 (보정용: count 부호, 목표·측정 속도)
        int64_t now = esp_timer_get_time();
        if (now - last_log_us > 1000000) {
            last_log_us = now;
            char line[sizeof(status_line)];
            snprintf(line, sizeof(line),
                "count FL=%ld RL=%ld FR=%ld RR=%ld | pose x=%.3f y=%.3f th=%.2f | "
                "turn=%.1fdeg dist=%.3fm | "
                "target L=%.2f R=%.2f measured L=%.2f R=%.2f pwm L=%d R=%d",
                (long)counts[FL], (long)counts[RL], (long)counts[FR], (long)counts[RR],
                pose.x, pose.y, pose.theta,
                total_turn * 180.0f / static_cast<float>(M_PI), total_distance,
                target_left, target_right, measured_left, measured_right,
                left_pwm, right_pwm);
            taskENTER_CRITICAL(&status_mux);
            memcpy(status_line, line, sizeof(status_line));
            taskEXIT_CRITICAL(&status_mux);
            ESP_LOGI(TAG, "%s", line);
        }
    }
}


// ===================================================================
// lidar_task (강사 lidar_check 코드의 packet 처리)
// ===================================================================

uint8_t packet[47];
uint16_t working_scan_mm[SCAN_SIZE] = {0};
float previous_angle = -1.0f;
int64_t rotation_start_us = 0;


uint16_t read_uint16(uint8_t low, uint8_t high)
{
    return static_cast<uint16_t>(low | (static_cast<uint16_t>(high) << 8));
}


void lidar_uart_init()
{
    uart_config_t config = {};
    config.baud_rate = LIDAR_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_driver_install(LIDAR_UART, 2048, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(LIDAR_UART, &config));
    ESP_ERROR_CHECK(uart_set_pin(
        LIDAR_UART, UART_PIN_NO_CHANGE, LIDAR_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}


bool read_exact(uint8_t *buffer, size_t length)
{
    size_t received = 0;
    while (received < length) {
        int count = uart_read_bytes(
            LIDAR_UART, buffer + received, length - received, pdMS_TO_TICKS(20));
        if (count <= 0) {
            return false;
        }
        received += static_cast<size_t>(count);
    }
    return true;
}


/**
 * @brief header 0x54, 0x2C를 찾아 47바이트 packet 하나를 읽는다.
 */
bool read_lidar_packet()
{
    uint8_t value;
    while (true) {
        if (uart_read_bytes(LIDAR_UART, &value, 1, pdMS_TO_TICKS(20)) != 1) {
            return false;
        }
        if (value != 0x54) {
            continue;
        }

        uint8_t second;
        if (!read_exact(&second, 1)) {
            return false;
        }
        if (second != 0x2C) {
            continue;
        }

        packet[0] = 0x54;
        packet[1] = 0x2C;
        return read_exact(&packet[2], 45);
    }
}


/**
 * @brief 한 바퀴가 끝나면 working 배열을 공유 배열로 넘기고 working을 비운다.
 *
 * 비워 두지 않으면 이번 바퀴에 값이 안 들어온 각도에 지난 바퀴 값이 남는다.
 */
void finish_rotation()
{
    int64_t now = esp_timer_get_time();
    float rotation_time = (now - rotation_start_us) / 1000000.0f;
    rotation_start_us = now;

    if (xSemaphoreTake(scan_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        std::memcpy(latest_scan_mm, working_scan_mm, sizeof(latest_scan_mm));
        if (rotation_time > 0.02f && rotation_time < 1.0f) {
            latest_scan_time = rotation_time;
        }
        scan_ready = true;
        xSemaphoreGive(scan_mutex);
    }

    std::memset(working_scan_mm, 0, sizeof(working_scan_mm));
}


/**
 * @brief packet의 12개 측정점을 각도별로 working 배열에 저장한다.
 *
 * 360도에서 0도로 넘어가는 순간을 한 바퀴 완료로 본다.
 */
void process_packet()
{
    float start_angle = read_uint16(packet[4], packet[5]) / 100.0f;
    float end_angle = read_uint16(packet[42], packet[43]) / 100.0f;
    if (end_angle < start_angle) {
        end_angle += 360.0f;
    }
    float angle_step = (end_angle - start_angle) / 11.0f;

    for (int i = 0; i < 12; i++) {
        int index = 6 + i * 3;
        uint16_t distance = read_uint16(packet[index], packet[index + 1]);

        float angle = start_angle + angle_step * i;
        if (angle >= 360.0f) {
            angle -= 360.0f;
        }

        if (previous_angle > 300.0f && angle < 60.0f) {
            finish_rotation();
        }
        previous_angle = angle;

        int degree = static_cast<int>(angle + 0.5f);
        if (degree >= 360) {
            degree = 0;
        }

        if (distance > 0) {
            working_scan_mm[degree] = distance;
        }
    }
}


/**
 * @brief LiDAR UART를 계속 읽어 한 바퀴 거리 배열을 만드는 FreeRTOS task.
 *
 * uart_read_bytes가 데이터를 기다리는 동안 task는 Blocked 상태라
 * CPU를 다른 task에 넘긴다.
 */
void lidar_task(void *argument)
{
    (void)argument;
    rotation_start_us = esp_timer_get_time();

    while (true) {
        if (!read_lidar_packet()) {
            continue;
        }
        process_packet();
    }
}


// ===================================================================
// micro_ros_task
// ===================================================================

rcl_publisher_t scan_publisher;
rcl_publisher_t odom_publisher;
rcl_subscription_t cmd_vel_subscriber;
// 보정 명령: /calib로 받아 /calib_reply로 답함 (시리얼 모드에서는 USB 콘솔 대신 이 길만 있음)
rcl_subscription_t calib_subscriber;
rcl_publisher_t calib_reply_publisher;
bool calib_reply_ready = false;
std_msgs__msg__String calib_message;
std_msgs__msg__String calib_reply_message;
char calib_buffer[96];
char calib_reply_buffer[300];

sensor_msgs__msg__LaserScan scan_message;
nav_msgs__msg__Odometry odom_message;
geometry_msgs__msg__Twist cmd_vel_message;

// message 안의 문자열·배열은 micro-ROS가 동적 할당하지 않으므로 정적 메모리를 직접 연결
char scan_frame_id[] = "base_scan";
char odom_frame_id[] = "odom";
char odom_child_frame_id[] = "base_footprint";
float scan_ranges[SCAN_SIZE];

int scan_publish_failures = 0;
int odom_publish_failures = 0;


/**
 * @brief Agent와 맞춘 시각을 message header에 넣는다.
 *
 * MCU에는 PC 시각이 없으므로 rmw_uros_sync_session으로 Agent와 시계를 맞춘 뒤
 * rmw_uros_epoch_nanos()를 쓴다. 맞추지 않으면 Nav2·SLAM이 TF 시각 불일치로 scan을 버린다.
 */
void set_stamp(builtin_interfaces__msg__Time &stamp, int64_t offset_ns = 0)
{
    int64_t now_ns = rmw_uros_epoch_nanos() - offset_ns;
    stamp.sec = static_cast<int32_t>(now_ns / 1000000000LL);
    stamp.nanosec = static_cast<uint32_t>(now_ns % 1000000000LL);
}


void set_string(rosidl_runtime_c__String &target, char *text)
{
    target.data = text;
    target.size = std::strlen(text);
    target.capacity = target.size + 1;
}


/**
 * @brief 한 번만 정하면 되는 LaserScan·Odometry 필드를 채운다.
 */
void init_messages()
{
    // LaserScan: 0도(로봇 앞)부터 반시계 방향으로 1도 간격 360개
    set_string(scan_message.header.frame_id, scan_frame_id);
    scan_message.angle_min = 0.0f;
    scan_message.angle_increment = 2.0f * static_cast<float>(M_PI) / SCAN_SIZE;
    scan_message.angle_max = scan_message.angle_increment * (SCAN_SIZE - 1);
    scan_message.range_min = SCAN_RANGE_MIN;
    scan_message.range_max = SCAN_RANGE_MAX;
    scan_message.ranges.data = scan_ranges;
    scan_message.ranges.size = SCAN_SIZE;
    scan_message.ranges.capacity = SCAN_SIZE;
    scan_message.intensities.data = nullptr;
    scan_message.intensities.size = 0;
    scan_message.intensities.capacity = 0;

    // Odometry: odom -> base_footprint
    set_string(odom_message.header.frame_id, odom_frame_id);
    set_string(odom_message.child_frame_id, odom_child_frame_id);

    // 2D 로봇이므로 z, roll, pitch는 쓰지 않음(큰 분산)
    const double pose_cov[6] = {0.01, 0.01, 1e6, 1e6, 1e6, 0.05};
    const double twist_cov[6] = {0.01, 1e6, 1e6, 1e6, 1e6, 0.05};
    for (int i = 0; i < 6; i++) {
        odom_message.pose.covariance[i * 6 + i] = pose_cov[i];
        odom_message.twist.covariance[i * 6 + i] = twist_cov[i];
    }
}


/**
 * @brief lidar_task가 만든 한 바퀴를 LaserScan으로 바꿔 publish한다.
 *
 * LiDAR 각도(시계 방향, 앞 180도)를 ROS 각도(반시계 방향, 앞 0도)로 바꾸고
 * mm를 m로 바꾼다. 값이 없는 각도는 +inf(반사 없음)로 둔다.
 */
void publish_scan_if_ready()
{
    uint16_t scan_mm[SCAN_SIZE];
    float scan_time;

    if (xSemaphoreTake(scan_mutex, pdMS_TO_TICKS(2)) != pdTRUE) {
        return;
    }
    if (!scan_ready) {
        xSemaphoreGive(scan_mutex);
        return;
    }
    std::memcpy(scan_mm, latest_scan_mm, sizeof(scan_mm));
    scan_time = latest_scan_time;
    scan_ready = false;
    xSemaphoreGive(scan_mutex);

    const int front_deg = static_cast<int>(calib_snapshot().lidar_front_deg);
    for (int i = 0; i < SCAN_SIZE; i++) {
        uint16_t distance_mm = scan_mm[ros_index_to_lidar_degree(i, front_deg)];
        scan_ranges[i] = (distance_mm == 0) ? INFINITY : distance_mm / 1000.0f;
    }

    // LaserScan의 stamp는 첫 측정점 시각이다. 한 바퀴가 끝난 지금 찍으면
    // 각 측정점이 최대 scan_time만큼 미래 시각이 되므로, 한 바퀴 시간만큼 앞당긴다.
    set_stamp(scan_message.header.stamp, static_cast<int64_t>(scan_time * 1e9f));
    scan_message.scan_time = scan_time;
    scan_message.time_increment = scan_time / SCAN_SIZE;

    RCSOFTCHECK(rcl_publish(&scan_publisher, &scan_message, nullptr), scan_publish_failures);
}


/**
 * @brief 50 ms마다 control_task가 계산한 odometry를 publish하는 timer callback.
 */
void odom_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (timer == nullptr) {
        return;
    }

    OdomState state;
    if (xSemaphoreTake(odom_mutex, pdMS_TO_TICKS(2)) != pdTRUE) {
        return;
    }
    state = odom_state;
    xSemaphoreGive(odom_mutex);

    set_stamp(odom_message.header.stamp);

    odom_message.pose.pose.position.x = state.pose.x;
    odom_message.pose.pose.position.y = state.pose.y;
    odom_message.pose.pose.position.z = 0.0;

    // yaw만 있는 quaternion: (0, 0, sin(θ/2), cos(θ/2))
    odom_message.pose.pose.orientation.x = 0.0;
    odom_message.pose.pose.orientation.y = 0.0;
    odom_message.pose.pose.orientation.z = std::sin(state.pose.theta * 0.5f);
    odom_message.pose.pose.orientation.w = std::cos(state.pose.theta * 0.5f);

    odom_message.twist.twist.linear.x = state.linear;
    odom_message.twist.twist.angular.z = state.angular;

    RCSOFTCHECK(rcl_publish(&odom_publisher, &odom_message, nullptr), odom_publish_failures);
}


/**
 * @brief /cmd_vel을 받으면 목표 속도와 받은 시각을 control_task에 넘긴다.
 *
 * 모터는 여기서 직접 돌리지 않는다. 실제 PWM 출력은 50 Hz control_task가 맡는다.
 */
/**
 * @brief 보정 명령 한 줄을 처리하고 답을 reply에 쓴다. USB 콘솔과 /calib 토픽이 함께 쓴다.
 *
 * status는 control_task의 최근 상태 줄(count, pose, turn, dist, 속도, PWM)을 돌려준다.
 * @return 답할 내용이 있으면 true
 */
bool run_calib_command(const char *line, char *reply, size_t n)
{
    while (*line == ' ' || *line == '\t') {
        ++line;
    }
    if (strncmp(line, "status", 6) == 0) {
        status_copy(reply, n);
        return true;
    }

    Calib next = calib_snapshot();
    CalibAction action = apply_calib_command(next, line, reply, n);

    switch (action) {
    case CalibAction::None:
        return false;
    case CalibAction::Changed:
        calib_store(next);
        break;
    case CalibAction::ResetPose:
        pose_reset_request = true;
        break;
    case CalibAction::Save: {
        esp_err_t err = calib_save(next, false);
        if (err != ESP_OK) {
            snprintf(reply, n, "save failed: %s", esp_err_to_name(err));
        }
        break;
    }
    case CalibAction::Reset: {
        calib_store(next);
        esp_err_t err = calib_save(next, true);
        if (err != ESP_OK) {
            snprintf(reply, n, "reset failed: %s", esp_err_to_name(err));
        }
        break;
    }
    default:
        break;
    }
    return true;
}


/**
 * @brief /calib 콜백. 명령을 처리하고 /calib_reply로 답한다.
 */
void calib_callback(const void *msg_in)
{
    const auto *msg = static_cast<const std_msgs__msg__String *>(msg_in);
    char line[sizeof(calib_buffer)];
    size_t len = msg->data.size < sizeof(line) - 1 ? msg->data.size : sizeof(line) - 1;
    memcpy(line, msg->data.data, len);
    line[len] = '\0';

    if (!run_calib_command(line, calib_reply_buffer, sizeof(calib_reply_buffer))) {
        return;
    }
    if (calib_reply_ready) {
        calib_reply_message.data.size = strlen(calib_reply_buffer);
        rcl_ret_t rc = rcl_publish(&calib_reply_publisher, &calib_reply_message, nullptr);
        (void)rc;
    }
}


void cmd_vel_callback(const void *msg_in)
{
    if (msg_in == nullptr) {
        return;
    }
    const auto *msg = static_cast<const geometry_msgs__msg__Twist *>(msg_in);

    if (xSemaphoreTake(command_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        command_state.linear = static_cast<float>(msg->linear.x);
        command_state.angular = static_cast<float>(msg->angular.z);
        command_state.stamp_us = esp_timer_get_time();
        xSemaphoreGive(command_mutex);
    }
}


/**
 * @brief micro-ROS node를 만들고 publish·subscribe를 처리하는 FreeRTOS task.
 */
void micro_ros_task(void *argument)
{
    (void)argument;

    rcl_allocator_t allocator = rcl_get_default_allocator();

    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    RCCHECK(rcl_init_options_set_domain_id(&init_options, ROS_DOMAIN_ID));

#if !USE_SERIAL_TRANSPORT
    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    RCCHECK(rmw_uros_options_set_udp_address(
        CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options));
#endif

    rclc_support_t support;
    RCCHECK(rclc_support_init_with_options(&support, 0, nullptr, &init_options, &allocator));

    // 폰 핫스팟을 거치면 왕복 지연이 0.5초까지 늘어 기본 1초 안에 publisher 생성 응답을 못 받는다
    rmw_uros_set_context_entity_creation_session_timeout(
        rcl_context_get_rmw_context(&support.context), 5000);

    // Agent와 시계 맞추기 (timestamp용)
    if (rmw_uros_sync_session(1000) != RMW_RET_OK) {
        ESP_LOGW(TAG, "time sync failed, retry later");
    }

    rcl_node_t node;
    RCCHECK(rclc_node_init_default(&node, "pcb_robot_mcu", "", &support));

    // publisher 3개(scan, odom, calib_reply), subscription 2개(cmd_vel, calib)
    // micro-ROS 기본 한도는 publisher 2라 serial 빌드의 app-colcon.meta에서 3으로 올림
    // reliable publisher라야 MTU보다 큰 LaserScan을 여러 조각으로 나눠 보낼 수 있다
    RCCHECK(rclc_publisher_init_default(
        &scan_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "scan"));

    RCCHECK(rclc_publisher_init_default(
        &odom_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));

    RCCHECK(rclc_subscription_init_default(
        &cmd_vel_subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));

    rcl_timer_t odom_timer;
    RCCHECK(rclc_timer_init_default2(
        &odom_timer, &support, RCL_MS_TO_NS(ODOM_PUBLISH_MS), odom_timer_callback, true));

    // executor handle 2개: cmd_vel subscription 1 + odom timer 1
    rclc_executor_t executor;
    // 보정 명령 토픽. 답 publisher는 micro-ROS publisher 한도(serial 빌드는 3, Wi-Fi 빌드는 2)를
    // 넘으면 만들어지지 않으므로 실패해도 멈추지 않고 답 없이 명령만 받는다
    calib_message.data.data = calib_buffer;
    calib_message.data.size = 0;
    calib_message.data.capacity = sizeof(calib_buffer);
    calib_reply_message.data.data = calib_reply_buffer;
    calib_reply_message.data.size = 0;
    calib_reply_message.data.capacity = sizeof(calib_reply_buffer);
    RCCHECK(rclc_subscription_init_default(
        &calib_subscriber, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "calib"));
    calib_reply_ready = rclc_publisher_init_default(
        &calib_reply_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "calib_reply") == RCL_RET_OK;
    if (!calib_reply_ready) {
        rcl_reset_error();
        ESP_LOGW(TAG, "calib_reply publisher not created (publisher limit)");
    }

    RCCHECK(rclc_executor_init(&executor, &support.context, 3, &allocator));
    RCCHECK(rclc_executor_add_subscription(
        &executor, &calib_subscriber, &calib_message, calib_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(
        &executor, &cmd_vel_subscriber, &cmd_vel_message, cmd_vel_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_timer(&executor, &odom_timer));

    init_messages();

    ESP_LOGI(TAG, "micro-ROS ready: /scan, /odom publish, /cmd_vel subscribe");

    int64_t last_sync_us = esp_timer_get_time();
    int64_t last_report_us = last_sync_us;
    int64_t last_ping_us = last_sync_us;
    int ping_failures = 0;

    while (true) {
        // cmd_vel 수신과 odom timer 처리
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

        // LiDAR 한 바퀴가 준비되었으면 publish
        publish_scan_if_ready();

        int64_t now = esp_timer_get_time();

        // 시계는 조금씩 어긋나므로 주기적으로 다시 맞춤
        if (now - last_sync_us > TIME_SYNC_PERIOD_US) {
            last_sync_us = now;
            rmw_uros_sync_session(100);
        }

        // Agent가 꺼졌다 켜지면 예전 세션으로는 다시 붙지 않으므로, 연속 3번(약 6초) 응답이 없으면
        // 재부팅해 새 세션을 연다. 모터는 cmd_vel이 끊기면 control_task가 이미 멈춘다
        if (now - last_ping_us > 2 * 1000000LL) {
            last_ping_us = now;
            if (rmw_uros_ping_agent(200, 1) == RMW_RET_OK) {
                ping_failures = 0;
            } else if (++ping_failures >= 3) {
                ESP_LOGE(TAG, "agent lost, restart");
                esp_restart();
            }
        }

        // publish 실패가 있으면 10초마다 알림 (LaserScan이 너무 크면 여기서 드러남)
        if (now - last_report_us > 10 * 1000000LL) {
            last_report_us = now;
            if (scan_publish_failures > 0 || odom_publish_failures > 0) {
                ESP_LOGW(TAG, "publish failures scan=%d odom=%d",
                    scan_publish_failures, odom_publish_failures);
                scan_publish_failures = 0;
                odom_publish_failures = 0;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// ===================================================================
// console_task: USB 시리얼 보정 명령
// ===================================================================

/**
 * @brief UART0(USB 시리얼)에 드라이버를 올려 idf.py monitor 입력을 읽을 수 있게 한다.
 *
 * Wi-Fi 모드에서는 USB 시리얼을 로그와 보정 명령에 쓰고,
 * 시리얼 모드에서는 이 드라이버를 micro-ROS 전송이 그대로 이어 쓴다.
 */
void console_init()
{
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 1024, 0, 0, nullptr, 0));
    uart_vfs_dev_use_driver(UART_NUM_0);
}


#if USE_SERIAL_TRANSPORT
// USB 시리얼 micro-ROS 전송. LaserScan 한 바퀴가 1.5KB라 115200bps로는 모자라 921600bps로 올린다
constexpr int SERIAL_TRANSPORT_BAUD = 921600;

bool serial_open(uxrCustomTransport *transport)
{
    (void)transport;
    return uart_set_baudrate(UART_NUM_0, SERIAL_TRANSPORT_BAUD) == ESP_OK;
}

bool serial_close(uxrCustomTransport *transport)
{
    (void)transport;
    return true;
}

size_t serial_write(uxrCustomTransport *transport, const uint8_t *buffer, size_t length, uint8_t *error)
{
    (void)transport;
    (void)error;
    int written = uart_write_bytes(UART_NUM_0, buffer, length);
    return written < 0 ? 0 : static_cast<size_t>(written);
}

size_t serial_read(uxrCustomTransport *transport, uint8_t *buffer, size_t length, int timeout, uint8_t *error)
{
    (void)transport;
    (void)error;
    int read = uart_read_bytes(UART_NUM_0, buffer, length, pdMS_TO_TICKS(timeout));
    return read < 0 ? 0 : static_cast<size_t>(read);
}
#endif


void handle_console_line(const char *line)
{
    char reply[300];
    if (run_calib_command(line, reply, sizeof(reply))) {
        printf("calib> %s\n", reply);
    }
}


/**
 * @brief 한 줄씩 받아 보정 명령으로 처리한다. 입력이 없는 동안은 Blocked.
 */
[[maybe_unused]] void console_task(void *argument)
{
    (void)argument;
    char line[64];
    size_t length = 0;
    printf("calib> %s\n", calib_help());

    while (true) {
        uint8_t ch;
        if (uart_read_bytes(UART_NUM_0, &ch, 1, portMAX_DELAY) != 1) {
            continue;
        }
        // 입력한 글자를 되돌려 보여 준다 (모니터는 로컬 에코를 하지 않음)
        if (ch == '\r' || ch == '\n') {
            if (length > 0) {
                uart_write_bytes(UART_NUM_0, "\r\n", 2);
                line[length] = '\0';
                length = 0;
                handle_console_line(line);
            }
        }
        else if (ch == '\b' || ch == 0x7f) {
            if (length > 0) {
                length--;
                uart_write_bytes(UART_NUM_0, "\b \b", 3);
            }
        }
        else if (ch >= 0x20 && ch < 0x7f && length < sizeof(line) - 1) {
            line[length++] = static_cast<char>(ch);
            uart_write_bytes(UART_NUM_0, &ch, 1);
        }
    }
}

} // namespace


extern "C" void app_main(void)
{
#if USE_SERIAL_TRANSPORT
    // USB 시리얼을 micro-ROS가 쓰므로 로그가 섞이지 않게 끈다
    esp_log_level_set("*", ESP_LOG_NONE);
#endif

    // 모터는 가장 먼저 정지 상태로 초기화
    motor_init();

    // 보정값을 읽고 USB 시리얼 명령을 받을 준비 (Wi-Fi도 NVS를 쓰므로 먼저 초기화)
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);
    calib_load();
    console_init();

    odom_mutex = xSemaphoreCreateMutex();
    command_mutex = xSemaphoreCreateMutex();
    scan_mutex = xSemaphoreCreateMutex();

    encoder_init();
    lidar_uart_init();

    // 센서·제어 task는 Wi-Fi와 다른 core 1에 고정
    xTaskCreatePinnedToCore(
        control_task, "control_task",
        CONTROL_TASK_STACK, nullptr, CONTROL_TASK_PRIO, nullptr, SENSOR_CORE);

    xTaskCreatePinnedToCore(
        lidar_task, "lidar_task",
        LIDAR_TASK_STACK, nullptr, LIDAR_TASK_PRIO, nullptr, SENSOR_CORE);

#if USE_SERIAL_TRANSPORT
    // 보정 콘솔 없이 USB 시리얼을 micro-ROS 전송으로 연결 (보정은 Wi-Fi 빌드에서)
    rmw_uros_set_custom_transport(
        true, nullptr, serial_open, serial_close, serial_write, serial_read);
#else
    xTaskCreate(
        console_task, "console_task",
        CONSOLE_TASK_STACK, nullptr, CONSOLE_TASK_PRIO, nullptr);

    // Wi-Fi 연결 후 micro-ROS task 시작
    ESP_ERROR_CHECK(uros_network_interface_initialize());
    // 절전 모드에서는 수신이 비콘 주기에 묶여 지연이 커지므로 끈다
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
#endif

    xTaskCreate(
        micro_ros_task, "micro_ros_task",
        CONFIG_MICRO_ROS_APP_STACK, nullptr, CONFIG_MICRO_ROS_APP_TASK_PRIO, nullptr);
}
