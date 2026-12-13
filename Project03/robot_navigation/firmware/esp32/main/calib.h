#pragma once

/*
 * 현장에서 다시 빌드하지 않고 바꾸는 보정값과 시리얼 명령 해석.
 *
 * ESP-IDF 헤더를 쓰지 않으므로 PC에서도 그대로 컴파일해 시험할 수 있다.
 * main.cpp의 console_task가 USB 시리얼(idf.py monitor)로 받은 한 줄을
 * apply_calib_command에 넘기고, 결과에 따라 NVS 저장·초기화를 한다.
 */

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>


struct Calib {
    // 바퀴를 앞으로 굴렸을 때 count가 늘어나면 +1, 줄어들면 -1 (FL, RL, FR, RR 순서)
    int8_t wheel_sign[4];
    // 양수 PWM에서 그쪽 바퀴가 앞으로 돌면 +1, 뒤로 돌면 -1 (왼쪽, 오른쪽)
    int8_t motor_sign[2];
    // 로봇 정면에 해당하는 LiDAR 각도(도)
    int32_t lidar_front_deg;
    // skid-steer 회전 미끄러짐 보정 (1.0 = 보정 없음)
    float yaw_scale;
    // 정지 마찰을 넘기 위한 최소 PWM
    int32_t pwm_deadband;
    // 속도 PI 게인
    float speed_kp;
    float speed_ki;
};

constexpr Calib CALIB_DEFAULT = {
    {1, 1, 1, 1},   // wheel_sign
    {1, 1},         // motor_sign
    180,            // lidar_front_deg (강사 lidar_check 코드: Front 180)
    3.1f,           // yaw_scale (제자리 회전 때 바퀴 미끄러짐 보정, 스캔 회전각과 맞춘 값)
    110,            // pwm_deadband (바닥 마찰을 이기는 최소 출력)
    300.0f,         // speed_kp
    600.0f,         // speed_ki
};

enum class CalibAction { None, Changed, Show, Save, Reset, ResetPose, Help, Error };

constexpr const char *WHEEL_NAMES[4] = {"FL", "RL", "FR", "RR"};


inline void format_calib(const Calib &c, char *out, size_t n)
{
    snprintf(out, n,
        "sign FL=%d RL=%d FR=%d RR=%d | motor L=%d R=%d | front=%ld | yaw=%.3f | "
        "deadband=%ld | kp=%.1f ki=%.1f",
        c.wheel_sign[0], c.wheel_sign[1], c.wheel_sign[2], c.wheel_sign[3],
        c.motor_sign[0], c.motor_sign[1], (long)c.lidar_front_deg, c.yaw_scale,
        (long)c.pwm_deadband, c.speed_kp, c.speed_ki);
}


inline const char *calib_help()
{
    return "commands: show | sign FL|RL|FR|RR 1|-1 | motor L|R 1|-1 | front 0-359 | "
           "yaw 0.5-4.0 | deadband 0-150 | kp 0-2000 | ki 0-5000 | zero | save | reset";
}


namespace calib_detail {

inline bool parse_sign(const char *s, int8_t &out)
{
    if (s == nullptr) {
        return false;
    }
    if (strcmp(s, "1") == 0 || strcmp(s, "+1") == 0) {
        out = 1;
        return true;
    }
    if (strcmp(s, "-1") == 0) {
        out = -1;
        return true;
    }
    return false;
}

inline bool parse_float(const char *s, float lo, float hi, float &out)
{
    if (s == nullptr) {
        return false;
    }
    char *end = nullptr;
    float v = strtof(s, &end);
    if (end == s || *end != '\0' || v < lo || v > hi) {
        return false;
    }
    out = v;
    return true;
}

inline bool parse_int(const char *s, long lo, long hi, int32_t &out)
{
    if (s == nullptr) {
        return false;
    }
    char *end = nullptr;
    long v = strtol(s, &end, 10);
    if (end == s || *end != '\0' || v < lo || v > hi) {
        return false;
    }
    out = static_cast<int32_t>(v);
    return true;
}

inline bool upper_equal(const char *a, const char *b)
{
    for (; *a && *b; a++, b++) {
        char x = (*a >= 'a' && *a <= 'z') ? static_cast<char>(*a - 32) : *a;
        if (x != *b) {
            return false;
        }
    }
    return *a == '\0' && *b == '\0';
}

}  // namespace calib_detail


/**
 * @brief 시리얼로 받은 한 줄을 해석해 c를 바꾼다.
 *
 * 값이 바뀌면 Changed, 저장·초기화·위치 초기화처럼 호출한 쪽이 할 일이 있으면
 * 그 동작을, 형식이 틀리면 Error를 돌려준다. reply에는 사람이 읽을 결과를 쓴다.
 */
inline CalibAction apply_calib_command(Calib &c, const char *line, char *reply, size_t n)
{
    using namespace calib_detail;

    char buf[64];
    strncpy(buf, line, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    char *save = nullptr;
    char *cmd = strtok_r(buf, " \t", &save);
    char *a1 = cmd ? strtok_r(nullptr, " \t", &save) : nullptr;
    char *a2 = a1 ? strtok_r(nullptr, " \t", &save) : nullptr;

    if (cmd == nullptr) {
        reply[0] = '\0';
        return CalibAction::None;
    }

    auto fail = [&]() {
        snprintf(reply, n, "?? %s", calib_help());
        return CalibAction::Error;
    };

    if (strcmp(cmd, "help") == 0) {
        snprintf(reply, n, "%s", calib_help());
        return CalibAction::Help;
    }
    if (strcmp(cmd, "show") == 0) {
        format_calib(c, reply, n);
        return CalibAction::Show;
    }
    if (strcmp(cmd, "save") == 0) {
        snprintf(reply, n, "saved");
        return CalibAction::Save;
    }
    if (strcmp(cmd, "reset") == 0) {
        c = CALIB_DEFAULT;
        snprintf(reply, n, "defaults restored");
        return CalibAction::Reset;
    }
    if (strcmp(cmd, "zero") == 0) {
        snprintf(reply, n, "pose, turn, dist set to 0");
        return CalibAction::ResetPose;
    }

    if (strcmp(cmd, "sign") == 0) {
        int8_t s;
        if (a1 == nullptr || !parse_sign(a2, s)) {
            return fail();
        }
        for (int i = 0; i < 4; i++) {
            if (upper_equal(a1, WHEEL_NAMES[i])) {
                c.wheel_sign[i] = s;
                format_calib(c, reply, n);
                return CalibAction::Changed;
            }
        }
        return fail();
    }
    if (strcmp(cmd, "motor") == 0) {
        int8_t s;
        if (a1 == nullptr || !parse_sign(a2, s)) {
            return fail();
        }
        int side = upper_equal(a1, "L") ? 0 : upper_equal(a1, "R") ? 1 : -1;
        if (side < 0) {
            return fail();
        }
        c.motor_sign[side] = s;
        format_calib(c, reply, n);
        return CalibAction::Changed;
    }

    bool ok = false;
    if (strcmp(cmd, "front") == 0) {
        ok = parse_int(a1, 0, 359, c.lidar_front_deg);
    }
    else if (strcmp(cmd, "yaw") == 0) {
        ok = parse_float(a1, 0.5f, 4.0f, c.yaw_scale);
    }
    else if (strcmp(cmd, "deadband") == 0) {
        ok = parse_int(a1, 0, 150, c.pwm_deadband);
    }
    else if (strcmp(cmd, "kp") == 0) {
        ok = parse_float(a1, 0.0f, 2000.0f, c.speed_kp);
    }
    else if (strcmp(cmd, "ki") == 0) {
        ok = parse_float(a1, 0.0f, 5000.0f, c.speed_ki);
    }
    if (!ok || a2 != nullptr) {
        return fail();
    }
    format_calib(c, reply, n);
    return CalibAction::Changed;
}
