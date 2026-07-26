#include "servo.h"

static uint16_t AngleToUs(Servo_t *servo, float angle_deg) {
    float target = angle_deg + servo->trim_deg;

    // Clamp giới hạn góc an toàn
    if (target < servo->min_deg) target = servo->min_deg;
    if (target > servo->max_deg) target = servo->max_deg;

    // Mapping 0-180 deg -> min_us..max_us
    float pulse = servo->min_us + (target / 180.0f) * (servo->max_us - servo->min_us);

    if (pulse < servo->min_us) pulse = servo->min_us;
    if (pulse > servo->max_us) pulse = servo->max_us;

    return (uint16_t)pulse;
}

void Servo_Init(Servo_t *servo, TIM_HandleTypeDef *htim, uint32_t channel, float initial_deg) {
    servo->htim = htim;
    servo->channel = channel;
    servo->min_us = 500;
    servo->max_us = 2500;
    servo->trim_deg = 0.0f;
    servo->min_deg = 0.0f;
    servo->max_deg = 180.0f;
    servo->current_us = 0;

    HAL_TIM_PWM_Start(servo->htim, servo->channel);
    Servo_WriteAngle(servo, initial_deg);
}

void Servo_SetTrim(Servo_t *servo, float trim_deg) {
    servo->trim_deg = trim_deg;
}

void Servo_SetLimits(Servo_t *servo, float min_deg, float max_deg) {
    servo->min_deg = min_deg;
    servo->max_deg = max_deg;
}

void Servo_WriteAngle(Servo_t *servo, float angle_deg) {
    uint16_t new_us = AngleToUs(servo, angle_deg);
    int32_t diff = abs((int32_t)new_us - (int32_t)servo->current_us);

    // Chỉ xuất PWM nếu độ thay đổi lớn hơn Deadband (tránh ngâm dòng Servo)
    if (diff >= SERVO_DEADBAND_US || servo->current_us == 0) {
        servo->current_us = new_us;
        servo->current_deg = angle_deg;
        __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, new_us);
    }
}

void Servo_WriteSmooth(Servo_t *servo, float target_deg, uint16_t step_us, uint32_t delay_ms) {
    uint16_t target_us = AngleToUs(servo, target_deg);

    // Ép bước nhảy step_us không được nhỏ hơn Deadband!
    if (step_us < SERVO_DEADBAND_US) {
        step_us = SERVO_DEADBAND_US;
    }

    int32_t us = servo->current_us;

    if (target_us > us) {
        for (; us <= target_us; us += step_us) {
            __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, (uint16_t)us);
            servo->current_us = (uint16_t)us;
            HAL_Delay(delay_ms);
        }
    } else {
        for (; us >= target_us; us -= step_us) {
            __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, (uint16_t)us);
            servo->current_us = (uint16_t)us;
            HAL_Delay(delay_ms);
        }
    }

    // Chốt vị trí đích chuẩn xác
    __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, target_us);
    servo->current_us = target_us;
    servo->current_deg = target_deg;
}
// Hàm này chỉ GIAO NHIỆM VỤ, không chờ đợi (chạy qua cái vèo)
void Servo_SetTargetSmooth(Servo_t *servo, float target_deg, uint16_t step_us, uint32_t delay_ms) {
    servo->target_us = AngleToUs(servo, target_deg);
    servo->step_us = (step_us < SERVO_DEADBAND_US) ? SERVO_DEADBAND_US : step_us;
    servo->delay_ms = delay_ms;
}

// Hàm này được gọi liên tục trong while(1)
void Servo_Update(Servo_t *servo) {
    // Nếu chưa tới đích
    if (servo->current_us != servo->target_us) {

        // Kiểm tra xem đã đủ thời gian delay chưa (KHÔNG DÙNG HAL_Delay)
        if (HAL_GetTick() - servo->last_tick >= servo->delay_ms) {
            servo->last_tick = HAL_GetTick(); // Cập nhật mốc thời gian mới

            int32_t diff = servo->target_us - servo->current_us;

            if (abs(diff) <= servo->step_us) {
                // Đã tới rất gần đích, chốt luôn vào đích
                servo->current_us = servo->target_us;
            } else if (diff > 0) {
                servo->current_us += servo->step_us; // Tăng dần
            } else {
                servo->current_us -= servo->step_us; // Giảm dần
            }

            __HAL_TIM_SET_COMPARE(servo->htim, servo->channel, servo->current_us);
        }
    }
}
