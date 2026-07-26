#ifndef SERVO_H
#define SERVO_H

#include "stm32f1xx_hal.h"
#include <stdlib.h>

// Ép bước nhảy tối thiểu phải > 5us deadband của MG996R
#define SERVO_DEADBAND_US 6

typedef struct {
    TIM_HandleTypeDef *htim;
    uint32_t channel;
    uint16_t min_us;
    uint16_t max_us;
    float trim_deg;
    float min_deg;
    float max_deg;
    float current_deg;
    uint16_t current_us;
    uint16_t target_us;  // Vị trí muốn tới
    uint16_t step_us;    // Tốc độ (bước nhảy)
    uint32_t delay_ms;   // Khoảng thời gian giữa các bước
    uint32_t last_tick;  // Lưu mốc thời gian lần cuối cùng nhích servo
} Servo_t;

void Servo_Init(Servo_t *servo, TIM_HandleTypeDef *htim, uint32_t channel, float initial_deg);
void Servo_SetTrim(Servo_t *servo, float trim_deg);
void Servo_SetLimits(Servo_t *servo, float min_deg, float max_deg);
void Servo_WriteAngle(Servo_t *servo, float angle_deg);

// Chạy mượt theo Microsecond - đảm bảo bước nhảy luôn thắng Deadband
void Servo_WriteSmooth(Servo_t *servo, float target_deg, uint16_t step_us, uint32_t delay_ms);
void Servo_SetTargetSmooth(Servo_t *servo, float target_deg, uint16_t step_us, uint32_t delay_ms);
void Servo_Update(Servo_t *servo);

#endif
