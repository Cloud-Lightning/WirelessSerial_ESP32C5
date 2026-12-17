/**
 * SIQ-02FVS1 旋转编码器 — STM32 HAL 完整方案
 * =============================================
 *
 * 硬件规格:
 *   15 格/圈 (15 detent), 每格 24°
 *   CW  / CCW: A 与 B 相位差 90°
 *   PUSH: 按下导通到 COM(GND)
 *
 * 接线 (以 STM32F103C8T6 为例, 可按实际 MCU 修改):
 *   A    → PA0 (TIM2_CH1)  — 编码器模式专用
 *   B    → PA1 (TIM2_CH2)  — 编码器模式专用
 *   PUSH → PB0             — EXTI 中断
 *   COM  → GND
 *
 * 方案说明:
 *   STM32 定时器的 Encoder Mode 是硬件正交解码, 零 CPU 开销
 *   TIM2 配置为 4x 解码 (TI1+TI2 双边沿) → 每 detent = 4 计数
 *   用固定除数 4 使 1 格 = 1 步
 *
 * 在 CubeMX 中的配置要点:
 *   - Combined Channels: Encoder Mode
 *   - Polarity: Rising Edge (两个通道)
 *   - Prescaler: 0
 *   - Counter Period: 65535 (ARR, 16 位定时器最大值)
 *   - PA0, PA1: GPIO 上拉输入
 *   - PB0: GPIO_EXTI0, 下降沿触发, 内部上拉
 */

#ifndef SIQ02_ENCODER_H
#define SIQ02_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ======================== 回调事件 ========================
typedef enum {
    EncoderEvent_RotateCW,      // 顺时针旋转 1 步
    EncoderEvent_RotateCCW,     // 逆时针旋转 1 步
    EncoderEvent_ButtonClick,   // 短按 (< 700ms)
    EncoderEvent_ButtonLong,    // 长按 (>= 700ms)
} EncoderEvent;

// 回调函数指针 (在中断/Timer 上下文中被调用, 应尽量简短)
typedef void (*EncoderCallback)(EncoderEvent event);

// ======================== API ========================
/**
 * 初始化编码器硬件 (TIM Encoder Mode + EXTI)
 * 应在 main() 中 HAL_Init() 之后调用一次
 */
void SIQ02_Init(void);

/**
 * 注册事件回调
 */
void SIQ02_SetCallback(EncoderCallback cb);

/**
 * 每 1ms 在 main 循环或定时器中调用,
 * 此函数消费 TIM 计数值并触发旋转回调,
 * 同时处理按键消抖和长/短按判断
 */
void SIQ02_Poll(void);

/**
 * 获取/设置计数值 (可选, 用于绝对位置跟踪)
 */
int32_t SIQ02_GetCounter(void);
void    SIQ02_SetCounter(int32_t value);
void    SIQ02_ResetCounter(void);

#ifdef __cplusplus
}
#endif

#endif /* SIQ02_ENCODER_H */
