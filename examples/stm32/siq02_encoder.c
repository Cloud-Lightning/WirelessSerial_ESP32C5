/**
 * SIQ-02FVS1 编码器 — STM32 HAL 实现
 * ===================================
 *
 * 使用 TIM2 编码器模式 + PB0 EXTI 按键中断
 * 依赖: STM32 HAL 库 (stm32f1xx_hal.h 或对应型号)
 */

#include "siq02_encoder.h"
#include "stm32f1xx_hal.h"   // ← 按你的 MCU 型号修改
#include <string.h>

// ======================== 硬件映射 ========================
// 改成你的实际引脚和 TIM 实例
#define ENC_TIM             htim2
#define ENC_TIM_INSTANCE    TIM2
#define ENC_BTN_GPIO        GPIOB
#define ENC_BTN_PIN         GPIO_PIN_0

// ======================== 编码器常数 ========================
// SIQ-02FVS1: 15 detents/rev, 4x 解码下每 detent = 4 个 TIM 计数
// 1 个 TIM 计数 = 1 个正交边沿 = 1/4 detent
#define ENC_COUNTS_PER_STEP  4     // 4 个边沿 = 1 格 = 1 步
#define ENC_SOFTWARE_DEBOUNCE_MS 0 // TIM 硬件自带滤波, 软件不再消抖

// ======================== 按键参数 ========================
#define BTN_DEBOUNCE_MS     50    // 消抖时间
#define BTN_LONG_PRESS_MS   700   // 长按阈值
#define BTN_POLL_PERIOD_MS  1     // SIQ02_Poll() 调用间隔

// ======================== 内部状态 ========================
static EncoderCallback s_callback = NULL;

static int32_t  s_counter     = 0;
static int32_t  s_tim_accum   = 0;   // TIM 计数累积 (处理溢出)
static int16_t  s_last_tim_cnt = 0;

// 按键状态机
typedef enum {
    BTN_IDLE,
    BTN_DEBOUNCE,
    BTN_PRESSED,
    BTN_WAIT_RELEASE,
} BtnState;

static BtnState     s_btn_state     = BTN_IDLE;
static uint32_t     s_btn_timer_ms  = 0;
static bool         s_btn_stable    = true;  // 消抖后的稳定电平 (true=释放)

// ======================== 定时器计数读取 ========================
/**
 * 读取 TIM 编码器计数值并转换为增量
 * STM32 TIM 编码器模式: CNT 寄存器随旋转自动增减
 * 硬件 4x 解码, 无需 CPU 参与
 */
static int16_t readTimDelta(void)
{
    int16_t curr = (int16_t)__HAL_TIM_GET_COUNTER(&ENC_TIM);
    int16_t delta = curr - s_last_tim_cnt;
    s_last_tim_cnt = curr;

    // 处理 16 位溢出: 如果 delta 的绝对值超大, 说明发生了溢出
    // 但对于编码器, 正常旋转不会产生超大 delta, 这里只做安全截断
    if (delta > 1000 || delta < -1000) {
        // 可能是溢出或异常, 直接使用当前值
        delta = 0;
    }
    return delta;
}

// ======================== 硬件初始化 ========================
void SIQ02_Init(void)
{
    // ---- TIM2 编码器模式初始化 ----
    // 提示: 你需要在 CubeMX 中配置 TIM2 为 Encoder Mode,
    // 然后在 main.c 的 MX_TIM2_Init() 中生成如下代码,
    // 或直接在 CubeMX 中配置后调用 HAL_TIM_Encoder_Start()
    //
    // CubeMX 配置:
    //   Slave Mode: Disabled
    //   Trigger Source: Disabled
    //   Combined Channels: Encoder Mode
    //   Prescaler: 0
    //   Counter Mode: Up
    //   Counter Period: 65535
    //   Auto-reload preload: Disable
    //   Channel1: Input Capture direct mode, Polarity=Rising
    //   Channel2: Input Capture direct mode, Polarity=Rising
    //   Input Filter: 6 (可选, 硬件去抖, ~几百 ns)

    HAL_TIM_Encoder_Start(&ENC_TIM, TIM_CHANNEL_ALL);
    s_last_tim_cnt = (int16_t)__HAL_TIM_GET_COUNTER(&ENC_TIM);

    // ---- 按键 GPIO / EXTI 初始化 ----
    // 在 CubeMX 中配置 PB0 为 GPIO_EXTI0:
    //   GPIO mode: External Interrupt Mode with Falling edge trigger
    //   GPIO Pull-up: Pull-up
    // 以下代码在 HAL 库自动生成的 MX_GPIO_Init() 中已包含,
    // 这里只是说明需要使能中断:
    //
    // HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
    // HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}

void SIQ02_SetCallback(EncoderCallback cb)
{
    s_callback = cb;
}

// ======================== 按键消抖与事件判断 ========================
static void pollButton(void)
{
    bool raw = (HAL_GPIO_ReadPin(ENC_BTN_GPIO, ENC_BTN_PIN) == GPIO_PIN_RESET);
    // raw=true 表示按下 (因为上拉 + 按下接地)

    switch (s_btn_state) {

    case BTN_IDLE:
        if (raw != s_btn_stable) {
            s_btn_state = BTN_DEBOUNCE;
            s_btn_timer_ms = 0;
        }
        break;

    case BTN_DEBOUNCE:
        s_btn_timer_ms += BTN_POLL_PERIOD_MS;
        if (s_btn_timer_ms >= BTN_DEBOUNCE_MS) {
            s_btn_stable = raw;
            s_btn_state = raw ? BTN_PRESSED : BTN_IDLE;
            s_btn_timer_ms = 0;
        }
        break;

    case BTN_PRESSED:
        s_btn_timer_ms += BTN_POLL_PERIOD_MS;
        // 在按下期间持续计时 (用于长按判断)
        if (!raw) {
            // 松开了
            s_btn_stable = true;
            if (s_callback) {
                if (s_btn_timer_ms >= BTN_LONG_PRESS_MS) {
                    s_callback(EncoderEvent_ButtonLong);
                } else {
                    s_callback(EncoderEvent_ButtonClick);
                }
            }
            s_btn_state = BTN_WAIT_RELEASE;
            s_btn_timer_ms = 0;
        }
        break;

    case BTN_WAIT_RELEASE:
        // 等待电平稳定回高 (释放消抖)
        s_btn_timer_ms += BTN_POLL_PERIOD_MS;
        if (raw) {
            // 又按下? 重新开始
            s_btn_state = BTN_DEBOUNCE;
            s_btn_timer_ms = 0;
        } else if (s_btn_timer_ms >= BTN_DEBOUNCE_MS) {
            s_btn_stable = true;
            s_btn_state = BTN_IDLE;
        }
        break;
    }
}

// ======================== 主轮询 ========================
void SIQ02_Poll(void)
{
    // 1) 读取 TIM 编码器增量
    int16_t delta = readTimDelta();
    s_tim_accum += delta;

    // 2) 每满 ENC_COUNTS_PER_STEP 个计数值 → 触发 1 步事件
    int32_t steps = s_tim_accum / ENC_COUNTS_PER_STEP;
    s_tim_accum -= steps * ENC_COUNTS_PER_STEP;

    s_counter += steps;

    if (s_callback) {
        for (int32_t i = 0; i < steps; i++) {
            s_callback(EncoderEvent_RotateCW);
        }
        for (int32_t i = 0; i > steps; i--) {
            s_callback(EncoderEvent_RotateCCW);
        }
    }

    // 3) 按键扫描
    pollButton();
}

int32_t SIQ02_GetCounter(void) { return s_counter; }
void    SIQ02_SetCounter(int32_t v) { s_counter = v; }
void    SIQ02_ResetCounter(void) { s_counter = 0; s_tim_accum = 0; }

// ======================== EXTI 中断处理 (如需在中断中处理按键) ========================
// 如果你选择用 EXTI 中断方式处理按键, 可以在 stm32f1xx_it.c 中:
//
// void EXTI0_IRQHandler(void)
// {
//     HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
// }
//
// void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
// {
//     if (GPIO_Pin == ENC_BTN_PIN) {
//         // 记录按下时间戳, 在 Poll 中判断长/短按
//         // 当前实现用轮询方式, 更简单可靠
//     }
// }
//
// 推荐: 用轮询方式 (SIQ02_Poll 中处理), 消抖逻辑更清晰

// ======================== 使用范例 (main.c) ========================
//
// #include "siq02_encoder.h"
//
// static void onEncoderEvent(EncoderEvent ev) {
//     switch (ev) {
//     case EncoderEvent_RotateCW:     counter++;  break;
//     case EncoderEvent_RotateCCW:    counter--;  break;
//     case EncoderEvent_ButtonClick:  /* 单击 */   break;
//     case EncoderEvent_ButtonLong:   /* 长按 */   break;
//     }
// }
//
// int main(void) {
//     HAL_Init();
//     SystemClock_Config();
//     MX_GPIO_Init();
//     MX_TIM2_Init();
//
//     SIQ02_Init();
//     SIQ02_SetCallback(onEncoderEvent);
//
//     while (1) {
//         SIQ02_Poll();
//         HAL_Delay(1);  // 1ms 轮询
//     }
// }
