/**
 * SIQ-02FVS1 旋转编码器 — Arduino 完整方案
 * ==========================================
 *
 * 硬件规格:
 *   15 格/圈 (15 detent), 每格 24°, 每格 = 1 个完整正交周期
 *   CW  (顺时针): A 超前 B 90°
 *   CCW (逆时针): B 超前 A 90°
 *   PUSH: 按下导通到 COM(GND)
 *
 * 接线 (Arduino Uno/Nano):
 *   A    → D2 (INT0)   — 必须支持 PinChange 或 External Interrupt
 *   B    → D3 (INT1)   — 同上
 *   PUSH → D4          — 任意 GPIO, 内部上拉
 *   COM  → GND
 *
 * 方案说明:
 *   软件 4x 正交解码 — 两个通道的上下沿全部计入
 *   SIQ-02FVS1 每格产生 4 个边沿, 用固定除数 4 使 1 格 = 1 步
 *   按键用 50ms 消抖, 区分短按/长按(700ms)
 */

// ======================== 引脚配置 ========================
constexpr uint8_t PIN_ENC_A   = 2;   // INT0 (Uno/Nano) 或任意中断引脚
constexpr uint8_t PIN_ENC_B   = 3;   // INT1
constexpr uint8_t PIN_ENC_SW  = 4;   // 按压开关
constexpr uint8_t PIN_LED     = 13;  // 板载 LED (可选)

// ======================== 编码器参数 ========================
// SIQ-02FVS1: 15 detents × 4 edges/detent = 60 edges/rev
// 每个 detent = 4 个边沿跳变, 所以 kPhasesPerDetent = 4
constexpr int8_t  kPhasesPerDetent = 4;    // 4x 解码下 1 格 = 4 边沿
constexpr int8_t  kStepQueueMax     = 16;  // 最多缓存步数

// ======================== 按键参数 ========================
constexpr unsigned long kDebounceMs   = 50;    // 按键消抖
constexpr unsigned long kLongPressMs  = 700;   // 长按阈值

// ======================== 全局变量 ========================
volatile int8_t  g_stepsPending = 0;   // 待消费的旋转步数 (ISR 安全)
volatile uint8_t g_encState     = 0;   // 上一次 AB 状态 [A:bit1, B:bit0]

volatile unsigned long g_lastEdgeUs = 0;       // 上次边沿时间戳 (消抖用)
volatile int8_t         g_phaseAccum = 0;      // 相位累加器

// ======================== 正交解码状态机 ========================
/**
 * 4x 正交解码转换表 (格雷码 → 方向)
 *
 * AB 状态编码: 0b00, 0b01, 0b10, 0b11
 * prev_state << 2 | curr_state → 查表得 delta
 *
 * CW  (00→01→11→10→00): transition = 0x1, 0x7, 0xE, 0x8 → +1
 * CCW (00→10→11→01→00): transition = 0x2, 0xB, 0xD, 0x4 → -1
 */
static int8_t decodeQuadrature(uint8_t prev, uint8_t curr) {
  const uint8_t t = (prev << 2) | curr;
  switch (t) {
    case 0x1: case 0x7: case 0xE: case 0x8: return  1;  // CW
    case 0x2: case 0xB: case 0xD: case 0x4: return -1;  // CCW
    default:                                  return  0;  // 无效 (抖动/丢步)
  }
}

// ======================== ISR: A/B 双边沿中断 ========================
void encoderISR() {
  // 软件消抖: 600µs (快速旋转时不会丢脉冲)
  constexpr unsigned long kEdgeDebounceUs = 600;
  unsigned long now = micros();
  if (now - g_lastEdgeUs < kEdgeDebounceUs) return;
  g_lastEdgeUs = now;

  // 读取当前 AB 状态
  uint8_t state = (digitalRead(PIN_ENC_A) ? 0x02 : 0x00)
                | (digitalRead(PIN_ENC_B) ? 0x01 : 0x00);
  if (state == g_encState) return;  // 未变化

  int8_t delta = decodeQuadrature(g_encState, state);
  g_encState = state;
  if (delta == 0) return;

  // 方向反转时清零累积器
  if ((g_phaseAccum > 0 && delta < 0) || (g_phaseAccum < 0 && delta > 0)) {
    g_phaseAccum = 0;
  }
  g_phaseAccum += delta;

  // 累计满 kPhasesPerDetent 个边沿 → 产生 1 步
  if (g_phaseAccum >= kPhasesPerDetent) {
    if (g_stepsPending < kStepQueueMax) g_stepsPending++;
    g_phaseAccum = 0;
  } else if (g_phaseAccum <= -kPhasesPerDetent) {
    if (g_stepsPending > -kStepQueueMax) g_stepsPending--;
    g_phaseAccum = 0;
  }
}

// ======================== 按键扫描 ========================
enum class ButtonEvent : uint8_t { None, Click, LongPress };

static ButtonEvent scanButton() {
  static bool     lastRaw    = HIGH;
  static bool     stable     = HIGH;
  static unsigned long lastChange = 0;

  bool raw = digitalRead(PIN_ENC_SW);  // PULLUP: 按下=LOW
  unsigned long now = millis();

  // 消抖
  if (raw != lastRaw) {
    lastChange = now;
    lastRaw = raw;
    return ButtonEvent::None;
  }
  if (now - lastChange < kDebounceMs) return ButtonEvent::None;

  // 状态已稳定
  bool prev = stable;
  stable = raw;

  // 释放沿检测
  if (prev == LOW && stable == HIGH) {  // 松开
    unsigned long held = now - lastChange;
    return (held >= kLongPressMs) ? ButtonEvent::LongPress : ButtonEvent::Click;
  }
  return ButtonEvent::None;
}

// ======================== 初始化 ========================
void setup() {
  Serial.begin(115200);
  while (!Serial);  // 等待串口 (Leonardo 等原生 USB 设备)

  // 配置引脚
  pinMode(PIN_ENC_A,  INPUT_PULLUP);
  pinMode(PIN_ENC_B,  INPUT_PULLUP);
  pinMode(PIN_ENC_SW, INPUT_PULLUP);
  pinMode(PIN_LED,    OUTPUT);

  // 读取初始状态
  g_encState = (digitalRead(PIN_ENC_A) ? 0x02 : 0x00)
             | (digitalRead(PIN_ENC_B) ? 0x01 : 0x00);

  // 挂载中断 (CHANGE = 双边沿, 实现 4x 解码)
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encoderISR, CHANGE);

  Serial.println(F("SIQ-02FVS1 Encoder Demo"));
  Serial.println(F("Turn encoder / press button"));
  Serial.print(F("Initial AB state: 0b"));
  Serial.println(g_encState, BIN);
}

// ======================== 主循环 ========================
static int32_t g_counter = 0;  // 计数器 (演示用途)

void loop() {
  // ---- 消费旋转步数 ----
  noInterrupts();
  int8_t pending = g_stepsPending;
  g_stepsPending = 0;
  interrupts();

  while (pending > 0) {
    g_counter++;
    pending--;
  }
  while (pending < 0) {
    g_counter--;
    pending++;
  }

  // ---- 扫描按键 ----
  ButtonEvent btn = scanButton();
  if (btn == ButtonEvent::Click) {
    Serial.println(F("[BTN] Short click"));
    g_counter = 0;  // 单击归零
  } else if (btn == ButtonEvent::LongPress) {
    Serial.println(F("[BTN] Long press"));
    digitalWrite(PIN_LED, !digitalRead(PIN_LED));  // 长按切换 LED
  }

  // ---- 打印状态 ----
  static int32_t lastPrinted = 0;
  if (g_counter != lastPrinted) {
    lastPrinted = g_counter;
    Serial.print(F("Counter: "));
    Serial.println(g_counter);
  }

  delay(1);  // 极短延时, 不丢脉冲
}
