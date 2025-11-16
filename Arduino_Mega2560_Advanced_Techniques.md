# Arduino Mega 2560 高級編程技巧詳解
## 基於 Marlin 3D 打印機固件的深度分析

> 本文檔深入分析 Marlin 固件中應用的各種 Arduino Mega 2560 (ATmega2560) 高級編程技巧，這些技巧可應用於任何需要高性能、實時控制的 Arduino Mega 2560 專案。

---

## 目錄

1. [硬體定時器與中斷服務程序 (ISR)](#1-硬體定時器與中斷服務程序-isr)
2. [直接端口操作 (Fast I/O)](#2-直接端口操作-fast-io)
3. [步進馬達控制 - Bresenham 算法](#3-步進馬達控制---bresenham-算法)
4. [PID 溫度控制](#4-pid-溫度控制)
5. [PWM (脈衝寬度調變) 技術](#5-pwm-脈衝寬度調變-技術)
6. [EEPROM 持久化存儲](#6-eeprom-持久化存儲)
7. [高性能串口通訊](#7-高性能串口通訊)
8. [中斷優先級模擬](#8-中斷優先級模擬)
9. [內聯匯編優化](#9-內聯匯編優化)
10. [看門狗定時器](#10-看門狗定時器)
11. [Pin Change 中斷](#11-pin-change-中斷)
12. [原子操作與線程安全](#12-原子操作與線程安全)
13. [記憶體優化技巧](#13-記憶體優化技巧)

---

## 1. 硬體定時器與中斷服務程序 (ISR)

### 1.1 定時器配置

Arduino Mega 2560 擁有多個硬體定時器，Marlin 充分利用這些定時器實現精確的實時控制。

**文件位置**: `Marlin/src/HAL/AVR/timers.h`

```cpp
// 定時器頻率配置
#define HAL_TIMER_RATE          ((F_CPU) / 8)    // 2MHz 或 2.5MHz
#define STEPPER_TIMER_RATE      HAL_TIMER_RATE
#define STEPPER_TIMER_PRESCALE  8

// Timer1 用於步進電機控制 (CTC 模式)
void HAL_timer_start(const uint8_t timer_num, const uint32_t) {
  switch (timer_num) {
    case MF_TIMER_STEP:
      // 波形生成模式 = 0100 = CTC (Clear Timer on Compare Match)
      SET_WGM(1, CTC_OCRnA);

      // 輸出模式 = 00 (斷開)
      SET_COMA(1, NORMAL);

      // 設置預分頻器為 8，產生 2MHz 定時器頻率
      SET_CS(1, PRESCALER_8);

      // 初始化 ISR 為 122 Hz
      OCR1A = 0x4000;
      TCNT1 = 0;
      break;
  }
}
```

**關鍵技巧**:
- 使用 **CTC 模式** (Clear Timer on Compare Match) 實現精確的週期性中斷
- 預分頻器設置為 8，在 16MHz CPU 上產生 2MHz 定時器時鐘
- 動態調整 `OCR1A` 值來改變中斷頻率，實現變速控制

### 1.2 高性能 ISR 實現

**文件位置**: `Marlin/src/HAL/AVR/timers.h:120-190`

Marlin 使用**內聯匯編**實現超低延遲的 ISR 入口，最大延遲僅 **18 個 CPU 週期**：

```cpp
#define HAL_STEP_TIMER_ISR() \
extern "C" void TIMER1_COMPA_vect() __attribute__ ((signal, naked, used, externally_visible)); \
extern "C" void TIMER1_COMPA_vect_bottom() asm ("TIMER1_COMPA_vect_bottom") \
  __attribute__ ((used, externally_visible, noinline)); \
void TIMER1_COMPA_vect() { \
  __asm__ __volatile__ ( \
    A("push r16")                      /* 2 保存 R16 */ \
    A("in r16, __SREG__")              /* 1 獲取 SREG */ \
    A("push r16")                      /* 2 保存 SREG */ \
    A("lds r16, %[timsk0]")            /* 2 加載溫度定時器中斷掩碼 */ \
    A("push r16")                      /* 2 保存 TIMSK0 */ \
    A("andi r16,~%[msk0]")             /* 1 禁用溫度 ISR */ \
    A("sts %[timsk0], r16")            /* 2 設置新值 */ \
    A("lds r16, %[timsk1]")            /* 2 加載步進定時器中斷掩碼 */ \
    A("andi r16,~%[msk1]")             /* 1 禁用步進 ISR */ \
    A("sts %[timsk1], r16")            /* 2 設置新值 */ \
    // ... 保存更多寄存器
    A("call TIMER1_COMPA_vect_bottom") /* 調用實際處理函數 */ \
    // ... 恢復所有寄存器
    A("reti")                          /* 4 從中斷返回 */ \
  ); \
}
```

**關鍵技巧**:
- **naked 屬性**: 不生成函數序言和尾聲，完全手動控制
- **手動保存寄存器**: 只保存實際使用的寄存器，減少開銷
- **禁用低優先級中斷**: 在 ISR 中禁用溫度中斷，模擬中斷優先級
- **精確的週期計數**: 每條指令的週期數都被精確計算和註釋

**應用場景**:
- 高頻率步進電機控制 (可達 500kHz+)
- 實時音頻處理
- 高速數據採集
- 精密時序控制

---

## 2. 直接端口操作 (Fast I/O)

### 2.1 快速 I/O 宏定義

**文件位置**: `Marlin/src/HAL/AVR/fastio.h`

Arduino 的 `digitalWrite()` 函數很慢（約 50+ CPU 週期），Marlin 使用直接端口操作將其降低到 **1-2 個週期**：

```cpp
// 讀取引腳狀態 - 1 個週期
#define _READ(IO)  TEST(DIO ## IO ## _RPORT, DIO ## IO ## _PIN)

// 寫入引腳 (非原子操作) - 2 個週期
#define _WRITE_NC(IO,V) do{ \
  if (V) SBI(DIO ## IO ## _WPORT, DIO ## IO ## _PIN); \
  else   CBI(DIO ## IO ## _WPORT, DIO ## IO ## _PIN); \
}while(0)

// 原子寫入 (用於地址 >= 0x100 的端口)
#define _WRITE_C(IO,V) do{ \
  uint8_t port_bits = DIO ## IO ## _WPORT; \
  if (V) port_bits = ~port_bits; \
  DIO ## IO ## _RPORT = port_bits & _BV(DIO ## IO ## _PIN); \
}while(0)

// 自動選擇寫入方法
#define _WRITE(IO,V) do{ \
  if (&(DIO ## IO ## _RPORT) < (uint8_t*)0x100) \
    _WRITE_NC(IO,V); \
  else \
    _WRITE_C(IO,V); \
}while(0)

// 切換引腳狀態 - 1 個週期
#define _TOGGLE(IO)  (DIO ## IO ## _RPORT = _BV(DIO ## IO ## _PIN))

// 設置引腳模式
#define _SET_INPUT(IO)   CBI(DIO ## IO ## _DDR, DIO ## IO ## _PIN)
#define _SET_OUTPUT(IO)  SBI(DIO ## IO ## _DDR, DIO ## IO ## _PIN)

// 帶上拉電阻的輸入
#define SET_INPUT_PULLUP(IO)  do{ _SET_INPUT(IO); _WRITE(IO, HIGH); }while(0)
```

### 2.2 端口定義示例

**文件位置**: `Marlin/src/HAL/AVR/fastio/fastio_1280.h`

```cpp
// 引腳 13 (Arduino Mega LED) 的定義
#define DIO13_PIN    PINB7  // 引腳位
#define DIO13_RPORT  PINB   // 讀取端口
#define DIO13_WPORT  PORTB  // 寫入端口
#define DIO13_DDR    DDRB   // 方向寄存器
#define DIO13_PWM    &OCR0A // PWM 寄存器
```

### 2.3 性能對比

| 操作 | digitalWrite() | 直接端口操作 | 加速比 |
|------|----------------|--------------|--------|
| 寫入引腳 | ~50 週期 | 1-2 週期 | **25-50x** |
| 讀取引腳 | ~40 週期 | 1 週期 | **40x** |
| 切換引腳 | ~90 週期 | 1 週期 | **90x** |

**關鍵技巧**:
- **SBI/CBI 指令**: 單指令位操作，原子性且快速
- **編譯時地址檢查**: 自動選擇最優的寫入方法
- **宏展開**: 零運行時開銷，完全內聯

**應用場景**:
- 步進電機 STEP/DIR 信號生成
- 高速 SPI/I2C 位操作
- 精確時序控制
- 任何需要高速 GPIO 的場景

---

## 3. 步進馬達控制 - Bresenham 算法

### 3.1 Bresenham 算法原理

**文件位置**: `Marlin/src/libs/bresenham.h`

Bresenham 算法最初用於畫線，Marlin 將其用於**多軸同步運動控制**，實現完美的直線插補。

```cpp
template<typename T, typename Cfg>
class Bresenham {
private:
  static T divisor;              // 主軸步數（最長軸）
  static T value[Cfg::SIZE];     // 各軸當前位置
  static T dir[Cfg::SIZE];       // 各軸方向 (+1/-1)
  static T dividend[Cfg::SIZE];  // 各軸總步數
  static T counter[Cfg::SIZE];   // 累加器

public:
  // 初始化累加器為 -(divisor/2)，實現四捨五入
  FORCE_INLINE static void prime(const uint8_t index) {
    counter[index] = -(divisor / 2);
  }

  // 單步更新：累加器 += 步數
  FORCE_INLINE static bool tick1(const uint8_t index) {
    counter[index] += dividend[index];
    return counter[index] > 0;  // 溢出時需要步進
  }

  // 步進並重置累加器
  FORCE_INLINE static void tick(const uint8_t index) {
    if (tick1(index)) {
      value[index] += dir[index];  // 執行步進
      counter[index] -= divisor;   // 重置累加器
    }
  }
};
```

### 3.2 步進電機控制實現

**文件位置**: `Marlin/src/module/stepper.cpp`

```cpp
// 步進 ISR 主循環
void Stepper::isr() {
  // 獲取當前運動塊
  if (!current_block) {
    current_block = planner.get_current_block();
    if (!current_block) { pulse_cleanup(); return; }
  }

  // Bresenham 算法生成步進
  for (uint8_t i = 0; i < NUM_AXIS; i++) {
    counter[i] += current_block->steps[i];
    if (counter[i] > 0) {
      counter[i] -= current_block->step_event_count;
      // 生成步進脈衝
      PULSE_START(i);
      count_position[i] += count_direction[i];
      PULSE_STOP(i);
    }
  }

  // 更新加速度
  if (step_events_completed < accelerate_until) {
    // 加速階段
    MultiU24X32toH16(acc_step_rate, acceleration_time, current_block->acceleration_rate);
    acc_step_rate += current_block->initial_rate;
  }
  else if (step_events_completed > decelerate_after) {
    // 減速階段
    uint16_t step_rate = MultiU24X32toH16(acc_step_rate, deceleration_time, current_block->acceleration_rate);
    acc_step_rate = step_rate > final_rate ? step_rate : final_rate;
  }

  // 設置下一次 ISR 間隔
  HAL_timer_set_compare(STEP_TIMER_NUM, timer_count);
}
```

### 3.3 梯形速度曲線

```
速度
  ^
  |     /‾‾‾‾‾‾‾‾‾‾‾‾‾‾\
  |    /                  \
  |   /                    \
  |  /                      \
  | /________________________\___> 時間
    加速     勻速      減速
```

**關鍵技巧**:
- **整數運算**: 完全避免浮點運算，提高速度
- **梯形速度曲線**: 平滑加減速，減少振動
- **動態頻率調整**: 根據速度實時調整 ISR 頻率
- **多軸同步**: Bresenham 算法保證各軸完美同步

**應用場景**:
- CNC 機床控制
- 3D 打印機
- 繪圖儀
- 機器人運動控制

---

## 4. PID 溫度控制

### 4.1 PID 算法實現

**文件位置**: `Marlin/src/module/temperature.cpp`

PID (比例-積分-微分) 控制器是實現精確溫度控制的關鍵。

```cpp
// PID 參數結構
typedef struct {
  float Kp;  // 比例增益
  float Ki;  // 積分增益
  float Kd;  // 微分增益
  float Kc;  // 擠出補償 (可選)
  float Kf;  // 風扇補償 (可選)
} PID_t;

// PID 計算 (簡化版)
float Temperature::get_pid_output(const uint8_t e) {
  const float pid_error = target_temperature[e] - current_temperature[e];

  // P: 比例項
  float pid_output = temp_hotend[e].pid.Kp * pid_error;

  // I: 積分項 (累積誤差)
  temp_hotend[e].pid_integral += pid_error;
  LIMIT(temp_hotend[e].pid_integral, -PID_INTEGRAL_DRIVE_MAX, PID_INTEGRAL_DRIVE_MAX);
  pid_output += temp_hotend[e].pid.Ki * temp_hotend[e].pid_integral;

  // D: 微分項 (誤差變化率)
  const float pid_derivative = pid_error - temp_hotend[e].pid_last_error;
  temp_hotend[e].pid_last_error = pid_error;
  pid_output += temp_hotend[e].pid.Kd * pid_derivative;

  // 擠出補償 (根據擠出速度調整)
  #if ENABLED(PID_EXTRUSION_SCALING)
    pid_output += temp_hotend[e].pid.Kc * lpq_len;
  #endif

  LIMIT(pid_output, 0, PID_MAX);
  return pid_output;
}
```

### 4.2 PID 自動調諧

**文件位置**: `Marlin/src/module/temperature.cpp:816-966`

Marlin 實現了 **Ziegler-Nichols** 方法的自動 PID 調諧：

```cpp
void Temperature::PID_autotune(const celsius_t target, const heater_id_t heater_id,
                                const int8_t ncycles, const bool set_result) {
  float Ku, Tu;  // 臨界增益和週期

  // 階躍響應測試
  for (int cycle = 0; cycle < ncycles; cycle++) {
    // 加熱階段
    while (current_temp < target) {
      setTargetHotend(PID_MAX, heater_id);
      // 記錄溫度變化
    }

    // 冷卻階段
    while (current_temp > target) {
      setTargetHotend(0, heater_id);
      // 記錄溫度變化
    }

    // 計算振盪週期
    Tu = (t_high + t_low) / 1000.0;
  }

  // Ziegler-Nichols 公式
  Kp = 0.6 * Ku;
  Ki = 2.0 * Kp / Tu;
  Kd = Kp * Tu / 8.0;
}
```

**關鍵技巧**:
- **積分限幅**: 防止積分飽和
- **微分濾波**: 減少噪聲影響
- **自適應調諧**: 自動計算最優 PID 參數
- **前饋控制**: 根據擠出速度預先補償

**應用場景**:
- 3D 打印機溫度控制
- 加熱床控制
- 恆溫箱
- 任何需要精確溫度控制的系統

---

## 5. PWM (脈衝寬度調變) 技術

### 5.1 動態 PWM 頻率設置

**文件位置**: `Marlin/src/HAL/AVR/fast_pwm.cpp:114-194`

Marlin 實現了動態調整 PWM 頻率的功能，可根據需求設置不同頻率：

```cpp
void MarlinHAL::set_pwm_frequency(const pin_t pin, const uint16_t f_desired) {
  const Timer timer = get_pwm_timer(pin);
  const bool is_timer2 = timer.n == 2;
  const uint16_t maxtop = is_timer2 ? 0xFF : 0xFFFF;

  uint16_t res = 0xFF;     // 解析度 (TOP 值)
  uint8_t j = CS_NONE;     // 預分頻器索引
  uint8_t wgm = WGM_PWM_PC_8;  // 波形生成模式

  // 遍歷所有預分頻器，找到最接近目標頻率的配置
  constexpr uint16_t prescaler[] = { 1, 8, 32, 64, 128, 256, 1024 };

  for (uint8_t i = 0; i < COUNT(prescaler); ++i) {
    const uint32_t p = prescaler[i];

    // 計算 Fast PWM 模式的解析度
    const uint16_t res_fast_temp = (F_CPU) / (p * f_desired) - 1;
    const uint16_t f_fast_temp = (F_CPU) / (p * (1 + res_fast_temp));

    // 計算 Phase Correct PWM 模式的解析度
    const uint16_t res_pc_temp = (F_CPU) / ((p * f_desired) << 1);
    const uint16_t f_pc_temp = (F_CPU) / ((p * res_pc_temp) << 1);

    // 選擇誤差最小的模式
    if (abs(f_fast_temp - f_desired) < abs(f - f_desired)) {
      wgm = WGM_FAST_PWM_ICRn;
      f = f_fast_temp;
      res = res_fast_temp;
      j = i + 1;
    }
    else if (abs(f_pc_temp - f_desired) < abs(f - f_desired)) {
      wgm = WGM_PWM_PC_ICRn;
      f = f_pc_temp;
      res = res_pc_temp;
      j = i + 1;
    }
  }

  // 配置定時器
  _SET_WGMnQ(timer, wgm);      // 設置波形生成模式
  _SET_CSn(timer, j);          // 設置預分頻器
  _SET_ICRn(timer, res);       // 設置 TOP 值 (解析度)
}
```

### 5.2 PWM 佔空比設置

```cpp
void MarlinHAL::set_pwm_duty(const pin_t pin, const uint16_t v,
                              const uint16_t v_size, const bool invert) {
  const Timer timer = get_pwm_timer(pin);

  if (timer.isPWM && !timer.isProtected) {
    // 獲取當前 TOP 值
    const uint16_t top = timer.n == 2 ? *timer.OCRnQ[0] : *timer.ICRn;

    // 設置比較模式
    _SET_COMnQ(timer, timer.q, COM_CLEAR_SET + invert);

    // 縮放並設置 OCR 值
    _SET_OCRnQ(timer, timer.q, uint16_t(uint32_t(v) * top / v_size));
  }
}
```

### 5.3 PWM 模式對比

| 模式 | 頻率精度 | 解析度 | CPU 負載 | 應用 |
|------|----------|--------|----------|------|
| Fast PWM | 高 | 中 | 低 | 風扇、LED |
| Phase Correct PWM | 中 | 高 | 中 | 馬達驅動 |
| CTC | 最高 | 低 | 最低 | 步進控制 |

**關鍵技巧**:
- **動態頻率調整**: 根據應用選擇最優頻率
- **自動模式選擇**: 在精度和解析度間自動平衡
- **多定時器支持**: 支持 Timer0-5 的所有通道

**應用場景**:
- 風扇轉速控制 (25kHz 防止噪音)
- 加熱器功率控制 (低頻避免 EMI)
- LED 亮度控制
- 馬達速度控制

---

## 6. EEPROM 持久化存儲

### 6.1 EEPROM 讀寫優化

**文件位置**: `Marlin/src/HAL/AVR/eeprom.cpp`

EEPROM 寫入次數有限 (~100,000 次)，Marlin 採用多種優化策略：

```cpp
bool PersistentStore::write_data(int &pos, const uint8_t *value,
                                  size_t size, uint16_t *crc) {
  uint16_t written = 0;
  while (size--) {
    uint8_t * const p = (uint8_t * const)REAL_EEPROM_ADDR(pos);
    uint8_t v = *value;

    // 關鍵優化：只寫入已改變的字節！
    if (v != eeprom_read_byte(p)) {
      eeprom_write_byte(p, v);

      // 延遲以避免觸發看門狗
      if (++written & 0x7F) delay(2);
      else safe_delay(2);

      // 驗證寫入
      if (eeprom_read_byte(p) != v) {
        SERIAL_ECHO_MSG(STR_ERR_EEPROM_WRITE);
        return true;  // 寫入失敗
      }
    }

    // 更新 CRC 校驗和
    crc16(crc, &v, 1);
    pos++;
    value++;
  }
  return false;
}
```

### 6.2 EEPROM 讀取

```cpp
bool PersistentStore::read_data(int &pos, uint8_t *value, size_t size,
                                 uint16_t *crc, const bool writing) {
  do {
    const uint8_t c = eeprom_read_byte((uint8_t*)REAL_EEPROM_ADDR(pos));
    if (writing) *value = c;
    crc16(crc, &c, 1);  // 同時計算 CRC
    pos++;
    value++;
  } while (--size);
  return false;
}
```

**關鍵技巧**:
- **寫入前比較**: 只寫入改變的字節，延長 EEPROM 壽命
- **CRC 校驗**: 確保數據完整性
- **延遲防看門狗**: 避免長時間寫入觸發重啟
- **寫入後驗證**: 確保數據正確寫入

**數據存儲結構**:
```
[版本號][配置標誌][步進參數][PID參數][床面調平數據][CRC校驗]
```

**應用場景**:
- 保存用戶配置
- 存儲校準數據
- 床面調平網格
- 打印統計信息

---

## 7. 高性能串口通訊

### 7.1 環形緩衝區實現

**文件位置**: `Marlin/src/HAL/AVR/MarlinSerial.cpp`

Marlin 實現了高效的雙環形緩衝區（接收和發送），支持高速通訊：

```cpp
template<typename Cfg>
struct ring_buffer_r {
  volatile ring_buffer_pos_t head, tail;  // 頭尾指針
  uint8_t buffer[Cfg::RX_SIZE];           // 數據緩衝區
};

// 原子讀取頭指針 (接收 ISR 會修改它)
template<typename Cfg>
FORCE_INLINE typename MarlinSerial<Cfg>::ring_buffer_pos_t
MarlinSerial<Cfg>::atomic_read_rx_head() {
  if (Cfg::RX_SIZE > 256) {
    // 大緩衝區：連續讀取兩次直到值穩定
    ring_buffer_pos_t vold, vnew = rx_buffer.head;
    sw_barrier();  // 內存屏障
    do {
      vold = vnew;
      vnew = rx_buffer.head;
      sw_barrier();
    } while (vold != vnew);
    return vnew;
  }
  else {
    // 小緩衝區：8 位索引原子讀取
    return rx_buffer.head;
  }
}
```

### 7.2 接收 ISR

```cpp
template<typename Cfg>
FORCE_INLINE void MarlinSerial<Cfg>::store_rxd_char() {
  // 讀取狀態寄存器 (必須在讀取數據前)
  if (Cfg::DROPPED_RX && B_DOR && !++rx_dropped_bytes) --rx_dropped_bytes;
  if (Cfg::RX_OVERRUNS && B_DOR && !++rx_buffer_overruns) --rx_buffer_overruns;
  if (Cfg::RX_FRAMING_ERRORS && B_FE && !++rx_framing_errors) --rx_framing_errors;

  // 讀取接收數據
  uint8_t c = R_UDR;

  // 計算下一個頭指針位置
  ring_buffer_pos_t h = rx_buffer.head;
  ring_buffer_pos_t i = (h + 1) & (Cfg::RX_SIZE - 1);

  // 檢查緩衝區是否已滿
  if (i != atomic_read_rx_tail()) {
    rx_buffer.buffer[h] = c;  // 存儲數據
    rx_buffer.head = i;       // 更新頭指針
  }
  else {
    // 緩衝區已滿，丟棄數據
    if (!++rx_dropped_bytes) --rx_dropped_bytes;
  }
}
```

### 7.3 XON/XOFF 流控制

```cpp
// 軟件流控制狀態
enum XON_XOFF_STATE {
  XON_XOFF_CHAR_SENT = 0x80,  // XON/XOFF 已發送
  XON_XOFF_CHAR_MASK = 0x1F,  // 字符掩碼
  XON_CHAR  = 17,             // Ctrl-Q
  XOFF_CHAR = 19              // Ctrl-S
};

// 當緩衝區接近滿時發送 XOFF
if (available() >= RX_BUFFER_SIZE - 2) {
  if (!(xon_xoff_state & XON_XOFF_CHAR_SENT)) {
    write(XOFF_CHAR);
    xon_xoff_state |= XON_XOFF_CHAR_SENT | XOFF_CHAR;
  }
}
```

**關鍵技巧**:
- **環形緩衝區**: 高效的 FIFO 實現
- **原子操作**: 確保多線程安全
- **軟件流控**: XON/XOFF 防止數據丟失
- **錯誤統計**: 追蹤溢出、丟失、幀錯誤

**性能指標**:
- 支持高達 **500,000 baud**
- RX 緩衝區可配置 (128-2048 字節)
- TX 緩衝區可配置 (32-256 字節)
- ISR 延遲 < 20 CPU 週期

**應用場景**:
- G-code 命令接收
- 調試輸出
- 主機通訊
- 任何需要高速串口的場景

---

## 8. 中斷優先級模擬

### 8.1 AVR 中斷限制

AVR 架構**沒有硬體中斷優先級**，所有中斷優先級相同。Marlin 通過軟體技術模擬優先級。

**文件位置**: `Marlin/src/HAL/AVR/timers.h:108-115`

```cpp
/**
 * AVR 上沒有硬件中斷優先級和搶佔，所以這裡模擬它。
 * UART 具有最高優先級（否則字符會因 UART 溢出而丟失）。
 * 然後：步進電機、限位開關、溫度，最後是其他所有中斷。
 */
inline void HAL_timer_isr_prologue(const uint8_t) {}
inline void HAL_timer_isr_epilogue(const uint8_t) {}
```

### 8.2 優先級實現

在步進 ISR 中禁用低優先級中斷：

```cpp
void TIMER1_COMPA_vect() {
  // 1. 保存 SREG (狀態寄存器)
  __asm__ __volatile__ ("push r16");
  __asm__ __volatile__ ("in r16, __SREG__");
  __asm__ __volatile__ ("push r16");

  // 2. 禁用溫度 ISR (低優先級)
  __asm__ __volatile__ ("lds r16, %[timsk0]");
  __asm__ __volatile__ ("andi r16,~%[msk0]");  // 清除 OCIE0A
  __asm__ __volatile__ ("sts %[timsk0], r16");

  // 3. 禁用步進 ISR (防止重入)
  __asm__ __volatile__ ("lds r16, %[timsk1]");
  __asm__ __volatile__ ("andi r16,~%[msk1]");  // 清除 OCIE1A
  __asm__ __volatile__ ("sts %[timsk1], r16");

  // 4. 執行 ISR 主體
  // ...

  // 5. 恢復中斷
  __asm__ __volatile__ ("ori r16,%[msk1]");  // 重新啟用步進 ISR
  __asm__ __volatile__ ("cli");              // 禁用全局中斷
  __asm__ __volatile__ ("sts %[timsk1], r16");
  __asm__ __volatile__ ("sts %[timsk0], r16"); // 重新啟用溫度 ISR

  // 6. 恢復 SREG 並返回
  __asm__ __volatile__ ("pop r16");
  __asm__ __volatile__ ("out __SREG__, r16");
  __asm__ __volatile__ ("pop r16");
  __asm__ __volatile__ ("reti");
}
```

### 8.3 優先級層次

```
優先級從高到低：
1. UART RX/TX ISR        (不可被打斷，防止數據丟失)
2. 步進電機 ISR          (高優先級，禁用溫度 ISR)
3. 溫度讀取 ISR          (低優先級，可被步進 ISR 打斷)
4. 其他定時器 ISR        (最低優先級)
```

**關鍵技巧**:
- **手動禁用中斷**: 在高優先級 ISR 中禁用低優先級中斷
- **臨界區保護**: 使用 `cli()`/`sei()` 保護關鍵代碼
- **最小化 ISR 時間**: 減少被打斷的機會

**應用場景**:
- 實時運動控制 (步進電機)
- 關鍵數據接收 (串口)
- 多任務系統

---

## 9. 內聯匯編優化

### 9.1 Bezier 曲線計算優化

**文件位置**: `Marlin/src/module/stepper.cpp:1000-1200`

Marlin 使用 **AVR 匯編** 優化 Bezier 曲線計算，實現了**零浮點運算**的平滑加速：

```cpp
FORCE_INLINE int32_t Stepper::_eval_bezier_curve(const uint32_t curr_step) {
  uint8_t r0 = 0;
  uint8_t r2 = (curr_step) & 0xFF;
  uint8_t r3 = (curr_step >> 8) & 0xFF;
  uint8_t r4 = (curr_step >> 16) & 0xFF;
  uint8_t r1,r5,r6,r7,r8,r9,r10,r11;

  __asm__ __volatile(
    // 24x24 位無符號乘法取高 16 位
    A("lds %9,bezier_AV")       /* %9 = LO(AV) */
    A("mul %9,%2")              /* r1:r0 = LO(AV)*LO(curr_step) */
    A("mov %7,r1")              /* %7 = LO(AV)*LO(curr_step) >> 8 */
    A("clr %8")                 /* %8:%7 = LO(AV)*LO(curr_step) >> 8 */

    A("lds %10,bezier_AV+1")    /* %10 = MI(AV) */
    A("mul %10,%2")             /* r1:r0 = MI(AV)*LO(curr_step) */
    A("add %7,r0")
    A("adc %8,r1")              /* %8:%7 += MI(AV)*LO(curr_step) */

    // ... 更多優化的乘法累加

    /* %8:%7 = t (16 位) */

    // f = t * t (平方)
    A("mul %5,%7")              /* r1:r0 = LO(f) * LO(t) */
    A("mov %9,r1")
    A("clr %10")
    A("clr %11")
    A("mul %5,%8")              /* r1:r0 = LO(f) * HI(t) */
    A("add %9,r0")
    A("adc %10,r1")
    // ... 完整的 16x16 位乘法

    /* 結果在 %6:%5 */

    : "+r" (r2), "+d" (r3), "=r" (r4), "+r" (r5), "+r" (r6), "+r" (r7),
      "=r" (r8), "=r" (r9), "=r" (r10), "=d" (r11), "+r" (r12)
    :
    : "r0", "r1", "cc", "memory"
  );
}
```

### 9.2 匯編優化技巧

**為什麼使用匯編？**
1. **GCC 優化限制**: C 編譯器可能無法生成最優代碼
2. **精確控制**: 每個指令週期都可控
3. **避免浮點**: AVR 浮點運算極慢 (數百週期)
4. **寄存器分配**: 手動優化寄存器使用

**常用匯編指令**:
```asm
mul   r1, r2    ; 8x8 位乘法 -> r1:r0 (2 週期)
add   r1, r2    ; 8 位加法 (1 週期)
adc   r1, r2    ; 帶進位加法 (1 週期)
lds   r1, addr  ; 從內存加載 (2 週期)
sts   addr, r1  ; 存儲到內存 (2 週期)
mov   r1, r2    ; 寄存器移動 (1 週期)
clr   r1        ; 清零寄存器 (1 週期)
```

**性能提升**:
- Bezier 計算：**C 代碼 ~500 週期 → 匯編 ~100 週期** (5x 加速)
- 多步進：**C 代碼 ~200 週期 → 匯編 ~50 週期** (4x 加速)

**關鍵技巧**:
- **寄存器約束**: 使用 GCC 內聯匯編約束語法
- **clobber 列表**: 告訴編譯器哪些寄存器被修改
- **內存屏障**: 防止編譯器重排序
- **固定點運算**: 使用整數模擬浮點

**應用場景**:
- 高頻 ISR (每秒調用數萬次)
- 數學密集計算
- 時間關鍵代碼

---

## 10. 看門狗定時器

### 10.1 看門狗配置

**文件位置**: `Marlin/src/HAL/AVR/HAL.cpp:119-164`

看門狗定時器用於檢測系統卡死，自動重啟恢復：

```cpp
void MarlinHAL::watchdog_init() {
  #if ENABLED(WATCHDOG_DURATION_8S) && defined(WDTO_8S)
    #define WDTO_NS WDTO_8S   // 8 秒超時
  #else
    #define WDTO_NS WDTO_4S   // 4 秒超時
  #endif

  #if ENABLED(WATCHDOG_RESET_MANUAL)
    // 手動重置模式：觸發中斷而非直接重啟
    wdt_reset();
    cli();  // 禁用全局中斷
    _WD_CONTROL_REG = _BV(_WD_CHANGE_BIT) | _BV(WDE);
    _WD_CONTROL_REG = _BV(WDIE) | (WDTO_NS & 0x07) | ((WDTO_NS & 0x08) << 2);
    sei();  // 重新啟用全局中斷
    wdt_reset();
  #else
    // 自動重啟模式
    wdt_enable(WDTO_NS);
  #endif
}
```

### 10.2 看門狗 ISR

```cpp
#if ENABLED(WATCHDOG_RESET_MANUAL)
  ISR(WDT_vect) {
    sei();  // 允許中斷驅動的串口
    SERIAL_ERROR_MSG(STR_WATCHDOG_FIRED);
    minkill();  // 安全關閉所有加熱器和電機
  }
#endif

// 必須至少每 4 秒調用一次
void MarlinHAL::watchdog_refresh() {
  wdt_reset();
}
```

### 10.3 看門狗使用策略

```cpp
void loop() {
  while (true) {
    // 主循環任務
    idle();                    // 處理後台任務
    planner.buffer_line(...);  // 添加運動指令

    // 定期重置看門狗
    watchdog_refresh();  // <-- 關鍵！
  }
}
```

**超時處理流程**:
```
主程序卡死
    ↓
4-8 秒無 watchdog_refresh()
    ↓
看門狗觸發
    ↓
[手動模式] ISR 安全關閉 → 無限循環
[自動模式] 直接硬件重啟
```

**關鍵技巧**:
- **選擇合適的超時時間**: 太短誤報，太長無法及時恢復
- **手動模式更安全**: 在重啟前關閉加熱器
- **定期刷新**: 在長時間操作中定期調用

**應用場景**:
- 防止程序卡死
- 檢測無限循環
- 提高系統可靠性

---

## 11. Pin Change 中斷

### 11.1 Pin Change 中斷原理

**文件位置**: `Marlin/src/HAL/AVR/endstop_interrupts.h`

Arduino Mega 2560 有 **24 個外部中斷引腳**，但只有 8 個真正的外部中斷 (INT0-7)。其餘引腳使用 **Pin Change 中斷 (PCINT)**。

```cpp
// Pin Change 中斷向量 (所有引腳共享)
void endstop_ISR() { endstops.update(); }

// PCINT0 向量 (引腳 10-13, 50-53)
#ifdef PCINT0_vect
  ISR(PCINT0_vect) { endstop_ISR(); }
#endif

// PCINT1 向量 (引腳 14-15)
#ifdef PCINT1_vect
  ISR(PCINT1_vect, ISR_ALIASOF(PCINT0_vect));  // 別名，共享處理函數
#endif

// PCINT2 向量 (引腳 62-69)
#ifdef PCINT2_vect
  ISR(PCINT2_vect, ISR_ALIASOF(PCINT0_vect));
#endif
```

### 11.2 Pin Change 中斷設置

```cpp
// 為引腳設置 Pin Change 中斷
void pciSetup(const int8_t pin) {
  if (digitalPinHasPCICR(pin)) {
    // 啟用引腳掩碼
    SBI(*digitalPinToPCMSK(pin), digitalPinToPCMSKbit(pin));

    // 清除待處理的中斷
    SBI(PCIFR, digitalPinToPCICRbit(pin));

    // 啟用中斷組
    SBI(PCICR, digitalPinToPCICRbit(pin));
  }
}
```

### 11.3 限位開關中斷配置

```cpp
void setup_endstop_interrupts() {
  #define _ATTACH(P) attachInterrupt(digitalPinToInterrupt(P), endstop_ISR, CHANGE)

  #if USE_X_MIN
    #if (digitalPinToInterrupt(X_MIN_PIN) != NOT_AN_INTERRUPT)
      _ATTACH(X_MIN_PIN);  // 使用外部中斷
    #else
      static_assert(digitalPinHasPCICR(X_MIN_PIN),
                    "X_MIN_PIN is not interrupt-capable.");
      pciSetup(X_MIN_PIN);  // 使用 Pin Change 中斷
    #endif
  #endif

  // 其他軸的配置...
}
```

### 11.4 PCINT 引腳映射 (Arduino Mega 2560)

| PCINT 組 | 引腳範圍 | 寄存器 | 應用 |
|----------|----------|--------|------|
| PCINT0 | 10-13, 50-53 | PCMSK0 | SPI, 限位開關 |
| PCINT1 | 14-15 | PCMSK1 | Y 軸限位 (RAMPS) |
| PCINT2 | 62-69 | PCMSK2 | 擴展引腳 |

**關鍵技巧**:
- **自動回退**: 優先使用外部中斷，不可用時使用 PCINT
- **共享 ISR**: 多個引腳共享一個中斷向量
- **邊緣檢測**: 軟體實現上升/下降沿檢測

**應用場景**:
- 限位開關檢測
- 旋轉編碼器
- 按鈕輸入
- 任何需要中斷的 GPIO

---

## 12. 原子操作與線程安全

### 12.1 原子讀取環形緩衝區

**文件位置**: `Marlin/src/HAL/AVR/MarlinSerial.cpp:67-87`

在 AVR 上，多字節變量的讀寫不是原子的，需要特殊處理：

```cpp
// 原子讀取 RX 頭指針 (ISR 會修改它)
template<typename Cfg>
FORCE_INLINE typename MarlinSerial<Cfg>::ring_buffer_pos_t
MarlinSerial<Cfg>::atomic_read_rx_head() {
  if (Cfg::RX_SIZE > 256) {
    // 16 位索引：非原子！需要特殊處理
    ring_buffer_pos_t vold, vnew = rx_buffer.head;
    sw_barrier();  // 軟件內存屏障

    do {
      vold = vnew;
      vnew = rx_buffer.head;  // 再次讀取
      sw_barrier();
    } while (vold != vnew);  // 直到兩次讀取值相同

    return vnew;
  }
  else {
    // 8 位索引：原子讀取
    return rx_buffer.head;
  }
}
```

### 12.2 原子寫入

```cpp
// 原子設置 RX 尾指針
template<typename Cfg>
FORCE_INLINE void MarlinSerial<Cfg>::atomic_set_rx_tail(ring_buffer_pos_t value) {
  if (Cfg::RX_SIZE > 256) {
    // 1. 先存儲到備份
    rx_tail_value_backup = value;
    sw_barrier();

    // 2. 設置不穩定標誌
    rx_tail_value_not_stable = true;
    sw_barrier();

    // 3. 更新真實值
    rx_buffer.tail = value;
    sw_barrier();

    // 4. 清除不穩定標誌
    rx_tail_value_not_stable = false;
    sw_barrier();
  }
  else
    rx_buffer.tail = value;  // 8 位：原子操作
}

// ISR 中的原子讀取
template<typename Cfg>
FORCE_INLINE typename MarlinSerial<Cfg>::ring_buffer_pos_t
MarlinSerial<Cfg>::atomic_read_rx_tail() {
  if (Cfg::RX_SIZE > 256) {
    // 如果正在更新，返回備份值
    if (rx_tail_value_not_stable)
      return rx_tail_value_backup;
  }
  return rx_buffer.tail;
}
```

### 12.3 臨界區保護

```cpp
// 方法 1: 禁用全局中斷
#define CRITICAL_SECTION_START()  cli()
#define CRITICAL_SECTION_END()    sei()

void critical_operation() {
  CRITICAL_SECTION_START();
  // 臨界區代碼
  shared_variable++;
  CRITICAL_SECTION_END();
}

// 方法 2: 保存和恢復中斷狀態
#define CRITICAL_SECTION_START_SAVE(state)  do { state = SREG; cli(); } while(0)
#define CRITICAL_SECTION_END_RESTORE(state) do { SREG = state; } while(0)

void safer_critical_operation() {
  uint8_t sreg_backup;
  CRITICAL_SECTION_START_SAVE(sreg_backup);
  // 臨界區代碼
  shared_variable++;
  CRITICAL_SECTION_END_RESTORE(sreg_backup);
}

// 方法 3: 禁用特定中斷
void partial_critical_operation() {
  DISABLE_STEPPER_DRIVER_INTERRUPT();  // 只禁用步進中斷
  // 臨界區代碼
  motor_position++;
  ENABLE_STEPPER_DRIVER_INTERRUPT();
}
```

### 12.4 內存屏障

```cpp
// 軟件內存屏障 - 防止編譯器重排序
#define sw_barrier() asm volatile("": : :"memory");

// 示例：確保寫入順序
void write_sequence() {
  flag = false;
  sw_barrier();  // 保證 flag 先寫入
  data = new_value;
  sw_barrier();  // 保證 data 後寫入
  flag = true;
}
```

**關鍵技巧**:
- **8 位操作是原子的**: AVR 是 8 位架構
- **16/32 位需要保護**: 使用雙讀取檢查或臨界區
- **備份策略**: 用於高頻 ISR 和主程序間通訊
- **內存屏障**: 防止編譯器優化破壞順序

**應用場景**:
- ISR 和主程序間的數據交換
- 多字節變量的安全讀寫
- 環形緩衝區實現

---

## 13. 記憶體優化技巧

### 13.1 PROGMEM - 將常量存儲在 Flash

Arduino Mega 2560 有 **256KB Flash** 但只有 **8KB SRAM**，使用 `PROGMEM` 將常量存入 Flash：

```cpp
// 溫度查找表存儲在 Flash (節省 ~2KB SRAM)
const short temptable_1[][2] PROGMEM = {
  {   1, 841 },
  {  11, 255 },
  {  21, 199 },
  // ... 數百個條目
};

// 讀取 PROGMEM 數據
#define PGM_RD_W(x)   pgm_read_word(&x)

celsius_t raw_to_celsius(const uint16_t raw) {
  for (uint8_t i = 0; i < COUNT(temptable_1); i++) {
    if (PGM_RD_W(temptable_1[i][0]) > raw)
      return PGM_RD_W(temptable_1[i][1]);
  }
  return 0;
}
```

### 13.2 字符串優化

```cpp
// 錯誤：字符串在 SRAM (浪費內存)
Serial.println("Temperature error!");

// 正確：F() 宏將字符串存入 Flash
Serial.println(F("Temperature error!"));

// 更好：使用 PSTR 和格式化輸出
SERIAL_ECHOPGM("Temp: ");
SERIAL_ECHO(temp);
SERIAL_ECHOLNPGM(" C");
```

### 13.3 位域 (Bit Fields)

```cpp
// 傳統方法：8 個布爾值 = 8 字節
bool flag1, flag2, flag3, flag4, flag5, flag6, flag7, flag8;

// 位域：8 個布爾值 = 1 字節！
struct {
  uint8_t flag1 : 1;
  uint8_t flag2 : 1;
  uint8_t flag3 : 1;
  uint8_t flag4 : 1;
  uint8_t flag5 : 1;
  uint8_t flag6 : 1;
  uint8_t flag7 : 1;
  uint8_t flag8 : 1;
} flags;

// 或使用位掩碼
#define FLAG1 (1 << 0)
#define FLAG2 (1 << 1)
uint8_t flags = 0;
flags |= FLAG1;  // 設置
flags &= ~FLAG2; // 清除
if (flags & FLAG1) { }  // 測試
```

### 13.4 條件編譯

```cpp
// 只編譯需要的功能
#if ENABLED(AUTO_BED_LEVELING)
  void auto_bed_level() {
    // 只有啟用時才佔用 Flash/RAM
  }
#endif

// 三元條件宏 - 編譯時決定
#define TERN(O, A, B...) _TERN(_ENA_1(O), A, B)
#define TERN_(O, A) TERN(O, A, )

// 示例：根據配置選擇值
constexpr uint8_t buffer_size = TERN(LARGE_BUFFER, 256, 64);
```

### 13.5 內存使用監控

```cpp
// 計算可用 RAM
extern "C" {
  extern char __bss_end;
  extern char __heap_start;
  extern void* __brkval;

  int freeMemory() {
    int free_memory;
    if ((int)__brkval == 0)
      free_memory = ((int)&free_memory) - ((int)&__bss_end);
    else
      free_memory = ((int)&free_memory) - ((int)__brkval);
    return free_memory;
  }
}

void check_memory() {
  SERIAL_ECHOPGM("Free RAM: ");
  SERIAL_ECHO(freeMemory());
  SERIAL_ECHOLNPGM(" bytes");
}
```

**記憶體佈局**:
```
0x0000 ┌───────────────┐
       │ 寄存器 (256B) │
0x0100 ├───────────────┤
       │ I/O (160B)    │
0x0200 ├───────────────┤
       │ SRAM (8KB)    │
       │ ┌───────────┐ │
       │ │ .data     │ │ <- 已初始化全局變量
       │ ├───────────┤ │
       │ │ .bss      │ │ <- 未初始化全局變量
       │ ├───────────┤ │
       │ │ Heap ↓    │ │ <- 動態分配 (malloc)
       │ │           │ │
       │ │    Free   │ │
       │ │           │ │
       │ │ Stack ↑   │ │ <- 局部變量 + ISR 棧
       │ └───────────┘ │
0x21FF └───────────────┘
```

**優化總結**:
| 技術 | 節省 | 應用 |
|------|------|------|
| PROGMEM | Flash→SRAM | 字符串、表格 |
| F() 宏 | ~50% | 調試信息 |
| 位域 | 8x | 標誌位 |
| 條件編譯 | 可變 | 可選功能 |

---

## 總結與最佳實踐

### Arduino Mega 2560 性能極限

| 指標 | 值 | 說明 |
|------|-----|------|
| CPU 頻率 | 16 MHz | 62.5ns/週期 |
| Flash | 256 KB | 程序存儲 |
| SRAM | 8 KB | 運行時內存 |
| EEPROM | 4 KB | 非易失性存儲 |
| GPIO 速度 | 8-16 MHz | 直接端口操作 |
| 定時器 | 6 個 | 16 位 x4, 8 位 x2 |
| 最快 ISR | ~1 µs | 16 CPU 週期 |
| 步進頻率 | 500 kHz+ | 優化後 |

### 核心技巧清單

✅ **性能優化**
- 使用直接端口操作替代 `digitalWrite()`
- 內聯匯編優化關鍵路徑
- 避免浮點運算，使用定點數
- 最小化 ISR 執行時間

✅ **內存管理**
- `PROGMEM` 存儲常量
- `F()` 宏優化字符串
- 位域壓縮布爾值
- 條件編譯剔除無用代碼

✅ **實時控制**
- 硬體定時器實現精確時序
- 中斷優先級模擬
- 無鎖環形緩衝區
- 原子操作保護共享數據

✅ **可靠性**
- 看門狗防止卡死
- EEPROM CRC 校驗
- 串口流控防丟包
- 錯誤統計與恢復

### 應用模板

**高頻步進控制**:
```cpp
ISR(TIMER1_COMPA_vect) {
  WRITE(STEP_PIN, HIGH);  // 1 週期
  _delay_us(2);           // 脈衝寬度
  WRITE(STEP_PIN, LOW);   // 1 週期

  HAL_timer_set_compare(STEP_TIMER_NUM, next_interval);
}
```

**PID 溫度控制**:
```cpp
void temp_isr() {
  float error = target - current;
  integral += error * dt;
  float derivative = (error - last_error) / dt;

  float output = Kp*error + Ki*integral + Kd*derivative;
  analogWrite(HEATER_PIN, constrain(output, 0, 255));
}
```

**安全的多字節讀取**:
```cpp
uint16_t read_counter() {
  uint16_t val1, val2;
  do {
    val1 = counter;
    val2 = counter;
  } while (val1 != val2);
  return val1;
}
```

---

## 參考資源

### 官方文檔
- [ATmega2560 數據手冊](https://ww1.microchip.com/downloads/en/devicedoc/atmel-2549-8-bit-avr-microcontroller-atmega640-1280-1281-2560-2561_datasheet.pdf)
- [AVR Libc 文檔](https://www.nongnu.org/avr-libc/)
- [Arduino Mega 2560 參考](https://www.arduino.cc/en/Main/arduinoBoardMega2560)

### Marlin 固件
- [Marlin 官方網站](https://marlinfw.org/)
- [Marlin GitHub](https://github.com/MarlinFirmware/Marlin)
- [配置文檔](https://marlinfw.org/docs/configuration/configuration.html)

### 進階主題
- [AVR 內聯匯編](https://www.nongnu.org/avr-libc/user-manual/inline_asm.html)
- [Bresenham 算法](https://en.wikipedia.org/wiki/Bresenham%27s_line_algorithm)
- [PID 控制理論](https://en.wikipedia.org/wiki/PID_controller)

---

## 附錄：快速參考

### 常用宏定義

```cpp
// 位操作
#define SBI(reg, bit)  (reg |= _BV(bit))   // 設置位
#define CBI(reg, bit)  (reg &= ~_BV(bit))  // 清除位
#define TEST(reg, bit) (reg & _BV(bit))    // 測試位

// 臨界區
#define CRITICAL_SECTION_START()  cli()
#define CRITICAL_SECTION_END()    sei()

// 延遲
#define DELAY_CYCLES(n)  __builtin_avr_delay_cycles(n)
#define DELAY_US(us)     _delay_us(us)
#define DELAY_MS(ms)     _delay_ms(ms)

// 強制內聯
#define FORCE_INLINE  __attribute__((always_inline)) inline

// PROGMEM
#define PSTR(s)      (__extension__({static const char __c[] PROGMEM = (s); &__c[0];}))
#define PGM_RD_B(x)  pgm_read_byte(&x)
#define PGM_RD_W(x)  pgm_read_word(&x)
```

### 定時器寄存器速查

| 定時器 | 控制寄存器 | 比較寄存器 | 計數寄存器 | 中斷掩碼 |
|--------|-----------|-----------|-----------|---------|
| Timer0 | TCCR0A/B | OCR0A/B | TCNT0 | TIMSK0 |
| Timer1 | TCCR1A/B/C | OCR1A/B/C | TCNT1 | TIMSK1 |
| Timer2 | TCCR2A/B | OCR2A/B | TCNT2 | TIMSK2 |
| Timer3 | TCCR3A/B/C | OCR3A/B/C | TCNT3 | TIMSK3 |
| Timer4 | TCCR4A/B/C | OCR4A/B/C | TCNT4 | TIMSK4 |
| Timer5 | TCCR5A/B/C | OCR5A/B/C | TCNT5 | TIMSK5 |

---

**文檔版本**: 1.0
**基於**: Marlin 2.1.x (2025)
**作者**: 基於 Marlin 固件源碼分析
**授權**: GPL v3.0

本文檔所有技術均來自開源 Marlin 固件，可自由用於教育和開發目的。
