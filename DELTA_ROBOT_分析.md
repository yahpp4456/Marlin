# Delta Robot 运动学计算与技巧详解

## 目录
1. [Delta Robot 基本原理](#delta-robot-基本原理)
2. [逆运动学 (Inverse Kinematics)](#逆运动学-inverse-kinematics)
3. [正运动学 (Forward Kinematics)](#正运动学-forward-kinematics)
4. [关键参数详解](#关键参数详解)
5. [G33 自动校准算法](#g33-自动校准算法)
6. [性能优化技巧](#性能优化技巧)
7. [配置与调试](#配置与调试)

---

## Delta Robot 基本原理

### 结构概述
Delta 机器人采用三个垂直塔架（Tower A、B、C）组成的并联结构：
- **Tower A (X)**: 位于 210° 角度（前左）
- **Tower B (Y)**: 位于 330° 角度（前右）
- **Tower C (Z)**: 位于 90° 角度（后中）

### 坐标系统
```
        C (90°)
        |
        |
   -----+-----
  /     |     \
 /      |      \
A       O       B
(210°)  中心  (330°)
```

### 核心组件
- **Delta Radius (R)**: 塔架到中心的水平距离
- **Diagonal Rod (L)**: 连接臂的长度
- **Delta Height (H)**: 床到原点的垂直距离
- **Effector**: 末端执行器（打印头）

---

## 逆运动学 (Inverse Kinematics)

### 数学原理
将笛卡尔坐标 (X, Y, Z) 转换为三个塔架的高度 (A, B, C)。

### 实现代码
```cpp
// 位置: Marlin/src/module/delta.h:75-82
#define DELTA_Z(V,T) V.z + SQRT(          \
  delta_diagonal_rod_2_tower[T] - HYPOT2( \
      delta_tower[T].x - V.x,             \
      delta_tower[T].y - V.y              \
    )                                     \
  )

#define DELTA_IK(V) delta.set(DELTA_Z(V, A_AXIS), DELTA_Z(V, B_AXIS), DELTA_Z(V, C_AXIS))
```

### 数学公式
对于每个塔架 i：
```
Z_i = Z_target + sqrt(L² - ((X_tower_i - X_target)² + (Y_tower_i - Y_target)²))
```

其中：
- `Z_i`: 塔架 i 的高度
- `L`: 对角臂长度
- `(X_tower_i, Y_tower_i)`: 塔架 i 的 XY 坐标
- `(X_target, Y_target, Z_target)`: 目标笛卡尔坐标

### 关键实现
```cpp
// 位置: Marlin/src/module/delta.cpp:113-125
void inverse_kinematics(const xyz_pos_t &raw) {
  #if HAS_HOTEND_OFFSET
    // Delta 热端偏移必须在笛卡尔空间中应用
    xyz_pos_t pos = {
      raw.x - hotend_offset[active_extruder].x,
      raw.y - hotend_offset[active_extruder].y,
      raw.z
    };
    DELTA_IK(pos);
  #else
    DELTA_IK(raw);
  #endif
}
```

### 性能考虑
**计算成本**: 每次移动需要 3 个平方根运算
- 在 Mega2560 上非常昂贵
- 带图形显示时会达到性能极限

---

## 正运动学 (Forward Kinematics)

### 数学原理
将三个塔架高度 (Z1, Z2, Z3) 转换回笛卡尔坐标 (X, Y, Z)。

### 算法: 三边测量法 (Trilateration)
基于 Wikipedia 的 [Trilateration](https://en.wikipedia.org/wiki/Trilateration) 算法。

### 实现步骤

#### 1. 建立新坐标系
```cpp
// 位置: Marlin/src/module/delta.cpp:165-173
// 创建沿新坐标系 X 轴的向量
const float p12[3] = {
  delta_tower[B_AXIS].x - delta_tower[A_AXIS].x,
  delta_tower[B_AXIS].y - delta_tower[A_AXIS].y,
  z2 - z1
};

// 获取向量幅度的倒数
d2 = sq(p12[0]) + sq(p12[1]) + sq(p12[2]);
inv_d = RSQRT(d2);  // 快速平方根倒数
```

#### 2. 创建单位向量
```cpp
// 位置: Marlin/src/module/delta.cpp:172-173
// 通过乘以幅度的倒数创建单位向量
ex[3] = { p12[0] * inv_d, p12[1] * inv_d, p12[2] * inv_d };
```

#### 3. 计算 Y 轴分量
```cpp
// 位置: Marlin/src/module/delta.cpp:176-192
// 获取从新系统原点到第三点的向量
p13[3] = {
  delta_tower[C_AXIS].x - delta_tower[A_AXIS].x,
  delta_tower[C_AXIS].y - delta_tower[A_AXIS].y,
  z3 - z1
};

// 使用点积找到此向量在 X 轴上的分量
i = ex[0] * p13[0] + ex[1] * p13[1] + ex[2] * p13[2];

// 减去 X 分量，只留下 Y
float ey[3] = { p13[0] - iex[0], p13[1] - iex[1], p13[2] - iex[2] };

// 转换为单位向量
j2 = sq(ey[0]) + sq(ey[1]) + sq(ey[2]);
inv_j = RSQRT(j2);
ey[0] *= inv_j; ey[1] *= inv_j; ey[2] *= inv_j;
```

#### 4. 计算 Z 轴（叉积）
```cpp
// 位置: Marlin/src/module/delta.cpp:195-200
// 单位 X 和单位 Y 的叉积是单位 Z
const float ez[3] = {
  ex[1] * ey[2] - ex[2] * ey[1],
  ex[2] * ey[0] - ex[0] * ey[2],
  ex[0] * ey[1] - ex[1] * ey[0]
};
```

#### 5. 计算最终坐标
```cpp
// 位置: Marlin/src/module/delta.cpp:204-213
Xnew = (delta_diagonal_rod_2_tower.a - delta_diagonal_rod_2_tower.b + d2) * inv_d * 0.5;
Ynew = ((delta_diagonal_rod_2_tower.a - delta_diagonal_rod_2_tower.c + sq(i) + j2) * 0.5 - i * Xnew) * inv_j;
Znew = SQRT(delta_diagonal_rod_2_tower.a - HYPOT2(Xnew, Ynew));

// 转换回原坐标系
cartes.set(
  delta_tower[A_AXIS].x + ex[0] * Xnew + ey[0] * Ynew - ez[0] * Znew,
  delta_tower[A_AXIS].y + ex[1] * Xnew + ey[1] * Ynew - ez[1] * Znew,
  z1 + ex[2] * Xnew + ey[2] * Ynew - ez[2] * Znew
);
```

---

## 关键参数详解

### M665: Delta 配置命令
```gcode
M665 L250.0 R124.0 H250.0 S200 X0.0 Y0.0 Z0.0 A0.0 B0.0 C0.0
```

| 参数 | 名称 | 说明 | 单位 |
|------|------|------|------|
| **L** | diagonal_rod | 对角连接臂长度 | mm |
| **R** | delta_radius | 塔架到中心的水平距离 | mm |
| **H** | delta_height | 床到原点的垂直距离 | mm |
| **S** | segments_per_second | 每秒分段数 | 段/秒 |
| **X** | tower_angle_trim.a | Tower A 角度修正 | 度 |
| **Y** | tower_angle_trim.b | Tower B 角度修正 | 度 |
| **Z** | tower_angle_trim.c | Tower C 角度修正 | 度 |
| **A** | diagonal_rod_trim.a | Tower A 臂长修正 | mm |
| **B** | diagonal_rod_trim.b | Tower B 臂长修正 | mm |
| **C** | diagonal_rod_trim.c | Tower C 臂长修正 | mm |

### M666: 端停调整
```gcode
M666 X0.0 Y0.0 Z0.0
```
调整各塔架的端停位置偏移。

### 参数重算函数
```cpp
// 位置: Marlin/src/module/delta.cpp:77-90
void recalc_delta_settings() {
  constexpr abc_float_t trt = DELTA_RADIUS_TRIM_TOWER;

  // 计算每个塔架的 XY 坐标
  delta_tower[A_AXIS].set(
    cos(RADIANS(210 + delta_tower_angle_trim.a)) * (delta_radius + trt.a),
    sin(RADIANS(210 + delta_tower_angle_trim.a)) * (delta_radius + trt.a)
  );
  delta_tower[B_AXIS].set(
    cos(RADIANS(330 + delta_tower_angle_trim.b)) * (delta_radius + trt.b),
    sin(RADIANS(330 + delta_tower_angle_trim.b)) * (delta_radius + trt.b)
  );
  delta_tower[C_AXIS].set(
    cos(RADIANS(90 + delta_tower_angle_trim.c)) * (delta_radius + trt.c),
    sin(RADIANS(90 + delta_tower_angle_trim.c)) * (delta_radius + trt.c)
  );

  // 预计算对角臂长度的平方
  delta_diagonal_rod_2_tower.set(
    sq(delta_diagonal_rod + delta_diagonal_rod_trim.a),
    sq(delta_diagonal_rod + delta_diagonal_rod_trim.b),
    sq(delta_diagonal_rod + delta_diagonal_rod_trim.c)
  );

  update_software_endstops(Z_AXIS);
  set_all_unhomed();
}
```

---

## G33 自动校准算法

### 概述
G33 是 Delta 机器人的自动校准命令，用于优化所有运动学参数。

### 命令格式
```gcode
G33 P7 V3 C0.01 F5
```

### 参数详解

| 参数 | 说明 | 范围 |
|------|------|------|
| **P** | 探测点数量 | 0-10 |
| **V** | 详细级别 | 0-3 |
| **C** | 校准精度 | > 0 |
| **F** | 强制迭代次数 | 1-30 |
| **R** | 减小探测半径 | > 0 |
| **T** | 禁用塔角校准 | 布尔 |
| **E** | 每点收回探针 | 布尔 |
| **O** | 使用探针偏移位置 | 布尔 |

### 探测点模式

#### P0: 仅归一化端停
```
不探测，只归一化端停和塔角修正
```

#### P1: 中心点 + 高度
```
    C (仅探测中心)
```

#### P2: 4点校准
```
      C
    /   \
   A     B
  (或 AB, BC, CA 对边)
```

#### P3-P10: 7点及更多
```
        C
       /|\
      / | \
    CA  |  BC
     \ CEN /
      \ | /
       \|/
    A--AB--B
```

### 校准矩阵

#### 自动调谐因子
```cpp
// 位置: Marlin/src/gcode/calibrate/G33.cpp:316-347
h_factor = auto_tune_h(dcr);  // 高度因子
r_factor = auto_tune_r(dcr);  // 半径因子
a_factor = auto_tune_a(dcr);  // 角度因子
```

#### 7点校准矩阵
```cpp
// 位置: Marlin/src/gcode/calibrate/G33.cpp:569-580
e_delta.set(
  (+Z2(__A) -Z1(__B) -Z1(__C) -Z2(_BC) +Z1(_CA) +Z1(_AB)) * h_factor + Z4(CEN),
  (-Z1(__A) +Z2(__B) -Z1(__C) +Z1(_BC) -Z2(_CA) +Z1(_AB)) * h_factor + Z4(CEN),
  (-Z1(__A) -Z1(__B) +Z2(__C) +Z1(_BC) +Z1(_CA) -Z2(_AB)) * h_factor + Z4(CEN)
);

r_delta = (+Z2(__A) +Z2(__B) +Z2(__C) +Z2(_BC) +Z2(_CA) +Z2(_AB) -Z12(CEN)) * r_factor;

if (towers_set) {
  t_delta.set(
    (+Z0(__A) -Z4(__B) +Z4(__C) +Z0(_BC) -Z4(_CA) +Z4(_AB) +Z0(CEN)) * a_factor,
    (+Z4(__A) +Z0(__B) -Z4(__C) +Z4(_BC) +Z0(_CA) -Z4(_AB) +Z0(CEN)) * a_factor,
    (-Z4(__A) +Z4(__B) +Z0(__C) -Z4(_BC) +Z4(_CA) +Z0(_AB) +Z0(CEN)) * a_factor
  );
}
```

### 标准差计算
```cpp
// 位置: Marlin/src/gcode/calibrate/G33.cpp:148-161
static float std_dev_points(float z_pt[NPP + 1], ...) {
  if (!_0p_cal) {
    float S2 = sq(z_pt[CEN]);
    int16_t N = 1;
    if (!_1p_cal) {
      LOOP_CAL_ACT(rad, _4p_cal, _4p_opp) {
        S2 += sq(z_pt[rad]);
        N++;
      }
      return LROUND(SQRT(S2 / N) * 1000.0f) * 0.001f + 0.00001f;
    }
  }
  return 0.00001f;
}
```

### 迭代收敛
```cpp
// 位置: Marlin/src/gcode/calibrate/G33.cpp:489-676
do {
  // 1. 探测所有点
  probe_calibration_points(z_at_pt, probe_points, dcr, ...);

  // 2. 计算标准差
  zero_std_dev = std_dev_points(z_at_pt, ...);

  // 3. 解算矩阵，更新参数
  delta_endstop_adj += e_delta;
  delta_radius += r_delta;
  delta_tower_angle_trim += t_delta;

  // 4. 重算设置
  recalc_delta_settings();

  // 5. 归一化角度
  LOOP_NUM_AXES(axis) delta_tower_angle_trim[axis] -= a_sum / 3.0f;

  // 6. 调整高度
  const float z_temp = _MAX(delta_endstop_adj.a, delta_endstop_adj.b, delta_endstop_adj.c);
  delta_height -= z_temp;
  LOOP_NUM_AXES(axis) delta_endstop_adj[axis] -= z_temp;

} while (zero_std_dev > calibration_precision && iterations < 31);
```

---

## 性能优化技巧

### 1. 计算优化

#### 使用快速平方根倒数
```cpp
// 使用 RSQRT 而不是 1/sqrt(x)
inv_d = RSQRT(d2);  // 比 1.0/sqrt(d2) 快
```

#### 预计算平方值
```cpp
// 位置: Marlin/src/module/delta.cpp:85-88
delta_diagonal_rod_2_tower.set(
  sq(delta_diagonal_rod + delta_diagonal_rod_trim.a),
  sq(delta_diagonal_rod + delta_diagonal_rod_trim.b),
  sq(delta_diagonal_rod + delta_diagonal_rod_trim.c)
);
```

#### 禁用不必要的偏移
```cpp
// delta.h:66-69 建议的优化
// - 禁用 home_offset (M206) 特性，移除最多 12 个浮点加法
// - 禁用 workspace_offset (G92) 特性
```

### 2. 分段优化

#### 动态分段计算
```cpp
// 位置: motion.cpp (Delta 特定)
// segments_per_second 控制曲线的平滑度
// 默认值: 200 段/秒
// 较低值: 更快但不够平滑
// 较高值: 更平滑但较慢
```

#### 配置示例
```cpp
#define DELTA_SEGMENTS_PER_SECOND 200  // 标准值
// 高速打印: 160-180
// 高精度: 220-250
```

### 3. 内存优化

#### 使用宏而非函数
```cpp
// 使用宏避免函数调用开销
#define DELTA_Z(V,T) V.z + SQRT(...)
#define DELTA_IK(V) delta.set(...)
```

#### 使用静态分配
```cpp
// 避免动态内存分配
abc_float_t delta_tower[3];  // 静态数组
```

### 4. 硬件优化建议

#### MCU 选择
- **最小**: ATmega2560 (Mega)
  - 基本功能，无高级特性
  - 禁用图形 LCD 以提高性能
- **推荐**: ARM 32位 (STM32, LPC1768)
  - 更快的浮点计算
  - 支持所有特性
- **最佳**: ARM Cortex-M7 (STM32F7)
  - 硬件浮点单元
  - 最高性能

#### 编译器优化
```ini
# platformio.ini
build_flags =
  -O3                    # 最高优化级别
  -ffast-math            # 快速数学运算
  -fno-rtti              # 禁用 RTTI
  -fno-exceptions        # 禁用异常
```

### 5. 运动规划优化

#### 前瞻规划
```cpp
// 增加规划缓冲区大小
#define BLOCK_BUFFER_SIZE 32  // 默认 16
```

#### 加加速度控制
```cpp
#define S_CURVE_ACCELERATION  // 启用 S 曲线加速
```

---

## 配置与调试

### 基本配置步骤

#### 1. Configuration.h 设置
```cpp
//===========================================================================
//============================== Delta 设置 ================================
//===========================================================================
#define DELTA

// 打印区域半径
#define PRINTABLE_RADIUS       140.0

// 对角臂长度 (中心对中心)
#define DELTA_DIAGONAL_ROD     250.0

// 床到原点的垂直距离
#define DELTA_HEIGHT           250.00

// 初始端停调整
#define DELTA_ENDSTOP_ADJ      { 0.0, 0.0, 0.0 }

// Delta 半径
#define DELTA_RADIUS           124.0

// 塔角修正
#define DELTA_TOWER_ANGLE_TRIM { 0.0, 0.0, 0.0 }

// 可选: 每个塔架的修正
//#define DELTA_RADIUS_TRIM_TOWER       { 0.0, 0.0, 0.0 }
//#define DELTA_DIAGONAL_ROD_TRIM_TOWER { 0.0, 0.0, 0.0 }
```

#### 2. 自动校准设置
```cpp
#define DELTA_AUTO_CALIBRATION
#define DELTA_CALIBRATION_DEFAULT_POINTS 7

// 可选: 无传感器探测
#define DELTA_SENSORLESS_PROBING
```

### 校准流程

#### 步骤 1: 手动粗调
```gcode
G28           ; 回零
G1 Z10        ; 移到 Z=10mm
M114          ; 报告位置
```

检查实际高度是否接近 10mm，如有偏差：
```gcode
M665 H245.0   ; 调整高度值
G28           ; 重新回零
```

#### 步骤 2: 检查水平度
在床的不同位置检查 Z 高度：
```gcode
G28
G1 X-70 Y0 Z10   ; 左侧
G1 X70 Y0 Z10    ; 右侧
G1 X0 Y70 Z10    ; 后侧
G1 X0 Y0 Z10     ; 中心
```

#### 步骤 3: 运行 G33 自动校准
```gcode
G28              ; 回零
G33 P7 V3        ; 7点校准，详细输出
```

观察输出：
```
Iteration : 01                  std dev:0.245
.Height:249.12  Radius:123.87
.    c:+0.05 x:-0.34 y:+0.12 z:+0.08
```

#### 步骤 4: 迭代优化
```gcode
G33 P7 V2 C0.01 F5  ; 5次强制迭代，精度 0.01mm
```

#### 步骤 5: 保存结果
```gcode
M500  ; 保存到 EEPROM
M503  ; 显示当前设置
```

### 高级校准技巧

#### 使用不同点数
```gcode
G33 P1   ; 仅中心高度
G33 P2   ; 4点快速校准
G33 P3   ; 7点标准校准
G33 P4   ; 7点 + 1个中间点
G33 P7   ; 7点 + 6个中间点 (49点)
G33 P10  ; 7点 + 14个中间点 (100点)
```

#### 减小探测半径
```gcode
G33 P7 R10  ; 减小半径 10mm
```

#### 仅校准端停
```gcode
G33 P2 T    ; 4点，禁用塔角
```

### 故障排除

#### 问题 1: 标准差不收敛
```
可能原因:
- 机械结构松动
- 臂长不一致
- 床面不平

解决方案:
1. 检查所有螺丝紧固
2. 手动测量臂长
3. 使用 P10 进行多点校准
```

#### 问题 2: 中心凹陷或凸起
```gcode
; 中心过高
M665 R123.5  ; 减小 delta_radius

; 中心过低
M665 R124.5  ; 增加 delta_radius
```

#### 问题 3: 一侧倾斜
```gcode
; 调整相应塔架的端停
M666 X+0.1  ; Tower A 抬高 0.1mm
M666 Y-0.1  ; Tower B 降低 0.1mm
```

### 测试打印

#### Bed Level Test
```gcode
G28
G29         ; 如果启用了床调平
G1 Z0.2 F300
G1 X-50 Y-50 ; 四角测试
G1 X50 Y-50
G1 X50 Y50
G1 X-50 Y50
G1 X0 Y0     ; 回中心
```

#### 校准立方体
打印 20mm 校准立方体，测量：
- XY 平面精度
- Z 轴精度
- 垂直度

---

## 高级主题

### 1. 温度补偿

温度变化会影响臂长和半径：
```cpp
// 可以添加温度补偿因子
float temp_compensation = (current_temp - 20.0) * 0.0001;
delta_diagonal_rod_compensated = delta_diagonal_rod * (1.0 + temp_compensation);
```

### 2. 非线性修正

对于机械非线性：
```cpp
// 可以使用查找表或多项式修正
float z_correction = a * sq(r) + b * r + c;
```

### 3. 实时调整

使用 Babystepping 进行实时微调：
```gcode
M290 Z0.05  ; 实时调整 Z +0.05mm
```

### 4. 自定义探测网格

创建自定义探测点：
```cpp
// 在 G33.cpp 中修改探测点数组
const xy_pos_t custom_points[] = {
  { 0, 0 },      // 中心
  { 50, 0 },     // 自定义点
  { -50, 0 },
  // ...
};
```

---

## 总结

### 关键要点

1. **逆运动学**: 每次移动需要 3 个平方根，计算密集
2. **正运动学**: 使用三边测量法，用于校准
3. **G33 校准**: 迭代最小化标准差，自动优化参数
4. **优化策略**:
   - 使用快速数学函数
   - 预计算常用值
   - 选择合适的 MCU
5. **调试流程**: 从粗调到精调，使用不同点数验证

### 代码位置参考

| 功能 | 文件 | 行号 |
|------|------|------|
| 逆运动学宏 | delta.h | 75-82 |
| 逆运动学函数 | delta.cpp | 113-125 |
| 正运动学 | delta.cpp | 165-214 |
| 参数重算 | delta.cpp | 77-90 |
| G33 校准 | G33.cpp | 388-684 |
| M665 配置 | M665.cpp | 48-62 |

### 推荐资源

1. [Marlin Delta 文档](https://marlinfw.org/docs/configuration/deltas.html)
2. [Delta Kinematics](https://en.wikipedia.org/wiki/Delta_robot)
3. [Trilateration](https://en.wikipedia.org/wiki/Trilateration)
4. [LVD-AC Delta 校准文档](https://github.com/LVD-AC/Marlin-AC/tree/1.1.x-AC/documentation)

---

**文档版本**: 1.0
**基于 Marlin 版本**: 2.1.x
**最后更新**: 2025-11-16
