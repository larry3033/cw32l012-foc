# CW32L012 无感 FOC 电调（FOC TEST / cw32minifoc）

基于原理图 `SCH_Schematic10_1-P1` 的 CW32L012C8U6 无感 FOC 固件。

- 默认：对齐 → 250 Hz 旋转 HFI（低速）→ 磁链闭环；HFI 前须确认本板电流采样、载波响应与转子角度
- 高速：**磁链观测器** + PLL
- 数学加速：**CORDIC** 做 sin/cos/atan2，**EAU** 做开方
- 5 kHz 中心对齐 PWM，2.5 kHz FOC（每 2 个 ADC EOS 执行一次控制步）
- A/B 相低侧 20 mΩ 采样，C 相重构
- 内部 OPA1/OPA2 组成 ×10 电流放大器
- EIDE/GCC + pyOCD 烧录

> **安全提示**
> 无 SWD 的纯串口测试步骤、命令表与故障处理见：[docs/serial_test.md](docs/serial_test.md)。
>
> 之前的电机发热说明电流环没有真正闭环：相电流采样读回接近 0，但功率级仍在输出电压。
> 在确认 `PB00/PB01` 的电流采样和 `RAU1/RBV1` 采样电阻正常之前，**不要起转**。
> 本版本默认 `APP_AUTO_START = 0`，上电后功率管保持关闭。

---

## 1. 引脚映射

| 功能 | MCU 引脚 | 外设/网络 | 说明 |
|---|---|---|---|
| A 相上桥 | PB05 | ATIM_CH1 | EG3033 HIN1 |
| A 相下桥 | PA15 | ATIM_CH1N | EG3033 LIN1 |
| B 相上桥 | PB06 | ATIM_CH2 | EG3033 HIN2 |
| B 相下桥 | PB03 | ATIM_CH2N | EG3033 LIN2 |
| C 相上桥 | PB07 | ATIM_CH3 | EG3033 HIN3 |
| C 相下桥 | PB04 | ATIM_CH3N | EG3033 LIN3 |
| A 相电流 | PB00 | ADC2_IN3 / OPA1OUT | 2.5 V + 10 × V(RAU1) |
| B 相电流 | PB01 | ADC2_IN4 / OPA2OUT | 2.5 V + 10 × V(RBV1) |
| 母线电压 | PA08 | ADC2_IN5 | 10 k / 1 k 分压，×11 |
| LED | PC13 | GPIO | 低电平点亮 |
| UART1 TX | PB12 | UART1_TXD | H3 pin 4 / MCU_TX1 |
| UART1 RX | PB11 | UART1_RXD | H3 pin 3 / MCU_RX1 |

OPA：

- OPA1：`INP2=PA06`、`INN2=PA07`、`OUT=PB00`，独立运放模式
- OPA2：`INP1=PA04`、`INN1=PA05`、`OUT=PB01`，独立运放模式

换算：

```text
Vout = 2.5 V + 10 × I × 0.020 Ω
I    = (Vout - 2.5 V) / (0.20 V/A)
Vbus = ADC × 5.0 / 4095 × 11
```

> PA08 属于 **ADC2_IN5**，不是 ADC1_IN10。本固件用 ADC2 的 IN3/IN4/IN5 一次序列采完 A/B/VBUS。
>
> 本板 A/B 采样电阻实际装配 **20 mΩ**（原理图上 `RBV1` 的 “50mR 1206” 标注与实物不符，以实测/装配为准）。

---

## 2. 控制结构

### 2.1 电流采样时刻

ATIM 中心对齐 PWM1 的高电平脉冲位于计数零点附近，低侧导通窗口位于 `ARR` 附近。
ADC2 只响应 `ATIM_OC4REFC` 的上升沿。`ATIM_CH4` 用内部 PWM2，在向上计数到 `ARR−1` 时产生一个上升沿，不再使用可能隔周期才出上升沿的 toggle：

```text
CNT:  0 ─────── ARR ─────── 0
高侧:  ON（脉冲居中于 0）
低侧:        ON（窗口居中于 ARR）
ADC:              ↑ 在 ARR 采样低侧 shunt
```

ADC 序列：`IA(PB00) -> IB(PB01) -> VBUS(PA08)`，ADC 时钟 48 MHz，`IC = -IA - IB`。

### 2.2 低速 HFI

- 在 α/β 轴注入旋转电压：`Vh = 0.40 V, fh = 250 Hz`（当前 FOC 频率下每载波周期约 10 个控制步）
- 同步解调：

```text
(iα + j iβ) · e^(+jθh)
```

- 以采样前已施加的载波为参考；用两段整周期平均等效的三角窗（默认 19 个 FOC 样本），消除标称 1 kHz / 2 kHz 混频残留，再以幅值、相位残差和连续窗口验证锁定。
- 对齐只是初始磁极分支的假设，不是 N/S 辨识。检查阶段保持对齐坐标系并将 `Id` 逐步归零；只在零偏置下仍可靠锁定才进入 HFI 闭环。起动未锁定且目标速度足够时从对齐角转 I/f；运行中失锁则停机。
- HFI 期间电流环使用约 250 Hz 低通的基波电流，避免抵消 1 kHz 注入。注入幅值未提高。

### 2.3 高速磁链观测器

```text
λα = ∫(vα - R·iα) dt      （1 Hz 泄漏，抑制积分漂移）
λβ = ∫(vβ - R·iβ) dt
ψα = λα - L·iα
ψβ = λβ - L·iβ
θflux = atan2(ψβ, ψα)
```

磁链积分使用由裁切后、量化后占空比和实测母线重建的电压，考虑名义 PWM 更新延迟，但未补偿死区、压降和实测延迟。交接前要求反电势证据以及源与磁链的角度、速度连续一致；交接时角度继续旋转，HFI 载波在幅值渐退时仍推进。未通过或途中失锁则关桥。

### 2.4 数学加速

`user/src/math_accel.c`：

- `math_sincos()`：CORDIC Q1.15，`X=cos(z), Y=sin(z)`，角度以 π 为单位
- `math_atan2()`：CORDIC Q1.15，先按 max(|x|,|y|) 归一化
- `math_sqrt()`：EAU 开方，输入放大 2^20，结果除以 2^10
- `math_hypot()`：归一化后 EAU 开方

上电自检结果放在：

```text
g_math_sin   ≈ 0.500
g_math_cos   ≈ 0.866
g_math_atan2 ≈ 0.524
g_math_sqrt  ≈ 1.414
```

实测已通过。

### 2.5 电流零点与 OPA 自零

CW32L012 内部 OPA 的失调校准结果会随时间缓慢漂移（实测空载零点约 10–20 ADC 码/分钟，约 60–120 mA 折算；每次复位后重新校准即回零）。因此固件不能只在启动时校零：

- **OPA 自零**：软件电平校准模式没有 `AZRUN` 完成标志，必须由调用方保持 `START` ≥ 10 µs 再 `Stop()`（参考 WHXY 例程用固定 `FirmwareDelay(100)`）。`board_opamp_zero()` 采用 1 ms 保持 + 1 ms 恢复，不再轮询 `AZRUN`（旧代码轮询会立刻退出，等于没校准）。
- **ADC 电流零点**：启动时取 256 次平均；`foc_rezero()` 在 PWM 关闭时执行“OPA 自零 + 256 次平均”并恢复 ADC 触发。
- **调用时机**：`foc_start()` 使能桥臂前必定先 `foc_rezero()`；主循环在 `IDLE` 状态每 2 s 复校一次。运行（PWM 开启）中不复校，长时运行的零点仍会缓慢变化，短时台架测试可忽略——与参考工程“每次启动前重校零”的策略一致。

### 2.6 控制循环时序

- `foc_step()` 在 ADC 中断里每 2 个 EOS 执行一次，名义 10 kHz（`FOC_DT=100 µs`）。实测 96 MHz 软浮点下完整一步约 **420 µs**（FOC 实际约 2.4 kHz，ADC EOS 约 4.8 kHz），远超 100 µs 预算。
- 因此与时间相关的计算（I/f 角度积分、磁链观测器积分/PLL、PI、斜坡、超时）改用 `board_step_dt()` 实测步长（SysTick 1 ms 计数，96 kHz 分辨率），不再假设 100 µs。否则实际转速只有命令值的约 1/4，磁链积分偏小约 4 倍，交接必然失败。
- 仍待解决：把 FOC 步进压到 100 µs 以内（定点化/减少浮点运算），才能恢复真正的 10 kHz 控制与 20 kHz 采样看门狗。当前台架固件在 ARM 构建里临时关闭了 ADC 节拍看门狗（主机测试仍保持原保护逻辑）。

---

## 3. 编译

```powershell
# 默认构建：启用 HFI，但不自动启动；上电后功率管保持关闭
powershell -ExecutionPolicy Bypass -File .\build.ps1

# 完整重建
powershell -ExecutionPolicy Bypass -File .\build.ps1 -Rebuild

# 兼容旧用法：显式构建 HFI 版（现在与默认参数相同）
powershell -ExecutionPolicy Bypass -File .\build.ps1 -Hfi
```

输出：

```text
build/gcc/foc_test.elf
build/gcc/foc_test.hex
build/gcc/foc_test.bin
```

EIDE 工程：`.eide/eide.yml`，工程名 `cw32l012_foc`，目标 `CW32L012C8`。

---

## 4. 烧录 / 调试

```powershell
pyocd flash -t cw32l012c8 --pack pack\WHXY.CW32L012_DFP.1.0.2.pack `
  -O connect_mode=halt -f 1M build\gcc\foc_test.elf

# 读芯片
pyocd cmd -t cw32l012c8 --pack pack\WHXY.CW32L012_DFP.1.0.2.pack `
  -O connect_mode=halt -f 1M -c "read32 0x001007E0"
```

### SWD 与 UART 接线

- **H1**（PA14/PA13、+5V、GND，无 NRST）：SWD 烧录/调试。固件不再把这两脚复用成 UART，因此上电后随时可以连 pyOCD。
- **H3**（+5V、GND、MCU_RX1=PB11、MCU_TX1=PB12）：UART1 控制台，115200 8N1，上电即输出启动信息和遥测。
- 如需 `connect_mode=under-reset`，可把调试器的 RESET 接到 MCU NRST（pin 7 / C10 上端）。

---

## 5. 被动采样诊断

```powershell
powershell -ExecutionPolicy Bypass -File .\build.ps1 -Bridge
```

`-Bridge` 保留原输出名 `build/gcc/bridge_test.elf`，但现在是**被动诊断**：复位不会开桥，任何 `start` 路径也不能开桥。旧的上电蜂鸣测试已退役，不要用旧蜂鸣固件接低阻电机。`status` 可读采样频率和故障；`probe` 只读取最近的电流及原始码，不施加电压。

---

## 6. 首次上电检查（务必按顺序）

1. **不接电机**，12 V 限流电源设为 0.5 A，给板上电。
2. 上电后看 UART（H3，115200 8N1），或 pyOCD 读 RAM：
   - `VBUS` 应约等于实际母线（12 V 输入读到约 11.9 V）
   - `IA/IB` 在 0 A 附近（约 ±10 mA），`eos/ms` 应稳定在约 20。若只显示约 10，固件会拒绝开桥。
3. 万用表测 `PB00`、`PB01` 对 GND：应约 **2.5 V**。
4. 保持 PWM 关闭，用独立已知电流校验 `RAU1`/`RBV1` 和 PB00/PB01 的换算，可用被动 `probe` 读码：
   - 0.5 A 时采样电阻两端约 **10 mV**
   - 1 A 时采样电阻两端约 **20 mV**
   - 放大倍数为 10 时，0.5 A 应使 PB00/PB01 相对零点偏移约 **0.10 V**
5. 如果 shunt 有电压但 PB00/PB01 不变，检查：
   - R15/R14、R21/R19 是否焊接
   - `AGND` 与 `GND` 之间的 R18 0 Ω 是否安装
   - PB00/PB01 是否被其他网络占用
6. 示波器验证低侧有效采样窗口、三路 PWM 同步生效及最坏 ISR 时间；分别验证复位、ADC 失联和故障时门极实测关断。内部 Break 用于 HardFault/LockUp，**不是比较器硬件过流保护**；板上硬件 OCP 未验证，禁止靠提高注入来试饱和。
7. 保留手动启动，电机固定且空载；确认电流正负方向和参数后才尝试 `start`。先验证默认 I/f 版本，再使用外部转子角参考确定表贴电机是否需要、且能否利用磁饱和获得可靠角度和极性。

### 历史实测记录（11 极对电机）

以下电流及 HFI 幅值是旧固件日志（当时按 50 mΩ 换算），不是当前 20 mΩ 参数下的实测。若来自同一块 20 mΩ 板且放大倍数不变，同一份原始 ADC 数据换算出的电流应是旧读数的 2.5 倍；实际比例仍应上台架校验。

历史电流采样记录：

```text
probe 线电压约 0.36 V：
  IA  ≈ +158 mA
  IB  ≈  -71 mA
  raw 1970 / 2095（零点约 2053）

3 声 50% 方波期间 ADC 原始值：
  IA min/max = 1156 / 3079
  IB min/max = 1216 / 3010
  对应约 ±2.2～2.5 A
```

关键修正：

1. `SystemCoreClockUpdate()` 是空壳，固定 4 MHz；已显式写 96 MHz，否则 SysTick/UART 快 24 倍。
2. `OPA_AutoZeroSoft_Start()` 后必须 `OPA_AutoZeroSoft_Stop()`；否则 OPA 卡在校零状态，输出不随 shunt 变化。

FOC 启动测试：

```text
状态曾到 HFI_CHECK / HFI_RUN，MOE=1
随后 fault=2（VBUS 欠压）
VBUS 从 11.9 V 瞬间跌到约 4.4 V
```

旧版在 1 A 电源下的历史配置（本节不是当前参数）：

```c
MOTOR_CURRENT_LIMIT_A  1.50f
MOTOR_ALIGN_CURRENT_A  0.50f
MOTOR_IF_CURRENT_A     0.40f
HFI_ENABLE             1
HFI_VOLTAGE_V          0.40f
VBUS_UV_FAULT_ENABLE   0       // 忽略输入跌落
MOTOR_PHASE_SWAP       0
```

HFI 实测（好电源）：

```text
state = HFI_CHECK -> HFI_RUN -> BLEND -> RUN
hfi_conf ≈ 0.074 A（阈值 0.008 A）
HFI 速度到约 20 Hz 后切磁链
RUN 后 3 秒稳定：
  omega ≈ 118 rad/s（约 103 RPM 机械）
  flux ≈ 0.00072 Wb
  IA ≈ -37 mA，IB ≈ +32 mA
  VBUS ≈ 11.9 V
  无过流/欠压
```

这些日志只能说明状态机完成了切换，不能证明 HFI 已锁定真角度或电机确实转动。若电机不转，应先用外部角度或转速参考验证估算，再检查：

- 电机 C 相是否真的接通（A-B/B-C/C-A 三组电阻是否一致）
- 电机是否被机械卡住
- 物理交换任意两根电机线，同时把 `MOTOR_PHASE_SWAP` 改回 0

---

## 7. 参数

`user/inc/params.h`：

```c
#define MOTOR_POLE_PAIRS            7
#define MOTOR_R_PHASE               5.5f      // 当前头文件值；须按实际绕组复测
#define MOTOR_L_PHASE               0.00081f  // 810 uH；须按实际绕组复测
#define MOTOR_FLUX_LINKAGE_WB       0.00257f  // 当前 bench 值；须由反电势验证
#define MOTOR_CURRENT_LIMIT_A       1.50f
#define MOTOR_ALIGN_CURRENT_A       0.50f
#define MOTOR_IF_CURRENT_A          0.40f
#define HFI_START_CURRENT_A         0.30f
```

极对数 7 是当前软件设置；仍需通过电机铭牌/反电势-转速关系确认实际电机确为 7 极对。以上 R/L/磁链仅为工程当前值，不应视为已验证的该电机参数。

HFI：

```c
#define HFI_VOLTAGE_V               0.40f
#define HFI_FREQUENCY_HZ            250.0f
#define HFI_CONF_MIN_A              0.006f
#define HFI_MAX_SPEED_HZ            20.0f
#define HFI_ANGLE_OFFSET_RAD        0.0f
```

- 用外部转子角参考标定 `HFI_ANGLE_OFFSET_RAD`；当前 HFI 解算是模 π 的，偏置不能代替磁极极性辨识。
- `hfi_conf` 幅值越过阈值不代表锁定。先确认采样、注入相位和负序解调，再决定是否需要饱和偏置；不要仅凭起转无力加大 `HFI_VOLTAGE_V`。
- 若无法在额定电流范围内测到随转子角度变化的稳定凸极响应，优先采用 I/f 起动后切观测器，或使用位置传感器。

磁链：

```c
#define FLUX_LEAK_HZ                1.0f
#define FLUX_PLL_KP                 250.0f
#define FLUX_PLL_KI                 4000.0f
#define FLUX_MIN_MAG_WB             0.0004f
```

`MOTOR_FLUX_LINKAGE_WB` 影响 HFI→磁链切换初值，可按反电动势实测修正。

---

## 8. UART 命令（H3，115200 8N1，上电即用）

```text
start            启动（先确认电流采样）
stop             停止，功率管关闭
clear            采样、母线和电流恢复后清除可恢复的故障，不开桥
status           打印状态、板级关断原因以及 ADC 序列频率
probe            PWM 关闭时只读最近的 IA/IB 及原始码，不开桥
speed 800        设置目标机械转速 RPM；0 滑行停机
+ / -            目标转速 ±100 RPM
help
```

遥测：

```text
st=... flt=... trip=... eos/ms=... ok=... rpm=... vbus=...mV ia=...mA ib=...mA
id=...mA iq=...mA hfi=...uA psi=...uWb
```

状态：

```text
0 IDLE
1 ALIGN
2 IF_RAMP
3 BLEND
4 RUN（磁链）
5 FAULT
6 HFI_CHECK
7 HFI_RUN
```

---

## 9. 故障码

| 值 | 含义 |
|---|---|
| 1 | 过流（任一相 ≥ `OCP_LIMIT_A`，逐 ADC 序列检查） |
| 2 | 母线过压或持续欠压（名义约 10 ms） |
| 3 | 磁链未通过交接验证或丢失 |
| 4 | 启动超时或 HFI 不可用/失锁 |
| 5 | ADC 上电校准失败或偏置不合理，查硬件后复位 |
| 6 | ADC 采样频率异常或失联，恢复后可 `clear` |
| 7 | 电流通道 ADC 贴轨 |
| 8 | 板级锁存，查看 `trip`，修复原因后复位 |

`trip`：0 无，1 ADC 超时，2 CORDIC，3 EAU，4 HardFault/LockUp，5 OPA，6 ATIM/时钟。固件正常启动时要求连续 3 个合格的 1 ms 采样窗口；运行中连续 2 个异常窗口关桥。默认 I/f 不支持低于磁链接管转速的正目标（默认需至少 137 RPM），这种请求按 0 滑行停机；HFI 实验版可在锁定的 HFI 状态尝试更低目标。

主机回归测试（Linux/WSL 或任意支持 C11 的 GCC 环境，在项目目录运行；硬件寄存器用桩替代）：

```sh
cc -std=c11 -O2 -Wall -Wextra -Werror -Itests/stubs -Iuser/inc tests/foc_host_test.c -lm -o /tmp/cw-foc-test
/tmp/cw-foc-test
```

同样可加 `-DHFI_ENABLE=1` 或 `-DBRIDGE_TEST` 检查实验/被动版本。主机测试覆盖假锁、磁链证据和交接超时、采样互锁、软件过流以及故障锁存；不能代替门极和 ADC 实测。

---

## 10. 文件结构

```text
user/inc/params.h        硬件/电机/控制参数
user/inc/board.h         BSP
user/inc/foc.h           FOC 状态与接口
user/inc/math_accel.h    CORDIC/EAU 封装
user/src/board.c         时钟、GPIO、OPA、ADC2、ATIM、LED
user/src/foc.c           HFI + 磁链 + 电流环 + SVPWM
user/src/math_accel.c    CORDIC/EAU
user/src/main.c          UART 命令、LED、状态机
user/src/uart.c          UART1 调试口
```

原理图见 `docs/schematic.png`。
