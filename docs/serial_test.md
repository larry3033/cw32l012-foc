# CW32L012 无感 FOC 电调 — 串口测试说明

本文档说明如何**只使用 UART 串口**（不依赖 SWD 调试器）完成上电检查、启动、调速、状态读取、停止和故障处理。

适用固件：`build/gcc/foc_test.elf`（当前参数见下文）。

---

## 1. 硬件连接

UART1 控制台固定在 H3 排针，与 SWD 的 H1 分开，因此串口测试时不需要连接 SWD。

| 项目 | 内容 |
|---|---|
| 串口 | UART1 |
| MCU_TX1 | PB12 → 接 USB-TTL 的 RX |
| MCU_RX1 | PB11 → 接 USB-TTL 的 TX |
| GND | 必须与 USB-TTL 共地 |
| 波特率 | 115200 |
| 数据格式 | 8N1，无流控 |
| IO 电平 | 建议 3.3 V TTL；先共地，不要把 5 V 直接灌入 RX |

其他接线：

- SWD H1 可以不接。
- 电机三相线接功率板 U/V/W。
- 12 V 限流电源按安全流程设置。

---

## 2. 安全注意事项

1. 首次上电**不接电机**，电源限流设到 0.5 A，确认串口 `status`、`probe` 正常。
2. 起转前确认：
   - 电机固定、空载、无桨叶；
   - `status` 中 `vbus` 正常（12 V 左右）；
   - `flt=0`；
   - `probe` 的 `ia/ib` 在 0 A 附近。
3. 本固件默认 `APP_AUTO_START=0`，上电后**不会自动开桥**，必须手动发送 `start`。
4. 运行中不要突然拔电机线；异常时优先发送 `stop`，或直接断电。
5. 当前 `RUN` 模式下持续有约 0.4 A 的旋转场电流，长时间静止/低速运行会发热，台架测试应有人在旁。

---

## 3. 上电后的串口输出

打开串口后会先看到启动信息，随后每 **200 ms** 输出一条遥测：

```text
CW32L012 sensorless FOC ESC
board: cw32minifoc / FOC TEST
PWM 5000 Hz, FOC 2500 Hz, HFI 250 Hz + flux observer (experimental)
Commands:
  start | stop | clear | status | probe
  speed <rpm>   set target (mechanical RPM; 0 coasts)
  + / -         target +/- 100 RPM
  help

st=0 flt=0 trip=0 eos/ms=5 ok=0 rpm=0 vbus=12480mV ia=0mA ib=0mA id=0mA iq=0mA hfi=0uA psi=0uWb
```

---

## 4. 串口命令表

所有命令以回车或换行结束（CR/LF 均可）。

| 命令 | 说明 | 典型返回 |
|---|---|---|
| `help` | 显示命令帮助 | `Commands: ...` |
| `status` | 立即打印一行状态 | `st=... flt=...` |
| `probe` | PWM 关闭时读取最近电流及原始 ADC 码 | `probe (PWM off) ia=... ib=... raw=.../...` |
| `start` | 按当前目标转速启动，先做电流零点复校 | `start` 或 `start refused: ...` |
| `stop` | 立即关桥停机 | `stop` |
| `clear` | 清除可恢复故障，不开桥 | `fault clear` 或 `clear refused: ...` |
| `speed <rpm>` | 设置机械目标转速 | `target=... rpm` |
| `+` | 目标转速 +100 RPM | `target=... rpm` |
| `-` | 目标转速 -100 RPM | `target=... rpm` |

注意：

- `start` 前必须确认 `flt=0`、ADC 正常、母线电压正常；否则会被拒绝。
- 故障锁存时先发送 `clear`；若 `trip` 非 0 或 `clear refused`，通常需要复位/断电重启。
- `probe` 只在 PWM 关闭、ADC 采样新鲜时有效。
- 在 `BLEND/RUN` 状态下，如果把目标设到约 343 RPM 以下，会被当作 `speed 0` 并停机；低速测试请在 `HFI_RUN` 状态下进行（例如先发 `speed 100` 再 `start`）。

---

## 5. 推荐测试流程

### 5.1 上电检查

```text
help
status
probe
```

检查：

- `flt=0`，`trip=0`
- `vbus` 约 12 V
- `eos/ms` 约 5
- `probe` 的 `ia/ib` 接近 0
- `raw` 约 2040/2067 附近（随板子零点略有差异）

### 5.2 100 RPM 低速 HFI 运行

```text
speed 100
start
status
```

预期：

```text
HFI_CHECK → HFI_RUN
```

100 RPM 低于当前交接点约 400 RPM，所以会一直停留在 `HFI_RUN`，使用旋转场驱动。

停止：

```text
stop
```

### 5.3 800 RPM 全流程

```text
speed 800
start
status
```

预期状态序列：

```text
ALIGN → HFI_CHECK → HFI_RUN → BLEND → RUN
```

当前参数下：

- 约 **400 RPM（46.67 Hz 电频率）** 进行 `BLEND` 交接；
- 约 1～2 秒后进入 `RUN`；
- 旋转场继续加速，直到达到 800 RPM 并保持；
- 遥测中 `rpm=800`、`flt=0`。

停止：

```text
stop
```

### 5.4 修改转速

运行中可以直接改目标：

```text
speed 600
speed 800
```

`+` / `-` 每次调整 100 RPM。

---

## 6. 遥测字段

周期遥测格式：

```text
st=%u flt=%u trip=%u eos/ms=%u ok=%u rpm=%d vbus=%umV ia=%dmA ib=%dmA id=%dmA iq=%dmA hfi=%uuA psi=%uuWb
```

| 字段 | 含义 |
|---|---|
| `st` | 状态码，见第 7 节 |
| `flt` | 故障码，见第 8 节 |
| `trip` | 板级锁存原因，见第 9 节 |
| `eos/ms` | ADC 序列频率（每 ms 的 EOS 数），正常约 5 |
| `ok` | 磁链观测器是否合格（0/1） |
| `rpm` | 转速（机械 RPM） |
| `vbus` | 母线电压，mV |
| `ia` / `ib` | A/B 相电流，mA |
| `id` / `iq` | d/q 轴电流，mA |
| `hfi` | HFI 置信度，uA |
| `psi` | 磁链估计值，uWb |

`status` 命令额外给出：

```text
st=... flt=... trip=... eos/ms=... ok=... rpm=... vbus=...mV ia=...mA ib=...mA id=...mA iq=...mA idref=...mA iqref=...mA
```

说明：

- 当前 `RUN` 阶段采用**旋转场驱动 + 磁链观测器监控**（`RUN_FIELD_MODE=1`），因此遥测里的 `rpm` 反映的是旋转场参考转速，而不是独立编码器测得的转速。
- `ok`、`psi` 可用于观察观测器质量；`ok` 偶发为 0 不影响当前旋转场控制，但说明观测器在该工况下不够稳定。
- `hfi` 低或跳动属于当前 HFI 估角在负载/运动下的正常现象；当前 HFI_RUN 不直接使用 HFI 角度换相。

---

## 7. 状态码

| 值 | 状态 | 说明 |
|---|---|---|
| 0 | IDLE | 空闲，桥臂关闭 |
| 1 | ALIGN | 对齐 |
| 2 | IF_RAMP | I/f 斜坡 |
| 3 | BLEND | 磁链交接 |
| 4 | RUN | 运行 |
| 5 | FAULT | 故障，桥臂关闭 |
| 6 | HFI_CHECK | HFI 初始锁定检查 |
| 7 | HFI_RUN | HFI 辅助旋转场低/中速运行 |

---

## 8. 故障码 `flt`

| 值 | 含义 |
|---|---|
| 0 | 无故障 |
| 1 | 过流 |
| 2 | 母线过压/持续欠压 |
| 3 | 磁链未通过交接验证或丢失 |
| 4 | 启动超时 / HFI 不可用 / 失速 |
| 5 | ADC 上电校准失败或偏置不合理 |
| 6 | ADC 采样频率异常或失联 |
| 7 | 电流通道贴轨 |
| 8 | 板级锁存，查看 `trip` |

处理：

```text
status
clear
```

若 `clear refused` 或 `trip` 非 0，复位板子后重试。

---

## 9. 板级 `trip`

| 值 | 含义 |
|---|---|
| 0 | 无 |
| 1 | ADC 超时 |
| 2 | CORDIC 异常 |
| 3 | EAU 异常 |
| 4 | HardFault/LockUp |
| 5 | OPA 异常 |
| 6 | ATIM/时钟异常 |

---

## 10. 当前固件参数（摘要）

| 参数 | 值 |
|---|---|
| 电机极对数 | 7 |
| 相电阻 `MOTOR_R_PHASE` | 5.61 Ω |
| 相电感 `MOTOR_L_PHASE` | 1.68 mH |
| 磁链 `MOTOR_FLUX_LINKAGE_WB` | 5.04 mWb |
| 电流限制 `MOTOR_CURRENT_LIMIT_A` | 0.60 A |
| PWM 频率 | 5 kHz |
| FOC 频率 | 2.5 kHz |
| HFI 频率 | 250 Hz |
| HFI 注入电压 | 0.40 V |
| 旋转场起动电流 | 0.40 A（d 轴） |
| HFI 交接点 `MOTOR_OBSERVER_MIN_HZ` | 46.6667 Hz ≈ 400 RPM |
| 转速斜坡 | 60 RPM/s |
| 默认目标转速 | 800 RPM |
| 自动启动 | 关闭（`APP_AUTO_START=0`） |

---

## 11. 当前已验证结果与限制

已验证：

- 100 RPM：`HFI_RUN` 稳定运行，无故障；
- 400 RPM 交接点：`HFI_RUN → BLEND → RUN` 正常；
- 800 RPM：进入 `RUN` 后稳定保持，约 20 秒测试无故障、无 PWM 限幅；
- `observer_ok` 在 800 RPM 下基本为 1，`psi` 约 5.5–6.5 mWb，`emag` 约 2.3–2.4 V。

已知限制：

- 900/1000 RPM 以上磁链观测器质量下降；
- 1500 RPM 在当前 12 V 母线、10%–90% 占空比限制和约 2 kHz FOC 控制频率下会失步停转/抖震；
- 当前 `RUN` 不是严格的磁链观测器速度闭环，而是旋转场驱动 + 观测器监控；如果要实现真正的观测器闭环全速域运行，需要进一步提高 FOC 控制频率、增加母线电压或改用更稳健的高速观测/换相方案。

---

## 12. 串口脚本示例（PowerShell）

将 `COM4` 替换为实际 USB-TTL 串口号：

```powershell
$sp = New-Object System.IO.Ports.SerialPort('COM4',115200,'None',8,'One')
$sp.ReadTimeout = 300
$sp.Open()

function Send-Cmd($cmd) {
    $sp.WriteLine($cmd)
    Start-Sleep -Milliseconds 300
    $sp.ReadExisting()
}

Send-Cmd "status"
Send-Cmd "probe"
Send-Cmd "speed 100"
Send-Cmd "start"
Start-Sleep -Seconds 2
Send-Cmd "status"
Send-Cmd "stop"
$sp.Close()
```

---

## 13. 相关文件

- `user/inc/params.h`：电机/控制参数
- `user/src/foc.c`：FOC、HFI、观测器、状态机
- `user/src/main.c`：UART 命令与遥测
- `user/src/board.c`：时钟、PWM、ADC、OPA
- `tools/onboard_check.py`：SWD 板载检查（开发用）
- `tools/hfi_run.py`：SWD 启动/采样脚本（开发用）
