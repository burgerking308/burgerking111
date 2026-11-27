# RM-2027 电控培训 · 第四次作业（duoji 工程）

> 姓名：**（填你的姓名）**　学号：**（填你的学号）**

## 一、作业内容

TIM2_CH1 输出 50Hz PWM 驱动 180° 型 SG90：0°→45°→90°→135°→180°，每点停 1 秒，循环；
OLED 显示三行、串口打印同样内容；进阶 A：两个按键 ±15°、限幅 0~180°、消抖 20ms。

**全部逻辑写在 `Core/Src/main.c` 里**（CubeMX 只负责生成 时钟 / TIM2 / GPIO 三个初始化函数），
`Core/Src/OLED.c` 是培训资料提供的显示驱动（软件 I²C，SCL=PB4、SDA=PB3）。

## 二、参数推导（PSC / ARR）

| 参数 | 值 | 推导 |
|---|---|---|
| 定时器时钟 | 72 MHz | TIM2 挂 APB1（36MHz），APB1 分频≠1 时定时器时钟硬件 ×2 |
| 1 个计数 | 1 µs | 让 CCR 数值直接等于脉宽微秒数 |
| PSC | 71 | \(72\text{MHz}/(71+1)=1\text{MHz}\) |
| ARR | 19999 | \(20\text{ms}/1\mu s = 20000\)，减 1 |

验算：\(\dfrac{72\text{MHz}}{72 \times 20000}=50\text{Hz}\)

角度换算：\(\text{CCR}=500+\text{angle}\times\dfrac{2000}{180}\)

两端留余量：角度限 2°~178°，CCR 再兜底限到 550~2450（0.5ms/2.5ms 是名义值，真实舵机行程更窄，顶限位会堵转发热）。

## 三、接线

| 器件 | 引脚 |
|---|---|
| 舵机信号 | PA0（TIM2_CH1） |
| 舵机电源 | 独立 5V ≥1A，GND 与板子共地（不能吃板子 5V） |
| OLED SCL / SDA | PB4 / PB3（3.3V 供电） |
| 按键 +15° / −15° | PA8 / PB10（另一端接 GND） |
| 串口 TX / RX | PA10 / PA9（115200 8N1） |

PB3/PB4 复位后是 JTAG 的 JTDO/NJTRST，`main.c` 里已调用 `__HAL_AFIO_REMAP_SWJ_NOJTAG()`。

## 四、显示与串口

```
TARGET: 000 DEG      Target=  0  CCR= 550  Pulse=0.550ms  Mode=AUTO
CCR: 0550 US
PULSE:0.550 MS
MODE: AUTO
```

## 五、编译与烧录

CLion 打开本目录的 `CMakeLists.txt`（Ninja + arm-none-eabi-gcc），Build 后产物在 `build/Debug/`：
`duoji.elf`（调试）、`duoji.bin`（烧录）。**本工程不生成 `.hex`。**

> 注意 `MX_TIM2_Init()` 只配置通道，不会启动 PWM；启动在 `main.c` 的 `Servo_Start()` 里，
> 少了 `HAL_TIM_PWM_Start()` 这一句，PA0 永远没有波形。

## 六、提交清单

- public 仓库 `RM-2027-电控培训-作业-姓名`（不要提交 `build/`、`.idea/`、`.cproject`、`.project`）
- 本 README（含 PSC/ARR 推导与两端取值理由）
- 串口截图 `docs/serial.png`
- 仓库链接 + 30 秒演示视频（舵机与 OLED 同画面）→ QQ 群「班级作业」
