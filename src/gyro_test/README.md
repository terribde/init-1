# MPU-6500 直行与静态测试

两种环境都使用 50 kHz I²C 和 115200 波特率的串口。

| PlatformIO 环境 | 上电后的行为 |
| --- | --- |
| `gyro_test` | 静止校准后自动启动双轮，持续直行 |
| `imu_only` | 只读取传感器，电机驱动保持待机 |

## 静态通信测试

选择 **imu_only → Upload and Monitor**。看到 `IMU ONLY | MOTOR OFF` 表示已进入 [纯传感器程序](imu_only.cpp)。D29 将 TB6612 保持在待机状态，固件未编入电机驱动。默认的 `megaatmega2560` 仍会行驶。

保留原来的供电和接线，让车静置几分钟。每秒一行，`samples` 为累计有效样本数，正常每秒约增加 100。`errors` 为累计 I²C 读取错误次数。`gyroZ_dps` 和 `accelZ_g` 分别是未校准的 Z 轴角速度和加速度。连续没有新数据时会尝试重新初始化，初始化失败计入 `init_failures`。整板复位会重新显示启动提示并清零计数。

此测试只能检查电机关闭时的通信稳定性。它不直接测量供电电压。若静置时仍有错误，检查模块供电、共地和 SDA/SCL。若仅电机转动时出现错误，优先检查供电波动、电机干扰和振动导致的接触不良。

本机模拟命令（在项目根目录编译一次后运行）

```powershell
g++ -std=c++11 -Wall -Wextra -Werror -Itest/gyro_sim -Iinclude src/mpu6500.cpp test/gyro_sim/imu_only_sim.cpp -o .pio/imu_only_sim.exe
& .\.pio\imu_only_sim.exe
```

## 直行测试

在 PlatformIO 选择 `gyro_test` 环境。默认工程仍为 `megaatmega2560`。
测试只用 MPU-6500 和 TB6612，不使用灰度传感器或超声波避障。

1. 将传感器水平固定在底盘上，SDA 接 D20，SCL 接 D21，与 Mega 共地。按模块规格供电，并检查 I²C 电平兼容性。程序根据重力方向自动识别正面或背面朝上。
2. 首次测试架空驱动轮。上传、上电和复位后均会自动开始一次测试，打开串口监视器也可能触发复位。
3. 保持车身静止约 2 秒。看到 `RUN` 后双轮持续前进，基础 PWM 在 0.8 秒内从 80 逐步升到 110，可在 [main.cpp](main.cpp) 顶部调整 `cruisePwm`。没有定时停车，发送小写 `x` 可停车。关闭串口不会发送停车指令。
4. 先核对两轮前进方向。架空时轻轻把车头向右转几度，右轮 PWM 应高于左轮。向左转时相反。确认方向后，在平坦空地上复位试跑。

串口每 100 ms 输出运行毫秒数、扣除零偏后的角速度、相对出发方向的角度、左轮 PWM 和右轮 PWM。向右为正。航向反馈不能测量横向位移。实车偏差取决于安装、路面、轮胎和电机。

出现 `STOP` 后不会自动重启。按提示检查传感器型号、接线、安装方向和静止状态，再复位。角度增益、积分增益和最大纠偏量在 [main.cpp](main.cpp) 顶部。

## 行驶时的 I²C 故障

初始化失败时，最多每隔 50 ms 重试一次，共 3 次。读取失败时按以下规则处理。

- `RETRY` 表示电机已停止，每隔 10 ms 重新读取，最多重试 3 次。重试期间仍可发送小写 `x` 停车。
- `I2C recovered` 表示连续收到两帧新数据。行驶中断后会自动从低速恢复，校准中断后会重新静止校准 2 秒。
- `STOP` 表示保持停车，需复位才能重新启动。重试仍失败、连续 50 ms 没有新数据、异常转动或收到 `x` 都会触发停车。记录最后几行轮速和完整的 `STOP` 消息。

| 串口提示 | 触发条件 |
| --- | --- |
| `I2C address NACK` | 发送设备地址时没有得到应答 |
| `I2C data NACK` | 写入寄存器地址时没有得到应答 |
| `I2C timeout` | Wire 等待超时，当前超时设置为 5 ms |
| `I2C short read` | 接收数据不足 15 字节 |
| `I2C bus error` | 其他总线传输错误 |

断电后检查共地、模块供电、D20/D21 插接和 I²C 电平。将电机线与传感器信号线分开。固定车身并架空车轮，在电机电源 VM 断开和接通两种情况下分别测试，每次改接前都先断电。仅接通 VM 时复现，优先检查电机启动造成的供电波动和干扰。可参考 [Pololu 电机干扰排查说明](https://www.pololu.com/docs/0J15/9)。

## 在项目根目录复现软件模拟

使用 PowerShell 和 G++，无需连接开发板。先编译一次固件以生成 `.pio` 目录。

```powershell
pio run -e gyro_test
g++ -std=c++11 -Wall -Wextra -Werror -Itest/gyro_sim -Iinclude -Iexperimental src/gyro_test/main.cpp src/mpu6500.cpp experimental/heading_control.cpp test/gyro_sim/sim.cpp -o .pio/gyro_sim.exe
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
foreach ($scenario in 'straight','init_retry','calibration_retry','recover_short','recover_bus','recover_timeout','retry_abort','flapping','left','right','inverted','wrong_id','moving','tilted','disconnect','data_nack','bus_error','tx_timeout','rx_timeout','short_read','stale','spin','abort') {
  & .\.pio\gyro_sim.exe $scenario
  if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
```

模拟器替换时钟、串口、I²C 和电机，运行实际的采样解码和控制代码。简化车模只用于回归测试。

寄存器及量程参考 [MPU-6500 寄存器手册](https://www.dessy.ru/include/images/ware/pdf/m/MPU-6500-Register-Map.pdf) 和 [TDK 产品规格书](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/mpu-6500-datasheet2.pdf)。
