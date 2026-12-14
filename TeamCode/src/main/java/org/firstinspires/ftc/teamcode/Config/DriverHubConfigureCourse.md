# Driver Hub 配置与上车检查教程

第一次拿到手台，先完成一件事：**让一号手柄控制正确的车，并能在需要时立即停下。** 如果队里的车昨天还能跑，今天只是换了操作手，先走第一节。只有更换硬件、重新接线或缺少配置时，才需要重新配置端口。

| 现在遇到的情况 | 从这里开始 |
|---|---|
| 接手一台已经能跑的车 | [日常开机](#daily) |
| 换了手台、换了车，或者一直显示断开 | [配对](#pair) |
| 能看到车，但手柄没有反应 | [绑定手柄](#pad) |
| 新搭一台车或 INIT 报找不到设备 | [配置硬件](#hardware) |
| 不知道该跑哪个测试 | [分步验车](#test) |
| 要在电脑上调参数 | [Panels 配置教程](../Test/PanelCourse.md) |

<a id="daily"></a>
## 1. 每次训练前的快速检查

1. **看场地。** 清出机器人周围空间，检查车上是否有球，确认电源开关位置。手和工具离开轮子、飞轮、传送及云台后再上电。需要改接线时先停程序、关电源。
2. **看连接。** 打开手台上的 **FTC Driver Station**。主界面应显示本车网络、持续更新的 Ping 和机器人电压。`DS 80%` 一类的百分比是手台电量，旁边以 V 为单位的读数才是机器人电压。
3. **看配置。** 以前这台车的网络名是 `19726-RC`，配置名是 `BIOBUZZ`。网络名告诉你连上了哪台车，配置名告诉你程序按哪一张端口表找设备。现场以当日启用的车和配置为准。
4. **看手柄。** 插入 USB，绑定 User 1。轻推摇杆，看 User 1 的图标是否响应，再让摇杆回中。
5. **看程序名。** 手动选 TeleOp，自动选 Autonomous。先确认选项，再按 INIT。**INIT 就可能让舵机移动。** START 前先读完屏幕上的状态提示。
6. **知道怎么停。** 异常时按 Driver Station 屏幕上的 **STOP**。不同程序对 B 键的定义不同。停稳后再靠近检查。

初次接车，建议先选 `Drive Test`，把底盘单独验完。`Manual Test` 直接继承正式手动，启动后也会运行飞轮等机构。

<a id="pair"></a>
## 2. 第一次配对，或者换了 Driver Hub

**Driver Hub** 是手里的设备，**Driver Station（DS）** 是上面的应用。**Control Hub** 在车上，运行 **Robot Controller（RC）**。Java 程序和硬件配置都在 RC 上。更换手台时，先重新配对，然后检查车上已有配置。

### 新手台首次开机

完成系统引导。需要更新 Driver Station 时，先使用有互联网的网络，通过 REV Hardware Client 或手台自带的管理工具按官方流程完成更新。回到训练场后再切到车的网络。队里当前工程引用 FTC SDK 12.0.0，核对手台和车上实际安装的版本时看应用的 **About** 页面。

### 连到指定的车

1. 给目标车上电，打开 Driver Station 右上角 **⋮ → Settings → Pair with Robot Controller → Wi-Fi Settings**。
2. 如果页面另有 **Pairing Method**，本队 Control Hub 方案选择 **Control Hub**。
3. 选择目标车的网络，并使用队内保管的当前密码。看到“无互联网连接”可保持连接。不要在公开仓库里记录密码。
4. 用返回键回到 DS 主界面。确认机器人网络名、Ping、机器人电压都出现。电脑能打开 Panels 只能证明电脑已连接，手台仍需单独确认。
5. 多台车同时在场时，和看车的同学核对车号，再进入 INIT。不要用启动电机的方式辨认连接对象。

如果已经连上并出现“双方支持 5 GHz”的黄字，这条消息是频段建议。若 INIT 同时有红色硬件报错，优先阅读红字中缺少的设备名，别因为黄字就重建配置。

<a id="pad"></a>
## 3. 手柄插好了，为什么还要分配 User？

代码里 `gamepad1` 读取 User 1，`gamepad2` 读取 User 2。本队正式手动主要读 `gamepad1`。即使只插了一只手柄，也要检查分配给了谁。

| 手柄 | 设为 User 1 | 设为 User 2 |
|---|---|---|
| Logitech F310、Xbox 360 风格 | 同时按 Start + A | 同时按 Start + B |
| PS4 风格 | 同时按 Options + ×（下方） | 同时按 Options + ○（右侧） |

- 在程序停止时分配手柄，观察屏幕右上方 User 1 图标。拔插、更换手柄或断连后重新确认。
- PlayStation 的 × 对应代码 A，○ 对应 B，□ 对应 X，△ 对应 Y。L1/R1 对应 LB/RB，L2/R2 对应 LT/RT。
- **手柄上的 Start** 用于上面的组合键。**屏幕上的 START** 用于运行选中的程序。两个动作互不替代。

<a id="hardware"></a>
## 4. 配置硬件：把 Java 名字对应到真实插口

先看 [Drive.java](../Drive.java) 里的这行。

```java
motor[0] = hardwareMap.get(DcMotor.class, "lf");
```

`DcMotor.class` 说明程序要找电机，`"lf"` 是配置中填写的设备名。`motor[0]` 是 Java 数组的第一个位置。**真正接在哪个 Hub 的哪个口，由 RC 当前激活的配置决定。** 就算数组下标也是 0，二者仍是独立设置。

### 4.1 先保留能跑的配置

1. 确认已经 STOP，在 DS 右上角选择 **⋮ → Configure Robot**。
2. 如果已经有正确配置，先核对当前激活项。需要切换时选择对应配置的 **Activate**，返回主界面检查名称。只想查看时，不要覆盖保存。
3. 准备换 Hub 或重接线时，先记录旧配置名、模块标识和每页端口。要保留旧版，使用 **New** 建独立测试配置，取一个新名字，例如 `BIOBUZZ_test_01`。
4. 新建后等待扫描完成。进入 **Expansion Hub Portal**，展开对应的 Hub。按界面上的模块标识、地址和实车对应关系区分 Control Hub 与外接 Expansion Hub。菜单顺序无法证明哪个是哪个。
5. 进入 **Motors**、**Servos** 或对应的 **I2C Bus**，逐口选择实际设备类型并填写名称。扫描到 Hub 后仍要逐个核对外接设备。
6. 每层按 **Done** 返回，最后按 **Save**，确认名称。回到列表确认新配置已激活，再回主界面核对。若试验失败，STOP 后可重新激活原配置。

### 4.2 本队电机和舵机核对表

下表的**名字**来自 Java 硬件绑定，**端口**来自 [Config.java 接线备忘](../Config.java)。没有读取这台车当前激活的 XML。换线后，请按实物核对再填写。电机型号以铭牌和原配置为准，`DcMotorEx` 是代码接口，无法据此推断减速比。

| 控制器 | 电机口 | 名字，注意大小写 | 在车上的用途 |
|---|---:|---|---|
| Control Hub | 0 | `lf` | 左前轮 |
| Control Hub | 1 | `rf` | 右前轮 |
| Control Hub | 2 | `lb` | 左后轮 |
| Control Hub | 3 | `rb` | 右后轮 |
| Expansion Hub | 0 | 待核对 | 备忘没有记录，先看实际接线 |
| Expansion Hub | 1 | `INTAKE` | 入口吸取 |
| Expansion Hub | 2 | `TRANS` | 内部传送 |
| Expansion Hub | 3 | `flywheel` | 飞轮，速度控制还需要编码器读数 |

**舵机口先确认所属控制器。** 备忘写的是 `Servo Hub`，实际使用哪个模块要沿舵机线确认。表中的位置舵机按真实型号配置。

| 舵机口 | 名字或备忘 | 对应代码 |
|---:|---|---|
| 0 | `gate` | [闸门](../Gate.java) |
| 1 | `leftturret` | [左云台舵机](../Turret.java) |
| 2 | `rightturret` | [右云台舵机](../Turret.java) |
| 3 | `flowertaker` | [取花器](../FlowerTaker.java) |
| 4 | **待核对** | 旧备忘写 `limelight`。[LimeLightServo](../LimeLightServo.java) 目前是空类，没有绑定这个舵机 |
| 5 | `board` | [背板](../Board.java) |

**特别注意 4 号口。** [Limelight.java](../Limelight/Limelight.java) 使用 `hardwareMap.get(Limelight3A.class, "limelight")` 查找相机。给舵机填这个名字无法创建相机。先确认有没有相机支架舵机，别把相机和舵机配成同一个名字。

### 4.3 三个容易漏掉的设备

| 设备 | 代码名 | 到哪里核对 |
|---|---|---|
| Control Hub 内置 IMU | `imu` | 核对内置 IMU 的名字。[Imu.java](../Imu.java) 按 Logo 朝车身左侧、USB 朝上初始化，换安装方向后要同步核对 |
| goBILDA Pinpoint | `pp` | 沿 I2C 线找到实际 Hub 和总线，在对应 I2C Bus 下选择匹配的 Pinpoint 类型。源码没有记录总线号。[Pinpoint.java](../Pinpoint.java) 管理里程轮偏移和编码器方向 |
| Limelight 3A | `limelight` | 使用视觉程序时核对 USB 相机设备和配置名称。先用 `Limelight Test` 单测。当前正式手动没有初始化该相机 |

遇到 `Unable to find a hardware device ...` 时，先把错误里的**类型和名字**一起记下来。比如缺 `pp` 就去查 Pinpoint、所在总线及配置名称，调整里程轮偏移不会解决“找不到设备”。

<a id="test"></a>
## 5. 配完怎么验车

表里的每一行都是一次独立测试，换程序前先 STOP。第一次尽量空载，一次只核对一件事。

| 顺序 | 手台程序 | 操作 | 重点看什么 |
|---:|---|---|---|
| 1 | [Drive Test](../Test/Hardware/DriveTest.java) | 确认周围空旷后，小幅前推、右推左杆，再单独动右杆横轴 | Forward、Strafe、Rotate 是否分别响应，车的实际方向是否相符 |
| 2 | [Pinpoint Position Tuner](../Test/Tuning/PinpointPositionTuner.java) | 静止等 READY，按 A 设相对零点，再低速直走、横移和原地转动 | X、Y 用英寸，Heading 用度。这个程序以零点为基准 |
| 3 | [Gate Test](../Test/Hardware/GateTest.java) | 按一次 A 开关，再按一次恢复 | 确认只动闸门 |
| 4 | [Board Test](../Test/Hardware/BoardTest.java) | INIT 会下发初值，START 后 Y 增、A 减 | 看指令和实物是否对应，再做 [Panels 练习](../Test/PanelCourse.md) |
| 5 | [FlowerTaker Test](../Test/Hardware/FlowerTakerTest.java) | X 展开，观察一次摆动，再按 X 收起 | 这里用 X，正式手动用 Y |
| 6 | [Intake Test](../Test/Hardware/IntakeTest.java) | 短按住 X 正转，松手停，按住 Y 反转 | 确认入口与传送方向配合，手不要伸进机构 |

当手台显示 READY，表示定位设备可用。机器人是否摆在正确的场地坐标，仍要由操作手对照实际位置确认。

## 6. 正式手动的起点与按键

[Manual OpMode](../ManualOpMode/ManualOpMode.java) 和 [Static Manual](../ManualOpMode/StaticManualOpMode.java) 共用定位与驾驶逻辑。两个程序的发射控制不同，**START 后飞轮都会运行**。

### 按 INIT 后先看“初始位置”

- **继承自动终点**　手动取走了上一段自动保存的位姿。若自动结束后搬过车，先核对车位。记录取走后，再次 INIT 不保证还能继承同一份记录。
- **START1**　没有有效交接记录，按 [Position.java](../Auto/Position.java) 当前定义，车身中心约为 `(56.00, 8.14) in`，车头约 `90°`。定位第一次 READY 后才会写入。
- **RB 校准**　手动运行时，先把车开到己方视角左上角，车头朝右，车尾贴左墙，车身左侧贴上墙，再按一次 RB。程序会把当前位置写成 `MANUAL_RESET`。在场地中央误按会导致坐标和自动瞄准一起偏移。

### 一号手柄速查

| 操作 | Manual OpMode | Static Manual |
|---|---|---|
| 左摇杆 / 右摇杆横轴 | 平移 / 旋转 | 相同 |
| Y | 展开或收起取花器 | 相同 |
| LT / LB | 关闸待机时吸取 / 反转 | 相同 |
| RT | 按下启动一次开闸送球 | 相同 |
| RB | 在指定角落重设定位 | 相同 |
| 十字键左 / 右 | 云台微调加 / 减 | 左切换双曲线，右切换背板补偿 |
| 十字键上 / 下 | 背板微调加 / 减 | 当前没有绑定这两个微调键 |
| 同时按住左和右，或上和下 | 清除对应的云台或背板微调 | 不要沿用此操作，左右键各自是开关 |

Static 默认固定档、补偿关闭，两个云台舵机都置 0.5。具体读 [StaticManualOpMode](../ManualOpMode/StaticManualOpMode.java) 和 [ManualIntake](../ManualOpMode/ManualIntake.java)。若进入的是 Pedro `Tuning`，RB 用于选择菜单，详见 [底盘调参教程](../pedroPathing/AutoTuningCourse.md)。

## 7. 场边快速排查

| 看到的现象 | 下一步 |
|---|---|
| 没有 Ping 和机器人电压 | 看车上供电，再回 Wi-Fi 检查是不是还连着学校网络或另一台车 |
| 有 Ping，摇杆没反应 | 看 User 1 图标、程序是否已经 START。正式手动还要看 Pinpoint 是否就绪 |
| User 1 有反应，某一轮不对 | 用 Drive Test 区分输入和硬件问题，停机断电后按轮名检查实际接线 |
| 只有一个程序 INIT 报错 | 读错误中的设备类型与名字，对照该程序初始化了哪些机构。不要先删除整份配置 |
| 找不到程序名 | 核对 TeleOp / Autonomous 分类、代码注解中的显示名、是否安装到了这台车。`Configure Robot` 管设备，不会新增程序 |
| 自动结束后手动坐标突然错了 | 核对是否搬过车、是否已重复 INIT、是否误按 RB，再按实际摆位校准 |
| 手台能控车，电脑打不开 Panels | 电脑需要独立接入 RC 网络，检查 [Panels 连接步骤](../Test/PanelCourse.md) |

**交接时留下四项记录**　当前激活的配置名、两个 Hub 的实际端口照片、Pinpoint 所在 Hub 与 I2C 总线、最后通过的单测及日期。不要把 Wi-Fi 密码拍进公开文档。

## 官方参考

- [REV 的 Driver Hub 首次使用与手柄绑定](https://docs.revrobotics.com/duo-control/menu/driver-hub-gs)
- [REV 的 Driver Station 与 Control Hub 配对流程](https://docs.revrobotics.com/duo-control/menu/control-hub-gs/driver-station-pairing-to-control-hub)
- [FIRST 的硬件配置与扫描步骤](https://ftc-docs.firstinspires.org/en/latest/hardware_and_software_configuration/configuring/getting_started/getting-started.html)
- [FIRST 的 OpMode 运行步骤](https://ftc-docs.firstinspires.org/en/latest/programming_resources/tutorial_specific/blocks/running_op_modes/Running-Your-Op-Mode.html)
- [FIRST 的控制系统常见问题](https://ftc-docs.firstinspires.org/en/latest/control_system_troubleshooting/troubleshooting_common_issues/troubleshooting-common-issues.html)
- [Limelight 的 FTC 接入文档](https://docs.limelightvision.io/docs/docs-limelight/apis/ftc-programming)
