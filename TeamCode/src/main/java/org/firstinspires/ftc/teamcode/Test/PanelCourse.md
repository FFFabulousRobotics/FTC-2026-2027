# Panels 配置与调参教程

第一次接手 19726 的车，建议先完成下面的 **Board Test 小实验**。只动一个舵机，不用开飞轮，也不用开车。做完以后，你应该能解释为什么网页上的数字变了，机器人却可能要等下次 INIT 才有反应。

还没连上机器人，先看 [Driver Hub 配置教程](../Config/DriverHubConfigureCourse.md)。已经能跑程序，可以直接从这里开始。

## 1. 先分清谁在做什么

| 你手上的东西 | 它负责什么 | 本队例子 |
|---|---|---|
| 车上的 Control Hub | 运行 Robot Controller（RC）和 Java 程序，提供 Panels 网页 | 广播过的网络名是 `19726-RC` |
| 手里的 Driver Hub | 运行 Driver Station（DS），选程序、INIT、START、STOP | 选 `Board Test`，观察 `Board command` |
| 电脑浏览器 | 打开 Panels，查看数据、向 RC 发送参数 | 修改 `BoardTest.INITIAL_POSITION` |
| 电脑上的 Android Studio | 编辑源码，构建并安装到 RC | 把确认过的默认值写回 Java |

一次调参的数据流如下。

```text
电脑在 Configurables 改数字 → 提交给 RC → Java 静态字段改变
                                        ↓
                              程序下一次读这个字段
                                        ↓
                         计算实际指令 → 硬件和遥测
```

关键在第三步。**字段改成功**和**程序已经用上新值**是两件事。

## 2. 连接到车上的 Panels

1. 先让 Driver Station 连到正确的车。看主界面的 Network、Ping 和机器人电压，记下实际网络名。
2. 电脑 Wi-Fi 加入同一个 RC 网络。电脑提示“无 Internet”时保持连接。网页由车上的 RC 提供，不依赖外网。
3. 在地址栏完整输入 [http://192.168.43.1:8001/](http://192.168.43.1:8001/)。保留 `http://` 和端口 `8001`。这是本队 Control Hub 的常用地址。
4. 找到 **Configurables**。布局里没有它时，打开面板标签栏的菜单，选 **Insert Widget**，在新位置选 **Configurables**。已有空白位置也可以直接选组件。
5. 展开 `BoardTest`，确认能看到 `INITIAL_POSITION`。能看到本队的类和参数，比单看网页打开更能说明连对了车。

本项目已在 [build.dependencies.gradle](../../../../../../../../../build.dependencies.gradle) 引入 FullPanels 1.0.15，配合 FTC SDK 12.0.0 和 Pedro Pathing 2.1.2。正常使用不需要再装一套 Dashboard，也不需要把 Panels 安装到手台。

> 电脑负责调参时，让一位同学专门看管 DS 的 STOP。关闭网页、刷新浏览器、电脑掉线都不能代替停止程序。

## 3. 第一次练习：只改背板的初始化位置

打开 [BoardTest.java](Hardware/BoardTest.java)，搜 `INITIAL_POSITION`。这份程序只在 `init()` 中读取该字段，之后由 `position` 保存指令。板位是舵机行程比例，单位不是度。

**准备**　先停掉其他程序，确认背板周围没有手、线束或障碍物。这个测试按 INIT 就会写舵机，暂时不用按 START。

| 步骤 | 操作 | 应该看到什么 |
|---|---|---|
| 1 | 在网页记下 `INITIAL_POSITION` 原值。手台选 TeleOp → Test → `Board Test`，按 INIT | DS 显示 `Board command`。按本版默认配置，初始值为 `0.940` |
| 2 | 保持 INIT，在网页把它改成 `0.930`。如果原来已经是这个值，选行程内相邻的已知可用值 | 输入框出现新数字 |
| 3 | 确认其他行没有待提交的误改，再点 **Update All** | 本版会一起提交所有合法且发生变化的字段。此时 DS 可能仍显示原指令 |
| 4 | 按 STOP，再选同一个程序，重新 INIT | `Board command` 应变为 `0.930`。看数字即可，0.01 的机械位移可能很小 |
| 5 | STOP，将网页字段恢复到步骤 1 的原值并提交，再 INIT 核对，最后 STOP | 确认下一位同学拿到的是原来的设置 |

想继续练习，可在确认行程后按 START。此时 Y 加 0.01，A 减 0.01。它们改的是当前 `position`，网页上的 `INITIAL_POSITION` 不会跟着变。`Current Position` 来自舵机位置指令，无法证明机构真的转到了那里。

**为什么第 3 步车没动？** 可以把 `position = Board.clipPosition(INITIAL_POSITION)` 理解成把黑板上的数字抄到本子上。改黑板不会改掉本子上的旧数字。下一次 INIT 才会重新抄一次。

## 4. 本队参数在哪里，什么时候读

左栏是手台程序名，中间是 Panels 中的 Java 类名和字段名。名字里的空格不同，按类名找参数更方便。

| 手台入口 | 在 Configurables 找 | 什么时候生效 |
|---|---|---|
| [Board Test](Hardware/BoardTest.java) | `BoardTest.INITIAL_POSITION` | 在 INIT 读一次，受 `Board.clipPosition` 限制 |
| [ShabbyAuto](../Auto/Basic/ShabbyAuto.java) | `ShabbyAuto.MAX_POWER` | START 时传给路径。途中改字段不会重新提交已开始的路径 |
| [Auto Intake Tuner](Tuning/AutoIntakeTuner.java) | `AutoIntakeTuner.totalAdvanceIn` | 十字键上启动往复时保存，单位是**全部周期合计**的英寸数 |
| [Board Compensation Tuner](Tuning/BoardCompensationTuner.java) | `BoardCompensationTuner.time`、`endPosition` | 关闸时更新下一轮参数。开闸过程中保留本轮设置 |
| [Shoot Board Curve Fit](Tuning/ShootBoardCurveFit.java) | `ShootBoardCurveFit.TARGET_TICKS_S` | 循环读取，X 控制运行。十字键上下也会改这个字段 |
| [Manual OpMode](../ManualOpMode/ManualOpMode.java) | `Shoot.MOVING_SHOOT_LEAD_TIME_SEC`、`MOVING_SHOOT_MAX_LEAD_IN` | 开启移动预判且速度达到条件时才参与计算，静止看不出变化 |
| [Tuning](../pedroPathing/Tuning.java) | `Tuning` 类的 `follower` | 在手台选中具体测试后才创建。切换项目会重新创建跟随器 |

**为什么找不到 ForwardVelocityTuner.DISTANCE？** 本版 `Tuning.java` 里放了多个类，只有菜单入口 `Tuning` 标了 `@Configurable`。同一文件里的其他类不会自动继承这个注解。要核对测速行程，打开源码搜索 `class ForwardVelocityTuner`，再看它下面的 `DISTANCE`。

### 一个容易填错的例子

[Board Compensation Tuner](Tuning/BoardCompensationTuner.java) 的 `time` 是总开闸秒数，`endPosition` 是**绝对终点**。假设起点是 0.895、终点填 0.800，下降量就是 0.095。不要把 0.095 填进终点框。

本版 [TimeConstants](../Auto/TimeConstants.java) 设定先等 0.20 秒。若总时长 0.70 秒，实际送球时长就是 0.50 秒。查看手台的“总时长 / 送球时长”和“背板起点 / 实际终点”，以程序接受的值为准。终点会受起点和机械限位约束。这个程序启动后飞轮会运行，初学练习只需完成前面的 Board Test。

## 5. 怎么把自己的变量放到网页上

下面是**阅读示例**，无需复制进现有程序。假设想给新写的测试加一个可调的显示倍率。

```java
import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class DisplaySettings {
    public static double displayScale = 1.0;
}
```

在已有 OpMode 的 `loop()` 中，每帧读取它。

```java
double displayed = gamepad1.left_stick_x * DisplaySettings.displayScale;
telemetry.addData("Scaled stick", "%.2f", displayed);
telemetry.update();
```

- `@Configurable` 写在类上，告诉 Panels 去这个类找字段。
- `public static` 让运行中的程序和面板访问同一个字段。初学先用可写的 `double`、`int`、`boolean`。局部变量和 `private` 字段不会按这个例子出现。
- 如果只在 `init()` 把值复制到另一个变量，效果就和 Board Test 一样。想实时调整，就在真正用到它的地方读取。
- 新增类、改字段名或改 Java 逻辑，都需要重新构建安装。已有可调字段只改数值时，直接在网页提交即可。

## 6. 看数据、保留成果

**看什么数据？** 普通程序先看手台。只写了 `telemetry.addData(...)` 的项目不一定会在 Panels 的遥测组件里出现。Pedro 的 `Tuning` 另接了 Panels 遥测和场地图，适合观察位置和轨迹。详细菜单见 [底盘调参教程](../pedroPathing/AutoTuningCourse.md)。

**怎么留下结果？** 网页改的是 RC 当前运行的值。STOP 后静态值可能还在，网页刷新也不等于恢复默认值。确认结果时按下面的顺序操作。

1. 记录原值，只改一个参数，重复同一动作并观察读数。记录电压、场地和是否带载。
2. 找到正式程序实际读取的位置。比如 `BoardCompensationTuner.endPosition` 是实验终点，正式 [Board](../Board.java) 使用的是补偿行程，两者不能直接互换。
3. STOP 后再修改源码、构建并安装。重连后重新 INIT，核对默认读数并复测。把参数变更与测试记录一起交接。

| 日期 / 测试人 | 程序与字段 | 原值 → 试值（单位） | 电压与条件 | DS 实际读数 / 现象 | 写回文件或已恢复 |
|---|---|---|---|---|---|
| 示例 | BoardTest.INITIAL_POSITION | 0.940 → 0.930 | 空载 | 重新 INIT 后 0.930 | 练习后恢复 0.940 |

## 7. 出问题时从哪儿查

| 现象 | 先做的检查 |
|---|---|
| 手台已连接，电脑打不开网页 | 核对电脑也连了同一 RC。Windows PowerShell 执行 `Test-NetConnection 192.168.43.1 -Port 8001`，看 `TcpTestSucceeded`。失败时先查网络和 RC 应用，成功时重查浏览器地址与协议 |
| 网页打开却没有本队变量 | 核对车上安装的工程版本，确认打开了 Configurables，检查类注解及字段声明。刚安装完先等 RC 重连再刷新 |
| Update All 灰色 | 检查是否确实改了值，数字用半角小数点，框内不带单位。没有合法的新值时按钮不可用 |
| 提交后数值又跳回去 | 搜该字段所有赋值处，检查是否有摇杆、按键或循环在覆盖它 |
| 数字改了，实车无变化 | 对照第 4 节确认读取时机、当前模式和限幅，再看 DS 的实际指令 |
| Tuning 按 RB 没反应 | 先看手台是否为 User 1、是否已 INIT。用上下选文件夹，RB 进入，再选具体项目并按 RB。进入项目后按 START |

联网时可查 [Panels 连接说明](https://panels.bylazar.com/docs/com.bylazar.docs/Accessing%20Panels/) 和 [Configurables 官方文档](https://panels.bylazar.com/docs/com.bylazar.configurables/)。界面以本队 APK 实际安装的版本为准。
