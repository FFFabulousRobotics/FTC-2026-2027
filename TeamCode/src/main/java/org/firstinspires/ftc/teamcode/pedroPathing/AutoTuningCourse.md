# Pedro 自动底盘调参课

适用于 19726 本车的 Pedro Pathing 2.1.2、麦轮底盘和 goBILDA Pinpoint。照着 [Constants.java](Constants.java) 里的 **[1]～[11]** 做。每次只替换括号里的数字，保留负号、逗号和小数点。未测项留原值，已测项保留队内记录。库默认值只用于起步，别把已填的数据改回默认值。

**第一次跑，先把定位方向和四个自动测量做对。** 这四项加称重有直接读数。后面几项要边试边改，程序不会报出一组最优 PID。

| 顺序 | Driver Station 选项 | 填到 Constants 的位置 |
|---|---|---|
| 先检查 | Localization → Localization Test | 确认车轮方向、定位和单位 |
| [1] | Automatic → Forward Velocity Tuner | `xVelocity`，前进速度 |
| [2] | Automatic → Lateral Velocity Tuner | `yVelocity`，横移速度 |
| [3] | Automatic → Forward Zero Power Acceleration Tuner | `forwardZeroPowerAcceleration`，前进滑行减速度 |
| [4] | Automatic → Lateral Zero Power Acceleration Tuner | `lateralZeroPowerAcceleration`，横移滑行减速度 |
| [5] | 整车称重 | `mass`，公斤 |
| [6] | Manual → Translational Tuner | `translationalPIDFCoefficients`，偏离路线后拉回 |
| [7] | Manual → Heading Tuner | `headingPIDFCoefficients`，车头回正 |
| [8] | Manual → Drive Tuner | `drivePIDFCoefficients`，沿路线加速、减速 |
| [9] | Manual → Centripetal Tuner | `centripetalScaling`，弯道补偿 |
| [10] | Tests → Line，再用 Auto Test 看停留 | `holdPointTranslationalScaling`、`holdPointHeadingScaling` |
| [11] | Tests → Line、Triangle、Circle，再跑 Auto Test | `pathConstraints`，判断到点和制动 |

## 一、每个项目怎么打开、怎么停

1. 装好比赛电池和所有机构，清空球，收好取花机构。找一块与比赛相同的平整地垫。用胶带标车身中心、车头方向和终点。前后左右都留出车身和滑行距离，旁边有人专门负责 STOP。
2. 打开 Driver Station，选 **TeleOp → Pedro Pathing → Tuning**，按 **INIT**。只要选这一个程序，下面各项都在它里面。
3. 用手柄十字键 **↑ / ↓** 移动，**RB / R1** 进入文件夹，再按一次 **RB / R1** 选具体项目。在文件夹里按 **LB / L1** 返回。已进入具体项目要换项，按 **STOP** 后重新 INIT。
4. 看到该项目的说明、确认机器人静止且场地已清空，再按 **START**。停在菜单就按 START 会报 `No OpMode selected!`。**Automatic 里的车会自己全速跑，Manual 里的 Drive 和 Centripetal 也会自己跑。**
5. 异常直接按 Driver Station 的 **STOP**。Automatic 里的五项还支持一号手柄 **B** 请求停止。其他项目不要指望 B。方向走反、坐标不变、快到边界、一直加速却不减速时立即停，别用手接车。
6. 读数出来先拍清项目名和数字，再 STOP。每次把车放回同一标记，重新 INIT。正向、反向分开记录，尽量用相近电压。

**看图可用 Panels。** 电脑能访问 Control Hub 时打开 [Panels](http://192.168.43.1:8001/)，选中具体项目后看遥测和场地图。画误差曲线时把 `Zero Line` 和对应的 `Error` 放在一起。没有 Panels 也能看手台数字、胶带和录像。连接方法见 [Panels 文档](https://panels.bylazar.com/docs/com.bylazar.docs/Accessing%20Panels/)。

**保存方法。** [1]～[4] 出结果后按 A 只会临时应用本次值。建议不按，先测三遍，取中间值。Android Studio 打开 `TeamCode → java → org.firstinspires.ftc.teamcode → pedroPathing → Constants`，搜对应编号，替换数字，保存。确认已 STOP，选 `TeamCode` 和正确的 Control Hub，点绿色 Run，等安装完成、手台重连，再重新选 Tuning。首次建议填完 [1]～[5] 一起烧，此后每次只改一个变量。Panels 临时调整的值也要写回文件。

## 二、先用低速确认方向

运行 **Localization → Localization Test**。起点约 `(72, 72, 0)`，这里看读数变化量。A 切换底盘调试信息。每次只轻推一个方向，测下一项前把车头摆回原来的方向。

| 动作 | 应看到的变化 |
|---|---|
| 左摇杆向前 | 车直行，X 增大，Y 基本不动 |
| 左摇杆向左 | 车左移，Y 增大，X 基本不动 |
| 右摇杆向左 | 车逆时针转，累计航向增大。转 90° 约为 1.57 rad |
| 沿标线直行、横移各 24 in | 对应读数变化约 24 in，也就是 60.96 cm。注意起点有 72 的偏置 |

- 车轮动作错，按车头朝前看四角。`mecanumConstants` 里左前 `lf`、右后 `rb` 是 `REVERSE`，右前 `rf`、左后 `lb` 是 `FORWARD`。核对 Hub 名称、端口和 [Drive.java](../Drive.java) 的方向。手动底盘功率调整不会自动传给 Pedro。
- 车走对、读数错，先停在这里。PP 已标定，复核用 **TeleOp → Tuning → Pinpoint Position Tuner**，静止、就绪后按 A 归零。当前 [Pinpoint.java](../Pinpoint.java) 共用 `pp`、英寸、4-Bar、前进 FORWARD、横移 REVERSED、`forwardPodY = 0`、`strafePodX = -86 / 25.4`。吊舱移动过才重新量偏移。
- `Localization` 中的 `Forward Tuner`、`Lateral Tuner`、`Turn Tuner` 显示定位倍率，不能填到 [1]～[4]。`Offsets Tuner` 要求先把两个偏移归零，当前跳过。`Swerve` 里的 `Analog Min / Max Tuner`、`Swerve Offsets Test`、`Swerve Turn Test` 都供舵轮使用，本车跳过。

## 三、[1]～[5] 测量后直接填数字

### [1] [2] 全速跑 48 英寸

1. 用卷尺在行驶方向标出 **48 in = 121.92 cm**，再多留一段滑行距离。不要把 48 in 的标记设在墙边。标记用于核对，程序按 PP 坐标判断距离。
2. 跑 **Forward Velocity Tuner**。START 后自动向前，超过设定距离后停止驱动。抄 `Forward Velocity` 的平均值，忽略下方 0～9 的单次采样。测三次，把中间值填到 [1]。
3. 把车摆到横向有足够空间的位置，跑 **Lateral Velocity Tuner**。抄 `Strafe Velocity`，同样填到 [2]。两项单位都是 **in/s，填正数**。
4. 两项都取末尾 10 个速度读数的平均。比如三次为 65.4、66.0、65.7，就把对应括号里的数改成 `65.7`。这是示例，别抄到车上。若差距超过中间值的约 5%，先查打滑、电量、吊舱接触和跑道，再重测。

> **横移先看正方向。** 本项目 [Tuning.java](Tuning.java) 有提示写着向右，但实际发送 `setTeleOpDrive(0, 1, 0, true)`，对应刚才左摇杆向左的输入。速度测试从 72 出发，前进检查 `|X| > 120`，横移检查 `|Y| > 120`。若从 72 越跑越小，正常的 48 in 处不会触发停止，立即 STOP。

### [3] [4] 断动力后自然滑停

1. 沿前进方向留足空间，选 **Forward Zero Power Acceleration Tuner**。START 后车自动加速，前向速度超过 **30 in/s** 后切到零功率滑行。等读数出现，抄 `Forward Zero Power Acceleration (Deceleration)`，填 [3]。
2. 横向再跑 **Lateral Zero Power Acceleration Tuner**，抄 `Lateral Zero Power Acceleration (Deceleration)`，填 [4]。
3. 两项都测三次，取中间值，单位 **in/s²，保留负号**。出现正数、0、NaN、碰墙或被人扶停的结果作废。不要为了改善停车手感随意改这两个实测值。
4. 这两项按速度触发，**没有 48 in 的距离上限**。若 [1] 或 [2] 连 30 in/s 都达不到，暂停对应项目，排查或降低该测试类的 `VELOCITY` 后再测。降低门槛属于改测试条件，需在记录中注明。

### [5] 整车质量

当前文件已填 `14.3 kg`，装配不变且称重一致就保留。称包含电池、机构和线材的完整机器人，按 kg 填 `mass`。秤上显示克就除以 1000。装配明显变化时重新称重，再复测 [3]、[4]、[9]。

**到这里保存并烧一次。** 本项目在 `createFollower()` 里根据 [1]、[2] 重算 `frontLeftVector`。2.1.2 的速度设置只更新数值，底盘会在创建时复制轮向量。改完速度后重新 INIT，下面的向量计算保留原样。

## 四、[6]～[9] 每次只调一个数

先跑一遍初值并录像。每次从相同的偏差开始，记下 **第一次回到目标用时、越过目标多少、来回摆几次、最后差多少**。先让车稳定，再比哪一组更快。以下步幅是本车首轮试调建议，最终以重复实测为准。

| 字母 | 怎么理解 | 首轮怎么改 |
|---|---|---|
| P | 偏得越多，纠正越用力 | 回得慢、没有过冲时加约 10%。来回摆时退回上一个稳定值 |
| I | 误差持续存在时逐渐累积 | 先保持 0。反复确认有同方向残差、排除摩擦和定位后才尝试很小的值。停得越久冲得越远就撤销 |
| D | 根据误差变化抑制冲过头 | P 已能拉回、回正仍有明显过冲时小幅加。高频抖动、动作发硬就减 |
| F | 补偿小误差下起步困难 | 确认小误差下电机推不动时尝试加 0.001～0.002。零点附近反复跳动就退回 |
| T | Drive 的 D 项中，上一次变化率的权重 | 先留 0.6。确实有导数噪声再以 0.05 小步试，范围 0～1。太大有滞后 |

`PIDFCoefficients` 顺序为 **P、I、D、F**。只有 Drive 的 `FilteredPIDFCoefficients` 是 **P、I、D、T、F**。例如 [8] 想把 P 加 10%，只把第一个 `0.025` 改成 `0.0275`，后四个数不动。调下一组前记下并保存上一组的稳定值。

### [6] 平移纠偏 · Translational Tuner

1. 选 **Manual → Translational Tuner**。它只启用平移纠偏，参考线沿 X 轴。地上贴一条沿车头方向的直线。
2. START 后，在远离轮子和传动机构的车架外侧，轻轻横移车身约 5～8 cm，保持车头方向，松开并退开。左右各试三次。不要沿前后方向推来判断横向纠偏。
3. 看 `Error Y` 如何回到 `Zero Line`，`Error X` 辅助判断是否推歪。回得慢就加 P，若跨过中线来回摆先减 P，再试一点 D。D 从 0 起可先试 `0.001`，若明显抖动就撤回。
4. 目标是两侧都能迅速回到线上，不持续摆动。左右差异很大时查轮子、载荷和地垫。

### [7] 航向回正 · Heading Tuner

1. 选 **Manual → Heading Tuner**。给车角留出旋转空间，标记初始车头方向。START 后只启用航向控制。
2. 轻轻让车头偏转约 10°～15° 后松开，顺、逆时针各三次。看 `Error` 回到 0 的过程。这里显示弧度，`0.0175` 约为 1°，`0.0873` 约为 5°。
3. 回正无力就小幅加 P。反复越过目标先减 P，仍有过冲可从 D = `0.005` 小步试。接近 0 一直左右敲动，检查 F 是否偏大。用地面标线核对实际车头。

### [8] 沿路径行驶和停车 · Drive Tuner

1. 选 **Manual → Drive Tuner**。在车头方向标出 **40 in = 101.6 cm**，两端留足缓冲。START 后会连续前进、倒退，只开 Drive 控制，位置偏离太多立即 STOP。
2. 看 `Driving forward?` 分清去程和回程。看 `Error` 接近零时的变化，再用胶带量车超过终点或离终点还差多少。这里的 Error 是滤波后的速度误差，不能当作英寸数。
3. 每组看三次往返。两端都拖沓、跟不上速度时小幅加 P。出现反复前后抽动时先减 P，再把 D 从 `0.00001` 试到 `0.000012`。先保留 T、I、F。若仅一端偏，交换场地方向再测，先排除地垫和机械差异。
4. 用 **Tests → Line** 复查三组控制同时工作时的表现。若 Drive Tuner 很好而 Line 停不准，先看第 [11] 项的减速方式。

### [9] 弯道补偿 · Centripetal Tuner

选 **Manual → Centripetal Tuner**。默认从起点向前 20 in、向左 20 in 走弧线，再原路返回。先标记起终点和弯道，观察车身中心的实际轨迹，重点看弯道中段。

- 两个方向都被甩到弯外，`centripetalScaling` 加约 10%，例如 `0.0005 → 0.00055`。
- 两个方向都切进弯内，减约 10%，例如 `0.0005 → 0.00045`。
- 只有慢速或停车时偏，回查 [6]～[8]。向心补偿随质量、速度平方和曲率变化，调它时固定 [5]。
- 用 **Tests → Circle** 复查。看车身中心沿曲线走时车头能否持续朝圆心，区分轨迹偏和车头偏。

## 五、[10] [11] 到点后怎么停

### [10] 保持位置与朝向

先跑 Line 确认基本停车，再跑 **Autonomous → Test → Auto Test**。看回到 SHOOT2 后短暂停留的状态。只有进入保持模式、底盘仍在纠偏时，这两个倍率才有效。

| 参数 | 现值 | 怎么试 |
|---|---:|---|
| `holdPointTranslationalScaling` | 0.45 | 到点后慢慢滑偏，加 0.05。原地来回挪，减 0.05 |
| `holdPointHeadingScaling` | 0.35 | 保持时车头偏，加 0.05。保持时左右摇，减 0.05 |

每次只改一项。若车在到点之前就冲过头，先查 [3]、[4]、[8]、[11]。吸取段调用 `followPath` 时将末端保持设为 `false`，这段滑移不能通过保持倍率修正。

### [11] PathConstraints 四个数字

当前写法为 `new PathConstraints(0.99, 100, 1.0, 1.0)`。先保留这组，只有前面测完、问题能重复出现时才改。

| 顺序 | 含义 | 调整方法 |
|---|---|---|
| 1 · `tValueConstraint` | 路径参数 t 达到 0.99 后进入末端判定。曲线的 t 和路程百分比不等价 | 提早切段时试 0.995。始终到不了门槛，先检查定位和路径，必要时小幅降到 0.985 |
| 2 · `timeoutConstraint` | 进入末端后额外允许纠正 100 ms | 还在收敛就切换时试 150 ms。已稳定却等太久，再逐步缩短。未到末端时改它无效 |
| 3 · `brakingStrength` | 普通 Drive 计算目标停车速度时的减速度倍率 | 同距离下值越大，允许的目标速度越高。反复冲过头可试 0.9，过早慢下来可试 1.1。固定 PID 复测 |
| 4 · `brakingStart` | 全局减速时，触发距离的倍率 | 数值增大更早进入减速，减小更晚。Drive Tuner 调用了 `setGlobalDeceleration()`，当前正式 [NewBeeAuto](../Auto/Formal/NewBeeAuto.java) 沿用默认末段减速，优先保留 1.0 |

**如何判断跑完。** 正常到最后一段末端后，Pedro 在速度、位置、航向三项同时达标，或末端计时超时后结束跟随。四参数写法隐含速度阈值 0.1 in/s、平移阈值 0.1 in、航向阈值 0.007 rad（约 0.4°）、曲线搜索次数 10。若确实需要分别调整，可用八参数构造，顺序为 `t、速度、平移、航向、超时毫秒、制动倍率、搜索次数、开始倍率`。一次只放宽一个反复卡住的阈值，并检查实车偏差。

**自动程序如何切段。** 每轮调用 `follower.update()`，运动阶段只在 `!follower.isBusy()` 时推进。程序不再复查距离、航向或计时判错。`Auto Test` 显示 `BUSY/IDLE`、当前路径链的段索引和参数 `t`。停在某段时记录这些读数及 X、Y、Heading，检查实车和场地位置。

## 六、整车验收与记录

按以下顺序跑，每项先看一轮再连续跑三轮。建议把地面实测和 PP 坐标都记下来。PP 到点但实车偏，优先查定位和起点摆放。两者都偏再查控制。

| 程序 | 空间与动作 | 重点观察 |
|---|---|---|
| Tests → Line | 前后 40 in 往返，开启全部控制 | 两端误差、车头、横漂和停下后的摆动 |
| Tests → Triangle | 相对起点依次到前 24、右 24，再到前 24、左 24，最后回起点，单位 in | 转角时能否同时走到位和转到位，重复后有无累积偏差 |
| Tests → Circle | 默认半径 10 in，中心在起点左侧 10 in，车头持续朝向中心 | 弯道外甩、内切、航向滞后 |
| Autonomous → Test → [Auto Test](../Test/AutoTest.java) | 按 [Position.java](../Auto/Position.java) 摆 START1，车头 90°。INIT 设置起点，START 后运行 | 只跑双花路线。两处吸取终点的车头与花朵外缘设计间距均为 1 in，检查直退、绕蜂巢、回 SHOOT2 和停车压线 |

手测坐标时选 **Tuning → Auto Position Tuner**。在 START1 静止初始化，左杆平移、右杆转向，按住 LB 慢行。十字键左右选择对照点，到达实车理想位置后停车按 A。每次都会追加一行到 RC 的 `FIRST/newbee_positions_*.csv`，保留实测与目标值，正式路线不自动改写。X 在 START1 重设坐标，RB 在左上角车头朝右时校准。测 START1 本身时先用 RB 在左上角校准，再开回 START1 记录。

Auto Test 与 [NewBeeAuto](../Auto/Formal/NewBeeAuto.java) 共用双花路径。正式两版 NewBee 在 START 后先预热飞轮 3 s，Auto Test 跳过预热。发射点停留 0.15 + 0.7 s，预备点停 0.1 s，吸取点停 0.3 s。测试只驱动底盘，不经过 Garden。检查两个预备点到吸取点约 30.2 cm 的直进，观察前冲和离花转弯时的间距。

建议验收标准为连续三轮都无碰撞、无超时、无持续摆动，实测普通停点误差不超过 2.54 cm，吸取点不超过 1.27 cm，航向误差不超过 5°。这些指标仅用于实车验收，程序不会据此阻断路径，另需实测取球表现。最后重启 RC、重新 INIT，再跑一轮确认参数已保存。

| 项目 | 第 1 次 | 第 2 次 | 第 3 次 | 最终写入值 |
|---|---|---|---|---|
| [1] 前进 in/s | | | | |
| [2] 横移 in/s | | | | |
| [3] 前进 in/s² | | | | |
| [4] 横移 in/s² | | | | |
| [5] 整车 kg | | | | |

| 日期 / 电压 | 编号与参数 | 旧值 → 新值 | 去程 / 回程偏差 | 摆动次数 / 用时 | 保留或回退 |
|---|---|---|---|---|---|
| | | | | | |

## 附录 A · Predictive Braking Tuner 什么时候用

**本车默认走 [3]、[4]、[8] 的常规控制，首轮跳过这一项。** 预测制动会改变 Drive 和平移控制计算。只在常规版已经留好可恢复的参数、且需要专门比较停车性能时做独立测试。

1. 选 **Automatic → Predictive Braking Tuner**。前后留出全速行驶 1 秒再制动的空间，另外留出车身和漂移余量。空间不够就不跑。按 INIT 提示关闭训练计时限制。
2. START 后自动交替前进、倒退，共 12 次，测试功率从 1.0 降到 0.2，每次反向制动指令为 0.2。异常用 B 或 STOP。等 `Tuning Complete`，拍下 `kLinear` 和 `kQuadratic`。显示 `kLinearBraking`、`kQuadraticFriction` 时分别对应这两项。
3. 若决定试用，在 `followerConstants` 链末尾的分号前增加 `.predictiveBrakingCoefficients(new PredictiveBrakingCoefficients(0.15, kLinear, kQuadratic))`，导入 `com.pedropathing.control.PredictiveBrakingCoefficients`。**用屏幕实数替换这两个变量名，先一次项再二次项。** 第一项 P 先试库初值 0.15，不能从测试结果直接读出。调用这个方法会启用 `usePredictiveBraking`。
4. 用 Line 比较同距离下的过冲、回摆和停车时间。反应慢则小幅增 P，抖动则降低。再跑 Circle 和 Auto Test。恢复常规版时移除新增调用并重新烧录。不要把这两个拟合系数填入 [3]、[4] 或 [8]。

## 附录 B · 其余可调参数

下表列出本项目使用的 2.1.2 类中其余常用设置。保留默认值即可运行，遇到对应问题再在所属对象的链末尾加方法。每次先记原值，改完重烧并重复同一项测试。

| 所属对象与名称 | 初值 | 用途与复测方式 |
|---|---|---|
| `mecanumConstants.maxPower` | 1 | 底盘初始功率上限。跟随时 `followPath` 可以重新指定功率。本项目用 `follower.followPath(path, power, holdEnd)` 逐段给值，单段过快先查那一段 |
| `motorCachingThreshold` | 0.01 | 电机功率变化的缓存门槛。小修正不响应时试 0.005，复测 Line 和保持抖动 |
| `useBrakeModeInTeleOp` | false | Pedro 手动驾驶时的刹车选项。用 Localization Test 比较松杆滑行。显式传入刹车模式的测试及独立 Manual 有自己的设置 |
| `useVoltageCompensation`、`nominalVoltage`、`staticFrictionCoefficient` | false、12.0 V、0.1 | 不同电量下表现差异大时，先用同一路径对比两块电池。开启后先固定标称电压和摩擦系数，复测速度与 Line。该摩擦系数用于电压补偿，不能代替 PID 的 F |
| `followerConstants.automaticHoldEnd` | true | 未显式指定时默认保持终点。本项目预备点和返程发射点保持，吸取点与停车点不保持 |
| `turnHeadingErrorThreshold` | 0.01 rad | 单独转向命令的结束角差。单独转向反复等不到完成才小幅放宽。路径结束看 [11] |
| `translationalIntegral` | 积分增益 0 | 独立平移积分。长期单侧残差才试，配合 [6]。不要与主 PID 的 I 同时加 |
| `driveKalmanFilterModelCovariance`、`driveKalmanFilterDataCovariance` | 6、1 | Drive 速度误差滤波。先排除 PP 抖动，保持另一项固定，单项改变约 10%，对比 Error 噪声和刹车滞后 |
| `BEZIER_CURVE_SEARCH_LIMIT` | 10 | 最近点搜索次数。复杂急弯最近点跳动时小幅增加，对照轨迹和循环速度。另有 [11] 的路径搜索设置 |
| `stuckVelocity`、`stuckTValueLow`、`stuckTValueHigh`、`stuckTimeout` | 1 in/s、0.1、0.8、500 ms | 路径中段低速时会触发卡停计时。若慢速段误切换，先排查阻挡和定位，再试降低速度阈值或延长时间 |

**小误差时切换第二套 PID。** 只有大误差时跟得好、接近目标时总是抖或拉不回，才逐组试。先复制已调好的主系数作为副系数，再微调并测试切换前后。调用下列副系数方法会自动开启对应开关。若要关掉，在设置副系数之后将相应开关设为 false。

| 在 followerConstants 中设置 | 开关（默认均关闭） | 切换阈值与验证 |
|---|---|---|
| `secondaryTranslationalPIDFCoefficients` | `useSecondaryTranslationalPIDF` | `translationalPIDFSwitch` 默认 3 in，分别横移 2 和 4 in 做 [6] |
| `secondaryHeadingPIDFCoefficients` | `useSecondaryHeadingPIDF` | `headingPIDFSwitch` 默认 π/20 rad 即 9°，分别偏 5° 和 15° 做 [7] |
| `secondaryDrivePIDFCoefficients` | `useSecondaryDrivePIDF` | `drivePIDFSwitch` 默认 20，按 Drive 速度误差绝对值切换。做 [8]，观察接近零时是否突变 |

菜单和按键以本项目 [Tuning.java](Tuning.java) 及 telemetry 1.0.0 为准。参数顺序与默认值核对自 [Pedro 2.1.2 发布版](https://github.com/Pedro-Pathing/PedroPathing/releases/tag/v2.1.2) 的 [Core 源码包](https://repo.maven.apache.org/maven2/com/pedropathing/core/2.1.2/core-2.1.2-sources.jar) 和 [FTC 源码包](https://repo.maven.apache.org/maven2/com/pedropathing/ftc/2.1.2/ftc-2.1.2-sources.jar)。使用其他版本教程前先核对依赖。
