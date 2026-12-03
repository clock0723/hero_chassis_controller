# hero_chassis_controller

RoboMaster 英雄机器人麦轮底盘的 `ros_control` 控制器插件，实现为
`controller_interface::Controller<hardware_interface::EffortJointInterface>`。
订阅 `/cmd_vel`，麦轮逆运动学解算四轮目标转速，每轮一个 PID 算出力矩指令，
通过 `EffortJointInterface` 写入；同时用轮速反馈做正运动学解算，积分出里程计，
发布 `/odom` 和 `odom → base_link` TF。

实车走 `rm_hw` + CAN 驱动 M3508/C620，仿真走 `rm_gazebo` 的 `RmRobotHWSim`
（`gazebo_ros_control` 插件），控制器代码两种模式完全一致，硬件差异全部收在硬件层。

关键词：RoboMaster、ROS Noetic、ros_control、麦轮、M3508、C620、CAN、rm_hw、PID、里程计

---

## 一、工作空间与包架构

### 目录结构

```text
hero_chassis_controller/
├── cfg/HeroChassisController.cfg        # 动态参数定义
├── config/
│   ├── default.yaml                     # 控制器参数：几何、限幅、四轮 PID
│   └── motor.yaml                       # 硬件层参数：CAN 总线、电机 ID
├── include/hero_chassis_controller/
│   ├── algorithm.hpp                    # 纯算法类，不引用 ROS 通信类型
│   └── hero_chassis_controller.hpp      # 控制器类
├── launch/
│   ├── motor.launch                     # 实车
│   └── hero_chassis_controller.launch   # 仿真
├── src/
│   ├── algorithm.cpp
│   └── hero_chassis_controller.cpp
├── test/test.cpp                        # Algorithm 单测
└── hero_chassis_controller_plugins.xml  # pluginlib 声明
```

同一个工作空间 `ws2` 里还有 `rm_description_for_task`（机器人模型和 URDF）
和 `simple_chassis_controller`（考核第一阶段的学习模板）。`rm_hw` 来自
`rm_control`，已安装在系统里，不进本工作空间。

### 工作空间里的位置


```text
ws2/src/
├── rm_description_for_task/    # 机器人模型：URDF、xacro、mesh、Gazebo 空世界
├── simple_chassis_controller/  # 任务一的学习模板，没有硬件层，只跑 Gazebo
└── hero_chassis_controller/    # 本包，任务二新增
```

本包是**新增的第三个包**，不改前两个，只是依赖它们：

- 依赖 `rm_description_for_task` 拿 URDF：`hero.urdf.xacro` 定义了 `base_link`、
  四个 `*_wheel_joint`、四条 transmission、轮子几何。本包的关节名、减速比、
  轮子半径参数全部以它为准。
- 不依赖 `simple_chassis_controller`。它是教学示例，只有仿真、没有 `rm_hw`
  那一层，任务是"读懂"，不是"复用代码"。
- `rm_hw`、`rm_gazebo`、`rm_common` 来自 `rm_control`，已装在
  `/opt/ros/noetic`，**不在本工作空间里**。所以本工作空间只需要 `catkin build`
  本包，不用编 `rm_control`。

### 依赖关系

依赖分三层，单向调用，下层完全不知道上层存在：

| 层次 | 包 | 职责 | 装在哪 |
| --- | --- | --- | --- |
| 应用层 | `hero_chassis_controller` | 订阅指令、运动学解算、PID、下发 | 本工作空间 |
| 抽象层 | `hardware_interface` `transmission_interface` `controller_manager` | 接口注册、handle 分发、单位换算 | `/opt/ros/noetic` |
| 驱动层 | `rm_hw`（实车）/ `rm_gazebo`（仿真） | CAN 收发、反馈帧解析 / Gazebo 关节力 | `/opt/ros/noetic` |

`package.xml` 里声明的依赖，按用途分三类：

**编译和链接都要（`<depend>`）**

| 依赖 | 用途 |
| --- | --- |
| `controller_interface` | 控制器基类，提供 `init/update/starting/stopping` |
| `hardware_interface` | `EffortJointInterface`、`JointHandle` |
| `pluginlib` | 让 `controller_manager` 按类名动态加载本控制器 |
| `control_toolbox` | `Pid` 类，初始化时自带 dynamic_reconfigure |
| `dynamic_reconfigure` | 低通截止频率在线调 |
| `realtime_tools` | `RealtimeBuffer`、`RealtimePublisher` |
| `tf` | 全局速度模式下的坐标变换 |
| `geometry_msgs` `nav_msgs` `std_msgs` `roscpp` | 消息类型与节点 |

**只在运行期要（`<exec_depend>`）**

| 依赖 | 用途 | 出现在哪 |
| --- | --- | --- |
| `controller_manager` | `spawner` 加载控制器 | 两个 launch |
| `joint_state_controller` | 发布 `/joint_states`，RViz 和 tf 要用 | 两个 launch |
| `roslaunch` `xacro` | 展开 launch、生成 `robot_description` | 两个 launch |
| `rm_description_for_task` | 提供 URDF 和模型 | 两个 launch |
| `rm_hw` | 实车硬件层 | `motor.launch` |
| `rm_gazebo` | 仿真硬件层，`librm_robot_hw_sim.so` | `hero_chassis_controller.launch` 间接（经 `rm_description_for_task` 的 `hero.launch`） |

**只在编译期要（`<build_depend>`）**

| 依赖 | 用途 |
| --- | --- |
| `roslint` | 静态检查，`CMakeLists.txt` 末尾的 `roslint_cpp()` |

### 设计依据

1. **控制器只依赖抽象层，不依赖 `rm_hw`。**
   `init()` 的参数类型是 `hardware_interface::EffortJointInterface*`，不是
   `rm_hw::RmRobotHW*`。所以同一份控制器代码，实车时被 `rm_hw` 加载、仿真时被
   `rm_gazebo` 加载，都能跑。这也是 `package.xml` 里 `rm_hw` 和 `rm_gazebo`
   都只是 `exec_depend` 而不是 `depend` 的原因——编译期不需要它们，运行期才需要，
   而且是"二选一"。


2. **硬件参数与控制器参数分文件。**
   `motor.yaml` 是 CAN 总线、电机 ID、`rm_hw` 循环参数，换车才动；
   `default.yaml` 是 PID 和几何参数，调参天天动。分文件后互不覆盖，也不会
   因为改 PID 把 CAN 配置改坏。两个文件的 rosparam 都是 `command="load"`
   到根命名空间，控制器按 `controller/hero_chassis_controller/` 前缀取自己的那份。

3. **写成 pluginlib 插件，不是可执行节点。**
   控制器要被 `controller_manager` 加载、按 `controller/<name>` 命名空间取参数、
   支持运行时切换，只能走插件机制。声明在
   `hero_chassis_controller_plugins.xml`，`package.xml` 里用
   `<export><controller_interface plugin=.../></export>` 导出，`CMakeLists.txt`
   里编译成 `add_library` 而不是 `add_executable`。

4. **限幅和滤波放在正确的控制阶段。**
   加速度限幅在逆解之后、PID 之前（限的是目标，电机还没动，不会打滑）；
   力矩和功率限幅在 PID 之后（限的是输出）。功率要用实测转速算，
   只能放最后。详见第六节。

### 复用性

| 复用点 | 做法 | 换什么不用改代码 |
| --- | --- | --- |
| 底盘尺寸 | `wheel_r`、`half_distance_x`、`half_distance_y` 走 YAML | 换轮子、换轴距 |
| PID 增益 | 四段独立的 `*_wheel_joint_pid` | 每轮单独调，四轮可以不一样 |
| 算法 | `Algorithm` 纯类，不绑 ROS、不绑 `rm_hw` | 其他麦轮底盘直接搬 |
| 硬件 | 只认 `EffortJointInterface` | 换 `rm_hw` / 仿真 / 别的电机层 |
| 限幅滤波 | `limit()`、`limitPower()`、`limitTargetAcceleration()`、`filterWheelVelocity()` 都是独立函数 | 单独改某一项不影响主流程 |
| 观测 | 四轮转速、功率各自独立话题 | 想看哪个订哪个，不用改代码 |

### 仿真和实车怎么区分

**靠 URDF 的 `use_simulation` 参数，控制器代码里一行分支都没有。**

`rm_description_for_task/urdf/hero/hero.urdf.xacro` 里：

```xml
<xacro:arg name="use_simulation" default="true"/>
...
<xacro:if value="$(arg use_simulation)">
    <gazebo>
        <plugin name="rm_ros_control" filename="librm_robot_hw_sim.so">
            <robotNamespace>/</robotNamespace>
            <robotSimType>rm_gazebo/RmRobotHWSim</robotSimType>
        </plugin>
    </gazebo>
</xacro:if>
```

`use_simulation=true` 时才插入这个 Gazebo 插件。`RmRobotHWSim` 继承
`gazebo_ros_control::DefaultRobotHWSim`，后者内部持有 `EffortJointInterface`，
所以仿真和实车注册的是**同一个接口、同一批 joint 名**。

两种模式的差异全在 launch 和硬件层：

| 项 | 实车 | 仿真 |
| --- | --- | --- |
| launch | `motor.launch` | `hero_chassis_controller.launch` |
| xacro 参数 | `use_simulation:=false` | `use_simulation:=true`（在 `rm_description_for_task/launch/hero.launch` 里写死） |
| 硬件层实现 | `rm_hw` 节点，`RmRobotHW` + `RmRobotHWLoop` | Gazebo 插件 `librm_robot_hw_sim.so`，`rm_gazebo/RmRobotHWSim` |
| 数据来源 | CAN 反馈帧（转速、电流、温度） | Gazebo 物理引擎的关节状态 |
| 力矩去向 | `jnt_to_act_effort` 换算后发 C620 电流指令 | 直接加到 Gazebo 关节上 |
| `/cmd_vel` 之外还要什么 | 先 `ip link set can0 up` | Gazebo 要 spawn 模型、`paused` 可选 |

URDF 里的 transmission 两种模式都保留，所以 joint 名字、减速比 19.2032、
右侧电机反号这些都不用为模式改。控制器看到的 `getVelocity()` 在两种模式下
都是**关节侧轮速（rad/s）**，`setCommand()` 都是**关节侧力矩（N·m）**。

### CMakeLists.txt 和 package.xml 的关键内容

`CMakeLists.txt`：

| 段落 | 内容 | 为什么需要 |
| --- | --- | --- |
| `add_definitions(-Wall -Werror)` | 警告当错误 | 代码规范要求，也真能挡掉隐患 |
| `find_package(catkin COMPONENTS ...)` | 列出上面那些编译依赖 | 少一个就 `catkin_LIBRARIES` 缺库，链接失败 |
| `generate_dynamic_reconfigure_options(cfg/HeroChassisController.cfg)` | 由 cfg 生成 `HeroChassisControllerConfig.h` | 控制器里要用这个头 |
| `catkin_package(INCLUDE_DIRS include LIBRARIES ...)` | 导出头文件和库 | 让别人能依赖本包；`INCLUDE_DIRS` 少了外部编译时找不到头 |
| `add_library` | 把 `algorithm.cpp` 和 `hero_chassis_controller.cpp` 编成 `libhero_chassis_controller.so` | pluginlib 要的是动态库，不是可执行文件 |
| `add_dependencies(... ${${PROJECT_NAME}_EXPORTED_TARGETS})` | 依赖生成的 cfg 头 | 否则编译时头文件还没生成，报找不到 |
| `install(TARGETS ...)` + `install(DIRECTORY launch config cfg)` | 安装库、头、launch、config、cfg | 少了 launch/config，装到系统后 `roslaunch` 找不到 |

`package.xml`：

| 段落 | 内容 | 为什么需要 |
| --- | --- | --- |
| `<depend>` 十项 | 编译加运行依赖 | 见上面的依赖表 |
| `<build_depend>roslint</build_depend>` | `roslint_cpp()` 需要 | 只在编译期用，不该写进 `depend` |
| `<exec_depend>` 七项 | launch 用到的包 | 少 `rm_hw` 实车起不来，少 `rm_gazebo` 仿真起不来 |
| `<export><controller_interface plugin=.../></export>` | 告诉 pluginlib 插件描述文件在哪 | 少了这句 `controller_manager` 加载时报 `Could not find plugin` |

---

## 二、actuator 与 joint 的映射

### 为什么需要 transmission

`JointHandle` 用的是 **joint** 名字（`left_front_wheel_joint`），CAN 总线上是
**actuator**（`left_front_wheel_motor`）。两者转速差一个 19.2032:1 的减速比。

`hardware_interface` 只认 joint，`rm_hw` 只认 actuator，中间必须有
`transmission_interface::SimpleTransmission` 做换算。少了这一层，控制器写
1 N·m 就会被当成电机输出轴上的 1 N·m，而实际轮子上是 19.2 N·m。

URDF 里每个轮子一条：

```xml
<xacro:wheel_transmission prefix="left_front"  mechanical_reduction="19.2032"/>
<xacro:wheel_transmission prefix="right_front" mechanical_reduction="-19.2032"/>
<xacro:wheel_transmission prefix="left_back"   mechanical_reduction="19.2032"/>
<xacro:wheel_transmission prefix="right_back"  mechanical_reduction="-19.2032"/>
```

负号表示右侧电机装反，靠 transmission 把方向掰正，控制器里不用再管左右差异。
这也是 transmission 除了单位换算之外的第二个作用。

### 三条换算关系

`SimpleTransmission` 的实现（`/opt/ros/noetic/include/transmission_interface/simple_transmission.h`）：

| 方向 | 公式 | 含义 |
| --- | --- | --- |
| actuator → joint 位置 | `jnt_pos = act_pos / reduction + offset` | 编码器转数除以减速比，加零位偏移 |
| actuator → joint 速度 | `jnt_vel = act_vel / reduction` | 电机转速除以减速比 |
| actuator → joint 力矩 | `jnt_eff = act_eff * reduction` | 电机力矩乘以减速比，**扭矩放大的来源** |
| joint → actuator 力矩 | `act_eff = jnt_eff / reduction` | 轮上力矩除以减速比，得到电机该出的力矩 |

减速箱提高扭矩的代价是转速同比下降，功率守恒。所以同一个 `effort_limit: 5.0`
写在关节侧表示轮上 5 N·m，相当于电机侧 0.26 N·m。

### 一次控制命令的完整链路

以 `/cmd_vel` 发 `linear.x = 0.3` 为例：

1. 控制器逆解得到四轮目标转速，单位 rad/s（**关节侧**）
2. PID 算出力矩，`effort_limit` 和 `power_limit` 限幅，`setCommand()` 写入 `JointHandle`
3. `RmRobotHW::write()` 里 `jnt_to_act_effort_->propagate()` 把轮上力矩除以
   19.2032，得到电机输出轴力矩（**actuator 侧**）
4. `CanBus` 再乘 `effort2act`（`actuator_coefficient.yaml` 里是 52437.56），
   变成 C620 认的 `-16384 ~ 16384` 原始值，超出就截断
5. 反馈方向反过来：CAN 反馈帧的转子转速先乘 `act2vel`（0.1047197551，即 2π/60）
   变成 rad/s，再除以 19.2032 变成轮速，控制器 `getVelocity()` 拿到的已经是轮速

控制器全程只看到关节量，不知道中间还有减速比和电流换算。

---

## 三、接口注册与 handle 获取

控制器的 `init()`：

```cpp
bool HeroChassisController::init(hardware_interface::EffortJointInterface* hardware,
                                 ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh)
{
  left_front_joint_ = hardware->getHandle("left_front_wheel_joint");
  right_front_joint_ = hardware->getHandle("right_front_wheel_joint");
  left_back_joint_ = hardware->getHandle("left_back_wheel_joint");
  right_back_joint_ = hardware->getHandle("right_back_wheel_joint");
  ...
}
```

`getHandle(名字)` 从接口的资源管理器里按 joint 名查 `JointHandle`。名字必须和
URDF 里 `<joint name="...">` 一致，否则抛 `HardwareInterfaceException`。

拿到 handle 之后：

| 操作 | 代码 |
| --- | --- |
| 读状态 | `getPosition()` / `getVelocity()` / `getEffort()` |
| 写命令 | `setCommand(double effort)` |

注册链路是：URDF 的 `<transmission>` → `rm_hw` 的 `setupTransmission()` 读出来建
`SimpleTransmission` → 注册进 `EffortJointInterface` → 控制器按名取 handle。

`rm_hw` 内部自己 new 了 `controller_manager::ControllerManager`（在
`RmRobotHWLoop` 里，命名空间是根），所以不用单独起 `controller_manager` 节点。
循环里顺序固定：`hardware_interface_->read()` → `controller_manager_->update()`
→ `hardware_interface_->write()`。

---

## 四、编译与启动

### 编译

```bash
cd ~/ros/ws2
source /opt/ros/noetic/setup.bash
catkin build hero_chassis_controller
source devel/setup.bash
```

本工作空间用 `catkin_tools`，不是 `catkin_make`。

### 实车

```bash
# CAN 总线先起来
sudo ip link set can0 up type can bitrate 1000000

roslaunch hero_chassis_controller motor.launch
```

启动流程：

1. xacro 以 `use_simulation:=false`、`load_chassis:=true` 展开 `hero.urdf.xacro`，写进 `robot_description`
2. 加载 `rm_hw/config/actuator_coefficient.yaml` 到 `rm_hw` 命名空间（原始值换算系数）
3. 加载本包 `config/motor.yaml`（CAN 总线、四个电机 ID）
4. 加载本包 `config/default.yaml`（控制器参数）
5. 起 `rm_hw` 节点，注册 `EffortJointInterface`
6. `controller_spawner` 启动 `controller/hero_chassis_controller` 和 `controller/joint_state_controller`

### 仿真

```bash
roslaunch hero_chassis_controller hero_chassis_controller.launch
```

### 手动控制

```bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

或者直接发：

```bash
rostopic pub /cmd_vel geometry_msgs/Twist "{linear: {x: 0.3}, angular: {z: 0.5}}" -r 10
```

必须持续发布。停发超过 `cmd_vel_timeout`（默认 0.5 s）后控制器按停车处理。

---

## 五、参数

### 控制器参数 `config/default.yaml`

| 参数 | 说明 | 示例值 |
| --- | --- | --- |
| `wheel_r` | 轮子半径（m） | `0.07625` |
| `half_distance_x` | 底盘中心到前轮轴距离（m） | `0.4` |
| `half_distance_y` | 底盘中心到左右轮轴距离（m） | `0.4` |
| `use_global_velocity` | `true`：`/cmd_vel` 当全局坐标系速度，经 tf 转到 `base_link`；`false`：直接当底盘坐标系速度 | `false` |
| `global_frame` | 全局坐标系名，`odom` 或 `map` | `odom` |
| `cmd_vel_timeout` | 指令超时（s），超时清零输出 | `0.5` |
| `acceleration_limit` | 目标轮速最大变化率（rad/s²） | `25.0` |
| `effort_limit` | 单轮力矩上限（N·m，关节侧） | `5.0` |
| `power_limit` | 单轮机械功率上限（W） | `80.0` |
| `<轮子>_wheel_joint_pid` | 四轮各自的 PID 段 | 见下 |

PID 段字段与 `control_toolbox::Pid` 一一对应：

| 字段 | 含义 |
| --- | --- |
| `p` `i` `d` | 比例、积分、微分增益 |
| `i_clamp` | 积分项上下限，防止积分饱和 |
| `antiwindup` | 抗积分饱和开关，`true` 时积分饱和后不再累积 |

### 硬件参数 `config/motor.yaml`

| 参数 | 说明 | 示例值 |
| --- | --- | --- |
| `rm_hw/bus` | CAN 总线列表 | `[can0]` |
| `rm_hw/loop_frequency` | 控制循环频率（Hz） | `1000` |
| `rm_hw/cycle_time_error_threshold` | 周期误差阈值（s） | `0.001` |
| `rm_hw/thread_priority` | 实时线程优先级 | `50` |
| `rm_hw/actuators/<名称>/bus` | 挂在哪条总线 | `can0` |
| `rm_hw/actuators/<名称>/id` | 电机 CAN ID | `0x201` |
| `rm_hw/actuators/<名称>/type` | 电机型号，决定换算系数 | `rm_3508` |
| `rm_hw/actuators/<名称>/lp_cutoff_frequency` | 硬件层反馈低通截止频率（Hz） | `150` |

`actuators` 下的名字必须与 URDF 里 `<transmission><actuator name=...>` 完全一致，
否则 `rm_hw` 找不到电机，启动时抛异常。

`bus`、`loop_frequency`、`cycle_time_error_threshold`、`thread_priority` 四项是
`rm_hw` 的必填项，缺任何一个 `RmRobotHWLoop` 初始化时会直接抛
`could not retrieve one of the required parameters`。

CAN ID 由**实际接线**决定，不能照抄。改之前先 `candump can0` 看谁在发。

`lp_cutoff_frequency` 是 `rm_hw` 在硬件层对反馈速度做的二阶巴特沃斯低通，
默认 150 Hz，1 kHz 循环下只压 CAN 抖动，几乎不衰减有用信号。

### 动态参数（`rqt_reconfigure`）

| 参数 | 说明 | 默认值 |
| --- | --- | --- |
| `cutoff_frequency` | 轮速低通截止频率（Hz），`0` 表示不滤波 | `0.0` |

这是**控制器侧**的反馈滤波，和上面 `rm_hw` 的硬件层滤波是两层。实车跑起来时
硬件层已经在滤，这一层默认关；仿真里没有 `rm_hw`，需要时再开。

---

## 六、控制流程

`update()` 每个周期跑一次，顺序固定：

```text
读 /cmd_vel ──> 超时判断 ──> 逆运动学 ──> 加速度限幅 ──> 速度误差
                                                            │
读四轮实测转速 ──> 低通滤波 ─────────────────────────────────┤
                                                            ▼
                                                       四个 PID
                                                            │
                                              力矩限幅 ─────┤
                                              功率限幅 ─────┤
                                                            ▼
                                            setCommand + 发功率话题
                                                            │
读四轮实测转速 ──> 正运动学 ──> 积分位姿 ──> /odom + tf
```

### 逆运动学

底盘速度 → 四轮转速，`turn_radius = (half_distance_x + half_distance_y) / 2`：

```text
left_front  = ( vx - vy - turn_radius * wz) / wheel_r
right_front = ( vx + vy + turn_radius * wz) / wheel_r
left_back   = ( vx + vy - turn_radius * wz) / wheel_r
right_back  = ( vx - vy + turn_radius * wz) / wheel_r
```

底盘坐标系与仿真中的 `base_link` 一致：x 向前，y 向左，z 向上，逆时针为正。

### 正运动学与里程计

四轮转速反解底盘速度：

```text
vx = wheel_r * ( lf + rf + lb + rb) / 4
vy = wheel_r * (-lf + rf + lb - rb) / 4
wz = wheel_r * (-lf + rf - lb + rb) / (4 * turn_radius)
```

然后按 `pose.x += (vx*cos(yaw) - vy*sin(yaw)) * dt` 这类一阶积分累加成位姿，
发 `nav_msgs/Odometry` 到 `/odom`，同时用 `tf::TransformBroadcaster` 发
`odom → base_link`。

### 限幅为什么这么放

| 限幅 | 位置 | 理由 |
| --- | --- | --- |
| 加速度 | 逆解之后、PID 之前 | 限的是目标，电机还没动，不会打滑 |
| 力矩 | PID 之后 | 限的是输出，防止 PID 积分冲过头 |
| 功率 | 力矩限幅之后 | 功率要用实测转速算 |

功率公式 `P = τ · ω`，τ 是关节侧下发力矩（N·m），ω 是实测轮速（rad/s），
乘出来就是瓦特。超限时按 `P_lim / P` 等比缩小 τ，不改变方向。

**功率限幅防不了堵转。** 堵转时 ω = 0，功率算出来 0，限幅不触发，
而堵转恰恰是电流最大、发热最狠的时候。要保护电机得看电流或温度，
那需要在 `rm_hw` 里加——控制器层拿不到电流值（`getEffort()` 返回的是
已经乘过 `act2effort` 的 N·m）。

---

## 七、话题接口

| 话题 | 类型 | 方向 | 说明 |
| --- | --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | 订阅 | 底盘速度指令 |
| `/odom` | `nav_msgs/Odometry` | 发布 | 里程计 |
| `/tf` | `tf2_msgs/TFMessage` | 发布 | `odom → base_link` |
| `wheel_velocity/target/<轮子>` | `std_msgs/Float64` | 发布 | 目标转速（rad/s） |
| `wheel_velocity/current/<轮子>` | `std_msgs/Float64` | 发布 | 实际转速（rad/s） |
| `wheel_power/<轮子>` | `std_msgs/Float64` | 发布 | 单轮机械功率（W），负值表示被反拖 |

`<轮子>` 取 `left_front` `right_front` `left_back` `right_back`。
后三个话题在控制器命名空间下，完整路径用 `rostopic list | grep wheel_` 确认。

---

## 八、调试

### PID 调参

```bash
rosrun rqt_reconfigure rqt_reconfigure
```

`control_toolbox::Pid` 初始化时自带 dynamic_reconfigure 服务，四轮各一个节点，
可在 rqt 里拖增益，同时看 `rqt_plot` 响应，调好再写回 `default.yaml`。

### 观测曲线

```bash
rqt_plot /controller/hero_chassis_controller/wheel_velocity/target/left_front \
         /controller/hero_chassis_controller/wheel_velocity/current/left_front \
         /controller/hero_chassis_controller/wheel_power/left_front
```

长时间波形用 PlotJuggler。调 PID 时看目标与实际的重合度；看功率话题能直接
判断功率限幅有没有生效——超限时该轮曲线会被压住。

### 依据数据判断异常

| 现象 | 看什么话题 | 可能原因 |
| --- | --- | --- |
| 轮子不转，目标转速正常 | `wheel_velocity/current` 一直是 0 | 该轮 PID 增益为 0，或 CAN ID 配错 |
| 目标与实际持续偏差大 | 两条曲线始终分开 | PID 增益太小，或 `effort_limit` 压太低 |
| 输出抖动 | `wheel_power` 高频振荡 | `p` 太大，或微分项放大噪声 |
| 起步打滑 | `wheel_velocity/target` 是台阶 | `acceleration_limit` 太大 |
| 跑一会儿自己停 | 看指令是否断流 | `/cmd_vel` 停发，看门狗清零 |

### 单测

`Algorithm` 不依赖 ROS 接口，`test/test.cpp` 直接测运动学和里程计：

```bash
catkin build hero_chassis_controller --make-args tests
rosrun hero_chassis_controller hero_chassis_controller-test
```

---

## 九、代码规范与版本管理

- 遵循 ROS C++ Style Guide：2 空格缩进、类名大驼峰、成员变量带下划线后缀、
  函数名大驼峰。`CMakeLists.txt` 里开了 `roslint_cpp()` 做检查。
- 编译选项 `-Wall -Werror`，警告当错误处理。
- 提交粒度按功能切分，一条提交做一件事（如 `Add pid and kinematics`、
  `Add forward kinematics and odomery`、`Add limit`），便于回溯和定位问题。

---

## 十、其他功能

- **世界坐标系速度控制**：`use_global_velocity: true` 时，`/cmd_vel` 被当作
  `global_frame`（`odom` 或 `map`）下的速度，回调里用
  `tf::TransformListener::transformVector` 把线速度和角速度分别转到 `base_link`
  再解算。转换失败时写零速，不会拿旧值继续跑。仿真和实车都能切。
- **键盘遥控**：`teleop_twist_keyboard` 直接发 `/cmd_vel`，不用改代码。
- **加速度限制**：`acceleration_limit` 限制目标轮速每周期变化量，防止提速太猛打滑。
- **指令超时保护**：`/cmd_vel` 断流超过 `cmd_vel_timeout` 自动清零输出，防止失联后底盘继续跑。
- **在线滤波调参**：`cutoff_frequency` 通过 `rqt_reconfigure` 实时改，不用重启。
