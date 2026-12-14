# rl_sar（本地分支）

基于 [fan-ziqi/rl_sar](https://github.com/fan-ziqi/rl_sar) `v4.0.0` 的本地分支。
保留上游的强化学习仿真验证 / 实机部署框架，并在此基础上增加了：

- **Unitree AS2-W（as2w）轮足机器人完整支持**：策略配置、MuJoCo 模型与场景、FSM 状态机、训练策略导入
- **rsl_rl checkpoint 导出工具**：把训练得到的 `model_XXXX.pt` 导出为 TorchScript / ONNX（sim2sim 必需）
- **MuJoCo 链接修复**：避免系统 `/usr/local/lib` 中的其他 MuJoCo 版本覆盖随仓库下载的 3.2.7
- **go2w 策略与参数更新**：按最新 robot_lab 训练结果对齐站立姿态、增益与关节映射
- 本 README（原 README.md 为个人速记，已替换）

> 上游完整使用手册（Gazebo、ROS、Docker、各机型细节）见 [README_CN.md](README_CN.md)。

---

## 1. 支持机型

| 机器人 (rname) | 策略来源 | Gazebo | MuJoCo | 实机 |
|---|---|---|---|---|
| Unitree-A1 (a1) | legged_gym (IsaacGym) | ✅ | ❌ | ✅ |
| Unitree-Go2 (go2) | himloco / robot_lab | ✅ | ✅ | ✅ |
| Unitree-Go2W (go2w) | robot_lab (IsaacSim) | ✅ | ✅ | ✅ |
| Unitree-B2 / B2W | robot_lab (IsaacSim) | ✅ | ✅ | ⚪ |
| Unitree-G1 (g1) | robomimic / whole_body_tracking | ✅ | ✅ | ✅ |
| FFTAI-GR1T1 / GR1T2 | legged_gym | ✅ | ❌ | ⚪ |
| zhinao-L4W4 | legged_gym | ✅ | ❌ | ✅ |
| Deeprobotics-Lite3 | himloco | ✅ | ❌ | ✅ |
| Agibot-D1 | robot_lab | ✅ | ✅ | ✅ |
| DDTRobot-Tita | robot_lab | ✅ | ❌ | ⚪ |
| dog1 / dog2（12 DOF 四足） | robot_lab (IsaacSim) | ✅ | ✅ | ✅ |
| **Unitree-Go1 (go1)** ¹ | mob (IsaacGym) | ❌ | ✅ | — |
| **Unitree-AS2-W (as2w)** ¹ | robot_lab (IsaacSim) | ❌ | ✅ | 待验证 |
| **Scale_X (scale_x)** ¹ | mjlab (MuJoCo) | ✅ | ✅ | — |

> ¹ 本分支新增支持：`go1`（mob 策略）、`as2w`（轮足，完整移植）、`scale_x`（12 DOF 双足，mjlab 训练）。对应 FSM 为 `src/rl_sar/fsm_robot/fsm_{go1,as2w,scale_x}.hpp`，模型资产在 `src/rl_sar_zoo/` 下同名目录。

---

## 2. 快速开始

### 2.1 依赖

- Ubuntu 20.04 / 22.04，CMake ≥ 3.16，g++
- MuJoCo（由脚本下载到 `library/`，版本 3.2.7）
- libtorch / onnxruntime（由脚本下载，见 `scripts/download_inference_runtime.sh`）
- 实机部署需要 ROS1 Noetic 或 ROS2 Foxy/Humble；纯仿真不需要 ROS

### 2.2 首次准备

```bash
./scripts/download_mujoco.sh               # MuJoCo 3.2.7
./scripts/download_inference_runtime.sh    # libtorch / onnxruntime
./scripts/download_robot_descriptions.sh   # 机器人模型资产（rl_sar_zoo，版本 1.0.2）
```

### 2.3 编译

```bash
./build.sh -mj        # CMake + MuJoCo 仿真（常用）
./build.sh -m         # 仅 CMake，实机部署用
./build.sh            # 编译 ROS 包（ros2-ws）
./build.sh -c         # 清理所有构建产物
./build.sh -h         # 帮助
```

编译产物：`cmake_build/bin/rl_sim_mujoco`（仿真）和 `cmake_build/bin/rl_real_<robot>`（实机）。

### 2.4 运行 MuJoCo 仿真（sim2sim）

```bash
./cmake_build/bin/rl_sim_mujoco <robot> <scene>

# 示例
./cmake_build/bin/rl_sim_mujoco as2w scene            # 平地
./cmake_build/bin/rl_sim_mujoco as2w scene_terrain    # 崎岖地形
./cmake_build/bin/rl_sim_mujoco go2w scene
./cmake_build/bin/rl_sim_mujoco dog1 scene
```

场景文件位于 `src/rl_sar_zoo/<robot>_description/mjcf/scene*.xml`。

### 2.5 按键与手柄

| 键盘 | 手柄 | 作用 |
|---|---|---|
| `0` | A | 从趴下（Passive）站起（GetUp） |
| `1` | RB + DPadUp | 站起后进入 RL 行走 |
| `9` | B | 趴下（GetDown） |
| `P` | LB + X | 失能（Passive） |
| `W/S` | 左摇杆 | 前进 / 后退（±0.1 m/s 步进） |
| `A/D` | 左摇杆 | 左 / 右平移 |
| `Q/E` | 右摇杆 | 左 / 右转向 |
| `Space` | — | 速度指令清零 |
| `R` | RB + Y | 重置 MuJoCo 状态 |
| `Enter` | RB + X | 暂停 / 继续仿真 |

> G1 的 FSM 还有额外状态（`2/3/4` 切换舞蹈等），详见 `src/rl_sar/fsm_robot/fsm_g1.hpp`。

---

## 3. 目录结构

```
rl_sar/
├── src/
│   ├── rl_sar/                     # 核心：SDK、FSM、仿真/实机入口
│   │   ├── library/core/rl_sdk/    # 观测/动作计算、推理运行时
│   │   ├── fsm_robot/              # 各机型 FSM（Passive/GetUp/GetDown/RL）
│   │   ├── src/rl_sim_mujoco.cpp   # MuJoCo 仿真入口
│   │   └── src/rl_real_*.cpp       # 各机型实机入口
│   ├── rl_sar_zoo/                 # 机器人描述资产（由下载脚本生成，git 忽略）
│   │   └── as2w_description/       # 本地新增：as2w MJCF + 场景 + 网格
│   └── robot_joint_controller/     # 实机电机控制
├── policy/<robot>/<trainer>/       # 部署策略：base.yaml 在 <robot>/，
│                                   # config.yaml + policy.pt/.onnx 在 <trainer>/
├── scripts/                        # 下载脚本（MuJoCo/推理库/模型资产）
├── tools/                          # 工具：rsl_rl checkpoint 导出、IMU 测试
├── ros2-ws/                        # ROS2 实机工作空间
├── library/                        # 第三方库（MuJoCo、推理运行时，git 忽略）
├── cmake_build/                    # CMake 构建目录
└── README_CN.md                    # 上游完整手册
```

---

## 4. 策略目录与配置

### 4.1 目录约定

```
policy/
└── as2w/
    ├── base.yaml                   # 机器人本体参数（关节数、顺序、映射、固定增益等）
    └── robot_lab/                  # 训练框架/配置名，由 FSM 中 config_name 决定
        ├── config.yaml             # 策略参数（观测项、动作缩放、rl_kp/kd、默认姿态等）
        ├── policy.onnx             # 模型文件（model_name 指定用哪个）
        └── policy.pt
```

FSM 中各机型的 `config_name`：

| 机型 | config_name |
|---|---|
| as2w / go2w / dog1 / dog2 / b2 / b2w / d1 / tita / scale_x | `robot_lab` |
| a1 / gr1t1 / gr1t2 / l4w4 | `legged_gym` |
| go2 / lite3 | `himloco` |
| go1 | `mob` |
| g1 | `robomimic/locomotion` 等 |

### 4.2 `base.yaml` 字段

| 字段 | 说明 |
|---|---|
| `dt` / `decimation` | 控制周期与策略抽取间隔（策略频率 = 1/(dt·decimation)） |
| `num_of_dofs` | 关节总数 |
| `joint_names` / `joint_controller_names` | 策略顺序下的关节名与控制器名 |
| `joint_mapping` | **策略索引 → MuJoCo 关节/执行器/传感器索引** |
| `default_dof_pos` | 站立的默认关节角（同时是 GetUp 的目标） |
| `fixed_kp` / `fixed_kd` | GetUp/GetDown 等非 RL 状态使用的固定增益 |
| `wheel_indices` | 轮子关节索引（这些关节使用速度动作） |
| `torque_limits` | 力矩限幅 |

### 4.3 `config.yaml` 字段

| 字段 | 说明 |
|---|---|
| `model_name` | 模型文件名（`.pt` 走 libtorch，`.onnx` 走 onnxruntime） |
| `num_observations` | 观测维度 |
| `observations` | 观测项及顺序，如 `["ang_vel","gravity_vec","commands","dof_pos","dof_vel","actions"]` |
| `observations_history` | 历史帧索引，空表示单帧 |
| `default_commands` | 初始速度指令 `[vx, vy, wz]` |
| `clip_obs` / `clip_actions_*` | 观测/动作限幅 |
| `rl_kp` / `rl_kd` | RL 状态 PD 增益（轮子 kp 一般为 0） |
| `action_scale` | 动作缩放：腿为位置增量，轮子为速度 |
| `lin_vel_scale` / `ang_vel_scale` / `dof_pos_scale` / `dof_vel_scale` / `commands_scale` | 各观测项缩放 |
| `torque_limits` | 力矩限幅 |
| `default_dof_pos` | **必须与训练时的默认关节角一致**（观测和动作都相对它计算） |
| `joint_mapping` | 与 base.yaml 一致；实机部署时需按电机顺序修改 |

### 4.4 模型格式

- **TorchScript**（`.pt`）：libtorch 加载，输入 `obs[1, N]`，输出 `actions[1, M]`
- **ONNX**（`.onnx`）：onnxruntime 加载，opset 18，输入名 `obs`，输出名 `actions`

⚠️ rsl_rl 训练保存的 `model_XXXX.pt` **不是** TorchScript（内含 actor/critic/optimizer），不能直接改名使用，必须导出。

---

## 5. 导入新策略的标准流程

### 5.1 导出模型

方式一：robot_lab 自带 play.py（会启动 Isaac，并在 checkpoint 同级生成 `exported/`）

```bash
cd /home/yue/robot_lab
# 使用带 IsaacLab 的 Python 环境，例如 conda activate env_isaaclab
python scripts/reinforcement_learning/rsl_rl/play.py \
  --task RobotLab-Isaac-Velocity-Rough-Unitree-AS2W-v0 \
  --checkpoint logs/rsl_rl/unitree_as2w_rough/<run>/model_XXXX.pt --headless
```

方式二：本仓库的离线导出工具（不启动 Isaac，只用 torch + onnx）

```bash
# 需要带 torch 的 Python 环境
python tools/export_rsl_checkpoint.py <ckpt> [--out DIR] [--onnx]

# 例：
python tools/export_rsl_checkpoint.py \
  /home/yue/robot_lab/logs/rsl_rl/unitree_as2w_rough/<run>/model_5900.pt --onnx
```

工具会从 `actor_state_dict` 重建 MLP（Linear + ELU），导出 `policy.pt` / `policy.onnx`，并做一致性自检。

### 5.2 上线检查清单

1. **观测维度与顺序**：`num_observations`、`observations` 与训练 `env.yaml` 一致
2. **默认姿态**：`default_dof_pos` 与训练 `init_state` 一致（差异会导致站立姿态偏移/跳变）
3. **动作缩放**：`action_scale`（腿位置 / 轮速度）一致
4. **增益**：`rl_kp` / `rl_kd` 与训练 actuator 的 stiffness/damping 一致
5. **力矩限幅**：`torque_limits`
6. **观测缩放**：`ang_vel_scale=0.25`、`dof_vel_scale=0.05` 等
7. **关节映射**：MuJoCo 用一份，实机必须按电机顺序重新核对
8. **验证**：先无窗口数值验证（站立/前进/转向），再在 MuJoCo GUI 里实际操作

### 5.3 验证示例（本仓库实际使用的方法）

用 Python + MuJoCo 复现 `rl_sdk` 的观测与 PD 逻辑，直接跑策略，检查：

- 零指令站立：高度、偏航漂移、轮子角速度
- 前进/侧移/转向：位移、偏航、机身高度波动
- 与上一版策略对比，确认没有退化后再替换

---

## 6. AS2-W（as2w）移植说明

### 6.1 来源

- 训练：`robot_lab`（IsaacSim），任务 `RobotLab-Isaac-Velocity-Rough-Unitree-AS2W-v0`
- 模型资产：`as2w.urdf` / `as2w.xml`（源自 `go1_tasks/src/as2w_tasks/assets`）
- 训练参数（`env.yaml`）：`dt=0.005`、`decimation=4`、stiffness 40/40/60、damping 2/2/3、轮 damping 1.0、armature 0.026/0.038/0.005

### 6.2 关节顺序与映射

策略顺序（与 robot_lab 一致，腿在前、轮在后）：

```
FR_hip, FR_thigh, FR_calf, FL_hip, FL_thigh, FL_calf,
RR_hip, RR_thigh, RR_calf, RL_hip, RL_thigh, RL_calf,
FR_foot, FL_foot, RR_foot, RL_foot
```

MuJoCo 模型顺序为 `FL, FR, RL, RR`，因此：

```yaml
joint_mapping: [4,5,6, 0,1,2, 12,13,14, 8,9,10, 7,3,15,11]
```

### 6.3 关键参数（`policy/as2w/*.yaml`）

| 项 | 值 |
|---|---|
| 关节数 | 16（12 腿 + 4 轮） |
| 默认姿态 | `[0, 0.75, -1.5] × 4 + [0,0,0,0]` |
| 动作缩放 | 髋 0.125 / 其余腿 0.25 / 轮 8.0 |
| 站立 kp / kd | 40/40/60（轮 0）/ 2/2/3（轮 1.0） |
| 力矩限幅 | 60/60/90（轮 15） |
| 观测 | 57 维：`ang_vel(3)+gravity(3)+cmd(3)+dof_pos(16)+dof_vel(16)+actions(16)` |

### 6.4 MuJoCo 模型（`src/rl_sar_zoo/as2w_description/mjcf/`）

- `as2w.xml`：机体、16 个 `<motor>`、传感器（关节位置/速度/力矩、IMU 四元数/陀螺/加速度、线速度）
- `scene.xml` / `scene_terrain.xml`：平地 / 崎岖地形
- `keyframe home`：基座 `z=0.42`、默认关节角（仿真启动与 `R` 重置使用）
- 求解器：`cone="elliptic" impratio="100"`、`solref="0.02 1.0"`（与仓库其他轮足一致，避免接触颤振）
- 传感器顺序为 `FL,FR,RL,RR`，由 `joint_mapping` 映射到策略顺序

> ⚠️ `src/rl_sar_zoo/` 被 `.gitignore` 忽略（上游通过下载脚本生成）。本分支新增的 `as2w_description`、`go1_description`、`scale_x_description`、`dog1/dog2_description` 也在其中，**换机器或重新 clone 时需要手动拷贝**，否则 `rl_sim_mujoco <robot> scene` 会找不到场景文件。

### 6.5 FSM（`src/rl_sar/fsm_robot/fsm_as2w.hpp`）

```
Passive --0--> GetUp --1--> RL
   ^             |             |
   |             v             v
   +----- P ---- GetDown <--9--+
```

- Passive：`kp=0`，腿 `kd=8`、**轮 `kd=1`**（轮子惯量小，kd=8 在 200 Hz 显式阻尼下会自激抖动）
- GetUp：两段式（收腿 1 s → 站到默认姿态 2 s），使用 `fixed_kp/fixed_kd`
- RL：加载 `as2w/robot_lab`，进入策略控制

### 6.6 当前策略（`policy/as2w/robot_lab/`）

| 文件 | 说明 |
|---|---|
| `policy.onnx` / `policy.pt` | **当前生效**：robot_lab run `2026-12-13_10-43-08` 的 `model_5900` |
| `policy_2026-12-13_19-10-01_model5200.{onnx,pt}` | 另一次 run（4096 envs）的最新 checkpoint，已导入但**未启用** |

已知情况：

- `model_5900`：直行约 0.6 m/s、12 s 偏航约 −1°；**纯转向指令跟踪较弱**（0.5 rad/s 下 12 s 仅约 12°）
- 12-13 19:10 那次 run 的 4600 及以后 checkpoint 在 MuJoCo 中直行会偏航甚至原地转圈（训练奖励正常，属跨仿真器差异），该 run 的 2000–4000 版本可用
- 之前的 `model_3800` / `model_2600` 备份在 `/tmp/as2w_policy_backup_3800/`、`/tmp/as2w_policy_backup_2600/`（临时目录，重要的话请自行另存）

---

## 7. Go2W 说明

- 策略：`policy/go2w/robot_lab/policy.pt`，来自 robot_lab run `2026-12-12_17-48-51`（`model_1500`）
- 已按训练结果对齐：`default_dof_pos` 四腿大腿 0.80、`rl_kp` 25、轮 `action_scale` 5.0、`kd` 0.5、力矩 23.5
- 运行：`./cmake_build/bin/rl_sim_mujoco go2w scene`（或 `scene_terrain`）

---

## 8. 实机部署

```bash
# 1) ROS2 工作空间
cd ros2-ws/
colcon build --merge-install --symlink-install
source install/setup.bash

# 2) 启动电机通信 / 底层
bash motor.sh
ros2 topic echo /dm_states        # 检查电机状态

# 3) 启动实机控制
./cmake_build/bin/rl_real_<robot>
```

安全须知：

- 实机和仿真的 **`joint_mapping` 不同**，上机前必须逐关节核对，否则可能损坏硬件
- `default_dof_pos`、`rl_kp/kd`、`torque_limits` 等参数须与训练一致
- 首次上机建议吊起机器人或使用保护架，先验证 Passive/GetUp，再进入 RL

---

## 9. 相对上游的改动（本分支）

| 类别 | 内容 |
|---|---|
| 上游合并 | `rl_sdk` 支持 `default_commands`、`behavior` / `phase_clock` 观测、`ClearInput`；17 个 `policy/*/config.yaml` 增加 `default_commands` |
| 构建修复 | `src/rl_sar/CMakeLists.txt` 改为链接随仓库的 MuJoCo 3.2.7 绝对路径，避免系统 `/usr/local/lib` 的 3.3.3 抢先 |
| as2w 支持 | 新增 `policy/as2w/`、`src/rl_sar_zoo/as2w_description/`、`src/rl_sar/fsm_robot/fsm_as2w.hpp`、`fsm_all.hpp` 注册 |
| 仿真 | `rl_sim_mujoco.cpp`：go1/as2w 使用 `home` keyframe 重置；IMU/线速度传感器读取 |
| 工具 | 新增 `tools/export_rsl_checkpoint.py`（rsl_rl checkpoint → TorchScript/ONNX） |
| 新增机型 | `go1`（mob）、`scale_x`（12 DOF 双足，mjlab）、`as2w`（轮足）及其 FSM/策略/模型资产 |
| 实机包 | `ros2-ws/src/damiao_hscant`、`ros2-ws/src/dm_imu_jazzy`（本地电机/IMU 驱动） |
| go2w | 策略更新为 `model_1500`，config 对齐训练（默认姿态 0.8、kp 25） |
| 文档 | 重写 README.md（本文件） |

---

## 10. 常见问题

**Q: MuJoCo 加载时报 `unrecognized attribute: ls_iterations` / `actuatorfrcrange`？**
A: Python 里的 MuJoCo 版本过旧（< 3.x）。本仓库使用 3.2.7；用 C++ 仿真即可，或用脚本去掉这些属性后在 Python 中验证。

**Q: 策略加载失败？**
A: `model_XXXX.pt` 是 rsl_rl 训练 checkpoint，必须用 `play.py` 或 `tools/export_rsl_checkpoint.py` 导出；`config.yaml` 里 `model_name` 要和实际文件名一致。

**Q: 仿真加载后机器人抖动？**
A: 依次检查：① Passive 状态下轮子 kd 是否为 1（`fsm_as2w.hpp`）；② MJCF 是否使用 `cone="elliptic" impratio="100"` 与 `solref="0.02"`；③ 策略在零指令站立时是否给轮子下了大幅速度指令（换 checkpoint 或继续训练）。

**Q: 机器人一开始趴着不动？**
A: 正常，启动状态是 Passive。按 `0` 站起，再按 `1` 进入 RL。

**Q: `R` 重置后位置不对？**
A: as2w/go1 使用 MJCF 的 `home` keyframe；其他机型调用 `mj_resetData`，初始姿态由模型/`base.yaml` 决定。

---

## 11. 参考

- 上游：<https://github.com/fan-ziqi/rl_sar>（完整文档 [README_CN.md](README_CN.md)）
- 训练：<https://github.com/fan-ziqi/robot_lab>（IsaacLab）
- as2w 训练/资产：本地 `go1_tasks` 项目（mjlab）
- MuJoCo：<https://mujoco.org>
