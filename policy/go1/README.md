# Go1 MoB MuJoCo sim2sim

此方案使用 rl_sar 的 C++ MuJoCo/FSM 框架，加载由 Go1 MoB 检查点导出的 `mob/mob_6300.onnx`，输入 1710 维观测，输出 12 维动作。模型来自 mjlab 的 Go1 MoB `model_6300.pt` 训练结果。Go1 的 `scene.xml` 和 `scene_terrain.xml` 使用与 Go2 对应场景相同的障碍布局；后者还包含两张高度场。MoB 策略在平地训练，障碍与高度场属于分布外测试。

在 rl_sar 仓库根目录构建并启动：

```bash
cmake --build cmake_build --target rl_sim_mujoco -j2
cmake_build/bin/rl_sim_mujoco go1 scene
# 完整障碍场与高度场：
cmake_build/bin/rl_sim_mujoco go1 scene_terrain
```

键盘可在 MuJoCo 窗口或启动程序的终端输入。按 Enter 开始或暂停仿真。Go1 启动和按 `R` 重置时使用默认弯腿姿态；`P` 模式以 PD 保持该姿态，不是零刚度模式。按 `0` 起身，等待起身过程结束，再按 `1` 启用策略；`9` 让机器人趴下。

策略运行时可使用以下按键：

| 按键 | 功能 |
| --- | --- |
| `W`/`S`、`A`/`D`、`Q`/`E` | 调整前后、横向和转向速度 |
| 空格 | 将速度指令清零 |
| `2`/`3`/`4`/`5` | 选择 Pronk（四足同跳）/Trot（对角小跑）/Bound（前后足成对跳）/Pace（同侧足成对走） |
| `Z`/`X` | 降低/升高机身高度指令 |
| `C`/`V` | 减小/增大俯仰指令 |
| `F`/`G` | 降低/提高步频 |
| `B`/`M` | 缩小/增大站姿宽度 |
| `H`/`J` | 降低/提高摆腿高度 |

使用兼容的 `/dev/input/js0` 手柄时，`A` 起身，`B` 趴下，`RB+DPadUp` 启用策略，`Y` 循环切换步态，`LB`/`RB` 降低/升高机身高度；左摇杆控制前后与横向速度，右摇杆控制转向。D-pad 上/下调整步频，左/右调整机身俯仰；`LB+D-pad` 上/下调整站宽，左/右调整摆腿高度。方向键每次按下调整一次。

检测到 Microsoft Thunderobot G30S TE 时，Go1 自动使用 `A=0、B=1、X=3、Y=4、LB=6、RB=7`；其他手柄使用常见 Xbox 编号。若 `RB` 编号不同，可用 `RL_SAR_JS_RB=5 cmake_build/bin/rl_sim_mujoco go1 scene` 覆盖。D-pad 使用轴 6/7；用 `jstest /dev/input/js0` 核对实际设备。摇杆轴须先回中才启用速度控制；若提示未居中，拨动左右摇杆并松开，待控制台提示已启用。若轴值仍不回中，检查手柄连接模式或校准。摇杆速度未启用时，其他按钮仍可使用。

底层控制频率为 200 Hz，策略推理频率为 50 Hz。每帧观测有 57 维；按观测项排列、每项内部从旧到新的 30 帧历史组成 1710 维 ONNX 输入。关节顺序为 FR、FL、RR、RL，每条腿依次为髋关节、大腿关节、小腿关节。
