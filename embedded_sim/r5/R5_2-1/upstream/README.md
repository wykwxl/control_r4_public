# R4-1 V1.1 键盘行走控制器

该目录是面向 `models/r4-1/climb_robot_r4_1_torque20.xml` 的独立控制策略，来源于 `base_walk/v1-1_r4`，不修改原R4控制器。程序要求R4-1模型revision不低于4，默认模型SHA-256为 `e11302b42176e7435dc8ac38ef3e0ca4d3bd15c65b4b79d1d9c44b94d43b6321`。

本控制器仅用于MuJoCo仿真和离线接口验证。它没有串口、CAN、电机使能、自动回零或真实编码器后端，不可直接控制实机。

## 控制模式

- `W`：前进。
- `S` 或 `X`：后退。
- `A`：相对当前航向左转90°，完成后自动保持。
- `D`：相对当前航向右转90°，完成后自动保持。
- `Space`：在安全半周期边界进入保持。
- `P`：暂停/继续。
- `R`：复位仿真。
- `Q` 或 `Esc`：退出。

控制器保持原R4的100 Hz、16轴逻辑顺序、前进轨迹和后退轨迹：`FL/FR/RL/RR`，每腿依次为J1～J4。J4保持HOME，吸附weld保持关闭。仿真伺服仍为统一位置PD：`tau = 120*(q_ref-q) - 2.5*dq`，由R4-1 torque20模型限制到±20 N·m。

转向采用差动步态：外侧J1/J3保持前进轨迹，左转时内侧使用 `-0.85` 倍反向轨迹，右转时内侧使用 `-0.80` 倍。航向闭环只在3.5秒C2静止边界切换状态；接近目标时按剩余航向缩小最后半周期。R4-1左转存在明显惯性续转，因此最后半周期允许最小 `-0.5` 的有界反向差动制动，避免整步越过90°。这不会改变16轴输入输出接口。

## 构建与运行

```bash
cd /home/lulu/project/climb/OpenLoong-Dyn-Control-main/climbrobo/base_walk/v1-1_r4-1
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure

# 打开MuJoCo可视化窗口
./build/r4_1_keyboard_teleop

# 无图形回归
./build/r4_1_keyboard_teleop --headless --seconds 75 --mode left \
  --turn-degrees 90 --check-turn
./build/r4_1_keyboard_teleop --headless --seconds 75 --mode right \
  --turn-degrees 90 --check-turn
./build/r4_1_keyboard_teleop --headless --seconds 28 --mode backward \
  --check-backward
```

也可以从仓库根目录构建目标 `r4_1_keyboard_teleop`，新目录已加入 `base_walk/CMakeLists.txt`。

## 当前仿真回归

在R4-1 torque20 revision 4模型上：

- 保持5秒稳定，最大力矩约 `3.18 N·m`。
- 前进28秒约 `+0.736 m`，偏航约 `-3.32°`，无力矩饱和。
- 后退28秒约 `-0.710 m`，偏航约 `-1.11°`，无力矩饱和。
- 左转90°最终约 `+91.47°`，自动保持，无力矩饱和。
- 右转90°最终约 `-88.98°`，自动保持，无力矩饱和。

上述结果是特定MuJoCo模型的仿真回归，不是实机性能或安全认证。实机使用前仍需完成16台电机ID、方向、零位、减速比、机械限位、反馈超时、急停和支撑条件标定。
