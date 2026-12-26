# R4-1 单足顺序控制器

本目录由 `v0-2_r4` 复制并适配新机器人模型，默认加载：

`models/r4-1/climb_robot_r4_1_torque20.xml`

独立程序名为 `base_walk_v0_2_r4_1`，独立CMake缓存项为 `V0_R4_1_MODEL_PATH`。原 `v0-2_r4` 的程序、模型配置和源文件不受影响。

## 构建与运行

从 `climbrobo` 目录执行：

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target base_walk_v0_2_r4_1 -j4
./build/bin/base_walk_v0_2_r4_1 --continuous
```

默认顺序为前左、后右、前右、后左，每次只摆动一条腿。窗口空格暂停，Esc关闭。

```sh
./build/bin/base_walk_v0_2_r4_1 --headless --check-model
./build/bin/base_walk_v0_2_r4_1 --headless --check-static
./build/bin/base_walk_v0_2_r4_1 --headless --check-gait --cycles 4
./build/bin/base_walk_v0_2_r4_1 --continuous --mode left
./build/bin/base_walk_v0_2_r4_1 --continuous --mode right
ctest --test-dir build -R '^base_walk_v0_2_r4_1_' -LE endurance --output-on-failure -j3
```

`--mode left/right` 沿用每四腿一轮默认5°的转向参考，并非90°键盘转向控制器。`--gravity-gain 0` 可关闭重力前馈用于仿真对照。

## 模型适配

R4-1电机轴使用各自局部Z轴，脚部body坐标系不再直接代表吸盘法向。因此：

- 足底姿态IK、首次触地/确认落地倾角和日志统一使用 `*_sole_contact` 的世界姿态，不能使用foot body的Z轴。
- J4空中调平按模型实际世界转轴与吸盘法向求解，使法向尽量接近世界竖直方向，不再套用旧R4的J2/J3解析公式。
- 避碰零件名匹配新模型的左右镜像支架，仍检查吸盘与J2电机、J2支架和踝部零件。
- 保留起飞角度附近8°的J4空中调整范围、下降渐进调平、原水平步幅和节拍。
- 保留位置PD加限幅缓变重力前馈，以及已完成的IK提前收敛、缓冲复用和包围球快速剔除优化。物理及控制更新仍为1 kHz。

默认Kp=135、Kd=3；摆动腿重力前馈增益0.5，每轴前馈限幅2 N·m、变化率4 N·m/s，合成力矩受所选XML限制。以上为模型仿真参数，本程序没有真实电机通信。

## R4-1验证记录（2026-11-05）

7项非耐久CTest全部通过：模型加载、3秒静态保持、前进、左右转、单次落地及跨轮过渡。默认四次单足摆动：

| 指标 | R4-1实测 |
|---|---:|
| 一轮前进距离 | 0.127 m |
| 底盘最大倾角 | 0.632° |
| 首次触地最大吸盘倾角 | 2.856° |
| 确认落地最大吸盘倾角 | 1.558° |
| 实际力矩峰值 | 6.121 N·m |
| 重力前馈峰值 | 1.139 N·m |
| 力矩饱和次数 | 0 |
| 被检查零件对最大穿透量 | 0 m |

首次触地以足底力小于1 N持续40 ms后再次超过1 N统计。确认落地采用原持续接触判据，两种倾角分别报告。CAD检查覆盖所列零件对及离散采样，不代表完整机械扫掠证明。

复制来源目录中的R4性能、步态和真机驱动排查记录不作为R4-1验收结果；新模型使用此处独立验证记录。100次耐久测试保留为可选测试，尚未在本轮执行。
