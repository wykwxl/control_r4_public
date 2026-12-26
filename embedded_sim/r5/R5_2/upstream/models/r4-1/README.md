# R4-1 四足机器人模型

R4-1 是根据 `models/parameter/small` 中的新四足CAD资料整理的16电机MuJoCo模型。目录结构、逻辑关节命名和执行器接口参考 `models/r4`，原R4目录和模型未被修改。

## 默认装配来源

默认使用：

- `parameter/small/2-未装电源安装板/装配体2.xml`
- `parameter/small/装配体2 物料明细表.XLSX`

BOM中的 `P-BD-02` 备注为“暂时不装”，所以默认模型采用未安装该部件的装配。`parameter/small/1/装配体2.xml` 作为包含该部件的可选CAD来源记录在 `source_manifest.json`，但不用于当前运行模型。

## 生成文件

- `climb_robot_r4_1_torque10.xml`
- `climb_robot_r4_1_torque15.xml`
- `climb_robot_r4_1_torque20.xml`
- `meshes/*.stl`：由新STEP文件转换的二进制STL，每个网格均低于MuJoCo的20万面限制。
- `component_mass_mapping.csv`：BOM单件质量、数量与CAD导出质量的对应关系。
- `source_manifest.json`：源文件校验值、网格面数、总质量和默认装配选择。

模型按BOM覆盖后的部件总质量为 `13.641788 kg`。质心和惯量方向来自新CAD；BOM质量与CAD质量不同时，按质量比例缩放零件惯量。几何尺寸始终以STEP为准，BOM的包络尺寸只作说明；`P-LG-02`、`P-LG-03`、`P-LG-07`、`零件2` 的BOM包络与STEP边界存在差异，具体数值记录在 `source_manifest.json`。

## 接口约定

- 坐标系：`+X`向前、`+Y`向左、`+Z`向上。
- 四腿：`front_left`、`front_right`、`rear_left`、`rear_right`。
- 每腿关节：`j1`～`j4`，共16个电机。
- 浮动基座：`base_free`。
- 模型规模：`nq=23`、`nv=22`、`nu=16`。
- 保留 `*_sole`、`*_tcp`、`*_sole_contact`、`*_suction_anchor`、`*_suction_weld` 接口。
- 四个吸附weld默认关闭。

关节零位的零件位姿与新CAD装配一致。每个关节坐标系的原点均位于对应IM6014网格的几何包围盒中心；该中心在电机局部坐标中为 `[-8.65, 0, 0] mm`。电机局部 `-X` 所在输出轴线定义为关节局部 `+Z`，所有hinge均在子body原点使用 `pos="0 0 0" axis="0 0 1"`。轴线的正方向继续采用R4逻辑约定（J1/J3朝全局 `+Z`，J2/J4朝全局 `+X`），不会改变原控制器的关节正负号。

横向坐标轴参考 `base_walk/v2_r1-3` 使用的R1-3模型约定：J1/J3的局部 `+X` 取全局 `+X` 在轴法平面上的投影；J2/J4的局部 `+X` 取全局 `+Y` 的投影，再由右手定则得到局部 `+Y`。每个 `*_jN_frame` site 都与对应子body使用完全相同的相对 `pos` 和 `quat`，因此在MuJoCo中显示site frame即可直接检查电机坐标系。

J2和J3分别取自两台电机，不再共用坐标原点；改用电机几何中心后，四条腿的J2—J3坐标原点间距均为 `83.239 mm`（CAD计算值）。新CAD中各腿存在小幅装配角差，因此不同关节body的 `quat` 会保留输出轴的实际方向，而不是强行忽略装配误差。

## 重新生成

已生成的XML和STL可直接使用。只有STEP比交付网格更新时才需要Gmsh：

```bash
cd /home/lulu/project/climb/OpenLoong-Dyn-Control-main/climbrobo
GMSH=/path/to/gmsh python3 models/r4-1/generate_r4_1.py
```

生成器会核对BOM质量和数量、CAD实例数量、部件分组、总质量以及单网格面数。Gmsh 4.13.1用于本次交付网格转换。

## 验证

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)" --target climbrobo_check_model
build/bin/climbrobo_check_model \
  models/r4-1/climb_robot_r4_1_torque10.xml \
  --expect-nq 23 --expect-nv 22 --expect-nu 16 --steps 100
```

三个力矩版本均已完成模型加载和100步无控制仿真检查。坐标原点移到电机几何中心后，`v1-1_r4` 的16轴键盘仿真程序仍能加载torque20模型：5秒保持稳定；28秒前进约 `+0.736 m`（偏航 `-3.32°`）、后退约 `-0.710 m`（偏航 `-1.11°`），两者均无力矩饱和。90°右转回归在 `-91.98°` 自动停止；左转能完成并停止，但到达 `+96.54°`，尚未通过±2°专用转向判据。现有R4控制参数尚未针对R4-1的新CAD动力学完成调参；上述结果不代表专用控制器或实机验证。
