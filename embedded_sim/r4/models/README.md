# R4 四足机器人模型

R4 是依据以下两份原始资料重新生成的 16 电机四足 MuJoCo 模型：

- `models/archive/climbrobo_four/BH-001.xml`：SolidWorks/Simscape 装配层级、零位变换、零件质心与惯量。
- `models/parameter/BH-部件重量.xlsx`：实物部件重量。表中给出树脂/铝合金两个重量时，按备注“先用树脂”采用第一个值。

运行以下命令可重新生成模型和二进制 STL：

```bash
cd /home/lulu/project/climb/OpenLoong-Dyn-Control-main/climbrobo
python3 models/r4/generate_r4.py
```

生成文件：

- `climb_robot_r4_torque10.xml`：默认控制开发版本，控制范围 `+/-10 N*m`。
- `climb_robot_r4_torque15.xml`、`climb_robot_r4_torque20.xml`：较高控制范围版本。
- `component_mass_mapping.csv`：Excel/CAD 质量来源和覆盖关系。
- `meshes/*.stl`：由归档 ASCII STL 转换的二进制 STL，几何不缩减，文件名改为 ASCII。

## 模型约定

- 坐标系沿用 CAD：`+X` 为前、`+Y` 为左、`+Z` 为上。
- 四条腿命名为 `front_left`、`front_right`、`rear_left`、`rear_right`。
- 每条腿有四个转轴，CAD 零位下的世界轴顺序为 `Z-X-Z-X`；换到腿的侧向局部坐标后与 R1-3 的 `Z-Y-Z-Y` 设计等价。
- 浮动机身使用 `base_free`，模型规模为 `nq=23`、`nv=22`、`nu=16`。
- 每个末端提供 `*_sole`、`*_tcp`、`*_sole_contact`、`*_suction_anchor` 和 `*_suction_weld`，接口风格与 R1-3 一致。
- 四个吸附 weld 默认关闭，只用于仿真控制开发，不代表真实吸盘的压力、泄漏或脱附模型。

## 质量与惯量

模型总部件质量约为 `14.511909 kg`。Excel 中未列出的 `P-LG-09` 保留 `BH-001.xml` 的 CAD 导出质量。惯量和质心来自 CAD；当 Excel 覆盖质量时，零件惯量按质量比例缩放，再通过平行轴定理聚合到各 MuJoCo 刚体。

`P-LG-01` 的 `97.049 g` 映射以及其余无文字零件名的 Excel 行，是依据表格内嵌零件图和 CAD 外形完成的。具体映射保存在 `component_mass_mapping.csv`。

关节范围是用于模型调试的暂定安全范围，不是实机机械限位认证值。IM6014 的 `31.7 N*m` 仅记录峰值上限，也不是连续工作扭矩。

## 检查

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j"$(nproc)" --target climbrobo_check_model
build/bin/climbrobo_check_model models/r4/climb_robot_r4_torque10.xml \
  --expect-nq 23 --expect-nv 22 --expect-nu 16 --steps 100
```

