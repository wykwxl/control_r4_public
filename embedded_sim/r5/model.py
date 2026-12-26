# 功能与用途：检查R5模型XML、资源与模型身份，仅作资产核验，不启动仿真或电机。
"""R5 model asset inspection, standard library only; no simulator/motor imports."""
import hashlib
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
LEGS = ('front_left', 'front_right', 'rear_left', 'rear_right')
JOINTS = [f'{leg}_j{j}' for leg in LEGS for j in range(1, 5)]


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def numeric(text, count=None):
    values = [float(x) for x in text.split()]
    require(all(math.isfinite(x) for x in values), '模型包含非有限数值')
    require(count is None or len(values) == count, '模型数值维数不符')
    return values


def inspect_model(torque=20):
    require(torque in (10, 15, 20), 'XML版本只能选择10/15/20；这不是实机预算设置')
    registry = json.loads((HERE/'versions.json').read_text(encoding='utf-8'))
    model = registry['models'][str(torque)]
    path = HERE/model['path']
    require(digest(path) == model['sha256'], '新模型XML与导入清单身份不符：'+str(path))
    raw = path.read_bytes()
    require(b'<!DOCTYPE' not in raw and b'<!ENTITY' not in raw, '不接受外部XML实体')
    try:
        xml = ET.fromstring(raw)
    except ET.ParseError as error:
        raise RuntimeError('新模型XML无法解析：'+str(error)) from error
    require(xml.tag == 'mujoco' and not xml.findall('.//include'), '需要独立、完整的MuJoCo XML')
    compiler = xml.find('compiler')
    require(compiler is not None and compiler.get('angle') == 'degree', '新模型角度单位应为degree')
    world = xml.find('worldbody')
    require(world is not None, '缺少worldbody')
    joints = world.findall('.//joint')
    require([node.get('name') for node in joints] == JOINTS, '16轴名称或FL/FR/RL/RR顺序不符')
    require(all(node.get('type') == 'hinge' and numeric(node.get('axis', ''), 3) == [0., 0., 1.] for node in joints),
            '新模型关节应沿各自局部+Z转动')
    free = world.findall('.//freejoint')
    require(len(free) == 1 and free[0].get('name') == 'base_free', '浮动基座接口不符')
    actuator = xml.find('actuator')
    require(actuator is not None, '缺少actuator')
    motors = list(actuator)
    require([node.get('joint') for node in motors] == JOINTS and all(node.tag == 'motor' for node in motors),
            '执行器数量、类型或16轴映射不符')
    require(all(numeric(node.get('ctrlrange', ''), 2) == [-torque, torque] for node in motors),
            'XML执行器ctrlrange与所选模型版本不符')
    meshdir = (path.parent/compiler.get('meshdir', '')).resolve()
    assets = []
    expected_assets = registry['mesh_files']
    for node in xml.findall('./asset/mesh'):
        mesh = (meshdir/node.get('file', '')).resolve()
        require(mesh.is_relative_to((HERE/'models').resolve()), '网格资源越出R5模型目录')
        require(mesh.is_file(), '缺少新模型网格：'+str(mesh))
        rel = mesh.relative_to(HERE).as_posix()
        require(expected_assets.get(rel) == digest(mesh), '网格与导入清单身份不符：'+rel)
        data = mesh.read_bytes()
        require(len(data) >= 84, 'STL文件过短：'+rel)
        triangles = struct.unpack_from('<I', data, 80)[0]
        require(len(data) == 84+50*triangles and 0 < triangles < 200000, 'STL大小或面数不符：'+rel)
        assets.append(dict(name=node.get('name'), path=rel, triangles=triangles))
    total_mass = 0.
    for node in world.findall('.//inertial'):
        mass = numeric(node.get('mass', ''), 1)[0]
        require(mass > 0, '刚体质量须为正')
        total_mass += mass
        if 'fullinertia' in node.attrib:
            xx, yy, zz, xy, xz, yz = numeric(node.get('fullinertia'), 6)
            determinant = xx*yy*zz+2*xy*xz*yz-xx*yz*yz-yy*xz*xz-zz*xy*xy
            require(xx > 0 and xx*yy-xy*xy > 0 and determinant > 0, '惯量张量不满足正定条件')
        else:
            require(all(x > 0 for x in numeric(node.get('diaginertia', ''), 3)), '主惯量须为正')
    require(abs(total_mass-registry['component_mass_kg']) < 1e-8, '模型总质量与交付记录不符')
    home = xml.find('./keyframe/key[@name="home"]')
    require(home is not None and len(numeric(home.get('qpos', ''))) == 23, 'HOME应有23维qpos')
    require(all(xml.find(f'.//site[@name="{leg}_tcp"]') is not None for leg in LEGS), 'TCP接口不完整')
    return dict(model_family='R5', source_model_name=registry['source_model_name'],
                model=str(path), model_sha256=model['sha256'], xml_torque_variant_nm=torque,
                hardware_torque_budget_changed=False, expected_nq=23, expected_nv=22, nu=len(motors),
                joint_order=JOINTS, mesh_count=len(assets), mesh_assets=assets, component_mass_kg=total_mass,
                gait_in_archive=False, gait_classification='not_applicable_model_only',
                gait_archive_scope='original r4-1.zip model archive; integrated profiles listed separately',
                integrated_profiles=list(registry.get('profiles', {})),
                single_leg_profile=registry.get('profiles', {}).get('R5_1'), diagonal_profile=registry.get('profiles', {}).get('R5_2'),
                action_profile=registry.get('profiles', {}).get('R5_2-1'),
                inspection='static XML/resource inspection only', mujoco_loaded=False,
                simulation_run=False, hardware_entry_enabled=registry.get('hardware_entry_available', False),
                hardware_calibration_confirmed=False, existing_R4_models_unchanged=True)
