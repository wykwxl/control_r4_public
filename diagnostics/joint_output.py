"""R4 和 R5 关节诊断共用的记录与终端显示，不连接设备。"""
import json
import os

LEGS = ('左前', '右前', '左后', '右后')


def write_record(path, record):
    temporary = path.with_suffix('.json.tmp')
    with temporary.open('w', encoding='utf-8') as stream:
        json.dump(record, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())
    temporary.replace(path)


def show(state):
    released = [j for j, value in enumerate(state['released_joints']) if value]
    print('当前释放：'+(' '.join('J'+str(j+1) for j in released) or '无')+'；其余轴保留原电机端位置PD。', flush=True)
    for j in released:
        print(f'  J{j+1}（{LEGS[j//4]}J{j%4+1}）实际={state["q_deg"][j]:+.3f}° '
              f'相对本次释放={state["release_delta_deg"][j]:+.3f}° '
              f'电机反馈={state["torque_nm"][j]:+.3f}N·m；发送Kp/Kd/力矩=0', flush=True)
