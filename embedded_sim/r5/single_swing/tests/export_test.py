#!/usr/bin/env python3
# 功能与用途：在板端核对独立规划程序身份、四腿实际导出、五个静止边界及几何审计，不访问硬件。
import argparse
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile

if not sys.platform.startswith('linux'):
    raise RuntimeError('独立规划导出检查只在RK3588/Linux维护窗口执行')
HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE.parents[2]))
spec = importlib.util.spec_from_file_location('single_swing_export_adapter', HERE/'adapter.py')
adapter = importlib.util.module_from_spec(spec)
spec.loader.exec_module(adapter)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', required=True, type=Path)
    args = parser.parse_args()
    identity = adapter.context()
    emitted = json.loads(subprocess.run([str(args.binary), '--export-identity'],
                                       check=True, capture_output=True, text=True).stdout)
    for key in ('version', 'model_sha256', 'source_sha256', 'rate_hz'):
        if emitted.get(key) != identity[key]:
            raise RuntimeError('独立规划导出身份不符：'+key)
    with tempfile.TemporaryDirectory(prefix='r5_single_swing_export_') as folder:
        output = Path(folder)/'reference.csv'
        result = subprocess.run([str(args.binary), '--headless', '--check-gait', '--segmented', '--cycles', '4',
                                 '--hardware-trajectory', str(output)], capture_output=True, text=True)
        if result.returncode:
            raise RuntimeError(result.stdout+'\n'+result.stderr)
        details = adapter.csv_details(output)
        audits = [line for line in result.stdout.splitlines() if line.startswith('SEGMENT_AUDIT ')]
        if len(audits) != 1:
            raise RuntimeError('独立规划缺少唯一几何审计记录')
        adapter.audit_details(audits[0])
        print(json.dumps(dict(profile=identity['profile'], rows=details['rows'],
                              boundary_indices=[point['after_index'] for point in details['boundaries']],
                              lift_joint_peaks_deg=details['lift_joint_peaks_deg']), ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
