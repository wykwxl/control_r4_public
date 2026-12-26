# 功能与用途：自动化回归：检查R5对角步态的R5_2-1各方向有限参考导出契约，用于板端或隔离测试环境中的功能验证。
"""Board-side, no real motors. Requires an explicitly built exporter.

Not executed on the affected Windows/WSL workstation.
"""
import csv
import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile

HERE=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('r5_adapter',HERE/'adapter.py')
adapter=importlib.util.module_from_spec(spec);spec.loader.exec_module(adapter)
binary=Path(sys.argv[1]).resolve()
with tempfile.TemporaryDirectory() as folder:
    forward=None
    for direction in adapter.DIRECTIONS:
        path=Path(folder)/(direction+'.csv')
        subprocess.run([str(binary),'--direction',direction,'--cycles','8','--output',str(path)],check=True)
        assert adapter.csv_valid(path,direction,8),direction+' contract failed'
        with path.open() as stream:
            stream.readline();rows=list(csv.DictReader(stream))
        # Independent supplied forward oracle, not a second implementation of
        # the planner. All 5,900 original samples must agree, in axis order.
        if direction=='forward':
            forward=rows
            with (HERE/'upstream/reference/frozen_C_position_commands_100hz.csv').open(newline='') as stream:
                source=list(csv.DictReader(stream))
            assert len(source)==5900
            for i,reference in enumerate(source):
                assert abs(float(rows[i]['t_s'])-float(reference['time_s']))<1e-9
                for name in adapter.NAMES:
                    assert abs(float(rows[i][name+'_q_cmd_rad'])-float(reference[name+'_q_target_rad']))<1e-8,(i,name)
        # Mode-specific sides must preserve the supplied asymmetry, rather
        # than accidentally exporting the same forward curve for both turns.
        if direction in ('left','right'):
            for row,original in zip(rows,forward):
                for j,name in enumerate(adapter.NAMES):
                    inner=(j//4 in (0,2)) if direction=='left' else (j//4 in (1,3))
                    factor=(-.85 if direction=='left' else -.80) if inner and j%4 in (0,2) else 1.
                    for suffix in ('_q_cmd_rad','_dq_cmd_rad_s'):
                        assert abs(float(row[name+suffix])-factor*float(original[name+suffix]))<1e-8,(direction,name)
print('R5 WSAD export/oracle contracts passed; no physical motor access.')
