# 功能与用途：让R5板端及本地工具一致定位已保护的实机配置。
from pathlib import Path
import os

PROJECT = Path(__file__).resolve().parents[2]
PERSISTENT_CONFIG = Path('/var/lib/im6014-r5/hardware.conf')


def hardware_config(project=PROJECT):
    root = Path(project)
    if os.name=='posix' and root.resolve()==PROJECT:
        if PERSISTENT_CONFIG.parent.exists() or PERSISTENT_CONFIG.parent.is_symlink():
            # A missing pinned file is an error, not a reason to use uploaded bytes.
            return PERSISTENT_CONFIG
    return root/'runtime/R5/hardware.conf'
