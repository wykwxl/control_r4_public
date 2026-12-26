# 功能与用途：安装独立网页和控制套接字单元，保留项目外的控制密钥。
import ipaddress
import os
from pathlib import Path
import re
import secrets
import stat
import subprocess
import sys
import tempfile


STATE = Path('/var/lib/im6014-monitor')
KEY = STATE/'control.key'
ROOT = Path(__file__).resolve().parents[1]
UNITS = ('im6014-monitor-control.socket', 'im6014-monitor-control.service', 'im6014-monitor.service')
LOCAL_NETWORKS = tuple(ipaddress.IPv4Network(value) for value in ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))


def load_key():
    info = KEY.lstat()
    if not stat.S_ISREG(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o077:
        raise RuntimeError('网页控制密钥必须是root拥有的私有文件')
    key = KEY.read_text(encoding='ascii').strip()
    if not re.fullmatch(r'[A-Za-z0-9_-]{32,128}', key):
        raise RuntimeError('网页控制密钥格式无效')
    return key


def install(host, port):
    if os.geteuid() != 0:
        raise RuntimeError('网页服务安装需要板端root')
    if host is None:
        raise RuntimeError('安装时请指定已确认的板端IPv4地址，或使用127.0.0.1配合SSH隧道')
    address = ipaddress.IPv4Address(host)
    if not (address.is_loopback or any(address in network for network in LOCAL_NETWORKS)):
        raise RuntimeError('开机网页只绑定明确的内网IPv4地址')
    if any(c in str(ROOT) or c in sys.executable for c in ('\n', '\r', '"', '\\', '%', '$')):
        raise RuntimeError('不支持的项目或Python路径')

    STATE.mkdir(mode=0o700, exist_ok=True)
    info = STATE.lstat()
    if not stat.S_ISDIR(info.st_mode) or info.st_uid != 0 or info.st_mode & 0o077:
        raise RuntimeError('网页控制配置目录权限异常')
    try:
        fd = os.open(KEY, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600)
    except FileExistsError:
        pass
    else:
        with os.fdopen(fd, 'w', encoding='ascii') as stream:
            stream.write(secrets.token_urlsafe(32)+'\n')
    load_key()

    for unit in UNITS:
        content = (ROOT/'monitoring'/(unit+'.in')).read_text(encoding='utf-8')
        content = (content.replace('@ROOT@', str(ROOT)).replace('@PYTHON@', sys.executable)
                   .replace('@HOST@', str(address)).replace('@PORT@', str(port)))
        dest = Path('/etc/systemd/system')/unit
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=dest.parent, delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(content)
        try:
            temporary.chmod(0o644)
            temporary.replace(dest)
        finally:
            temporary.unlink(missing_ok=True)
    subprocess.run(('systemctl', 'daemon-reload'), check=True)
    print(f'网页服务已安装。网址 http://{address}:{port}/，控制密钥在 {KEY}。')
    print('本操作没有启动服务。设为开机自启使用 systemctl enable --now im6014-monitor.service。')
