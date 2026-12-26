# 功能与用途：组织原吸盘应用的状态查询、配置修改、日志和恢复操作。
"""Application control layer: status, logging, mode changes, and restore."""
import csv
import datetime as dt
from pathlib import Path
import time

from .protocol import SensorError, signed_u16
from .sensor import MODES, UNITS, kpa_to_raw
from .storage import load_restore, write_backup


class SuctionController:
    """Controls sensor monitoring and comparison modes.

    Pump and valve outputs are deliberately absent until their electrical
    specifications and board driver channels are configured.
    """

    def __init__(self, sensor, project_config, paths):
        self.sensor = sensor
        self.config = project_config
        self.paths = paths

    def probe(self):
        value = self.sensor.read_pressure_raw()
        signed_value = signed_u16(value)
        print(
            "通信响应CRC通过：raw_unsigned=%d raw_hex=0x%04X signed=%d"
            % (value, value, signed_value)
        )
        print("JC-101 当前 kPa 单位候选压力: %.1f kPa" % (signed_value / 10))

    def status(self):
        config = self.sensor.read_config()
        labels = {
            0x10: "EASY目标", 0x11: "上限Hi", 0x12: "下限Lo",
            0x13: "输出模式", 0x14: "显示颜色", 0x15: "压力单位",
            0x16: "NO/NC", 0x17: "反应时间代码", 0x18: "应差等级", 0x19: "ECO",
        }
        print("JC-101 PNP 配置（地址为十六进制；负数按 int16 补码解释）")
        for register, raw in config.items():
            text = str(raw)
            if register in (0x10, 0x11, 0x12):
                value = signed_u16(raw)
                text = str(value) + (" / %.1f kPa" % (value / 10) if config[0x15] == 1 else " / 当前单位换算待确认")
            elif register == 0x13:
                text = MODES.get(raw, "未知")
            elif register == 0x15:
                text = UNITS.get(raw, "未知")
            elif register == 0x16:
                text = {0: "NO", 1: "NC"}.get(raw, "未知")
            print("0x%04X %-12s %s (0x%04X)" % (register, labels[register], text, raw))
        pressure = signed_u16(self.sensor.read_pressure_raw())
        print("当前压力: " + ("%.1f kPa" % (pressure / 10) if config[0x15] == 1 else "raw=%d" % pressure))
        print("OUT1: %d" % self.sensor.read_out1())
        return config

    def backup(self, path=None):
        registers = self.sensor.read_config()
        target = Path(path) if path else self.paths.unique(self.paths.backups, "config", ".json")
        return write_backup(self.config.sensor, registers, target)

    def set_mode(self, kind, threshold=None, low=None, high=None, polarity=None):
        current = self.sensor.read_config()
        if current[0x15] != 1:
            raise SensorError("模式测试要求传感器当前单位为 kPa；程序不会自动修改单位")
        if kind not in ("easy", "hys", "window"):
            raise SensorError("不支持的比较模式: " + str(kind))
        target = dict(current)
        target[0x13] = {"easy": 0, "hys": 1, "window": 2}[kind]
        if kind == "easy":
            if threshold is None or low is not None or high is not None:
                raise SensorError("EASY 请仅指定 --threshold，单位 kPa")
            target[0x10] = kpa_to_raw(threshold) & 0xFFFF
        else:
            if low is None or high is None or threshold is not None:
                raise SensorError("HYS / WINDOW 请指定 --low 和 --high，单位 kPa")
            low_raw, high_raw = kpa_to_raw(low), kpa_to_raw(high)
            if low_raw >= high_raw:
                raise SensorError("要求 low < high，例如 -0.3 < -0.1")
            target[0x12], target[0x11] = low_raw & 0xFFFF, high_raw & 0xFFFF
        if polarity is not None:
            target[0x16] = {"no": 0, "nc": 1}[polarity]
        backup_path = self.paths.unique(self.paths.backups, "before_mode", ".json")
        write_backup(self.config.sensor, current, backup_path)
        print("测试将改变 OUT1 判定；所有写入使用功能码06并读回。")
        try:
            self.sensor.apply_test_values(current, target)
        except BaseException:
            print("配置未完成，可能已有部分参数改变；原值备份: " + str(backup_path))
            raise
        print(
            "配置完成。mode=%s，polarity=%s；备份=%s"
            % (MODES[target[0x13]], "NC" if target[0x16] else "NO", backup_path)
        )
        return backup_path

    def apply_profile(self, name):
        if name not in self.config.profiles:
            raise SensorError("找不到模式配置: %s；可用: %s" % (name, ", ".join(sorted(self.config.profiles))))
        profile = self.config.profiles[name]
        print("应用配置 %s：%s" % (name, profile.get("purpose", "")))
        return self.set_mode(
            profile["kind"],
            threshold=profile.get("threshold_kpa"),
            low=profile.get("low_kpa"),
            high=profile.get("high_kpa"),
            polarity=profile.get("polarity"),
        )

    def restore(self, path):
        saved = load_restore(path, self.config.sensor)
        current = self.sensor.read_config()
        if current[0x15] != 1 or saved[0x15] != 1:
            raise SensorError("当前和备份的单位均须为 kPa，避免恢复时误换算")
        current_backup = self.paths.unique(self.paths.backups, "before_restore", ".json")
        write_backup(self.config.sensor, current, current_backup)
        self.sensor.apply_test_values(current, saved)
        print("已恢复目标值、上下限、NO/NC 和输出模式；恢复前配置备份: " + str(current_backup))

    def monitor(self, interval, count, csv_path):
        handle = None
        writer = None
        if csv_path is not None:
            path = Path(csv_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            handle = path.open("x", encoding="utf-8-sig", newline="")
            writer = csv.writer(handle)
            writer.writerow([
                "time", "pressure_raw_signed", "pressure_raw_hex", "pressure_kpa",
                "unit_code", "mode", "polarity", "out1", "error",
            ])
            print("数据日志: " + str(path.resolve()))
        else:
            print("本次仅实时显示，不保存 CSV；重要测试请加 --save。")
        print("timestamp  kPa(或raw)  raw_hex  mode  polarity  OUT1；Ctrl+C 停止")
        print("压力与 OUT1 为先后读取；首次使用仍需与实物屏幕对照。")
        try:
            index = 0
            while count == 0 or index < count:
                started = time.monotonic()
                stamp = dt.datetime.now().astimezone().isoformat(timespec="milliseconds")
                try:
                    mode, _, unit, polarity = self.sensor.read(0x13, 4)
                    raw = self.sensor.read_pressure_raw()
                    out1 = self.sensor.read_out1()
                    value = signed_u16(raw)
                    kpa = "%.1f" % (value / 10) if unit == 1 else ""
                    display = kpa + " kPa" if kpa else "raw=%d unit=%s" % (value, UNITS.get(unit, unit))
                    mode_name = MODES.get(mode, str(mode))
                    polarity_name = {0: "NO", 1: "NC"}.get(polarity, str(polarity))
                    out_name = {0: "OFF", 1: "ON"}.get(out1, "UNKNOWN(%d)" % out1)
                    print("%s  %s  0x%04X  %s %s OUT1=%s" % (stamp, display, raw, mode_name, polarity_name, out_name), flush=True)
                    row = [stamp, value, "0x%04X" % raw, kpa, unit, mode_name, polarity_name, out1, ""]
                except (SensorError, OSError) as exc:
                    print(stamp + "  ERROR " + str(exc), flush=True)
                    row = [stamp, "", "", "", "", "", "", "", str(exc)]
                if writer:
                    writer.writerow(row)
                    handle.flush()
                index += 1
                if count and index >= count:
                    break
                time.sleep(max(0.0, interval - (time.monotonic() - started)))
        finally:
            if handle:
                handle.close()
        return Path(csv_path) if csv_path is not None else None
