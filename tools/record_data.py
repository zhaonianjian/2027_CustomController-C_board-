"""接收 C 板经 USB CDC 发来的 17 列 CSV 数据并保存.

用法:
    py -3 -m pip install pyserial          # 首次
    py -3 tools/record_data.py --port COM5
    py -3 tools/record_data.py --port COM5 --duration 30

数据格式见 docs/superpowers/specs/2026-10-09-arm-gravity-data-logger-design.md §4
"""

import argparse
import csv
import sys
import time
from datetime import datetime
from pathlib import Path

FIELDNAMES = [
    "timestamp_us", "pose_id",
    "q2_actual", "q3_actual",
    "dq2_actual", "dq3_actual",
    "tau2_fb", "tau3_fb",
    "tau2_ff", "tau3_ff",
    "i2_term", "i3_term",
    "q2_des", "q3_des",
    "dq2_des", "dq3_des",
    "stable",
]

# C 端也会发一行表头, 它同样以 timestamp_us, 开头
SKIP_PREFIX = "timestamp_us,"

DEFAULT_BAUDRATE = 115200  # USB CDC 下这不是实际 USB 速率
DEFAULT_OUTDIR = "gravity_data"


def parse_line(line):
    """把一行 C 端输出分类。

    返回 (status, fields):
      ("data", [13 个 str])  正常数据行
      ("skip", None)         C 端表头 或 空行
      ("bad",  None)         列数不是 13
    """
    line = line.strip()
    if not line:
        return ("skip", None)
    if line.startswith(SKIP_PREFIX):
        return ("skip", None)

    fields = line.split(",")
    if len(fields) != len(FIELDNAMES):
        return ("bad", None)
    return ("data", fields)


def capture(port, baudrate, outdir, duration):
    """接收并存盘. 返回统计字典。

    pyserial 在这里延迟导入: 这样没有硬件的环境下 test_record_data.py 仍然可跑。
    """
    import serial  # noqa: E402  (故意延迟导入)

    outdir = Path(outdir)
    outdir.mkdir(parents=True, exist_ok=True)
    output_path = outdir / ("gravity_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv")

    stats = {
        "rows": 0, "skipped": 0, "bad": 0,
        "path": str(output_path.resolve()),
        "elapsed": 0.0, "rate": 0.0,
    }

    print(f"端口：{port}")
    print(f"输出文件：{stats['path']}")
    print("按 Ctrl+C 停止采集")

    error = None
    started = time.monotonic()       # 兜底: 端口都没打开成功时, 报告里还有个耗时
    capture_started = None           # 采集窗口起点 —— settle 之后才记
    try:
        with serial.Serial(port, baudrate, timeout=1) as ser, \
                output_path.open("w", newline="", encoding="utf-8-sig") as f:
            time.sleep(1.0)          # 等 CDC 稳定: 这段不算进 --duration
            ser.reset_input_buffer()
            capture_started = time.monotonic()

            writer = csv.writer(f)
            writer.writerow(FIELDNAMES)
            f.flush()

            while True:
                if duration is not None and (time.monotonic() - capture_started) >= duration:
                    print(f"\n到达 --duration {duration}s, 停止采集")
                    break

                raw = ser.readline()
                if not raw:
                    continue

                status, fields = parse_line(raw.decode("utf-8", errors="replace"))

                if status == "skip":
                    stats["skipped"] += 1
                    continue
                if status == "bad":
                    stats["bad"] += 1
                    print(f"忽略异常数据（列数不是 {len(FIELDNAMES)}）：{raw!r}")
                    continue

                writer.writerow(fields)
                stats["rows"] += 1
                if stats["rows"] % 10 == 0:
                    f.flush()

    except KeyboardInterrupt:
        print("\n用户停止采集")
    except OSError as exc:              # 包含 serial.SerialException
        print(f"串口或文件错误：{exc}")
        error = exc

    # 只覆盖采集窗口: 把 settle sleep 算进来会把速率低估约 10%
    elapsed = time.monotonic() - (capture_started if capture_started is not None else started)
    rate = stats["rows"] / elapsed if elapsed > 0 else 0.0
    stats["elapsed"] = elapsed
    stats["rate"] = rate
    print(
        f"\n写入 {stats['rows']} 行 | 跳过 {stats['skipped']}（表头/空行）"
        f" | 异常 {stats['bad']} | 用时 {elapsed:.1f}s | 平均 {rate:.1f} Hz"
    )
    return stats, (1 if error is not None else 0)


def main(argv=None):
    parser = argparse.ArgumentParser(description="接收 C 板 USB 虚拟串口发来的 CSV 数据")
    parser.add_argument("--port", required=True, help="串口号, 如 COM5")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUDRATE, help="波特率(USB CDC 下无实际意义)")
    parser.add_argument("--outdir", default=DEFAULT_OUTDIR, help="输出目录")
    parser.add_argument("--duration", type=float, default=None, help="采集秒数, 缺省则为一直采集到 Ctrl+C")
    args = parser.parse_args(argv)

    _, code = capture(args.port, args.baud, args.outdir, args.duration)
    return code


if __name__ == "__main__":
    sys.exit(main())
