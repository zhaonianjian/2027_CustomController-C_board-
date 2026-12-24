"""record_data 的单元测试. 只依赖标准库, 不需要 pyserial 与硬件.

运行: py -3 tools/test_record_data.py -v
"""

import re
import sys
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest.mock import patch

import record_data
from record_data import FIELDNAMES, parse_line

# 一行正常的 17 列数据(列序见 record_data.FIELDNAMES)
GOOD = (
    "1234567890,0,0.123456,0.234567,0.000000,0.000000,"
    "1.500000,-2.500000,-1.250000,2.500000,0.100000,-0.200000,"
    "0.123456,0.234567,0.000000,0.000000,0"
)


class TestParseLine(unittest.TestCase):
    def test_field_names_are_the_17_columns(self):
        self.assertEqual(len(FIELDNAMES), 17)
        self.assertEqual(FIELDNAMES[0], "timestamp_us")
        self.assertEqual(FIELDNAMES[16], "stable")

    def test_diagnostic_columns_follow_the_feedback_torques(self):
        """前馈/积分这四列必须成对紧跟在 tau*_fb 之后。

        台架判读靠的是 "tau_ff 减 tau_fb = 模型残差", 顺序错开一位这个减法就
        悄悄对到别的列上去了 —— 列数对得上、值也像模像样, 不会报错。
        """
        self.assertEqual(FIELDNAMES[6:8], ["tau2_fb", "tau3_fb"])
        self.assertEqual(FIELDNAMES[8:12], ["tau2_ff", "tau3_ff", "i2_term", "i3_term"])

    def test_good_line_yields_all_fields(self):
        status, fields = parse_line(GOOD)
        self.assertEqual(status, "data")
        self.assertEqual(len(fields), 17)
        self.assertEqual(fields[0], "1234567890")
        self.assertEqual(fields[16], "0")

    def test_diagnostic_fields_survive_parsing(self):
        status, fields = parse_line(GOOD)
        self.assertEqual(status, "data")
        self.assertEqual(fields[8], "-1.250000")   # tau2_ff
        self.assertEqual(fields[11], "-0.200000")  # i3_term

    def test_trailing_crlf_is_stripped(self):
        status, fields = parse_line(GOOD + "\r\n")
        self.assertEqual(status, "data")
        self.assertEqual(fields[16], "0")  # 不能是 "0\r"

    def test_negative_values_survive(self):
        status, fields = parse_line(GOOD)
        self.assertEqual(fields[7], "-2.500000")

    def test_firmware_header_is_skipped(self):
        status, _ = parse_line("timestamp_us,pose_id,q2_actual,q3_actual")
        self.assertEqual(status, "skip")

    def test_blank_line_is_skipped(self):
        self.assertEqual(parse_line("")[0], "skip")
        self.assertEqual(parse_line("   \r\n")[0], "skip")

    def test_short_line_is_bad(self):
        status, _ = parse_line("1,2,3")
        self.assertEqual(status, "bad")

    def test_extra_column_is_bad(self):
        status, _ = parse_line(GOOD + ",99")
        self.assertEqual(status, "bad")

    def test_all_empty_float_fields_still_parse_as_data(self):
        """%f 未生效时, 浮点列会是空字符串而字段数仍是 17。

        解析层无法区分"空字段"和"合法空值", 所以它必须放行 —— 这个测试把
        "为什么构建必须加 -u _printf_float" 固定下来: 靠 Python 端是兜不住的。
        """
        empty_floats = "1234567890,0" + "," * 15 + "0"  # 16 个逗号 → 17 个字段, 中间 14 个空
        status, fields = parse_line(empty_floats)
        self.assertEqual(status, "data")
        self.assertEqual(len(fields), 17)
        self.assertEqual(fields[2], "")  # 空 → 解析层放行, 只能靠构建期保证非空

    def test_leading_zero_padded_numbers_not_mangled(self):
        status, fields = parse_line(GOOD)
        self.assertEqual(fields[4], "0.000000")


class TestCaptureDuration(unittest.TestCase):
    """--duration 只应该是"采集时长", 不含开头等 CDC 稳定的那 1 秒.

    回归背景: started 原先记在 time.sleep(1.0) 之前, 于是那 1 秒被算进预算 ——
    --duration 10 实际只抓 9 秒, --duration 1 更是一行都抓不到(等待本身就超时了)。
    同一个 error 还让收尾打印的"平均 Hz"除上了空转的 1 秒, 把真实速率低估约 10%。
    """

    class _FakeSerial:
        """不出硬件、不出 pyserial 的假串口. 每行 sleep 1ms ≈ 1000 行/秒,
        这样"抓到多少行"就能反推出真实采集窗口有多长。"""

        def __init__(self, *args, **kwargs):
            self._line = (GOOD + "\r\n").encode()

        def __enter__(self):
            return self

        def __exit__(self, *exc):
            return False

        def reset_input_buffer(self):
            pass

        def readline(self):
            time.sleep(0.001)
            return self._line

    def test_duration_budget_is_not_eaten_by_the_settle_sleep(self):
        fake = types.SimpleNamespace(Serial=self._FakeSerial)
        with tempfile.TemporaryDirectory() as tmp, \
                patch.dict(sys.modules, {"serial": fake}):
            stats, code = record_data.capture("COM_FAKE", 115200, tmp, 1.0)

        self.assertEqual(code, 0)
        # 旧实现下这一条会是 0 行: 1 秒预算被稳定等待吃光了
        self.assertGreater(stats["rows"], 200, "采集窗口被 settle sleep 吃掉了")

    def test_elapsed_and_rate_cover_the_capture_window_only(self):
        fake = types.SimpleNamespace(Serial=self._FakeSerial)
        with tempfile.TemporaryDirectory() as tmp, \
                patch.dict(sys.modules, {"serial": fake}):
            stats, _ = record_data.capture("COM_FAKE", 115200, tmp, 1.0)

        self.assertGreater(stats["elapsed"], 0.5)
        self.assertLess(stats["elapsed"], 1.5, "elapsed 把 settle sleep 也算进去了")
        # rate 必须与 elapsed 自洽, 否则又在低估速率
        self.assertAlmostEqual(stats["rate"], stats["rows"] / stats["elapsed"], places=6)


_C_FILE = Path(__file__).resolve().parent.parent / "modules" / "data_logger" / "data_logger.c"

# % 后面跟的转换规格. 先匹配 %%, 它不算转换符(没有对应实参)
_CONV = re.compile(r"%(?:%|[-+ #0]*\d*(?:\.\d+)?(?:hh|h|ll|l|L|z|j|t)?[diouxXeEfgGaAcspn])")


def _c_string_literals(block):
    """把一个 C 初始化式里的相邻字符串字面量拼起来(编译器自己就是这么拼的)"""
    parts = re.findall(r'"((?:[^"\\]|\\.)*)"', block, re.S)
    return "".join(parts)


def _extract(source, pattern, what):
    m = re.search(pattern, source, re.S)
    if m is None:
        raise AssertionError(f"没能从 data_logger.c 里定位到{what}, 测试本身需要更新")
    return m.group(1)


class TestFirmwareFormatMatchesFieldnames(unittest.TestCase):
    """C 端表头/格式串 与 Python 端 FIELDNAMES 必须逐列一致。

    这两边分居两个语言、两个进程, 编译器看不见对方 —— 少写一个 `%.6f` 只是让
    snprintf 多出的实参被丢弃, 行照样发得出去, 只是**静默少一列**。这种错会一路
    混到拟合脚本里才发作, 所以在这里用两边的源码对死。

    回归背景: 加 tau*_ff / i*_term 四列时, 格式串第一版就漏了 6 个转换符 ——
    列数从 17 掉到 11, 而 C 编译器 -Wformat 是看不出来的(实参多于格式符不报错)。
    """

    @classmethod
    def setUpClass(cls):
        if not _C_FILE.exists():
            raise unittest.SkipTest(f"找不到固件源文件: {_C_FILE}")
        cls.source = _C_FILE.read_text(encoding="utf-8")

    def test_firmware_header_columns_equal_fieldnames(self):
        block = _extract(self.source, r"logger_header\s*\[\s*\]\s*=\s*(.*?);", "表头字面量")
        header = _c_string_literals(block).replace("\\r\\n", "").replace("\\r", "").replace("\\n", "")
        self.assertEqual(header.split(","), FIELDNAMES)

    def test_snprintf_specifier_count_equal_fieldnames(self):
        block = _extract(
            self.source,
            r"snprintf\s*\(\s*slots\s*\[\s*head\s*\]\s*,\s*LOGGER_LINE_SIZE\s*,\s*(.*?)\)\s*;",
            "snprintf 格式串",
        )
        fmt = _c_string_literals(block)
        specifiers = [s for s in _CONV.findall(fmt) if s != "%%"]
        self.assertEqual(
            len(specifiers), len(FIELDNAMES),
            f"格式串有 {len(specifiers)} 个转换符, FIELDNAMES 有 {len(FIELDNAMES)} 列:\n{fmt}",
        )
        self.assertEqual(specifiers.count("%.6f"), len(FIELDNAMES) - 3,
                         "除 timestamp/pose_id/stable 外都应当是 %.6f")

    def test_snprintf_argument_order_matches_fieldnames(self):
        """实参顺序必须与 FIELDNAMES 逐列对齐。

        这条比列数检查更要紧: 把 tau2_ff 和 tau3_ff 写反, 列数照样是 17、表头照样对,
        C 编译器也不会响一声 —— 只是两个关节的前馈永久对调, 看数据时像是"模型左右不分"。
        """
        block = _extract(
            self.source,
            r"snprintf\s*\(\s*slots\s*\[\s*head\s*\]\s*,\s*LOGGER_LINE_SIZE\s*,\s*(.*?)\)\s*;",
            "snprintf 实参",
        )
        args = re.findall(r"s->(\w+)", block)
        self.assertEqual(args, FIELDNAMES,
                         "C 端 snprintf 的实参顺序与 FIELDNAMES 不一致")

    def test_line_buffer_holds_the_worst_case_row(self):
        """最坏行宽必须真的塞得进 LOGGER_LINE_SIZE, 否则每条记录都会被截断丢弃"""
        size = int(_extract(self.source, r"#define\s+LOGGER_LINE_SIZE\s+(\d+)", "LOGGER_LINE_SIZE"))
        worst = 10 + 5 + 10 * (len(FIELDNAMES) - 3) + (len(FIELDNAMES) - 1) + 3 + 2
        self.assertLessEqual(worst + 1, size,  # +1 是 snprintf 的结尾 NUL
                             f"最坏行 {worst} 字节放不进 {size} 字节的缓冲")


if __name__ == "__main__":
    unittest.main()
