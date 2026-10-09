"""record_data 的单元测试. 只依赖标准库, 不需要 pyserial 与硬件.

运行: py -3 tools/test_record_data.py -v
"""

import unittest

from record_data import FIELDNAMES, parse_line

# 一行正常的 13 列数据
GOOD = (
    "1234567890,0,0.123456,0.234567,0.000000,0.000000,"
    "1.500000,-2.500000,0.123456,0.234567,0.000000,0.000000,0"
)


class TestParseLine(unittest.TestCase):
    def test_field_names_are_the_13_columns(self):
        self.assertEqual(len(FIELDNAMES), 13)
        self.assertEqual(FIELDNAMES[0], "timestamp_us")
        self.assertEqual(FIELDNAMES[12], "stable")

    def test_good_line_yields_all_fields(self):
        status, fields = parse_line(GOOD)
        self.assertEqual(status, "data")
        self.assertEqual(len(fields), 13)
        self.assertEqual(fields[0], "1234567890")
        self.assertEqual(fields[12], "0")

    def test_trailing_crlf_is_stripped(self):
        status, fields = parse_line(GOOD + "\r\n")
        self.assertEqual(status, "data")
        self.assertEqual(fields[12], "0")  # 不能是 "0\r"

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
        """%f 未生效时, 浮点列会是空字符串而字段数仍是 13。

        解析层无法区分"空字段"和"合法空值", 所以它必须放行 —— 这个测试把
        "为什么构建必须加 -u _printf_float" 固定下来: 靠 Python 端是兜不住的。
        """
        empty_floats = "1234567890,0" + "," * 11 + "0"  # 12 个逗号 → 13 个字段, 中间 10 个空
        status, fields = parse_line(empty_floats)
        self.assertEqual(status, "data")
        self.assertEqual(len(fields), 13)
        self.assertEqual(fields[2], "")  # 空 → 解析层放行, 只能靠构建期保证非空

    def test_leading_zero_padded_numbers_not_mangled(self):
        status, fields = parse_line(GOOD)
        self.assertEqual(fields[4], "0.000000")


if __name__ == "__main__":
    unittest.main()
