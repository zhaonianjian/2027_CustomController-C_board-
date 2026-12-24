/**
 * @file test_encoder_recv.c
 * @brief encoder_recv 纯解析逻辑的主机端测试
 */
#include <stdio.h>
#include <string.h>

#include "encoder_recv.h"

static int failures;

#define CHECK(cond)                                                    \
    do                                                                 \
    {                                                                  \
        if (!(cond))                                                   \
        {                                                              \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
            failures++;                                                \
        }                                                              \
    } while (0)

static void feed_bytes(const uint8_t *buf, size_t n)
{
    for (size_t i = 0; i < n; i++)
    {
        EncoderRecvFeed(buf[i]);
    }
}

/* 协议文档 §7 的自检帧：3 编码器 = 1.0 / 2.0 / 3.0 弧度 */
static const uint8_t k_doc_frame[] = {
    0x73, 0x0C,
    0x00, 0x00, 0x80, 0x3F, /* 1.0f */
    0x00, 0x00, 0x00, 0x40, /* 2.0f */
    0x00, 0x00, 0x40, 0x40, /* 3.0f */
    0xFC, 0x65};

static int near(float a, float b, float eps)
{
    float d = a - b;
    if (d < 0.0f)
    {
        d = -d;
    }
    return d < eps;
}

static void prime_sentinel_angles(void)
{
    for (int i = 0; i < 3; i++)
    {
        enc_angles.angle_rad[i] = -1.0f;
    }
}

static void test_decodes_documented_frame(void)
{
    EncoderRecvInit();
    feed_bytes(k_doc_frame, sizeof(k_doc_frame));

    CHECK(enc_angles_updated == 1);
    CHECK(enc_angles.angle_rad[0] == 1.0f);
    CHECK(enc_angles.angle_rad[1] == 2.0f);
    CHECK(enc_angles.angle_rad[2] == 3.0f);
}

static void test_rejects_bad_crc(void)
{
    uint8_t frame[sizeof(k_doc_frame)];
    memcpy(frame, k_doc_frame, sizeof(frame));
    frame[14] ^= 0x01;

    EncoderRecvInit();
    prime_sentinel_angles();
    feed_bytes(frame, sizeof(frame));

    CHECK(enc_angles_updated == 0);
    CHECK(enc_angles.angle_rad[0] == -1.0f);
}

static void test_rejects_bad_tail(void)
{
    uint8_t frame[sizeof(k_doc_frame)];
    memcpy(frame, k_doc_frame, sizeof(frame));
    frame[15] = 0x00;

    EncoderRecvInit();
    prime_sentinel_angles();
    feed_bytes(frame, sizeof(frame));

    CHECK(enc_angles_updated == 0);
    CHECK(enc_angles.angle_rad[0] == -1.0f);
}

static void test_rejects_wrong_length_then_resyncs(void)
{
    const uint8_t bad_len_a[] = {0x73, 0x00}; /* len = 0 */
    const uint8_t bad_len_b[] = {0x73, 0xFF}; /* len > 数据段上限 */

    EncoderRecvInit();
    feed_bytes(bad_len_a, sizeof(bad_len_a));
    feed_bytes(bad_len_b, sizeof(bad_len_b));
    feed_bytes(k_doc_frame, sizeof(k_doc_frame));

    CHECK(enc_angles_updated == 1);
    CHECK(enc_angles.angle_rad[2] == 3.0f);
}

static void test_resyncs_after_noise(void)
{
    const uint8_t noise[] = {0x11, 0x22, 0x33, 0x00};

    EncoderRecvInit();
    feed_bytes(noise, sizeof(noise));
    feed_bytes(k_doc_frame, sizeof(k_doc_frame));

    CHECK(enc_angles_updated == 1);
    CHECK(enc_angles.angle_rad[0] == 1.0f);
}

static void test_resyncs_after_rejected_frame(void)
{
    uint8_t bad[sizeof(k_doc_frame)];
    memcpy(bad, k_doc_frame, sizeof(bad));
    bad[14] ^= 0x01;

    EncoderRecvInit();
    feed_bytes(bad, sizeof(bad));
    CHECK(enc_angles_updated == 0);

    feed_bytes(k_doc_frame, sizeof(k_doc_frame));
    CHECK(enc_angles_updated == 1);
    CHECK(enc_angles.angle_rad[1] == 2.0f);
}

static void test_updated_flag_stays_clear_without_frame(void)
{
    EncoderRecvInit();
    feed_bytes(k_doc_frame, sizeof(k_doc_frame));
    CHECK(enc_angles_updated == 1);

    enc_angles_updated = 0;
    feed_bytes((const uint8_t *)"\x11\x22", 2);
    CHECK(enc_angles_updated == 0);
}

static void test_rx_counters(void)
{
    uint8_t bad[sizeof(k_doc_frame)];
    memcpy(bad, k_doc_frame, sizeof(bad));
    bad[14] ^= 0x01;

    EncoderRecvInit();
    CHECK(enc_rx_bytes == 0);
    CHECK(enc_rx_frames_ok == 0);

    feed_bytes(k_doc_frame, sizeof(k_doc_frame));
    CHECK(enc_rx_bytes == sizeof(k_doc_frame));
    CHECK(enc_rx_frames_ok == 1);

    feed_bytes(bad, sizeof(bad));
    CHECK(enc_rx_bytes == 2 * sizeof(k_doc_frame));
    CHECK(enc_rx_crc_fail == 1);
}

static void test_angle_norm(void)
{
    CHECK(near(EncoderAngleNormRad(0.5f), 0.5f, 1e-6f));
    CHECK(near(EncoderAngleNormRad(-1.0f), ENC_TWO_PI - 1.0f, 1e-5f));
    CHECK(near(EncoderAngleNormRad(ENC_TWO_PI + 1.0f), 1.0f, 1e-5f));
}

static void test_angle_diff_wraps_without_false_jump(void)
{
    /* 0.01 与 6.27 实际只差 0.0232 弧度，直接相减会得到 -6.26 */
    CHECK(near(EncoderAngleDiffRad(0.01f, 6.27f), 0.0231853f, 1e-4f));
    CHECK(near(EncoderAngleDiffRad(6.27f, 0.01f), -0.0231853f, 1e-4f));
    CHECK(near(EncoderAngleDiffRad(0.5f, 0.4f), 0.1f, 1e-6f));
    CHECK(near(EncoderAngleDiffRad(0.4f, 0.5f), -0.1f, 1e-6f));
}

int main(void)
{
    test_decodes_documented_frame();
    test_rejects_bad_crc();
    test_rejects_bad_tail();
    test_rejects_wrong_length_then_resyncs();
    test_resyncs_after_noise();
    test_resyncs_after_rejected_frame();
    test_updated_flag_stays_clear_without_frame();
    test_rx_counters();
    test_angle_norm();
    test_angle_diff_wraps_without_false_jump();

    if (failures == 0)
    {
        printf("PASS\n");
        return 0;
    }
    printf("%d check(s) failed\n", failures);
    return 1;
}
