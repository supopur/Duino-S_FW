/* Host tests for the network parsing helpers (Core/Src/net_parse.c). */
#include "net_parse.h"
#include "test.h"
#include <string.h>

/* ------------------------------------------------------------------ HTTP response */

static int32_t parse_in_pieces(const char *p_rsp, size_t piece, bool needBody, char *p_buf, uint16_t cap)
{
    NetpHttpRsp_t r;
    NETP_RspInit(&r, p_buf, cap);
    size_t n = strlen(p_rsp);
    for (size_t off = 0U; off < n; off += piece) {
        size_t len = (n - off < piece) ? (n - off) : piece;
        NETP_RspFeed(&r, (const uint8_t *)&p_rsp[off], (uint32_t)len);
    }
    return NETP_RspFinish(&r, needBody);
}

static void test_rsp_plain(void)
{
    char buf[64];
    const char *p = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n\r\n{\"t\":21.5}";
    for (size_t piece = 1U; piece < 80U; piece += 7U) {
        CHECK_EQ(parse_in_pieces(p, piece, true, buf, sizeof(buf)), 200);
        CHECK(strcmp(buf, "{\"t\":21.5}") == 0);
    }
}

static void test_rsp_long_headers_keep_body(void)
{
    char rsp[2048];
    strcpy(rsp, "HTTP/1.1 200 OK\r\n");
    for (int i = 0; i < 20; i++) {
        strcat(rsp, "X-Some-Long-Header: aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa\r\n");
    }
    strcat(rsp, "Content-Length: 4\r\n\r\n42.5");
    char buf[64];
    CHECK_EQ(parse_in_pieces(rsp, 100U, true, buf, sizeof(buf)), 200);
    CHECK(strcmp(buf, "42.5") == 0);
}

static void test_rsp_header_end_missing(void)
{
    char buf[64];
    CHECK_EQ(parse_in_pieces("HTTP/1.1 200 OK\r\nServer: x\r\n", 5U, true, buf, sizeof(buf)), -1);
    CHECK_EQ(buf[0], '\0');
    /* POST only needs the status */
    CHECK_EQ(parse_in_pieces("HTTP/1.1 201 Created\r\nServer: x\r\n", 5U, false, buf, sizeof(buf)), 201);
    CHECK_EQ(parse_in_pieces("garbage\r\n\r\n", 5U, false, buf, sizeof(buf)), -1);
    CHECK_EQ(parse_in_pieces("", 5U, false, buf, sizeof(buf)), -1);
}

static void test_rsp_truncated_body(void)
{
    char buf[64];
    CHECK_EQ(parse_in_pieces("HTTP/1.1 200 OK\r\nContent-Length: 10\r\n\r\n12.5", 3U, true, buf, sizeof(buf)), -1);
    CHECK_EQ(parse_in_pieces("HTTP/1.1 200 OK\r\nContent-Length: 4\r\n\r\n12.5", 3U, true, buf, sizeof(buf)), 200);
    CHECK(strcmp(buf, "12.5") == 0);
}

static void test_rsp_body_longer_than_buffer(void)
{
    char buf[20];
    CHECK_EQ(parse_in_pieces("HTTP/1.1 200 OK\r\n\r\n0123456789abcdefghijklmnop", 4U, true, buf, sizeof(buf)), 200);
    CHECK(strcmp(buf, "0123456789abcdefghi") == 0);
}

static void test_rsp_chunked(void)
{
    char buf[64];
    const char *p = "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n"
                    "4\r\n21.5\r\n4;ext=1\r\n abc\r\n0\r\nX-Trailer: 1\r\n\r\n";
    for (size_t piece = 1U; piece < 40U; piece += 3U) {
        CHECK_EQ(parse_in_pieces(p, piece, true, buf, sizeof(buf)), 200);
        CHECK(strcmp(buf, "21.5 abc") == 0);
    }
    const char *p2 = "HTTP/1.1 200 OK\r\ntransfer-encoding: Chunked\r\n\r\nA\r\n{\"t\":-3.5}\r\n0\r\n\r\n";
    CHECK_EQ(parse_in_pieces(p2, 64U, true, buf, sizeof(buf)), 200);
    CHECK(strcmp(buf, "{\"t\":-3.5}") == 0);
    /* last chunk never arrives */
    CHECK_EQ(parse_in_pieces("HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n4\r\n21.5\r\n", 64U, true,
                             buf, sizeof(buf)), -1);
    /* bad chunk size */
    CHECK_EQ(parse_in_pieces("HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\nzz\r\n", 64U, true,
                             buf, sizeof(buf)), -1);
}

static void test_rsp_interim_and_empty(void)
{
    char buf[64];
    CHECK_EQ(parse_in_pieces("HTTP/1.1 100 Continue\r\n\r\nHTTP/1.1 404 Not Found\r\nContent-Length: 2\r\n\r\nno",
                             64U, true, buf, sizeof(buf)), 404);
    CHECK(strcmp(buf, "no") == 0);
    CHECK_EQ(parse_in_pieces("HTTP/1.1 204 No Content\r\n\r\n", 64U, true, buf, sizeof(buf)), 204);
    CHECK_EQ(buf[0], '\0');

    NetpHttpRsp_t r;
    NETP_RspInit(&r, buf, sizeof(buf));
    const char *p = "HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n42";
    NETP_RspFeed(&r, (const uint8_t *)p, (uint32_t)strlen(p));
    CHECK(NETP_RspComplete(&r));
}

/* ------------------------------------------------------------------ MQTT */

static void test_mqtt_segment(void)
{
    char s[32];
    strcpy(s, "Hala #2");
    NETP_MqttTopicSegment(s);
    CHECK(strcmp(s, "Hala _2") == 0);
    strcpy(s, "a+b/c\x01" "d");
    NETP_MqttTopicSegment(s);
    CHECK(strcmp(s, "a_b_c_d") == 0);
    /* 14 ASCII + first byte of "\xc4\x8d" (c with caron) cut by a 15-byte limit */
    strcpy(s, "abcdefghijklmn\xc4");
    NETP_MqttTopicSegment(s);
    CHECK(strcmp(s, "abcdefghijklmn") == 0);
    strcpy(s, "ab\xc4\x8d");
    NETP_MqttTopicSegment(s);
    CHECK(strcmp(s, "ab\xc4\x8d") == 0);
    strcpy(s, "ab\xe2\x82");          /* 3-byte sequence cut after 2 */
    NETP_MqttTopicSegment(s);
    CHECK(strcmp(s, "ab") == 0);
    strcpy(s, "ab\xf0\x9f\x98\x80");  /* complete 4-byte sequence */
    NETP_MqttTopicSegment(s);
    CHECK(strcmp(s, "ab\xf0\x9f\x98\x80") == 0);
}

/* ------------------------------------------------------------------ SNTP */

static void make_reply(uint8_t *p, uint8_t li, uint8_t mode, uint8_t stratum, const uint8_t *nonce, uint32_t sec)
{
    memset(p, 0, NETP_SNTP_PACKET_BYTES);
    p[0] = (uint8_t)((li << 6) | (4U << 3) | mode);
    p[1] = stratum;
    memcpy(&p[24], nonce, 8U);
    p[40] = (uint8_t)(sec >> 24); p[41] = (uint8_t)(sec >> 16); p[42] = (uint8_t)(sec >> 8); p[43] = (uint8_t)sec;
}

static void test_sntp(void)
{
    const uint8_t nonce[8] = {1, 2, 3, 4, 5, 6, 7, 8};
    const uint8_t other[8] = {1, 2, 3, 4, 5, 6, 7, 9};
    uint8_t p[NETP_SNTP_PACKET_BYTES];
    int64_t unix = 0;
    uint32_t ntp2026 = 3976214400U + 86400U;   /* 2026-01-02 */
    make_reply(p, 0U, 4U, 2U, nonce, ntp2026);
    CHECK(NETP_SntpCheckReply(p, nonce, &unix));
    CHECK_EQ(unix, 1767225600LL + 86400LL);
    CHECK(!NETP_SntpCheckReply(p, other, &unix));
    make_reply(p, 3U, 4U, 2U, nonce, ntp2026);
    CHECK(!NETP_SntpCheckReply(p, nonce, &unix));
    make_reply(p, 0U, 4U, 0U, nonce, ntp2026);
    CHECK(!NETP_SntpCheckReply(p, nonce, &unix));
    make_reply(p, 0U, 4U, 16U, nonce, ntp2026);
    CHECK(!NETP_SntpCheckReply(p, nonce, &unix));
    make_reply(p, 0U, 5U, 2U, nonce, ntp2026);
    CHECK(!NETP_SntpCheckReply(p, nonce, &unix));
    /* era 1: NTP seconds wrap on 2036-02-07T06:28:16Z */
    CHECK_EQ(NETP_NtpToUnix(0U), 2085978496LL);
    CHECK_EQ(NETP_NtpToUnix(0xFFFFFFFFU), 2085978495LL);
    CHECK_EQ(NETP_NtpToUnix(3976214400U), 1767225600LL);
}

/* ------------------------------------------------------------------ Host header */

static void test_host_allowed(void)
{
    CHECK(NETP_HostAllowed("192.168.1.77", "192.168.1.77", "duinos"));
    CHECK(NETP_HostAllowed("192.168.1.77:80", "192.168.1.77", "duinos"));
    CHECK(NETP_HostAllowed("duinos", "192.168.1.77", "duinos"));
    CHECK(NETP_HostAllowed("DUINOS", "192.168.1.77", "duinos"));
    CHECK(NETP_HostAllowed("duinos.local", "192.168.1.77", "duinos"));
    CHECK(NETP_HostAllowed("Duinos.Local.:8080 ", "192.168.1.77", "duinos"));
    CHECK(!NETP_HostAllowed("192.168.1.7", "192.168.1.77", "duinos"));
    CHECK(!NETP_HostAllowed("evil.example", "192.168.1.77", "duinos"));
    CHECK(!NETP_HostAllowed("duinos.example", "192.168.1.77", "duinos"));
    CHECK(!NETP_HostAllowed("duinos.local.evil", "192.168.1.77", "duinos"));
    CHECK(!NETP_HostAllowed("192.168.1.77:x", "192.168.1.77", "duinos"));
    CHECK(!NETP_HostAllowed("192.168.1.77:", "192.168.1.77", "duinos"));
    CHECK(!NETP_HostAllowed("", "192.168.1.77", "duinos"));
    CHECK(!NETP_HostAllowed(":80", "192.168.1.77", "duinos"));
    CHECK(!NETP_HostAllowed(NULL, "192.168.1.77", "duinos"));
    CHECK(!NETP_HostAllowed("duinos", "192.168.1.77", ""));
}

int main(void)
{
    RUN(test_rsp_plain);
    RUN(test_rsp_long_headers_keep_body);
    RUN(test_rsp_header_end_missing);
    RUN(test_rsp_truncated_body);
    RUN(test_rsp_body_longer_than_buffer);
    RUN(test_rsp_chunked);
    RUN(test_rsp_interim_and_empty);
    RUN(test_mqtt_segment);
    RUN(test_sntp);
    RUN(test_host_allowed);
    return TEST_EXIT();
}
