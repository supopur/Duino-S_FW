/* Host tests for the Modbus RTU timing and request checks (Core/Src/modbus_rtu.c). */
#include "modbus_rtu.h"
#include "test.h"
#include <string.h>

static void test_t35(void)
{
    CHECK_EQ(MbRtu_T35Us(9600U), 4011);     /* 3.5 x 11 bits */
    CHECK_EQ(MbRtu_T35Us(19200U), 2006);
    CHECK_EQ(MbRtu_T35Us(38400U), 1750);    /* fixed above 19200 */
    CHECK_EQ(MbRtu_T35Us(921600U), 1750);
    CHECK_EQ(MbRtu_T35Us(0U), 1750);
}

static void test_frame_end(void)
{
    /* One 8N1 character plus t1.5: longer than any legal mid-frame silence, shorter than the
     * silence before the next frame (one character plus t3.5). */
    uint32_t bauds[] = {9600U, 19200U, 38400U, 57600U, 115200U, 230400U, 460800U, 921600U};
    for (unsigned i = 0; i < sizeof(bauds) / sizeof(bauds[0]); i++) {
        uint32_t b = bauds[i];
        uint32_t charUs = (10U * 1000000U + b - 1U) / b;
        uint32_t end = MbRtu_FrameEndUs(b);
        CHECK(end > charUs);
        CHECK(end < charUs + MbRtu_T35Us(b));
    }
    CHECK_EQ(MbRtu_FrameEndUs(9600U), 1042 + 1719);
    CHECK_EQ(MbRtu_FrameEndUs(19200U), 521 + 860);
    CHECK_EQ(MbRtu_FrameEndUs(115200U), 87 + 750);
}

static void test_wire_ms(void)
{
    CHECK_EQ(MbRtu_WireMs(16U, 9600U), 17);
    CHECK_EQ(MbRtu_WireMs(16U, 115200U), 2);
    CHECK_EQ(MbRtu_WireMs(0U, 9600U), 0);
    CHECK_EQ(MbRtu_WireMs(16U, 0U), 0);
}

/* Builds an FC15/FC16 request (CRC bytes left zero: the check does not look at them). */
static uint16_t make_req(uint8_t *f, uint8_t fc, uint16_t qty, uint8_t byteCount, uint16_t dataLen)
{
    memset(f, 0, MB_RTU_MAX_ADU_BYTES);
    f[0] = 1U; f[1] = fc; f[2] = 0U; f[3] = 10U;
    f[4] = (uint8_t)(qty >> 8); f[5] = (uint8_t)qty; f[6] = byteCount;
    return (uint16_t)(7U + dataLen + 2U);
}

static void test_write_multiple(void)
{
    uint8_t f[MB_RTU_MAX_ADU_BYTES];
    uint16_t n;

    n = make_req(f, 0x10U, 2U, 4U, 4U);
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 0);
    n = make_req(f, 0x10U, 64U, 128U, 128U);           /* 137-byte frame */
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 0);
    n = make_req(f, 0x10U, 64U, 2U, 2U);               /* short frame claiming 64 registers */
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 3);
    n = make_req(f, 0x10U, 2U, 4U, 2U);                /* byte count says 4, frame has 2 */
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 3);
    n = make_req(f, 0x10U, 2U, 4U, 6U);                /* trailing bytes */
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 3);
    n = make_req(f, 0x10U, 0U, 0U, 0U);
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 2);
    n = make_req(f, 0x10U, 65U, 130U, 130U);
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 2);

    n = make_req(f, 0x0FU, 10U, 2U, 2U);
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 0);
    n = make_req(f, 0x0FU, 64U, 8U, 8U);
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 0);
    n = make_req(f, 0x0FU, 10U, 1U, 1U);               /* 10 coils need 2 bytes */
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 3);
    n = make_req(f, 0x0FU, 9U, 2U, 1U);
    CHECK_EQ(MbRtu_CheckWriteMultiple(f, n, 64U), 3);

    CHECK_EQ(MbRtu_CheckWriteMultiple(f, 8U, 64U), 3);
    CHECK_EQ(MbRtu_CheckWriteMultiple(NULL, 20U, 64U), 3);
}

int main(void)
{
    RUN(test_t35);
    RUN(test_frame_end);
    RUN(test_wire_ms);
    RUN(test_write_multiple);
    return TEST_EXIT();
}
