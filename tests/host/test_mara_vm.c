/* Host tests for MaraVM (Core/Src/mara_vm.c): image checks, faults, integer and float edge
 * cases, FirstScan, E-stop latching, accumulators. Built with UBSan, so signed overflow or
 * INT_MIN / -1 in the interpreter fails the run. */
#include "mara_vm.h"
#include "plc_img_hdr.h"
#include "test.h"
#include <math.h>
#include <stdint.h>
#include <string.h>

#define S_BOOL(i)  ((uint16_t)(0x0000U | (i)))
#define S_INT(i)   ((uint16_t)(0x4000U | (i)))
#define S_LONG(i)  ((uint16_t)(0x8000U | (i)))
#define S_FLOAT(i) ((uint16_t)(0xC000U | (i)))
#define EN         VM_SLOT_ALWAYS_ENABLED

/* ------------------------------------------------------------------ image builder */

typedef struct {
    uint8_t  buf[4096];
    uint32_t initCount;
    uint8_t  init[64][12];
    uint8_t  code[VM_THREAD_COUNT][512];
    uint32_t codeLen[VM_THREAD_COUNT];
} Img_t;

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }

static void emit(Img_t *im, int t, const uint16_t *w, int nWords16, uint8_t op, uint8_t flags)
{
    uint8_t *p = &im->code[t][im->codeLen[t]];
    p[0] = op;
    p[1] = flags;
    for (int i = 0; i < nWords16; i++) { put16(&p[2 + i * 2], w[i]); }
    im->codeLen[t] += (uint32_t)(2 + nWords16 * 2);
}

#define OP(im, t, op, flags, ...) do { const uint16_t _w[] = { __VA_ARGS__ }; \
    emit((im), (t), _w, (int)(sizeof(_w) / sizeof(_w[0])), (op), (flags)); } while (0)

static void halt(Img_t *im, int t) { OP(im, t, VM_OP_HALT, 0, EN, 0, 0); }

static void init_raw(Img_t *im, uint16_t slot, uint64_t raw)
{
    uint8_t *e = im->init[im->initCount++];
    memset(e, 0, 12);
    put16(e, slot);
    put32(&e[4], (uint32_t)raw);
    put32(&e[8], (uint32_t)(raw >> 32));
}

static void init_float(Img_t *im, uint16_t slot, float f)
{
    uint32_t b;
    memcpy(&b, &f, 4);
    init_raw(im, slot, b);
}

/* Lays out [header][init table][thread 0..5] like MflwEmitter; returns the length. */
static uint32_t build(Img_t *im)
{
    memset(im->buf, 0, VM_HEADER_SIZE_BYTES);
    uint32_t cur = VM_HEADER_SIZE_BYTES;
    for (uint32_t i = 0; i < im->initCount; i++) { memcpy(&im->buf[cur], im->init[i], 12); cur += 12; }
    put32(&im->buf[0], VM_MAGIC_MFLW);
    put16(&im->buf[4], VM_FORMAT_VERSION);
    put16(&im->buf[6], 0x0407U);
    put32(&im->buf[36], VM_HEADER_SIZE_BYTES);
    put32(&im->buf[40], im->initCount);
    for (int t = 0; t < (int)VM_THREAD_COUNT; t++) {
        if (im->codeLen[t] == 0U) { continue; }
        put32(&im->buf[44 + t * 4], cur);
        memcpy(&im->buf[cur], im->code[t], im->codeLen[t]);
        cur += im->codeLen[t];
    }
    put32(&im->buf[8], cur);
    put32(&im->buf[12], VM_CalcCrc32(&im->buf[VM_HEADER_SIZE_BYTES], cur - VM_HEADER_SIZE_BYTES));
    return cur;
}

static void refresh_crc(Img_t *im, uint32_t len)
{
    put32(&im->buf[12], VM_CalcCrc32(&im->buf[VM_HEADER_SIZE_BYTES], len - VM_HEADER_SIZE_BYTES));
}

/* ------------------------------------------------------------------ fake HAL */

static uint8_t  g_di[32];
static int32_t  g_commErr;
static float    g_commVal;
static uint32_t g_capEdges;
static uint32_t g_rng;

static uint8_t fake_di(uint16_t ch) { return (ch < 32U) ? g_di[ch] : 0U; }
static uint32_t fake_rng(void) { return g_rng; }

static int32_t fake_comm(uint8_t bus, uint16_t id, int64_t tx, int64_t *p_rx, int32_t *p_err)
{
    (void)bus; (void)id; (void)tx;
    uint32_t b;
    memcpy(&b, &g_commVal, 4);
    *p_rx  = (int64_t)b;
    *p_err = g_commErr;
    return 0;
}

static bool fake_cap(uint16_t dio, uint8_t capMode, uint8_t edgeMode, uint16_t minPulseUs,
                     uint32_t *p_edges, uint32_t *p_valUs, uint8_t *p_gpio, uint8_t *p_ovf)
{
    (void)dio; (void)capMode; (void)edgeMode; (void)minPulseUs;
    *p_edges = g_capEdges;
    if (p_valUs != NULL) { *p_valUs = 1000U; }
    if (p_gpio != NULL)  { *p_gpio = 0U; }
    if (p_ovf != NULL)   { *p_ovf = 0U; }
    return true;
}

static VmInstance_t g_vm;

static void vm_start(Img_t *im)
{
    VmHalVtable_t hal;
    memset(&hal, 0, sizeof(hal));
    hal.di_read          = fake_di;
    hal.rng_next         = fake_rng;
    hal.comm_exec        = fake_comm;
    hal.int_capture_poll = fake_cap;
    VM_Init(&g_vm, &hal);
    uint32_t len = build(im);
    CHECK_EQ(VM_LoadImage(&g_vm, im->buf, len), VM_OK);
    CHECK_EQ(VM_SetState(&g_vm, VM_STATE_RUNNING), VM_OK);
}

static int32_t rd_int(uint16_t s)  { int32_t v; VM_ReadSlotRaw(&g_vm, s, (uint8_t *)&v); return v; }
static int64_t rd_long(uint16_t s) { int64_t v; VM_ReadSlotRaw(&g_vm, s, (uint8_t *)&v); return v; }
static float   rd_float(uint16_t s){ float v;   VM_ReadSlotRaw(&g_vm, s, (uint8_t *)&v); return v; }
static uint8_t rd_bool(uint16_t s) { uint8_t v; VM_ReadSlotRaw(&g_vm, s, &v); return v; }

/* ------------------------------------------------------------------ tests */

static void test_integer_edges(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    init_raw(&im, S_INT(0), (uint32_t)INT32_MIN);
    init_raw(&im, S_INT(1), (uint32_t)-1);
    init_raw(&im, S_INT(2), (uint32_t)INT32_MAX);
    init_raw(&im, S_LONG(0), (uint64_t)INT64_MIN);
    init_raw(&im, S_LONG(1), (uint64_t)-1);
    OP(&im, 2, VM_OP_DIV, 0, EN, S_INT(10), S_INT(0), S_INT(1), EN);    /* INT_MIN / -1 */
    OP(&im, 2, VM_OP_MOD, 0, EN, S_INT(11), S_INT(0), S_INT(1), EN);    /* INT_MIN % -1 */
    OP(&im, 2, VM_OP_ADD, 0, EN, S_INT(12), S_INT(2), S_INT(2), 0);     /* INT_MAX + INT_MAX */
    OP(&im, 2, VM_OP_NEG, 0, EN, S_INT(13), S_INT(0));
    OP(&im, 2, VM_OP_ABS, 0, EN, S_INT(14), S_INT(0));
    OP(&im, 2, VM_OP_DIV, 0, EN, S_LONG(10), S_LONG(0), S_LONG(1), EN);
    OP(&im, 2, VM_OP_MOD, 0, EN, S_LONG(11), S_LONG(0), S_LONG(1), EN);
    OP(&im, 2, VM_OP_MUL, 0, EN, S_LONG(12), S_LONG(0), S_LONG(1), 0); /* INT64_MIN * -1 */
    OP(&im, 2, VM_OP_NEG, 0, EN, S_LONG(13), S_LONG(0));
    halt(&im, 2);
    vm_start(&im);
    CHECK_EQ(VM_StepThread(&g_vm, 2, 100000U), VM_OK);
    CHECK_EQ(rd_int(S_INT(10)), INT32_MIN);
    CHECK_EQ(rd_int(S_INT(11)), 0);
    CHECK_EQ(rd_int(S_INT(12)), -2);
    CHECK_EQ(rd_int(S_INT(13)), INT32_MIN);
    CHECK_EQ(rd_int(S_INT(14)), INT32_MIN);
    CHECK(rd_long(S_LONG(10)) == INT64_MIN);
    CHECK(rd_long(S_LONG(11)) == 0);
    CHECK(rd_long(S_LONG(12)) == INT64_MIN);
    CHECK(rd_long(S_LONG(13)) == INT64_MIN);
}

static void test_float_to_int(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    init_float(&im, S_FLOAT(0), NAN);
    init_float(&im, S_FLOAT(1), 1e30f);
    init_float(&im, S_FLOAT(2), -INFINITY);
    init_float(&im, S_FLOAT(3), -255.0f);         /* RANDOM range of exactly 2^32 */
    init_float(&im, S_FLOAT(4), 4294967040.0f);
    OP(&im, 2, VM_OP_MOV, 0, EN, S_INT(0), S_FLOAT(0));
    OP(&im, 2, VM_OP_MOV, 0, EN, S_INT(1), S_FLOAT(1));
    OP(&im, 2, VM_OP_MOV, 0, EN, S_INT(2), S_FLOAT(2));
    OP(&im, 2, VM_OP_MOV, 0, EN, S_LONG(0), S_FLOAT(0));
    OP(&im, 2, VM_OP_MOV, 0, EN, S_LONG(1), S_FLOAT(1));
    OP(&im, 2, VM_OP_MOV, 0, EN, S_LONG(2), S_FLOAT(2));
    OP(&im, 2, VM_OP_RANDOM, 0, EN, S_LONG(3), S_BOOL(0), S_FLOAT(3), S_FLOAT(4), 0, 0);
    halt(&im, 2);
    g_rng = 0xFFFFFFFFU;
    vm_start(&im);
    CHECK_EQ(VM_StepThread(&g_vm, 2, 100000U), VM_OK);
    CHECK_EQ(rd_int(S_INT(0)), 0);
    CHECK_EQ(rd_int(S_INT(1)), INT32_MAX);
    CHECK_EQ(rd_int(S_INT(2)), INT32_MIN);
    CHECK(rd_long(S_LONG(0)) == 0);
    CHECK(rd_long(S_LONG(1)) == INT64_MAX);
    CHECK(rd_long(S_LONG(2)) == INT64_MIN);
    int64_t r = rd_long(S_LONG(3));
    CHECK(r >= -255 && r <= 4294967040LL);
}

static void test_first_scan_per_thread(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    for (int t = 1; t <= 5; t++) {
        OP(&im, t, VM_OP_SCAN_INFO, 0, EN, S_INT(t), S_BOOL(t), EN, EN, EN, EN, EN, 0);
        halt(&im, t);
    }
    vm_start(&im);
    static const uint8_t order[5] = { 4, 3, 2, 1, 5 };   /* tick 0 of PLC_HAL_StepVmTick */
    for (int i = 0; i < 5; i++) {
        CHECK_EQ(VM_StepThread(&g_vm, order[i], 5000U), VM_OK);
        CHECK_EQ(rd_bool(S_BOOL(order[i])), 1);
        CHECK_EQ(rd_int(S_INT(order[i])), 0);
    }
    /* Step thread 4 extra times; thread 2 must keep its own independent ScanCount. */
    CHECK_EQ(VM_StepThread(&g_vm, 4, 5000U), VM_OK);
    CHECK_EQ(rd_bool(S_BOOL(4)), 0);
    CHECK_EQ(rd_int(S_INT(4)), 1);
    CHECK_EQ(VM_StepThread(&g_vm, 4, 5000U), VM_OK);
    CHECK_EQ(rd_int(S_INT(4)), 2);

    for (int i = 0; i < 5; i++) {
        CHECK_EQ(VM_StepThread(&g_vm, order[i], 5000U), VM_OK);
        CHECK_EQ(rd_bool(S_BOOL(order[i])), 0);
    }
    CHECK_EQ(rd_int(S_INT(4)), 3);
    CHECK_EQ(rd_int(S_INT(2)), 1);
    CHECK_EQ(rd_int(S_INT(5)), 1);

    VM_Reset(&g_vm);
    CHECK_EQ(VM_StepThread(&g_vm, 2, 5000U), VM_OK);
    CHECK_EQ(rd_bool(S_BOOL(2)), 1);
    CHECK_EQ(rd_int(S_INT(2)), 0);

    /* Wrapping past 2^31 must not go negative and must not re-trigger FirstScan. */
    g_vm.threadSteps[2] = 0x7FFFFFFFU;
    CHECK_EQ(VM_StepThread(&g_vm, 2, 5000U), VM_OK);
    CHECK_EQ(rd_bool(S_BOOL(2)), 0);
    CHECK_EQ(rd_int(S_INT(2)), INT32_MAX);
    CHECK_EQ(VM_StepThread(&g_vm, 2, 5000U), VM_OK);
    CHECK_EQ(rd_bool(S_BOOL(2)), 0);
    CHECK_EQ(rd_int(S_INT(2)), 0);
    CHECK_EQ(VM_StepThread(&g_vm, 2, 5000U), VM_OK);
    CHECK_EQ(rd_bool(S_BOOL(2)), 0);
    CHECK_EQ(rd_int(S_INT(2)), 1);

    /* Wrapping past 2^32 must also stay non-negative and keep FirstScan false. */
    g_vm.threadSteps[2] = 0xFFFFFFFFU;
    CHECK_EQ(VM_StepThread(&g_vm, 2, 5000U), VM_OK);
    CHECK_EQ(rd_bool(S_BOOL(2)), 0);
    CHECK_EQ(rd_int(S_INT(2)), INT32_MAX);
    CHECK_EQ(VM_StepThread(&g_vm, 2, 5000U), VM_OK);
    CHECK_EQ(rd_bool(S_BOOL(2)), 0);
    CHECK_EQ(rd_int(S_INT(2)), 0);
}

static void test_image_validation(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    init_raw(&im, S_INT(0), 7U);
    OP(&im, 2, VM_OP_NOP, 0, EN, 0, 0);
    halt(&im, 2);
    uint32_t len = build(&im);
    VmHalVtable_t hal;
    memset(&hal, 0, sizeof(hal));
    VM_Init(&g_vm, &hal);
    CHECK_EQ(VM_LoadImage(&g_vm, im.buf, len), VM_OK);

    put32(&im.buf[36], 0xFFFFFFF8U);                  /* init table offset that used to wrap */
    refresh_crc(&im, len);
    CHECK(VM_LoadImage(&g_vm, im.buf, len) != VM_OK);
    put32(&im.buf[36], VM_HEADER_SIZE_BYTES);
    put32(&im.buf[40], 0x40000000U);                  /* count * 12 wraps */
    CHECK(VM_LoadImage(&g_vm, im.buf, len) != VM_OK);
    put32(&im.buf[40], 1U);
    put32(&im.buf[44 + 2 * 4], len - 4U);             /* thread entry with < 8 bytes left */
    CHECK(VM_LoadImage(&g_vm, im.buf, len) != VM_OK);
    put32(&im.buf[44 + 2 * 4], 72U);                  /* thread entry inside the init table */
    CHECK(VM_LoadImage(&g_vm, im.buf, len) != VM_OK);
    put32(&im.buf[44 + 2 * 4], 84U);
    put16(&im.buf[28], (uint16_t)(VM_MAX_STATE_SLOTS + 1U));
    CHECK(VM_LoadImage(&g_vm, im.buf, len) != VM_OK);
    put16(&im.buf[28], 0U);
    CHECK_EQ(VM_LoadImage(&g_vm, im.buf, len), VM_OK);
}

static void test_runaway_faults(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    OP(&im, 2, VM_OP_JMP, 0, EN, 0, (uint16_t)(int16_t)-200);   /* jump before the image start */
    halt(&im, 2);
    OP(&im, 3, VM_OP_NOP, 0, EN, 0, 0);                          /* no HALT: runs off the end */
    vm_start(&im);
    CHECK_EQ(VM_StepThread(&g_vm, 2, 5000U), VM_ERR_FAULT_BOUNDS);
    CHECK_EQ(g_vm.runState, VM_STATE_FAULT);
    CHECK_EQ(VM_SetState(&g_vm, VM_STATE_RUNNING), VM_ERR_PARAM);   /* no resume from FAULT */
    CHECK_EQ(VM_SetState(&g_vm, VM_STATE_PAUSED), VM_ERR_PARAM);
    CHECK_EQ(VM_SetState(&g_vm, VM_STATE_STOPPED), VM_OK);
    CHECK_EQ(VM_SetState(&g_vm, VM_STATE_RUNNING), VM_OK);
    CHECK_EQ(VM_StepThread(&g_vm, 3, 5000U), VM_ERR_FAULT_BOUNDS);
}

static void test_program_estop_latches(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    init_raw(&im, S_BOOL(1), 1U);
    OP(&im, 4, VM_OP_SYSTEM_CMD, 3, EN, S_BOOL(2), S_BOOL(1), EN, EN, 0, 0); /* ESTOP */
    halt(&im, 4);
    vm_start(&im);
    g_vm.header.estopConfig = 0x01U | (0x01U << 4) | (3U << 6);  /* E-stop on, DI3 active high, auto reset */
    memset(g_di, 0, sizeof(g_di));
    CHECK_EQ(VM_StepThread(&g_vm, 4, 5000U), VM_OK);
    CHECK_EQ(g_vm.runState, VM_STATE_ESTOP);
    VM_CheckEStop(&g_vm);                 /* no input tripped: the software latch must hold */
    CHECK_EQ(g_vm.runState, VM_STATE_ESTOP);
    CHECK_EQ(g_vm.estopActive, 1);
    CHECK_EQ(VM_SetState(&g_vm, VM_STATE_STOPPED), VM_OK);
    CHECK_EQ(VM_SetState(&g_vm, VM_STATE_RUNNING), VM_ERR_ESTOP_ACTIVE);
    g_vm.estopActive = 0U;                /* what ESTOP_RESET does */
    g_vm.estopMask   = 0U;
    CHECK_EQ(VM_SetState(&g_vm, VM_STATE_RUNNING), VM_OK);
}

static void test_totalizer_long_run(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    init_float(&im, S_FLOAT(0), 10.0f);                           /* 10 l/min */
    OP(&im, 4, VM_OP_TOTALIZER, 1, EN, S_FLOAT(1), S_FLOAT(0), EN, 0);
    halt(&im, 4);
    vm_start(&im);
    g_vm.stateRam[0].accFloat = 16384.0f;   /* where a plain float sum stops */
    for (int i = 0; i < 120000; i++) {      /* 10 min at 5 ms: +100 l */
        VM_StepThread(&g_vm, 4, 5000U);
    }
    float tot = rd_float(S_FLOAT(1));
    CHECK(fabsf(tot - 16484.0f) < 0.05f);
}

static void test_counters_are_integers(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    /* TACHOMETER: rpm, rst, hz, cnt, state 0, ppr 1, timeout 1000, minPulse 0 */
    OP(&im, 4, VM_OP_TACHOMETER, 0x02, EN, S_FLOAT(0), 2, EN, S_FLOAT(1), S_LONG(0), 0, 1, 1000, 0, 0);
    /* INT_CAPTURE edge count: flg, di 3, state 1, minPulse 0 */
    OP(&im, 4, VM_OP_INT_CAPTURE, 0x01, EN, S_LONG(1), S_BOOL(9), EN, 3, 1, 0);
    halt(&im, 4);
    vm_start(&im);
    uint32_t big = 16777216U;   /* 2^24: a float count stops here */
    memcpy(&g_vm.stateRam[0].accFloat, &big, 4);
    memcpy(&g_vm.stateRam[1].accFloat, &big, 4);
    g_capEdges = 1U;
    CHECK_EQ(VM_StepThread(&g_vm, 4, 5000U), VM_OK);
    CHECK_EQ(VM_StepThread(&g_vm, 4, 5000U), VM_OK);
    CHECK(rd_long(S_LONG(0)) == 16777218LL);
    CHECK(rd_long(S_LONG(1)) == 16777218LL);
    g_capEdges = 0U;
}

static void test_nan_does_not_stick(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    init_float(&im, S_FLOAT(1), 0.5f);
    OP(&im, 4, VM_OP_LOWPASS, 0, EN, S_FLOAT(2), S_FLOAT(0), S_FLOAT(1), 0);
    OP(&im, 4, VM_OP_MOVING_AVG, 4, EN, S_FLOAT(3), S_FLOAT(0), EN, 0);
    OP(&im, 4, VM_OP_RAMP, 0, EN, S_FLOAT(4), S_FLOAT(0), S_FLOAT(1), S_FLOAT(1), EN, 1);
    halt(&im, 4);
    vm_start(&im);
    float in = 4.0f;
    VM_WriteSlotRaw(&g_vm, S_FLOAT(0), (const uint8_t *)&in);
    VM_StepThread(&g_vm, 4, 5000U);
    in = NAN;
    VM_WriteSlotRaw(&g_vm, S_FLOAT(0), (const uint8_t *)&in);
    VM_StepThread(&g_vm, 4, 5000U);
    CHECK(rd_float(S_FLOAT(2)) == 4.0f);
    CHECK(rd_float(S_FLOAT(3)) == 4.0f);
    CHECK(rd_float(S_FLOAT(4)) == 4.0f);
    in = 8.0f;
    VM_WriteSlotRaw(&g_vm, S_FLOAT(0), (const uint8_t *)&in);
    VM_StepThread(&g_vm, 4, 5000U);
    CHECK(isfinite(rd_float(S_FLOAT(2))) && rd_float(S_FLOAT(2)) > 4.0f);
    CHECK(isfinite(rd_float(S_FLOAT(3))) && rd_float(S_FLOAT(3)) > 4.0f);
    CHECK(isfinite(rd_float(S_FLOAT(4))));
}

static void test_sensor_keeps_last_good(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    OP(&im, 4, VM_OP_COMM_EXEC, VM_COMM_TMP75, EN, S_FLOAT(0), 0, S_BOOL(0), 0);   /* TMP75 */
    halt(&im, 4);
    vm_start(&im);
    g_commErr = 0;
    g_commVal = 21.5f;
    VM_StepThread(&g_vm, 4, 5000U);
    CHECK(rd_float(S_FLOAT(0)) == 21.5f);
    CHECK_EQ(rd_bool(S_BOOL(0)), 1);
    g_commErr = 1;
    g_commVal = 0.0f;
    VM_StepThread(&g_vm, 4, 5000U);
    CHECK(rd_float(S_FLOAT(0)) == 21.5f);
    CHECK_EQ(rd_bool(S_BOOL(0)), 0);
    g_commErr = 0;
}

static void emit_pid_ex(Img_t *im, int t, uint8_t flags, uint16_t outSlot, uint16_t pvSlot,
                        uint16_t spSlot, uint16_t kpSlot, uint16_t kiSlot, uint16_t kdSlot,
                        uint16_t minSlot, uint16_t maxSlot, uint16_t ffSlot, uint16_t pidIdx)
{
    OP(im, t, VM_OP_PID_EX, flags,
       EN, outSlot, pvSlot,
       spSlot, kpSlot, kiSlot, kdSlot,
       EN, EN, minSlot, maxSlot,
       ffSlot, EN, EN, EN,
       pidIdx, 0,
       0, 0,   /* tfSec = 0.0 (unfiltered) */
       0, 0);  /* deadband = 0.0 */
}

static void test_pid_derivative_sign(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    init_float(&im, S_FLOAT(0), 10.0f);   /* PV */
    init_float(&im, S_FLOAT(1), 10.0f);   /* SP */
    init_float(&im, S_FLOAT(2), 0.0f);    /* Kp = 0: isolate D term */
    init_float(&im, S_FLOAT(3), 0.0f);    /* Ki = 0 */
    init_float(&im, S_FLOAT(4), 1.0f);    /* Kd = 1.0 s */
    init_float(&im, S_FLOAT(5), -1000.0f);/* Min */
    init_float(&im, S_FLOAT(6), 1000.0f); /* Max */
    init_float(&im, S_FLOAT(7), 50.0f);   /* FF = 50 so negative/positive D stays unclamped */

    /* idx 0: Reverse, On Measurement (flags 0x00) */
    emit_pid_ex(&im, 2, 0x00U, S_FLOAT(10), S_FLOAT(0), S_FLOAT(1), S_FLOAT(2), S_FLOAT(3), S_FLOAT(4), S_FLOAT(5), S_FLOAT(6), S_FLOAT(7), 0U);
    /* idx 1: Reverse, On Error (flags 0x04) */
    emit_pid_ex(&im, 2, 0x04U, S_FLOAT(11), S_FLOAT(0), S_FLOAT(1), S_FLOAT(2), S_FLOAT(3), S_FLOAT(4), S_FLOAT(5), S_FLOAT(6), S_FLOAT(7), 1U);
    /* idx 2: Direct, On Measurement (flags 0x01) */
    emit_pid_ex(&im, 2, 0x01U, S_FLOAT(12), S_FLOAT(0), S_FLOAT(1), S_FLOAT(2), S_FLOAT(3), S_FLOAT(4), S_FLOAT(5), S_FLOAT(6), S_FLOAT(7), 2U);
    /* idx 3: Direct, On Error (flags 0x05) */
    emit_pid_ex(&im, 2, 0x05U, S_FLOAT(13), S_FLOAT(0), S_FLOAT(1), S_FLOAT(2), S_FLOAT(3), S_FLOAT(4), S_FLOAT(5), S_FLOAT(6), S_FLOAT(7), 3U);
    halt(&im, 2);

    vm_start(&im);
    /* Scan 1: PV == SP == 10, no derivative kick -> all outputs == FF (50). */
    CHECK_EQ(VM_StepThread(&g_vm, 2, 100000U), VM_OK);
    CHECK(fabsf(rd_float(S_FLOAT(10)) - 50.0f) < 1e-4f);
    CHECK(fabsf(rd_float(S_FLOAT(11)) - 50.0f) < 1e-4f);
    CHECK(fabsf(rd_float(S_FLOAT(12)) - 50.0f) < 1e-4f);
    CHECK(fabsf(rd_float(S_FLOAT(13)) - 50.0f) < 1e-4f);

    /* Scan 2: PV rises from 10 to 12 over dt = 0.1 s (dPV/dt = +20).
     * Reverse: D = -Kd * dPV/dt = -20 -> Out = 30.
     * Direct:  D = +Kd * dPV/dt = +20 -> Out = 70 (matches Direct + On Error at constant SP). */
    float pv = 12.0f;
    VM_WriteSlotRaw(&g_vm, S_FLOAT(0), (const uint8_t *)&pv);
    CHECK_EQ(VM_StepThread(&g_vm, 2, 100000U), VM_OK);
    CHECK(fabsf(rd_float(S_FLOAT(10)) - 30.0f) < 1e-3f);
    CHECK(fabsf(rd_float(S_FLOAT(11)) - 30.0f) < 1e-3f);
    CHECK(fabsf(rd_float(S_FLOAT(12)) - 70.0f) < 1e-3f);
    CHECK(fabsf(rd_float(S_FLOAT(13)) - 70.0f) < 1e-3f);

    /* Scan 3: SP steps 10 -> 15 while PV stays 12.
     * On Measurement must have zero SP-kick (D = 0 -> Out = 50), while On Error kicks. */
    float sp = 15.0f;
    VM_WriteSlotRaw(&g_vm, S_FLOAT(1), (const uint8_t *)&sp);
    CHECK_EQ(VM_StepThread(&g_vm, 2, 100000U), VM_OK);
    CHECK(fabsf(rd_float(S_FLOAT(10)) - 50.0f) < 1e-3f);
    CHECK(fabsf(rd_float(S_FLOAT(12)) - 50.0f) < 1e-3f);
    CHECK(rd_float(S_FLOAT(11)) > 50.0f);
    CHECK(rd_float(S_FLOAT(13)) < 50.0f);
}

static void test_eeprom_image_header(void)
{
    static Img_t im;
    memset(&im, 0, sizeof(im));
    init_raw(&im, S_INT(0), 42U);
    OP(&im, 2, VM_OP_NOP, 0, EN, 0, 0);
    halt(&im, 2);
    uint32_t len = build(&im);

    /* Blank EEPROM */
    PlcEepromHeader_t blank = { 0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU, 0xFFFFFFFFU };
    CHECK_EQ(plc_img_hdr_check_meta(&blank), PLC_IMG_HDR_EMPTY);

    /* New header: valid image passes */
    PlcEepromHeader_t hdr;
    plc_img_hdr_build(&hdr, im.buf, len);
    CHECK(hdr.headerCrc32 != 0U);
    CHECK_EQ(plc_img_hdr_check_meta(&hdr), PLC_IMG_HDR_OK_NEW);
    CHECK_EQ(plc_img_hdr_verify_image(&hdr, im.buf, len), PLC_IMG_HDR_OK_NEW);

    /* Tampering with the 72-byte MFLW header (e.g. E-stop config or thread offset) must fail! */
    im.buf[32] ^= 0x01U;   /* estopConfig inside 72-byte header */
    CHECK_EQ(plc_img_hdr_verify_image(&hdr, im.buf, len), PLC_IMG_HDR_ERR_IMG_CRC);
    im.buf[32] ^= 0x01U;

    /* Tampering with the payload must fail */
    im.buf[len - 1U] ^= 0x80U;
    CHECK_EQ(plc_img_hdr_verify_image(&hdr, im.buf, len), PLC_IMG_HDR_ERR_IMG_CRC);
    im.buf[len - 1U] ^= 0x80U;

    /* Tampering with the EEPROM header fields must fail */
    hdr.imageSizeBytes ^= 4U;
    CHECK_EQ(plc_img_hdr_check_meta(&hdr), PLC_IMG_HDR_ERR_HDR_CRC);
    hdr.imageSizeBytes ^= 4U;
    hdr.headerCrc32 ^= 1U;
    CHECK_EQ(plc_img_hdr_check_meta(&hdr), PLC_IMG_HDR_ERR_HDR_CRC);

    /* Clearing headerCrc32 on a new header must still fail (fullCrc != payloadCrc) */
    hdr.headerCrc32 = 0U;
    CHECK_EQ(plc_img_hdr_verify_image(&hdr, im.buf, len), PLC_IMG_HDR_ERR_IMG_CRC);

    /* Legacy EEPROM header (headerCrc32 == 0, imageCrc32 == payloadCrc32) must be accepted */
    PlcEepromHeader_t legacy = {
        .magic          = PLC_IMG_HDR_MAGIC,
        .imageSizeBytes = len,
        .imageCrc32     = VM_CalcCrc32(&im.buf[VM_HEADER_SIZE_BYTES], len - VM_HEADER_SIZE_BYTES),
        .headerCrc32    = 0U
    };
    CHECK_EQ(plc_img_hdr_check_meta(&legacy), PLC_IMG_HDR_OK_LEGACY);
    CHECK_EQ(plc_img_hdr_verify_image(&legacy, im.buf, len), PLC_IMG_HDR_OK_LEGACY);

    /* Corrupted legacy image or out-of-range legacy size must fail */
    legacy.imageCrc32 ^= 1U;
    CHECK_EQ(plc_img_hdr_verify_image(&legacy, im.buf, len), PLC_IMG_HDR_ERR_IMG_CRC);
    legacy.imageCrc32 ^= 1U;
    legacy.imageSizeBytes = VM_HEADER_SIZE_BYTES - 1U;
    CHECK_EQ(plc_img_hdr_check_meta(&legacy), PLC_IMG_HDR_ERR_SIZE);
}

int main(void)
{
    RUN(test_integer_edges);
    RUN(test_float_to_int);
    RUN(test_first_scan_per_thread);
    RUN(test_image_validation);
    RUN(test_runaway_faults);
    RUN(test_program_estop_latches);
    RUN(test_totalizer_long_run);
    RUN(test_counters_are_integers);
    RUN(test_nan_does_not_stick);
    RUN(test_sensor_keeps_last_good);
    RUN(test_pid_derivative_sign);
    RUN(test_eeprom_image_header);
    return TEST_EXIT();
}
