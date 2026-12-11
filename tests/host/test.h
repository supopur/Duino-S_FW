/* Minimal assertion helpers for the host unit tests (no framework needed). */
#ifndef HOST_TEST_H
#define HOST_TEST_H
#include <stdio.h>
#include <stdlib.h>

static int g_test_failures;
static int g_test_checks;

#define CHECK(cond) do { g_test_checks++; if (!(cond)) { g_test_failures++; \
    fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_EQ(a, b) do { long long _a = (long long)(a), _b = (long long)(b); g_test_checks++; \
    if (_a != _b) { g_test_failures++; \
    fprintf(stderr, "%s:%d: %s == %s failed: %lld vs %lld\n", __FILE__, __LINE__, #a, #b, _a, _b); } } while (0)
#define RUN(fn) do { int _f = g_test_failures; fn(); printf("  %-44s %s\n", #fn, g_test_failures == _f ? "ok" : "FAIL"); } while (0)
#define TEST_EXIT() (printf("%d checks, %d failures\n", g_test_checks, g_test_failures), g_test_failures ? 1 : 0)
#endif
