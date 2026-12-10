/* Minimal unit-test macros for host tests */
#pragma once
#include <stdio.h>
#include <string.h>
static int g_fail = 0, g_pass = 0;
#define CHECK(c) do { if (c) g_pass++; else { g_fail++; printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_STR(a, b) do { if (strcmp((a), (b)) == 0) g_pass++; else { g_fail++; \
    printf("  FAIL %s:%d: \"%s\" != \"%s\"\n", __FILE__, __LINE__, (a), (b)); } } while (0)
#define RUN(t) do { printf("- %s\n", #t); t(); } while (0)
#define REPORT() (printf("%d passed, %d failed\n", g_pass, g_fail), g_fail ? 1 : 0)
