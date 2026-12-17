#ifndef TEST_UTIL_H
#define TEST_UTIL_H

#include <stdio.h>
#include <string.h>

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond) \
    do { \
        g_checks++; \
        if (!(cond)) { \
            g_failures++; \
            printf("  [FAIL] %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        } \
    } while (0)

#define CHECK_EQ(actual, expected) \
    do { \
        long long a_ = (long long)(actual); \
        long long e_ = (long long)(expected); \
        g_checks++; \
        if (a_ != e_) { \
            g_failures++; \
            printf("  [FAIL] %s:%d: %s = %lld, expected %lld\n", \
                   __FILE__, __LINE__, #actual, a_, e_); \
        } \
    } while (0)

#define CHECK_STR_EQ(actual, expected) \
    do { \
        const char *a_ = (actual); \
        const char *e_ = (expected); \
        g_checks++; \
        if (a_ == 0 || e_ == 0 || strcmp(a_, e_) != 0) { \
            g_failures++; \
            printf("  [FAIL] %s:%d: %s = \"%s\", expected \"%s\"\n", \
                   __FILE__, __LINE__, #actual, a_ ? a_ : "(null)", e_ ? e_ : "(null)"); \
        } \
    } while (0)

#define RUN_TEST(fn) \
    do { \
        printf("[TEST] %s\n", #fn); \
        fn(); \
    } while (0)

static inline int test_summary(const char *suite)
{
    printf("[%s] %s: %d checks, %d failures\n",
           g_failures ? "FAILED" : "PASSED", suite, g_checks, g_failures);
    return g_failures ? 1 : 0;
}

#endif /* TEST_UTIL_H */
