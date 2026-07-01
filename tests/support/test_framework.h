#ifndef TEST_FRAMEWORK_H
#define TEST_FRAMEWORK_H

#include <stdio.h>

/* Tiny single-header test harness: no external dependencies, one
 * executable per test file, exit code communicates pass/fail to ctest. */

static int test_failures = 0;
static int test_count = 0;

#define TEST_CHECK(cond)                                                    \
    do {                                                                    \
        test_count++;                                                       \
        if (!(cond)) {                                                      \
            test_failures++;                                                \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                   \
    } while (0)

#define TEST_CHECK_NEAR(a, b, eps) TEST_CHECK(((a) - (b)) < (eps) && ((b) - (a)) < (eps))

#define TEST_RUN(fn)               \
    do {                           \
        printf("-- %s\n", #fn);    \
        fn();                      \
    } while (0)

#define TEST_MAIN_BEGIN() int main(void) {
#define TEST_MAIN_END()                                                 \
    printf("%d checks, %d failed\n", test_count, test_failures);        \
    return test_failures ? 1 : 0;                                       \
    }

#endif
