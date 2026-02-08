/* Unity - Test Framework for C
 * Copyright (c) 2007-2021 Mike Karlesky, Mark VanderVoord, Greg Williams
 * SPDX-License-Identifier: MIT
 */

#ifndef UNITY_H
#define UNITY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

/* Unity Internals */
typedef void (*UnityTestFunction)(void);

typedef struct
{
    const char* TestFile;
    const char* CurrentTestName;
    uint32_t CurrentTestLineNumber;
    uint32_t NumberOfTests;
    uint32_t TestFailures;
    uint32_t TestIgnores;
    uint32_t CurrentTestFailed;
    uint32_t CurrentTestIgnored;
} UNITY_STORAGE_T;

extern UNITY_STORAGE_T Unity;

/* Test Setup/Teardown */
void setUp(void);
void tearDown(void);

/* Unity Core Functions */
void UnityBegin(const char* filename);
int UnityEnd(void);
void UnityConcludeTest(void);
void UnityDefaultTestRun(UnityTestFunction Func, const char* FuncName, int FuncLineNum);

/* Assertion Macros */
void UnityFail(const char* message, int line);
void UnityAssertEqualNumber(int expected, int actual, const char* msg, int line);
void UnityAssertFloatsWithin(float delta, float expected, float actual, const char* msg, int line);
void UnityAssertDoublesWithin(double delta, double expected, double actual, const char* msg, int line);
void UnityAssertTrue(int condition, const char* msg, int line);

#define TEST_FAIL_MESSAGE(message) UnityFail((message), __LINE__)
#define TEST_FAIL() TEST_FAIL_MESSAGE(NULL)

#define TEST_ASSERT_TRUE(condition) UnityAssertTrue((condition), NULL, __LINE__)
#define TEST_ASSERT_FALSE(condition) UnityAssertTrue(!(condition), NULL, __LINE__)
#define TEST_ASSERT(condition) TEST_ASSERT_TRUE(condition)

#define TEST_ASSERT_EQUAL_INT(expected, actual) \
    UnityAssertEqualNumber((int)(expected), (int)(actual), NULL, __LINE__)

#define TEST_ASSERT_FLOAT_WITHIN(delta, expected, actual) \
    UnityAssertFloatsWithin((float)(delta), (float)(expected), (float)(actual), NULL, __LINE__)

#define TEST_ASSERT_DOUBLE_WITHIN(delta, expected, actual) \
    UnityAssertDoublesWithin((double)(delta), (double)(expected), (double)(actual), NULL, __LINE__)

#define TEST_ASSERT_NOT_NULL(pointer) \
    UnityAssertTrue((pointer) != NULL, "Expected Non-NULL", __LINE__)

#define TEST_ASSERT_NULL(pointer) \
    UnityAssertTrue((pointer) == NULL, "Expected NULL", __LINE__)

/* Test Runner Macros */
#define RUN_TEST(testfunc) \
    UnityDefaultTestRun(testfunc, #testfunc, __LINE__)

#define UNITY_BEGIN() UnityBegin(__FILE__)
#define UNITY_END() UnityEnd()

#ifdef __cplusplus
}
#endif

#endif /* UNITY_H */
