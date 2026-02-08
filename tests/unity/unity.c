/* Unity - Test Framework for C
 * Copyright (c) 2007-2021 Mike Karlesky, Mark VanderVoord, Greg Williams
 * SPDX-License-Identifier: MIT
 */

#include "unity.h"
#include <stdio.h>
#include <math.h>

UNITY_STORAGE_T Unity;

void UnityBegin(const char* filename)
{
    Unity.TestFile = filename;
    Unity.CurrentTestName = NULL;
    Unity.CurrentTestLineNumber = 0;
    Unity.NumberOfTests = 0;
    Unity.TestFailures = 0;
    Unity.TestIgnores = 0;
    Unity.CurrentTestFailed = 0;
    Unity.CurrentTestIgnored = 0;
}

int UnityEnd(void)
{
    printf("\n-----------------------\n");
    printf("%u Tests %u Failures %u Ignored\n", 
           Unity.NumberOfTests, Unity.TestFailures, Unity.TestIgnores);
    
    if (Unity.TestFailures == 0)
    {
        printf("OK\n");
    }
    else
    {
        printf("FAIL\n");
    }
    
    return (int)(Unity.TestFailures);
}

void UnityConcludeTest(void)
{
    if (Unity.CurrentTestIgnored)
    {
        printf("%s:%u:%s:IGNORED\n", Unity.TestFile, Unity.CurrentTestLineNumber, Unity.CurrentTestName);
    }
    else if (Unity.CurrentTestFailed)
    {
        /* Already printed failure message */
    }
    else
    {
        printf("%s:%u:%s:PASS\n", Unity.TestFile, Unity.CurrentTestLineNumber, Unity.CurrentTestName);
    }
}

void UnityDefaultTestRun(UnityTestFunction Func, const char* FuncName, int FuncLineNum)
{
    Unity.CurrentTestName = FuncName;
    Unity.CurrentTestLineNumber = (uint32_t)FuncLineNum;
    Unity.NumberOfTests++;
    Unity.CurrentTestFailed = 0;
    Unity.CurrentTestIgnored = 0;
    
    setUp();
    Func();
    tearDown();
    
    UnityConcludeTest();
}

void UnityFail(const char* message, int line)
{
    printf("%s:%d:%s:FAIL", Unity.TestFile, line, Unity.CurrentTestName);
    if (message != NULL)
    {
        printf(": %s", message);
    }
    printf("\n");
    Unity.CurrentTestFailed = 1;
    Unity.TestFailures++;
}

void UnityAssertEqualNumber(int expected, int actual, const char* msg, int line)
{
    if (expected != actual)
    {
        printf("%s:%d:%s:FAIL: Expected %d Was %d", 
               Unity.TestFile, line, Unity.CurrentTestName, expected, actual);
        if (msg != NULL)
        {
            printf(" %s", msg);
        }
        printf("\n");
        Unity.CurrentTestFailed = 1;
        Unity.TestFailures++;
    }
}

void UnityAssertFloatsWithin(float delta, float expected, float actual, const char* msg, int line)
{
    float diff = expected - actual;
    if (diff < 0) diff = -diff;
    
    if (diff > delta)
    {
        printf("%s:%d:%s:FAIL: Expected %.6f +/- %.6f Was %.6f", 
               Unity.TestFile, line, Unity.CurrentTestName, expected, delta, actual);
        if (msg != NULL)
        {
            printf(" %s", msg);
        }
        printf("\n");
        Unity.CurrentTestFailed = 1;
        Unity.TestFailures++;
    }
}

void UnityAssertDoublesWithin(double delta, double expected, double actual, const char* msg, int line)
{
    double diff = expected - actual;
    if (diff < 0) diff = -diff;
    
    if (diff > delta)
    {
        printf("%s:%d:%s:FAIL: Expected %.10f +/- %.10f Was %.10f", 
               Unity.TestFile, line, Unity.CurrentTestName, expected, delta, actual);
        if (msg != NULL)
        {
            printf(" %s", msg);
        }
        printf("\n");
        Unity.CurrentTestFailed = 1;
        Unity.TestFailures++;
    }
}

void UnityAssertTrue(int condition, const char* msg, int line)
{
    if (!condition)
    {
        printf("%s:%d:%s:FAIL: Expected TRUE Was FALSE", 
               Unity.TestFile, line, Unity.CurrentTestName);
        if (msg != NULL)
        {
            printf(" %s", msg);
        }
        printf("\n");
        Unity.CurrentTestFailed = 1;
        Unity.TestFailures++;
    }
}
