#include "../../src/math/float.h"
#include "../../third_party/unity/unity.h"

void setup(void);
void tearDown(void);

void setUp(void){}
void tearDown(void){}

static void test_is_equalf_for_nan(void){
    TEST_ASSERT_FALSE(is_equalsf(NAN, 0.0f, DEFAULT_EPSILION));
}

static void test_is_equalf_for_inf(void){
    TEST_ASSERT_TRUE(is_equalsf(INFINITY, INFINITY, DEFAULT_EPSILION));
    TEST_ASSERT_FALSE(is_equalsf(INFINITY, (-1*INFINITY), DEFAULT_EPSILION));
}

static void test_is_equal_for_all_other(void){
    TEST_ASSERT_TRUE(is_equalsf(7.0f, 7.0f, DEFAULT_EPSILION));
    TEST_ASSERT_TRUE(is_equalsf(7.0f, (7.0f + 1e-7f), DEFAULT_EPSILION));
    TEST_ASSERT_FALSE(is_equalsf(7.0f, 8.0f, DEFAULT_EPSILION));
}


int main(void){
    UNITY_BEGIN();
    RUN_TEST(test_is_equalf_for_nan);
    RUN_TEST(test_is_equalf_for_inf);
    RUN_TEST(test_is_equal_for_all_other);
    UNITY_END();
}
