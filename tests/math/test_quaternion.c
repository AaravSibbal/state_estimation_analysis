#include "../../src/math/quaternion.h"
#include "../../third_party/unity/unity.h"
#include "unity_internals.h"
#include <math.h>

void setUp(void);
void tearDown(void);

void setUp(void){}
void tearDown(void){}

#define zero_f 0.0f

static void test_quat_is_finite_true(void){
    quaternion_t q;
    quat_init(&q, -zero_f, zero_f, zero_f, zero_f); 
    TEST_ASSERT_TRUE(quat_is_finite(&q));
    quat_init(&q, 1.0f, 1.0f, 1.0f, 1.0f);
    TEST_ASSERT_TRUE(quat_is_finite(&q));
    quat_init(&q, 1e-12f, 1.0f, 1.0f, 1.0f);
    TEST_ASSERT_TRUE(quat_is_finite(&q));
    quat_init(&q, 1e-30f, 1.0f, 1.0f, 1.0f);
    TEST_ASSERT_TRUE(quat_is_finite(&q));
}

static void test_quat_is_finite_false(void){
    quaternion_t q;

    // propagate nan accross the board;
    quat_init(&q, NAN, zero_f, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, NAN, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, zero_f, NAN, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q,zero_f, zero_f, zero_f, NAN);
    TEST_ASSERT_FALSE(quat_is_finite(&q));

    // propagate +infinity accorss the board;

    quat_init(&q, INFINITY, zero_f, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, INFINITY, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, zero_f,INFINITY, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q,zero_f, zero_f, zero_f, INFINITY);
    TEST_ASSERT_FALSE(quat_is_finite(&q));

    quat_init(&q, -INFINITY, zero_f, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, -INFINITY, zero_f, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q, zero_f, zero_f,-INFINITY, zero_f);
    TEST_ASSERT_FALSE(quat_is_finite(&q));
    quat_init(&q,zero_f, zero_f, zero_f, -INFINITY);
    TEST_ASSERT_FALSE(quat_is_finite(&q));

    
}


int main(void){
    UNITY_BEGIN();
    RUN_TEST(test_quat_is_finite_true);

    UNITY_END();
    return 0;
}