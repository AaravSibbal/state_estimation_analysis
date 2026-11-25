#include "../../src/math/vec3.h"
#include "../../third_party/unity/unity.h"

#define UNITY_INCLUDE_FLOAT

#define TOL 1e-6f 

void setup(void);
void tearDown(void);
void test_is_zero_true_for_zero(void);
void test_is_zero_true_for_neg_zero(void);
void test_is_zero_false_for_any_other_set(void);
void test_norm_false_for_null(void);
void test_norm_false_for_inf(void);


void setUp(void){

}

void tearDown(void){

}

// vec3 is zero
void test_is_zero_true_for_zero(void){
    vec3_t vector;
    vec3_init(&vector, 0.0f, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(vec3_is_zero(&vector));
}

void test_is_zero_true_for_neg_zero(void){
    vec3_t vector;
    vec3_init(&vector, -0.0f, 0.0, 0.0);
    TEST_ASSERT_TRUE(vec3_is_zero(&vector));
}

void test_is_zero_false_for_any_other_set(void){
    vec3_t vec1, vec2, vec3;
    vec3_init(&vec1, 0.0f, 0.0f, 1.0f);
    vec3_init(&vec2, 0.0f, 0.0f, -1.0f);
    vec3_init(&vec3, 1e-30f, 0.0f, -1.0f);

    TEST_ASSERT_FALSE(vec3_is_zero(&vec1));
    TEST_ASSERT_FALSE(vec3_is_zero(&vec2));
    TEST_ASSERT_FALSE(vec3_is_zero(&vec3));
}

void test_norm_false_for_inf(void){
    vec3_t vec1, vec2;
    vec3_init(&vec1, NAN, 1.0f, 2.0f);
    vec3_init(&vec2, INFINITY, 0.0f, 0.0f);
    TEST_ASSERT_FALSE(vec3_normalize(&vec1));
    TEST_ASSERT_FALSE(vec3_normalize(&vec2));
}

static void test_norm_for_too_small(void){
    vec3_t vec1;
    vec3_init(&vec1, 1e-8f, 0.0f, 0.0f);
    TEST_ASSERT_FALSE(vec3_normalize(&vec1));
    vec3_init(&vec1, 1e-4f, 0.0f, 0.0f);
    TEST_ASSERT_TRUE(vec3_normalize(&vec1));
}

// void test_norm_false_for_too_small(void){

// }


int main(void){
    UNITY_BEGIN();
    RUN_TEST(test_is_zero_true_for_zero);
    RUN_TEST(test_is_zero_true_for_neg_zero);
    RUN_TEST(test_is_zero_false_for_any_other_set);
    // RUN_TEST(test_norm_false_for_null);
    RUN_TEST(test_norm_false_for_inf);
    RUN_TEST(test_norm_for_too_small);
    UNITY_END();
}