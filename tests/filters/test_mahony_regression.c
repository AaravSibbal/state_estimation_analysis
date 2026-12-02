#include "../../third_party/unity/unity.h"
#include "../../src/filters/mahony/MahonyAHRS.h"
#include "../../src/filters/my_mahony/MahonyAHRS.h"
#include "filters/Mahony/MahonyAHRS.h"
// #include "math/float.h"
#include "math/quaternion.h"
#include "math/vec3.h"
#include "unity_internals.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

#define sampleFreq	512.0f			// sample frequency in Hz
#define twoKpDef	(2.0f * 0.5f)	// 2 * proportional gain
#define twoKiDef	(2.0f * 0.5f)	// 2 * integral gain
#define eps 1e-5f

void setUp(void);
void tearDown(void);

mahony_t mahony_obj;
quaternion_t est;
void setUp(void){
    srand((unsigned int)time(NULL));
    twoKp = twoKpDef;											// 2 * proportional gain (Kp)
    twoKi = twoKiDef;											// 2 * integral gain (Ki)
    q0 = 1.0f;
    q1 = 0.0f;
    q2 = 0.0f;
    q3 = 0.0f;					// quaternion of sensor frame relative to auxiliary frame
    integralFBx = 0.0f;  
    integralFBy = 0.0f; 
    integralFBz = 0.0f;	// integral error terms scaled by Ki
    mahony_init(&mahony_obj, &est, 0.5f, 0.5f, sampleFreq);
}

void tearDown(void){}


static float gen_rand_float(float min, float max){
    float scale = (float)rand()/(float)RAND_MAX;
    return min+scale * (max-min);
}

// generate random vectors which will be used in gyro, accel and mag
static void vec3_init_ran(vec3_t *self, float min, float max){
    assert(self != NULL);
    self->x = gen_rand_float(min, max);
    self->y = gen_rand_float(min, max);
    self->z = gen_rand_float(min, max);
}

static bool is_all_state_same(quaternion_t *m_est, quaternion_t *ref, vec3_t *iFB_est, vec3_t *iFB_ref){
    return (
        quat_is_equal(ref, m_est, eps) && 
        vec3_is_equal(iFB_est, iFB_ref, eps)
    );
}

static void print_estimates(int step, quaternion_t *q, float refw, float refx, float refy, float refz){
    fprintf(stdout, "step %d: \n",step);
    fprintf(stdout, "ref: w=%.9g, x=%.9g, y=%.9g, z=%.9g\n", 
        (double)refw, 
        (double)refx, 
        (double)refy, 
        (double)refz 
    );

    fprintf(stdout, "mine: w=%.9g, x=%.9g, y=%.9g, z=%.9g\n", 
        (double)q->w, 
        (double)q->x, 
        (double)q->y, 
        (double)q->z
    );
    fprintf(stdout, "diff: w=%.3e, x=%.3e, y=%.3e, z=%.3e\n", 
        (double)fabsf(q->w-refw), 
        (double)fabsf(q->x-refx), 
        (double)fabsf(q->y-refy), 
        (double)fabsf(q->z-refz) 
    );
}

static void test_imu_update(void){
    // constants 
    const int data_size = 100;
    const float min = -1.0f;
    const float max = 1.0f;
    
    // variables
    vec3_t gyro_arr[data_size], accel_arr[data_size];
    bool ok;
    quaternion_t reference;
    vec3_t iFB_est, iFB_ref;
    // initializing variables
    for(int i=0; i<data_size; i++){
        vec3_init_ran(&gyro_arr[i], min, max);
        vec3_init_ran(&accel_arr[i], min, max);
    }

    for(int i=0; i<data_size; i++){
        my_MahonyAHRSupdateIMU(
            &mahony_obj, 
            &gyro_arr[i], 
            &accel_arr[i]
        );
        MahonyAHRSupdateIMU(
            gyro_arr[i].x, 
            gyro_arr[i].y, 
            gyro_arr[i].z, 
            accel_arr[i].x, 
            accel_arr[i].y, 
            accel_arr[i].z
        );

        quat_init(&reference, q0, q1, q2, q3);
        vec3_init(&iFB_ref, integralFBx, integralFBy, integralFBz);
        vec3_init(&iFB_est, mahony_obj.integralFBx, mahony_obj.integralFBy, mahony_obj.integralFBz);
        ok = is_all_state_same(
            mahony_obj.est,
            &reference, 
            &iFB_est,
            &iFB_ref 
        );

        if(!ok){
            print_estimates(
                i, 
                mahony_obj.est, 
                q0, 
                q1, 
                q2, 
                q3
            );
            TEST_FAIL_MESSAGE("estimate diverges from reference");
        }
        TEST_ASSERT_TRUE(ok);
    }
}

static void test_update_with_mag(void){
        // constants 
    const int data_size = 100;
    const float min = -1.0f;
    const float max = 1.0f;
    
    // variables
    vec3_t gyro_arr[data_size], accel_arr[data_size], mag_arr[data_size];
    bool ok;
    quaternion_t reference;
    vec3_t iFB_est, iFB_ref;
    // initializing variables
    for(int i=0; i<data_size; i++){
        vec3_init_ran(&gyro_arr[i], min, max);
        vec3_init_ran(&accel_arr[i], min, max);
        vec3_init_ran(&mag_arr[i], min, max);
    }

    for(int i=0; i<data_size; i++){
        my_MahonyAHRSupdate(
            &mahony_obj, 
            &gyro_arr[i], 
            &accel_arr[i],
            &mag_arr[i]
        );
        MahonyAHRSupdate(
            gyro_arr[i].x, 
            gyro_arr[i].y, 
            gyro_arr[i].z, 
            accel_arr[i].x, 
            accel_arr[i].y, 
            accel_arr[i].z,
            mag_arr[i].x,
            mag_arr[i].y,
            mag_arr[i].z
        );

        quat_init(&reference, q0, q1, q2, q3);
        vec3_init(&iFB_ref, integralFBx, integralFBy, integralFBz);
        vec3_init(&iFB_est, mahony_obj.integralFBx, mahony_obj.integralFBy, mahony_obj.integralFBz);
        ok = is_all_state_same(
            mahony_obj.est,
            &reference, 
            &iFB_est,
            &iFB_ref 
        );

        if(!ok){
            print_estimates(
                i, 
                mahony_obj.est, 
                q0, 
                q1, 
                q2, 
                q3
            );
            TEST_FAIL_MESSAGE("estimate diverges from reference");
        }
        TEST_ASSERT_TRUE(ok);
    }
}

int main(void){
    UNITY_BEGIN();
    RUN_TEST(test_imu_update);
    RUN_TEST(test_update_with_mag);
    UNITY_END();
}