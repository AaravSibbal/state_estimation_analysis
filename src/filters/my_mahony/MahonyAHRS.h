//=====================================================================================================
// MahonyAHRS.h
//=====================================================================================================
//
// Madgwick's implementation of Mayhony's AHRS algorithm.
// See: http://www.x-io.co.uk/node/8#open_source_ahrs_and_imu_algorithms
//
// Date			Author			Notes
// 29/09/2011	SOH Madgwick    Initial release
// 02/10/2011	SOH Madgwick	Optimised for reduced CPU load
//
//=====================================================================================================
#ifndef my_MahonyAHRS_h
#define my_MahonyAHRS_h

//----------------------------------------------------------------------------------------------------
// Variable declaration

#include "../../math/quaternion.h"
#include "../../math/vec3.h"

typedef struct{
    float twoKp; // parameters set on init
    float twoKi;
    float sample_freq;
    quaternion_t *est; // state variables changes with each update
    float integralFBx;
    float integralFBy;
    float integralFBz;
}mahony_t;

//---------------------------------------------------------------------------------------------------
// Function declarations

void mahony_init(mahony_t *self, quaternion_t *est, float Kp, float Ki, float sample_freq);
// defaults: Kp: 0.5f, Ki: 0.0f, sample_freq: 512.0f 
void mahony_init_default(mahony_t *self, quaternion_t *est);

bool my_MahonyAHRSupdate(mahony_t *self, const vec3_t *gyro_in, const vec3_t *accel_in, const vec3_t *mag_in);
bool my_MahonyAHRSupdateIMU(mahony_t *self, const vec3_t *gyro_in, const vec3_t *accel_in);

#endif
//=====================================================================================================
// End of file
//=====================================================================================================
