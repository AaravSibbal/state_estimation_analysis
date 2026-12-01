//=====================================================================================================
// MahonyAHRS.c
//=====================================================================================================
//
// Madgwick's implementation of Mayhony's AHRS algorithm.
// See: http://www.x-io.co.uk/node/8#open_source_ahrs_and_imu_algorithms
//
// Date			Author			Notes
// 29/09/2011	SOH Madgwick    Initial release
// 02/10/2011	SOH Madgwick	Optimised for reduced CPU load
// 29/11/2026 	Aarav Sibbal	Made the program more fault tolerent and readable
/*
 * TODO (optimization, not correctness):
 * MahonyAHRSupdate() / MahonyAHRSupdateIMU() validate a vector with
 * vec3_norm_is_valid() and then call vec3_normalize() on it, ignoring the
 * return value. This computes |v|^2 twice per vector and keeps two copies
 * of the norm guard in the call path.
 *
 * vec3_normalize() already performs the same validity check and returns
 * false when the norm is invalid (non-finite, overflow, below
 * VEC3_NORM_SQ_MIN), so it can replace the pre-check entirely:
 *
 *     if (vec3_normalize(&accel)) { ... }
 *
 * Safe to leave as-is: both paths are validated before normalizing, so
 * behaviour is correct. Only revisit if this filter ends up running on
 * target or profiling shows it matters.
 */ 
//
//=====================================================================================================

//---------------------------------------------------------------------------------------------------
// Header files

#include "MahonyAHRS.h"
// #include "math/float.h"
#include "math/quaternion.h"
#include "math/vec3.h"
#include <assert.h>
#include <math.h>
#include <stdbool.h>

//---------------------------------------------------------------------------------------------------
// Definitions

// #define sampleFreq	512.0f			// sample frequency in Hz
// #define twoKpDef	(2.0f * 0.5f)	// 2 * proportional gain
// #define twoKiDef	(2.0f * 0.0f)	// 2 * integral gain

//---------------------------------------------------------------------------------------------------
// Variable definitions

// volatile float twoKp = twoKpDef;											// 2 * proportional gain (Kp)
// volatile float twoKi = twoKiDef;											// 2 * integral gain (Ki)
// volatile float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;					// quaternion of sensor frame relative to auxiliary frame
// volatile float integralFBx = 0.0f,  integralFBy = 0.0f, integralFBz = 0.0f;	// integral error terms scaled by Ki

//---------------------------------------------------------------------------------------------------
// Function declarations

float my_invSqrt(float x);

//====================================================================================================
// Functions


void mahony_init(mahony_t *self, quaternion_t *est, float Kp, float Ki, float sample_freq){
	assert(self != NULL);
	self->twoKp = 2.0f*Kp;
	self->twoKi = 2.0f*Ki;
	self->sample_freq = sample_freq;
	quat_set_to_identity(est); // sets the quat to [1, 0, 0, 0]
	self->est = est;
	self->integralFBx = 0;
	self->integralFBy = 0;
	self->integralFBz = 0;
}


// defaults: Kp: 0.5f, Ki: 0.0f, sample_freq: 512.0f 
void mahony_init_default(mahony_t *self, quaternion_t *est){
	assert(self != NULL);
	self->twoKp = 1.0f;
	self->twoKi = 0.0f;
	self->sample_freq = 512.0f;
	self->est = est; // make sure that self->est is pointing to valid memory
	quat_set_to_identity(self->est); // now we can set it to identity
	self->integralFBx = 0;
	self->integralFBy = 0;
	self->integralFBz = 0;
}

static inline void integrate_rate_of_change(quaternion_t *q, float dt, vec3_t *gyro){
	assert(q != NULL && 
		isfinite(dt) && 
		gyro != NULL && 
		dt > 0.0f
	);
	float qa, qb, qc;
	// Integrate rate of change of quaternion
	gyro->x *= (0.5f * (dt));		// pre-multiply common factors
	gyro->y *= (0.5f * (dt));
	gyro->z *= (0.5f * (dt));
	qa = q->w;
	qb = q->x;
	qc = q->y;
	q->w += (-qb * gyro->x - qc * gyro->y - q->z * gyro->z);
	q->x += (qa * gyro->x + qc * gyro->z - q->z * gyro->y);
	q->y += (qa * gyro->y - qb * gyro->z + q->z * gyro->x);
	q->z += (qa * gyro->z + qb * gyro->y - qc * gyro->x); 
}
//---------------------------------------------------------------------------------------------------
// AHRS algorithm update

bool my_MahonyAHRSupdate(mahony_t *self, const vec3_t *gyro_in, const vec3_t *accel_in, const vec3_t *mag_in){
	assert(self != NULL && gyro_in != NULL && accel_in != NULL && mag_in != NULL && self->est != NULL);
	assert(isfinite(self->sample_freq) && self->sample_freq > 0.0f);

	// if the gyro is not finite we can't integrate it, thus nothing 
	// works
	if(!vec3_is_finite(gyro_in)){
		return false;
	}

	// if mag is not valid then we can move straight to the imu version of it
	if(!vec3_norm_is_valid(mag_in)) {
		return my_MahonyAHRSupdateIMU(self, gyro_in, accel_in);
	}

	// shift state from object to the local function
	float iFBx, iFBy, iFBz;
	iFBx = self->integralFBx;
	iFBy = self->integralFBy;
	iFBz = self->integralFBz;
	float dt = 1/self->sample_freq;
	quaternion_t q;
	quat_copy(self->est, &q);

	vec3_t gyro, accel, mag;
	vec3_copy(gyro_in, &gyro);
	vec3_copy(accel_in, &accel);
	vec3_copy(mag_in, &mag);


	// Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)
	if(vec3_norm_is_valid(&accel)) {
		float q0q0, q0q1, q0q2, q0q3, q1q1, q1q2, q1q3, q2q2, q2q3, q3q3;  
		float hx, hy, bx, bz;
		float halfvx, halfvy, halfvz, halfwx, halfwy, halfwz;
		float halfex, halfey, halfez;

		// Normalise accelerometer measurement
		vec3_normalize(&accel);
		
		// Normalise magnetometer measurement
		vec3_normalize(&mag);

        // Auxiliary variables to avoid repeated arithmetic
        q0q0 = q.w * q.w;
        q0q1 = q.w * q.x;
        q0q2 = q.w * q.y;
        q0q3 = q.w * q.z;
        q1q1 = q.x * q.x;
        q1q2 = q.x * q.y;
        q1q3 = q.x * q.z;
        q2q2 = q.y * q.y;
        q2q3 = q.y * q.z;
        q3q3 = q.z * q.z;

        // Reference direction of Earth's magnetic field
        hx = 2.0f * (mag.x * (0.5f - q2q2 - q3q3) + mag.y * (q1q2 - q0q3) + mag.z * (q1q3 + q0q2));
        hy = 2.0f * (mag.x * (q1q2 + q0q3) + mag.y * (0.5f - q1q1 - q3q3) + mag.z * (q2q3 - q0q1));
        bx = sqrtf(hx * hx + hy * hy);
        bz = 2.0f * (mag.x * (q1q3 - q0q2) + mag.y * (q2q3 + q0q1) + mag.z * (0.5f - q1q1 - q2q2));

		// Estimated direction of gravity and magnetic field
		halfvx = q1q3 - q0q2;
		halfvy = q0q1 + q2q3;
		halfvz = q0q0 - 0.5f + q3q3;
        halfwx = bx * (0.5f - q2q2 - q3q3) + bz * (q1q3 - q0q2);
        halfwy = bx * (q1q2 - q0q3) + bz * (q0q1 + q2q3);
        halfwz = bx * (q0q2 + q1q3) + bz * (0.5f - q1q1 - q2q2);  
	
		// Error is sum of cross product between estimated direction and measured direction of field vectors
		halfex = (accel.y * halfvz - accel.z * halfvy) + (mag.y * halfwz - mag.z * halfwy);
		halfey = (accel.z * halfvx - accel.x * halfvz) + (mag.z * halfwx - mag.x * halfwz);
		halfez = (accel.x * halfvy - accel.y * halfvx) + (mag.x * halfwy - mag.y * halfwx);

		// Compute and apply integral feedback if enabled
		if(self->twoKi > 0.0f) {
			iFBx += self->twoKi * halfex * (dt);	// integral error scaled by Ki
			iFBy += self->twoKi * halfey * (dt);
			iFBz += self->twoKi * halfez * (dt);
			gyro.x += iFBx;
			gyro.y += iFBy;
			gyro.z += iFBz;
		}
		else {
			iFBx = 0.0f;	// prevent integral windup
			iFBy = 0.0f;
			iFBz = 0.0f;
		}

		// Apply proportional feedback
		gyro.x += self->twoKp * halfex;
		gyro.y += self->twoKp * halfey;
		gyro.z += self->twoKp * halfez;
	}
	integrate_rate_of_change(&q, dt, &gyro);
	if(!quat_normalize(&q)){
		return false;
	}

	// commit changes
	quat_copy(&q, self->est);
	self->integralFBx = iFBx;
	self->integralFBy = iFBy;
	self->integralFBz = iFBz;
	return true;
}


//---------------------------------------------------------------------------------------------------
// IMU algorithm update

bool my_MahonyAHRSupdateIMU(mahony_t *self, const vec3_t *gyro_in, const vec3_t *accel_in) {
	assert(self != NULL && gyro_in != NULL && accel_in != NULL && self->est != NULL);
	assert(isfinite(self->sample_freq) && self->sample_freq > 0.0f);

	if(!vec3_is_finite(gyro_in)){
		return false;
	}
	// local variables
	vec3_t gyro, accel;
	vec3_copy(gyro_in, &gyro);
	vec3_copy(accel_in, &accel);

	float iFBx, iFBy, iFBz;
	iFBx = self->integralFBx;
	iFBy = self->integralFBy;
	iFBz = self->integralFBz;
	float dt = 1/self->sample_freq;

	quaternion_t q;
	quat_copy(self->est, &q);

	// gyro needs to be available for anything to happen

	if(vec3_normalize(&accel)){
		float halfvx, halfvy, halfvz;
		float halfex, halfey, halfez;
		// Estimated direction of gravity and vector perpendicular to magnetic flux
		halfvx = q.x * q.z - q.w * q.y;
		halfvy = q.w * q.x + q.y * q.z;
		halfvz = q.w * q.w - 0.5f + q.z * q.z;
		

		// Error is sum of cross product between estimated and measured direction of gravity
		halfex = (accel.y * halfvz - accel.z * halfvy);
		halfey = (accel.z * halfvx - accel.x * halfvz);
		halfez = (accel.x * halfvy - accel.y * halfvx);

		// Compute and apply integral feedback if enabled
		if(self->twoKi > 0.0f) {
			iFBx += self->twoKi * halfex * (dt);	// integral error scaled by Ki
			iFBy += self->twoKi * halfey * (dt);
			iFBz += self->twoKi * halfez * (dt);
			gyro.x += iFBx;
			gyro.y += iFBy;
			gyro.z += iFBz;
		}
		else {
			iFBx = 0.0f;	// prevent integral windup
			iFBy = 0.0f;
			iFBz = 0.0f;
		}

		// Apply proportional feedback
		gyro.x += self->twoKp * halfex;
		gyro.y += self->twoKp * halfey;
		gyro.z += self->twoKp * halfez;
	}
	// Compute feedback only if accelerometer measurement valid (avoids NaN in accelerometer normalisation)

	integrate_rate_of_change(&q, dt, &gyro);
	if(!quat_normalize(&q)){
		return false;
	}

	// commit the changes
	quat_copy(&q, self->est);
	self->integralFBx = iFBx;
	self->integralFBy = iFBy;
	self->integralFBz = iFBz;
	return true;
}

//---------------------------------------------------------------------------------------------------
// Fast inverse square-root
// See: http://en.wikipedia.org/wiki/Fast_inverse_square_root

float my_invSqrt(float x) {
	return 1/sqrtf(x);
}

//====================================================================================================
// END OF CODE
//====================================================================================================
