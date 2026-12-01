#ifndef QUATERNION_H
#define QUATERNION_H

#include "float.h"
#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wshadow"
// ... original code with ax == 0.0f etc.

#define QUAT_NORM_SQ_MIN 1e-12f
// w first, unit quaternions represent body → world rotations, Hamilton convention
typedef struct{
    float w;
    float x;
    float y;
    float z;
}quaternion_t;

static inline void quat_init(quaternion_t *self, float w, float x, float y, float z){
    assert(self != NULL);
    self->w = w;
    self->x = x;
    self->y = y;
    self->z = z;
}

/**
 * @brief checks to see if the quat is finite
 * 
 * @param self 
 * @retval true 
 * @retval false 
 */
static inline bool quat_is_finite(const quaternion_t *self){
    assert(self != NULL);
    return (
        isfinite(self->w) && 
        isfinite(self->x) && 
        isfinite(self->y) && 
        isfinite(self->z)
    );
}

/* 
* hamilton multiplication i.e. q1 * q2 and not q2*q1 
*
*    if q1 or q2 is non-finite this propagates it.  
*    example q1 = [NaN, 1.0f, 1.9f, 1.0f], q2 = [0.0, 0.0, 0.0, 0.0];
*    
*    quaternion result = quat_multiply(q1, q2);
*    quat_is_finite(result) gives false
*/
static inline quaternion_t quat_multiply(const quaternion_t *q1, 
const quaternion_t* q2){
    assert(q1 != NULL && q2 != NULL);
    quaternion_t result;
    result.w = (q1->w*q2->w)-(q1->x*q2->x)-(q1->y*q2->y)-(q1->z*q2->z);
    result.x = (q1->w*q2->x)+(q1->x*q2->w)+(q1->y*q2->z)-(q1->z*q2->y);
    result.y = (q1->w*q2->y)-(q1->x*q2->z)+(q1->y*q2->w)+(q1->z*q2->x);
    result.z = (q1->w*q2->z)+(q1->x*q2->y)-(q1->y*q2->x)+(q1->z*q2->w);
    return result;
}

/**
 * @brief calculates the square which is used in the norm for a quat. 
 * 
 * @param self 
 * @return float 
 * @note this function propagates NaN and infinities
 */
static inline float quat_norm_sqr(const quaternion_t *self){
    assert(self != NULL);
    return self->w*self->w + self->x*self->x + self->y*self->y + self->z*self->z;
}

/**
    @brief calculates the inverse of the quaternion q

    @param[in]  self must not be null
    @param[out] result must not be null

    @retval true if the operation was successful
    @retval false otherwise.
    @note the result can be false if sqaure of all the values is 0 or if one of the 
    values is not finite in q. 

    another thing to note do not use if the quat is already normalized, 
    use quat_conjugate instad
*/
static inline bool quat_inverse(const quaternion_t *self, quaternion_t *result){
    assert(self != NULL && result != NULL);
    // remove divide by +-inf or NaN
    if(!quat_is_finite(self)){return false;}
    float q_sqr = quat_norm_sqr(self);
    // remove divide by zero or really tiny or inf values
    if(q_sqr < QUAT_NORM_SQ_MIN || isinf(q_sqr)){return false;}

    float q_sqr_inverse = 1.0f/q_sqr;
    result->w = self->w*q_sqr_inverse;
    result->x = -self->x*q_sqr_inverse;
    result->y = -self->y*q_sqr_inverse;
    result->z = -self->z*q_sqr_inverse;

    return true;
}


static inline bool quat_normalize(quaternion_t *self){
    assert(self != NULL);
    // make sure the quat is finite to begin with because otherwise what is the point
    if(!quat_is_finite(self)){return false;}
    // calculate the square
    float q_sqr = quat_norm_sqr(self);
    // make sure the quat will not overflow after the squares after or before divide
    // return false if it can't do it
    if(q_sqr < QUAT_NORM_SQ_MIN || isinf(q_sqr)){return false;}

    float recip_norm = 1/sqrtf(q_sqr);
    self->w = self->w*recip_norm;
    self->x = self->x*recip_norm;
    self->y = self->y*recip_norm;
    self->z = self->z*recip_norm;
    return true;
}

static inline quaternion_t quat_conjugate(const quaternion_t *self){
    assert(self != NULL);
    quaternion_t result;
    result.w = self->w;
    result.x = -self->x;
    result.y = -self->y;
    result.z = -self->z;
    return result;
}


/**
 * @brief Total attitude error between two orientations: the angle of the
 *        rotation taking reference to estimate.
 *
 * Collapses roll/pitch/yaw error into one number. Treats q and -q as the
 * same orientation. Inputs need not be unit; copies are normalized.
 *
 * @param[in]  reference  Ground-truth orientation.
 * @param[in]  estimate   Orientation to measure the error of.
 * @param[out] result     Error angle in radians, in [0, pi]. Unchanged on failure.
 *
 * @retval true   Error computed.
 * @retval false  Either input is non-finite, too small, or overflows when squared.
 *
 * @pre reference, estimate, result != NULL (assert).
 */
static inline bool quat_calc_angle_error(const quaternion_t *reference, 
const quaternion_t *estimate, float *result){
    assert(reference != NULL && estimate != NULL && result != NULL);
    // done to maintain const for reference and estimate we don't want to override them
    quaternion_t ref = *reference;
    quaternion_t est = *estimate;
    quaternion_t ref_conj, err;
    float vector_len;
    // if ref or est can't be normalized because of any reason we go back
    if(!quat_normalize(&ref) || !quat_normalize(&est)){return false;}

    ref_conj = quat_conjugate(&ref);
    err = quat_multiply(&ref_conj, &est);
    vector_len = sqrtf(err.x*err.x + err.y*err.y + err.z*err.z);
    *result = 2.0f * atan2f(vector_len, fabsf(err.w));
    return true;  
}

static inline void quat_set_to_identity(quaternion_t *self){
    assert(self != NULL);
    self->w = 1.0f;
    self->x = 0.0f;
    self->y = 0.0f;
    self->z = 0.0f;
}

static inline bool quat_is_equal(const quaternion_t *q1, const quaternion_t *q2, float eps){
    assert(q1 != NULL && q2 !=NULL && isfinite(eps));
    return (
        is_equalsf(q1->w, q2->w, eps) &&
        is_equalsf(q1->x, q2->x, eps) &&
        is_equalsf(q1->y, q2->y, eps) &&
        is_equalsf(q1->z, q2->z, eps)
    );
}

static inline void quat_copy(const quaternion_t *from, quaternion_t *dest){
    assert(from != NULL && dest != NULL);
    dest->w = from->w;
    dest->x = from->x;
    dest->y = from->y;
    dest->z = from->z;
}

/**
 * @brief checks to see if we can normalize the quaternion without making any changes
 to the quaternion 
 * 
 * @retval true - if the quaternion can be normalized
 * @retval false - if the quaternion can't be normalized
 * @note reasons for returning false can be NaN, +-Inf, or overflow of the float
 */
static inline bool quat_is_norm_valid(const quaternion_t * self){
    assert(self != NULL);
    // make sure the quat is finite to begin with because otherwise what is the point
    if(!quat_is_finite(self)){return false;}
    // calculate the square
    float q_sqr = quat_norm_sqr(self);
    // make sure the quat will not overflow after the squares after or before divide
    // return false if it can't do it
    if(q_sqr < QUAT_NORM_SQ_MIN || isinf(q_sqr)){return false;}
    return true;
}

static inline bool quat_calc_inclination_errro(const quaternion_t *est_in, const quaternion_t * truth_in, float* result){
    assert(est_in != NULL && truth_in != NULL && result != NULL);
    quaternion_t est = *est_in;
    quaternion_t truth = *truth_in;
    quaternion_t ref_conj, err;

    // est and truth need to be able to normalize
    if(!quat_normalize(&est) && !quat_normalize(&truth)){ return false;}

    ref_conj = quat_conjugate(&truth);
    // calcualte the by multiplying est x conj(truth)
    err = quat_multiply(&est, &ref_conj);
    float tilt = sqrtf(err.x*err.x + err.y*err.y);
    float rest = sqrtf(err.w*err.w + err.z*err.z);
    *result = 2.0f * atan2f(tilt, rest);
    return true;
}

#pragma GCC diagnostic pop
#endif