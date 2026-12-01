#ifndef VEC3_H 
#define VEC3_H




#include "float.h"
#include "quaternion.h"
#include <stdbool.h>
#include <assert.h>
#include <math.h>
#include <stddef.h>
// #include <stdio.h>

#define VEC3_NORM_SQ_MIN 1e-12f

typedef struct{
    float x;
    float y;
    float z;
}vec3_t;


static inline void vec3_init(vec3_t *self, float x, float y, float z){
    self->x = x;
    self->y = y;
    self->z = z;
}

// return true if it is finite, returns false otherwise
static inline bool vec3_is_finite(const vec3_t *self){
    return ( (isfinite(self->x)) && (isfinite(self->y)) && (isfinite(self->z)) );
}

// return true if the vector is [0, 0, 0]T
static inline bool vec3_is_zero(const vec3_t *self){
    assert(self != NULL);
    return (
        (is_equalsf(self->x, 0.0f, DEFAULT_EPSILION)) && 
        (is_equalsf(self->y, 0.0f, DEFAULT_EPSILION)) && 
        (is_equalsf(self->z, 0.0f, DEFAULT_EPSILION))
    );
}


// static void vec3_print(vec3_t* self){
//     prinft("")
// }

// returns false when input is invalid
static inline bool vec3_normalize(vec3_t *self){
    // assert(self != NULL);

    if(self == NULL){return false;}
    if(!vec3_is_finite(self)){return false;}

    float recipNorm = (self->x*self->x + self->y*self->y + self->z*self->z);
    if(!(recipNorm >= VEC3_NORM_SQ_MIN) || !isfinite(recipNorm)){return false;}
    recipNorm = 1/sqrtf(recipNorm);
    self->x = self->x*recipNorm;
    self->y = self->y*recipNorm;
    self->z = self->z*recipNorm;
    
    return true;
}

static inline bool vec3_norm_is_valid(const vec3_t *self){
    assert(self != NULL);
    if(!vec3_is_finite(self)){return false;}
    float recipNorm = (self->x*self->x + self->y*self->y + self->z*self->z);
    if(!(recipNorm >= VEC3_NORM_SQ_MIN) || !isfinite(recipNorm)){return false;}
    return true;
}

static inline void vec3_copy(const vec3_t *from, vec3_t *dest){
    assert(from != NULL && dest != NULL); 
    dest->x = from->x;
    dest->y = from ->y;
    dest->z = from->z;
}

static inline bool vec3_is_equal(const vec3_t *vec1, vec3_t *vec2, float eps){
    assert(vec1 != NULL && vec2 != NULL);
    return (is_equalsf(vec1->x, vec2->x, eps) &&
        is_equalsf(vec1->y, vec2->y, eps) &&
        is_equalsf(vec1->z, vec2->z, eps) 
    );
}
#endif