#ifndef FLOAT_H
#define FLOAT_H

/**
    This gives up helper functions for dealing with floats

*/

#include <math.h>
#include <stdbool.h>

#define DEFAULT_EPSILION 1e-6f

static inline bool is_equalsf(const float f1, const float f2, const float epsilon){
    // handles nan
    if(isnan(f1) || isnan(f2) || isnan(epsilon)){return false;}
    // handles +-infinities
    if(isinf(f1) || isinf(f2)){
        return isinf(f1) && isinf(f2) && (signbit(f1) == signbit(f2));
    }    
    // handles everything else
    return fabsf(f1-f2) <= epsilon;
}

#endif