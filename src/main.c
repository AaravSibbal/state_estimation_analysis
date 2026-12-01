#include <stdio.h>
#include "filters/my_mahony/MahonyAHRS.h"
#include "math/quaternion.h"
#include "math/vec3.h"
#include "zoro/zoro.h"

// typedef struct{
//     int trail_num;
//     float avg_error
// };

int main(void){
    printf("something\n");
// data\01_undisturbed_slow_rotation_A(2).zoro
    FILE *fptr = fopen("data/01_undisturbed_slow_rotation_A(2).zoro", "rb");
    if(fptr == NULL){
        printf("Could not open file\n");
        return 1;
    }

    zoro_header_t header_buffer;

    zoro_error_t err = zoro_pupolate_header(&header_buffer, fptr);
    if(err != ZR_NO_ERROR){
        zoro_print_error(err);
        fclose(fptr);
        return 1;
    }

    zoro_error_t zr_err = zoro_verify_header(&header_buffer);
    if(zr_err != ZR_NO_ERROR){
        zoro_print_error(zr_err);
        zoro_print_header(&header_buffer);
        fclose(fptr);
        return 1;
    }else{
        zoro_print_header(&header_buffer);
    }

    zoro_record_t record_buffer;

    /**
    questions:
    1. what are the tuning values that I wan ot test
    2. values that I want to have per trial 
     * 
     */

    // float mahony_kp_arr[6] = {0.05f, 0.1f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f};
    // float mahony_ki_arr[6] = {0.0f, 0.001f, 0.005f, 0.01f, 0.1f, 0.5f, 1.0f};
    // mahony_t mahony_arr[36];
    mahony_t mahony;
    quaternion_t mahony_est, truth;
    vec3_t gyro_data, accel_data;
    double rms_sum = 0.0;
    float rms_val = 0.0f;
    uint32_t valid_entries = 0;
    mahony_init_default(&mahony, &mahony_est);
    mahony.sample_freq = (float)header_buffer.sample_rate_hz;

    for(uint32_t i=0; i<header_buffer.n_samples; i++){
        zr_err = zoro_populate_record(&record_buffer, fptr);
        if(zr_err == ZR_NO_ERROR){
            // fprintf(stderr, "%d)",i);
            quat_init(
                &truth, 
                (float)record_buffer.ref_quat[0], 
                (float)record_buffer.ref_quat[1], 
                (float)record_buffer.ref_quat[2], 
                (float)record_buffer.ref_quat[3] 
            );
            vec3_init(
                &gyro_data,
                (float)record_buffer.gyro[0],
                (float)record_buffer.gyro[1],
                (float)record_buffer.gyro[2]
            );
            vec3_init(
                &accel_data,
                (float)record_buffer.accel[0],
                (float)record_buffer.accel[1],
                (float)record_buffer.accel[2]
            );

            my_MahonyAHRSupdateIMU(&mahony, &gyro_data, &accel_data);
            if(quat_is_finite(&truth)){
                bool ok = quat_calc_inclination_errro(mahony.est, &truth, &rms_val);
                if(ok){
                    rms_sum += (double)(rms_val*rms_val);
                    valid_entries++;
                }
            }            
            // zoro_print_record(&record_buffer);
        }
        else{
            zoro_print_error(err);
            // zoro_print_record(&record_buffer);
            fclose(fptr);
            return 1;
        }

    }

    printf("rmse for default: %f\n", sqrt(rms_sum/(double)valid_entries));
    printf("valid entries: %d\n", valid_entries);
    #define RAD_TO_DEG (180.0 / 3.14159265358979323846)
    printf("rmse: %f deg\n", sqrt(rms_sum / (double)valid_entries) * RAD_TO_DEG);
    fclose(fptr);
    return 0;

}