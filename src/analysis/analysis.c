#include "analysis.h"
#include "filters/my_mahony/MahonyAHRS.h"
#include "math/quaternion.h"
#include "zoro/zoro.h"
#include <stdint.h>
#include <stdio.h>

#define RAD_TO_DEG (180.0 / 3.14159265358979323846)
#define kp_arr_size 7
#define ki_arr_size 8
#define mahony_arr_size kp_arr_size*ki_arr_size

static bool an_calc_rms_record_mahony(mahony_t *mahony, zoro_record_t *record, FILE *fptr, double* result){
    assert(mahony != NULL && record != NULL && fptr != NULL && result != NULL);
    
    quaternion_t truth;
    vec3_t gyro, accel;

    zoro_init_truth(record, &truth);
    zoro_init_vec3(record, &gyro, SENSOR_GYRO);
    zoro_init_vec3(record, &accel, SENSOR_ACCEL);
    bool ok;
    float some;
    my_MahonyAHRSupdateIMU(mahony, &gyro, &accel);
    if(quat_is_finite(&truth)){
        ok = quat_calc_inclination_errro(mahony->est, &truth, &some);
        *result = (double)some;
        return ok;
        
    }            
    return false;
}

// static void print_mahony_trial_info(mahony_trial_t *trial){
//     fprintf(stdout, "Trial info:\n");
//     // fprintf(stdout, "trial data path: %s\n", trial->path);
//     fprintf(stdout, "Kp: %f, Ki: %f, sample freq: %f\n", (double)trial->Kp, (double)trial->Ki, (double)trial->sample_freq);
//     fprintf(stdout, "RMSE in radian: %f, RMSE in degrees: %f\n", trial->rmse_rad, trial->rmse_deg);
// }

void trial_init(mahony_trial_t *trial, mahony_t *mahony){
    trial->sample_freq = mahony->sample_freq;
    trial->mahony = mahony;
    trial->Ki = mahony->twoKi/2.0f;
    trial->Kp = mahony->twoKp/2.0f;
    trial->err_sqr_sum = 0;
    trial->valid_entries = 0;
}


static void trial_calc_rmse(mahony_trial_t * trial){
    trial->rmse_rad = sqrt(trial->err_sqr_sum/trial->valid_entries);
    trial->rmse_deg = trial->rmse_rad * RAD_TO_DEG;
}

void an_run_mahony_trial(FILE *fptr, mahony_trial_t *mahony_trial_arr){


    zoro_header_t zr_header;

    zoro_pupolate_header(&zr_header, fptr);
    // zoro_print_header(&zr_header);

    float kp_arr[kp_arr_size] = {0.05f, 0.1f, 0.5f, 1.0f, 2.0f, 5.0f, 10.0f};
    float ki_arr[ki_arr_size] = {0.0f, 0.001f, 0.005f, 0.01f, 0.1f, 0.2f, 0.5f, 1.0f};

    // float kp_arr[kp_arr_size] = {0.5f};
    // float ki_arr[ki_arr_size] = {0.0f};
    quaternion_t quat_arr[mahony_arr_size];
    mahony_t mahony_arr[mahony_arr_size];

    // initialize the valiables
    int index = 0;
    for(int i=0; i<kp_arr_size; i++){
        for(int j=0; j<ki_arr_size; j++){
            // NOTE: sample freq is set to 0.0f because it will break things if not
            // reset when actually reading the file
            mahony_init(
                &mahony_arr[index], 
                &quat_arr[index], 
                kp_arr[i], 
                ki_arr[j], 
                (float)zr_header.sample_rate_hz
            );
            trial_init(&mahony_trial_arr[index], &mahony_arr[index]);
            index++;
        }
    }

    int trial_size = (int)zr_header.n_samples;
    zoro_record_t zr_record;
    double err_record = 0.0;
    bool ok;
    // calculate err_sum_sq and valid entries for each if the trial on the same record 
    for(int i=0; i<trial_size; i++){

        zoro_error_t zr_err = zoro_populate_record(&zr_record, fptr);
        if(zr_err != ZR_NO_ERROR){
            fclose(fptr);
            fprintf(stdout, "error reading the file");
            return;
        }
        for(int j=0; j<mahony_arr_size; j++){

            ok = an_calc_rms_record_mahony(
                mahony_trial_arr[j].mahony, 
                &zr_record,
                fptr,
                &err_record
            );
            if(ok){
                mahony_trial_arr[j].err_sqr_sum += err_record*err_record;
                mahony_trial_arr[j].valid_entries++;
            }
        }
    }

    // calcualte the rmse_rad and rmse_deg
    for(int i=0; i<mahony_arr_size; i++){
        trial_calc_rmse(&mahony_trial_arr[i]);
        // printf("%d)", i);
        // print_mahony_trial_info(&mahony_trial_arr[i]);
        // printf("----------------------------------\n");
    }
}


static mahony_trial_t get_min_rmse(mahony_trial_t *trial_arr, int arr_size){
    mahony_trial_t trial;
    double min = trial_arr[0].rmse_deg;
    for(int i=1; i<arr_size; i++){
        if(min>trial_arr[i].rmse_deg){
            min = trial_arr[i].rmse_deg;
            trial = trial_arr[i];
        }
    }
    return trial;
}
void an_run_dataset(const char * const *trial_paths, int num_files){
    mahony_trial_t mahony_trial_arr[mahony_arr_size];
    trial_data_t trial_data_arr[mahony_arr_size];
    trial_data_t min_rmse_arr[num_files];

    // double min_rmse_sum = 0;
    mahony_trial_t temp;
    // init trial_data
    for(int i=0; i<mahony_arr_size; i++){
        trial_data_arr[i].num_files = num_files;
        trial_data_arr[i].trial = &mahony_trial_arr[i];
        trial_data_arr[i].rmse_sum = 0;
    }
    // double rmse_arr[mahony_arr_size];
    for(int i=0; i<num_files; i++){
        const char* filepath = trial_paths[i];
        FILE *fptr = fopen(filepath, "rb");
        if(fptr == NULL){
            printf("Could not open file, trial failed\n");
            return;
        }
        an_run_mahony_trial(fptr, mahony_trial_arr);
        // after each trial get the get the trial with minimum rmse val
        temp = get_min_rmse(mahony_trial_arr, mahony_arr_size);
        min_rmse_arr[i].trial = &temp;
        min_rmse_arr[i].rmse_min_in_each_file = min_rmse_arr[i].trial->rmse_deg;

        for(int j=0; j<mahony_arr_size; j++){
            trial_data_arr[j].rmse_sum += trial_data_arr[j].trial->rmse_deg;
        }
        fclose(fptr);
    }

    double average;
    for(int i=0; i<mahony_arr_size; i++){
        average = trial_data_arr[i].rmse_sum/num_files;
        printf("%d)average rmse for each value:\n", (i+1));
        printf("Kp: %f, Ki: %f, average rmse: %f\n", 
        (double)trial_data_arr[i].trial->Kp, (double)trial_data_arr[i].trial->Ki, average);
    }

    for(int i=0; i<num_files; i++){
        printf("%d)tuning values for each trial minimum\n", (i+1));
        printf("Kp: %f, Ki: %f, rmse: %f\n", 
        (double)min_rmse_arr[i].trial->Kp, (double)min_rmse_arr[i].trial->Ki, min_rmse_arr[i].rmse_min_in_each_file);
    }
}