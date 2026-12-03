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


// static mahony_trial_t get_min_rmse(mahony_trial_t *trial_arr, int arr_size){
//     mahony_trial_t trial;
//     double min = trial_arr[0].rmse_deg;
//     for(int i=1; i<arr_size; i++){
//         if(min>trial_arr[i].rmse_deg){
//             min = trial_arr[i].rmse_deg;
//             trial = trial_arr[i];
//         }
//     }
//     return trial;
// }
#define MAX_FILES 64

void an_run_dataset(const char * const *trial_paths, int num_files){
    assert(trial_paths != NULL && num_files > 0 && num_files <= MAX_FILES);

    mahony_trial_t mahony_trial_arr[mahony_arr_size];

    // per combination: sum and count over files that produced a valid RMSE
    double rmse_sum[mahony_arr_size];
    int    rmse_count[mahony_arr_size];
    for(int j=0; j<mahony_arr_size; j++){
        rmse_sum[j] = 0.0;
        rmse_count[j] = 0;
    }

    // per file: best combination, stored BY VALUE (no pointers to reused memory)
    float  best_kp[MAX_FILES];
    float  best_ki[MAX_FILES];
    double best_rmse[MAX_FILES];
    bool   file_ok[MAX_FILES];

    for(int i=0; i<num_files; i++){
        file_ok[i] = false;
        const char *filepath = trial_paths[i];
        FILE *fptr = fopen(filepath, "rb");
        if(fptr == NULL){
            printf("WARNING: could not open %s, skipping\n", filepath);
            continue;   // one bad file shouldn't throw away the whole run
        }

        // mark every result invalid before the run: a combination that fails
        // to produce an RMSE stays NaN instead of keeping last file's value
        for(int j=0; j<mahony_arr_size; j++){
            mahony_trial_arr[j].rmse_deg = (double)NAN;
        }

        an_run_mahony_trial(fptr, mahony_trial_arr);
        fclose(fptr);

        // accumulate valid results, and find this file's best combination
        int best_j = -1;
        for(int j=0; j<mahony_arr_size; j++){
            double r = mahony_trial_arr[j].rmse_deg;
            if(!isfinite(r) || r <= 0.0){ continue; }   // no valid entries / failed run

            rmse_sum[j] += r;
            rmse_count[j]++;

            if(best_j < 0 || r < mahony_trial_arr[best_j].rmse_deg){
                best_j = j;
            }
        }

        if(best_j < 0){
            printf("WARNING: %s produced no valid RMSE for any combination, excluded\n", filepath);
            continue;
        }

        file_ok[i]   = true;
        best_kp[i]   = mahony_trial_arr[best_j].Kp;
        best_ki[i]   = mahony_trial_arr[best_j].Ki;
        best_rmse[i] = mahony_trial_arr[best_j].rmse_deg;
    }

    // averages: Kp/Ki labels read from the CURRENT combination
    for(int j=0; j<mahony_arr_size; j++){
        printf("%d) Kp: %f, Ki: %f, ", (j+1),
               (double)mahony_trial_arr[j].Kp, (double)mahony_trial_arr[j].Ki);
        if(rmse_count[j] == 0){
            printf("average rmse: n/a (no valid trials)\n");
        } else {
            printf("average rmse: %f deg over %d trials\n",
                   rmse_sum[j] / (double)rmse_count[j], rmse_count[j]);
        }
    }

    // per-file best
    for(int i=0; i<num_files; i++){
        if(!file_ok[i]){
            printf("%d) %s: excluded\n", (i+1), trial_paths[i]);
            continue;
        }
        printf("%d) %s: best Kp: %f, Ki: %f, rmse: %f deg\n", (i+1), trial_paths[i],
               (double)best_kp[i], (double)best_ki[i], best_rmse[i]);
    }
}