#ifndef ANALYSIS_H
#define ANALYSIS_H

#include "filters/my_mahony/MahonyAHRS.h"
#include <stdio.h>


typedef struct{
    mahony_t *mahony;
    float Kp;
    float Ki;
    float sample_freq; 
    double rmse_rad;
    double rmse_deg;
    double err_sqr_sum;
    int valid_entries;
}mahony_trial_t;

typedef struct{
    mahony_trial_t *trial;
    double rmse_sum;
    int num_files;
    double rmse_min_in_each_file;
}trial_data_t;

void an_run_mahony_trial(FILE *fptr, mahony_trial_t *mahony_trial_arr);
void an_run_dataset(const char * const * trial_paths, int num_files);
void trial_init(mahony_trial_t *trial, mahony_t *mahony);


#endif