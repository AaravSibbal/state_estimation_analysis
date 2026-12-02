#include "analysis/analysis.h"
#include <stdio.h>
// typedef struct{
//     int trail_num;
//     float avg_error
// };

int main(void){
// data\01_undisturbed_slow_rotation_A(2).zoro
    static const char *trial_paths[] = {
        "data/01_undisturbed_slow_rotation_A(2).zoro",
        "data/02_undisturbed_slow_rotation_B.zoro",
        "data/03_undisturbed_slow_rotation_C.zoro",
        "data/04_undisturbed_slow_rotation_with_breaks_A.zoro",
        "data/05_undisturbed_slow_rotation_with_breaks_B.zoro",
        "data/06_undisturbed_fast_rotation_A.zoro",
        "data/07_undisturbed_fast_rotation_B.zoro",
        "data/08_undisturbed_fast_rotation_with_breaks_A.zoro",
        "data/09_undisturbed_fast_rotation_with_breaks_B.zoro",
        "data/10_undisturbed_slow_translation_A.zoro",
        "data/11_undisturbed_slow_translation_B.zoro",
        "data/12_undisturbed_slow_translation_C.zoro",
        "data/13_undisturbed_slow_translation_with_breaks_A(1).zoro",
        "data/13_undisturbed_slow_translation_with_breaks_A.zoro",
        "data/15_undisturbed_fast_translation_A.zoro",
        "data/16_undisturbed_fast_translation_B.zoro",
        "data/17_undisturbed_fast_translation_with_breaks_A.zoro",
        "data/18_undisturbed_fast_translation_with_breaks_B.zoro",
        "data/19_undisturbed_slow_combined_240s.zoro",
        "data/20_undisturbed_slow_combined_360s.zoro",
        "data/21_undisturbed_fast_combined.zoro",
        "data/22_undisturbed_fast_combined_240s.zoro",
        "data/23_undisturbed_fast_combined_360s.zoro",
        "data/24_disturbed_tapping_A.zoro",
        "data/25_disturbed_tapping_B.zoro",
        "data/26_disturbed_phone_vibration_A.zoro",
        "data/27_disturbed_phone_vibration_B.zoro",
        "data/28_disturbed_stationary_magnet_A.zoro",
        "data/29_disturbed_stationary_magnet_B.zoro",
        "data/30_disturbed_stationary_magnet_C.zoro",
        "data/31_disturbed_stationary_magnet_D.zoro",
        "data/32_disturbed_attached_magnet_1cm.zoro",
        "data/33_disturbed_attached_magnet_2cm.zoro",
        "data/34_disturbed_attached_magnet_3cm.zoro",
        "data/35_disturbed_attached_magnet_4cm.zoro",
        "data/36_disturbed_attached_magnet_5cm.zoro",
        "data/37_disturbed_office_A.zoro",
        "data/38_disturbed_office_B.zoro",
        "data/39_disturbed_mixed.zoro",
    };

    an_run_dataset(trial_paths, 39);
    return 0;

}