/* Calibration in flash. Needs a partition table with an "nvs" part of 64 KB (firmware/2_calibrate/partitions.csv). */
#ifndef STORE_H
#define STORE_H

#include <stdbool.h>
#include "calib.h"

bool store_init(void);                              /* never erases anything */
bool store_load(int axis, cal_data_t *d);
/* Stalls both cores for a moment: motors off first. Reads back what it wrote. */
bool store_save(int axis, const cal_data_t *d);

#endif
