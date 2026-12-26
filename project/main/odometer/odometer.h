#pragma once
#include <stdint.h>
#include <stdbool.h>

void odometer_init(void);
void odometer_add_meters(uint32_t meters);
void odometer_periodic_save(void);
void odometer_force_save(void);
void odometer_reset(void);
bool odometer_set_meters(uint64_t meters);   // saves it at once; false if that failed

uint64_t odometer_get_meters(void);
double odometer_get_miles(void);