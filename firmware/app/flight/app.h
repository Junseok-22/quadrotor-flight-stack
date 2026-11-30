#ifndef APP_H
#define APP_H
/* What the flight firmware's main module exposes to the command shell. */
#include <stdbool.h>

void app_set_stress(bool on);
bool app_stress(void);
void app_print_sensors(void); /* latest IMU and barometer lines */
void app_print_stats(void);   /* console and sensor-bus counters */

#endif /* APP_H */
