#ifndef IMU_H
#define IMU_H

#include "main.h"
#include "FreeRTOS.h"
#include <stdbool.h>

typedef struct {
    uint32_t sequence;
    uint32_t timestamp_ms;
    float accel_g[3];
    float angular_dps[3];
    float magnitude_g;
} ImuSample;

void Imu_Start(void);
bool Imu_Receive(ImuSample *sample, TickType_t wait_ticks);
bool Imu_GetLatest(ImuSample *sample);
uint32_t Imu_StorageDrops(void);

#endif
