/*
 * SPDX-FileCopyrightText: 2025 The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

/* Entry points of /odm/lib64/libaacvibrator.so used by this HAL. */

#pragma once

#include <stdint.h>

extern "C" {
int aac_vibra_init(uint32_t* deviceType);
/* Gain register = amplitude >> 1. */
int aac_vibra_setAmplitude(uint8_t amplitude);
int aac_vibra_dynamic_scale(uint8_t scale);
/* *index == -1 stops everything. */
int aac_vibra_stop(int32_t* index);
}

/* The looper_* calls below return the duration in ms, or < 0 on error. */
void aac_vibra_looper_start();
/* amplitude is applied through aac_vibra_dynamic_scale(). */
int32_t aac_vibra_looper_post(const int32_t* pattern, int32_t patternLen, int32_t intervalMs,
                              int32_t loopNum, int32_t amplitude, int32_t freq);
bool aac_vibra_looper_stopPerformHe();
int32_t aac_vibra_looper_on(uint32_t timeoutMs);
int32_t aac_vibra_looper_prebaked_effect(uint32_t effectId, int32_t strength);
/* 4 x {time ms, intensity 0..100, freq Hz}; dataLen counts ints. */
int32_t aac_vibra_looper_envelope(const int32_t* envelope, uint32_t dataLen, bool fastFlag);
