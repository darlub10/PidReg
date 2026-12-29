/**
 * @file fake_nvm_param.h
 * @brief In-memory fake of the nvm_param persistence layer for host tests.
 *
 * Implements the subset of nvm_param used by config_store.c with the
 * same semantics (absent key -> ESP_ERR_NVS_NOT_FOUND, blob magic/
 * version stamping + validation on load). Tests preload state through
 * the fake_* setters BEFORE config_store_init() (which is one-shot per
 * process, hence one test binary per load scenario) and inspect what
 * config_store persisted through the fake_nvm_blob() accessors.
 */

#ifndef FAKE_NVM_PARAM_H
#define FAKE_NVM_PARAM_H

#include <stdbool.h>
#include <stdint.h>

#include "nvm_param.h"

void fake_nvm_reset(void);

/* Legacy per-key preloads (simulate a pre-blob device). */
void fake_nvm_set_legacy_points(const regulation_point_t points[MAX_POINTS]);
void fake_nvm_set_legacy_point_params(int temp_c, int time_min);
void fake_nvm_set_legacy_mode(uint8_t mode);
void fake_nvm_set_legacy_pid(float kp, float ki, float kd);
void fake_nvm_set_legacy_pwm(uint32_t cycle_sec, uint8_t step_percent);

/* Blob preloads. fake_nvm_set_blob stamps magic/version exactly like
 * the real nvm_save_config_blob(); fake_nvm_set_blob_raw stores the
 * struct verbatim (for invalid-blob fallback tests). */
void fake_nvm_set_blob(const nvm_config_blob_t *blob);
void fake_nvm_set_blob_raw(const nvm_config_blob_t *blob);

/* Post-run inspection of what config_store persisted. */
bool fake_nvm_blob_present(void);
const nvm_config_blob_t *fake_nvm_blob(void);
int fake_nvm_blob_save_count(void);

#endif /* FAKE_NVM_PARAM_H */
