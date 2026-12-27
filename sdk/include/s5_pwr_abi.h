#ifndef S5_PWR_ABI_H
#define S5_PWR_ABI_H

#include <stdint.h>

/* ============================================================================
 * Luminol Core Power / Sleep API (exposed via S5SysSvc v4)
 *
 * Modes:
 *   - S5_PWR_MODE_STANDBY   : Soft LCD/EVF off + LiveView/CMOS standby.
 *                             Keeps RTOS, CPU3 Linux, Wi-Fi/BLE, and SD alive.
 *                             Half-press shutter (S1) or key wakes in ms.
 *   - S5_PWR_MODE_SLEEP_IMM : Native Power-Save LVF immediate dram_sleep.
 *   - S5_PWR_MODE_SLEEP_5S  : Native 5s cancellable delay dram_sleep.
 * ============================================================================ */

#define S5_PWR_MODE_STANDBY   0u
#define S5_PWR_MODE_SLEEP_IMM 1u
#define S5_PWR_MODE_SLEEP_5S  2u

#define S5_PWR_OK             0
#define S5_PWR_ERR_INVAL      (-1)
#define S5_PWR_ERR_FP         (-2)
#define S5_PWR_ERR_UI_OPEN    (-3)
#define S5_PWR_ERR_NOT_LV     (-4)
#define S5_PWR_ERR_POFF       (-5)
#define S5_PWR_ERR_ALREADY    (-6)
#define S5_PWR_ERR_BUSY       (-7)
#define S5_PWR_ERR_BLOCKED    (-8)

typedef struct {
    uint8_t fp_ok;
    uint8_t in_standby;
    uint8_t eco_state;
    uint8_t can_standby;
} S5PwrState;

/* Task-context ONLY: NEVER call s5_pwr_sleep / s5_pwr_wake_standby / s5_pwr_keep_awake
 * from an ISR or S5_DEINIT_POWER_OFF! */
void s5_pwr_init(void);
void s5_pwr_release_owner(int32_t owner_slot);
int  s5_pwr_sleep(uint32_t mode, uint32_t flags);
int  s5_pwr_wake_standby(void);
void s5_pwr_keep_awake(int preserve_standby);
int  s5_pwr_get_state(S5PwrState *out_state);

#ifdef S5_HOST_TEST
void s5_pwr_test_reset(void);
void s5_pwr_test_set_fp_ok(int ok);
void s5_pwr_test_set_caller_owner(int32_t slot);
#endif

#endif /* S5_PWR_ABI_H */
