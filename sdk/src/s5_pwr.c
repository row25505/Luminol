/* Luminol Core Power / Sleep Primitives (S5SysSvc v4)
 *
 * Wraps verified MC801 V2.90 Eco/Standby/Sleep firmware routines with runtime
 * 16-bit Thumb prologue fingerprint verification and native safety gates.
 *   - Standby mode (S5_PWR_MODE_STANDBY) stops Eco Timer #1, marks
 *     ECO_STATE_MON_OFF (2) with state[1]!=0 before blanking LCD/EVF for native
 *     S1 wake, and enters LiveView standby (task 0x76 msg 0x17) while keeping
 *     Wi-Fi/BLE and CPU3 Linux alive.
 *   - s5_pwr_keep_awake(1) skips s5_fw_eco_timer_reset() while in standby so
 *     periodic network keep-alive does NOT wake the screen or CMOS.
 *   - Tracks plugin standby ownership (PC-first) and wakes on plugin unload.
 */
#include "s5_pwr_abi.h"
#include "s5_sdk.h"
#include "s5_sync.h"
#include "s5_plugin_abi.h"
#include "s5_ui_abi.h"
#include "s5_key_abi.h"
#include "common/s5_bits.h"

#define ECO_STATE_MON_OFF       2u
#define ECO_STATE_PRE_MON_OFF   3u
#define ECO_STATE_DELAY_5S      4u
#define ECO_STATE_SLEEP_COMMIT  5u
#define ECO_STATE_SLEEP_PREP    7u
#define ECO_CAN_SLEEP_MODE      9u
#define PHYS_PWR_SW_ON_BIT      0x00000001u

static S5TaskMutex s_pwr_lock     = S5_TASK_MUTEX_INIT;
static uint8_t     s_fp_checked   = 0u;
static uint8_t     s_fp_ok        = 0u;
static int32_t     s_standby_owner = -1;

#ifdef S5_HOST_TEST
static int     s_test_fp_ok        = 1;
static int32_t s_test_caller_owner = -1;
static int     s_test_owner_set    = 0;

void s5_pwr_test_reset(void) {
    s5_mutex_init(&s_pwr_lock);
    s_fp_checked        = 0u;
    s_fp_ok             = 0u;
    s_standby_owner     = -1;
    s_test_fp_ok        = 1;
    s_test_caller_owner = -1;
    s_test_owner_set    = 0;
}

void s5_pwr_test_set_fp_ok(int ok) {
    s_test_fp_ok = ok ? 1 : 0;
    s_fp_ok      = (uint8_t)s_test_fp_ok;
    __atomic_store_n(&s_fp_checked, 1u, __ATOMIC_RELEASE);
}

void s5_pwr_test_set_caller_owner(int32_t slot) {
    s_test_caller_owner = slot;
    s_test_owner_set    = 1;
}
#endif

void s5_pwr_init(void) {
    s5_mutex_init(&s_pwr_lock);
    s_fp_ok         = 0u;
    s_standby_owner = -1;
    __atomic_store_n(&s_fp_checked, 0u, __ATOMIC_RELEASE);
}

#ifndef S5_HOST_TEST
static int pwr_fp_match(uint32_t addr, uint16_t hw0, uint16_t hw1) {
    const volatile uint16_t *p = (const volatile uint16_t *)(uintptr_t)addr;
    return (p[0] == hw0 && p[1] == hw1) ? 1 : 0;
}
#endif

static int pwr_check_fp(void) {
#ifdef S5_HOST_TEST
    if (__atomic_load_n(&s_fp_checked, __ATOMIC_ACQUIRE))
        return (int)s_fp_ok;
    s_fp_ok = (uint8_t)(s_test_fp_ok ? 1u : 0u);
    __atomic_store_n(&s_fp_checked, 1u, __ATOMIC_RELEASE);
    return (int)s_fp_ok;
#else
    if (__atomic_load_n(&s_fp_checked, __ATOMIC_ACQUIRE))
        return (int)s_fp_ok;
    int ok = 1;
    if (!pwr_fp_match(0x06844862u, 0xB570u, 0x460Du)) ok = 0; /* eco_can_sleep */
    if (!pwr_fp_match(0x068449A6u, 0xB570u, 0xF667u)) ok = 0; /* eco_fsm_step */
    if (!pwr_fp_match(0x06844BEEu, 0x49EFu, 0x2007u)) ok = 0; /* eco_ps_lvf_sleep */
    if (!pwr_fp_match(0x06844CCAu, 0x49B8u, 0x2000u)) ok = 0; /* eco_is_mon_off */
    if (!pwr_fp_match(0x06844DD4u, 0xB570u, 0x4D75u)) ok = 0; /* eco_timer_reset */
    if (!pwr_fp_match(0x06844F66u, 0x2100u, 0x2009u)) ok = 0; /* eco_key_sleep_req */
    if (!pwr_fp_match(0x06842A8Eu, 0x2800u, 0xB510u)) ok = 0; /* eco_timer_stop */
    if (!pwr_fp_match(0x066ABCDCu, 0xF7FFu, 0xBB75u)) ok = 0; /* eco_busy_check */
    if (!pwr_fp_match(0x066AE118u, 0xB510u, 0x4CA2u)) ok = 0; /* disp_mon_off_set */
    if (!pwr_fp_match(0x0667B842u, 0xB51Fu, 0x488Eu)) ok = 0; /* lv_standby_enter */
    if (!pwr_fp_match(0x066BE4AEu, 0xF184u, 0xBCB3u)) ok = 0; /* eco_5min_reset */
    if (!pwr_fp_match(0x066BFD22u, 0x48FEu, 0x6A81u)) ok = 0; /* phys_key_gate */
    s_fp_ok = (uint8_t)(ok ? 1u : 0u);
    __atomic_store_n(&s_fp_checked, 1u, __ATOMIC_RELEASE);
    return ok;
#endif
}

static int32_t pwr_resolve_caller_owner(uintptr_t ret_pc) {
#ifdef S5_HOST_TEST
    if (s_test_owner_set)
        return s_test_caller_owner;
#endif
    return s5_plugin_find_owner_by_pc(ret_pc & ~(uintptr_t)1u);
}

static int pwr_wake_standby_locked(void) {
    if (!pwr_check_fp())
        return S5_PWR_ERR_FP;
    if ((S5_VAR_PHYS_PWR_SW & PHYS_PWR_SW_ON_BIT) == 0u || S5_VAR_POFF_REASON != 0u)
        return S5_PWR_ERR_POFF;

    uint32_t eco_st = (uint32_t)S5_VAR_ECO_STATE[0];
    if (eco_st == ECO_STATE_SLEEP_COMMIT || eco_st == ECO_STATE_SLEEP_PREP)
        return S5_PWR_ERR_ALREADY;

    if (s5_fw_eco_is_mon_off() != 0u) {
        if (s5_fw_eco_busy_check() != 0u)
            return S5_PWR_ERR_BUSY;
        s5_fw_eco_timer_reset();
        if (s5_fw_eco_is_mon_off() != 0u)
            return S5_PWR_ERR_BUSY;
    }
    s_standby_owner = -1;
    return S5_PWR_OK;
}

int s5_pwr_sleep(uint32_t mode, uint32_t flags) {
    uintptr_t caller_pc = (uintptr_t)__builtin_return_address(0);
    if (mode > S5_PWR_MODE_SLEEP_5S || flags != 0u)
        return S5_PWR_ERR_INVAL;

    int rc = S5_PWR_OK;
    s5_mutex_lock(&s_pwr_lock);
    if (!pwr_check_fp()) {
        rc = S5_PWR_ERR_FP;
        goto out;
    }
    if (s5_ui_is_open()) {
        rc = S5_PWR_ERR_UI_OPEN;
        goto out;
    }
    if ((S5_VAR_PHYS_PWR_SW & PHYS_PWR_SW_ON_BIT) == 0u || S5_VAR_POFF_REASON != 0u) {
        rc = S5_PWR_ERR_POFF;
        goto out;
    }

    uint32_t eco_st = (uint32_t)S5_VAR_ECO_STATE[0];
    if (eco_st == ECO_STATE_SLEEP_COMMIT || eco_st == ECO_STATE_SLEEP_PREP) {
        rc = S5_PWR_ERR_ALREADY;
        goto out;
    }
    if (eco_st == ECO_STATE_PRE_MON_OFF) {
        rc = S5_PWR_ERR_BUSY;
        goto out;
    }
    if (eco_st == ECO_STATE_DELAY_5S) {
        rc = (mode == S5_PWR_MODE_SLEEP_5S) ? S5_PWR_ERR_ALREADY : S5_PWR_ERR_BUSY;
        goto out;
    }

    /* Idempotent standby check BEFORE LiveView/gate checks because display is already off */
    if (mode == S5_PWR_MODE_STANDBY && s5_fw_eco_is_mon_off() != 0u) {
        s5_fw_eco_timer_stop(1u);
        if (s_standby_owner < 0)
            s_standby_owner = pwr_resolve_caller_owner(caller_pc);
        goto out;
    }

    if (!s5_is_live_shooting_view()) {
        rc = S5_PWR_ERR_NOT_LV;
        goto out;
    }
    if (s5_fw_eco_busy_check() != 0u) {
        rc = S5_PWR_ERR_BUSY;
        goto out;
    }
    if (s5_fw_eco_can_sleep(ECO_CAN_SLEEP_MODE, 0u) != ECO_CAN_SLEEP_MODE) {
        rc = S5_PWR_ERR_BLOCKED;
        goto out;
    }

    if (mode == S5_PWR_MODE_STANDBY) {
        s5_fw_eco_timer_stop(1u);
        /* Mark ECO_STATE_MON_OFF before blanking display so concurrent wake sees mon_off==1 */
        if (S5_VAR_ECO_STATE[1] == 0u)
            S5_VAR_ECO_STATE[1] = 1u;
        S5_VAR_ECO_STATE[0] = ECO_STATE_MON_OFF;
        s5_dmb_sy();
        s_standby_owner = pwr_resolve_caller_owner(caller_pc);
        s5_fw_disp_mon_off_set(1u, 2u);
        s5_fw_lv_standby_enter();
    } else if (mode == S5_PWR_MODE_SLEEP_IMM) {
        s_standby_owner = -1;
        s5_fw_eco_ps_lvf_sleep();
    } else {
        s_standby_owner = -1;
        s5_fw_eco_key_sleep_req();
    }

out:
    s5_mutex_unlock(&s_pwr_lock);
    return rc;
}

int s5_pwr_wake_standby(void) {
    s5_mutex_lock(&s_pwr_lock);
    int rc = pwr_wake_standby_locked();
    s5_mutex_unlock(&s_pwr_lock);
    return rc;
}

void s5_pwr_release_owner(int32_t owner_slot) {
    if (owner_slot < 0)
        return;
    s5_mutex_lock(&s_pwr_lock);
    if (s_standby_owner == owner_slot) {
        s_standby_owner = -1;
        (void)pwr_wake_standby_locked();
    }
    s5_mutex_unlock(&s_pwr_lock);
}

void s5_pwr_keep_awake(int preserve_standby) {
    s5_mutex_lock(&s_pwr_lock);
    if (!pwr_check_fp())
        goto out;
    if ((S5_VAR_PHYS_PWR_SW & PHYS_PWR_SW_ON_BIT) == 0u || S5_VAR_POFF_REASON != 0u)
        goto out;
    if (s5_fw_phys_key_gate() != 0)
        goto out;

    if (preserve_standby && s5_fw_eco_is_mon_off() != 0u) {
        /* NEVER call s5_fw_eco_timer_reset() in standby — it wakes LCD/EVF & LiveView! */
        s5_fw_eco_timer_stop(1u);
        s5_fw_eco_5min_reset();
    } else {
        s_standby_owner = -1;
        s5_fw_eco_timer_reset();
        s5_fw_eco_5min_reset();
    }

out:
    s5_mutex_unlock(&s_pwr_lock);
}

int s5_pwr_get_state(S5PwrState *out_state) {
    if (!out_state)
        return S5_PWR_ERR_INVAL;
    out_state->fp_ok       = 0u;
    out_state->in_standby  = 0u;
    out_state->eco_state   = 0u;
    out_state->can_standby = 0u;

    uint8_t fp     = (uint8_t)(pwr_check_fp() ? 1u : 0u);
    uint8_t eco_st = S5_VAR_ECO_STATE[0];
    uint8_t in_stb = (fp && s5_fw_eco_is_mon_off() != 0u) ? 1u : 0u;

    out_state->fp_ok      = fp;
    out_state->eco_state  = eco_st;
    out_state->in_standby = in_stb;

    if (fp && !s5_ui_is_open() &&
        (S5_VAR_PHYS_PWR_SW & PHYS_PWR_SW_ON_BIT) != 0u &&
        S5_VAR_POFF_REASON == 0u &&
        eco_st != ECO_STATE_PRE_MON_OFF &&
        eco_st != ECO_STATE_DELAY_5S &&
        eco_st != ECO_STATE_SLEEP_COMMIT &&
        eco_st != ECO_STATE_SLEEP_PREP) {
        if (in_stb ||
            (s5_is_live_shooting_view() &&
             s5_fw_eco_busy_check() == 0u &&
             s5_fw_eco_can_sleep(ECO_CAN_SLEEP_MODE, 0u) == ECO_CAN_SLEEP_MODE)) {
            out_state->can_standby = 1u;
        }
    }
    return S5_PWR_OK;
}
