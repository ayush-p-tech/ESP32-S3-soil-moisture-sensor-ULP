#include <stdint.h>
#include <stdbool.h>
#include "hal/adc_types.h"
#include "ulp_riscv.h"
#include "ulp_riscv_utils.h"
#include "ulp_riscv_gpio.h"
#include "ulp_riscv_adc_ulp_core.h"

#define WAKE_NONE      0
#define WAKE_DRY       1
#define WAKE_WET       2
#define WAKE_HEARTBEAT 3

volatile uint32_t adc_channel      = 3;
volatile uint32_t power_pin        = 5;
volatile uint32_t settle_ms        = 50;
volatile int32_t  raw_dry          = 3000;
volatile int32_t  raw_wet          = 1300;
volatile int32_t  dry_pct          = 30;
volatile int32_t  wet_pct          = 40;
volatile uint32_t dry_required     = 3;
volatile uint32_t notify_wet       = 1;
volatile uint32_t heartbeat_period = 0;

volatile uint32_t armed         = 1;  
volatile uint32_t dry_count     = 0;
volatile uint32_t heartbeat_ctr = 0;
volatile uint32_t wake_reason   = WAKE_NONE;
volatile int32_t  last_raw      = 0;
volatile int32_t  last_pct      = 0;
volatile uint32_t valid_samples = 0;
volatile uint32_t total_samples = 0;

int main(void)
{
    total_samples++;

    ulp_riscv_gpio_output_level((gpio_num_t)power_pin, 1);
    ulp_riscv_delay_cycles(settle_ms * ULP_RISCV_CYCLES_PER_MS);

    int32_t sum = 0;
    for (int i = 0; i < 8; i++) {
        sum += ulp_riscv_adc_read_channel(ADC_UNIT_1, (int)adc_channel);
    }

    ulp_riscv_gpio_output_level((gpio_num_t)power_pin, 0);

    int32_t raw  = sum / 8;
    int32_t span = raw_dry - raw_wet;
    if (span == 0) {
        return 0;   /* bad calibration, main CPU also asserts this */
    }

    int32_t pct = ((raw_dry - raw) * 100) / span;
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;

    last_raw = raw;
    last_pct = pct;
    valid_samples++;

    uint32_t reason = WAKE_NONE;

    if (armed) {
        if (pct <= dry_pct) {
            if (++dry_count >= dry_required) {
                dry_count = 0;
                armed = 0;
                reason = WAKE_DRY;
            }
        } else {
            dry_count = 0;
        }
    } else if (pct >= wet_pct) {
        armed = 1;
        dry_count = 0;
        if (notify_wet) {
            reason = WAKE_WET;
        }
    }

    if (reason != WAKE_NONE) {
        heartbeat_ctr = 0;
    } else if (heartbeat_period > 0) {
        if (++heartbeat_ctr >= heartbeat_period) {
            heartbeat_ctr = 0;
            reason = WAKE_HEARTBEAT;
        }
    }

    if (reason != WAKE_NONE) {
        wake_reason = reason;
        ulp_riscv_wakeup_main_processor();
    }

    return 0;
}
