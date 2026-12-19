#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "sdkconfig.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "mqtt_client.h"

#if CONFIG_MODE_ULP
#include "ulp_riscv.h"
#include "ulp_adc.h"
#include "ulp_main.h"
#else
#include "esp_adc/adc_oneshot.h"
#endif

static const char *TAG = "soil_ulp";

#define ADC_GPIO    CONFIG_SOIL_ADC_GPIO
#define ADC_CH      (CONFIG_SOIL_ADC_GPIO - 1)   
#define POWER_GPIO  CONFIG_SOIL_POWER_GPIO

#define PERIOD_US        ((uint64_t)CONFIG_CHECK_PERIOD_S * 1000000ULL)
#define HEARTBEAT_CYCLES ((CONFIG_HEARTBEAT_MIN * 60) / CONFIG_CHECK_PERIOD_S)

_Static_assert(CONFIG_DRY_PCT < CONFIG_WET_PCT, "DRY_PCT must be below WET_PCT");
_Static_assert(CONFIG_SOIL_RAW_DRY != CONFIG_SOIL_RAW_WET, "Calibration values must differ");
_Static_assert(CONFIG_SOIL_ADC_GPIO != CONFIG_SOIL_POWER_GPIO, "ADC and power pins must differ");

enum { REASON_NONE = 0, REASON_DRY = 1, REASON_WET = 2,
       REASON_HEARTBEAT = 3, REASON_BOOT = 4 };

static const char *reason_str(uint32_t r)
{
    switch (r) {
    case REASON_DRY:       return "dry";
    case REASON_WET:       return "wet";
    case REASON_HEARTBEAT: return "heartbeat";
    case REASON_BOOT:      return "boot";
    default:               return "none";
    }
}

static int soil_pct(int raw)
{
    int span = CONFIG_SOIL_RAW_DRY - CONFIG_SOIL_RAW_WET;
    int pct = ((CONFIG_SOIL_RAW_DRY - raw) * 100) / span;
    if (pct < 0)   pct = 0;
    if (pct > 100) pct = 100;
    return pct;
}

// Wi-Fi stuff 

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1
#define MQTT_CONNECTED_BIT BIT2

static EventGroupHandle_t s_evt;
static int s_retry;
static bool s_wifi_inited;
static volatile bool s_want_connection;

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        if (s_want_connection) esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        if (!s_want_connection) return;
        if (s_retry++ < 5) {
            esp_wifi_connect();
        } else {
            xEventGroupSetBits(s_evt, WIFI_FAIL_BIT);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_evt, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init_once(void)
{
    if (s_wifi_inited) return;

    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    s_evt = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_wifi_event, NULL));

    wifi_config_t wc = { 0 };
    strncpy((char *)wc.sta.ssid, CONFIG_WIFI_SSID, sizeof(wc.sta.ssid) - 1);
    strncpy((char *)wc.sta.password, CONFIG_WIFI_PASSWORD, sizeof(wc.sta.password) - 1);
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));

    s_wifi_inited = true;
}

static bool wifi_connect(void)
{
    wifi_init_once();

    xEventGroupClearBits(s_evt, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);
    s_retry = 0;
    s_want_connection = true;
    ESP_ERROR_CHECK(esp_wifi_start());

    EventBits_t bits = xEventGroupWaitBits(s_evt, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE, pdFALSE, pdMS_TO_TICKS(10000));
    return (bits & WIFI_CONNECTED_BIT) != 0;
}

static void wifi_disconnect(void)
{
    s_want_connection = false;
    esp_wifi_stop();
}

// MQTT + Home Assistant stuff

#define STATE_TOPIC "" CONFIG_DEVICE_ID "/state"

#define DEV_BLOCK \
    "\"dev\":{\"ids\":[\"" CONFIG_DEVICE_ID "\"],\"name\":\"" CONFIG_DEVICE_NAME \
    "\",\"mf\":\"DIY\",\"mdl\":\"ESP32-S3 + LM393 soil sensor\"}"

#define TOPIC_DISC_DRY CONFIG_DISCOVERY_PREFIX "/binary_sensor/" CONFIG_DEVICE_ID "/soil_dry/config"
#define TOPIC_DISC_PCT CONFIG_DISCOVERY_PREFIX "/sensor/" CONFIG_DEVICE_ID "/moisture/config"
#define TOPIC_DISC_RAW CONFIG_DISCOVERY_PREFIX "/sensor/" CONFIG_DEVICE_ID "/raw/config"

static const char DISC_DRY[] =
    "{\"name\":\"Soil Dry\",\"uniq_id\":\"" CONFIG_DEVICE_ID "_soil_dry\","
    "\"stat_t\":\"" STATE_TOPIC "\",\"val_tpl\":\"{{ value_json.dry }}\","
    "\"pl_on\":\"ON\",\"pl_off\":\"OFF\"," DEV_BLOCK "}";

static const char DISC_PCT[] =
    "{\"name\":\"Soil Moisture\",\"uniq_id\":\"" CONFIG_DEVICE_ID "_moisture\","
    "\"stat_t\":\"" STATE_TOPIC "\",\"val_tpl\":\"{{ value_json.moisture }}\","
    "\"dev_cla\":\"moisture\",\"unit_of_meas\":\"%\",\"stat_cla\":\"measurement\","
    DEV_BLOCK "}";

static const char DISC_RAW[] =
    "{\"name\":\"Soil Raw ADC\",\"uniq_id\":\"" CONFIG_DEVICE_ID "_raw\","
    "\"stat_t\":\"" STATE_TOPIC "\",\"val_tpl\":\"{{ value_json.raw }}\","
    "\"stat_cla\":\"measurement\",\"ent_cat\":\"diagnostic\"," DEV_BLOCK "}";

static RTC_DATA_ATTR bool s_discovery_sent;
static volatile uint32_t s_sent, s_acked;

static void mqtt_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
        xEventGroupSetBits(s_evt, MQTT_CONNECTED_BIT);
        break;
    case MQTT_EVENT_PUBLISHED:
        s_acked++;
        break;
    default:
        break;
    }
}

static void pub(esp_mqtt_client_handle_t c, const char *topic, const char *payload)
{
    int id = esp_mqtt_client_publish(c, topic, payload, 0, 1 /*QoS1*/, 1 /*retain*/);
    if (id >= 0) s_sent++;
    else ESP_LOGW(TAG, "publish to %s failed", topic);
}

static void mqtt_publish_report(uint32_t reason, int raw, int pct, bool dry)
{
    esp_mqtt_client_config_t mc = {
        .broker.address.uri = CONFIG_MQTT_BROKER_URI,
        .credentials.client_id = CONFIG_DEVICE_ID,
        .credentials.username = (strlen(CONFIG_MQTT_USERNAME) ? CONFIG_MQTT_USERNAME : NULL),
        .credentials.authentication.password =
            (strlen(CONFIG_MQTT_PASSWORD) ? CONFIG_MQTT_PASSWORD : NULL),
    };

    esp_mqtt_client_handle_t c = esp_mqtt_client_init(&mc);
    if (!c) return;

    s_sent = 0;
    s_acked = 0;
    xEventGroupClearBits(s_evt, MQTT_CONNECTED_BIT);
    esp_mqtt_client_register_event(c, ESP_EVENT_ANY_ID, mqtt_event, NULL);
    esp_mqtt_client_start(c);

    EventBits_t bits = xEventGroupWaitBits(s_evt, MQTT_CONNECTED_BIT, pdFALSE, pdFALSE,
                                           pdMS_TO_TICKS(8000));
    if (bits & MQTT_CONNECTED_BIT) {
        if (reason == REASON_BOOT || !s_discovery_sent) {
            pub(c, TOPIC_DISC_DRY, DISC_DRY);
            pub(c, TOPIC_DISC_PCT, DISC_PCT);
            pub(c, TOPIC_DISC_RAW, DISC_RAW);
            s_discovery_sent = true;
        }

        char body[128];
        snprintf(body, sizeof(body),
                 "{\"moisture\":%d,\"raw\":%d,\"dry\":\"%s\",\"reason\":\"%s\"}",
                 pct, raw, dry ? "ON" : "OFF", reason_str(reason));
        pub(c, STATE_TOPIC, body);

        /* Do not sleep before the broker has acknowledged everything. */
        for (int i = 0; i < 250 && s_acked < s_sent; i++) {
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        ESP_LOGI(TAG, "MQTT: %" PRIu32 "/%" PRIu32 " messages acknowledged",
                 (uint32_t)s_acked, (uint32_t)s_sent);
    } else {
        ESP_LOGW(TAG, "MQTT broker connect timed out");
    }

    esp_mqtt_client_disconnect(c);
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_mqtt_client_stop(c);
    esp_mqtt_client_destroy(c);
}

static void report(uint32_t reason, int raw, int pct, bool dry)
{
    ESP_LOGI(TAG, "Report (%s): raw %d, moisture %d%%, dry=%s",
             reason_str(reason), raw, pct, dry ? "yes" : "no");

    if (!wifi_connect()) {
        ESP_LOGW(TAG, "Wi-Fi connect failed, skipping report");
        wifi_disconnect();
        return;
    }
    mqtt_publish_report(reason, raw, pct, dry);
    wifi_disconnect();
}

#if !CONFIG_MODE_ULP

static RTC_DATA_ATTR uint32_t cpu_armed = 1;   /* 1 = waiting for soil to dry */
static RTC_DATA_ATTR uint32_t cpu_below;
static RTC_DATA_ATTR uint32_t cpu_hb;

static int cpu_read_raw(void)
{
    gpio_hold_dis(POWER_GPIO);
    gpio_config_t out = {
        .pin_bit_mask = 1ULL << POWER_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&out);
    gpio_set_level(POWER_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(CONFIG_SOIL_SETTLE_MS));

    int raw = -1;
    adc_oneshot_unit_handle_t adc = NULL;
    adc_oneshot_unit_init_cfg_t uc = { .unit_id = ADC_UNIT_1 };
    if (adc_oneshot_new_unit(&uc, &adc) == ESP_OK) {
        adc_oneshot_chan_cfg_t cc = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        if (adc_oneshot_config_channel(adc, ADC_CH, &cc) == ESP_OK) {
            int sum = 0, v = 0, n = 0;
            for (int i = 0; i < 8; i++) {
                if (adc_oneshot_read(adc, ADC_CH, &v) == ESP_OK) {
                    sum += v;
                    n++;
                }
            }
            if (n > 0) raw = sum / n;
        }
        adc_oneshot_del_unit(adc);
    }

    gpio_set_level(POWER_GPIO, 0);
    return raw;
}

static uint32_t cpu_evaluate(int pct)
{
    uint32_t reason = REASON_NONE;

    if (cpu_armed) {
        if (pct <= CONFIG_DRY_PCT) {
            if (++cpu_below >= CONFIG_DRY_SAMPLES) {
                cpu_below = 0;
                cpu_armed = 0;
                reason = REASON_DRY;
            }
        } else {
            cpu_below = 0;
        }
    } else if (pct >= CONFIG_WET_PCT) {
        cpu_armed = 1;
        cpu_below = 0;
#if CONFIG_NOTIFY_WET
        reason = REASON_WET;
#endif
    }

#if HEARTBEAT_CYCLES > 0
    if (reason != REASON_NONE) {
        cpu_hb = 0;
    } else if (++cpu_hb >= HEARTBEAT_CYCLES) {
        cpu_hb = 0;
        reason = REASON_HEARTBEAT;
    }
#endif
    return reason;
}

static void cpu_announce(void)
{
#if CONFIG_ANNOUNCE_ON_BOOT
    int raw = cpu_read_raw();
    if (raw < 0) return;
    int pct = soil_pct(raw);
    cpu_armed = (pct <= CONFIG_DRY_PCT) ? 0 : 1;
    cpu_below = 0;
    report(REASON_BOOT, raw, pct, cpu_armed == 0);
#endif
}

static void cpu_cycle_and_report(void)
{
    int raw = cpu_read_raw();
    if (raw < 0) {
        ESP_LOGW(TAG, "ADC read failed");
        return;
    }
    int pct = soil_pct(raw);
    ESP_LOGI(TAG, "raw %d -> moisture %d%%", raw, pct);   /* handy for calibration */

    uint32_t reason = cpu_evaluate(pct);
    if (reason != REASON_NONE) {
        report(reason, raw, pct, cpu_armed == 0);
    }
}

static void cpu_prepare_sleep(void)
{
    gpio_set_level(POWER_GPIO, 0);
    gpio_hold_en(POWER_GPIO);
    gpio_deep_sleep_hold_en();
}

#endif

#if CONFIG_MODE_ULP

extern const uint8_t ulp_main_bin_start[] asm("_binary_ulp_main_bin_start");
extern const uint8_t ulp_main_bin_end[]   asm("_binary_ulp_main_bin_end");

#define ULP_VAR(x) (*(volatile uint32_t *)&(x))

static void start_ulp(void)
{
    ESP_ERROR_CHECK(rtc_gpio_init(POWER_GPIO));
    ESP_ERROR_CHECK(rtc_gpio_set_direction(POWER_GPIO, RTC_GPIO_MODE_OUTPUT_ONLY));
    ESP_ERROR_CHECK(rtc_gpio_set_level(POWER_GPIO, 0));

    ulp_adc_cfg_t adc_cfg = {
        .adc_n    = ADC_UNIT_1,
        .channel  = ADC_CH,
        .width    = ADC_BITWIDTH_DEFAULT,
        .atten    = ADC_ATTEN_DB_12,
        .ulp_mode = ADC_ULP_MODE_RISCV,
    };
    ESP_ERROR_CHECK(ulp_adc_init(&adc_cfg));

    ESP_ERROR_CHECK(ulp_riscv_load_binary(ulp_main_bin_start,
                                          ulp_main_bin_end - ulp_main_bin_start));

    ulp_adc_channel      = ADC_CH;
    ulp_power_pin        = POWER_GPIO;
    ulp_settle_ms        = CONFIG_SOIL_SETTLE_MS;
    ulp_raw_dry          = CONFIG_SOIL_RAW_DRY;
    ulp_raw_wet          = CONFIG_SOIL_RAW_WET;
    ulp_dry_pct          = CONFIG_DRY_PCT;
    ulp_wet_pct          = CONFIG_WET_PCT;
    ulp_dry_required     = CONFIG_DRY_SAMPLES;
    ulp_notify_wet       = CONFIG_NOTIFY_WET ? 1 : 0;
    ulp_heartbeat_period = HEARTBEAT_CYCLES;
    ulp_armed            = 1;
    ulp_dry_count        = 0;
    ulp_heartbeat_ctr    = 0;
    ulp_wake_reason      = 0;
    ulp_valid_samples    = 0;
    ulp_total_samples    = 0;

    ESP_ERROR_CHECK(ulp_set_wakeup_period(0, PERIOD_US));

    ulp_riscv_cfg_t cfg = ULP_RISCV_DEFAULT_CONFIG();
    ESP_ERROR_CHECK(ulp_riscv_config_and_run(&cfg));
}

static void ulp_cold_boot(void)
{
    ESP_LOGI(TAG, "Cold boot: starting ULP (period %d s, dry <= %d%%, wet >= %d%%)",
             CONFIG_CHECK_PERIOD_S, CONFIG_DRY_PCT, CONFIG_WET_PCT);
    start_ulp();

    /* Wait for the first complete ULP reading, to verify wiring/calibration. */
    for (int i = 0; i < (CONFIG_CHECK_PERIOD_S + 3) * 10 && ULP_VAR(ulp_valid_samples) == 0; i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    if (ULP_VAR(ulp_valid_samples) == 0) {
        ESP_LOGE(TAG, "No ULP reading yet (ULP ran %" PRIu32 " times). Check the AO wiring "
                 "on GPIO%d and the power pin GPIO%d.",
                 ULP_VAR(ulp_total_samples), ADC_GPIO, POWER_GPIO);
        return;
    }

    int raw = (int32_t)ULP_VAR(ulp_last_raw);
    int pct = (int32_t)ULP_VAR(ulp_last_pct);
    ESP_LOGI(TAG, "First ULP reading: raw %d -> moisture %d%%  (use this to calibrate "
             "SOIL_RAW_DRY / SOIL_RAW_WET)", raw, pct);

#if CONFIG_ANNOUNCE_ON_BOOT
    /* Sync the ULP latch with reality so it does not re-notify immediately. */
    ulp_armed = (pct <= CONFIG_DRY_PCT) ? 0 : 1;
    ulp_dry_count = 0;
    report(REASON_BOOT, raw, pct, ULP_VAR(ulp_armed) == 0);
#endif
}

static void ulp_wake_handler(void)
{
    uint32_t reason = ULP_VAR(ulp_wake_reason);
    if (reason == 0) {
        ESP_LOGW(TAG, "Spurious ULP wake, going back to sleep");
        return;
    }

    int raw = (int32_t)ULP_VAR(ulp_last_raw);
    int pct = (int32_t)ULP_VAR(ulp_last_pct);
    bool dry = (ULP_VAR(ulp_armed) == 0);
    ESP_LOGI(TAG, "ULP woke the CPU (ULP ran %" PRIu32 " times)", ULP_VAR(ulp_total_samples));

    ulp_wake_reason = 0;
    report(reason, raw, pct, dry);
}

#endif 

void app_main(void)
{
    esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();

#if CONFIG_MODE_ULP

    if (cause == ESP_SLEEP_WAKEUP_ULP) {
        ulp_wake_handler();
    } else {
        ulp_cold_boot();
    }

    ESP_ERROR_CHECK(esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON));
    ESP_ERROR_CHECK(esp_sleep_enable_ulp_wakeup());
    ESP_LOGI(TAG, "Entering deep sleep");
    fflush(stdout);
    esp_deep_sleep_start();

#elif CONFIG_MODE_TIMER

    if (cause == ESP_SLEEP_WAKEUP_TIMER) {
        cpu_cycle_and_report();
    } else {
        cpu_announce();
    }

    ESP_ERROR_CHECK(esp_sleep_enable_timer_wakeup(PERIOD_US));
    cpu_prepare_sleep();
    fflush(stdout);
    esp_deep_sleep_start();

#else 

    (void)cause;
    ESP_LOGI(TAG, "Active polling every %d s", CONFIG_CHECK_PERIOD_S);
    cpu_announce();
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(CONFIG_CHECK_PERIOD_S * 1000));
        cpu_cycle_and_report();
    }

#endif
}
