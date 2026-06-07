/*
 * ESP-NOW Sender -- ESP32-S3 (ESP-IDF)
 *
 * Reads BNO055 (quaternion) + flex sensor (GPIO 7 / ADC1_CH6)
 *           + arm-length potentiometer (GPIO 6 / ADC1_CH5)
 * Transmits ArmControlPacket at ~50 Hz to the LeArm receiver.
 *
 * Target MAC: 78:1C:3C:0B:2F:00  (ESP32-WROOM-32D receiver)
 *
 * FLEX SENSOR CALIBRATION:
 *   1. Flash this code and open serial monitor
 *   2. Hold hand fully OPEN  → note the raw ADC value, set FLEX_RAW_OPEN
 *   3. Close hand fully      → note the raw ADC value, set FLEX_RAW_CLOSED
 *   4. Reflash with updated values
 *
 * ARM-LENGTH POTENTIOMETER:
 *   Wire as a voltage divider: 3.3V → pot top, pot wiper → GPIO 6, pot
 *   bottom → GND. Twisting the pot one way raises the wiper voltage and
 *   extends the arm's forward reach; twisting the other way retracts it.
 *   The raw 0-4095 ADC reading is mapped linearly to LEN_CM_MIN..LEN_CM_MAX
 *   and sent to the receiver, which uses it as the IK X-axis (forward) reach.
 *   If the direction feels reversed, swap the 3.3V and GND pot legs, or set
 *   LEN_POT_INVERT to 1 below.
 */

#include <string.h>
#include <inttypes.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_now.h"
#include "esp_log.h"
#include "driver/i2c.h"
#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"

static const char *TAG = "ARM_SENDER";

/* ── Target receiver MAC ─────────────────────────────────────────────────── */
static uint8_t receiver_mac[ESP_NOW_ETH_ALEN] = {0x78, 0x1C, 0x3C, 0x0B, 0x2F, 0x00};

/* ── Transmission rate ───────────────────────────────────────────────────── */
#define SEND_INTERVAL_MS   20       /* 50 Hz */

/* ── Calibration button ──────────────────────────────────────────────────── *
 * NEW behaviour: HOLD to freeze the arm, reposition your hand to a            *
 * comfortable pose, then RELEASE — the arm stays put and the new hand pose    *
 * becomes the reference. (No longer re-zeros to a default arm position.)      *
 * GPIO 0 = boot button on most ESP32-S3 dev boards (active LOW).             *
 * Change to any free GPIO if needed.                                          *
 * ─────────────────────────────────────────────────────────────────────────  */
#define RECENTER_BTN_GPIO   0       /* active LOW, internal pull-up enabled  */

/* ── Yaw wrap-around guard ───────────────────────────────────────────────── *
 * The BNO055 yaw is continuous 0–360°; when it crosses the 0/360 seam the     *
 * value jumps ~360° in a single sample. Sending that raw would slam the       *
 * receiver's base servo across its whole range. This guard rejects any        *
 * physically-impossible frame-to-frame jump: when the new reading differs     *
 * from the last GOOD reading by more than YAW_MAX_STEP_DEG, we freeze the     *
 * transmitted yaw (hold last good value) instead of following the jump.       *
 *                                                                             *
 * We resume automatically once readings return within YAW_RESUME_TOL_DEG of   *
 * the last good value (i.e. the hand came back to a sane orientation), or     *
 * the user can force a resync with the recenter button / 'r'.                 *
 *                                                                             *
 * YAW_MAX_STEP_DEG sets how fast a real twist is allowed to be per sample.    *
 * At 50 Hz, 45°/sample ≈ 2250°/s — far faster than any human wrist, so real   *
 * motion always passes while the ~360° seam jump is always caught.            *
 * ─────────────────────────────────────────────────────────────────────────  */
#define YAW_MAX_STEP_DEG     45.0f  /* max believable yaw change per sample    */
#define YAW_RESUME_TOL_DEG   10.0f  /* resume when back within this of last ok */

/* ── I2C / BNO055 ────────────────────────────────────────────────────────── */
#define I2C_MASTER_SDA_IO           4
#define I2C_MASTER_SCL_IO           5
#define I2C_MASTER_NUM              0
#define I2C_MASTER_FREQ_HZ          100000
#define I2C_MASTER_TIMEOUT_MS       1000

#define BNO055_SENSOR_ADDR          0x28
#define BNO055_OPR_MODE_ADDR        0x3D
#define BNO055_OPR_MODE_NDOF        0x0C
#define BNO055_QUA_DATA_W_LSB_ADDR  0x20
#define BNO055_QUAT_SCALE           (1.0f / 16384.0f)

/* ── Flex sensor (GPIO 7 = ADC1 channel 6 on ESP32-S3) ───────────────────
 *
 *  CALIBRATION VALUES — adjust after reading serial output:
 *    FLEX_RAW_OPEN   : raw ADC with hand fully open
 *    FLEX_RAW_CLOSED : raw ADC with hand fully closed
 *
 * ─────────────────────────────────────────────────────────────────────── */
#define FLEX_ADC_CHANNEL    ADC_CHANNEL_6   /* GPIO 7 on ESP32-S3          */
#define FLEX_ADC_UNIT       ADC_UNIT_1
#define FLEX_RAW_OPEN        800            /* ← set after calibration     */
#define FLEX_RAW_CLOSED     3000            /* ← set after calibration     */

/* ── Arm-length potentiometer (GPIO 6 = ADC1 channel 5 on ESP32-S3) ──────
 *
 *  Voltage divider: 3.3V → wiper → GPIO 6, other leg → GND.
 *
 *  CALIBRATION VALUES — adjust after reading serial output:
 *    LEN_RAW_MIN : raw ADC at one end of pot travel
 *    LEN_RAW_MAX : raw ADC at the other end of pot travel
 *
 *  OUTPUT RANGE (must stay within the receiver's X_MIN..X_MAX window):
 *    LEN_CM_MIN : forward reach in cm when pot is at the retracted end
 *    LEN_CM_MAX : forward reach in cm when pot is at the extended end
 *
 *  LEN_POT_INVERT: set to 1 if twisting feels backwards (flips direction
 *                  in software without rewiring).
 * ─────────────────────────────────────────────────────────────────────── */
#define LEN_ADC_CHANNEL     ADC_CHANNEL_5   /* GPIO 6 on ESP32-S3          */
#define LEN_ADC_UNIT        ADC_UNIT_1
#define LEN_RAW_MIN            0            /* ← set after calibration     */
#define LEN_RAW_MAX         4095            /* ← set after calibration     */
#define LEN_CM_MIN          8.0f            /* fully retracted reach (cm)  */
#define LEN_CM_MAX         28.0f            /* fully extended reach  (cm)  */
#define LEN_POT_INVERT        0             /* 1 = reverse twist direction */

static adc_oneshot_unit_handle_t s_adc_handle;

/* ── Baseline ────────────────────────────────────────────────────────────── */
static float baseline_roll  = 0.0f;
static float baseline_pitch = 0.0f;
static float baseline_yaw   = 0.0f;

/* ── Yaw guard state ─────────────────────────────────────────────────────── */
static float yaw_last_good   = 0.0f;   /* last accepted output yaw (0–360)    */
static bool  yaw_have_good   = false;  /* seeded yet?                          */
static bool  yaw_frozen      = false;  /* currently rejecting (seam crossed)?  */

/* ── Packet ──────────────────────────────────────────────────────────────── */
typedef struct __attribute__((packed)) {
    uint32_t packet_id;
    float    roll;
    float    pitch;
    float    yaw;
    float    hand_close_pct;
    float    arm_length_cm;     /* forward reach from pot, in cm */
    uint8_t  recenter_state;    /* NEW: 1 = calibration button held (freeze + re-anchor on release), 0 = normal */
} arm_control_packet_t;

_Static_assert(sizeof(arm_control_packet_t) <= 250,
               "arm_control_packet_t exceeds ESP-NOW max payload");

/* ── Helpers ─────────────────────────────────────────────────────────────── */
static inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* =========================================================================
 * ADC (flex sensor + arm-length pot share ADC1)
 * ========================================================================= */
static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN_DB_12,   /* 0 – 3.3 V range */
        .bitwidth = ADC_BITWIDTH_12,   /* 0 – 4095        */
    };

    /* Flex sensor channel */
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle,
                                               FLEX_ADC_CHANNEL,
                                               &chan_cfg));

    /* Arm-length potentiometer channel */
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle,
                                               LEN_ADC_CHANNEL,
                                               &chan_cfg));
}

static float read_flex_sensor(void)
{
    int raw = 0;
    adc_oneshot_read(s_adc_handle, FLEX_ADC_CHANNEL, &raw);

    float pct = (float)(raw - FLEX_RAW_OPEN)
              / (float)(FLEX_RAW_CLOSED - FLEX_RAW_OPEN)
              * 100.0f;

    return clampf(pct, 0.0f, 100.0f);
}

/*
 * Read the arm-length potentiometer and map it to a forward reach in cm.
 * Returns a value clamped to [LEN_CM_MIN, LEN_CM_MAX].
 */
static float read_arm_length_cm(void)
{
    int raw = 0;
    adc_oneshot_read(s_adc_handle, LEN_ADC_CHANNEL, &raw);

    /* Normalise raw reading to 0..1 across the calibrated travel */
    float t = (float)(raw - LEN_RAW_MIN)
            / (float)(LEN_RAW_MAX - LEN_RAW_MIN);
    t = clampf(t, 0.0f, 1.0f);

#if LEN_POT_INVERT
    t = 1.0f - t;
#endif

    float len_cm = LEN_CM_MIN + t * (LEN_CM_MAX - LEN_CM_MIN);
    return clampf(len_cm, LEN_CM_MIN, LEN_CM_MAX);
}

/* =========================================================================
 * I2C / BNO055
 * ========================================================================= */
static void i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode             = I2C_MODE_MASTER,
        .sda_io_num       = I2C_MASTER_SDA_IO,
        .scl_io_num       = I2C_MASTER_SCL_IO,
        .sda_pullup_en    = GPIO_PULLUP_ENABLE,
        .scl_pullup_en    = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
        .clk_flags        = 0,
    };
    i2c_param_config(I2C_MASTER_NUM, &conf);
    i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0);
}

static void bno055_init(void)
{
    uint8_t data[2] = {BNO055_OPR_MODE_ADDR, BNO055_OPR_MODE_NDOF};
    esp_err_t err = i2c_master_write_to_device(
        I2C_MASTER_NUM, BNO055_SENSOR_ADDR, data, 2,
        I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);

    if (err == ESP_OK)
        ESP_LOGI(TAG, "BNO055 initialised in NDOF mode");
    else
        ESP_LOGE(TAG, "BNO055 init failed — check wiring");

    vTaskDelay(pdMS_TO_TICKS(50));
}

static void read_imu(float *roll, float *pitch, float *yaw)
{
    uint8_t reg  = BNO055_QUA_DATA_W_LSB_ADDR;
    uint8_t data[8];

    esp_err_t err = i2c_master_write_read_device(
        I2C_MASTER_NUM, BNO055_SENSOR_ADDR,
        &reg, 1, data, 8,
        I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Quaternion read failed: %s", esp_err_to_name(err));
        return;
    }

    float w = (int16_t)((data[1] << 8) | data[0]) * BNO055_QUAT_SCALE;
    float x = (int16_t)((data[3] << 8) | data[2]) * BNO055_QUAT_SCALE;
    float y = (int16_t)((data[5] << 8) | data[4]) * BNO055_QUAT_SCALE;
    float z = (int16_t)((data[7] << 8) | data[6]) * BNO055_QUAT_SCALE;

    *roll  = atan2f(2.0f*(w*x + y*z), 1.0f - 2.0f*(x*x + y*y)) * (180.0f/M_PI);
    *pitch = asinf (clampf(2.0f*(w*y - z*x), -1.0f, 1.0f))      * (180.0f/M_PI);
    *yaw   = atan2f(2.0f*(w*z + x*y), 1.0f - 2.0f*(y*y + z*z))  * (180.0f/M_PI);
}

static void calibrate_imu_baseline(void)
{
    printf("\n=========================================\n");
    printf("   CALIBRATING IMU BASELINE - HOLD STILL \n");
    printf("=========================================\n");

    for (int i = 0; i < 10; i++) {
        read_imu(&baseline_roll, &baseline_pitch, &baseline_yaw);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    printf("--> Baseline captured!\n");
    printf("--> Roll:%.1f  Pitch:%.1f  Yaw:%.1f\n",
           baseline_roll, baseline_pitch, baseline_yaw);
    printf("=========================================\n\n");
}

/* =========================================================================
 * ESP-NOW
 * ========================================================================= */
static volatile bool s_send_done = true;

static void on_data_sent(const esp_now_send_info_t *tx_info,
                         esp_now_send_status_t status)
{
    s_send_done = true;
}

static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
}

static void espnow_init(void)
{
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(on_data_sent));

    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    peer.channel = 1;
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;
    memcpy(peer.peer_addr, receiver_mac, ESP_NOW_ETH_ALEN);
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
}

static void recenter_btn_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = (1ULL << RECENTER_BTN_GPIO),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
}

/*
 * Returns true while the calibration button is being held down (debounced).
 * Non-blocking — call every loop iteration.
 *
 * The new calibration flow needs the *held* state (not a one-shot edge): the
 * arm freezes for as long as the button is down, and re-anchors when released.
 * A short debounce window suppresses contact bounce so a single press doesn't
 * register as a held→released→held flicker.
 */
static bool recenter_btn_held(void)
{
    static bool     stable_held    = false;  /* debounced state               */
    static bool     last_raw       = false;  /* previous raw reading          */
    static uint32_t last_change_ms = 0;      /* when raw last changed         */
    const  uint32_t DEBOUNCE_MS    = 25;     /* contact settle time           */

    bool raw = (gpio_get_level(RECENTER_BTN_GPIO) == 0);   /* active LOW */
    uint32_t now_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;

    if (raw != last_raw) {
        last_raw       = raw;
        last_change_ms = now_ms;            /* raw edge — restart settle timer */
    } else if ((now_ms - last_change_ms) >= DEBOUNCE_MS) {
        stable_held = raw;                  /* held steady long enough — commit */
    }

    return stable_held;
}

/* =========================================================================
 * app_main
 * ========================================================================= */
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_init();
    espnow_init();
    adc_init();              /* flex sensor + arm-length pot */
    recenter_btn_init();

    printf("\nWaiting 1s for BNO055 to power on...\n");
    vTaskDelay(pdMS_TO_TICKS(1000));

    i2c_master_init();
    bno055_init();
    calibrate_imu_baseline();

    arm_control_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));

    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        pkt.packet_id++;

        /* ── 0. Calibration button state ─────────────────────────────────── *
         * NEW behaviour: the button no longer re-zeros the sender's IMU       *
         * baseline. Instead it reports a HELD state to the receiver, which     *
         * freezes the arm while held and re-anchors (arm stays put, hand pose  *
         * becomes the new reference) on release. So here we just track held.   *
         *                                                                      *
         * Button: hold RECENTER_BTN_GPIO LOW (active LOW) for as long as you   *
         *         want the arm frozen while repositioning your hand.           *
         * Serial: send 'r' in the monitor to TOGGLE the held state (a keypress *
         *         can't represent a sustained hold, so it latches: 'r' to      *
         *         start, 'r' again to release).                                *
         * ─────────────────────────────────────────────────────────────────── */
        static bool serial_hold_latch = false;

        int ch = fgetc(stdin);              /* non-blocking in IDF monitor */
        if (ch == 'r' || ch == 'R') {
            serial_hold_latch = !serial_hold_latch;
            printf("\n[CALIB] Serial hold %s\n",
                   serial_hold_latch ? "ENGAGED — reposition hand, send 'r' again to set"
                                     : "RELEASED — re-anchoring");
        }

        bool calib_held = recenter_btn_held() || serial_hold_latch;

        /* ── 1. Read IMU ─────────────────────────────────────────────────── */
        float raw_roll = 0, raw_pitch = 0, raw_yaw = 0;
        read_imu(&raw_roll, &raw_pitch, &raw_yaw);

        float rel_roll = raw_roll - baseline_roll;
        while (rel_roll >  180.0f) rel_roll -= 360.0f;
        while (rel_roll < -180.0f) rel_roll += 360.0f;

        float rel_pitch = raw_pitch - baseline_pitch;
        while (rel_pitch >  180.0f) rel_pitch -= 360.0f;
        while (rel_pitch < -180.0f) rel_pitch += 360.0f;

        float rel_yaw = (raw_yaw - baseline_yaw) + 180.0f;
        while (rel_yaw >= 360.0f) rel_yaw -= 360.0f;
        while (rel_yaw <    0.0f) rel_yaw += 360.0f;

        /* ── 1b. Yaw wrap-around guard ───────────────────────────────────── *
         * Compare against the last GOOD yaw using the circular (shortest-arc) *
         * difference so a smooth crossing of the 0/360 seam (e.g. 359°→1°, a  *
         * real 2° move) passes, while a genuine discontinuity — the value     *
         * teleporting because the sensor wrapped or glitched — is rejected.   *
         * When rejected we freeze: hold the last good yaw and stop tracking   *
         * until readings return near it (or the user recenters).              *
         * ─────────────────────────────────────────────────────────────────── */
        float guarded_yaw;

        if (!yaw_have_good) {
            /* First valid sample after boot/recenter — seed and accept. */
            yaw_last_good = rel_yaw;
            yaw_have_good = true;
            yaw_frozen    = false;
            guarded_yaw   = rel_yaw;
        } else {
            /* Shortest signed arc from last good to current, in (-180, 180]. */
            float d = rel_yaw - yaw_last_good;
            while (d >  180.0f) d -= 360.0f;
            while (d < -180.0f) d += 360.0f;

            if (fabsf(d) <= YAW_MAX_STEP_DEG) {
                /* Believable motion — accept and advance the reference. */
                yaw_last_good = rel_yaw;
                yaw_frozen    = false;
                guarded_yaw   = rel_yaw;
            } else {
                /* Implausible jump (seam/glitch). Hold last good value. */
                if (!yaw_frozen) {
                    yaw_frozen = true;
                    printf("[YAW GUARD] Jump of %.0f° rejected — freezing yaw at "
                           "%.1f° until reading returns within %.0f° (or recenter).\n",
                           fabsf(d), yaw_last_good, YAW_RESUME_TOL_DEG);
                }
                /* Stay frozen until the reading comes back near last good. */
                if (fabsf(d) <= YAW_RESUME_TOL_DEG) {
                    yaw_last_good = rel_yaw;
                    yaw_frozen    = false;
                    guarded_yaw   = rel_yaw;
                    printf("[YAW GUARD] Recovered — resuming yaw tracking.\n");
                } else {
                    guarded_yaw = yaw_last_good;   /* halt movement on this axis */
                }
            }
        }

        /* ── 2. Read flex sensor ─────────────────────────────────────────── */
        float flex_pct = read_flex_sensor();

        /* ── 2b. Read arm-length potentiometer ───────────────────────────── */
        float arm_len_cm = read_arm_length_cm();

        pkt.roll           = rel_pitch;
        pkt.pitch          = rel_roll;
        pkt.yaw            = guarded_yaw;
        pkt.hand_close_pct = flex_pct;
        pkt.arm_length_cm  = arm_len_cm;
        pkt.recenter_state = calib_held ? 1 : 0;

        /* ── 3. Transmit ─────────────────────────────────────────────────── */
        bool attempted = false;
        esp_err_t send_err = ESP_OK;

        if (s_send_done) {
            s_send_done = false;
            attempted   = true;
            send_err    = esp_now_send(receiver_mac,
                                       (const uint8_t *)&pkt, sizeof(pkt));
            if (send_err != ESP_OK) s_send_done = true;
        }

        /* ── 4. Dashboard (every 10 packets) ────────────────────────────── */
        if (pkt.packet_id % 10 == 0) {
            printf("[PKT #%4lu] R:%6.1f P:%6.1f Y:%6.1f | Flex:%5.1f%% | Len:%5.1fcm %s",
                   (unsigned long)pkt.packet_id,
                   pkt.roll, pkt.pitch, pkt.yaw, pkt.hand_close_pct,
                   pkt.arm_length_cm,
                   pkt.recenter_state ? "| CALIB-HELD " : "");

            if (attempted) {
                if (send_err == ESP_OK) printf("--> SENT\n");
                else printf("--> ERR: %s\n", esp_err_to_name(send_err));
            } else {
                printf("--> BUSY\n");
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SEND_INTERVAL_MS));
    }
}