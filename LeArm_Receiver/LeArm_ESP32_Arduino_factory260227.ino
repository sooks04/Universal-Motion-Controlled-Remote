/*
 * =============================================================================
 * ESP-NOW Receiver -- LeArm Full Arm Controller (ESP-IDF + Arduino Component)
 *
 * FACTORY DEFAULT SERVO MAPPING (CRITICAL FOR INVERSE KINEMATICS):
 * ID 1 = Claw (Gripper)
 * ID 2 = Wrist Roll (Twists the claw left/right)
 * ID 3 = Wrist Pitch (Top vertical joint)
 * ID 4 = Elbow (Middle vertical joint)
 * ID 5 = Shoulder (Bottom vertical joint)
 * ID 6 = Base / Yaw (Rotates the entire arm left/right)
 *
 * Glove → Arm Mapping:
 * YAW   → Y-Axis IK (Sweeps arm left/right using Base ID 6)
 * ROLL  → Z-Axis IK (Raises/lowers arm using IDs 3, 4, 5)
 * FLEX  → Claw (Snaps closed past threshold via built-in arm.claw_set)
 * POT   → X-Axis IK (Forward reach / "arm length" via potentiometer)
 * =============================================================================
 */

#include <esp_now.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <math.h>

#include "Config.h"
#include "Hiwonder.hpp"
#include "Robot_arm.hpp"

/* ============================================================================
 * CLAW TEST MODE
 * Set true if claw still doesn't move — tests wider range and raw positions.
 * Set false for normal operation.
 * ========================================================================== */
#define CLAW_TEST_MODE      false

/* ============================================================================
 * TUNABLE PARAMETERS
 * ========================================================================== */

// YAW → Y-Axis (Left/Right Swing via IK)
#define YAW_CENTER          180.0f   // neutral glove yaw from sender
#define YAW_HALF_SPAN        45.0f   // DECREASED for higher sensitivity (was 90.0)
#define Y_MAX_REACH          15.0f   // cm max lateral reach left/right

// ROLL → Z-Axis (Height via IK)
#define Z_NEUTRAL             8.0f   // cm, arm height when glove level
#define Z_MAX                28.0f   // cm  (raised — more vertical reach)
#define Z_MIN                 2.0f   // cm
#define ROLL_UP_TARGET      -53.0f   // INCREASED SENSITIVITY: Reading that points straight up (was -90.0)
#define ROLL_DOWN_TARGET     53.0f   // INCREASED SENSITIVITY: Reading that points straight down (was 90.0)

// POT → X-Axis (Forward Reach / Arm Length)
#define X_MIN                 8.0f   // cm, minimum forward reach (fully retracted)
#define X_MAX                28.0f   // cm, maximum forward reach (fully extended)
#define X_NEUTRAL            15.0f   // cm, startup reach before first packet

// FLEX → Glove Raw Scaling Limits
#define GLOVE_RELAXED_PCT        58.0f   // Raw glove percentage when hand is relaxed 
#define GLOVE_TRIGGER_THRESHOLD  45.0f   // Threshold to snap claw shut (lower number = more bent)

// FLEX → Claw Physical Range (Used by claw_set)
#define CLAW_OPEN_POS       135.0f   // REVERSED: 135 physically opens this specific claw
#define CLAW_CLOSE_POS        0.0f   // REVERSED: 0 physically closes this specific claw

// Deadband (Ignores tiny sensor jitters)
#define DEADBAND_YAW          1.5f
#define DEADBAND_PITCH        1.0f
#define DEADBAND_ROLL         1.5f
#define DEADBAND_FLEX         2.0f
#define DEADBAND_LEN          0.5f   // cm change before re-running IK for length

// Smoothing (0 = none, 0.8 = heavy)
#define SMOOTH               0.55f

// Timing
#define MOVE_DURATION_MS     100
#define MOVE_INTERVAL_MS      40    // ~25 Hz update rate

/* ============================================================================
 * Packet — MUST MATCH SENDER EXACTLY
 * ========================================================================== */
typedef struct __attribute__((packed)) {
    uint32_t packet_id;
    float    roll;
    float    pitch;
    float    yaw;
    float    hand_close_pct;
    float    arm_length_cm;     // desired forward reach from glove potentiometer
    uint8_t  recenter_state;    // NEW: 1 = calibration button held (freeze + re-anchor on release), 0 = normal
} ArmControlPacket;

/* ============================================================================
 * Globals
 * ========================================================================== */
LeArm_t arm;

static volatile bool    s_new_packet  = false;
static ArmControlPacket s_latest_pkt  = {};
static uint32_t         s_msg_count   = 0;
static uint32_t         s_last_pkt_id = 0;
static uint32_t         s_dropped     = 0;

// Smoothed variables
static float sm_y    = 0.0f;
static float sm_z    = Z_NEUTRAL;
static float sm_x    = X_NEUTRAL;
static float sm_roll = 0.0f;
static float sm_claw = CLAW_OPEN_POS;

// Previous values for deadband
static float prev_yaw   = 999.0f;
static float prev_pitch = 999.0f;
static float prev_roll  = 999.0f;
static float prev_flex  = 999.0f;
static float prev_len   = 999.0f;

static bool  s_calib_held    = false;        
static bool  s_have_ref      = false;        

static float ref_yaw_in      = YAW_CENTER;   
static float ref_pitch_in    = 0.0f;         
static float ref_roll_in     = 0.0f;         
static float ref_flex_in     = GLOVE_RELAXED_PCT; 

// Arm-pose anchors 
static float anchor_y    = 0.0f;
static float anchor_z    = Z_NEUTRAL;
static float anchor_roll = 0.0f;
static float anchor_claw = CLAW_OPEN_POS;

/* ============================================================================
 * Helpers
 * ========================================================================== */
static inline float clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline float smoothf(float prev, float next, float factor) {
    return prev * factor + next * (1.0f - factor);
}

/* Maps roll to Z-axis: reach max height at ROLL_UP_TARGET and min height at ROLL_DOWN_TARGET */
static inline float map_roll_to_z(float r) {
    if (r < 0.0f) {
        // Mapping negative values to UP (Z_MAX)
        float pct = (-r) / fabsf(ROLL_UP_TARGET);
        if (pct > 1.0f) pct = 1.0f; 
        return Z_NEUTRAL + pct * (Z_MAX - Z_NEUTRAL);
    } else {
        // Mapping positive values to DOWN (Z_MIN)
        float pct = r / fabsf(ROLL_DOWN_TARGET);
        if (pct > 1.0f) pct = 1.0f; 
        return Z_NEUTRAL - pct * (Z_NEUTRAL - Z_MIN);
    }
}

/* Nominal absolute claw position for a given glove reading. */
static inline float claw_nominal(float glove) {
    // The flex sensor reading drops as the finger bends.
    if (glove <= GLOVE_TRIGGER_THRESHOLD) {
        return CLAW_CLOSE_POS; // Trigger physical close
    } else {
        return CLAW_OPEN_POS;  // Trigger physical open
    }
}

/* ============================================================================
 * Claw test — wider range sweep using fixed 2-argument claw_set
 * ========================================================================== */
static void run_claw_test(void)
{
    Serial.println("\n========================================");
    Serial.println("  CLAW TEST MODE (Using claw_set)");
    Serial.println("========================================\n");

    float positions[] = {0.0f, 30.0f, 60.0f, 70.0f, 45.0f, 15.0f};
    int num = sizeof(positions) / sizeof(positions[0]);

    for (int i = 0; i < num; i++) {
        Serial.printf("  claw_set(%.1f, 800)\n", positions[i]);
        arm.claw_set(positions[i], 800); 
        delay(1200);
    }
    arm.claw_set(0.0f, 800);
    while (true) delay(1000);
}

/* ============================================================================
 * ESP-NOW callback
 * ========================================================================== */
void onDataReceived(const uint8_t *mac_addr, const uint8_t *data, int data_len)
{
    if (data_len != sizeof(ArmControlPacket)) {
        return;
    }

    const ArmControlPacket *pkt = (const ArmControlPacket *)data;
    s_msg_count++;

    if (s_last_pkt_id != 0 && pkt->packet_id > s_last_pkt_id + 1)
        s_dropped += pkt->packet_id - s_last_pkt_id - 1;
    s_last_pkt_id = pkt->packet_id;

    memcpy((void *)&s_latest_pkt, pkt, sizeof(ArmControlPacket));
    s_new_packet = true;
}

/* ============================================================================
 * Setup
 * ========================================================================== */
void setup()
{
    Serial.begin(9600);
    delay(500);

    pinMode(IO_BLE_CTL, OUTPUT);
    digitalWrite(IO_BLE_CTL, LOW);

    Serial.println("[ARM] Initialising...");
    arm.init();
    delay(500);

    if (CLAW_TEST_MODE) {
        run_claw_test();    
    }

    Serial.println("[ARM] Moving to neutral pose...");
    arm.coordinate_set(X_NEUTRAL, 0.0f, Z_NEUTRAL,
                       0.0f, -90.0f, 90.0f, 2000);
    delay(2500);

    arm.knot_run(2, 0, 800);                
    arm.claw_set(CLAW_OPEN_POS, 800);    
    delay(1000);

    anchor_claw = claw_nominal(ref_flex_in);
    sm_claw     = anchor_claw;

    Serial.println("[ARM] Ready.");

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    Serial.printf("[WIFI] MAC: %s\n", WiFi.macAddress().c_str());

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ERROR] esp_now_init() failed -- halting.");
        while (true) delay(1000);
    }
    esp_now_register_recv_cb(onDataReceived);
    Serial.println("[ESP-NOW] Ready -- waiting for glove packets...\n");
}

/* ============================================================================
 * Main Loop
 * ========================================================================== */
void loop()
{
    static uint32_t last_move_ms = 0;
    static uint32_t last_hb_ms   = 0;
    static uint32_t last_count   = 0;

    uint32_t now = millis();

    if (s_new_packet && (now - last_move_ms >= MOVE_INTERVAL_MS))
    {
        ArmControlPacket pkt;
        noInterrupts();
        memcpy(&pkt, (void *)&s_latest_pkt, sizeof(ArmControlPacket));
        s_new_packet = false;
        interrupts();

        bool held = (pkt.recenter_state != 0);

        if (held) {
            if (!s_calib_held) {
                s_calib_held = true;
                Serial.println("[CALIB] Button held — arm frozen. Move hand to a "
                               "comfortable position, then release to set.");
            }
            prev_yaw   = pkt.yaw;
            prev_pitch = pkt.pitch;
            prev_roll  = pkt.roll;
            prev_flex  = pkt.hand_close_pct;
            prev_len   = pkt.arm_length_cm;
            last_move_ms = now;
            return;   
        }
        else if (s_calib_held) {
            s_calib_held = false;
            s_have_ref   = true;

            ref_yaw_in   = pkt.yaw;
            ref_pitch_in = pkt.pitch;
            ref_roll_in  = pkt.roll;
            ref_flex_in  = pkt.hand_close_pct;

            anchor_y     = sm_y;
            anchor_z     = sm_z;
            anchor_roll  = sm_roll;
            anchor_claw  = sm_claw;

            prev_yaw   = pkt.yaw;
            prev_pitch = pkt.pitch;
            prev_roll  = pkt.roll;
            prev_flex  = pkt.hand_close_pct;

            Serial.printf("[CALIB] Re-anchored. Hand ref (yaw:%.1f pitch:%.1f "
                          "roll:%.1f flex:%.0f%%) -> arm pose held (y:%.1f z:%.1f "
                          "roll:%.1f claw:%.1f).\n",
                          ref_yaw_in, ref_pitch_in, ref_roll_in, ref_flex_in,
                          anchor_y, anchor_z, anchor_roll, anchor_claw);

            last_move_ms = now;
            return;   
        }

        bool ik_moved = false;

        /* ── YAW → Y-Axis IK (Lateral Reach), re-anchored ────────────────── */
        if (fabsf(pkt.yaw - prev_yaw) > DEADBAND_YAW) {
            float nom_live = (pkt.yaw     - YAW_CENTER) / YAW_HALF_SPAN * Y_MAX_REACH;
            float nom_ref  = (ref_yaw_in  - YAW_CENTER) / YAW_HALF_SPAN * Y_MAX_REACH;
            float target_y = anchor_y + (nom_live - nom_ref);
            target_y = clampf(target_y, -Y_MAX_REACH, Y_MAX_REACH);
            sm_y = smoothf(sm_y, target_y, SMOOTH);
            prev_yaw = pkt.yaw;
            ik_moved = true;
        }

        /* ── ROLL → Z-Axis IK (Height), replacing PITCH ─────────────────────── */
        if (fabsf(pkt.roll - prev_roll) > DEADBAND_ROLL) {
            float nom_live = map_roll_to_z(pkt.roll);
            float nom_ref  = map_roll_to_z(ref_roll_in);
            float target_z = anchor_z + (nom_live - nom_ref);
            
            target_z = clampf(target_z, Z_MIN, Z_MAX);
            sm_z = smoothf(sm_z, target_z, SMOOTH);
            prev_roll = pkt.roll;
            ik_moved = true;
        }

        /* ── POT → X-Axis IK (Forward Reach / Arm Length) ────────────────── */
        if (fabsf(pkt.arm_length_cm - prev_len) > DEADBAND_LEN) {
            float target_x = clampf(pkt.arm_length_cm, X_MIN, X_MAX);
            sm_x = smoothf(sm_x, target_x, SMOOTH);
            prev_len = pkt.arm_length_cm;
            ik_moved = true;
        }

        // Execute IK if Yaw, Roll (now controlling Z), or Length changed
        if (ik_moved) {
            uint8_t ok = arm.coordinate_set(sm_x, sm_y, sm_z, 
                                            0.0f, -90.0f, 90.0f, 
                                            MOVE_DURATION_MS);
        }

        /* ── FLEX → Claw (Built-in claw_set), re-anchored ─────────────────── */
        if (fabsf(pkt.hand_close_pct - prev_flex) > DEADBAND_FLEX) {
            float nom_live = claw_nominal(pkt.hand_close_pct);
            float nom_ref  = claw_nominal(ref_flex_in);

            float target_claw = anchor_claw + (nom_live - nom_ref);
            
            // Updated clamp to safely handle the reversed High/Low targets
            target_claw = clampf(target_claw, fminf(CLAW_OPEN_POS, CLAW_CLOSE_POS), fmaxf(CLAW_OPEN_POS, CLAW_CLOSE_POS));
            
            sm_claw = smoothf(sm_claw, target_claw, SMOOTH);
            
            arm.claw_set(sm_claw, MOVE_DURATION_MS); 
            prev_flex = pkt.hand_close_pct;
        }

        /* ── Dashboard Logging ────────────────────────────────────────────── */
        if (pkt.packet_id % 50 == 0) {
            Serial.printf(
                "[#%lu]%s YAW:%.1f->y:%.1f | ROLL_Z:%.1f->z:%.1f | LEN:%.1f->x:%.1f | FLEX:%.0f%%->claw:%.1f\n",
                (unsigned long)pkt.packet_id,
                s_have_ref ? " [anchored]" : "",
                pkt.yaw, sm_y,
                pkt.roll, sm_z,
                pkt.arm_length_cm, sm_x,
                pkt.hand_close_pct, sm_claw);
        }

        last_move_ms = now;
    }

    /* ── Heartbeat ──────────────────────────────────────────────────────────── */
    if (now - last_hb_ms >= 5000) {
        last_hb_ms = now;
        if (s_msg_count == last_count)
            Serial.println("[HEARTBEAT] No packets in 5s -- is glove on?");
        last_count = s_msg_count;
    }

    delay(5);
}