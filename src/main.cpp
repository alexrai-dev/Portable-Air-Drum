#include <Arduino.h>
#include <Wire.h>
#include <BLEMidi.h>
#include <MPU6050_6Axis_MotionApps20.h>
const uint8_t DRUM_CHANNEL = 10;
const int FSR_PIN = 34; // ADC1 - Safe for use with BLE
// ──────────────────────────── DEBUG & CALIBRATION
bool DEBUG_MODE = false;
unsigned long lastDebugPrint = 0;
const unsigned long DEBUG_INTERVAL = 100;
// ──────────────────────────── DRUM NOTE MAP
const uint8_t NOTE_SNARE        = 38;
const uint8_t NOTE_CRASH        = 49;
const uint8_t NOTE_RIDE         = 51;
const uint8_t NOTE_FLOOR_TOM    = 43;
const uint8_t NOTE_KICK         = 35;
// ──────────────────────────── SPATIAL THRESHOLDS (REFINED)
const float YAW_CROSS_THRESHOLD  = 25.0f;  // Wider side zones
const float YAW_DEADBAND         = 12.0f; 
const float PITCH_UP_DEGREES     = 15.0f;  // High tilt required for Cymbals
const float PITCH_DEAD_DEGREES   = 6.0f;   // Lower reset point to prevent "sticking" high
// ──────────────────────────── SENSITIVITY TUNING
const float HIT_THRESHOLD        = 1.1f;    
const float MAX_STRENGTH         = 3.0f;    
const unsigned long DEBOUNCE_MS  = 35;      
const float COOLDOWN_RESET_DYN   = 0.80f;  
const float PEAK_DROP_RATIO      = 0.85f;  
const unsigned long PEAK_TIMEOUT_MS = 20; 
const float MIN_GYRO_FOR_HIT     = 12.0f;  
const float SMOOTH_ALPHA         = 0.40f;  
// ──────────────────────────── FSR TUNING
const int FSR_THRESHOLD     = 1000; // Increase this (Standard is 0-4095)
const int FSR_RELEASE_LEVEL = 400;  // Decrease this
bool fsrPressed = false;
const unsigned long NOTE_OFF_DELAY_MS = 25;
struct PendingNoteOff {
    uint8_t note;
    unsigned long sendTime;
    bool active;
};
PendingNoteOff pendingNoteOff1    = {0, 0, false};
PendingNoteOff pendingNoteOff2    = {0, 0, false};
PendingNoteOff pendingNoteOffKick = {0, 0, false};
// ──────────────────────────── YAW RECALIBRATION
const unsigned long AUTO_RECAL_INTERVAL = 30000;
const float RECAL_GYRO_THRESHOLD = 4.0f;
unsigned long lastRecalTime = 0;

enum SpatialZone { ZONE_LEFT_HIGH, ZONE_LEFT_LOW, ZONE_CENTER_HIGH, ZONE_CENTER_LOW, ZONE_RIGHT_HIGH, ZONE_RIGHT_LOW };

struct StickState {
    uint8_t fifoBuffer[64];
    Quaternion q;
    VectorFloat gravity;
    float ypr[3];
    float currentYaw = 0.0f, currentPitch = 0.0f;
    float smoothYaw = 0.0f, smoothPitch = 0.0f;
    float preSwingYaw = 0.0f, pitchFromRest = 0.0f;
    VectorInt16 accelRaw, accelReal;
    unsigned long lastHit = 0;
    bool inCooldown = false, isSearchingForPeak = false;
    float peakDynamic = 0.0f;
    unsigned long peakSearchStart = 0;
    float gyroMagnitude = 0.0f;
    int sideState = 0;
    bool highState = false;
    uint32_t fifoOverflowCount = 0;
};

StickState state1, state2;
MPU6050 mpu1(0x68);
MPU6050 mpu2(0x69);

float yawRef1 = 0.0f, yawRef2 = 0.0f;
float pitchRef1 = 0.0f, pitchRef2 = 0.0f;
bool yawCalibrated = false;
unsigned long calibrationStart = 0;
const unsigned long CALIBRATION_DELAY = 3500;

volatile bool mpuInterrupt1 = false, mpuInterrupt2 = false;
void IRAM_ATTR dmpDataReady1() { mpuInterrupt1 = true; }
void IRAM_ATTR dmpDataReady2() { mpuInterrupt2 = true; }

// ──────────────────────────── LOGIC FUNCTIONS

void processPendingNoteOff(PendingNoteOff &pending) {
    if (pending.active && millis() - pending.sendTime >= NOTE_OFF_DELAY_MS) {
        if (BLEMidiServer.isConnected()) BLEMidiServer.noteOff(DRUM_CHANNEL, pending.note, 0);
        pending.active = false;
    }
}

void scheduleNoteOff(PendingNoteOff &pending, uint8_t note) {
    if (pending.active && BLEMidiServer.isConnected()) BLEMidiServer.noteOff(DRUM_CHANNEL, pending.note, 0);
    pending.note = note;
    pending.sendTime = millis();
    pending.active = true;
}

SpatialZone classifyZone(StickState &thisStick, StickState &otherStick) {
    // 1. Calculate relative Yaw (Side-to-Side)
    float yawDiff = thisStick.preSwingYaw; // Measured against calibrated center
    
    if (yawDiff < -YAW_CROSS_THRESHOLD) thisStick.sideState = -1;      // LEFT
    else if (yawDiff > YAW_CROSS_THRESHOLD) thisStick.sideState = 1;   // RIGHT
    else if (fabs(yawDiff) < YAW_DEADBAND) thisStick.sideState = 0;    // CENTER

    // 2. Calculate Pitch State (Height) with Hysteresis
    // If we were HIGH, we stay HIGH until we drop below PITCH_DEAD_DEGREES
    if (thisStick.highState) {
        if (thisStick.pitchFromRest < PITCH_DEAD_DEGREES) thisStick.highState = false;
    } else {
        // If we were LOW, we only go HIGH if we tilt up past PITCH_UP_DEGREES
        if (thisStick.pitchFromRest > PITCH_UP_DEGREES) thisStick.highState = true;
    }

    // 3. Return the specific Zone
    if (thisStick.sideState == -1) return thisStick.highState ? ZONE_LEFT_HIGH : ZONE_LEFT_LOW;
    if (thisStick.sideState == 1)  return thisStick.highState ? ZONE_RIGHT_HIGH : ZONE_RIGHT_LOW;
    return thisStick.highState ? ZONE_CENTER_HIGH : ZONE_CENTER_LOW;
}

void triggerHit(StickState &state, StickState &otherState, const char* stickName, float finalDyn, PendingNoteOff &pendingOff) {
    bool isLeftStick = (&state == &state1);
    SpatialZone zone = classifyZone(state, otherState);
    
    uint8_t note;
    const char* drumName;

    if (isLeftStick) {
        note = (zone == ZONE_LEFT_HIGH || zone == ZONE_CENTER_HIGH || zone == ZONE_RIGHT_HIGH) ? NOTE_CRASH : NOTE_SNARE;
        drumName = (note == NOTE_CRASH) ? "CRASH" : "SNARE";
    } else {
        note = (zone == ZONE_LEFT_HIGH || zone == ZONE_CENTER_HIGH || zone == ZONE_RIGHT_HIGH) ? NOTE_RIDE : NOTE_FLOOR_TOM;
        drumName = (note == NOTE_RIDE) ? "RIDE" : "F.TOM";
    }

    float range = MAX_STRENGTH - HIT_THRESHOLD;
    float norm = (range > 0.01f) ? constrain((finalDyn - HIT_THRESHOLD) / range, 0.0f, 1.0f) : 0.5f;
    int velocity = constrain((int)(sqrt(norm) * 87.0f + 40.0f), 40, 127);

    if (BLEMidiServer.isConnected()) {
        BLEMidiServer.noteOn(DRUM_CHANNEL, note, velocity);
        scheduleNoteOff(pendingOff, note);
    }

    Serial.printf(">>> [%s] %-6s | v:%d | d:%.2f\n", stickName, drumName, velocity, finalDyn);
    state.lastHit = millis();
    state.inCooldown = true;
}

void processStick(MPU6050 &mpu, StickState &state, StickState &otherState, const char *stickName, PendingNoteOff &pendingOff) {
    if (mpu.getIntStatus() & 0x10) { mpu.resetFIFO(); state.fifoOverflowCount++; return; }
    if (!mpu.dmpGetCurrentFIFOPacket(state.fifoBuffer)) return;

    mpu.dmpGetQuaternion(&state.q, state.fifoBuffer);
    mpu.dmpGetGravity(&state.gravity, &state.q);
    mpu.dmpGetYawPitchRoll(state.ypr, &state.q, &state.gravity);

    state.currentYaw = state.ypr[0] * 180.0f / M_PI;
    state.currentPitch = constrain(state.ypr[1] * 180.0f / M_PI, -90.0f, 90.0f);

    if (yawCalibrated) {
        state.currentYaw -= (&state == &state1) ? yawRef1 : yawRef2;
        if (state.currentYaw > 180.0f) state.currentYaw -= 360.0f;
        if (state.currentYaw < -180.0f) state.currentYaw += 360.0f;
    }

state.smoothYaw = state.smoothYaw * (1.0f - SMOOTH_ALPHA) + state.currentYaw *
SMOOTH_ALPHA;
    state.smoothPitch = state.smoothPitch * (1.0f - SMOOTH_ALPHA) + state.currentPitch * SMOOTH_ALPHA;

    mpu.dmpGetAccel(&state.accelRaw, state.fifoBuffer);
    mpu.dmpGetLinearAccel(&state.accelReal, &state.accelRaw, &state.gravity);
    float axg = state.accelReal.x / 16384.0f, ayg = state.accelReal.y / 16384.0f, azg = state.accelReal.z / 16384.0f;
    float currentDyn = sqrt(axg * axg + ayg * ayg + azg * azg);

    int16_t gx, gy, gz; mpu.getRotation(&gx, &gy, &gz);
    state.gyroMagnitude = max(abs(gx), max(abs(gy), abs(gz))) / 131.0f;

   // Update "Resting" position only when the stick isn't moving fast
// Increased gyro threshold to 60.0f so it's more responsive
if (!state.isSearchingForPeak && !state.inCooldown && state.gyroMagnitude < 60.0f) {
    state.preSwingYaw = state.smoothYaw;
    state.pitchFromRest = state.smoothPitch - ((&state == &state1) ? pitchRef1 : pitchRef2);
}

    if (!state.inCooldown) {
        if (currentDyn > HIT_THRESHOLD && state.gyroMagnitude > MIN_GYRO_FOR_HIT) {
            if (!state.isSearchingForPeak) {
                state.isSearchingForPeak = true;
                state.peakDynamic = currentDyn;
                state.peakSearchStart = millis();
            } else {
                if (currentDyn > state.peakDynamic) state.peakDynamic = currentDyn;
                if ((currentDyn < state.peakDynamic * PEAK_DROP_RATIO) || (millis() - state.peakSearchStart > PEAK_TIMEOUT_MS)) {
                    triggerHit(state, otherState, stickName, state.peakDynamic, pendingOff);
                    state.isSearchingForPeak = false;
                }
            }
        }
    }

    if (state.inCooldown && (millis() - state.lastHit > DEBOUNCE_MS)) {
        if (currentDyn < COOLDOWN_RESET_DYN) state.inCooldown = false;
    }
}

void calibrateYaw() {
    yawRef1 = state1.ypr[0] * 180.0f / M_PI;
    yawRef2 = state2.ypr[0] * 180.0f / M_PI;
    pitchRef1 = state1.ypr[1] * 180.0f / M_PI;
    pitchRef2 = state2.ypr[1] * 180.0f / M_PI;
    yawCalibrated = true;
    Serial.println(">>> CALIBRATED");
}

void setup() {
    Serial.begin(115200);
    Wire.begin();
    Wire.setClock(400000);

    // STICK 1 INIT
    mpu1.initialize();
    mpu1.setXAccelOffset(-1894); mpu1.setYAccelOffset(-973); mpu1.setZAccelOffset(3058);
    mpu1.setXGyroOffset(0); mpu1.setYGyroOffset(0); mpu1.setZGyroOffset(0); // Replace after 'r' command
    if (mpu1.dmpInitialize() == 0) {
        mpu1.setDMPEnabled(true);
        pinMode(4, INPUT); attachInterrupt(4, dmpDataReady1, RISING);
    }

    // STICK 2 INIT
    mpu2.initialize();
    mpu2.setXAccelOffset(-1018); mpu2.setYAccelOffset(1123); mpu2.setZAccelOffset(2462);
    mpu2.setXGyroOffset(0); mpu2.setYGyroOffset(0); mpu2.setZGyroOffset(0); // Replace after 'r' command
    if (mpu2.dmpInitialize() == 0) {
        mpu2.setDMPEnabled(true);
        pinMode(5, INPUT); attachInterrupt(5, dmpDataReady2, RISING);
    }

    BLEMidiServer.begin("AirDrum-v4");
    calibrationStart = millis();
}

void loop() {
    if (!yawCalibrated && millis() - calibrationStart > CALIBRATION_DELAY) {
        calibrateYaw();
        lastRecalTime = millis();
    }

    if (mpuInterrupt1) { mpuInterrupt1 = false; processStick(mpu1, state1, state2, "S1", pendingNoteOff1); }
    if (mpuInterrupt2) { mpuInterrupt2 = false; processStick(mpu2, state2, state1, "S2", pendingNoteOff2); }

    processPendingNoteOff(pendingNoteOff1);
    processPendingNoteOff(pendingNoteOff2);
    processPendingNoteOff(pendingNoteOffKick);

    // ──────────────────────────── IMPROVED FSR KICK LOGIC
int fsrVal = analogRead(FSR_PIN);

// Debug: Uncomment the line below to see your actual sensor values
// Serial.println(fsrVal); 

if (!fsrPressed && fsrVal > FSR_THRESHOLD) {
    fsrPressed = true;
    if (BLEMidiServer.isConnected()) {
        BLEMidiServer.noteOn(DRUM_CHANNEL, NOTE_KICK, 110);
        scheduleNoteOff(pendingNoteOffKick, NOTE_KICK);
    }
    Serial.println(">>> KICK DETECTED"); // Only prints ONCE per hit
} 
else if (fsrPressed && fsrVal < FSR_RELEASE_LEVEL) {
    fsrPressed = false;
    // Serial.println("KICK RELEASED");
}
}