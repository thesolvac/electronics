// ESP32 firmware (deliverable #5): cooperative scheduler running four
// time-gated tasks in one loop — UART parse, motor control @200 Hz,
// sensors @50 Hz, telemetry @20 Hz. Hard-real-time motor/sensor loops; the
// Raspberry Pi does planning/vision/fusion and talks over UART2.
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

#include "pins.h"
#include "pid_controller.h"
#include "ramp_generator.h"
#include "slip_detector.h"
#include "as5600.h"
#include "tca9548a.h"
#include "hc_sr04.h"
#include "moving_average.h"
#include "uart_protocol.h"
#include "step_gen.h"

// --- robot constants (mirror config/robot_params.yaml) ---
static const int   kStepsPerRev      = 200;                         // NEMA17
static const int   kMicrostep        = 16;                          // TMC2209
static const int   kMicrostepsPerRev = kStepsPerRev * kMicrostep;   // 3200
static const float kWheelRadius      = 0.033f;                      // TODO_CALIBRATE (m)
static const float kObstacleStopCm   = 30.0f;                       // EVT OBSTACLE threshold

// PID / ramp / slip tuning (runtime-tunable via "CFG kp|ki|kd <v>"). TODO_CALIBRATE.
static const float kKp = 2.0f, kKi = 5.0f, kKd = 0.05f;
static const float kIntLimit = 0.5f, kOutLimit = 0.5f;   // m/s correction clamp
static const float kMaxAccel = 0.5f;                     // m/s^2 ramp
static const float kSlipGap  = 0.05f, kSlipDur = 0.20f;  // m/s gap, seconds

// --- task periods (us) ---
static const uint32_t kMotorPeriodUs     = 5000;    // 200 Hz
static const uint32_t kSensorPeriodUs    = 20000;   // 50 Hz
static const uint32_t kTelemetryPeriodUs = 50000;   // 20 Hz

// --- peripherals ---
TCA9548A      mux(MUX_ADDR);
AS5600        encL, encR;
HCSR04        sonarFront(US_FRONT_TRIG, US_FRONT_ECHO);
HCSR04        sonarRear(US_REAR_TRIG, US_REAR_ECHO);
StepGen       stepL, stepR;
PIDController pidL(kKp, kKi, kKd, kIntLimit, kOutLimit);
PIDController pidR(kKp, kKi, kKd, kIntLimit, kOutLimit);
RampGenerator rampL(kMaxAccel), rampR(kMaxAccel);
SlipDetector  slipL(kSlipGap, kSlipDur), slipR(kSlipGap, kSlipDur);
MovingAverage avgFront(5), avgRear(5);

// --- shared state ---
static float targetVL = 0.f, targetVR = 0.f;   // commanded wheel speeds (m/s)
static long  lastEncL = 0, lastEncR = 0;
static float distFrontM = 4.f, distRearM = 4.f;
static bool  wasMoving = false;

static char  rxbuf[96];
static int   rxlen = 0;

static inline float vToStepHz(float v) {
    float revs_per_s = fabsf(v) / (2.0f * (float)M_PI * kWheelRadius);
    return revs_per_s * kMicrostepsPerRev;
}

static void applyCfg(const char* key, float val) {
    // Only a few keys are runtime-tunable; gains apply to both wheels.
    if (!strcmp(key, "kp")) { pidL.setGains(val, kKi, kKd); pidR.setGains(val, kKi, kKd); }
    else if (!strcmp(key, "accel")) { rampL.setMaxAccel(val); rampR.setMaxAccel(val); }
    else if (!strcmp(key, "slipgap")) { slipL.configure(val, kSlipDur); slipR.configure(val, kSlipDur); }
}

static void handleCommand(const Command& c) {
    switch (c.type) {
        case CMD_MOVE: targetVL = c.v_left; targetVR = c.v_right; break;
        case CMD_STOP: targetVL = 0.f; targetVR = 0.f; break;
        case CMD_CFG:  applyCfg(c.key, c.value); break;
        default: break;
    }
}

// ~1 kHz: drain UART, dispatch on each complete line.
static void uartTask() {
    while (Serial2.available()) {
        char ch = Serial2.read();
        if (ch == '\n' || rxlen >= (int)sizeof(rxbuf) - 1) {
            rxbuf[rxlen] = '\0';
            if (rxlen > 0) {
                Command cmd = parse_command(rxbuf);
                handleCommand(cmd);
            }
            rxlen = 0;
        } else if (ch != '\r') {
            rxbuf[rxlen++] = ch;
        }
    }
}

// 200 Hz: encoders -> wheel speed -> ramp -> PID -> STEP pulses; slip check.
static void motorTask(float dt) {
    mux.selectChannel(0);
    long el = encL.unwrap();
    mux.selectChannel(1);
    long er = encR.unwrap();

    float m_per_count = 2.0f * (float)M_PI * kWheelRadius / AS5600::kCounts;
    float measVL = (el - lastEncL) * m_per_count / dt;
    float measVR = (er - lastEncR) * m_per_count / dt;
    lastEncL = el;
    lastEncR = er;

    float spL = rampL.update(targetVL, dt);
    float spR = rampR.update(targetVR, dt);

    // Feedforward setpoint + closed-loop correction from the encoders.
    float outL = spL + pidL.compute(spL, measVL, dt);
    float outR = spR + pidR.compute(spR, measVR, dt);

    digitalWrite(LEFT_DIR,  outL >= 0.f ? HIGH : LOW);
    digitalWrite(RIGHT_DIR, outR >= 0.f ? HIGH : LOW);
    stepL.setFrequency(vToStepHz(outL));
    stepR.setFrequency(vToStepHz(outR));

    bool slip = slipL.update(spL, measVL, dt) | slipR.update(spR, measVR, dt);
    if (slip) Serial2.print("EVT SLIP\n");

    // EVT DONE once after a commanded move ends and the wheels have settled.
    bool moving = (fabsf(targetVL) > 1e-3f) || (fabsf(targetVR) > 1e-3f);
    if (wasMoving && !moving && fabsf(measVL) < 1e-3f && fabsf(measVR) < 1e-3f) {
        Serial2.print("EVT DONE\n");
        wasMoving = false;
    } else if (moving) {
        wasMoving = true;
    }
}

// 50 Hz: front/rear ultrasonic time-of-flight, smoothed; obstacle events.
static void sensorTask() {
    float f = avgFront.push(sonarFront.readCm());
    float r = avgRear.push(sonarRear.readCm());
    distFrontM = f / 100.0f;
    distRearM = r / 100.0f;
    if (f <= kObstacleStopCm) Serial2.printf("EVT OBSTACLE front %.3f\n", distFrontM);
    if (r <= kObstacleStopCm) Serial2.printf("EVT OBSTACLE rear %.3f\n", distRearM);
}

// 20 Hz: periodic telemetry line.
static void telemetryTask() {
    char buf[64];
    int n = format_telemetry(buf, sizeof(buf), lastEncL, lastEncR, distFrontM, distRearM);
    if (n > 0) Serial2.write((const uint8_t*)buf, n);
}

void setup() {
    Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX2, UART_TX2);
    Wire.begin(I2C_SDA, I2C_SCL);
    Wire.setClock(400000);

    pinMode(MOTOR_EN, OUTPUT);
    digitalWrite(MOTOR_EN, LOW);          // active-low: enable drivers
    pinMode(MS1, OUTPUT);
    pinMode(MS2, OUTPUT);
    digitalWrite(MS1, HIGH);              // MS1=MS2=HIGH -> 1/16 (TMC2209 datasheet)
    digitalWrite(MS2, HIGH);
    pinMode(LEFT_DIR, OUTPUT);
    pinMode(RIGHT_DIR, OUTPUT);

    sonarFront.begin();
    sonarRear.begin();
    stepL.begin(RMT_CHANNEL_0, LEFT_STEP);
    stepR.begin(RMT_CHANNEL_1, RIGHT_STEP);

    // Prime encoder baselines so the first speed estimate is sane.
    mux.selectChannel(0);
    lastEncL = encL.unwrap();
    mux.selectChannel(1);
    lastEncR = encR.unwrap();
}

void loop() {
    static uint32_t tMotor = 0, tSensor = 0, tTel = 0;
    static bool primed = false;
    if (!primed) {
        uint32_t now = micros();
        tMotor = tSensor = tTel = now;
        primed = true;
    }

    uint32_t now = micros();
    uartTask();   // every iteration (~kHz)

    if (now - tMotor >= kMotorPeriodUs) {
        float dt = (now - tMotor) * 1e-6f;
        tMotor = now;
        motorTask(dt);
    }
    if (now - tSensor >= kSensorPeriodUs) {
        tSensor = now;
        sensorTask();
    }
    if (now - tTel >= kTelemetryPeriodUs) {
        tTel = now;
        telemetryTask();
    }
}
