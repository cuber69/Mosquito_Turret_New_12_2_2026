#include <Arduino.h>
#include <ESP32Servo.h>
#include <string.h>
#include "turret_core.h"

// Glue only: serial lines in, servo pulses out. Logic lives in turret_core.
// There is deliberately no firing/effector output in this firmware.
static Servo pan_servo;
static Servo tilt_servo;
static Turret turret;
static char line[64];
static size_t line_len = 0;
static bool overflow = false;

static void write_servos() {
    pan_servo.writeMicroseconds(servo_deg_to_us(turret.pan()));
    tilt_servo.writeMicroseconds(servo_deg_to_us(tilt_to_servo_deg(turret.tilt())));
}

void setup() {
    Serial.begin(115200);
    pan_servo.setPeriodHertz(cfg::SERVO_HZ);
    tilt_servo.setPeriodHertz(cfg::SERVO_HZ);
    pan_servo.attach(cfg::PAN_SERVO_PIN, cfg::PULSE_MIN_US, cfg::PULSE_MAX_US);
    tilt_servo.attach(cfg::TILT_SERVO_PIN, cfg::PULSE_MIN_US, cfg::PULSE_MAX_US);
    // The real start position is unknown, so this first move is NOT speed limited.
    write_servos();
}

void loop() {
    // Bounded so a flood of input cannot starve the servo update.
    for (int i = 0; i < 64 && Serial.available() > 0; i++) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            char reply[64];
            line[line_len] = '\0';
            if (overflow) Serial.println("ERR line too long");
            // This PWM driver is for the 180 degree servo. Remove once a 360 pan driver exists.
            else if (strcmp(line, "MODE STAND") == 0) Serial.println("ERR no stand pan driver");
            else {
                turret.command(line, millis(), reply, sizeof reply);
                Serial.println(reply);
            }
            line_len = 0;
            overflow = false;
        } else if (line_len < sizeof line - 1) {
            line[line_len++] = c;
        } else {
            overflow = true;
        }
    }
    turret.update(millis());
    write_servos();
    delay(5);
}
