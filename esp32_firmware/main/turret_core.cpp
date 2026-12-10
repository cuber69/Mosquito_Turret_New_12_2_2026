#include "turret_core.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float tilt_to_servo_deg(float tilt_deg) {
    float t = clampf(tilt_deg, cfg::TILT_MIN_DEG, cfg::TILT_MAX_DEG);
    return clampf(cfg::TILT_LEVEL_SERVO_DEG + cfg::TILT_DIRECTION * t, 0.0f, cfg::SERVO_RANGE_DEG);
}

int servo_deg_to_us(float servo_deg) {
    float d = clampf(servo_deg, 0.0f, cfg::SERVO_RANGE_DEG);
    return (int)lroundf(cfg::PULSE_MIN_US +
                        d / cfg::SERVO_RANGE_DEG * (cfg::PULSE_MAX_US - cfg::PULSE_MIN_US));
}

void Turret::set_target(float pan, float tilt) {
    // Pan never wraps, so reaching the far side unwinds the long way round.
    pan = clampf(pan, stand_ ? cfg::STAND_PAN_MIN_DEG : cfg::PAN_MIN_DEG,
                 stand_ ? cfg::STAND_PAN_MAX_DEG : cfg::PAN_MAX_DEG);
    tilt = clampf(tilt, cfg::TILT_MIN_DEG, cfg::TILT_MAX_DEG);
    if (pan != target_pan_ || tilt != target_tilt_) {
        target_pan_ = pan;
        target_tilt_ = tilt;
        arrived_ = settled_ = false;
    }
}

float Turret::search_stop(int i) const {
    return stand_ ? cfg::STAND_STOPS_DEG[i] : cfg::SEARCH_STOPS_DEG[i];
}

void Turret::stop() {  // hold the current position
    mode_ = Mode::IDLE;
    set_target(pan_, tilt_);
}

void Turret::command(const char* line, uint32_t now_ms, char* reply, size_t n) {
    update(now_ms);  // apply any timeout before this line can refresh the link
    float p, t;
    char extra;
    if (strcmp(line, "PING") == 0) {
        snprintf(reply, n, "OK");
    } else if (strcmp(line, "MODE STAND") == 0 || strcmp(line, "MODE WALL") == 0) {
        stand_ = line[5] == 'S';
        stop();
        set_target(pan_, tilt_);  // pulls the position inside the new limits
        snprintf(reply, n, "OK");
    } else if (strcmp(line, "STOP") == 0) {
        stop();
        snprintf(reply, n, "OK");
    } else if (strcmp(line, "SEARCH") == 0) {
        if (mode_ != Mode::SEARCH) {
            mode_ = Mode::SEARCH;
            stop_index_ = 0;
            stop_step_ = 1;
            set_target(search_stop(0), cfg::HOME_TILT_DEG);
        }
        snprintf(reply, n, "OK");
    } else if (strncmp(line, "AIM ", 4) == 0 &&
               sscanf(line + 4, "%f %f %c", &p, &t, &extra) == 2 &&
               isfinite(p) && isfinite(t)) {
        mode_ = Mode::AIM;
        set_target(p, t);
        snprintf(reply, n, "OK");
    } else if (strcmp(line, "STATUS") == 0) {
        const char* m = mode_ == Mode::AIM ? "AIM" : mode_ == Mode::SEARCH ? "SEARCH" : "IDLE";
        snprintf(reply, n, "STATE %s %.2f %.2f %d", m, pan_, tilt_, settled_ ? 1 : 0);
    } else {
        snprintf(reply, n, "ERR bad command");
        return;  // garbage does not keep the link alive
    }
    last_rx_ms_ = now_ms;
}

static float approach(float cur, float target, float step) {
    if (fabsf(target - cur) <= step) return target;
    return cur + (target > cur ? step : -step);
}

void Turret::update(uint32_t now_ms) {
    if (!started_) {
        started_ = true;
        last_update_ms_ = now_ms;
    }
    // Unsigned subtraction stays correct when millis() wraps.
    uint32_t dt = now_ms - last_update_ms_;
    last_update_ms_ = now_ms;

    if (mode_ != Mode::IDLE && now_ms - last_rx_ms_ > cfg::LINK_TIMEOUT_MS) stop();

    // Cap the step so a stalled loop cannot cause a large jump.
    float step = cfg::MAX_SPEED_DEG_S * (dt > 50 ? 50 : dt) / 1000.0f;
    pan_ = approach(pan_, target_pan_, step);
    tilt_ = approach(tilt_, target_tilt_, step);

    if (pan_ != target_pan_ || tilt_ != target_tilt_) {
        arrived_ = settled_ = false;
        return;
    }
    if (!arrived_) {
        arrived_ = true;
        arrived_ms_ = now_ms;
    }
    settled_ = now_ms - arrived_ms_ >= cfg::SETTLE_MS;

    if (mode_ == Mode::SEARCH && now_ms - arrived_ms_ >= cfg::SETTLE_MS + cfg::DWELL_MS) {
        if (stop_index_ + stop_step_ < 0 || stop_index_ + stop_step_ >=
                (stand_ ? cfg::STAND_STOP_COUNT : cfg::SEARCH_STOP_COUNT))
            stop_step_ = -stop_step_;
        stop_index_ += stop_step_;
        set_target(search_stop(stop_index_), cfg::HOME_TILT_DEG);
    }
}
