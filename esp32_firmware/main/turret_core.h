#pragma once
#include <stddef.h>
#include <stdint.h>
#include "config.h"

// Hardware-independent turret logic. Builds on the ESP32 and on a PC.
enum class Mode { IDLE, AIM, SEARCH };

float clampf(float v, float lo, float hi);
float tilt_to_servo_deg(float tilt_deg);   // clamps to the tilt limits
int servo_deg_to_us(float servo_deg);      // clamps to the servo range

class Turret {
public:
    // Handle one command line; writes a one-line reply.
    // Commands: MODE WALL|STAND | PING | AIM <pan> <tilt> | SEARCH | STOP | STATUS
    void command(const char* line, uint32_t now_ms, char* reply, size_t reply_len);
    void update(uint32_t now_ms);

    Mode mode() const { return mode_; }
    float pan() const { return pan_; }
    float tilt() const { return tilt_; }
    bool settled() const { return settled_; }

private:
    void set_target(float pan, float tilt);
    void stop();
    float search_stop(int i) const;

    bool stand_ = false;

    Mode mode_ = Mode::IDLE;
    float pan_ = cfg::HOME_PAN_DEG, tilt_ = cfg::HOME_TILT_DEG;
    float target_pan_ = cfg::HOME_PAN_DEG, target_tilt_ = cfg::HOME_TILT_DEG;
    uint32_t last_update_ms_ = 0, last_rx_ms_ = 0, arrived_ms_ = 0;
    bool started_ = false, arrived_ = false, settled_ = false;
    int stop_index_ = 0, stop_step_ = 1;
};
