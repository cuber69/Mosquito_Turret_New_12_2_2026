#include <math.h>
#include <stdio.h>
#include <string.h>
#include "turret_core.h"

static int failures = 0;
#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); failures++; } } while (0)

static char reply[64];
static void send(Turret& t, const char* s, uint32_t now) { t.command(s, now, reply, sizeof reply); }
// Run while pinging so the link stays alive.
static void run(Turret& t, uint32_t& now, uint32_t ms) {
    for (uint32_t i = 0; i < ms; i += 5) {
        t.update(now += 5);
        if (i % 100 == 0) send(t, "PING", now);
    }
}

int main() {
    CHECK(servo_deg_to_us(0) == 500);
    CHECK(servo_deg_to_us(90) == 1500);
    CHECK(servo_deg_to_us(180) == 2500);
    CHECK(servo_deg_to_us(999) == 2500);
    CHECK(tilt_to_servo_deg(-90) == tilt_to_servo_deg(cfg::TILT_MIN_DEG));
    CHECK(tilt_to_servo_deg(90) == tilt_to_servo_deg(cfg::TILT_MAX_DEG));

    { Turret t; uint32_t now = 0; t.update(now);
      send(t, "AIM 500 -500", now); CHECK(strcmp(reply, "OK") == 0);
      t.update(now += 10);
      CHECK(fabsf(t.pan() - 90) <= 1.21f);  // slew limited
      run(t, now, 3000);
      CHECK(t.pan() == 180 && t.tilt() == -15 && t.settled()); }

    { Turret t; uint32_t now = 0;
      const char* bad[] = {"", "AIM", "AIM 1", "AIM nan 0", "AIM inf 0", "AIM 1 2 3", "FIRE", "PINGX"};
      for (const char* b : bad) { send(t, b, now); CHECK(strncmp(reply, "ERR", 3) == 0); }
      CHECK(t.mode() == Mode::IDLE); }

    { Turret t; uint32_t now = 0; t.update(now);  // timeout holds position
      send(t, "AIM 180 0", now);
      for (int i = 0; i < 200; i++) t.update(now += 5);
      CHECK(t.mode() == Mode::IDLE);
      float held = t.pan();
      CHECK(held > 90 && held < 180);
      t.update(now += 1000); CHECK(t.pan() == held); }

    { Turret t; uint32_t now = 0; t.update(now);  // late PING cannot revive motion
      send(t, "SEARCH", now);
      send(t, "PING", now += 5000);
      CHECK(t.mode() == Mode::IDLE); }

    { Turret t; uint32_t now = 0xFFFFFF00u; t.update(now);  // millis wrap
      send(t, "AIM 100 0", now); run(t, now, 1000);
      CHECK(t.mode() == Mode::AIM && t.pan() == 100 && t.settled()); }

    { Turret t; uint32_t now = 0; t.update(now);  // search order
      send(t, "SEARCH", now);
      float seen[6]; int n = 0; bool was = false;
      for (int i = 0; i < 4000 && n < 6; i++) {
          run(t, now, 5);
          if (t.settled() && !was) seen[n++] = t.pan();
          was = t.settled();
      }
      const float want[6] = {30, 90, 150, 90, 30, 90};
      CHECK(n == 6);
      for (int i = 0; i < n; i++) CHECK(seen[i] == want[i]); }

    { Turret t; uint32_t now = 0; t.update(now);  // stand mode range and search
      send(t, "MODE STAND", now); send(t, "AIM -999 0", now); run(t, now, 4000);
      CHECK(t.pan() == -90);
      send(t, "MODE WALL", now); run(t, now, 2000); CHECK(t.pan() == 0);
      send(t, "MODE STAND", now); send(t, "SEARCH", now);
      float top = 0;
      for (int i = 0; i < 4000; i++) { run(t, now, 5); if (t.pan() > top) top = t.pan(); }
      CHECK(top == 234); }

    printf(failures ? "%d FAILURES\n" : "all firmware tests passed\n", failures);
    return failures != 0;
}
