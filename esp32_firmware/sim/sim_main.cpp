// Lock-step simulator running the real firmware logic.
// stdin: "TICK <ms>" advances time; any other line goes to the turret.
#include <iostream>
#include <string>
#include <stdlib.h>
#include "turret_core.h"

int main() {
    Turret turret;
    uint32_t now = 0;
    turret.update(now);
    std::string line;
    while (std::getline(std::cin, line)) {
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.rfind("TICK ", 0) == 0) {
            long ms = atol(line.c_str() + 5);
            for (long i = 0; i < ms; i += 5) turret.update(now += 5);
            std::cout << "OK" << std::endl;
        } else {
            char reply[64];
            turret.command(line.c_str(), now, reply, sizeof reply);
            std::cout << reply << std::endl;
        }
    }
}
