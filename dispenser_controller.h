#ifndef DISPENSER_CONTROLLER_H
#define DISPENSER_CONTROLLER_H

#include <stdint.h>

void controller_init(uint64_t now_ms);
void controller_tick(uint64_t now_ms);

#endif
