#pragma once

#include "arduboy_rt.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Execute up to `max_cycles` AVR cycles of `cpu->flash` via fast interpreter */
void avr_interp_run(ArduboyCPU *cpu, uint32_t max_cycles);

#ifdef __cplusplus
}
#endif
