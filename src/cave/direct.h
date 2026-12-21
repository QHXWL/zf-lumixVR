#pragma once
#include <stdint.h>
/* Mechanical target coordinates in reference counts Q16. No bus access.
 * Speed is calibrated displacement per 250 us, Q16. Cutoffs in mHz.
 * Caller owns the state, zero-initialized, and must stop on invalid output. */
typedef struct { int64_t z[3][3]; uint32_t sequence; uint8_t valid; } Direct;
typedef struct { int32_t q16[3]; uint32_t clipped; } Target;
int direct_tick(Direct *state, uint32_t sequence, const int32_t velocity[3], const uint32_t fc[3][3], Target *out);
void direct_reset(Direct *state);
