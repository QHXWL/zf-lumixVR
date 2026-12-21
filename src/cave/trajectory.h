#ifndef ZF_RANGE_TRAJECTORY_H
#define ZF_RANGE_TRAJECTORY_H

#include "direct.c"
#include "position.c"
#ifdef RANGE_SDK
#define abs(x) __builtin_abs(x)
#define llabs(x) __builtin_llabs(x)
#define assert(x) ((void)0)
#else
#include <assert.h>
#include <stdlib.h>
#endif

typedef struct {
    int32_t ring[3][16];
    int64_t sums[3];
    int prior, v, x, previous_position;
} Motion;

static int maxspeed_cap(int space, int delta, int max_step) {
    if (space <= 0) return 0;
    int lo = 0, hi = max_step + 1;
    while (hi - lo > 1) {
        int v = (hi + lo) / 2;
        int n = (v + delta - 1) / delta;
        if (8LL * ((int64_t)v * n - (int64_t)delta * n * (n - 1) / 2) <= (int64_t)space) lo = v;
        else hi = v;
    }
    return lo;
}

/* Native per-axis span-aware planner (fixes R4 hardcoded 19200).
 * When span == 19200 and max_step == 127, produces bit-for-bit identical output to R4. */
static int plan_span(Motion *s, int ms, int value, int width, int limit, int span, int max_step) {
    assert(width >= 1 && width <= 16 && limit >= 2 && limit <= 127);
    assert(span >= 0 && span <= 32767 && max_step >= 1 && max_step <= 127);
    int j = ms % width;
    for (int l = 0; l < 3; l++) {
        s->sums[l] += (int64_t)value - s->ring[l][j];
        s->ring[l][j] = value;
        value = nearest(s->sums[l], width);
    }
    int slope = nearest((int64_t)value - s->prior, 8);
    s->prior = value;

    int previous = s->x - s->previous_position;
    s->previous_position = s->x;
    int64_t gap = (int64_t)value - (int64_t)s->x * 65536;
    int drive = nearest(gap, 8);
    int cap = maxspeed_cap((int)(llabs(gap) / 65536), limit / 2, max_step) * 65536;
    if (cap < 65536) cap = 65536;
    if (drive > cap) drive = cap;
    if (drive < -cap) drive = -cap;
    int desired = slope + drive;

    if ((int64_t)previous * desired < 0 && abs(s->v) <= limit && abs(previous) <= limit * 8) {
        s->v = 0;
        return s->x;
    }
    if (abs(s->v) <= 1 && abs(desired) <= 65536) {
        int dist = nearest(gap + 8LL * slope, 65536);
        int deadband_x = span / 2;
        if (abs(s->x) < deadband_x && abs(slope) < 16384 && abs(dist) < 3) dist = 0;
        if ((int64_t)previous * dist < 0) dist = 0;
        if (dist > 8) dist = 8;
        if (dist < -8) dist = -8;
        int dest = s->x + dist;
        if (dest > span) dest = span;
        if (dest < -span) dest = -span;
        /* Guard against step > 8 if span shrank dynamically */
        if (dest - s->x > 8) dest = s->x + 8;
        if (s->x - dest > 8) dest = s->x - 8;
        if ((int64_t)previous * (dest - s->x) < 0) dest = s->x;
        s->v = (dest > s->x) - (dest < s->x);
        return dest;
    }

    int speed = s->v;
    if (abs(desired - speed * 65536) > 34000) speed = nearest(desired, 65536);
    if (speed > s->v + limit) speed = s->v + limit;
    if (speed < s->v - limit) speed = s->v - limit;
    if (speed > max_step) speed = max_step;
    if (speed < -max_step) speed = -max_step;
    if (speed * 8 - previous > limit * 8) --speed;
    if (previous - speed * 8 > limit * 8) ++speed;

    if (speed > 0 && (int64_t)span - s->x < 8LL * speed * ((speed + limit - 1) / limit)) {
        int room = maxspeed_cap(span - s->x, limit, max_step);
        if (speed > room) speed = room;
    }
    if (speed < 0 && (int64_t)span + s->x < 8LL * (-speed) * ((-speed + limit - 1) / limit)) {
        int room = maxspeed_cap(span + s->x, limit, max_step);
        if (-speed > room) speed = -room;
    }
    /* Re-enforce acceleration bound in case span shrank faster than deceleration limit */
    if (speed > s->v + limit) speed = s->v + limit;
    if (speed < s->v - limit) speed = s->v - limit;
    if (speed > max_step) speed = max_step;
    if (speed < -max_step) speed = -max_step;
    assert(abs(speed - s->v) <= limit && abs(speed) <= max_step);
    s->v = speed;
    return s->x + speed * 8;
}

static inline int plan(Motion *s, int ms, int value, int width, int limit) {
    return plan_span(s, ms, value, width, limit, 19200, 127);
}

#endif
