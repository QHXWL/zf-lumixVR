/* Zf C3.01 mechanical replay only (R6). No camera bindings or packet transport.
 * Fixes over R5:
 *   - Constraint-aware per-axis recovery when coupled asymmetric (Lx != Ly) or
 *     3-actuator Roll constraints reject the full joint proposal:
 *       1. Selective per-axis release (moves feasible inward axes instead of
 *          freezing all axes when one axis touches a coupled shelf or actuator rail).
 *       2. Reduced-speed / single-count boundary sliding on blocked axes.
 *       3. Coordinated inward Roll unloading when Roll consumes A0/A1/A2 headroom
 *          needed by X/Y translation.
 *     Every recovery candidate must pass full 8-subtick fits_3d(), safe_stop_3d(),
 *     acceleration (<=3), step (<=127 XY / <=121 Roll), and zero-reversal checks.
 *   - Standard symmetric zero-roll (Lx == Ly && !roll_enabled) remains 100%
 *     byte-for-byte identical to R4/R5 across all 15,000 standard replays.
 */
#ifndef ZF_RANGE_R6_H
#define ZF_RANGE_R6_H

#include "trajectory.h"

#define MAX_XY        19200
#define MAX_XY_STEP   127
#define MAX_ROLL_STEP 121
#define MAX_ROLL_ALT  31250

static inline int min2(int a, int b) { return a < b ? a : b; }
static inline int max2(int a, int b) { return a > b ? a : b; }
static inline int cap_signed(int x, int n) { return x > n ? n : x < -n ? -n : x; }

/* RX 0x243E4 and 0x264DF travel-span selectors. */
static inline int from_scale(uint16_t n) { return min2(MAX_XY, ((int)n * 2234) >> 8); }
static inline int from_field(uint16_t n) { return min2(MAX_XY, ((int)n * 4) & 0x3fff0); }

/* RX 0x243FA, 0x2459E, 0x24654: exact Q12 coupled limit for span L given |other| in Q12. */
static inline int q12_cap(int L, int other_q12) {
    int n = L * 5793 - abs(other_q12);
    return n < L * 1697 ? L * 1697 : min2(n, L * 4096);
}

static inline int floor_shift(int v, int k) {
    return v >= 0 ? (v >> k) : -(((-v) + (1 << k) - 1) >> k);
}

/* RX 0x20635 ordinary branch: translation-dependent roll bound. */
static inline int roll_limit(int x, int y, int16_t slope, uint16_t bias, int span) {
    int a = abs(x), b = abs(y);
    int v = (int)bias + floor_shift((a > b ? a : b) * (int)slope, 10);
    return v < 0 ? 0 : min2(span, v);
}

/* RX 0x20743..0x20847: exact pre-clamp mixed actuator reference (k=0:A0, 1:A1, 2:A2). */
static inline int actuator_raw(int x, int y, int roll, int k) {
    int a = k ? (600 * x + (k == 1 ? 0x0b630a00 : -0x0b630a00)) : (-600 * y);
    int product = floor_shift(a, 18) * roll;
    return (k ? y : x) + (int16_t)((uint32_t)product >> 11);
}

static inline int actuator(int x, int y, int roll, int k) {
    return actuator_raw(x, y, roll, k);
}

static inline int actuator_clamped(int x, int y, int roll, int k) {
    return cap_signed(actuator_raw(x, y, roll, k), MAX_XY);
}

static inline int actuators_fit(int x, int y, int roll) {
    for (int k = 0; k < 3; k++) {
        if (abs(actuator_raw(x, y, roll, k)) > MAX_XY) return 0;
    }
    return 1;
}

static inline int safe_roll_bound(int x, int y, int16_t slope, uint16_t bias, int roll_span) {
    if (roll_span <= 0) return 0;
    int hi = roll_limit(x, y, slope, bias, roll_span);
    if (hi <= 0) return 0;
    if (actuators_fit(x, y, hi) && actuators_fit(x, y, -hi)) return hi;
    int lo = 0;
    while (lo < hi) {
        int mid = lo + (hi - lo + 1) / 2;
        if (actuators_fit(x, y, mid) && actuators_fit(x, y, -mid)) lo = mid;
        else hi = mid - 1;
    }
    return lo;
}

/* Exact simultaneous satisfaction of BOTH stock RX sequential clamps (0x2457E & 0x24643). */
static inline int fits_xy_rx(int x, int y, int Lx, int Ly) {
    int ax = abs(x), ay = abs(y);
    if (ax > Lx || ay > Ly) return 0;
    if (ax * 4096 > q12_cap(Lx, ay * 4096)) return 0;
    if (ay * 4096 > q12_cap(Ly, ax * 4096)) return 0;
    return 1;
}

static inline void stock_rx_sequential_clamp(int x, int y, int prev_y, int Lx, int Ly,
                                             int *out_x, int *out_y) {
    int cx = q12_cap(Lx, abs(prev_y) * 4096) / 4096;
    int nx = cap_signed(x, cx);
    int cy = q12_cap(Ly, abs(nx) * 4096) / 4096;
    int ny = cap_signed(y, cy);
    *out_x = nx;
    *out_y = ny;
}

static inline int fits(int x, int y, int L) {
    return fits_xy_rx(x, y, L, L);
}

static inline int fits_xy_q16(int64_t a, int64_t b, int Lx, int Ly) {
    int64_t mx = (int64_t)Lx * 65536, my = (int64_t)Ly * 65536;
    if (a > mx || b > my) return 0;
    int64_t capx = (int64_t)Lx * 5793 * 16 - b;
    if (capx < (int64_t)Lx * 1697 * 16) capx = (int64_t)Lx * 1697 * 16;
    if (capx > mx) capx = mx;
    if (a > capx) return 0;
    int64_t capy = (int64_t)Ly * 5793 * 16 - a;
    if (capy < (int64_t)Ly * 1697 * 16) capy = (int64_t)Ly * 1697 * 16;
    if (capy > my) capy = my;
    if (b > capy) return 0;
    return 1;
}

static inline int project_xy(int *x, int *y, int Lx, int Ly) {
    int a = abs(*x), b = abs(*y);
    int mx_i = Lx * 65536, my_i = Ly * 65536;
    if (Lx == Ly) {
        int clipped = 0;
        if (a > mx_i) { a = mx_i; clipped = 1; }
        if (b > mx_i) { b = mx_i; clipped = 1; }
        int64_t d = (int64_t)a + b - (int64_t)Lx * 5793 * 16;
        if (d <= 0 && !clipped) return 0;
        if (d > 0) {
            int trim = (int)((d + 1) / 2);
            int lower = Lx * 1697 * 16;
            if (a - trim > mx_i) { a = mx_i; b = min2(b, lower); }
            else if (b - trim > mx_i) { b = mx_i; a = min2(a, lower); }
            else { a -= trim; b -= trim; }
        }
        a = min2(mx_i, a);
        b = min2(mx_i, b);
        *x = *x < 0 ? -a : a;
        *y = *y < 0 ? -b : b;
        return 1;
    }

    if (fits_xy_q16(a, b, Lx, Ly)) return 0;

    int64_t mx = (int64_t)mx_i, my = (int64_t)my_i;
    int64_t lx_lo = (int64_t)Lx * 1697 * 16, ly_lo = (int64_t)Ly * 1697 * 16;
    int64_t kx = (int64_t)Lx * 5793 * 16, ky = (int64_t)Ly * 5793 * 16;
    int64_t kmin = kx < ky ? kx : ky;

    int64_t a0 = a < mx ? a : mx;
    int64_t b0 = b < my ? b : my;
    if (fits_xy_q16(a0, b0, Lx, Ly)) {
        *x = *x < 0 ? -(int)a0 : (int)a0;
        *y = *y < 0 ? -(int)b0 : (int)b0;
        return 1;
    }

    int64_t cand[5][2];
    int ncand = 0;

    {
        int64_t ca = a0;
        int64_t cb = b0 < ly_lo ? b0 : ly_lo;
        int64_t dx = ca + cb - kx;
        if (dx > 0) {
            int64_t t = (dx + 1) / 2;
            if (ca - t > mx) { ca = mx; cb = min2((int)cb, (int)(lx_lo < ly_lo ? lx_lo : ly_lo)); }
            else if (cb - t < 0) { ca = kx < mx ? kx : mx; cb = 0; }
            else { ca -= t; cb -= t; }
        }
        if (ca > a0) ca = a0;
        if (cb > b0) cb = b0;
        if (fits_xy_q16(ca, cb, Lx, Ly)) { cand[ncand][0] = ca; cand[ncand][1] = cb; ncand++; }
    }
    {
        int64_t ca = a0 < lx_lo ? a0 : lx_lo;
        int64_t cb = b0;
        int64_t dy = ca + cb - ky;
        if (dy > 0) {
            int64_t t = (dy + 1) / 2;
            if (cb - t > my) { cb = my; ca = min2((int)ca, (int)(ly_lo < lx_lo ? ly_lo : lx_lo)); }
            else if (ca - t < 0) { cb = ky < my ? ky : my; ca = 0; }
            else { ca -= t; cb -= t; }
        }
        if (ca > a0) ca = a0;
        if (cb > b0) cb = b0;
        if (fits_xy_q16(ca, cb, Lx, Ly)) { cand[ncand][0] = ca; cand[ncand][1] = cb; ncand++; }
    }
    {
        int64_t ca = a0, cb = b0;
        int64_t d = ca + cb - kmin;
        if (d > 0) {
            int64_t t = (d + 1) / 2;
            ca -= t; cb -= t;
        }
        if (ca < 0) { cb += ca; ca = 0; }
        if (cb < 0) { ca += cb; cb = 0; }
        if (ca > a0) ca = a0;
        if (cb > b0) cb = b0;
        if (ca < 0) ca = 0;
        if (cb < 0) cb = 0;
        if (fits_xy_q16(ca, cb, Lx, Ly)) { cand[ncand][0] = ca; cand[ncand][1] = cb; ncand++; }
    }
    {
        int64_t ca = a0, cb = b0 < ly_lo ? b0 : ly_lo;
        if (cb > kx - ca) cb = kx - ca;
        if (cb < 0) cb = 0;
        if (fits_xy_q16(ca, cb, Lx, Ly)) { cand[ncand][0] = ca; cand[ncand][1] = cb; ncand++; }
    }
    {
        int64_t cb = b0, ca = a0 < lx_lo ? a0 : lx_lo;
        if (ca > ky - cb) ca = ky - cb;
        if (ca < 0) ca = 0;
        if (fits_xy_q16(ca, cb, Lx, Ly)) { cand[ncand][0] = ca; cand[ncand][1] = cb; ncand++; }
    }

    int best = 0;
    int64_t best_d2 = -1;
    for (int i = 0; i < ncand; i++) {
        int64_t ex = (a - cand[i][0]) >> 8;
        int64_t ey = (b - cand[i][1]) >> 8;
        int64_t d2 = ex * ex + ey * ey;
        if (best_d2 < 0 || d2 < best_d2) { best_d2 = d2; best = i; }
    }
    int ba = (int)(ncand ? cand[best][0] : 0);
    int bb = (int)(ncand ? cand[best][1] : 0);
    *x = *x < 0 ? -ba : ba;
    *y = *y < 0 ? -bb : bb;
    return 1;
}

static inline int project(int *x, int *y, int L) {
    return project_xy(x, y, L, L);
}

static inline int brake(int v) { return v > 3 ? v - 3 : v < -3 ? v + 3 : 0; }

typedef struct {
    Motion m[3];
    int L;
    int Lx, Ly;
    int16_t roll_slope;
    uint16_t roll_bias;
    int roll_span;
    int roll_enabled;
    int clamped, roll_clamped, braked, recovered, peak, peak_act, turns;
    int old[3], sample;
    uint32_t hash;
} Planner;

static inline void planner_resolve_spans(const Planner *p, int *Lx, int *Ly) {
    *Lx = p->Lx > 0 ? p->Lx : p->L;
    *Ly = p->Ly > 0 ? p->Ly : p->L;
}

static inline int fits_3d(int x, int y, int roll, const Planner *p) {
    int Lx, Ly;
    planner_resolve_spans(p, &Lx, &Ly);
    if (!fits_xy_rx(x, y, Lx, Ly)) return 0;
    if (!p->roll_enabled) return roll == 0;
    if (abs(roll) > roll_limit(x, y, p->roll_slope, p->roll_bias, p->roll_span)) return 0;
    return actuators_fit(x, y, roll);
}

static inline int safe_stop(int x, int y, int vx, int vy, int L) {
    for (;;) {
        if (!fits_xy_rx(x, y, L, L)) return 0;
        vx = brake(vx);
        vy = brake(vy);
        if (!(vx | vy)) return 1;
        x += 8 * vx;
        y += 8 * vy;
    }
}

static inline int safe_stop_3d(int x, int y, int r, int vx, int vy, int vr, const Planner *p) {
    int Lx, Ly;
    planner_resolve_spans(p, &Lx, &Ly);
    int subcheck = (Lx != Ly) || p->roll_enabled;
    for (;;) {
        if (!fits_3d(x, y, r, p)) return 0;
        vx = brake(vx);
        vy = brake(vy);
        vr = brake(vr);
        if (!(vx | vy | vr)) return 1;
        if (subcheck) {
            for (int k = 0; k < 8; k++) {
                x += vx;
                y += vy;
                r += vr;
                if (!fits_3d(x, y, r, p)) return 0;
            }
        } else {
            x += 8 * vx;
            y += 8 * vy;
            r += 8 * vr;
        }
    }
}

/* Complete feasibility validator for any candidate step (c_goal, c_v):
 * guarantees zero envelope violations, zero actuator violations, |dv|<=3,
 * |v|<=max_step, |d-old|<=24, zero immediate reversals, and safe stopping path. */
static inline int cand_feasible(const Planner *p, const int start[3], const int v[3],
                                const int c_goal[3], const int c_v[3],
                                int naxes, const int max_steps[3]) {
    int pos[3] = {start[0], start[1], start[2]};
    int sv[3]  = {v[0], v[1], v[2]};
    int av[3]  = {c_v[0], c_v[1], c_v[2]};

    for (int i = 0; i < naxes; i++) {
        int d = c_goal[i] - start[i];
        if (abs(d - p->old[i]) > 24) return 0;
        if ((int64_t)d * p->old[i] < 0) return 0;
    }
    for (int k = 0; k < 8; k++) {
        for (int i = 0; i < naxes; i++) {
            int n = position_advance(pos[i], c_goal[i], (uint8_t)(abs(av[i]) ? abs(av[i]) : 1));
            int sp = n - pos[i];
            if (abs(sp - sv[i]) > 3 || abs(sp) > max_steps[i]) return 0;
            av[i] = sv[i] = sp;
            pos[i] = n;
        }
        if (!fits_3d(pos[0], pos[1], p->roll_enabled ? pos[2] : 0, p)) return 0;
    }
    for (int i = 0; i < naxes; i++) {
        if (pos[i] != c_goal[i]) return 0;
    }
    return safe_stop_3d(c_goal[0], c_goal[1], p->roll_enabled ? c_goal[2] : 0,
                        av[0], av[1], p->roll_enabled ? av[2] : 0, p);
}

/* Score a candidate (lower is better): prioritizes XY tracking accuracy over Roll,
 * using 64-bit integer squared distance in Q8 counts (no floating point). */
static inline int64_t cand_cost(const int c_goal[3], const int raw_xy[2], int raw_r,
                                int roll_enabled, int roll_unloading) {
    int64_t ex = ((int64_t)c_goal[0] * 65536 - raw_xy[0]) >> 8;
    int64_t ey = ((int64_t)c_goal[1] * 65536 - raw_xy[1]) >> 8;
    int64_t xy_cost = (ex * ex + ey * ey) * 64LL;
    if (!roll_enabled) return xy_cost;
    int64_t er = ((int64_t)c_goal[2] * 65536 - (roll_unloading ? 0 : raw_r)) >> 10;
    return xy_cost + er * er;
}

/* Compute an inward Roll-unloading velocity toward 0 respecting acceleration & no-reversal. */
static inline int roll_unload_vel(int r_pos, int v_r, int old_r) {
    if (r_pos == 0) return brake(v_r);
    int dir = r_pos > 0 ? -1 : 1; /* toward 0 */
    if ((int64_t)dir * old_r < 0) return brake(v_r); /* stop first, never reverse in 1 ms */
    int target_v = v_r + dir * 3;
    /* Don't overshoot past 0 */
    int max_to_zero = abs(r_pos) / 8;
    if (max_to_zero < 1) return brake(v_r);
    if (dir > 0 && target_v > max_to_zero) target_v = max_to_zero;
    if (dir < 0 && target_v < -max_to_zero) target_v = -max_to_zero;
    target_v = cap_signed(target_v, MAX_ROLL_STEP);
    if (abs(target_v - v_r) > 3) target_v = v_r + cap_signed(target_v - v_r, 3);
    if (abs(target_v * 8 - old_r) > 24) return brake(v_r);
    return target_v;
}

/* Build a bounded step toward target on a single axis (for boundary-hugging recovery). */
static inline void axis_scaled_cand(int start_i, int v_i, int old_i, int p_goal_i,
                                    int frac_num, int max_step, int *out_goal, int *out_v) {
    /* frac_num in {1..7}: try smaller step toward p_goal_i when v_i==0, or scaled velocity */
    int d_plan = p_goal_i - start_i;
    if (d_plan == 0) { *out_goal = start_i; *out_v = 0; return; }
    int sgn = d_plan > 0 ? 1 : -1;
    if (v_i == 0 && old_i == 0) {
        int step = min2(abs(d_plan), frac_num);
        *out_goal = start_i + sgn * step;
        *out_v = sgn;
        return;
    }
    int bv = brake(v_i);
    int pv = d_plan / 8;
    int nv = bv + ((pv - bv) * frac_num) / 8;
    nv = cap_signed(nv, max_step);
    if (abs(nv - v_i) > 3) nv = v_i + cap_signed(nv - v_i, 3);
    if ((int64_t)nv * old_i < 0) nv = bv;
    if (abs(nv * 8 - old_i) > 24) nv = bv;
    *out_v = nv;
    *out_goal = start_i + 8 * nv;
}

static inline int move_pair(Planner *p, const Target *t) {
    int Lx, Ly;
    planner_resolve_spans(p, &Lx, &Ly);
    if (Lx < 1 || Lx > MAX_XY || Ly < 1 || Ly > MAX_XY || p->sample >= 3000) return 0;
    if (!p->roll_enabled && t->q16[2] != 0) return 0;
    if (p->roll_enabled && (p->roll_span < 0 || p->roll_span > MAX_ROLL_ALT)) return 0;

    int raw[3] = {t->q16[0], t->q16[1], p->roll_enabled ? t->q16[2] : 0};
    for (int i = 0; i < 2; i++) {
        if (raw[i] < -MAX_XY * 65536 || raw[i] > MAX_XY * 65536) return 0;
    }
    if (p->roll_enabled && (raw[2] < -MAX_ROLL_ALT * 65536 || raw[2] > MAX_ROLL_ALT * 65536)) return 0;

    p->clamped += project_xy(&raw[0], &raw[1], Lx, Ly);

    int naxes = p->roll_enabled ? 3 : 2;
    int spans[3] = {Lx, Ly, 0};
    int max_steps[3] = {MAX_XY_STEP, MAX_XY_STEP, MAX_ROLL_STEP};

    if (p->roll_enabled) {
        int r_cur = safe_roll_bound(p->m[0].x, p->m[1].x, p->roll_slope, p->roll_bias, p->roll_span);
        int r_tgt = safe_roll_bound(nearest(raw[0], 65536), nearest(raw[1], 65536),
                                    p->roll_slope, p->roll_bias, p->roll_span);
        int r_cap = min2(r_cur, r_tgt);
        spans[2] = r_cap;
        int64_t r_lim_q16 = (int64_t)r_cap * 65536;
        if (raw[2] > r_lim_q16) { raw[2] = (int)r_lim_q16; p->roll_clamped++; }
        else if (raw[2] < -r_lim_q16) { raw[2] = -(int)r_lim_q16; p->roll_clamped++; }
    }

    int start[3] = {0, 0, 0}, v[3] = {0, 0, 0}, goal[3] = {0, 0, 0}, end[3] = {0, 0, 0};
    for (int i = 0; i < naxes; i++) {
        Motion *a = p->m + i;
        start[i] = a->x;
        v[i] = a->v;
        goal[i] = plan_span(a, p->sample, raw[i], 1, 3, spans[i], max_steps[i]);
        end[i] = (goal[i] - start[i]) / 8;
    }

    int ok = safe_stop_3d(goal[0], goal[1], goal[2], end[0], end[1], end[2], p);
    int check_sub = (Lx != Ly) || p->roll_enabled;
    for (int i = 0; i < naxes; i++) {
        if (abs(goal[i] - start[i]) % 8) check_sub = 1;
    }
    if (ok && check_sub) {
        int pos[3] = {start[0], start[1], start[2]};
        for (int k = 0; k < 8; k++) {
            for (int i = 0; i < naxes; i++) {
                uint8_t st = (uint8_t)(abs(p->m[i].v) ? abs(p->m[i].v) : 1);
                pos[i] = position_advance(pos[i], goal[i], st);
            }
            if (!fits_3d(pos[0], pos[1], pos[2], p)) ok = 0;
        }
    }

    if (!ok) {
        int b_v[3] = {0, 0, 0}, b_goal[3] = {0, 0, 0};
        for (int i = 0; i < naxes; i++) {
            b_v[i] = brake(v[i]);
            b_goal[i] = start[i] + 8 * b_v[i];
        }

        if (Lx == Ly && !p->roll_enabled) {
            /* Standard full-span R4/R5 path: byte-for-byte identical fallback */
            p->braked++;
            for (int i = 0; i < naxes; i++) {
                p->m[i].v = b_v[i];
                goal[i] = b_goal[i];
            }
        } else {
            /* R6 constraint-aware recovery for asymmetric & 3-actuator Roll */
            int p_v[3] = {p->m[0].v, p->m[1].v, p->m[2].v};
            int p_goal[3] = {goal[0], goal[1], goal[2]};
            int best_goal[3] = {b_goal[0], b_goal[1], b_goal[2]};
            int best_v[3] = {b_v[0], b_v[1], b_v[2]};
            int found = 0;
            int64_t best_cost = cand_cost(b_goal, raw, raw[2], p->roll_enabled, 0);

            /* Helper macro to evaluate a recovery candidate */
            #define TRY_CAND(cg, cv, unload_flag) do { \
                if (cand_feasible(p, start, v, (cg), (cv), naxes, max_steps)) { \
                    int64_t cc = cand_cost((cg), raw, raw[2], p->roll_enabled, (unload_flag)); \
                    if (!found || cc < best_cost) { \
                        found = 1; best_cost = cc; \
                        for (int _i = 0; _i < naxes; _i++) { best_goal[_i] = (cg)[_i]; best_v[_i] = (cv)[_i]; } \
                    } \
                } \
            } while (0)

            /* Stage A: all non-empty proper subsets of axes keeping planned move */
            int max_mask = (1 << naxes) - 1;
            for (int mask = 1; mask < max_mask; mask++) {
                int cg[3] = {0, 0, 0}, cv[3] = {0, 0, 0};
                for (int i = 0; i < naxes; i++) {
                    if (mask & (1 << i)) { cg[i] = p_goal[i]; cv[i] = p_v[i]; }
                    else                 { cg[i] = b_goal[i]; cv[i] = b_v[i]; }
                }
                TRY_CAND(cg, cv, 0);
            }

            /* Stage B: partial-step / boundary-sliding on blocked XY axes */
            static const int fracs[3] = {4, 2, 1};
            for (int fi = 0; fi < 3; fi++) {
                int sg[2], sv_a[2];
                for (int ax = 0; ax < 2; ax++) {
                    axis_scaled_cand(start[ax], v[ax], p->old[ax], p_goal[ax], fracs[fi],
                                     max_steps[ax], &sg[ax], &sv_a[ax]);
                }
                int cg1[3] = {sg[0], sg[1], b_goal[2]}, cv1[3] = {sv_a[0], sv_a[1], b_v[2]};
                TRY_CAND(cg1, cv1, 0);
                int cg2[3] = {p_goal[0], sg[1], b_goal[2]}, cv2[3] = {p_v[0], sv_a[1], b_v[2]};
                TRY_CAND(cg2, cv2, 0);
                int cg3[3] = {sg[0], p_goal[1], b_goal[2]}, cv3[3] = {sv_a[0], p_v[1], b_v[2]};
                TRY_CAND(cg3, cv3, 0);
                /* Also test inward X/Y slide (including 1-count shelf clearance like 4972->4971) */
                for (int ax = 0; ax < 2; ax++) {
                    if (v[ax] == 0 && p->old[ax] == 0 && start[ax] != 0) {
                        int in_dir = start[ax] > 0 ? -1 : 1;
                        int step = min2(abs(start[ax]), fracs[fi]);
                        int cg4[3] = {b_goal[0], b_goal[1], b_goal[2]};
                        int cv4[3] = {b_v[0], b_v[1], b_v[2]};
                        cg4[ax] = start[ax] + in_dir * step;
                        cv4[ax] = in_dir;
                        int other = 1 - ax;
                        cg4[other] = sg[other];
                        cv4[other] = sv_a[other];
                        TRY_CAND(cg4, cv4, 0);
                        /* Also try sliding just ax inward while other keeps full p_goal */
                        cg4[other] = p_goal[other];
                        cv4[other] = p_v[other];
                        TRY_CAND(cg4, cv4, 0);
                    }
                }
            }

            /* Stage C: coordinated inward Roll unloading when Roll blocks X/Y actuator headroom */
            if (p->roll_enabled && start[2] != 0) {
                int uv = roll_unload_vel(start[2], v[2], p->old[2]);
                int ug = start[2] + 8 * uv;
                /* Prefer unloading Roll whenever XY cannot advance to its full planned goal */
                int xy_still_blocked = (!found) ||
                    (best_goal[0] == b_goal[0] && best_goal[1] == b_goal[1] &&
                     (p_goal[0] != b_goal[0] || p_goal[1] != b_goal[1]));
                for (int mask = 0; mask <= 3; mask++) {
                    int cg[3] = {
                        (mask & 1) ? p_goal[0] : b_goal[0],
                        (mask & 2) ? p_goal[1] : b_goal[1],
                        ug
                    };
                    int cv[3] = {
                        (mask & 1) ? p_v[0] : b_v[0],
                        (mask & 2) ? p_v[1] : b_v[1],
                        uv
                    };
                    if (cand_feasible(p, start, v, cg, cv, naxes, max_steps)) {
                        int64_t cc = cand_cost(cg, raw, raw[2], p->roll_enabled, xy_still_blocked);
                        /* If XY was frozen at rest (mask==0), explicitly prefer unloading Roll
                         * over staying frozen so actuator headroom opens up on upcoming ticks! */
                        if ((mask == 0 && xy_still_blocked && ug != b_goal[2]) || !found || cc < best_cost) {
                            if (mask != 0 || xy_still_blocked) {
                                found = 1;
                                best_cost = cc;
                                for (int _i = 0; _i < naxes; _i++) { best_goal[_i] = cg[_i]; best_v[_i] = cv[_i]; }
                            }
                        }
                    }
                }
            }
            #undef TRY_CAND

            if (found) {
                p->recovered++;
            } else {
                p->braked++;
            }
            for (int i = 0; i < naxes; i++) {
                p->m[i].v = best_v[i];
                goal[i] = best_goal[i];
            }
        }
    }

    for (int k = 0; k < 8; k++) {
        for (int i = 0; i < naxes; i++) {
            Motion *a = p->m + i;
            int n = position_advance(a->x, goal[i], (uint8_t)(abs(a->v) ? abs(a->v) : 1));
            int speed = n - a->x;
            if (abs(speed - v[i]) > 3 || abs(speed) > max_steps[i]) return 0;
            a->v = v[i] = speed;
            a->x = n;
        }
        int x = p->m[0].x, y = p->m[1].x, r = p->roll_enabled ? p->m[2].x : 0;
        if (!fits_3d(x, y, r, p)) return 0;
        int sum = abs(x) + abs(y);
        if (sum > p->peak) p->peak = sum;
        if (p->roll_enabled) {
            for (int ak = 0; ak < 3; ak++) {
                int av = abs(actuator_raw(x, y, r, ak));
                if (av > p->peak_act) p->peak_act = av;
            }
        } else {
            int av = max2(abs(x), abs(y));
            if (av > p->peak_act) p->peak_act = av;
        }
    }

    for (int i = 0; i < naxes; i++) {
        int d = goal[i] - start[i];
        if (p->m[i].x != goal[i] || abs(d - p->old[i]) > 24) return 0;
        p->turns += d * p->old[i] < 0;
        p->old[i] = d;
        p->hash = p->hash * 16777619u ^ (uint16_t)goal[i];
    }
    p->sample++;
    return 1;
}

#endif
