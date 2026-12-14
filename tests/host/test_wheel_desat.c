/* Host test for wheel_desat: scaling keeps the wheel-speed ratio and respects the limits. */
#include <math.h>
#include <stdio.h>
#include "wheel_desat.h"

#define R 0.04172f
#define B 0.08695f
static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { fails++; printf("FAIL: "); } else printf("ok:   "); printf(__VA_ARGS__); printf("\n"); } while (0)

/* body command -> wheel-frame targets, exactly as MODE_MBOT_VEL does */
static void wheels(float vx, float wz, float* wl, float* wr) { *wl = (vx - B * wz) / R; *wr = (-vx - B * wz) / R; }

int main(void) {
    wheel_desat_config_t c = wheel_desat_default_config();
    float wl, wr, k;

    wheels(0.3f, 0.0f, &wl, &wr);
    k = wheel_desat_scale(&c, wl, wr, 9.45f);
    CHECK(k == 1.0f, "0.3 m/s straight at 9.45 V is not limited (k = %.3f)", k);

    wheels(0.8f, 0.0f, &wl, &wr);
    k = wheel_desat_scale(&c, wl, wr, 9.45f);
    float v = 0.5f * R * (k * wl - k * wr);
    CHECK(fabsf(v - 0.95f * 14.84f * R) < 1e-3f, "0.8 m/s straight at 9.45 V -> k %.3f, %.3f m/s (right-wheel limit x 0.95 = %.3f)",
          k, v, 0.95f * 14.84f * R);
    CHECK(fabsf(k * wl + k * wr) < 1e-4f, "straight stays straight: wheel speeds equal and opposite");

    wheels(0.6f, 2.0f, &wl, &wr);            /* arc, radius 0.3 m, outer (right) wheel fastest */
    k = wheel_desat_scale(&c, wl, wr, 9.45f);
    float vx = 0.5f * R * (k * wl - k * wr), wz = -R * (k * wl + k * wr) / (2.0f * B);
    CHECK(k < 1.0f && fabsf(vx / wz - 0.3f) < 1e-4f, "0.6 m/s, 2 rad/s arc: k %.3f, radius kept at %.4f m", k, vx / wz);
    CHECK(fabsf(k * wr) <= wheel_desat_limit(&c, 1, wr, 9.45f) + 1e-4f, "outer wheel within its limit");

    wheels(0.8f, 0.0f, &wl, &wr);
    k = wheel_desat_scale(&c, wl, wr, 9.45f);
    float k_lo = wheel_desat_scale(&c, wl, wr, 9.0f), k_hi = wheel_desat_scale(&c, wl, wr, 11.0f);
    CHECK(k_lo < k && k_hi > k, "lower battery -> lower limit (k %.3f at 9.0 V, %.3f at 9.45 V, %.3f at 11.0 V)", k_lo, k, k_hi);

    k = wheel_desat_scale(&c, wl, wr, 5.0f);
    CHECK(fabsf(k - wheel_desat_scale(&c, wl, wr, c.v_ref)) < 1e-6f, "implausible voltage (USB only) -> uses v_ref, not a near-zero limit");

    wheels(0.0f, 3.0f, &wl, &wr);
    CHECK(wheel_desat_scale(&c, wl, wr, 9.45f) == 1.0f, "3 rad/s spin is not limited");

    printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails);
    return fails != 0;
}
