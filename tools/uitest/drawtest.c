/*
 * drawtest: draws every page and overlay of the UI into an off-screen buffer, prints how long each takes and
 * saves a screenshot of each one as shots/<name>.ppm (no display, no arm needed).
 * Includes ui.c directly so its static drawing functions can be called one by one.
 * Build: qcc -Vgcc_ntoaarch64le -Wall -I../../src -I../../third_party/freetype/include -o drawtest drawtest.c
 *        ../../src/gfx.c ../../src/gfx_font.c -lm -L../../third_party/lib-aarch64le -l:libfreetype.so.6 -Wl,--allow-shlib-undefined
 */
#include <stdlib.h>
#include <time.h>
#include <sys/stat.h>
#include "../../src/ui.c"

static uint32_t px[UI_W * UI_H];

static double ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }

static void shot(const char *name)
{
    char path[96];
    snprintf(path, sizeof(path), "shots/%s.ppm", name);
    FILE *f = fopen(path, "wb");
    if (!f) return;
    fprintf(f, "P6\n%d %d\n255\n", UI_W, UI_H);
    for (int i = 0; i < UI_W * UI_H; ++i) {
        uint32_t c = px[i];
        unsigned char rgb[3] = { (unsigned char)((c >> 16) & 0xFF), (unsigned char)((c >> 8) & 0xFF), (unsigned char)(c & 0xFF) };
        fwrite(rgb, 1, 3, f);
    }
    fclose(f);
}

static void draw(const char *name, gfx_t *g, ui_state_t *s, ui_nav_t *n)
{
    printf("%-18s ...", name); fflush(stdout);
    double t0 = ms();
    ui_draw(g, s, n);
    printf(" %.1f ms\n", ms() - t0); fflush(stdout);
    shot(name);
}

int main(void)
{
    gfx_t g = { px, UI_W, UI_H, UI_W };
    static ui_state_t s;
    ui_nav_t n;
    memset(&s, 0, sizeof(s));
    memset(&n, 0, sizeof(n));
    const float flo[5] = { 10, 10, 10, 10, 10 }, fhi[5] = { 110, 180, 180, 180, 120 }, fhome[5] = { 60, 90, 80, 60, 63 };
    const float fdps[5] = { 90, 90, 150, 180, 150 }, p[5] = { 64, 90, 87, 60, 45 };
    for (int i = 0; i < 5; ++i) {
        s.lo[i] = s.fac_lo[i] = flo[i]; s.hi[i] = s.fac_hi[i] = fhi[i]; s.home[i] = s.fac_home[i] = fhome[i];
        s.maxdps[i] = s.fac_dps[i] = fdps[i]; s.pos[i] = p[i];
    }
    s.hi[1] = 160; s.maxdps[4] = 120;
    s.grip_stop = 40; s.close_speed = 30; s.backoff = 2; s.hold_s = 3;
    s.base_lo = -4000; s.base_hi = 4000; s.base_speed = s.base_fac_speed = 400; s.base_steps = 820;
    s.speed = 3; s.data_ok = 1; s.pad_ok = 1; s.pca_ok = 1; s.rec_samples = 842; s.cfg_dirty = 1;
    s.pad_vid = 0x0d22; s.pad_pid = 0x0c31;
    s.pad_raw[0] = 0x02; s.pad_raw[1] = 0x01; s.pad_raw[2] = 0x02; s.pad_raw[3] = 200; s.pad_raw[4] = 128; s.pad_raw[5] = 128; s.pad_raw[6] = 40; s.pad_raw[7] = 180;
    s.ctl_exec_us = 180; s.ctl_exec_max_us = 420; s.ctl_late_max_us = 310; s.ctl_msgs = 12;
    snprintf(s.ip_cable, sizeof(s.ip_cable), "169.254.251.3");
    s.uptime_s = 3725;
    n.ctl_hz = 100.0f; n.frame_ms = 21.4f; n.ctl_link = 1;
    mkdir("shots", 0755);
    printf("fonts: %s\n", ui_init("/data/home/qnxuser/fonts") ? "missing" : "ok");

    draw("dash", &g, &s, &n);
    n.menu_open = 1; n.menu_idx = 2; draw("menu", &g, &s, &n);
    n.help = 1; draw("help", &g, &s, &n);
    n.help = 0; n.menu_open = 0;
    n.page = UI_PAGE_MODE; n.mode_sel = 2; draw("mode", &g, &s, &n);
    n.page = UI_PAGE_SETTINGS; n.motor_tab = 1; n.row_sel = 1; draw("settings_elbow", &g, &s, &n);
    n.motor_tab = 4; n.row_sel = 9; draw("settings_gripper", &g, &s, &n);
    n.motor_tab = 5; n.row_sel = 0; draw("settings_base", &g, &s, &n);
    n.page = UI_PAGE_CONTROLLER; draw("controller", &g, &s, &n);
    n.page = UI_PAGE_SAFETY; draw("safety", &g, &s, &n);
    n.page = UI_PAGE_SYSTEM; draw("system", &g, &s, &n);

    /* Learn with a trail, Auto with progress, then the e-stop overlay */
    n.page = UI_PAGE_DASH;
    s.mode = UI_LEARN;
    for (int i = 0; i < 120; ++i) {
        s.trail[i][0] = 64 + 30 * sinf(i * 0.05f); s.trail[i][1] = 90 + 40 * sinf(i * 0.03f); s.trail[i][2] = 87;
    }
    s.trail_n = 120; s.rec_samples = 120;
    draw("learn", &g, &s, &n);
    s.mode = UI_AUTO; s.play_index = 60; draw("auto", &g, &s, &n);
    s.mode = UI_MANUAL; s.estop = 1; s.estop_source = 2; s.estop_stage = 1; memcpy(s.estop_pose, s.pos, sizeof(s.pos)); s.estop_base = 820;
    draw("estop", &g, &s, &n);
    n.toast_frames = 10; snprintf(n.toast, sizeof(n.toast), "Settings saved"); s.estop = 0;
    draw("toast", &g, &s, &n);
    puts("all done");
    return 0;
}
