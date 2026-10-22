/*
 * On-screen UI for the 7" HDMI display (see ui.h). Layout follows the web preview:
 * top bar 52 px, page tabs 34 px, page area 86..564, hint bar 36 px.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "ui.h"
#include "gfx_font.h"
#include "arm_ipc.h"

/* ---------------- palette (same tokens as the preview) ---------------- */
#define C_INK    GFX_RGB(0x0c, 0x0b, 0x0a)
#define C_PANEL  GFX_RGB(0x16, 0x14, 0x12)
#define C_PANEL2 GFX_RGB(0x1e, 0x1b, 0x18)
#define C_TABS   GFX_RGB(0x10, 0x0e, 0x0d)
#define C_RULE   GFX_RGB(0x2e, 0x2a, 0x26)
#define C_GRID   GFX_RGB(0x21, 0x1e, 0x1b)
#define C_MUTE   GFX_RGB(0x8d, 0x85, 0x7c)
#define C_PAPER  GFX_RGB(0xf4, 0xef, 0xe8)
#define C_ORANGE GFX_RGB(0xff, 0x7a, 0x1a)
#define C_ODIM   GFX_RGB(0x5a, 0x2c, 0x0e)
#define C_DARKTX GFX_RGB(0x12, 0x08, 0x00)
#define C_OK     GFX_RGB(0x57, 0xd6, 0x8d)
#define C_WARN   GFX_RGB(0xf2, 0xd1, 0x4b)
#define C_STOP   GFX_RGB(0xff, 0x3b, 0x30)
#define C_STOPD  GFX_RGB(0x2a, 0x07, 0x05)

#define DEG "\xC2\xB0"
#define DOT " \xC2\xB7 "

/* gripper-protection and base defaults (must match servotest.c) */
#define F_GRIP_STOP   40.0f
#define F_CLOSE_SPEED 30.0f
#define F_BACKOFF     2.0f
#define F_HOLD_S      3.0f

/* ---------------- fonts ---------------- */
static gfx_font_t *f_brand, *f_title, *f_chip, *f_tab, *f_label, *f_jname, *f_val, *f_mono, *f_small, *f_body;

int ui_init(const char *dir)
{
    char ox[256], pm[256], ps[256];
    snprintf(ox, sizeof(ox), "%s/Oxanium.ttf", dir);
    snprintf(pm, sizeof(pm), "%s/IBMPlexMono-SemiBold.ttf", dir);
    snprintf(ps, sizeof(ps), "%s/IBMPlexSansCondensed-Medium.ttf", dir);
    f_brand = gfx_font_open(ox, 24, 800);  gfx_font_tracking(f_brand, 2);
    f_title = gfx_font_open(ox, 32, 800);  gfx_font_tracking(f_title, 3);
    f_chip  = gfx_font_open(ox, 18, 700);  gfx_font_tracking(f_chip, 3);
    f_tab   = gfx_font_open(ox, 15, 600);  gfx_font_tracking(f_tab, 2);
    f_label = gfx_font_open(ox, 13, 600);  gfx_font_tracking(f_label, 3);
    f_jname = gfx_font_open(ox, 19, 700);  gfx_font_tracking(f_jname, 2);
    f_val   = gfx_font_open(pm, 32, 0);
    f_mono  = gfx_font_open(pm, 15, 0);
    f_small = gfx_font_open(pm, 12, 0);
    f_body  = gfx_font_open(ps, 16, 0);
    return (f_brand && f_val && f_body) ? 0 : -1;
}

/* text helpers: use the TrueType font when loaded, else the 5x7 bitmap font */
static int text(gfx_t *g, gfx_font_t *f, int x, int y, const char *s, uint32_t c)
{
    if (f) return gfx_font_text(g, f, x, y, s, c);
    return gfx_text(g, x, y, s, 2, c);
}
static int text_w(gfx_font_t *f, const char *s) { return f ? gfx_font_width(f, s) : gfx_text_w(s, 2); }
static int text_h(gfx_font_t *f) { return f ? gfx_font_height(f) : 16; }
static void text_r(gfx_t *g, gfx_font_t *f, int right, int y, const char *s, uint32_t c) { text(g, f, right - text_w(f, s), y, s, c); }

/* word-wrapped text inside width w; returns the y after the last line */
static int text_wrap(gfx_t *g, gfx_font_t *f, int x, int y, int w, const char *s, uint32_t c)
{
    char line[224], word[64];
    int lh = text_h(f) + 2;
    line[0] = 0;
    while (*s) {
        int n = 0;
        while (*s == ' ') s++;
        while (*s && *s != ' ' && n < (int)sizeof(word) - 1) word[n++] = *s++;
        word[n] = 0;
        if (!n) break;
        char test[sizeof(line) + sizeof(word) + 2];
        snprintf(test, sizeof(test), "%s%s%s", line, line[0] ? " " : "", word);
        const char *keep = test;
        if (line[0] && text_w(f, test) > w) { text(g, f, x, y, line, c); y += lh; keep = word; }
        size_t len = strlen(keep);
        if (len >= sizeof(line)) len = sizeof(line) - 1;
        memmove(line, keep, len);
        line[len] = 0;
    }
    if (line[0]) { text(g, f, x, y, line, c); y += lh; }
    return y;
}

static void box(gfx_t *g, int x, int y, int w, int h, uint32_t fill, uint32_t line)
{
    gfx_fill(g, x, y, w, h, fill);
    gfx_frame(g, x, y, w, h, 1, line);
}

/* small key cap used in the hint bar, e.g. [BACK] */
static int keycap(gfx_t *g, int x, int y, const char *s)
{
    int w = text_w(f_small, s) + 12;
    gfx_frame(g, x, y, w, 20, 1, C_PAPER);
    text(g, f_small, x + 6, y + 2, s, C_PAPER);
    return x + w;
}

static int pill(gfx_t *g, int x, int y, const char *s, uint32_t led)
{
    int w = text_w(f_small, s) + 26;
    gfx_frame(g, x, y, w, 24, 1, C_RULE);
    gfx_disc(g, x + 10, y + 12, 4, led);
    text(g, f_small, x + 18, y + 4, s, C_PAPER);
    return x + w + 8;
}

static const char *pad_name(const ui_state_t *s)
{
    if (!s->pad_ok) return "no controller";
    if (s->pad_vid == 0x0d22 && s->pad_pid == 0x0c31) return "Cosmic Byte Blitz";
    if (s->pad_vid == 0x2563 && s->pad_pid == 0x057a) return "Cosmic Byte Ares";
    return "gamepad";
}

/* ---------------- frame: top bar, tabs, hint bar ---------------- */
static const char *MODE_NAME[] = { "MANUAL", "LEARN", "AUTO" };
static const char *PAGE_NAME[UI_PAGES] = { "Dashboard", "Mode", "Settings", "Controller", "Safety", "System" };
static const char *PAGE_TAB[UI_PAGES]  = { "DASHBOARD", "MODE", "SETTINGS", "CONTROLLER", "SAFETY", "SYSTEM" };
static const char *PAGE_DESC[UI_PAGES] = { "Live state of the arm", "Manual, Learn or Auto", "Limits, speeds, gripper, base",
                                           "Live buttons and sticks", "E-stop button and test", "Tasks, timing, network" };

const char *ui_page_name(int page) { return (page >= 0 && page < UI_PAGES) ? PAGE_NAME[page] : "?"; }

static void top_bar(gfx_t *g, const ui_state_t *s)
{
    char b[48];
    gfx_fill(g, 0, 0, UI_W, 52, C_INK);
    gfx_fill(g, 0, 51, UI_W, 1, C_RULE);
    gfx_fill(g, 18, 19, 14, 14, C_ORANGE);
    int x = text(g, f_brand, 42, 12, "QNX ARM", C_PAPER) + 22;

    const char *m = s->estop ? "E-STOP" : MODE_NAME[s->mode];
    int cw = 150, cx = x;
    if (s->estop) gfx_fill(g, cx, 9, cw, 34, C_STOP);
    else if (s->mode == UI_LEARN) gfx_fill(g, cx, 9, cw, 34, C_ORANGE);
    else gfx_frame(g, cx, 9, cw, 34, 2, s->mode == UI_AUTO ? C_ORANGE : C_PAPER);
    uint32_t tc = s->estop ? C_PAPER : s->mode == UI_LEARN ? C_DARKTX : s->mode == UI_AUTO ? C_ORANGE : C_PAPER;
    int tw = text_w(f_chip, m);
    gfx_disc(g, cx + (cw - tw) / 2 - 10, 26, 4, tc);
    text(g, f_chip, cx + (cw - tw) / 2 + 2, 15, m, tc);
    x = cx + cw + 22;

    x = text(g, f_small, x, 18, "SPEED", C_MUTE) + 8;
    for (int i = 0; i < 10; ++i) gfx_fill(g, x + i * 12, 18, 9, 17, i < s->speed ? C_ORANGE : C_RULE);
    snprintf(b, sizeof(b), "%d/10", s->speed);
    x = text(g, f_mono, x + 128, 16, b, C_PAPER) + 14;

    if (s->cfg_dirty) {                                 /* settings changed but not saved */
        int w = text_w(f_small, "UNSAVED") + 14;
        gfx_fill(g, x, 15, w, 22, C_WARN);
        text(g, f_small, x + 7, 18, "UNSAVED", C_DARKTX);
    }

    unsigned h = s->uptime_s / 3600, mi = (s->uptime_s / 60) % 60, se = s->uptime_s % 60;
    char up[24];
    snprintf(up, sizeof(up), "UP %02u:%02u:%02u", h, mi, se);
    int wpad = text_w(f_small, "PAD") + 34, wpca = text_w(f_small, "PCA9685") + 34;
    int west = text_w(f_small, s->estop ? "E-STOP ON" : "E-STOP ARMED") + 34, wup = text_w(f_small, up) + 26;
    int px = UI_W - 16 - (wpad + wpca + west + wup);
    px = pill(g, px, 14, "PAD", s->pad_ok ? C_OK : C_STOP);
    px = pill(g, px, 14, "PCA9685", s->pca_ok ? C_OK : C_STOP);
    px = pill(g, px, 14, s->estop ? "E-STOP ON" : "E-STOP ARMED", s->estop ? C_STOP : C_OK);
    gfx_frame(g, px, 14, wup - 8, 24, 1, C_RULE);
    text(g, f_small, px + 9, 18, up, C_MUTE);
}

static void tabs(gfx_t *g, int active)
{
    gfx_fill(g, 0, 52, UI_W, 34, C_TABS);
    gfx_fill(g, 0, 85, UI_W, 1, C_RULE);
    int x = 18;
    for (int i = 0; i < UI_PAGES; ++i) {
        int w = text_w(f_tab, PAGE_TAB[i]) + 28;
        text(g, f_tab, x + 14, 52 + (34 - text_h(f_tab)) / 2, PAGE_TAB[i], i == active ? C_PAPER : C_MUTE);
        if (i == active) gfx_fill(g, x, 82, w, 3, C_ORANGE);
        x += w;
    }
    int wa = text_w(f_small, " all pages");
    int wk = text_w(f_small, "BACK") + 12;
    keycap(g, UI_W - 18 - wa - wk, 59, "BACK");
    text(g, f_small, UI_W - 18 - wa, 62, " all pages", C_MUTE);
}

/* hint bar: pairs of key cap(s) and a word */
static void hints(gfx_t *g, const char *const *items, int n)
{
    int y = 564;
    gfx_fill(g, 0, y, UI_W, 36, C_INK);
    gfx_fill(g, 0, y, UI_W, 1, C_RULE);
    int x = 16;
    for (int i = 0; i + 1 < n; i += 2) {
        char keys[32];
        snprintf(keys, sizeof(keys), "%s", items[i]);
        char *tok = strtok(keys, "+");
        while (tok) { x = keycap(g, x, y + 8, tok) + 4; tok = strtok(NULL, "+"); }
        x = text(g, f_body, x + 4, y + 8, items[i + 1], C_MUTE) + 20;
    }
}

static void hint_bar(gfx_t *g, const ui_state_t *s, const ui_nav_t *n)
{
    if (s->estop) { const char *h[] = { "START+BACK", "hold 2 s to reset (release the button first)" }; hints(g, h, 2); return; }
    if (n->help) { const char *h[] = { "X", "Close help", "B", "Close help" }; hints(g, h, 4); return; }
    if (n->confirm_learn) { const char *h[] = { "A", "Start recording", "B", "Cancel" }; hints(g, h, 4); return; }
    if (n->menu_open) { const char *h[] = { "UP+DOWN", "Choose", "A", "Open", "B", "Close", "X", "Help" }; hints(g, h, 8); return; }
    switch (n->page) {
    case UI_PAGE_DASH:     { const char *h[] = { "BACK", "Menu", "START", "Stop", "LB+RB", "Speed", "Y", "Straight", "X", "Home pose" }; hints(g, h, 10); break; }
    case UI_PAGE_MODE:     { const char *h[] = { "LEFT+RIGHT", "Choose", "A", "Start mode", "B", "Back", "X", "Help" }; hints(g, h, 8); break; }
    case UI_PAGE_SETTINGS: { const char *h[] = { "LB+RB", "Motor", "UP+DOWN", "Choose", "LEFT+RIGHT", "Change", "A", "Select", "B", "Back" }; hints(g, h, 10); break; }
    case UI_PAGE_SAFETY:   { const char *h[] = { "A", "Test the e-stop", "B", "Back", "X", "Help" }; hints(g, h, 6); break; }
    default:               { const char *h[] = { "B", "Back to Dashboard", "BACK", "Menu", "X", "Help" }; hints(g, h, 6); break; }
    }
}

/* ---------------- shared drawing ---------------- */
static int deg_x(float v, int x, int w) { if (v < 0) v = 0; if (v > 180) v = 180; return x + (int)lroundf(v / 180.0f * (float)w); }

static void joint_bar(gfx_t *g, const ui_state_t *s, int j, int x, int y, int w)
{
    gfx_fill(g, x, y + 12, w, 4, C_RULE);
    int a = deg_x(s->lo[j], x, w), b = deg_x(s->hi[j], x, w);
    gfx_fill(g, a, y + 9, b - a, 10, C_ODIM);
    gfx_fill(g, deg_x(s->fac_lo[j], x, w), y + 4, 1, 20, C_MUTE);
    gfx_fill(g, deg_x(s->fac_hi[j], x, w), y + 4, 1, 20, C_MUTE);
    int hx = deg_x(s->home[j], x, w);
    gfx_disc(g, hx, y + 14, 5, C_INK); gfx_ring(g, hx, y + 14, 5, 2, C_PAPER);
    if (j == UI_GRIPPER) {
        int gx = deg_x(s->grip_stop, x, w);
        for (int d = 0; d < 28; d += 6) gfx_fill(g, gx, y + d, 2, 3, C_PAPER);
    }
    int cx = deg_x(s->pos[j], x, w);
    gfx_fill(g, cx - 1, y + 1, 3, 26, C_ORANGE);
}

/* Side-view kinematics. Angles where each joint is straight / vertical were read from the real arm
 * (photo 2026-10-23: arm straight up at shoulder 64, elbow 90.6, wrist 1 87.2). Link angles are measured from the
 * horizontal; DIR_* = +1 means a larger servo angle leans that link to the right of the drawing. */
#define S_UP        64.0f
#define E_STRAIGHT  90.0f
#define W_STRAIGHT  87.0f
#define DIR_S       1.0f
#define DIR_E       1.0f
#define DIR_W       -1.0f       /* flipped 2026-10-23: owner saw the real wrist 1 move opposite to the drawing */
#define L1          80.0f
#define L2          70.0f
#define L3          30.0f

static void arm_points(float sh, float el, float w1, int bx, int by, int px[4], int py[4], float *t3out)
{
    const float r = (float)M_PI / 180.0f;
    float t1 = (90.0f - (sh - S_UP) * DIR_S) * r;
    float t2 = t1 - (el - E_STRAIGHT) * DIR_E * r;
    float t3 = t2 - (w1 - W_STRAIGHT) * DIR_W * r;
    px[0] = bx; py[0] = by - 34;
    px[1] = px[0] + (int)(L1 * cosf(t1)); py[1] = py[0] - (int)(L1 * sinf(t1));
    px[2] = px[1] + (int)(L2 * cosf(t2)); py[2] = py[1] - (int)(L2 * sinf(t2));
    px[3] = px[2] + (int)(L3 * cosf(t3)); py[3] = py[2] - (int)(L3 * sinf(t3));
    if (t3out) *t3out = t3;
}

static void arm_view(gfx_t *g, const ui_state_t *s, int x0, int y0, int w, int h)
{
    for (int gx = x0; gx < x0 + w; gx += 24) gfx_fill(g, gx, y0, 1, h - 30, C_GRID);
    for (int gy = y0 + h - 30; gy > y0; gy -= 24) gfx_fill(g, x0, gy, w, 1, C_GRID);
    gfx_fill(g, x0, y0 + h - 30, w, 2, GFX_RGB(0x4a, 0x44, 0x3e));
    int bx = x0 + w / 2, by = y0 + h - 30;
    gfx_fill(g, bx - 38, by - 18, 76, 18, GFX_RGB(0x2a, 0x26, 0x22));
    gfx_fill(g, bx - 16, by - 34, 32, 16, GFX_RGB(0x3a, 0x35, 0x2f));

    /* trail of the gripper tip: recorded path (AUTO) or what is being recorded (LEARN) */
    if (s->trail_n > 1 && s->mode != UI_MANUAL) {
        for (int i = 0; i < s->trail_n; ++i) {
            int qx[4], qy[4];
            arm_points(s->trail[i][0], s->trail[i][1], s->trail[i][2], bx, by, qx, qy, NULL);
            if (qy[3] > y0 + 2 && qy[3] < by) gfx_fill(g, qx[3] - 1, qy[3] - 1, 3, 3, C_ODIM);
        }
    }

    int px[4], py[4];
    float t3;
    arm_points(s->pos[UI_SHOULDER], s->pos[UI_ELBOW], s->pos[UI_WRIST1], bx, by, px, py, &t3);
    uint32_t armc = s->estop ? C_STOP : C_ORANGE;
    gfx_line(g, px[0], py[0], px[1], py[1], 10, armc);
    gfx_line(g, px[1], py[1], px[2], py[2], 8, armc);
    gfx_line(g, px[2], py[2], px[3], py[3], 6, armc);
    float open = (s->pos[UI_GRIPPER] - 10.0f) / 110.0f * 16.0f + 3.0f;
    float nx = -sinf(t3), ny = -cosf(t3), dx = cosf(t3), dy = -sinf(t3);
    for (int k = -1; k <= 1; k += 2) {
        int ax = px[3] + (int)(nx * open * k), ay = py[3] + (int)(ny * open * k);
        gfx_line(g, px[3] + (int)(nx * 4 * k), py[3] + (int)(ny * 4 * k), ax, ay, 3, C_PAPER);
        gfx_line(g, ax, ay, ax + (int)(dx * 16), ay + (int)(dy * 16), 3, C_PAPER);
    }
    for (int i = 0; i < 4; ++i) { gfx_disc(g, px[i], py[i], 7, C_INK); gfx_ring(g, px[i], py[i], 7, 2, C_PAPER); }
}

/* half-circle dial for the base: range left..right, needle at value; shaded band = soft limits */
static void base_dial(gfx_t *g, const ui_state_t *s, int cx, int cy, int r)
{
    long lo = s->base_limits_on ? s->base_lo : -8000, hi = s->base_limits_on ? s->base_hi : 8000;
    for (int a = 0; a <= 180; a += 3) {
        float t = (float)a * (float)M_PI / 180.0f;
        gfx_disc(g, cx + (int)(r * cosf(t)), cy - (int)(r * sinf(t)), 3, s->base_limits_on ? C_ODIM : C_RULE);
    }
    for (int i = 0; i <= 8; ++i) {
        float t = (float)M_PI * (float)i / 8.0f;
        gfx_line(g, cx + (int)((r + 6) * cosf(t)), cy - (int)((r + 6) * sinf(t)),
                 cx + (int)((r + (i % 4 ? 9 : 13)) * cosf(t)), cy - (int)((r + (i % 4 ? 9 : 13)) * sinf(t)), 1, C_MUTE);
    }
    float f = (float)(s->base_steps - lo) / (float)(hi - lo);
    if (f < 0) f = 0;
    if (f > 1) f = 1;
    float t = (float)M_PI * (1.0f - f);
    gfx_line(g, cx, cy, cx + (int)((r - 6) * cosf(t)), cy - (int)((r - 6) * sinf(t)), 3, C_ORANGE);
    gfx_disc(g, cx, cy, 5, C_INK); gfx_ring(g, cx, cy, 5, 2, C_PAPER);
}

static const char *JNAME[UI_JOINTS] = { "SHOULDER", "ELBOW", "WRIST 1", "WRIST 2", "GRIPPER" };
static const char *JMIX[UI_JOINTS + 1] = { "Shoulder", "Elbow", "Wrist 1", "Wrist 2", "Gripper", "Base" };
static const char *JCH_LONG[UI_JOINTS] = { "ch 0 + ch 1 (mirrored pair)", "ch 2", "ch 3", "ch 4", "ch 5" };
static const char *JCH[UI_JOINTS] = { NULL, "ch 2", "ch 3", "ch 4", "ch 5" };

/* ---------------- settings rows ---------------- */
int ui_settings_rows(int motor, ui_row_t *r)
{
    int n = 0;
    if (motor >= 0 && motor < UI_JOINTS) {
        r[n++] = (ui_row_t){ ROW_VALUE, P_LO, "Minimum", 1 };
        r[n++] = (ui_row_t){ ROW_VALUE, P_HI, "Maximum", 1 };
        r[n++] = (ui_row_t){ ROW_VALUE, P_HOME, "Home position", 1 };
        r[n++] = (ui_row_t){ ROW_VALUE, P_SPEED, "Max speed (level 10)", 5 };
        if (motor == UI_GRIPPER) {
            r[n++] = (ui_row_t){ ROW_VALUE, P_GRIP_STOP, "Grip stop", 1 };
            r[n++] = (ui_row_t){ ROW_VALUE, P_CLOSE_SPEED, "Close speed", 5 };
            r[n++] = (ui_row_t){ ROW_VALUE, P_BACKOFF, "Back-off after closing", 1 };
            r[n++] = (ui_row_t){ ROW_VALUE, P_HOLD_S, "Max closing time", 1 };
            r[n++] = (ui_row_t){ ROW_ACTION, ACT_PRESET_S, "Preset: small object (30" DEG ")", 0 };
            r[n++] = (ui_row_t){ ROW_ACTION, ACT_PRESET_M, "Preset: medium object (50" DEG ")", 0 };
            r[n++] = (ui_row_t){ ROW_ACTION, ACT_PRESET_L, "Preset: large object (75" DEG ")", 0 };
        }
    } else {
        r[n++] = (ui_row_t){ ROW_TOGGLE, P_BASE_ON, "Soft limits", 0 };
        r[n++] = (ui_row_t){ ROW_VALUE, P_BASE_LO, "Minimum (steps)", 100 };
        r[n++] = (ui_row_t){ ROW_VALUE, P_BASE_HI, "Maximum (steps)", 100 };
        r[n++] = (ui_row_t){ ROW_ACTION, ACT_ZERO, "Set zero here", 0 };
        r[n++] = (ui_row_t){ ROW_VALUE, P_BASE_SPEED, "Max speed (level 10)", 20 };
        r[n++] = (ui_row_t){ ROW_VALUE, P_STEPS_DEG, "Steps per degree", 0.5f };
    }
    r[n++] = (ui_row_t){ ROW_ACTION, ACT_SAVE, "Save all settings", 0 };
    r[n++] = (ui_row_t){ ROW_ACTION, ACT_RESET, "Reset to factory", 0 };
    return n;
}

float ui_param_get(const ui_state_t *s, int j, int p)
{
    switch (p) {
    case P_LO: return s->lo[j];
    case P_HI: return s->hi[j];
    case P_HOME: return s->home[j];
    case P_SPEED: return s->maxdps[j];
    case P_GRIP_STOP: return s->grip_stop;
    case P_CLOSE_SPEED: return s->close_speed;
    case P_BACKOFF: return s->backoff;
    case P_HOLD_S: return s->hold_s;
    case P_BASE_ON: return (float)s->base_limits_on;
    case P_BASE_LO: return (float)s->base_lo;
    case P_BASE_HI: return (float)s->base_hi;
    case P_BASE_SPEED: return s->base_speed;
    case P_STEPS_DEG: return s->steps_deg;
    }
    return 0;
}

static float param_factory(const ui_state_t *s, int j, int p)
{
    switch (p) {
    case P_LO: return s->fac_lo[j];
    case P_HI: return s->fac_hi[j];
    case P_HOME: return s->fac_home[j];
    case P_SPEED: return s->fac_dps[j];
    case P_GRIP_STOP: return F_GRIP_STOP;
    case P_CLOSE_SPEED: return F_CLOSE_SPEED;
    case P_BACKOFF: return F_BACKOFF;
    case P_HOLD_S: return F_HOLD_S;
    case P_BASE_ON: return 0;
    case P_BASE_LO: return -4000;
    case P_BASE_HI: return 4000;
    case P_BASE_SPEED: return s->base_fac_speed;
    case P_STEPS_DEG: return 0;
    }
    return 0;
}

static void param_text(char *b, size_t n, int p, float v)
{
    switch (p) {
    case P_SPEED: case P_CLOSE_SPEED: snprintf(b, n, "%.0f" DEG "/s", v); break;
    case P_HOLD_S: snprintf(b, n, "%.0f s", v); break;
    case P_BASE_ON: snprintf(b, n, "%s", v > 0.5f ? "ON" : "OFF"); break;
    case P_BASE_LO: case P_BASE_HI: snprintf(b, n, "%.0f", v); break;
    case P_BASE_SPEED: snprintf(b, n, "%.0f st/s", v); break;
    case P_STEPS_DEG: if (v > 0) snprintf(b, n, "%.1f", v); else snprintf(b, n, "not set"); break;
    default: snprintf(b, n, "%.0f" DEG, v); break;
    }
}

/* ---------------- pages ---------------- */
static void page_dash(gfx_t *g, const ui_state_t *s)
{
    char b[96];
    box(g, 14, 100, 404, 300, C_PANEL, C_RULE);
    text(g, f_label, 28, 110, "ARM" DOT "SIDE VIEW", C_MUTE);
    if (s->mode == UI_AUTO) { snprintf(b, sizeof(b), "playing %d / %d", s->play_index, s->rec_samples); text_r(g, f_small, 404, 111, b, C_MUTE); }
    if (s->mode == UI_LEARN) { snprintf(b, sizeof(b), "recording %d", s->rec_samples); text_r(g, f_small, 404, 111, b, C_ORANGE); }
    arm_view(g, s, 24, 132, 384, 262);

    box(g, 14, 414, 404, 136, C_PANEL, C_RULE);
    text(g, f_label, 28, 424, "BASE" DOT "STEPPER", C_MUTE);
    snprintf(b, sizeof(b), "%ld", s->base_steps);
    int x = text(g, f_val, 28, 448, b, C_PAPER);
    text(g, f_mono, x + 8, 462, "steps", C_MUTE);
    if (s->steps_deg > 0) snprintf(b, sizeof(b), "%.1f" DEG " from zero", (float)s->base_steps / s->steps_deg);
    else snprintf(b, sizeof(b), "A4988" DOT "open loop");
    text(g, f_small, 28, 496, b, C_MUTE);
    if (s->base_limits_on) snprintf(b, sizeof(b), "limits %ld ... %ld", s->base_lo, s->base_hi);
    else snprintf(b, sizeof(b), "soft limits not set");
    text(g, f_small, 28, 516, b, s->base_limits_on ? C_PAPER : C_WARN);
    base_dial(g, s, 338, 520, 58);

    int rx = 432, rw = UI_W - 14 - rx;
    uint32_t mfill = s->mode == UI_LEARN ? C_ORANGE : C_PANEL2, mtext = s->mode == UI_LEARN ? C_DARKTX : C_PAPER;
    gfx_fill(g, rx, 100, rw, 40, mfill);
    gfx_frame(g, rx, 100, rw, 40, 1, s->mode == UI_MANUAL ? C_RULE : C_ORANGE);
    if (s->mode == UI_LEARN) snprintf(b, sizeof(b), "REC  %d samples" DOT "%.1f s" DOT "BACK, Mode, Manual to finish", s->rec_samples, s->rec_samples * 0.02);
    else if (s->mode == UI_AUTO) snprintf(b, sizeof(b), "AUTO  replaying the saved path" DOT "START stops it");
    else snprintf(b, sizeof(b), "MANUAL  move the arm with the sticks" DOT "BACK opens the menu");
    if (!s->data_ok) {
        gfx_fill(g, rx, 100, rw, 40, C_WARN);
        mtext = C_DARKTX;
        snprintf(b, sizeof(b), "NO LIVE DATA" DOT "arm program not running" DOT "last saved values");
    }
    text(g, f_body, rx + 14, 100 + (40 - text_h(f_body)) / 2 - 2, b, mtext);
    if (s->mode == UI_AUTO && s->rec_samples > 1 && s->data_ok) {      /* playback progress */
        int pw = (int)((float)(rw - 2) * (float)s->play_index / (float)(s->rec_samples - 1));
        gfx_fill(g, rx + 1, 135, rw - 2, 4, C_RULE);
        gfx_fill(g, rx + 1, 135, pw, 4, C_ORANGE);
    }

    int y = 152;
    for (int j = 0; j < UI_JOINTS; ++j, y += 78) {
        box(g, rx, y, rw, 70, C_PANEL, C_RULE);
        text(g, f_jname, rx + 14, y + 12, JNAME[j], C_PAPER);
        if (j == UI_SHOULDER) snprintf(b, sizeof(b), "L %.0f / R %.0f", s->pos[j], 120.0f - s->pos[j]);
        else if (j == UI_GRIPPER) snprintf(b, sizeof(b), "ch 5" DOT "stop %.0f" DEG, s->grip_stop);
        else snprintf(b, sizeof(b), "%s", JCH[j]);
        text(g, f_small, rx + 14, y + 42, b, C_MUTE);
        snprintf(b, sizeof(b), "%.0f" DEG, s->pos[j]);
        text_r(g, f_val, rx + 290, y + 14, b, C_PAPER);
        joint_bar(g, s, j, rx + 310, y + 22, rw - 310 - 18);
    }
}

static void page_mode(gfx_t *g, const ui_state_t *s, const ui_nav_t *n)
{
    char b[96];
    static const char *TITLE[3] = { "MANUAL", "LEARN", "AUTO" };
    static const char *DESC[3] = {
        "Drive every joint with the sticks, D-pad and triggers.",
        "Drive the arm by hand while every movement is recorded every 20 ms.",
        "Replay the saved path in a loop. Each cycle starts by moving smoothly to the first pose." };
    text(g, f_label, 18, 100, "CHOOSE A MODE", C_MUTE);
    snprintf(b, sizeof(b), "now: %s", MODE_NAME[s->mode]);
    text_r(g, f_mono, UI_W - 18, 98, b, C_PAPER);
    int w = (UI_W - 28 - 2 * 14) / 3;
    for (int i = 0; i < 3; ++i) {
        int x = 14 + i * (w + 14), y = 126, h = 330;
        int sel = i == n->mode_sel;
        box(g, x, y, w, h, sel ? C_PANEL2 : C_PANEL, C_RULE);
        if (sel) gfx_frame(g, x, y, w, h, 3, C_ORANGE);
        text(g, f_title, x + 22, y + 22, TITLE[i], sel ? C_ORANGE : C_PAPER);
        text_wrap(g, f_body, x + 22, y + 80, w - 44, DESC[i], C_MUTE);
        if (i == 0) snprintf(b, sizeof(b), "nothing is recorded");
        else if (i == 1) snprintf(b, sizeof(b), "replaces the saved path");
        else snprintf(b, sizeof(b), "%d samples" DOT "%.1f s", s->rec_samples, s->rec_samples * 0.02);
        text(g, f_mono, x + 22, y + h - 40, b, C_PAPER);
        if (s->mode == i) {
            int tw = text_w(f_label, "ACTIVE") + 18;
            gfx_fill(g, x + 22, y + h - 76, tw, 22, C_PAPER);
            text(g, f_label, x + 31, y + h - 73, "ACTIVE", C_DARKTX);
        }
    }
    text(g, f_body, 18, 474, "Choosing a mode returns to the Dashboard so you can drive. The gripper keeps its grip stop in every mode.", C_MUTE);
}

static void page_settings(gfx_t *g, const ui_state_t *s, const ui_nav_t *n)
{
    char b[96], v[48];
    /* motor tabs */
    text(g, f_label, 18, 100, "MOTOR", C_MUTE);
    text_r(g, f_small, 196, 101, "LB  RB", C_MUTE);
    for (int i = 0; i < 6; ++i) {
        int y = 124 + i * 66, on = i == n->motor_tab;
        box(g, 14, y, 186, 58, C_PANEL, C_RULE);
        if (on) gfx_frame(g, 14, y, 186, 58, 2, C_PAPER);
        text(g, f_tab, 28, y + 8, i < 5 ? JNAME[i] : "BASE", on ? C_ORANGE : C_PAPER);
        if (i < 5) snprintf(b, sizeof(b), "%.0f-%.0f" DEG DOT "%.0f" DEG "/s", s->lo[i], s->hi[i], s->maxdps[i]);
        else snprintf(b, sizeof(b), "%s", s->base_limits_on ? "soft limits on" : "no soft limits");
        text(g, f_small, 28, y + 34, b, C_MUTE);
    }

    /* rows (scrolling list) */
    int rx = 214, rw = 440;
    ui_row_t rows[UI_ROWS_MAX];
    int nr = ui_settings_rows(n->motor_tab, rows);
    snprintf(b, sizeof(b), "%s SETTINGS", n->motor_tab < 5 ? JNAME[n->motor_tab] : "BASE");
    text(g, f_label, rx, 100, b, C_MUTE);
    if (s->cfg_dirty) text_r(g, f_small, rx + rw, 101, "changes not saved", C_WARN);
    else text_r(g, f_small, rx + rw, 101, "all saved", C_MUTE);
    const int visible = 8, rh = 52;
    int first = n->row_sel - visible + 2;
    if (first > nr - visible) first = nr - visible;
    if (first < 0) first = 0;
    for (int k = 0; k < visible && first + k < nr; ++k) {
        int r = first + k, y = 124 + k * rh, sel = r == n->row_sel;
        const ui_row_t *row = &rows[r];
        box(g, rx, y, rw, rh - 6, sel ? C_ORANGE : C_PANEL, sel ? C_ORANGE : C_RULE);
        uint32_t tc = sel ? C_DARKTX : C_PAPER, mc = sel ? GFX_RGB(0x4a, 0x22, 0x05) : C_MUTE;
        int jj = n->motor_tab < 5 ? n->motor_tab : 0;
        if (row->kind == ROW_ACTION) {
            text(g, f_body, rx + 14, y + 13, row->label, tc);
            text_r(g, f_mono, rx + rw - 14, y + 13, "A >", tc);
        } else {
            float val = ui_param_get(s, jj, row->id), fac = param_factory(s, jj, row->id);
            text(g, f_body, rx + 14, y + 4, row->label, tc);
            char fb[40];
            param_text(fb, sizeof(fb), row->id, fac);
            snprintf(b, sizeof(b), "factory %s", fb);
            text(g, f_small, rx + 14, y + 25, b, mc);
            param_text(v, sizeof(v), row->id, val);
            int changed = fabsf(val - fac) > 0.01f;
            int right = rx + rw - 14;
            if (sel) { text_r(g, f_mono, right, y + 13, ">", tc); right -= 18; }
            int vw = text_w(f_mono, v);
            text(g, f_mono, right - vw, y + 13, v, sel ? tc : changed ? C_WARN : C_PAPER);
            if (sel) text(g, f_mono, right - vw - 18, y + 13, "<", tc);
        }
    }
    if (nr > visible) {                                  /* scroll position */
        int th = visible * rh - 6, ty = 124 + th * first / nr, tl = th * visible / nr;
        gfx_fill(g, rx + rw + 4, 124, 3, th, C_RULE);
        gfx_fill(g, rx + rw + 4, ty, 3, tl, C_MUTE);
    }

    /* detail */
    int dx = 668, dw = UI_W - 14 - dx;
    box(g, dx, 124, dw, 210, C_PANEL, C_RULE);
    if (n->motor_tab < 5) {
        int j = n->motor_tab;
        text(g, f_label, dx + 14, 134, "RANGE NOW", C_MUTE);
        snprintf(b, sizeof(b), "%.0f" DEG " to %.0f" DEG, s->lo[j], s->hi[j]);
        text(g, f_val, dx + 14, 156, b, C_PAPER);
        joint_bar(g, s, j, dx + 14, 214, dw - 28);
        text(g, f_small, dx + 14, 250, JCH_LONG[j], C_MUTE);
        snprintf(b, sizeof(b), "home %.0f" DEG DOT "now %.0f" DEG, s->home[j], s->pos[j]);
        text(g, f_small, dx + 14, 270, b, C_MUTE);
        if (j == UI_GRIPPER)
            text_wrap(g, f_body, dx, 348, dw, "Closing stops at the grip stop and opens again by the back-off, so the servo never presses against the object. Set the stop just inside the object's width.", C_WARN);
        else if (j == UI_SHOULDER)
            text_wrap(g, f_body, dx, 348, dw, "Two mirrored servos. Limits can only be made narrower than factory, and never past where the joint is now.", C_MUTE);
        else
            text_wrap(g, f_body, dx, 348, dw, "Limits can only be made narrower than factory, and never past where the joint is now. Speeds can only be lowered.", C_MUTE);
    } else {
        text(g, f_label, dx + 14, 134, "BASE NOW", C_MUTE);
        snprintf(b, sizeof(b), "%ld", s->base_steps);
        text(g, f_val, dx + 14, 156, b, C_PAPER);
        text(g, f_small, dx + 14, 204, "steps from the last zero", C_MUTE);
        base_dial(g, s, dx + dw / 2, 310, 60);
        text_wrap(g, f_body, dx, 348, dw, "No position feedback: put the base in its reference position, choose Set zero here, then switch the soft limits on.", C_MUTE);
    }
    text_wrap(g, f_body, dx, 470, dw, "Changes apply at once. Save keeps them after a restart.", C_MUTE);
}

static void page_controller(gfx_t *g, const ui_state_t *s)
{
    char b[64];
    const uint8_t *r = s->pad_raw;
    int b0 = r[0], b1 = r[1], hat = r[2] & 0x0F;
    text(g, f_label, 18, 100, "LIVE INPUT", C_MUTE);
    box(g, 14, 124, 640, 300, C_PANEL, C_RULE);
    /* shoulder buttons and triggers */
    struct { const char *n; int on; int x; } top[4] = {
        { "LB", (b0 & 0x10) != 0, 40 }, { "LT", r[7] > 60, 130 }, { "RT", r[8] > 60, 480 }, { "RB", (b0 & 0x20) != 0, 570 } };
    for (int i = 0; i < 4; ++i) {
        box(g, top[i].x, 140, 70, 30, top[i].on ? C_ORANGE : C_PANEL2, C_RULE);
        text(g, f_tab, top[i].x + 20, 146, top[i].n, top[i].on ? C_DARKTX : C_PAPER);
    }
    gfx_fill(g, 130, 174, 70, 6, C_RULE); gfx_fill(g, 130, 174, r[7] * 70 / 255, 6, C_ORANGE);
    gfx_fill(g, 480, 174, 70, 6, C_RULE); gfx_fill(g, 480, 174, r[8] * 70 / 255, 6, C_ORANGE);
    /* sticks */
    int sx[2] = { 150, 390 }, sv[2][2] = { { r[3], r[4] }, { r[5], r[6] } };
    const char *sn[2] = { "LEFT STICK", "RIGHT STICK" };
    for (int i = 0; i < 2; ++i) {
        gfx_frame(g, sx[i], 200, 100, 100, 1, C_RULE);
        gfx_fill(g, sx[i] + 49, 200, 1, 100, C_RULE); gfx_fill(g, sx[i], 249, 100, 1, C_RULE);
        gfx_disc(g, sx[i] + sv[i][0] * 100 / 256, 200 + sv[i][1] * 100 / 256, 7, C_ORANGE);
        text(g, f_small, sx[i] + 8, 306, sn[i], C_MUTE);
    }
    /* d-pad */
    int dpx = 48, dpy = 230;
    int up = hat == 0 || hat == 1 || hat == 7, rt = hat >= 1 && hat <= 3, dn = hat >= 3 && hat <= 5, lf = hat >= 5 && hat <= 7;
    gfx_fill(g, dpx + 26, dpy, 26, 26, up ? C_ORANGE : C_PANEL2);
    gfx_fill(g, dpx + 26, dpy + 52, 26, 26, dn ? C_ORANGE : C_PANEL2);
    gfx_fill(g, dpx, dpy + 26, 26, 26, lf ? C_ORANGE : C_PANEL2);
    gfx_fill(g, dpx + 52, dpy + 26, 26, 26, rt ? C_ORANGE : C_PANEL2);
    /* face buttons: X left, A bottom, B right, Y top */
    int fx = 560, fy = 262;
    struct { const char *n; int on; int dx, dy; } face[4] = {
        { "Y", (b0 & 0x08) != 0, 0, -36 }, { "X", (b0 & 0x01) != 0, -36, 0 }, { "B", (b0 & 0x04) != 0, 36, 0 }, { "A", (b0 & 0x02) != 0, 0, 36 } };
    for (int i = 0; i < 4; ++i) {
        gfx_disc(g, fx + face[i].dx, fy + face[i].dy, 15, face[i].on ? C_ORANGE : C_PANEL2);
        gfx_ring(g, fx + face[i].dx, fy + face[i].dy, 15, 1, C_RULE);
        text(g, f_tab, fx + face[i].dx - 5, fy + face[i].dy - 9, face[i].n, face[i].on ? C_DARKTX : C_PAPER);
    }
    /* back / start */
    box(g, 270, 340, 70, 26, (b1 & 0x01) ? C_ORANGE : C_PANEL2, C_RULE);
    text(g, f_small, 284, 345, "BACK", (b1 & 0x01) ? C_DARKTX : C_PAPER);
    box(g, 360, 340, 70, 26, (b1 & 0x02) ? C_ORANGE : C_PANEL2, C_RULE);
    text(g, f_small, 371, 345, "START", (b1 & 0x02) ? C_DARKTX : C_PAPER);
    snprintf(b, sizeof(b), "raw  %02x %02x %02x  sticks %3d %3d %3d %3d  triggers %3d %3d", r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8]);
    text(g, f_small, 28, 396, b, C_MUTE);

    static const char *MAP[][2] = {
        { "Left stick", "base, shoulder" }, { "Right stick", "wrist 2, elbow" }, { "D-pad", "wrist 1" },
        { "LT / RT", "gripper close / open" }, { "LB / RB", "speed - / +" }, { "Y / X", "straight / home pose" },
        { "BACK", "menu" }, { "START", "stop" } };
    int dx = 668, dw = UI_W - 14 - dx;
    box(g, dx, 124, dw, 64, C_PANEL, C_RULE);
    text(g, f_jname, dx + 14, 132, pad_name(s), s->pad_ok ? C_OK : C_STOP);
    snprintf(b, sizeof(b), "USB %04x:%04x", s->pad_vid, s->pad_pid);
    text(g, f_small, dx + 14, 162, s->pad_ok ? b : "plug in a supported pad", C_MUTE);
    for (int i = 0; i < 8; ++i) {
        int y = 198 + i * 34;
        box(g, dx, y, dw, 30, C_PANEL, C_RULE);
        text(g, f_small, dx + 12, y + 8, MAP[i][0], C_PAPER);
        text(g, f_small, dx + 130, y + 8, MAP[i][1], C_MUTE);
    }
    text_wrap(g, f_body, 14, 436, 640, "Press any button: it lights up here. While the menu is open the sticks do not move the arm.", C_MUTE);
}

static void page_safety(gfx_t *g, const ui_state_t *s)
{
    char b[96];
    static const char *STEP[] = {
        "1  Button pressed: GPIO22 goes HIGH (header pin 15, to 3.3 V)",
        "2  The e-stop task (highest priority, 1 kHz) stops every motion",
        "3  Then it moves slowly (level 2) to the home pose; press again = freeze",
        "4  Stays stopped until START + BACK are held for 2 s" };
    text(g, f_label, 18, 100, "EMERGENCY STOP", C_MUTE);
    box(g, 14, 124, 640, 70, s->estop ? C_STOPD : C_PANEL2, s->estop ? C_STOP : C_RULE);
    text(g, f_jname, 28, 134, s->estop ? "E-STOP LATCHED" : "ARMED", s->estop ? C_STOP : C_OK);
    snprintf(b, sizeof(b), "button input: %s%s", s->estop_pin ? "PRESSED (high)" : "released (low)",
             s->estop ? (s->estop_source == 1 ? DOT "stopped by the button" : DOT "stopped by a test") : "");
    text(g, f_body, 28, 164, b, C_PAPER);
    for (int i = 0; i < 4; ++i) {
        box(g, 14, 208 + i * 50, 640, 42, C_PANEL, C_RULE);
        text(g, f_body, 28, 219 + i * 50, STEP[i], C_PAPER);
    }
    int dx = 668, dw = UI_W - 14 - dx;
    box(g, dx, 124, dw, 110, C_ORANGE, C_ORANGE);
    text(g, f_jname, dx + 14, 134, "TEST THE E-STOP", C_DARKTX);
    text_wrap(g, f_body, dx + 14, 166, dw - 28, "Press A. It works exactly like the button: the arm stops, then moves slowly to the home pose.", C_DARKTX);
    box(g, dx, 248, dw, 120, C_PANEL, C_RULE);
    text(g, f_label, dx + 14, 258, "STOP NOW", C_MUTE);
    text(g, f_jname, dx + 14, 282, "START button", C_PAPER);
    text_wrap(g, f_small, dx + 14, 314, dw - 28, "stops all motion at any time, also while the menu is open", C_MUTE);
}

static void page_system(gfx_t *g, const ui_state_t *s, const ui_nav_t *n)
{
    char b[96];
    static const struct { const char *name; int prio; const char *release; } T[] = {
        { "e-stop", 60, "every 1 ms, GPIO22" }, { "stepper", 50, "step timer (A4988)" }, { "control", 40, "every 10 ms" },
        { "command", 25, "QNX messages from the screen" }, { "pad input", 0, "HID reports (~125 Hz)" },
        { "persist", 0, "every 0.5 s" }, { "screen", 0, "own process, 20 frames/s" } };
    text(g, f_label, 18, 100, "RTOS TASKS", C_MUTE);
    box(g, 14, 124, 640, 30, C_PANEL2, C_RULE);
    text(g, f_label, 28, 132, "TASK", C_MUTE); text(g, f_label, 190, 132, "PRIORITY", C_MUTE); text(g, f_label, 310, 132, "RUNS", C_MUTE);
    for (int i = 0; i < 7; ++i) {
        int y = 158 + i * 38;
        box(g, 14, y, 640, 34, C_PANEL, C_RULE);
        text(g, f_tab, 28, y + 8, T[i].name, C_PAPER);
        if (T[i].prio) snprintf(b, sizeof(b), "FIFO %d", T[i].prio); else snprintf(b, sizeof(b), "normal");
        text(g, f_mono, 190, y + 7, b, C_PAPER);
        text(g, f_body, 310, y + 7, T[i].release, C_MUTE);
    }
    text_wrap(g, f_body, 14, 432, 640, "Between processes: shared memory (live state, seqlock), QNX pulses (buttons to the screen), QNX messages (commands to the arm).", C_MUTE);

    int dx = 668, dw = UI_W - 14 - dx;
    box(g, dx, 124, dw, 218, C_PANEL, C_RULE);
    text(g, f_label, dx + 14, 134, "CONTROL TASK, LIVE", C_MUTE);
    snprintf(b, sizeof(b), "rate      %.1f Hz", n->ctl_hz);           text(g, f_mono, dx + 14, 158, b, n->ctl_hz > 95 ? C_OK : C_WARN);
    snprintf(b, sizeof(b), "run time  %d us", s->ctl_exec_us);        text(g, f_mono, dx + 14, 182, b, C_PAPER);
    snprintf(b, sizeof(b), "worst     %d us", s->ctl_exec_max_us);    text(g, f_mono, dx + 14, 206, b, s->ctl_exec_max_us > 3000 ? C_WARN : C_PAPER);
    snprintf(b, sizeof(b), "late max  %d us", s->ctl_late_max_us);    text(g, f_mono, dx + 14, 230, b, s->ctl_late_max_us > 2000 ? C_WARN : C_PAPER);
    snprintf(b, sizeof(b), "missed    %u", s->ctl_misses);            text(g, f_mono, dx + 14, 254, b, s->ctl_misses ? C_WARN : C_OK);
    snprintf(b, sizeof(b), "commands  %u", s->ctl_msgs);              text(g, f_mono, dx + 14, 278, b, C_PAPER);
    snprintf(b, sizeof(b), "frame     %.1f ms", n->frame_ms);         text(g, f_mono, dx + 14, 302, b, C_PAPER);
    box(g, dx, 352, dw, 160, C_PANEL, C_RULE);
    text(g, f_label, dx + 14, 362, "NETWORK", C_MUTE);
    snprintf(b, sizeof(b), "cable  %s", s->ip_cable[0] ? s->ip_cable : "no address");  text(g, f_small, dx + 14, 386, b, C_PAPER);
    snprintf(b, sizeof(b), "Wi-Fi  %s", s->ip_wifi[0] ? s->ip_wifi : "not connected");  text(g, f_small, dx + 14, 406, b, s->ip_wifi[0] ? C_PAPER : C_MUTE);
    snprintf(b, sizeof(b), "link   %s", s->data_ok ? "live" : "no data");             text(g, f_small, dx + 14, 430, b, s->data_ok ? C_OK : C_STOP);
    snprintf(b, sizeof(b), "cmds   %s", n->ctl_link ? "connected" : "not connected"); text(g, f_small, dx + 14, 450, b, n->ctl_link ? C_OK : C_WARN);
    snprintf(b, sizeof(b), "path   %d samples", s->rec_samples);                      text(g, f_small, dx + 14, 474, b, C_MUTE);
}

/* ---------------- overlays ---------------- */
static void overlay_menu(gfx_t *g, const ui_nav_t *n)
{
    gfx_dim(g, 0, 86, UI_W, 478, 70);
    gfx_fill(g, 0, 86, 340, 478, C_INK);
    gfx_fill(g, 338, 86, 2, 478, C_ORANGE);
    text(g, f_label, 18, 98, "MENU", C_MUTE);
    for (int i = 0; i < UI_PAGES; ++i) {
        int y = 122 + i * 68, sel = i == n->menu_idx;
        box(g, 14, y, 312, 60, sel ? C_ORANGE : C_PANEL, sel ? C_ORANGE : C_RULE);
        text(g, f_jname, 28, y + 8, PAGE_TAB[i], sel ? C_DARKTX : C_PAPER);
        text(g, f_small, 28, y + 36, PAGE_DESC[i], sel ? C_DARKTX : C_MUTE);
        if (sel) text_r(g, f_mono, 312, y + 20, "A >", C_DARKTX);
    }
    text_wrap(g, f_body, 370, 470, 600, "The sticks do not move the arm while the menu is open. START stops motion at any time. X shows help.", C_MUTE);
}

static void overlay_confirm(gfx_t *g, const ui_state_t *s)
{
    char b[160];
    gfx_dim(g, 0, 86, UI_W, 478, 60);
    box(g, 232, 200, 560, 200, C_INK, C_WARN);
    gfx_frame(g, 232, 200, 560, 200, 2, C_WARN);
    text(g, f_title, 256, 220, "NEW RECORDING?", C_WARN);
    snprintf(b, sizeof(b), "Learn replaces the saved path (%d samples, %.1f s). Press A to start recording, B to cancel.",
             s->rec_samples, s->rec_samples * 0.02);
    text_wrap(g, f_body, 256, 280, 512, b, C_PAPER);
}

static void overlay_help(gfx_t *g)
{
    static const char *H[][2] = {
        { "BACK", "open or close the menu" }, { "D-pad", "move up, down, left, right" }, { "A", "select, confirm" },
        { "B", "back, cancel" }, { "LB / RB", "speed, or motor on Settings" }, { "START", "stop all motion" },
        { "Sticks", "move the arm (Dashboard)" }, { "LT / RT", "close / open the gripper" },
        { "X", "home pose / help in menu" }, { "START+BACK", "hold 2 s: reset e-stop" } };
    gfx_dim(g, 0, 86, UI_W, 478, 50);
    box(g, 132, 106, 760, 440, C_INK, C_ORANGE);
    gfx_frame(g, 132, 106, 760, 440, 2, C_ORANGE);
    int x = text(g, f_title, 160, 122, "HOW TO USE", C_PAPER);
    text(g, f_title, x + 14, 122, "THIS SCREEN", C_ORANGE);
    for (int i = 0; i < 10; ++i) {
        int col = i % 2, row = i / 2, xx = 160 + col * 360, yy = 184 + row * 52;
        gfx_fill(g, xx, yy + 40, 330, 1, C_PANEL2);
        text(g, f_jname, xx, yy + 8, H[i][0], C_PAPER);
        text(g, f_body, xx + 160, yy + 10, H[i][1], C_MUTE);
    }
    text_wrap(g, f_body, 160, 462, 700, "Modes: Manual drives the arm, Learn records every move, Auto replays the recording in a loop. The red E-STOP button stops everything.", C_MUTE);
}

static void overlay_estop(gfx_t *g, const ui_state_t *s)
{
    char b[160];
    gfx_dim(g, 0, 86, UI_W, 478, 75);
    for (int x = 0; x < UI_W; x += 48) {                 /* warning stripes along the top and bottom of the page */
        gfx_fill(g, x, 92, 24, 10, C_STOP);
        gfx_fill(g, x + 24, 548, 24, 10, C_STOP);
    }
    gfx_fill(g, 182, 150, 660, 270, GFX_RGB(0, 0, 0));
    gfx_fill(g, 188, 156, 648, 258, C_STOP);
    text(g, f_title, 214, 176, "EMERGENCY STOP", C_PAPER);
    text_wrap(g, f_body, 214, 226, 600, s->estop_stage == 1 ? "Stopped. Now moving slowly to the home pose. Press the e-stop again to freeze the arm here."
                                                            : s->estop_stage == 2 ? "Stopped and moved to the home pose. The arm is holding there."
                                                            : s->estop_stage == 3 ? "Home-pose move cancelled by a second press. The arm is frozen where it is."
                                                            : "All motion stopped by the highest-priority task.", C_PAPER);
    gfx_fill(g, 214, 282, 596, 54, GFX_RGB(0x9e, 0x1f, 0x18));
    snprintf(b, sizeof(b), "pose at stop: sh %.0f  el %.0f  w1 %.0f  w2 %.0f  gr %.0f  base %ld",
             s->estop_pose[0], s->estop_pose[1], s->estop_pose[2], s->estop_pose[3], s->estop_pose[4], s->estop_base);
    text(g, f_small, 226, 300, b, C_PAPER);
    text_wrap(g, f_body, 214, 352, 600, s->estop_pin ? "The button is still pressed: release it first."
                                                      : s->estop_source == 1 ? "Button stop. Hold START + BACK for 2 seconds to reset (does not move the arm)."
                                                                       : "Test stop. Hold START + BACK for 2 seconds to reset (does not move the arm).", C_PAPER);
}

static void overlay_toast(gfx_t *g, const ui_nav_t *n)
{
    int w = text_w(f_mono, n->toast) + 28;
    gfx_fill(g, UI_W - 16 - w, 516, w, 38, C_PAPER);
    text(g, f_mono, UI_W - 16 - w + 14, 525, n->toast, C_DARKTX);
}

/* ---------------- entry points ---------------- */
void ui_draw(gfx_t *g, const ui_state_t *s, const ui_nav_t *n)
{
    gfx_fill(g, 0, 0, UI_W, UI_H, C_INK);
    top_bar(g, s);
    tabs(g, n->page);
    switch (n->page) {
    case UI_PAGE_MODE:       page_mode(g, s, n); break;
    case UI_PAGE_SETTINGS:   page_settings(g, s, n); break;
    case UI_PAGE_CONTROLLER: page_controller(g, s); break;
    case UI_PAGE_SAFETY:     page_safety(g, s); break;
    case UI_PAGE_SYSTEM:     page_system(g, s, n); break;
    default:                 page_dash(g, s); break;
    }
    if (n->menu_open) overlay_menu(g, n);
    if (n->confirm_learn) overlay_confirm(g, s);
    if (n->help) overlay_help(g);
    if (s->estop) overlay_estop(g, s);
    hint_bar(g, s, n);
    if (n->toast_frames > 0 && n->toast[0]) overlay_toast(g, n);
    (void)JMIX;
}

void ui_draw_dashboard(gfx_t *g, const ui_state_t *s)
{
    ui_nav_t n;
    memset(&n, 0, sizeof(n));
    ui_draw(g, s, &n);
}
