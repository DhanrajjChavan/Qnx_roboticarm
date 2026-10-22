/*
 * On-screen UI for the 7" HDMI display (see ui.h). Layout follows the web preview:
 * top bar 52 px, page tabs 34 px, page area 86..564, hint bar 36 px.
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "ui.h"
#include "gfx_font.h"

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

#define DEG "\xC2\xB0"
#define DOT " \xC2\xB7 "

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

/* ---------------- frame: top bar, tabs, hint bar ---------------- */
static const char *MODE_NAME[] = { "MANUAL", "LEARN", "AUTO" };
static const char *PAGE_NAME[UI_PAGES] = { "Dashboard", "Mode", "Settings", "Controller", "Safety", "System" };
static const char *PAGE_TAB[UI_PAGES]  = { "DASHBOARD", "MODE", "SETTINGS", "CONTROLLER", "SAFETY", "SYSTEM" };
static const char *PAGE_DESC[UI_PAGES] = { "Live state of the arm", "Manual, Learn or Auto", "Limits, home and speed per motor",
                                           "Buttons and sticks", "E-stop button and safe pose", "Tasks, network and files" };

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
    text(g, f_mono, x + 128, 16, b, C_PAPER);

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
        x = text(g, f_body, x + 4, y + 8, items[i + 1], C_MUTE) + 22;
    }
}

static void hint_bar(gfx_t *g, const ui_state_t *s, const ui_nav_t *n)
{
    if (s->estop) { const char *h[] = { "START+BACK", "hold 2 s to reset" }; hints(g, h, 2); return; }
    if (n && n->confirm_learn) { const char *h[] = { "A", "Start recording", "B", "Cancel" }; hints(g, h, 4); return; }
    if (n && n->menu_open) { const char *h[] = { "UP+DOWN", "Choose", "A", "Open", "B", "Close" }; hints(g, h, 6); return; }
    int page = n ? n->page : UI_PAGE_DASH;
    if (page == UI_PAGE_DASH) { const char *h[] = { "BACK", "Menu", "START", "Stop", "LB+RB", "Speed", "Y", "Straight pose" }; hints(g, h, 8); }
    else if (page == UI_PAGE_MODE) { const char *h[] = { "LEFT+RIGHT", "Choose", "A", "Start mode", "B", "Back", "BACK", "Menu" }; hints(g, h, 8); }
    else if (page == UI_PAGE_SETTINGS) { const char *h[] = { "LB+RB", "Motor", "UP+DOWN", "Choose", "B", "Back", "BACK", "Menu" }; hints(g, h, 8); }
    else { const char *h[] = { "B", "Back to Dashboard", "BACK", "Menu" }; hints(g, h, 4); }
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

static void arm_view(gfx_t *g, const ui_state_t *s, int x0, int y0, int w, int h)
{
    for (int gx = x0; gx < x0 + w; gx += 24) gfx_fill(g, gx, y0, 1, h - 30, C_GRID);
    for (int gy = y0 + h - 30; gy > y0; gy -= 24) gfx_fill(g, x0, gy, w, 1, C_GRID);
    gfx_fill(g, x0, y0 + h - 30, w, 2, GFX_RGB(0x4a, 0x44, 0x3e));
    int bx = x0 + w / 2, by = y0 + h - 30;
    gfx_fill(g, bx - 38, by - 18, 76, 18, GFX_RGB(0x2a, 0x26, 0x22));
    gfx_fill(g, bx - 16, by - 34, 32, 16, GFX_RGB(0x3a, 0x35, 0x2f));

    /* Angles where each joint is straight / vertical, read from the real arm (photo 2026-10-23: arm straight up at
     * shoulder 64, elbow 90.6, wrist 1 87.2). Link angles are measured from the horizontal; DIR_* = +1 means a larger
     * servo angle leans that link to the right of the drawing. */
    const float S_UP = 64.0f, E_STRAIGHT = 90.0f, W_STRAIGHT = 87.0f;
    const float DIR_S = 1.0f, DIR_E = 1.0f, DIR_W = 1.0f;
    const float r = (float)M_PI / 180.0f, L1 = 80, L2 = 70, L3 = 30;
    float t1 = (90.0f - (s->pos[UI_SHOULDER] - S_UP) * DIR_S) * r;
    float t2 = t1 - (s->pos[UI_ELBOW] - E_STRAIGHT) * DIR_E * r;
    float t3 = t2 - (s->pos[UI_WRIST1] - W_STRAIGHT) * DIR_W * r;
    int p0x = bx, p0y = by - 34;
    int p1x = p0x + (int)(L1 * cosf(t1)), p1y = p0y - (int)(L1 * sinf(t1));
    int p2x = p1x + (int)(L2 * cosf(t2)), p2y = p1y - (int)(L2 * sinf(t2));
    int p3x = p2x + (int)(L3 * cosf(t3)), p3y = p2y - (int)(L3 * sinf(t3));
    uint32_t armc = s->estop ? C_STOP : C_ORANGE;
    gfx_line(g, p0x, p0y, p1x, p1y, 10, armc);
    gfx_line(g, p1x, p1y, p2x, p2y, 8, armc);
    gfx_line(g, p2x, p2y, p3x, p3y, 6, armc);
    float open = (s->pos[UI_GRIPPER] - 10.0f) / 110.0f * 16.0f + 3.0f;
    float nx = -sinf(t3), ny = -cosf(t3), dx = cosf(t3), dy = -sinf(t3);
    for (int k = -1; k <= 1; k += 2) {
        int ax = p3x + (int)(nx * open * k), ay = p3y + (int)(ny * open * k);
        gfx_line(g, p3x + (int)(nx * 4 * k), p3y + (int)(ny * 4 * k), ax, ay, 3, C_PAPER);
        gfx_line(g, ax, ay, ax + (int)(dx * 16), ay + (int)(dy * 16), 3, C_PAPER);
    }
    int px[4] = { p0x, p1x, p2x, p3x }, py[4] = { p0y, p1y, p2y, p3y };
    for (int i = 0; i < 4; ++i) { gfx_disc(g, px[i], py[i], 7, C_INK); gfx_ring(g, px[i], py[i], 7, 2, C_PAPER); }
}

static const char *JNAME[UI_JOINTS] = { "SHOULDER", "ELBOW", "WRIST 1", "WRIST 2", "GRIPPER" };
static const char *JCH_LONG[UI_JOINTS] = { "ch 0 + ch 1 (mirrored pair)", "ch 2", "ch 3", "ch 4", "ch 5" };
static const char *JCH[UI_JOINTS] = { NULL, "ch 2", "ch 3", "ch 4", "ch 5" };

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
    text(g, f_small, 28, 496, "A4988" DOT "open loop, no feedback", C_MUTE);
    if (s->base_limits_on) snprintf(b, sizeof(b), "soft limits %ld ... %ld", s->base_lo, s->base_hi);
    else snprintf(b, sizeof(b), "soft limits not set");
    text(g, f_small, 28, 516, b, s->base_limits_on ? C_PAPER : C_WARN);

    int rx = 432, rw = UI_W - 14 - rx;
    uint32_t mfill = s->mode == UI_LEARN ? C_ORANGE : C_PANEL2, mtext = s->mode == UI_LEARN ? C_DARKTX : C_PAPER;
    gfx_fill(g, rx, 100, rw, 40, mfill);
    gfx_frame(g, rx, 100, rw, 40, 1, s->mode == UI_MANUAL ? C_RULE : C_ORANGE);
    if (s->mode == UI_LEARN) snprintf(b, sizeof(b), "REC  %d samples" DOT "BACK, Mode, Manual to finish", s->rec_samples);
    else if (s->mode == UI_AUTO) snprintf(b, sizeof(b), "AUTO  replaying the saved path" DOT "START stops it");
    else snprintf(b, sizeof(b), "MANUAL  move the arm with the sticks" DOT "BACK opens the menu");
    if (!s->data_ok) {
        gfx_fill(g, rx, 100, rw, 40, C_WARN);
        mtext = C_DARKTX;
        snprintf(b, sizeof(b), "NO LIVE DATA" DOT "arm program not running" DOT "last saved values");
    }
    text(g, f_body, rx + 14, 100 + (40 - text_h(f_body)) / 2, b, mtext);

    int y = 152;
    for (int j = 0; j < UI_JOINTS; ++j, y += 78) {
        box(g, rx, y, rw, 70, C_PANEL, C_RULE);
        text(g, f_jname, rx + 14, y + 12, JNAME[j], C_PAPER);
        if (j == UI_SHOULDER) snprintf(b, sizeof(b), "L %.0f / R %.0f", s->pos[j], 120.0f - s->pos[j]);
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
    text(g, f_body, 18, 474, "Choosing a mode returns to the Dashboard so you can drive. START stops at any time.", C_MUTE);
}

static void settings_row(gfx_t *g, int x, int y, int w, const char *label, const char *value, int sel)
{
    box(g, x, y, w, 46, sel ? C_ORANGE : C_PANEL, sel ? C_ORANGE : C_RULE);
    text(g, f_body, x + 14, y + 13, label, sel ? C_DARKTX : C_PAPER);
    text_r(g, f_mono, x + w - 14, y + 13, value, sel ? C_DARKTX : C_PAPER);
}

static void page_settings(gfx_t *g, const ui_state_t *s, const ui_nav_t *n)
{
    char b[96], v[64];
    /* motor tabs */
    text(g, f_label, 18, 100, "MOTOR", C_MUTE);
    text_r(g, f_small, 196, 101, "LB  RB", C_MUTE);
    for (int i = 0; i < 6; ++i) {
        int y = 124 + i * 66, on = i == n->motor_tab;
        box(g, 14, y, 186, 58, C_PANEL, C_RULE);
        if (on) gfx_frame(g, 14, y, 186, 58, 2, C_PAPER);
        const char *nm = i < 5 ? JNAME[i] : "BASE";
        text(g, f_tab, 28, y + 8, nm, on ? C_ORANGE : C_PAPER);
        if (i < 5) snprintf(b, sizeof(b), "%.0f-%.0f" DEG DOT "%.0f" DEG "/s", s->lo[i], s->hi[i], s->maxdps[i]);
        else snprintf(b, sizeof(b), "%s", s->base_limits_on ? "soft limits on" : "no soft limits");
        text(g, f_small, 28, y + 34, b, C_MUTE);
    }

    /* rows */
    int rx = 214, rw = 440;
    if (n->motor_tab < 5) {
        int j = n->motor_tab;
        snprintf(b, sizeof(b), "%s SETTINGS", JNAME[j]);
        text(g, f_label, rx, 100, b, C_MUTE);
        const char *labels[UI_SETTINGS_ROWS] = { "Minimum", "Maximum", "Home position", "Max speed (level 10)", "Motors", "Now" };
        for (int r = 0; r < UI_SETTINGS_ROWS; ++r) {
            switch (r) {
            case 0: snprintf(v, sizeof(v), "%.0f" DEG, s->lo[j]); break;
            case 1: snprintf(v, sizeof(v), "%.0f" DEG, s->hi[j]); break;
            case 2: snprintf(v, sizeof(v), "%.0f" DEG, s->home[j]); break;
            case 3: snprintf(v, sizeof(v), "%.0f" DEG "/s", s->maxdps[j]); break;
            case 4: snprintf(v, sizeof(v), "%s", j == UI_SHOULDER ? "ch 0 + ch 1" : JCH[j]); break;
            default: snprintf(v, sizeof(v), "%.0f" DEG, s->pos[j]); break;
            }
            settings_row(g, rx, 124 + r * 54, rw, labels[r], v, r == n->row_sel);
        }
    } else {
        text(g, f_label, rx, 100, "BASE SETTINGS", C_MUTE);
        const char *labels[UI_SETTINGS_ROWS] = { "Steps now", "Soft limits", "Max speed (level 10)", "Acceleration", "Driver", "Feedback" };
        for (int r = 0; r < UI_SETTINGS_ROWS; ++r) {
            switch (r) {
            case 0: snprintf(v, sizeof(v), "%ld", s->base_steps); break;
            case 1: if (s->base_limits_on) snprintf(v, sizeof(v), "%ld ... %ld", s->base_lo, s->base_hi); else snprintf(v, sizeof(v), "not set"); break;
            case 2: snprintf(v, sizeof(v), "%d st/s", s->base_max_sps); break;
            case 3: snprintf(v, sizeof(v), "%d st/s2", s->base_accel); break;
            case 4: snprintf(v, sizeof(v), "A4988"); break;
            default: snprintf(v, sizeof(v), "none (open loop)"); break;
            }
            settings_row(g, rx, 124 + r * 54, rw, labels[r], v, r == n->row_sel);
        }
    }
    text_wrap(g, f_body, rx, 456, rw, "Values are shown read-only for now. Editing limits, speeds and the gripper grip stop (with Save and Reset to factory) comes next.", C_MUTE);

    /* detail */
    int dx = 668, dw = UI_W - 14 - dx;
    box(g, dx, 124, dw, 210, C_PANEL, C_RULE);
    if (n->motor_tab < 5) {
        int j = n->motor_tab;
        text(g, f_label, dx + 14, 134, "RANGE", C_MUTE);
        snprintf(b, sizeof(b), "%.0f" DEG " to %.0f" DEG, s->lo[j], s->hi[j]);
        text(g, f_val, dx + 14, 156, b, C_PAPER);
        joint_bar(g, s, j, dx + 14, 214, dw - 28);
        text(g, f_small, dx + 14, 250, JCH_LONG[j], C_MUTE);
        snprintf(b, sizeof(b), "home %.0f" DEG DOT "now %.0f" DEG, s->home[j], s->pos[j]);
        text(g, f_small, dx + 14, 270, b, C_MUTE);
        if (j == UI_SHOULDER)
            text_wrap(g, f_body, dx, 350, dw, "The shoulder drives two mirrored servos. Right servo = 120 - left, so both stay inside 10-180.", C_MUTE);
        else if (j == UI_GRIPPER)
            text_wrap(g, f_body, dx, 350, dw, "Gripper protection is next: a grip-stop angle so closing never presses past the object.", C_WARN);
    } else {
        text(g, f_label, dx + 14, 134, "BASE", C_MUTE);
        snprintf(b, sizeof(b), "%ld", s->base_steps);
        text(g, f_val, dx + 14, 156, b, C_PAPER);
        text(g, f_small, dx + 14, 204, "steps from power-up / last zero", C_MUTE);
        text_wrap(g, f_body, dx, 350, dw, "No position feedback. Soft limits and a set-zero command come with the limits editor.", C_MUTE);
    }
}

static void page_controller(gfx_t *g, const ui_state_t *s)
{
    static const char *MAP[][2] = {
        { "Left stick", "base (left/right), shoulder (up/down)" }, { "Right stick", "wrist 2 (left/right), elbow (up/down)" },
        { "D-pad up / down", "wrist 1" }, { "LT / RT", "gripper close / open" }, { "LB / RB", "speed - / +" },
        { "Y (top)", "straight pose" }, { "BACK", "open the menu" }, { "START", "stop all motion" } };
    text(g, f_label, 18, 100, "BUTTON MAP", C_MUTE);
    for (int i = 0; i < 8; ++i) {
        int y = 124 + i * 46;
        box(g, 14, y, 640, 40, C_PANEL, C_RULE);
        text(g, f_jname, 28, y + 9, MAP[i][0], C_PAPER);
        text(g, f_body, 250, y + 11, MAP[i][1], C_MUTE);
    }
    int dx = 668, dw = UI_W - 14 - dx;
    box(g, dx, 124, dw, 160, C_PANEL, C_RULE);
    text(g, f_label, dx + 14, 134, "CONTROLLER", C_MUTE);
    text(g, f_jname, dx + 14, 158, s->pad_ok ? "Connected" : "Not connected", s->pad_ok ? C_OK : C_STOP);
    text(g, f_small, dx + 14, 192, "Cosmic Byte Blitz (0d22:0c31)", C_MUTE);
    text(g, f_small, dx + 14, 210, "or Ares (2563:057a)", C_MUTE);
    text(g, f_small, dx + 14, 236, "sticks: speed follows how far", C_MUTE);
    text(g, f_small, dx + 14, 252, "you push them", C_MUTE);
    text_wrap(g, f_body, dx, 300, dw, "While the menu is open the sticks do not move the arm. Calibration of every button comes next.", C_MUTE);
}

static void page_safety(gfx_t *g, const ui_state_t *s)
{
    static const char *STEP[] = {
        "1  Button pressed: GPIO22 goes HIGH", "2  Highest-priority task stops every motion",
        "3  Arm moves slowly to the safe pose (pose not set yet)", "4  Stays stopped until START + BACK held 2 s" };
    text(g, f_label, 18, 100, "EMERGENCY STOP", C_MUTE);
    box(g, 14, 124, 640, 66, C_PANEL2, C_WARN);
    text(g, f_jname, 28, 134, "NOT INSTALLED YET", C_WARN);
    text(g, f_body, 28, 162, "Planned: a push button on GPIO22 (header pin 15), no power cut.", C_MUTE);
    for (int i = 0; i < 4; ++i) {
        box(g, 14, 204 + i * 50, 640, 42, C_PANEL, C_RULE);
        text(g, f_body, 28, 215 + i * 50, STEP[i], C_PAPER);
    }
    int dx = 668, dw = UI_W - 14 - dx;
    box(g, dx, 124, dw, 120, C_PANEL, C_RULE);
    text(g, f_label, dx + 14, 134, "STOP NOW", C_MUTE);
    text(g, f_jname, dx + 14, 158, "START button", C_PAPER);
    text(g, f_small, dx + 14, 192, "stops all motion at any time,", C_MUTE);
    text(g, f_small, dx + 14, 208, "also while the menu is open", C_MUTE);
    (void)s;
}

static void page_system(gfx_t *g, const ui_state_t *s, const ui_nav_t *n)
{
    char b[96];
    static const struct { const char *name; int prio; const char *release; } T[] = {
        { "stepper", 50, "step timer (A4988 pulses)" }, { "control", 40, "every 10 ms" }, { "command", 25, "QNX messages from the screen" },
        { "pad input", 0, "HID reports (~125 Hz)" }, { "persist", 0, "every 0.5 s" }, { "screen (armui)", 0, "20 frames/s, own process" } };
    text(g, f_label, 18, 100, "RTOS TASKS", C_MUTE);
    box(g, 14, 124, 640, 34, C_PANEL2, C_RULE);
    text(g, f_label, 28, 134, "TASK", C_MUTE); text(g, f_label, 220, 134, "PRIORITY", C_MUTE); text(g, f_label, 340, 134, "RUNS", C_MUTE);
    for (int i = 0; i < 6; ++i) {
        int y = 162 + i * 42;
        box(g, 14, y, 640, 38, C_PANEL, C_RULE);
        text(g, f_jname, 28, y + 8, T[i].name, C_PAPER);
        if (T[i].prio) snprintf(b, sizeof(b), "FIFO %d", T[i].prio); else snprintf(b, sizeof(b), "normal");
        text(g, f_mono, 220, y + 10, b, C_PAPER);
        text(g, f_body, 340, y + 10, T[i].release, C_MUTE);
    }
    text_wrap(g, f_body, 14, 424, 640, "Between processes: shared memory (live state, seqlock), QNX pulses (buttons to the screen), QNX messages (commands to the arm).", C_MUTE);

    int dx = 668, dw = UI_W - 14 - dx;
    box(g, dx, 124, dw, 150, C_PANEL, C_RULE);
    text(g, f_label, dx + 14, 134, "MEASURED NOW", C_MUTE);
    snprintf(b, sizeof(b), "control  %.1f Hz", n->ctl_hz);  text(g, f_mono, dx + 14, 160, b, n->ctl_hz > 90 ? C_OK : C_WARN);
    snprintf(b, sizeof(b), "frame    %.1f ms", n->frame_ms); text(g, f_mono, dx + 14, 184, b, C_PAPER);
    snprintf(b, sizeof(b), "link     %s", s->data_ok ? "live" : "no data");  text(g, f_mono, dx + 14, 208, b, s->data_ok ? C_OK : C_STOP);
    snprintf(b, sizeof(b), "commands %s", n->ctl_link ? "connected" : "not connected"); text(g, f_mono, dx + 14, 232, b, n->ctl_link ? C_OK : C_WARN);
    box(g, dx, 288, dw, 120, C_PANEL, C_RULE);
    text(g, f_label, dx + 14, 298, "PI", C_MUTE);
    text(g, f_small, dx + 14, 322, s->link ? s->link : "cable 169.254.251.3", C_PAPER);
    text(g, f_small, dx + 14, 342, "QNX 8.0" DOT "Raspberry Pi 4", C_MUTE);
    snprintf(b, sizeof(b), "path %d samples", s->rec_samples);
    text(g, f_small, dx + 14, 362, b, C_MUTE);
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
    text_wrap(g, f_body, 370, 480, 600, "The sticks do not move the arm while the menu is open. START stops motion at any time.", C_MUTE);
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
    hint_bar(g, s, n);
    if (n->toast_frames > 0 && n->toast[0]) overlay_toast(g, n);
}

void ui_draw_dashboard(gfx_t *g, const ui_state_t *s)
{
    ui_nav_t n;
    memset(&n, 0, sizeof(n));
    ui_draw(g, s, &n);
}
