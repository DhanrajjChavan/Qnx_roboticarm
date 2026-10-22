/*
 * uitest: phase 0 of the HDMI UI. Opens a fullscreen QNX Screen window, draws a test pattern at
 * 1024x600 (scaled to the display) and keeps it up for N seconds. Does not touch the arm.
 * Build: qcc -Vgcc_ntoaarch64le -Wall -I../../src -o uitest uitest.c ../../src/gfx.c -lscreen
 * Run:   sudo ./uitest 20
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <screen/screen.h>
#include "gfx.h"

#define UI_W 1024
#define UI_H 600

#define C_INK    GFX_RGB(0x0c, 0x0b, 0x0a)
#define C_PANEL  GFX_RGB(0x16, 0x14, 0x12)
#define C_RULE   GFX_RGB(0x2e, 0x2a, 0x26)
#define C_MUTE   GFX_RGB(0x8d, 0x85, 0x7c)
#define C_PAPER  GFX_RGB(0xf4, 0xef, 0xe8)
#define C_ORANGE GFX_RGB(0xff, 0x7a, 0x1a)
#define C_ODIM   GFX_RGB(0x5a, 0x2c, 0x0e)
#define C_OK     GFX_RGB(0x57, 0xd6, 0x8d)
#define C_WARN   GFX_RGB(0xf2, 0xd1, 0x4b)
#define C_STOP   GFX_RGB(0xff, 0x3b, 0x30)

static void pattern(gfx_t *g, int dw, int dh)
{
    char b[96];
    gfx_fill(g, 0, 0, UI_W, UI_H, C_INK);
    for (int x = 0; x < UI_W; x += 50) gfx_fill(g, x, 52, 1, UI_H - 52, GFX_RGB(0x1c, 0x19, 0x17));
    for (int y = 52; y < UI_H; y += 50) gfx_fill(g, 0, y, UI_W, 1, GFX_RGB(0x1c, 0x19, 0x17));

    gfx_fill(g, 0, 0, UI_W, 52, C_ORANGE);
    gfx_fill(g, 18, 18, 16, 16, C_INK);
    gfx_text(g, 46, 14, "QNX ARM", 3, C_INK);
    gfx_text(g, 200, 21, "DISPLAY TEST - PHASE 0", 2, C_INK);

    gfx_frame(g, 0, 0, UI_W, UI_H, 3, C_PAPER);                 /* edge check: all 4 sides visible? */
    gfx_text(g, 8, 60, "0,0", 2, C_PAPER);
    gfx_text(g, UI_W - 8 - gfx_text_w("1023,599", 2), UI_H - 24, "1023,599", 2, C_PAPER);

    int y = 100;
    gfx_text(g, 40, y, "Scale 1: Shoulder 172.9` Elbow 110.0` Base 578 steps", 1, C_PAPER); y += 18;
    gfx_text(g, 40, y, "Scale 2: Shoulder 172.9` Elbow 110.0`", 2, C_PAPER); y += 26;
    gfx_text(g, 40, y, "Scale 3: MANUAL  LEARN  AUTO", 3, C_PAPER); y += 34;
    gfx_text(g, 40, y, "Scale 4: 172.9`", 4, C_ORANGE); y += 44;
    gfx_text(g, 40, y, "abcdefghijklmnopqrstuvwxyz 0123456789 :/-+%()", 2, C_MUTE); y += 34;

    const uint32_t sw[] = { C_INK, C_PANEL, C_RULE, C_MUTE, C_PAPER, C_ORANGE, C_ODIM, C_OK, C_WARN, C_STOP };
    const char *sn[] = { "ink", "panel", "rule", "mute", "paper", "orange", "o-dim", "ok", "warn", "stop" };
    for (int i = 0; i < 10; ++i) {
        gfx_fill(g, 40 + i * 92, y, 80, 40, sw[i]);
        gfx_frame(g, 40 + i * 92, y, 80, 40, 1, C_RULE);
        gfx_text(g, 40 + i * 92, y + 46, sn[i], 1, C_MUTE);
    }

    /* a joint bar like the dashboard */
    y += 80;
    gfx_text(g, 40, y + 4, "WRIST 1", 2, C_PAPER);
    gfx_fill(g, 200, y + 10, 600, 4, C_RULE);
    gfx_fill(g, 200 + 600 * 10 / 180, y + 7, 600 * 170 / 180, 10, C_ODIM);
    gfx_ring(g, 200 + 600 * 80 / 180, y + 12, 6, 2, C_PAPER);
    gfx_fill(g, 200 + 600 * 173 / 180 - 1, y, 3, 24, C_ORANGE);
    gfx_text(g, 830, y + 2, "172.9`", 2, C_PAPER);

    /* an arm-like stroke */
    gfx_line(g, 860, 330, 920, 250, 9, C_ORANGE);
    gfx_line(g, 920, 250, 975, 290, 7, C_ORANGE);
    gfx_disc(g, 860, 330, 7, C_INK); gfx_ring(g, 860, 330, 7, 2, C_PAPER);
    gfx_disc(g, 920, 250, 7, C_INK); gfx_ring(g, 920, 250, 7, 2, C_PAPER);
    gfx_disc(g, 975, 290, 6, C_INK); gfx_ring(g, 975, 290, 6, 2, C_PAPER);

    snprintf(b, sizeof(b), "Drawn at %dx%d, shown on a %dx%d display", UI_W, UI_H, dw, dh);
    gfx_text(g, 40, UI_H - 40, b, 2, C_MUTE);
}

int main(int argc, char **argv)
{
    int secs = argc > 1 ? atoi(argv[1]) : 15;
    screen_context_t ctx;
    screen_window_t win;
    screen_buffer_t buf;
    int ndisp = 0, dsize[2] = { UI_W, UI_H };

    if (screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT)) { perror("screen_create_context"); return 1; }
    screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT, &ndisp);
    if (ndisp > 0) {
        screen_display_t *d = calloc((size_t)ndisp, sizeof(*d));
        screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS, (void **)d);
        screen_get_display_property_iv(d[0], SCREEN_PROPERTY_SIZE, dsize);
        free(d);
    }
    printf("displays: %d, display 0 size %dx%d\n", ndisp, dsize[0], dsize[1]);

    if (screen_create_window(&win, ctx)) { perror("screen_create_window"); return 1; }
    int usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE;
    int fmt = SCREEN_FORMAT_RGBX8888;
    int bsize[2] = { UI_W, UI_H };
    int pos[2] = { 0, 0 };
    int z = 1000;
    screen_set_window_property_iv(win, SCREEN_PROPERTY_USAGE, &usage);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &fmt);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_BUFFER_SIZE, bsize);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_SOURCE_SIZE, bsize);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_SIZE, dsize);       /* fill the display */
    screen_set_window_property_iv(win, SCREEN_PROPERTY_POSITION, pos);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_ZORDER, &z);
    if (screen_create_window_buffers(win, 1)) { perror("screen_create_window_buffers"); return 1; }
    screen_get_window_property_pv(win, SCREEN_PROPERTY_RENDER_BUFFERS, (void **)&buf);

    void *ptr = NULL;
    int stride = 0;
    screen_get_buffer_property_pv(buf, SCREEN_PROPERTY_POINTER, &ptr);
    screen_get_buffer_property_iv(buf, SCREEN_PROPERTY_STRIDE, &stride);
    printf("buffer %p stride %d bytes\n", ptr, stride);
    if (!ptr) { puts("no buffer pointer"); return 1; }

    gfx_t g = { (uint32_t *)ptr, UI_W, UI_H, stride / 4 };
    pattern(&g, dsize[0], dsize[1]);
    int rect[4] = { 0, 0, UI_W, UI_H };
    if (screen_post_window(win, buf, 1, rect, 0)) { perror("screen_post_window"); return 1; }
    printf("test pattern posted, showing for %d s\n", secs);
    fflush(stdout);
    sleep((unsigned)secs);

    screen_destroy_window(win);
    screen_destroy_context(ctx);
    return 0;
}
