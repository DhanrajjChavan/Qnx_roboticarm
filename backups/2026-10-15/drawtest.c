/*
 * drawtest: draws each part of the UI into an off-screen buffer and reports which part does not finish.
 * Includes ui.c directly so its static drawing functions can be called one by one.
 * Build: qcc -Vgcc_ntoaarch64le -Wall -I../../src -I../../third_party/freetype/include -o drawtest drawtest.c
 *        ../../src/gfx.c ../../src/gfx_font.c -lm -L../../third_party/lib-aarch64le -l:libfreetype.so.6 -Wl,--allow-shlib-undefined
 */
#include <stdlib.h>
#include <time.h>
#include "../../src/ui.c"

static double ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }
#define STEP(name, call) do { printf("%-16s ...", name); fflush(stdout); double t0 = ms(); call; printf(" %.1f ms\n", ms() - t0); fflush(stdout); } while (0)

int main(void)
{
    static uint32_t px[UI_W * UI_H];
    gfx_t g = { px, UI_W, UI_H, UI_W };
    ui_state_t s;
    ui_nav_t n;
    memset(&s, 0, sizeof(s));
    memset(&n, 0, sizeof(n));
    for (int i = 0; i < 5; ++i) { s.lo[i] = 10; s.hi[i] = 170; s.home[i] = 90; s.pos[i] = 60; s.maxdps[i] = 90; s.fac_lo[i] = 10; s.fac_hi[i] = 180; }
    s.speed = 3; s.data_ok = 1; s.pad_ok = 1; s.pca_ok = 1; s.rec_samples = 842;
    printf("fonts: %s\n", ui_init("/data/home/qnxuser/fonts") ? "missing" : "ok");
    STEP("top_bar", top_bar(&g, &s));
    STEP("tabs", tabs(&g, 0));
    STEP("page_dash", page_dash(&g, &s));
    STEP("gfx_dim", gfx_dim(&g, 0, 86, UI_W, 478, 70));
    STEP("text_wrap", text_wrap(&g, f_body, 370, 480, 600, "The sticks do not move the arm while the menu is open.", C_MUTE));
    n.menu_open = 1;
    STEP("overlay_menu", overlay_menu(&g, &n));
    STEP("hint_bar(menu)", hint_bar(&g, &s, &n));
    n.menu_open = 0;
    for (int p = 1; p < UI_PAGES; ++p) {
        n.page = p;
        char nm[32];
        snprintf(nm, sizeof(nm), "page %d", p);
        STEP(nm, ui_draw(&g, &s, &n));
    }
    puts("all done");
    return 0;
}
