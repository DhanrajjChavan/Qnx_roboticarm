/*
 * uidash: the arm's screen program on the 7" HDMI display.
 *  - reads the live state servotest publishes in shared memory (/arm_state, src/arm_shared.h)
 *  - receives button presses from servotest as QNX pulses while the menu is open (src/arm_ipc.h)
 *  - sends commands to servotest with MsgSend (change mode, leave menu mode)
 * It never moves the arm itself. Run as root (armui.sh does this at boot):  ./uidash 0
 * Build: qcc -Vgcc_ntoaarch64le -Wall -I../../src -I../../third_party/freetype/include -o uidash uidash.c
 *        ../../src/gfx.c ../../src/gfx_font.c ../../src/ui.c -lscreen -lm
 *        -L../../third_party/lib-aarch64le -l:libfreetype.so.6 -Wl,--allow-shlib-undefined
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include <screen/screen.h>
#include "ui.h"
#include "arm_shared.h"
#include "arm_ipc.h"

#define FRAME_NS 50000000ULL            /* 20 frames per second */

static uint64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec;
}

static void read_state_file(ui_state_t *s)
{
    FILE *f = fopen("/data/home/qnxuser/arm_state.txt", "r");
    if (!f) return;
    char tag[16];
    int lvl;
    float p[5];
    long base;
    if (fscanf(f, "%15s %d %f %f %f %f %f %ld", tag, &lvl, &p[0], &p[1], &p[2], &p[3], &p[4], &base) == 8 &&
        (!strcmp(tag, "ARMSTATE2") || !strcmp(tag, "ARMSTATE1"))) {
        if (!strcmp(tag, "ARMSTATE1")) { float t = p[0]; p[0] = p[1]; p[1] = t; }
        s->speed = lvl;
        for (int i = 0; i < 5; ++i) s->pos[i] = p[i];
        s->base_steps = base;
    }
    fclose(f);
}

static const arm_shared_t *open_shm(void)
{
    int fd = shm_open(ARM_SHM_NAME, O_RDONLY, 0);
    if (fd < 0) return NULL;
    void *p = mmap(NULL, sizeof(arm_shared_t), PROT_READ, MAP_SHARED, fd, 0);
    close(fd);
    if (p == MAP_FAILED) return NULL;
    const arm_shared_t *a = p;
    if (a->magic != ARM_SHM_MAGIC || a->version != ARM_SHM_VERSION) { munmap(p, sizeof(arm_shared_t)); return NULL; }
    return a;
}

/* seqlock read: retry until a consistent copy is obtained */
static int copy_shm(const arm_shared_t *a, arm_shared_t *out)
{
    for (int tries = 0; tries < 20; ++tries) {
        uint32_t s1 = __atomic_load_n(&a->seq, __ATOMIC_ACQUIRE);
        if (s1 & 1) continue;
        memcpy(out, (const void *)a, sizeof(*out));
        __atomic_thread_fence(__ATOMIC_SEQ_CST);
        if (__atomic_load_n(&a->seq, __ATOMIC_ACQUIRE) == s1) return 1;
    }
    return 0;
}

/* ---------------- commands to servotest (QNX message passing) ---------------- */
static int ctlCoid = -1;
static int ctl_send(int cmd, int arg)
{
    if (ctlCoid < 0) ctlCoid = name_open(ARM_CTL_NAME, 0);
    if (ctlCoid < 0) return -1;
    arm_ctl_msg_t m = { ARM_CTL_MSG, 0, cmd, arg };
    if (MsgSend(ctlCoid, &m, sizeof(m), NULL, 0) == -1) { name_close(ctlCoid); ctlCoid = -1; return -1; }
    return 0;
}

/* ---------------- navigation ---------------- */
static void toast(ui_nav_t *n, const char *msg)
{
    snprintf(n->toast, sizeof(n->toast), "%s", msg);
    n->toast_frames = 50;                                   /* 2.5 s */
}

static void go_dash(ui_nav_t *n)                            /* back to the Dashboard: the pad drives the arm again */
{
    n->page = UI_PAGE_DASH;
    n->menu_open = 0;
    n->confirm_learn = 0;
    if (ctl_send(CTL_UI_EXIT, 0)) toast(n, "Arm program not reachable");
}

static void start_mode(ui_nav_t *n, int m)
{
    static const char *MSG[3] = { "MANUAL: drive the arm", "LEARN: recording, drive the arm", "AUTO: replaying the saved path" };
    if (ctl_send(CTL_SET_MODE, m)) { toast(n, "Arm program not reachable"); return; }
    go_dash(n);
    toast(n, MSG[m]);
}

static void on_button(ui_nav_t *n, const ui_state_t *s, int btn)
{
    if (btn == BTN_START) { toast(n, "Stopped"); return; }              /* servotest already stopped the arm */
    if (n->confirm_learn) {
        if (btn == BTN_A) { n->confirm_learn = 0; start_mode(n, UI_LEARN); }
        else if (btn == BTN_B || btn == BTN_BACK) n->confirm_learn = 0;
        return;
    }
    if (n->menu_open) {
        if (btn == BTN_UP) n->menu_idx = (n->menu_idx + UI_PAGES - 1) % UI_PAGES;
        else if (btn == BTN_DOWN) n->menu_idx = (n->menu_idx + 1) % UI_PAGES;
        else if (btn == BTN_A) {
            n->menu_open = 0;
            n->page = n->menu_idx;
            n->row_sel = 0;
            if (n->page == UI_PAGE_MODE) n->mode_sel = s->mode;
            if (n->page == UI_PAGE_DASH) go_dash(n);
        } else if (btn == BTN_B || btn == BTN_BACK) {
            n->menu_open = 0;
            if (n->page == UI_PAGE_DASH) go_dash(n);
        }
        return;
    }
    if (btn == BTN_BACK) { n->menu_open = 1; n->menu_idx = n->page; return; }
    switch (n->page) {
    case UI_PAGE_MODE:
        if (btn == BTN_LEFT || btn == BTN_UP) n->mode_sel = (n->mode_sel + 2) % 3;
        else if (btn == BTN_RIGHT || btn == BTN_DOWN) n->mode_sel = (n->mode_sel + 1) % 3;
        else if (btn == BTN_A) {
            if (n->mode_sel == UI_LEARN) n->confirm_learn = 1;
            else if (n->mode_sel == UI_AUTO && s->rec_samples < 2) toast(n, "Nothing recorded yet: choose Learn first");
            else start_mode(n, n->mode_sel);
        } else if (btn == BTN_B) go_dash(n);
        break;
    case UI_PAGE_SETTINGS:
        if (btn == BTN_LB) { n->motor_tab = (n->motor_tab + 5) % 6; n->row_sel = 0; }
        else if (btn == BTN_RB) { n->motor_tab = (n->motor_tab + 1) % 6; n->row_sel = 0; }
        else if (btn == BTN_UP) n->row_sel = (n->row_sel + UI_SETTINGS_ROWS - 1) % UI_SETTINGS_ROWS;
        else if (btn == BTN_DOWN) n->row_sel = (n->row_sel + 1) % UI_SETTINGS_ROWS;
        else if (btn == BTN_A) toast(n, "Editing comes next");
        else if (btn == BTN_B) go_dash(n);
        break;
    case UI_PAGE_DASH:
        go_dash(n);                                         /* stray press: give the pad back to the arm */
        break;
    default:
        if (btn == BTN_B) go_dash(n);
        break;
    }
}

int main(int argc, char **argv)
{
    int secs = argc > 1 ? atoi(argv[1]) : 60;          /* 0 = run until stopped */
    screen_context_t ctx;
    screen_window_t win;
    int dsize[2] = { UI_W, UI_H }, ndisp = 0;

    if (ui_init("/data/home/qnxuser/fonts")) puts("warning: fonts missing, using the bitmap font");
    if (screen_create_context(&ctx, SCREEN_APPLICATION_CONTEXT)) { perror("screen_create_context"); return 1; }
    screen_get_context_property_iv(ctx, SCREEN_PROPERTY_DISPLAY_COUNT, &ndisp);
    if (ndisp > 0) {
        screen_display_t *d = calloc((size_t)ndisp, sizeof(*d));
        screen_get_context_property_pv(ctx, SCREEN_PROPERTY_DISPLAYS, (void **)d);
        screen_get_display_property_iv(d[0], SCREEN_PROPERTY_SIZE, dsize);
        free(d);
    }
    screen_create_window(&win, ctx);
    int usage = SCREEN_USAGE_WRITE | SCREEN_USAGE_NATIVE, fmt = SCREEN_FORMAT_RGBX8888, z = 1000;
    int bsize[2] = { UI_W, UI_H }, pos[2] = { 0, 0 };
    screen_set_window_property_iv(win, SCREEN_PROPERTY_USAGE, &usage);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_FORMAT, &fmt);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_BUFFER_SIZE, bsize);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_SOURCE_SIZE, bsize);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_SIZE, dsize);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_POSITION, pos);
    screen_set_window_property_iv(win, SCREEN_PROPERTY_ZORDER, &z);
    if (screen_create_window_buffers(win, 2)) { perror("screen_create_window_buffers"); return 1; }

    /* our channel for button pulses from servotest */
    name_attach_t *att = name_attach(NULL, ARM_UI_NAME, 0);
    if (!att) perror("name_attach " ARM_UI_NAME " (menu buttons will not work)");

    ui_state_t s;
    ui_nav_t n;
    memset(&s, 0, sizeof(s));
    memset(&n, 0, sizeof(n));
    /* shoulder = 2-servo pair (10-110, home 60), elbow = ch 2 (10-180, home 90) */
    const float flo[5] = { 10, 10, 10, 10, 10 }, fhi[5] = { 110, 180, 180, 180, 120 }, fhome[5] = { 60, 90, 80, 60, 63 };
    const float fdps[5] = { 90, 90, 150, 180, 150 };
    for (int i = 0; i < 5; ++i) { s.lo[i] = s.fac_lo[i] = flo[i]; s.hi[i] = s.fac_hi[i] = fhi[i]; s.home[i] = fhome[i]; s.maxdps[i] = fdps[i]; }
    s.mode = UI_MANUAL; s.speed = 5; s.grip_stop = 40; s.pca_ok = 1; s.base_max_sps = 400; s.base_accel = 800;
    s.pad_name = "Blitz"; s.link = "cable 169.254.251.3";

    ctl_send(CTL_UI_EXIT, 0);                               /* a previous screen program may have left menu mode on */

    const arm_shared_t *a = NULL;
    uint32_t lastBeat = 0, beatAt1s = 0;
    int staleFrames = 1000;
    int quiet = 0;                                          /* frames to wait after a button before trusting ui_mode */
    uint64_t start = now_ns(), nextFrame = start, hzAt = start, stopAt = secs ? start + (uint64_t)secs * 1000000000ULL : 0;
    long frame = 0;
    printf("screen program running %s\n", secs ? "for a limited time" : "until stopped");
    fflush(stdout);

    for (;;) {
        uint64_t now = now_ns();
        if (stopAt && now >= stopAt) break;
        if (access("/dev/screen", F_OK) != 0) { puts("display service gone, exiting"); return 2; }

        if (now >= nextFrame) {                             /* ---- draw a frame ---- */
            nextFrame = now + FRAME_NS;
            if (!a && frame % 20 == 0) a = open_shm();
            arm_shared_t c;
            if (a && copy_shm(a, &c)) {
                if (c.heartbeat != lastBeat) { lastBeat = c.heartbeat; staleFrames = 0; } else staleFrames++;
                if (staleFrames < 20) {
                    s.mode = c.mode == 1 ? UI_LEARN : c.mode == 2 ? UI_AUTO : UI_MANUAL;
                    s.estop = c.estop;
                    s.speed = c.speed;
                    for (int i = 0; i < 5; ++i) {
                        s.pos[i] = c.pos[i]; s.lo[i] = c.lo[i]; s.hi[i] = c.hi[i]; s.home[i] = c.home[i]; s.maxdps[i] = c.maxdps[i];
                    }
                    s.base_steps = c.base_steps;
                    s.base_max_sps = c.base_max_sps;
                    s.base_accel = c.base_accel;
                    s.rec_samples = c.rec_count;
                    s.play_index = c.play_index;
                    s.pad_ok = c.pad_connected > 0;
                    s.pca_ok = c.pwm_ready;
                    s.ui_mode = c.ui_mode;
                }
                if (now - hzAt >= 1000000000ULL) {          /* control-task rate from the heartbeat */
                    n.ctl_hz = (float)(c.heartbeat - beatAt1s) * 1e9f / (float)(now - hzAt);
                    beatAt1s = c.heartbeat;
                    hzAt = now;
                }
            } else staleFrames++;
            s.data_ok = staleFrames < 20;
            if (!s.data_ok && frame % 20 == 0) { read_state_file(&s); s.pad_ok = 0; n.ctl_hz = 0; }
            if (quiet > 0) quiet--;
            s.uptime_s = (unsigned)((now - start) / 1000000000ULL);
            n.ctl_link = ctlCoid >= 0;

            screen_buffer_t bufs[2];
            screen_get_window_property_pv(win, SCREEN_PROPERTY_RENDER_BUFFERS, (void **)bufs);
            void *ptr = NULL;
            int stride = 0;
            screen_get_buffer_property_pv(bufs[0], SCREEN_PROPERTY_POINTER, &ptr);
            screen_get_buffer_property_iv(bufs[0], SCREEN_PROPERTY_STRIDE, &stride);
            if (!ptr) { puts("no render buffer"); return 2; }
            /* Draw in normal RAM, then copy to the window buffer. The window buffer is fast to write but very slow
             * to READ (darkening behind the menu reads every pixel and froze the program for seconds per frame). */
            static uint32_t back[UI_W * UI_H];
            gfx_t g = { back, UI_W, UI_H, UI_W };
            uint64_t t0 = now_ns();
            ui_draw(&g, &s, &n);
            for (int row = 0; row < UI_H; ++row)
                memcpy((uint8_t *)ptr + (size_t)row * (size_t)stride, back + (size_t)row * UI_W, UI_W * sizeof(uint32_t));
            n.frame_ms = (float)(now_ns() - t0) / 1e6f;
            int rect[4] = { 0, 0, UI_W, UI_H };
            if (screen_post_window(win, bufs[0], 1, rect, 0)) { perror("screen_post_window"); return 2; }
            if (n.toast_frames > 0) n.toast_frames--;
            frame++;
        }

        /* ---- wait for a button pulse until the next frame is due ---- */
        if (!att) { usleep(FRAME_NS / 1000); continue; }
        uint64_t wait = nextFrame > now_ns() ? nextFrame - now_ns() : 0;
        if (!wait) continue;
        TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_RECEIVE, NULL, &wait, NULL);
        union { struct _pulse pulse; uint16_t type; } msg;
        int rcvid = MsgReceive(att->chid, &msg, sizeof(msg), NULL);
        if (rcvid == -1) continue;                          /* ETIMEDOUT: time to draw */
        if (rcvid == 0) {
            if (msg.pulse.code == ARM_PULSE_BUTTON) {
                on_button(&n, &s, msg.pulse.value.sival_int);
                quiet = 20;
                printf("pulse: button %d -> page %d, menu %d (item %d)\n", msg.pulse.value.sival_int, n.page, n.menu_open, n.menu_idx);
                fflush(stdout);
                nextFrame = 0;
            }
            else if (msg.pulse.code == _PULSE_CODE_DISCONNECT) ConnectDetach(msg.pulse.scoid);
            continue;
        }
        if (msg.type == _IO_CONNECT) MsgReply(rcvid, EOK, NULL, 0);   /* servotest's name_open() */
        else MsgError(rcvid, ENOSYS);
    }
    screen_destroy_window(win);
    screen_destroy_context(ctx);
    return 0;
}
