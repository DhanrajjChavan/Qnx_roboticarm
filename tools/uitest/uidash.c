/*
 * uidash: the arm's screen program on the 7" HDMI display.
 *  - reads the live state servotest publishes in shared memory (/arm_state, src/arm_shared.h)
 *  - receives button presses from servotest as QNX pulses while the menu is open (src/arm_ipc.h)
 *  - sends commands to servotest with MsgSend (mode, settings, save, e-stop test, leave menu mode)
 * It never moves the arm itself. Run as root (armui.sh does this at boot):  ./uidash 0
 * Build: qcc -Vgcc_ntoaarch64le -Wall -I../../src -I../../third_party/freetype/include -o uidash uidash.c
 *        ../../src/gfx.c ../../src/gfx_font.c ../../src/ui.c -lscreen -lm -lsocket
 *        -L../../third_party/lib-aarch64le -l:libfreetype.so.6 -Wl,--allow-shlib-undefined
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include <screen/screen.h>
#include "ui.h"
#include "arm_shared.h"
#include "arm_ipc.h"

#define FRAME_NS    50000000ULL         /* 20 frames per second */
#define HOME_DIR    "/data/home/qnxuser"
#define RECORD_FILE HOME_DIR "/arm_record.bin"

static uint64_t now_ns(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000000ULL + (uint64_t)t.tv_nsec;
}

static void read_state_file(ui_state_t *s)
{
    FILE *f = fopen(HOME_DIR "/arm_state.txt", "r");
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

static void copy_state(ui_state_t *s, const arm_shared_t *c)
{
    s->mode = c->mode == 1 ? UI_LEARN : c->mode == 2 ? UI_AUTO : UI_MANUAL;
    s->estop = c->estop; s->estop_source = c->estop_source; s->estop_pin = c->estop_pin; s->estop_stage = c->estop_stage;
    s->speed = c->speed;
    for (int i = 0; i < 5; ++i) {
        s->pos[i] = c->pos[i];
        s->lo[i] = c->lo[i]; s->hi[i] = c->hi[i]; s->home[i] = c->home[i]; s->maxdps[i] = c->maxdps[i];
        s->fac_lo[i] = c->fac_lo[i]; s->fac_hi[i] = c->fac_hi[i]; s->fac_home[i] = c->fac_home[i]; s->fac_dps[i] = c->fac_dps[i];
    }
    s->grip_stop = c->grip_stop; s->close_speed = c->close_speed; s->backoff = c->backoff; s->hold_s = c->hold_s;
    s->base_limits_on = c->base_on; s->base_lo = c->base_lo; s->base_hi = c->base_hi;
    s->base_speed = c->base_speed; s->base_fac_speed = c->base_fac_speed; s->steps_deg = c->steps_deg;
    s->base_accel = c->base_accel;
    s->cfg_dirty = c->cfg_dirty;
    s->base_steps = c->base_steps;
    s->rec_samples = c->rec_count;
    s->play_index = c->play_index;
    s->pad_ok = c->pad_connected > 0; s->pad_vid = c->pad_vid; s->pad_pid = c->pad_pid;
    memcpy(s->pad_raw, c->pad_raw, sizeof(s->pad_raw));
    s->pca_ok = c->pwm_ready;
    s->ui_mode = c->ui_mode;
    s->ctl_exec_us = c->ctl_exec_us; s->ctl_exec_max_us = c->ctl_exec_max_us; s->ctl_late_max_us = c->ctl_late_max_us;
    s->ctl_misses = c->ctl_misses; s->ctl_msgs = c->ctl_msgs;
}

/* ---------------- network addresses (System page) ---------------- */
static void read_ips(ui_state_t *s)
{
    struct ifaddrs *ifs, *i;
    s->ip_cable[0] = s->ip_wifi[0] = 0;
    if (getifaddrs(&ifs)) return;
    for (i = ifs; i; i = i->ifa_next) {
        if (!i->ifa_addr || i->ifa_addr->sa_family != AF_INET) continue;
        char ip[INET_ADDRSTRLEN];
        inet_ntop(AF_INET, &((struct sockaddr_in *)i->ifa_addr)->sin_addr, ip, sizeof(ip));
        if (!strncmp(i->ifa_name, "genet", 5)) snprintf(s->ip_cable, sizeof(s->ip_cable), "%s", ip);
        else if (!strncmp(i->ifa_name, "bcm", 3) || !strncmp(i->ifa_name, "wl", 2)) snprintf(s->ip_wifi, sizeof(s->ip_wifi), "%s", ip);
    }
    freeifaddrs(ifs);
}

/* ---------------- gripper-tip trail ---------------- */
static void trail_add(ui_state_t *s, const float *p)
{
    if (s->trail_n >= UI_TRAIL_MAX) {                       /* full: keep every second point */
        for (int i = 0; i < UI_TRAIL_MAX / 2; ++i) memcpy(s->trail[i], s->trail[2 * i], sizeof(s->trail[0]));
        s->trail_n = UI_TRAIL_MAX / 2;
    }
    s->trail[s->trail_n][0] = p[0]; s->trail[s->trail_n][1] = p[1]; s->trail[s->trail_n][2] = p[2];
    s->trail_n++;
}

/* the saved path (arm_record.bin, "ARM2"/"ARM1": 12-byte header, then float pos[5] + int32 base per sample) */
static void trail_load(ui_state_t *s)
{
    struct { uint32_t magic, count, size; } h;
    struct { float pos[5]; int32_t base; } smp;
    s->trail_n = 0;
    FILE *f = fopen(RECORD_FILE, "rb");
    if (!f) return;
    if (fread(&h, sizeof(h), 1, f) == 1 && (h.magic == 0x41524D32u || h.magic == 0x41524D31u) &&
        h.size == sizeof(smp) && h.count > 0) {
        uint32_t step = h.count / UI_TRAIL_MAX + 1;
        for (uint32_t k = 0; k < h.count && fread(&smp, sizeof(smp), 1, f) == 1; ++k) {
            if (k % step) continue;
            if (h.magic == 0x41524D31u) { float t = smp.pos[0]; smp.pos[0] = smp.pos[1]; smp.pos[1] = t; }
            trail_add(s, smp.pos);
        }
    }
    fclose(f);
}

/* ---------------- commands to servotest (QNX message passing) ---------------- */
static int ctlCoid = -1;
/* returns EOK, an errno from servotest (EINVAL, EBUSY), or -1 when servotest is not reachable */
static int ctl_send4(int cmd, int arg, int sub, float val)
{
    if (ctlCoid < 0) ctlCoid = name_open(ARM_CTL_NAME, 0);
    if (ctlCoid < 0) return -1;
    arm_ctl_msg_t m = { ARM_CTL_MSG, 0, cmd, arg, sub, val };
    int rc = MsgSend(ctlCoid, &m, sizeof(m), NULL, 0);
    if (rc == -1) { name_close(ctlCoid); ctlCoid = -1; return -1; }
    return rc;
}
static int ctl_send(int cmd, int arg) { return ctl_send4(cmd, arg, 0, 0); }

/* ---------------- navigation ---------------- */
static void toast(ui_nav_t *n, const char *msg)
{
    snprintf(n->toast, sizeof(n->toast), "%s", msg);
    n->toast_frames = 50;                                   /* 2.5 s */
}

static void toast_rc(ui_nav_t *n, int rc, const char *ok)
{
    if (rc == EOK) { if (ok) toast(n, ok); }
    else if (rc == -1) toast(n, "Arm program not reachable");
    else if (rc == EBUSY) toast(n, "Move the joint inside the new range first");
    else if (rc == EINVAL) toast(n, "Limit reached (narrow / slower only)");
    else toast(n, "Not accepted");
}

static void go_dash(ui_nav_t *n)                            /* back to the Dashboard: the pad drives the arm again */
{
    n->page = UI_PAGE_DASH;
    n->menu_open = 0;
    n->confirm_learn = 0;
    n->help = 0;
    if (ctl_send(CTL_UI_EXIT, 0) == -1) toast(n, "Arm program not reachable");
}

static void start_mode(ui_nav_t *n, int m)
{
    static const char *MSG[3] = { "MANUAL: drive the arm", "LEARN: recording, drive the arm", "AUTO: replaying the saved path" };
    int rc = ctl_send(CTL_SET_MODE, m);
    if (rc) { toast_rc(n, rc, NULL); return; }
    go_dash(n);
    toast(n, MSG[m]);
}

static void settings_button(ui_nav_t *n, const ui_state_t *s, int btn)
{
    ui_row_t rows[UI_ROWS_MAX];
    int nr = ui_settings_rows(n->motor_tab, rows);
    if (n->row_sel >= nr) n->row_sel = nr - 1;
    const ui_row_t *r = &rows[n->row_sel];
    int motor = n->motor_tab, jj = motor < 5 ? motor : 0;

    if (btn == BTN_LB) { n->motor_tab = (n->motor_tab + 5) % 6; n->row_sel = 0; }
    else if (btn == BTN_RB) { n->motor_tab = (n->motor_tab + 1) % 6; n->row_sel = 0; }
    else if (btn == BTN_UP) n->row_sel = (n->row_sel + nr - 1) % nr;
    else if (btn == BTN_DOWN) n->row_sel = (n->row_sel + 1) % nr;
    else if (btn == BTN_B) go_dash(n);
    else if ((btn == BTN_LEFT || btn == BTN_RIGHT) && r->kind == ROW_VALUE) {
        float v = ui_param_get(s, jj, r->id) + (btn == BTN_RIGHT ? r->step : -r->step);
        toast_rc(n, ctl_send4(CTL_SET_PARAM, r->id, motor, v), NULL);
    } else if ((btn == BTN_LEFT || btn == BTN_RIGHT || btn == BTN_A) && r->kind == ROW_TOGGLE) {
        float v = ui_param_get(s, jj, r->id) > 0.5f ? 0.0f : 1.0f;
        int rc = ctl_send4(CTL_SET_PARAM, r->id, motor, v);
        if (rc == EBUSY) toast(n, "Base is outside the limits: move it inside first");
        else toast_rc(n, rc, v > 0.5f ? "Base soft limits ON" : "Base soft limits OFF");
    } else if (btn == BTN_A && r->kind == ROW_ACTION) {
        switch (r->id) {
        case ACT_SAVE:     toast_rc(n, ctl_send(CTL_SAVE_CFG, 0), "Saving..."); break;
        case ACT_RESET:    toast_rc(n, ctl_send4(CTL_RESET_MOTOR, 0, motor, 0), "Factory values (not saved yet)"); break;
        case ACT_ZERO:     toast_rc(n, ctl_send(CTL_BASE_ZERO, 0), "Base zero set here"); break;
        case ACT_PRESET_S: toast_rc(n, ctl_send4(CTL_SET_PARAM, P_GRIP_STOP, UI_GRIPPER, 30), "Grip stop 30" "\xC2\xB0"); break;
        case ACT_PRESET_M: toast_rc(n, ctl_send4(CTL_SET_PARAM, P_GRIP_STOP, UI_GRIPPER, 50), "Grip stop 50" "\xC2\xB0"); break;
        case ACT_PRESET_L: toast_rc(n, ctl_send4(CTL_SET_PARAM, P_GRIP_STOP, UI_GRIPPER, 75), "Grip stop 75" "\xC2\xB0"); break;
        }
    }
}

static void on_button(ui_nav_t *n, const ui_state_t *s, int btn)
{
    if (btn == BTN_START) { toast(n, "Stopped"); return; }              /* servotest already stopped the arm */
    if (n->help) { if (btn == BTN_X || btn == BTN_B || btn == BTN_BACK) n->help = 0; return; }
    if (btn == BTN_X && (n->menu_open || n->page != UI_PAGE_DASH)) { n->help = 1; return; }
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
        settings_button(n, s, btn);
        break;
    case UI_PAGE_SAFETY:
        if (btn == BTN_A) toast_rc(n, ctl_send(CTL_ESTOP_TEST, 0), "E-stop test: arm stopped");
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

static void on_event(ui_nav_t *n, ui_state_t *s, int code)
{
    switch (code) {
    case EV_GRIP_STOP:    toast(n, "Grip stop reached: gripper eased off"); break;
    case EV_GRIP_TIMEOUT: toast(n, "Gripper closed too long: stopped"); break;
    case EV_BASE_LIMIT:   toast(n, "Base soft limit reached"); break;
    case EV_ESTOP_SAFE:   toast(n, "E-stop: arm is in the home pose"); break;
    case EV_ESTOP:                                          /* the pose at the stop is captured in main() */
        n->menu_open = n->help = n->confirm_learn = 0;
        n->page = UI_PAGE_DASH;
        break;
    case EV_ESTOP_RESET:  toast(n, "E-stop reset: arm ready"); break;
    case EV_SAVED:        toast(n, "Settings saved"); break;
    case EV_NO_RECORDING: toast(n, "Nothing recorded yet"); break;
    }
}

int main(int argc, char **argv)
{
    int secs = argc > 1 ? atoi(argv[1]) : 60;          /* 0 = run until stopped */
    screen_context_t ctx;
    screen_window_t win;
    int dsize[2] = { UI_W, UI_H }, ndisp = 0;

    if (ui_init(HOME_DIR "/fonts")) puts("warning: fonts missing, using the bitmap font");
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

    static ui_state_t s;
    ui_nav_t n;
    memset(&s, 0, sizeof(s));
    memset(&n, 0, sizeof(n));
    /* shown until servotest publishes (shoulder = 2-servo pair 10-110, elbow = ch 2 10-180) */
    const float flo[5] = { 10, 10, 10, 10, 10 }, fhi[5] = { 110, 180, 180, 180, 120 }, fhome[5] = { 60, 90, 80, 60, 63 };
    const float fdps[5] = { 90, 90, 150, 180, 150 };
    for (int i = 0; i < 5; ++i) {
        s.lo[i] = s.fac_lo[i] = flo[i]; s.hi[i] = s.fac_hi[i] = fhi[i];
        s.home[i] = s.fac_home[i] = fhome[i]; s.maxdps[i] = s.fac_dps[i] = fdps[i];
    }
    s.mode = UI_MANUAL; s.speed = 5; s.grip_stop = 40; s.close_speed = 30; s.backoff = 2; s.hold_s = 3;
    s.base_lo = -4000; s.base_hi = 4000;
    read_ips(&s);

    ctl_send(CTL_UI_EXIT, 0);                               /* a previous screen program may have left menu mode on */

    const arm_shared_t *a = NULL;
    uint32_t lastBeat = 0, beatAt1s = 0, lastEv = 0;
    int evInit = 0, lastMode = -1, lastRec = -1;
    int staleFrames = 1000;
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
                    int wasEstop = s.estop;
                    copy_state(&s, &c);
                    if (s.estop && !wasEstop) {             /* just latched: remember where the arm stopped */
                        memcpy(s.estop_pose, s.pos, sizeof(s.estop_pose));
                        s.estop_base = s.base_steps;
                    }
                    if (!evInit) { lastEv = c.event_seq; evInit = 1; }   /* ignore events from before we started */
                    if (c.event_seq != lastEv) { lastEv = c.event_seq; on_event(&n, &s, c.event_code); nextFrame = 0; }
                }
                if (now - hzAt >= 1000000000ULL) {          /* control-task rate from the heartbeat */
                    n.ctl_hz = (float)(c.heartbeat - beatAt1s) * 1e9f / (float)(now - hzAt);
                    beatAt1s = c.heartbeat;
                    hzAt = now;
                }
            } else staleFrames++;
            s.data_ok = staleFrames < 20;
            if (!s.data_ok && frame % 20 == 0) { read_state_file(&s); s.pad_ok = 0; n.ctl_hz = 0; }

            /* trail: what is being recorded (LEARN) or the saved path (AUTO) */
            if (s.mode != lastMode || (s.mode == UI_AUTO && s.rec_samples != lastRec)) {
                s.trail_n = 0;
                if (s.mode == UI_AUTO) trail_load(&s);
                lastMode = s.mode;
                lastRec = s.rec_samples;
            }
            if (s.mode == UI_LEARN && s.data_ok && frame % 2 == 0) trail_add(&s, s.pos);

            if (frame % 100 == 0) read_ips(&s);             /* every 5 s */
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
                if (!s.estop) on_button(&n, &s, msg.pulse.value.sival_int);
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
