/*
 * On-screen UI for the 7" HDMI display (1024x600), drawn with gfx + gfx_font.
 * The design reference is docs/ui-preview/arm-control-screen.html.
 */
#ifndef ARM_UI_H
#define ARM_UI_H

#include <stdint.h>
#include "gfx.h"

#define UI_W 1024
#define UI_H 600
#define UI_TRAIL_MAX 400

enum { UI_SHOULDER, UI_ELBOW, UI_WRIST1, UI_WRIST2, UI_GRIPPER, UI_JOINTS };
enum { UI_MANUAL, UI_LEARN, UI_AUTO };
enum { UI_PAGE_DASH, UI_PAGE_MODE, UI_PAGE_SETTINGS, UI_PAGE_CONTROLLER, UI_PAGE_SAFETY, UI_PAGE_SYSTEM, UI_PAGES };

/* what the arm is doing (from servotest's shared memory) */
typedef struct {
    int   mode;                 /* UI_MANUAL / UI_LEARN / UI_AUTO */
    int   estop, estop_source, estop_pin;
    int   estop_stage;          /* 0 stopped, 1 moving to the home pose, 2 home pose reached, 3 move cancelled */
    int   speed;                /* 1..10 */
    float pos[UI_JOINTS];       /* joint angles, degrees */
    /* live settings and factory values */
    float lo[UI_JOINTS], hi[UI_JOINTS], home[UI_JOINTS], maxdps[UI_JOINTS];
    float fac_lo[UI_JOINTS], fac_hi[UI_JOINTS], fac_home[UI_JOINTS], fac_dps[UI_JOINTS];
    float grip_stop, close_speed, backoff, hold_s;
    int   base_limits_on;
    long  base_lo, base_hi;
    float base_speed, base_fac_speed, steps_deg;
    int   base_accel;
    int   cfg_dirty;
    long  base_steps;
    int   rec_samples;          /* samples in the saved / current recording */
    int   play_index;           /* AUTO: sample being played */
    int   pad_ok, pca_ok, pad_vid, pad_pid;
    uint8_t pad_raw[12];        /* b0 b1 b2 lx ly rx ry lt rt */
    int   ui_mode;              /* servotest gives the pad to the menu */
    /* RTOS monitor */
    int   ctl_exec_us, ctl_exec_max_us, ctl_late_max_us;
    unsigned ctl_misses, ctl_msgs;
    /* screen-side extras */
    char  ip_cable[32], ip_wifi[32];
    unsigned uptime_s;
    int   data_ok;              /* 1 = live data from servotest, 0 = showing the last saved values */
    float estop_pose[UI_JOINTS];
    long  estop_base;
    int   trail_n;              /* path of the gripper tip: shoulder, elbow, wrist 1 per point */
    float trail[UI_TRAIL_MAX][3];
} ui_state_t;

/* where the user is in the menus (kept by the screen program) */
typedef struct {
    int   page;                 /* UI_PAGE_* */
    int   menu_open, menu_idx;
    int   help;                 /* help card shown */
    int   mode_sel;             /* Mode page: highlighted card */
    int   confirm_learn;        /* Mode page: "start a new recording?" shown */
    int   motor_tab;            /* Settings: 0..4 joints, 5 base */
    int   row_sel;              /* Settings: highlighted row */
    char  toast[96];
    int   toast_frames;
    float ctl_hz;               /* measured control-task rate (heartbeat) */
    float frame_ms;             /* time to draw one frame */
    int   ctl_link;             /* command channel to servotest open */
} ui_nav_t;

/* Settings rows (shared by the drawing code and the screen program's button handling) */
enum { ROW_VALUE, ROW_TOGGLE, ROW_ACTION };
enum { ACT_SAVE = 100, ACT_RESET, ACT_ZERO, ACT_PRESET_S, ACT_PRESET_M, ACT_PRESET_L };
#define UI_ROWS_MAX 16
typedef struct {
    int   kind;                 /* ROW_* */
    int   id;                   /* P_* for values/toggles, ACT_* for actions */
    const char *label;
    float step;                 /* change per D-pad press */
} ui_row_t;

int   ui_settings_rows(int motor, ui_row_t *rows);           /* returns the number of rows */
float ui_param_get(const ui_state_t *s, int motor, int param);

/* Load fonts from fontdir. Returns 0 when all fonts were found (text falls back to the bitmap font otherwise). */
int  ui_init(const char *fontdir);
void ui_draw(gfx_t *g, const ui_state_t *s, const ui_nav_t *n);
void ui_draw_dashboard(gfx_t *g, const ui_state_t *s);   /* the Dashboard alone (older test tools) */
const char *ui_page_name(int page);

#endif
