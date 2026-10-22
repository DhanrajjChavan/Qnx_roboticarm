/*
 * On-screen UI for the 7" HDMI display (1024x600), drawn with gfx + gfx_font.
 * The design reference is docs/ui-preview/arm-control-screen.html.
 */
#ifndef ARM_UI_H
#define ARM_UI_H

#include "gfx.h"

#define UI_W 1024
#define UI_H 600

enum { UI_SHOULDER, UI_ELBOW, UI_WRIST1, UI_WRIST2, UI_GRIPPER, UI_JOINTS };
enum { UI_MANUAL, UI_LEARN, UI_AUTO };
enum { UI_PAGE_DASH, UI_PAGE_MODE, UI_PAGE_SETTINGS, UI_PAGE_CONTROLLER, UI_PAGE_SAFETY, UI_PAGE_SYSTEM, UI_PAGES };

/* what the arm is doing (from servotest's shared memory) */
typedef struct {
    int   mode;                 /* UI_MANUAL / UI_LEARN / UI_AUTO */
    int   estop;                /* 1 = e-stop latched */
    int   speed;                /* 1..10 */
    float pos[UI_JOINTS];       /* joint angles, degrees */
    float lo[UI_JOINTS], hi[UI_JOINTS];   /* active limits */
    float fac_lo[UI_JOINTS], fac_hi[UI_JOINTS], home[UI_JOINTS];
    float maxdps[UI_JOINTS];    /* max speed at level 10, deg/s */
    float grip_stop;            /* gripper never closes past this */
    long  base_steps;
    int   base_limits_on;
    long  base_lo, base_hi;
    int   base_max_sps, base_accel;
    int   rec_samples;          /* samples in the saved / current recording */
    int   play_index;           /* AUTO: sample being played */
    int   pad_ok, pca_ok;
    int   ui_mode;              /* servotest gives the pad to the menu */
    const char *pad_name;
    const char *link;           /* e.g. "cable 169.254.251.3" */
    unsigned uptime_s;
    int   data_ok;              /* 1 = live data from servotest, 0 = showing the last saved values */
} ui_state_t;

/* where the user is in the menus (kept by the screen program) */
typedef struct {
    int   page;                 /* UI_PAGE_* */
    int   menu_open, menu_idx;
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

#define UI_SETTINGS_ROWS 6

/* Load fonts from fontdir. Returns 0 when all fonts were found (text falls back to the bitmap font otherwise). */
int  ui_init(const char *fontdir);
void ui_draw(gfx_t *g, const ui_state_t *s, const ui_nav_t *n);
void ui_draw_dashboard(gfx_t *g, const ui_state_t *s);   /* the Dashboard alone (older test tools) */
const char *ui_page_name(int page);

#endif
