/*
 * Live arm state shared between servotest (writer, control task, every 10 ms) and the screen
 * program (reader, ~20 Hz) through a QNX shared-memory object.
 *
 * Seqlock: the writer makes seq odd, writes, then makes it even again. A reader copies the struct and
 * keeps the copy only if seq was even and unchanged across the copy. No lock is shared between the
 * processes, so the screen can never block the control task.
 */
#ifndef ARM_SHARED_H
#define ARM_SHARED_H

#include <stdint.h>

#define ARM_SHM_NAME    "/arm_state"
#define ARM_SHM_MAGIC   0x41524D53u     /* "ARMS" */
#define ARM_SHM_VERSION 4
#define ARM_SHM_AXES    5               /* shoulder, elbow, wrist 1, wrist 2, gripper */

typedef struct {
    uint32_t magic, version;
    volatile uint32_t seq;              /* odd while the writer is updating */
    uint32_t heartbeat;                 /* +1 every control tick; stops when servotest stops */
    int32_t  mode;                      /* 0 manual, 1 learn, 2 auto */
    int32_t  estop;                     /* 1 = e-stop latched */
    int32_t  estop_source;              /* 1 = button (GPIO22), 2 = test from the screen */
    int32_t  estop_pin;                 /* current level of the e-stop input */
    int32_t  estop_stage;               /* 0 stopped, 1 moving to the home pose, 2 home pose reached, 3 move cancelled */
    int32_t  speed;                     /* 1..10 */
    float    pos[ARM_SHM_AXES];         /* commanded joint angles, degrees */

    /* live settings (what is applied now) and the factory values */
    float    lo[ARM_SHM_AXES], hi[ARM_SHM_AXES], home[ARM_SHM_AXES], maxdps[ARM_SHM_AXES];
    float    fac_lo[ARM_SHM_AXES], fac_hi[ARM_SHM_AXES], fac_home[ARM_SHM_AXES], fac_dps[ARM_SHM_AXES];
    float    grip_stop, close_speed, backoff, hold_s;
    int32_t  base_on, base_lo, base_hi;
    float    base_speed, base_fac_speed, steps_deg;
    int32_t  base_accel;
    int32_t  cfg_dirty;                 /* live settings differ from arm_config.txt */

    int32_t  base_steps;
    int32_t  rec_count;                 /* samples in the recording */
    int32_t  play_index;                /* AUTO: sample being played */
    int32_t  pad_connected;             /* number of supported pads attached */
    int32_t  pad_vid, pad_pid;
    uint8_t  pad_raw[12];               /* b0 b1 b2 lx ly rx ry lt rt (report bytes 0,1,2,3,4,5,6,17,18) */
    int32_t  pwm_ready;                 /* PCA9685 found */
    int32_t  ui_mode;                   /* 1 = pad buttons go to the on-screen menu, the arm does not move */

    uint32_t event_seq;                 /* +1 for every new event */
    int32_t  event_code;                /* EV_* of the newest event */

    /* control task timing (microseconds), RTOS monitor */
    int32_t  ctl_exec_us, ctl_exec_max_us, ctl_late_max_us;
    uint32_t ctl_misses;                /* ticks that ran over 3 ms or woke more than 2 ms late */
    uint32_t ctl_msgs;                  /* commands received from the screen */
} arm_shared_t;

#endif
