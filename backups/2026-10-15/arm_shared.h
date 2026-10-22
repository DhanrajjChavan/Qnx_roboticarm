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
#define ARM_SHM_VERSION 2
#define ARM_SHM_AXES    5               /* shoulder, elbow, wrist 1, wrist 2, gripper */

typedef struct {
    uint32_t magic, version;
    volatile uint32_t seq;              /* odd while the writer is updating */
    uint32_t heartbeat;                 /* +1 every control tick; stops when servotest stops */
    int32_t  mode;                      /* 0 manual, 1 learn, 2 auto */
    int32_t  estop;                     /* 1 = e-stop latched (not implemented yet) */
    int32_t  speed;                     /* 1..10 */
    float    pos[ARM_SHM_AXES];         /* commanded joint angles, degrees */
    float    lo[ARM_SHM_AXES], hi[ARM_SHM_AXES], home[ARM_SHM_AXES];
    int32_t  base_steps;
    int32_t  rec_count;                 /* samples in the recording */
    int32_t  play_index;                /* AUTO: sample being played */
    int32_t  pad_connected;             /* number of supported pads attached */
    int32_t  pwm_ready;                 /* PCA9685 found */
    /* version 2 */
    float    maxdps[ARM_SHM_AXES];      /* max joint speed at speed level 10, deg/s */
    int32_t  base_max_sps;              /* base max steps/s at speed level 10 */
    int32_t  base_accel;                /* base acceleration, steps/s^2 */
    int32_t  ui_mode;                   /* 1 = pad buttons go to the on-screen menu, the arm does not move */
} arm_shared_t;

#endif
