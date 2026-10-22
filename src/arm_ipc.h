/*
 * QNX message passing between servotest and the screen program.
 *
 *   servotest --pulses--> screen   button presses while the on-screen menu is open (code ARM_PULSE_BUTTON)
 *   screen  --MsgSend--> servotest commands (mode, stop, settings, e-stop test, leave menu mode); replied with EOK or an errno
 *
 * Both sides register a name with name_attach(): /dev/name/local/arm_ctl (servotest) and .../arm_ui (screen).
 */
#ifndef ARM_IPC_H
#define ARM_IPC_H

#include <stdint.h>
#include <sys/neutrino.h>

#define ARM_CTL_NAME     "arm_ctl"
#define ARM_UI_NAME      "arm_ui"
#define ARM_PULSE_BUTTON (_PULSE_CODE_MINAVAIL + 1)
#define ARM_CTL_MSG      0x4100          /* message type, above the _IO_* range */

/* buttons forwarded to the screen */
enum { BTN_NONE, BTN_UP, BTN_DOWN, BTN_LEFT, BTN_RIGHT, BTN_A, BTN_B, BTN_X, BTN_Y, BTN_LB, BTN_RB, BTN_BACK, BTN_START };

/* commands sent to servotest */
enum { CTL_UI_EXIT = 1,     /* leave menu mode: the pad drives the arm again */
       CTL_SET_MODE,        /* arg: 0 manual, 1 learn (new recording), 2 auto */
       CTL_STOP,            /* stop motion, leave auto */
       CTL_SET_SPEED,       /* arg: 1..10 */
       CTL_HOME,            /* straight pose */
       CTL_SET_PARAM,       /* arg: P_*, sub: motor (0..4 joints, 5 base), val: new value. EINVAL = outside the
                               allowed range, EBUSY = the joint is outside the new range (move it inside first) */
       CTL_SAVE_CFG,        /* write the live settings to arm_config.txt */
       CTL_RESET_MOTOR,     /* sub: motor; back to the factory values (live, not saved) */
       CTL_BASE_ZERO,       /* the current base position becomes step 0 */
       CTL_ESTOP_TEST };    /* latch the e-stop exactly like the button does */

/* settings that can be changed from the screen */
enum { P_LO = 1, P_HI, P_HOME, P_SPEED,                           /* joints */
       P_GRIP_STOP, P_CLOSE_SPEED, P_BACKOFF, P_HOLD_S,           /* gripper protection */
       P_BASE_ON, P_BASE_LO, P_BASE_HI, P_BASE_SPEED, P_STEPS_DEG }; /* base */

/* events servotest reports to the screen (shared memory event_code / event_seq) */
enum { EV_NONE, EV_GRIP_STOP, EV_GRIP_TIMEOUT, EV_BASE_LIMIT, EV_ESTOP, EV_ESTOP_RESET, EV_SAVED, EV_NO_RECORDING,
       EV_ESTOP_SAFE };      /* e-stop: home pose reached */

typedef struct {
    uint16_t type;          /* ARM_CTL_MSG */
    uint16_t pad;
    int32_t  cmd;
    int32_t  arg;
    int32_t  sub;
    float    val;
} arm_ctl_msg_t;

#endif
