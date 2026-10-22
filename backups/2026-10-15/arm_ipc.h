/*
 * QNX message passing between servotest and the screen program.
 *
 *   servotest --pulses--> screen   button presses while the on-screen menu is open (code ARM_PULSE_BUTTON)
 *   screen  --MsgSend--> servotest commands (switch mode, stop, speed, leave menu mode); replied with EOK or an errno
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
       CTL_HOME };          /* straight pose */

typedef struct {
    uint16_t type;          /* ARM_CTL_MSG */
    uint16_t pad;
    int32_t  cmd;
    int32_t  arg;
} arm_ctl_msg_t;

#endif
