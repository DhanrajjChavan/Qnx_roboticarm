/*
 * pulse: send button pulses to the screen program, the same way servotest does (test tool).
 * Usage: pulse 11 2 2 5      (11 = BACK, 2 = DOWN, 5 = A ... see BTN_* in src/arm_ipc.h), 0.7 s apart
 * Build: qcc -Vgcc_ntoaarch64le -Wall -I../../src -o pulse pulse.c
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include "arm_ipc.h"

int main(int argc, char **argv)
{
    int coid = name_open(ARM_UI_NAME, 0);
    if (coid < 0) { printf("name_open %s: %s\n", ARM_UI_NAME, strerror(errno)); return 1; }
    for (int i = 1; i < argc; ++i) {
        int b = atoi(argv[i]);
        int rc = MsgSendPulse(coid, 15, ARM_PULSE_BUTTON, b);
        printf("button %d: %s\n", b, rc == -1 ? strerror(errno) : "sent");
        usleep(700000);
    }
    name_close(coid);
    return 0;
}
