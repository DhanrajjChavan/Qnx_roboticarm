/*
 * QNX robotic arm controller: MANUAL / LEARN / AUTO (loop playback).
 * Target: QNX Neutrino on Raspberry Pi 4.
 *
 * Build:  qcc -Vgcc_ntoaarch64le -o robot_arm robot_arm.c -lm
 * Run (as root: GPIO mapping + realtime priorities):
 *   ./robot_arm                    commands from stdin
 *   ./robot_arm -d /dev/ser1       commands from a serial port (115200)
 *   ./robot_arm -u 5005            commands from UDP port 5005 (gamepad bridge)
 *   ./robot_arm -u 5005 -f my.bin  also choose the recording file
 *   ./robot_arm -g -b              boot mode: gamepad only, never reads stdin (used by the
 *                                  auto-start block in post_startup.sh)
 *
 * MODES
 *   M  MANUAL : drive the arm by hand.
 *   L  LEARN  : drive by hand exactly like manual, while every movement is
 *               recorded (any previous recording is erased). Press M to finish
 *               and save, or R to finish, save and run it immediately.
 *   R  AUTO   : replay the recording forever in a loop. Each cycle starts by
 *               moving smoothly to the recorded start pose. Space or M stops.
 *   In AUTO, manual movement keys are ignored (Space / M to take over).
 *
 * COMMAND PROTOCOL (one byte per event)
 *   UPPERCASE = key pressed (start moving), lowercase = key released (stop)
 *   O/P base left/right     W/S shoulder up/down    E/Q elbow up/down
 *   Z/C wrist 1 up/down     A/D wrist 2 cw/ccw      X/V gripper open/close
 *   1..9, 0 = speed level 1..10      H = straight pose   G = home pose
 *   M / L / R = mode (uppercase only)
 *   space = stop movement (and leave AUTO)    ? = help + positions
 *   .     = heartbeat (keeps the link watchdog alive)
 *
 * HARDWARE
 *   Servos : PCA9685 on /dev/i2c1, 0x40
 *   Stepper: DIR/STEP on BCM GPIO17/27 (memory-mapped)
 *   Feedback: none. Everything is open loop (commanded angles; the base is counted in steps).
 *
 * RECORDING FORMAT
 *   Joint angles of all 5 axes + base step count, sampled every 20 ms.
 *   Playback interpolates between samples (servos) and tracks the recorded
 *   step count with feed-forward + P correction (stepper), so it does not
 *   drift from loop to loop.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <unistd.h>
#include <signal.h>
#include <time.h>
#include <pthread.h>
#include <sched.h>
#include <termios.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/neutrino.h>
#include <sys/syspage.h>
#include <devctl.h>
#include <hw/i2c.h>
#include <poll.h>
#include <sys/hiddi.h>
#include <sys/hidut.h>
#include <sys/dispatch.h>

#include "tft.h"
#include "arm_shared.h"
#include "arm_ipc.h"

/* ---------------- Hardware ---------------- */
#define I2C_DEV              "/dev/i2c1"
#define PCA9685_ADDR         0x40

#define SERVO_MIN_US         500
#define SERVO_MAX_US         2500
#define SERVO_FREQUENCY_HZ   50

#define SHOULDER_LEFT        0       /* shoulder: two mirrored servos (ch 0 + ch 1) */
#define SHOULDER_RIGHT       1
#define ELBOW                2       /* elbow: one servo */
#define WRIST_1              3
#define WRIST_2              4
#define GRIPPER              5

/* Stepper pins, BCM GPIO numbers (header pins 11 and 13). */
#define DIR_PIN              17
#define STEP_PIN             27
#define BCM2711_GPIO_PHYS    0xFE200000UL

/* 2.8" ILI9341 SPI display on SPI0 (CE0). MOSI=GPIO10, SCLK=GPIO11, CS=GPIO8. */
#define TFT_SPI_DEV          "/dev/io-spi/spi0/dev0"
#define TFT_SPI_HZ           10000000
#define TFT_DC_PIN           25      /* header pin 22 */
#define TFT_RST_PIN          24      /* header pin 18 */
#define TFT_CHIP             TFT_ILI9341   /* or TFT_ST7789 */

/* ---------------- Limits ---------------- */
#define SHOULDER_MIN         10      /* per servo of the mirrored pair (ch 0/1) */
#define SHOULDER_MAX         180
#define ELBOW_MIN            10      /* ch 2 */
#define ELBOW_MAX            180
#define WRIST1_MIN           10
#define WRIST1_MAX           180
#define WRIST2_MIN           10
#define WRIST2_MAX           180
#define GRIPPER_MIN          10
#define GRIPPER_MAX          120

/* ---------------- Straight pose (power-on pose) ---------------- */
#define SHOULDER_HOME        60
#define ELBOW_HOME           90
#define WRIST1_HOME          80
#define WRIST2_HOME          60
#define GRIPPER_START        63

#define SHOULDER_SUM         (SHOULDER_HOME + SHOULDER_HOME)
#define MAXF(a, b)           ((a) > (b) ? (a) : (b))
#define MINF(a, b)           ((a) < (b) ? (a) : (b))
#define SHOULDER_L_MIN       MAXF(SHOULDER_SUM - SHOULDER_MAX, SHOULDER_MIN)
#define SHOULDER_L_MAX       MINF(SHOULDER_SUM - SHOULDER_MIN, SHOULDER_MAX)

/* ---------------- Speed tuning ---------------- */
#define SHOULDER_MAX_DPS     90.0f
#define ELBOW_MAX_DPS        90.0f
#define WRIST1_MAX_DPS       150.0f
#define WRIST2_MAX_DPS       180.0f
#define GRIPPER_MAX_DPS      150.0f
#define BASE_MAX_SPS         400.0f
#define BASE_START_SPS       70.0f
#define BASE_ACCEL_SPS2      800.0f

#define SPEED_LEVEL_MAX      10
#define SPEED_LEVEL_DEFAULT  5
#define ACCEL_TIME_S         0.25f
#define DECEL_TIME_S         0.15f

#define CONTROL_PERIOD_NS    10000000L   /* 100 Hz */
#define WATCHDOG_MS          500
#define TTY_HOLD_MS          600   /* terminal mode: stop this long after the last keystroke */

#define PRIO_STEPPER         50
#define PRIO_CONTROL         40
#define PRIO_CTL             25          /* command task (messages from the screen program) */

/* ---------------- Record / playback ---------------- */
#define SAMPLE_TICKS         2           /* one sample per 2 control ticks = 20 ms */
#define MAX_SAMPLES          30000       /* 10 minutes */
#define LOOP_PAUSE_TICKS     50          /* 0.5 s pause between loop cycles */
#define BASE_TRACK_KP        15.0f       /* steps/s of correction per step of error */
#define RECORD_MAGIC         0x41524D32u /* "ARM2": axis 0 = shoulder pair (ch 0/1), axis 1 = elbow (ch 2) */
#define RECORD_MAGIC_V1      0x41524D31u /* "ARM1": axes 0 and 1 were the other way round; swapped on load */
#define DEFAULT_RECORD_FILE  "arm_record.bin"
#define STATE_FILE           "arm_state.txt"   /* speed level, joint angles, base steps */

/* PCA9685 registers */
#define REG_MODE1            0x00
#define REG_PRESCALE         0xFE
#define REG_LED0_ON_L        0x06
#define MODE1_SLEEP          0x10
#define MODE1_AI             0x20
#define MODE1_RESTART        0x80

/* ---------------- Types / state ---------------- */
enum { AX_SHOULDER, AX_ELBOW, AX_WRIST1, AX_WRIST2, AX_GRIPPER, AXIS_COUNT };
#define BASE_AXIS (-1)

typedef struct {
    const char *name;
    float minAngle, maxAngle, home;
    float maxSpeed;
    float pos, vel;
    int   dir;
    bool  seeking;
    float target;
    float gain;                /* 0..1 share of full speed (analog stick/trigger deflection) */
} Axis;

static Axis axes[AXIS_COUNT] = {
    {"Shoulder", SHOULDER_L_MIN, SHOULDER_L_MAX, SHOULDER_HOME, SHOULDER_MAX_DPS, SHOULDER_HOME, 0, 0, false, 0},
    {"Elbow",    ELBOW_MIN,      ELBOW_MAX,      ELBOW_HOME,    ELBOW_MAX_DPS,    ELBOW_HOME,    0, 0, false, 0},
    {"Wrist 1",  WRIST1_MIN,   WRIST1_MAX,   WRIST1_HOME,   WRIST1_MAX_DPS,   WRIST1_HOME,   0, 0, false, 0},
    {"Wrist 2",  WRIST2_MIN,   WRIST2_MAX,   WRIST2_HOME,   WRIST2_MAX_DPS,   WRIST2_HOME,   0, 0, false, 0},
    {"Gripper",  GRIPPER_MIN,  GRIPPER_MAX,  GRIPPER_START, GRIPPER_MAX_DPS,  GRIPPER_START, 0, 0, false, 0},
};

typedef struct { char key; int axis; int dir; } KeyBinding;
static const KeyBinding KEYS[] = {
    {'O', BASE_AXIS, -1},   {'P', BASE_AXIS, +1},
    {'S', AX_SHOULDER, +1}, {'W', AX_SHOULDER, -1},
    {'Q', AX_ELBOW, +1},    {'E', AX_ELBOW, -1},
    {'Z', AX_WRIST1, -1},   {'C', AX_WRIST1, +1},   /* owner 2026-10-23: a larger angle moves the real wrist down */
    {'A', AX_WRIST2, +1},   {'D', AX_WRIST2, -1},
    {'X', AX_GRIPPER, +1},  {'V', AX_GRIPPER, -1},
};

typedef struct {
    float   pos[AXIS_COUNT];   /* axis angles (elbow = left servo) */
    int32_t base;              /* cumulative stepper steps */
} Sample;                      /* 24 bytes, no padding */

typedef enum { MODE_MANUAL, MODE_LEARN, MODE_AUTO } Mode;
typedef enum { PB_PAUSE, PB_SEEK, PB_PLAY } PbState;

/* Everything below up to `lastRxMs` is protected by g_lock */
static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;
static int      speedLevel = SPEED_LEVEL_DEFAULT;
static int      baseDir = 0;
static float    baseGain = 1.0f;    /* analog deflection for the base, 0..1 */
static float    baseSpeed = 0;      /* steps/s, signed */
static long     baseSteps = 0;      /* net steps since power-up (stepper thread) */
static uint64_t lastRxMs = 0;

static Mode     mode = MODE_MANUAL;
static PbState  pbState = PB_PAUSE;
static int      pbPause = 0;
static uint32_t pbTick = 0;
static Sample   rec[MAX_SAMPLES];
static uint32_t recCount = 0;
static uint32_t recTick = 0;
static bool     saveReq = false;
/* Plain keyboard in a terminal: no key-release events, so any case moves and
 * the watchdog acts as the hold time (key auto-repeat keeps it going). */
static bool     ttyKeys = false;
/* Menu for terminal use: MAIN (Manual/Auto) -> AUTO (Learn/Execute) -> RUN (doing it).
 * MENU_NONE = no menu (serial/UDP/gamepad input keeps the M/L/R commands). */
typedef enum { MENU_NONE, MENU_MAIN, MENU_AUTO, MENU_RUN } Menu;
static Menu     menu = MENU_NONE;
/* Set while handleByte() is processing a byte that came from the gamepad: it already sends
 * uppercase = key down, lowercase = key up, so no case folding. */
static bool     padInput = false;
static const char *recordFile = DEFAULT_RECORD_FILE;
static const char *stateFile  = STATE_FILE;

static volatile sig_atomic_t running = 1;
static int  g_i2c = -1;
static bool pwmReady = false;
static uint16_t lastTicks[16];
static pthread_mutex_t i2c_lock = PTHREAD_MUTEX_INITIALIZER;
static volatile uint32_t *gpio = NULL;

/* ---------------- Time helpers ---------------- */
static uint64_t now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000u + t.tv_nsec / 1000000u;
}

static void ts_add_ns(struct timespec *t, long ns)
{
    t->tv_nsec += ns;
    while (t->tv_nsec >= 1000000000L) { t->tv_nsec -= 1000000000L; t->tv_sec++; }
}

/* ---------------- GPIO ---------------- */
static int gpio_init(void)
{
    void *p = mmap_device_memory(NULL, 0x1000, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                                 0, BCM2711_GPIO_PHYS);
    if (p == MAP_FAILED) return -1;
    gpio = (volatile uint32_t *)p;
    return 0;
}

static void gpio_set_output(int pin)
{
    volatile uint32_t *r = gpio + (pin / 10);
    uint32_t sh = (uint32_t)(pin % 10) * 3;
    *r = (*r & ~(7u << sh)) | (1u << sh);
}

static void gpio_set_alt0(int pin)      /* function ALT0 = 0b100 (SPI0 on GPIO7..11) */
{
    volatile uint32_t *r = gpio + (pin / 10);
    uint32_t sh = (uint32_t)(pin % 10) * 3;
    *r = (*r & ~(7u << sh)) | (4u << sh);
}

static inline void gpio_write(int pin, int v)
{
    if (v) gpio[0x1C / 4] = 1u << pin;
    else   gpio[0x28 / 4] = 1u << pin;
}

/* ---------------- I2C ---------------- */
static int i2c_send(uint8_t slave, const uint8_t *data, size_t len)
{
    uint8_t buf[sizeof(i2c_send_t) + 8];
    i2c_send_t *h = (i2c_send_t *)buf;
    int rc;

    if (len > 8) return EINVAL;
    h->slave.addr = slave;
    h->slave.fmt  = I2C_ADDRFMT_7BIT;
    h->len        = (uint32_t)len;
    h->stop       = 1;
    memcpy(buf + sizeof(*h), data, len);

    pthread_mutex_lock(&i2c_lock);
    rc = devctl(g_i2c, DCMD_I2C_SEND, buf, sizeof(*h) + len, NULL);
    pthread_mutex_unlock(&i2c_lock);
    return rc;
}

/* ---------------- PCA9685 ---------------- */
static int pca_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t d[2] = { reg, val };
    return i2c_send(PCA9685_ADDR, d, 2);
}

static bool pca_init(void)
{
    uint8_t prescale = (uint8_t)((int)(25000000.0 / (4096.0 * SERVO_FREQUENCY_HZ) + 0.5) - 1);

    if (pca_write_reg(REG_MODE1, MODE1_SLEEP))    return false;
    if (pca_write_reg(REG_PRESCALE, prescale))    return false;
    if (pca_write_reg(REG_MODE1, MODE1_AI))       return false;
    usleep(5000);
    return pca_write_reg(REG_MODE1, MODE1_AI | MODE1_RESTART) == 0;
}

static void setServoAngle(uint8_t channel, float angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    float pulseUs = SERVO_MIN_US + angle * (SERVO_MAX_US - SERVO_MIN_US) / 180.0f;
    uint16_t ticks = (uint16_t)(pulseUs * 4096.0f * SERVO_FREQUENCY_HZ / 1000000.0f + 0.5f);
    if (ticks == lastTicks[channel]) return;

    uint8_t d[5] = {
        (uint8_t)(REG_LED0_ON_L + 4 * channel),
        0x00, 0x00,
        (uint8_t)(ticks & 0xFF), (uint8_t)(ticks >> 8)
    };
    if (i2c_send(PCA9685_ADDR, d, 5) == 0) lastTicks[channel] = ticks;
}

static void writeAxis(int id, float a)
{
    switch (id) {
    case AX_SHOULDER:
        setServoAngle(SHOULDER_LEFT, a);
        setServoAngle(SHOULDER_RIGHT, SHOULDER_SUM - a);
        break;
    case AX_ELBOW:    setServoAngle(ELBOW, a); break;
    case AX_WRIST1:  setServoAngle(WRIST_1, a); break;
    case AX_WRIST2:  setServoAngle(WRIST_2, a); break;
    case AX_GRIPPER: setServoAngle(GRIPPER, a); break;
    }
}

/* ---------------- Recording file ---------------- */
typedef struct { uint32_t magic; uint32_t count; uint32_t sampleSize; } RecHeader;

static int rec_save(void)
{
    RecHeader h;
    FILE *f;
    uint32_t n;

    pthread_mutex_lock(&g_lock);
    n = recCount;
    pthread_mutex_unlock(&g_lock);   /* buffer is not written outside LEARN mode */

    h.magic = RECORD_MAGIC; h.count = n; h.sampleSize = sizeof(Sample);
    f = fopen(recordFile, "wb");
    if (!f) return errno;
    if (fwrite(&h, sizeof(h), 1, f) != 1 || fwrite(rec, sizeof(Sample), n, f) != n) {
        int e = errno ? errno : EIO;
        fclose(f);
        return e;
    }
    fclose(f);
    return 0;
}

static int rec_load(void)
{
    RecHeader h;
    FILE *f = fopen(recordFile, "rb");
    if (!f) return errno;
    if (fread(&h, sizeof(h), 1, f) != 1 || (h.magic != RECORD_MAGIC && h.magic != RECORD_MAGIC_V1) ||
        h.sampleSize != sizeof(Sample) || h.count > MAX_SAMPLES ||
        fread(rec, sizeof(Sample), h.count, f) != h.count) {
        fclose(f);
        return EINVAL;
    }
    fclose(f);
    if (h.magic == RECORD_MAGIC_V1)              /* old file: shoulder and elbow columns were swapped */
        for (uint32_t i = 0; i < h.count; ++i) {
            float t = rec[i].pos[AX_SHOULDER]; rec[i].pos[AX_SHOULDER] = rec[i].pos[AX_ELBOW]; rec[i].pos[AX_ELBOW] = t;
        }
    recCount = h.count;
    return 0;
}

/* Drop trailing samples where nothing moved (g_lock held) */
static void finishRecording(void)
{
    while (recCount > 2 && memcmp(&rec[recCount - 1], &rec[recCount - 2], sizeof(Sample)) == 0)
        recCount--;
}

/* ---------------- Saved settings (kept across restarts / power cycles) ----------------
 * Speed level, the five joint angles and the base step count are written to STATE_FILE
 * whenever they have been still for a moment, and restored at start-up. Limits are
 * never stored: they always come from the #defines above (restored angles are clamped). */
typedef struct { int level; int pos10[AXIS_COUNT]; long base; } StateSnap;

static void state_snapshot(StateSnap *s)
{
    memset(s, 0, sizeof(*s));
    pthread_mutex_lock(&g_lock);
    s->level = speedLevel;
    for (int i = 0; i < AXIS_COUNT; ++i) s->pos10[i] = (int)lroundf(axes[i].pos * 10.0f);
    s->base = baseSteps;
    pthread_mutex_unlock(&g_lock);
}

static int state_save(const StateSnap *s)
{
    char tmp[256];
    snprintf(tmp, sizeof(tmp), "%s.tmp", stateFile);
    FILE *f = fopen(tmp, "w");
    if (!f) return errno;
    fprintf(f, "ARMSTATE2 %d %.1f %.1f %.1f %.1f %.1f %ld\n", s->level,
            s->pos10[AX_SHOULDER] / 10.0, s->pos10[AX_ELBOW] / 10.0, s->pos10[AX_WRIST1] / 10.0,
            s->pos10[AX_WRIST2] / 10.0, s->pos10[AX_GRIPPER] / 10.0, s->base);
    if (fflush(f) != 0 || ferror(f)) { int e = errno ? errno : EIO; fclose(f); return e; }
    fsync(fileno(f));
    fclose(f);
    return rename(tmp, stateFile) ? errno : 0;       /* atomic: never a half-written file */
}

static bool state_load(void)
{
    char tag[16];
    int level;
    float p[AXIS_COUNT];
    long base;
    FILE *f = fopen(stateFile, "r");
    if (!f) return false;
    int n = fscanf(f, "%15s %d %f %f %f %f %f %ld", tag, &level, &p[0], &p[1], &p[2], &p[3], &p[4], &base);
    fclose(f);
    if (n != 8 || (strcmp(tag, "ARMSTATE2") && strcmp(tag, "ARMSTATE1"))) return false;
    if (!strcmp(tag, "ARMSTATE1")) { float t = p[0]; p[0] = p[1]; p[1] = t; }   /* old order: elbow pair was 2nd */

    speedLevel = level < 1 ? 1 : level > SPEED_LEVEL_MAX ? SPEED_LEVEL_MAX : level;
    for (int i = 0; i < AXIS_COUNT; ++i) {
        float v = p[i];
        if (v < axes[i].minAngle) v = axes[i].minAngle;
        if (v > axes[i].maxAngle) v = axes[i].maxAngle;
        axes[i].pos = v;
    }
    baseSteps = base;
    return true;
}

static void *persist_thread(void *arg)
{
    StateSnap saved, prev, cur;
    (void)arg;
    state_snapshot(&saved);
    prev = saved;
    while (running) {
        for (int i = 0; i < 5 && running; ++i) usleep(100000);
        state_snapshot(&cur);
        /* save once the values are unchanged for a full interval and differ from the file */
        if (!memcmp(&cur, &prev, sizeof(cur)) && memcmp(&cur, &saved, sizeof(cur)) &&
            state_save(&cur) == 0)
            saved = cur;
        prev = cur;
    }
    return NULL;
}

/* ---------------- Settings that can be changed from the screen (arm_config.txt) ----------------
 * The factory values are the #defines above and are never changed. The live copy can only be NARROWED (limits) or
 * SLOWED DOWN (speeds) from the screen; it is applied at once and written to CONFIG_FILE on Save. */
#define CONFIG_FILE          "arm_config.txt"
#define GRIP_STOP_DEFAULT    40.0f      /* the gripper never closes past this angle (protects the servo) */
#define CLOSE_SPEED_DEFAULT  30.0f      /* deg/s while closing */
#define BACKOFF_DEFAULT      2.0f       /* deg opened again after reaching the grip stop */
#define HOLD_S_DEFAULT       3.0f       /* max seconds of continuous closing */

/* Home pose (owner, 2026-10-23, from a photo of the screen): the X button moves the arm here. It is separate from the
 * straight pose (Y, uses home[]) and from the limits; it is clamped to the live limits when used. */
static const float HOME_POSE_DEFAULT[AXIS_COUNT] = { 110, 10, 180, 95, 120 };
#define HOME_POSE_BASE_DEFAULT 0L

typedef struct {
    float lo[AXIS_COUNT], hi[AXIS_COUNT], home[AXIS_COUNT], dps[AXIS_COUNT];
    float gripStop, closeSpeed, backoff, holdS;
    int   baseOn;
    long  baseLo, baseHi;
    float baseSpeed, stepsDeg;
    float park[AXIS_COUNT];     /* home pose angles */
    long  parkBase;             /* home pose base steps */
} Cfg;

static Cfg cfg, cfgSaved, cfgFactory;
static bool baseSeek = false;   /* base is driving itself to baseTarget (home pose) */
static long baseTarget = 0;
enum { ESM_STOPPED, ESM_MOVING, ESM_SAFE, ESM_ABORTED };   /* e-stop stage (see the Emergency stop section) */
static volatile int estopMove = ESM_STOPPED;
static const char *configFile = CONFIG_FILE;

/* events for the screen, e-stop state, raw pad input and control timing (published in shared memory) */
static volatile uint32_t evSeq;
static volatile int evCode;
static volatile int estopLatched, estopSource;
static volatile uint8_t padRaw[12];
static volatile int padVid, padPid;
static volatile int ctlExecUs, ctlExecMaxUs, ctlLateMaxUs;
static volatile uint32_t ctlMisses, ctlMsgs;

static void ev_post(int code) { evCode = code; evSeq++; }

static void cfg_factory(Cfg *c)
{
    memset(c, 0, sizeof(*c));
    for (int i = 0; i < AXIS_COUNT; ++i) {
        c->lo[i] = axes[i].minAngle; c->hi[i] = axes[i].maxAngle;
        c->home[i] = axes[i].home;   c->dps[i] = axes[i].maxSpeed;
    }
    c->gripStop = GRIP_STOP_DEFAULT; c->closeSpeed = CLOSE_SPEED_DEFAULT;
    c->backoff = BACKOFF_DEFAULT;    c->holdS = HOLD_S_DEFAULT;
    c->baseOn = 0; c->baseLo = -4000; c->baseHi = 4000;
    c->baseSpeed = BASE_MAX_SPS; c->stepsDeg = 0;
    for (int i = 0; i < AXIS_COUNT; ++i) c->park[i] = HOME_POSE_DEFAULT[i];
    c->parkBase = HOME_POSE_BASE_DEFAULT;
}

/* push the live settings into the axes (g_lock held, or before the threads start) */
static void cfg_apply(void)
{
    for (int i = 0; i < AXIS_COUNT; ++i) {
        axes[i].minAngle = cfg.lo[i]; axes[i].maxAngle = cfg.hi[i];
        axes[i].home = cfg.home[i];   axes[i].maxSpeed = cfg.dps[i];
    }
    if (cfg.gripStop > axes[AX_GRIPPER].minAngle) axes[AX_GRIPPER].minAngle = cfg.gripStop;   /* grip stop */
}

/* Check and store one setting (g_lock held). EOK, EINVAL = outside the allowed range,
 * EBUSY = the joint is outside the new range (move it inside first, so nothing jumps). */
static int cfg_set(int param, int j, float v)
{
    const Cfg *F = &cfgFactory;
    if (param >= P_LO && param <= P_SPEED) {
        if (j < 0 || j >= AXIS_COUNT) return EINVAL;
        float pos = axes[j].pos;
        switch (param) {
        case P_LO:
            if (v < F->lo[j] || v > cfg.hi[j] - 5) return EINVAL;
            if (j != AX_GRIPPER && v > pos + 0.5f) return EBUSY;
            cfg.lo[j] = v;
            if (cfg.home[j] < v) cfg.home[j] = v;
            if (j == AX_GRIPPER && cfg.gripStop < v) cfg.gripStop = v;
            break;
        case P_HI:
            if (v > F->hi[j] || v < cfg.lo[j] + 5) return EINVAL;
            if (v < pos - 0.5f) return EBUSY;
            cfg.hi[j] = v;
            if (cfg.home[j] > v) cfg.home[j] = v;
            if (j == AX_GRIPPER && cfg.gripStop > v - 5) cfg.gripStop = v - 5;
            break;
        case P_HOME:
            if (v < cfg.lo[j] || v > cfg.hi[j]) return EINVAL;
            cfg.home[j] = v;
            break;
        case P_SPEED:
            if (v < 5 || v > F->dps[j]) return EINVAL;
            cfg.dps[j] = v;
            if (j == AX_GRIPPER && cfg.closeSpeed > v) cfg.closeSpeed = v;
            break;
        }
    } else switch (param) {
        case P_GRIP_STOP:   if (v < cfg.lo[AX_GRIPPER] || v > cfg.hi[AX_GRIPPER] - 5) return EINVAL; cfg.gripStop = v; break;
        case P_CLOSE_SPEED: if (v < 5 || v > cfg.dps[AX_GRIPPER]) return EINVAL; cfg.closeSpeed = v; break;
        case P_BACKOFF:     if (v < 0 || v > 5) return EINVAL; cfg.backoff = v; break;
        case P_HOLD_S:      if (v < 1 || v > 10) return EINVAL; cfg.holdS = v; break;
        case P_BASE_ON:
            if (v > 0.5f && (baseSteps < cfg.baseLo || baseSteps > cfg.baseHi)) return EBUSY;
            cfg.baseOn = v > 0.5f;
            break;
        case P_BASE_LO:
            if (v < -50000 || v > cfg.baseHi - 200) return EINVAL;
            if (cfg.baseOn && v > baseSteps) return EBUSY;
            cfg.baseLo = lroundf(v);
            break;
        case P_BASE_HI:
            if (v > 50000 || v < cfg.baseLo + 200) return EINVAL;
            if (cfg.baseOn && v < baseSteps) return EBUSY;
            cfg.baseHi = lroundf(v);
            break;
        case P_BASE_SPEED:  if (v < 60 || v > F->baseSpeed) return EINVAL; cfg.baseSpeed = v; break;
        case P_STEPS_DEG:   if (v < 0 || v > 200) return EINVAL; cfg.stepsDeg = v; break;
        default:            return EINVAL;
    }
    cfg_apply();
    return EOK;
}

/* factory values for one motor (0..4 joints, 5 = base); live, not saved (g_lock held) */
static int cfg_reset(int j)
{
    const Cfg *F = &cfgFactory;
    if (j >= 0 && j < AXIS_COUNT) {
        cfg.lo[j] = F->lo[j]; cfg.hi[j] = F->hi[j]; cfg.home[j] = F->home[j]; cfg.dps[j] = F->dps[j];
        cfg.park[j] = F->park[j];
        if (j == AX_GRIPPER) { cfg.gripStop = F->gripStop; cfg.closeSpeed = F->closeSpeed; cfg.backoff = F->backoff; cfg.holdS = F->holdS; }
    } else if (j == AXIS_COUNT) {
        cfg.baseOn = F->baseOn; cfg.baseLo = F->baseLo; cfg.baseHi = F->baseHi;
        cfg.baseSpeed = F->baseSpeed; cfg.stepsDeg = F->stepsDeg;
        cfg.parkBase = F->parkBase;
    } else return EINVAL;
    cfg_apply();
    return EOK;
}

/* atomic write (temp file + rename); never called with g_lock held */
static int cfg_save(const Cfg *c)
{
    char tmp[256];
    snprintf(tmp, sizeof(tmp), "%s.tmp", configFile);
    FILE *f = fopen(tmp, "w");
    if (!f) return errno;
    fprintf(f, "ARMCFG1\n");
    for (int i = 0; i < AXIS_COUNT; ++i)
        fprintf(f, "joint %d %.1f %.1f %.1f %.1f\n", i, c->lo[i], c->hi[i], c->home[i], c->dps[i]);
    fprintf(f, "gripper %.1f %.1f %.1f %.1f\n", c->gripStop, c->closeSpeed, c->backoff, c->holdS);
    fprintf(f, "base %d %ld %ld %.1f %.2f\n", c->baseOn, c->baseLo, c->baseHi, c->baseSpeed, c->stepsDeg);
    fprintf(f, "homepose %.1f %.1f %.1f %.1f %.1f %ld\n", c->park[0], c->park[1], c->park[2], c->park[3], c->park[4], c->parkBase);
    if (fflush(f) != 0 || ferror(f)) { int e = errno ? errno : EIO; fclose(f); return e; }
    fsync(fileno(f));
    fclose(f);
    return rename(tmp, configFile) ? errno : 0;
}

/* read arm_config.txt; everything is clamped so it is never wider or faster than the factory values */
static void cfg_load(void)
{
    FILE *f = fopen(configFile, "r");
    if (!f) return;
    char line[160];
    Cfg c = cfg;
    int ok = 0;
    while (fgets(line, sizeof(line), f)) {
        int j, on;
        float a, b, h, d;
        long l1, l2;
        if (!strncmp(line, "ARMCFG1", 7)) ok = 1;
        else if (sscanf(line, "joint %d %f %f %f %f", &j, &a, &b, &h, &d) == 5 && j >= 0 && j < AXIS_COUNT) {
            c.lo[j] = a; c.hi[j] = b; c.home[j] = h; c.dps[j] = d;
        } else if (sscanf(line, "gripper %f %f %f %f", &a, &b, &h, &d) == 4) {
            c.gripStop = a; c.closeSpeed = b; c.backoff = h; c.holdS = d;
        } else if (sscanf(line, "base %d %ld %ld %f %f", &on, &l1, &l2, &a, &b) == 5) {
            c.baseOn = on; c.baseLo = l1; c.baseHi = l2; c.baseSpeed = a; c.stepsDeg = b;
        } else {
            float p[AXIS_COUNT];
            long pb;
            if (sscanf(line, "homepose %f %f %f %f %f %ld", &p[0], &p[1], &p[2], &p[3], &p[4], &pb) == 6) {
                for (int i = 0; i < AXIS_COUNT; ++i) c.park[i] = p[i];
                c.parkBase = pb;
            }
        }
    }
    fclose(f);
    if (!ok) return;
    const Cfg *F = &cfgFactory;
    for (int i = 0; i < AXIS_COUNT; ++i) {
        if (c.lo[i] < F->lo[i]) c.lo[i] = F->lo[i];
        if (c.hi[i] > F->hi[i]) c.hi[i] = F->hi[i];
        if (c.hi[i] < c.lo[i] + 5) { c.lo[i] = F->lo[i]; c.hi[i] = F->hi[i]; }
        if (c.home[i] < c.lo[i] || c.home[i] > c.hi[i]) c.home[i] = fminf(fmaxf(F->home[i], c.lo[i]), c.hi[i]);
        if (c.dps[i] < 5 || c.dps[i] > F->dps[i]) c.dps[i] = F->dps[i];
        if (c.park[i] < F->lo[i] || c.park[i] > F->hi[i]) c.park[i] = F->park[i];
    }
    if (c.parkBase < -50000 || c.parkBase > 50000) c.parkBase = F->parkBase;
    if (c.gripStop < c.lo[AX_GRIPPER] || c.gripStop > c.hi[AX_GRIPPER] - 5)
        c.gripStop = fmaxf(c.lo[AX_GRIPPER], fminf(GRIP_STOP_DEFAULT, c.hi[AX_GRIPPER] - 5));
    if (c.closeSpeed < 5 || c.closeSpeed > c.dps[AX_GRIPPER]) c.closeSpeed = fminf(CLOSE_SPEED_DEFAULT, c.dps[AX_GRIPPER]);
    if (c.backoff < 0 || c.backoff > 5) c.backoff = BACKOFF_DEFAULT;
    if (c.holdS < 1 || c.holdS > 10) c.holdS = HOLD_S_DEFAULT;
    if (c.baseHi < c.baseLo + 200) { c.baseLo = -4000; c.baseHi = 4000; c.baseOn = 0; }
    if (c.baseSpeed < 60 || c.baseSpeed > F->baseSpeed) c.baseSpeed = F->baseSpeed;
    if (c.stepsDeg < 0 || c.stepsDeg > 200) c.stepsDeg = 0;
    cfg = c;
    printf("Settings loaded from %s\n", configFile);
}

static void cfg_init(void)
{
    cfg_factory(&cfgFactory);
    cfg = cfgFactory;
    cfg_load();
    cfgSaved = cfg;
    cfg_apply();
}

/* ---------------- Motion ---------------- */
/* Ramp base step rate toward `want` (steps/s, signed), with start dead-zone. */
static void rampBase(float want, float dt)
{
    float dv = BASE_ACCEL_SPS2 * dt;
    if (baseSpeed < want)      baseSpeed = fminf(baseSpeed + dv, want);
    else if (baseSpeed > want) baseSpeed = fmaxf(baseSpeed - dv, want);

    if (want > 0 && baseSpeed >= 0 && baseSpeed < BASE_START_SPS)
        baseSpeed = fminf(BASE_START_SPS, want);
    else if (want < 0 && baseSpeed <= 0 && baseSpeed > -BASE_START_SPS)
        baseSpeed = fmaxf(-BASE_START_SPS, want);
    else if (want == 0 && fabsf(baseSpeed) < BASE_START_SPS)
        baseSpeed = 0;
}

static bool updateAxis(Axis *a, float dt, float scale)
{
    const float vMax  = a->maxSpeed * scale * a->gain;
    const float accel = a->maxSpeed / ACCEL_TIME_S;
    const float decel = a->maxSpeed / DECEL_TIME_S;

    float lo = a->minAngle, hi = a->maxAngle;
    int dir = a->dir;
    if (a->seeking) {
        float err = a->target - a->pos;
        if (fabsf(err) < 0.2f) {
            a->pos = a->target; a->vel = 0; a->seeking = false;
            return true;
        }
        dir = err > 0 ? 1 : -1;
        if (dir > 0) hi = a->target; else lo = a->target;
    }

    float want = dir * vMax;
    if (want > 0)      want = fminf(want, sqrtf(2.0f * decel * fmaxf(hi - a->pos, 0.0f)));
    else if (want < 0) want = -fminf(-want, sqrtf(2.0f * decel * fmaxf(a->pos - lo, 0.0f)));

    bool braking = fabsf(want) < fabsf(a->vel) || want * a->vel < 0;
    float dv = (braking ? decel : accel) * dt;
    if (a->vel < want)      a->vel = fminf(a->vel + dv, want);
    else if (a->vel > want) a->vel = fmaxf(a->vel - dv, want);
    if (a->vel == 0) return false;

    a->pos += a->vel * dt;
    if (a->pos >= a->maxAngle) {
        a->pos = a->maxAngle;
        if (a->vel > 0) a->vel = 0;
    } else if (a->pos <= a->minAngle) {
        a->pos = a->minAngle;
        if (a->vel < 0) a->vel = 0;
    }
    if (a->seeking && ((dir > 0 && a->pos >= a->target) ||
                       (dir < 0 && a->pos <= a->target))) {
        a->pos = a->target; a->vel = 0; a->seeking = false;
    }
    return true;
}

/* One AUTO-mode control tick (g_lock held). Fills pos[]/moved[]. */
static void autoControl(float dt, float scale, float pos[], bool moved[])
{
    float want = 0;
    for (int i = 0; i < AXIS_COUNT; ++i) moved[i] = false;

    switch (pbState) {
    case PB_PAUSE:
        if (--pbPause <= 0) {
            for (int i = 0; i < AXIS_COUNT; ++i) {
                axes[i].target = rec[0].pos[i];
                axes[i].seeking = true;
            }
            pbState = PB_SEEK;
        }
        break;

    case PB_SEEK: {                         /* move smoothly to the recorded start pose */
        bool allDone = true;
        for (int i = 0; i < AXIS_COUNT; ++i) {
            moved[i] = updateAxis(&axes[i], dt, scale);
            if (axes[i].seeking) allDone = false;
        }
        float err = (float)rec[0].base - (float)baseSteps;
        float mag = fabsf(err);
        if (mag >= 1.0f) {
            float v = sqrtf(2.0f * 0.8f * BASE_ACCEL_SPS2 * mag);   /* brake in time */
            float vmax = cfg.baseSpeed * scale;
            if (v > vmax) v = vmax;
            want = err > 0 ? v : -v;
        }
        if (allDone && mag < 1.0f && baseSpeed == 0) { pbState = PB_PLAY; pbTick = 0; }
        break;
    }

    case PB_PLAY: {
        uint32_t k = pbTick / SAMPLE_TICKS;
        if (k + 1 >= recCount) {            /* end of recording: loop */
            pbState = PB_PAUSE;
            pbPause = LOOP_PAUSE_TICKS;
            break;
        }
        float f = (float)(pbTick % SAMPLE_TICKS) / SAMPLE_TICKS;
        for (int i = 0; i < AXIS_COUNT; ++i) {
            axes[i].pos = rec[k].pos[i] + f * (rec[k + 1].pos[i] - rec[k].pos[i]);
            if (axes[i].pos < axes[i].minAngle) axes[i].pos = axes[i].minAngle;   /* playback obeys the live limits */
            if (axes[i].pos > axes[i].maxAngle) axes[i].pos = axes[i].maxAngle;   /* and the gripper's grip stop */
            axes[i].vel = 0;
            axes[i].seeking = false;
            moved[i] = true;
        }
        float tgt = (float)rec[k].base + f * (float)(rec[k + 1].base - rec[k].base);
        float ff  = (float)(rec[k + 1].base - rec[k].base) / (SAMPLE_TICKS * dt);
        float err = tgt - (float)baseSteps;
        if (fabsf(err) >= 1.0f || fabsf(ff) >= 1.0f) {
            want = ff + BASE_TRACK_KP * err;
            if (want >  cfg.baseSpeed) want =  cfg.baseSpeed;
            if (want < -cfg.baseSpeed) want = -cfg.baseSpeed;
        }
        pbTick++;
        break;
    }
    }

    if (cfg.baseOn && ((want < 0 && baseSteps <= cfg.baseLo) || (want > 0 && baseSteps >= cfg.baseHi))) want = 0;
    rampBase(want, dt);
    for (int i = 0; i < AXIS_COUNT; ++i) pos[i] = axes[i].pos;
}

/* ---------------- Commands (g_lock held) ---------------- */
static void cancelSeek(void)
{
    for (int i = 0; i < AXIS_COUNT; ++i) axes[i].seeking = false;
}

static void stopAll(void)
{
    baseDir = 0;
    baseSeek = false;
    for (int i = 0; i < AXIS_COUNT; ++i) { axes[i].dir = 0; axes[i].seeking = false; }
}

static bool anyKeyHeld(void)
{
    if (baseDir != 0) return true;
    for (int i = 0; i < AXIS_COUNT; ++i) if (axes[i].dir != 0) return true;
    return false;
}

static void goHome(void)
{
    stopAll();
    for (int i = 0; i < AXIS_COUNT; ++i) {
        if (i == AX_GRIPPER) continue;      /* do not drop a held object */
        axes[i].target = axes[i].home;
        axes[i].seeking = true;
    }
}

/* X button: smooth move to the owner's home pose (joints + base, inside the live limits). The gripper is left as it is,
 * like the straight pose, so a held object is never dropped. */
static void goHomePose(void)
{
    stopAll();
    for (int i = 0; i < AXIS_COUNT; ++i) {
        if (i == AX_GRIPPER) continue;
        float t = cfg.park[i];
        if (t < axes[i].minAngle) t = axes[i].minAngle;
        if (t > axes[i].maxAngle) t = axes[i].maxAngle;
        axes[i].target = t;
        axes[i].seeking = true;
    }
    baseTarget = cfg.parkBase;
    if (cfg.baseOn) {
        if (baseTarget < cfg.baseLo) baseTarget = cfg.baseLo;
        if (baseTarget > cfg.baseHi) baseTarget = cfg.baseHi;
    }
    baseSeek = true;
}

typedef enum {
    ACT_NONE, ACT_HELP, ACT_SPEED, ACT_HOME, ACT_UNKNOWN,
    ACT_MANUAL, ACT_LEARN, ACT_AUTO, ACT_NO_REC, ACT_MENU, ACT_HOMEPOSE
} Action;

static Action handleByte(char c)
{
    if (estopLatched) return ACT_NONE;                 /* e-stop: nothing until START + BACK reset it */
    if (ttyKeys && !padInput) c = (char)toupper((unsigned char)c);
    if (c == '.' || c == '\r' || c == '\n' || c == '\t') return ACT_NONE;

    if (menu == MENU_MAIN) {
        if (c == '1') { menu = MENU_RUN; c = 'M'; }                    /* Manual */
        else if (c == '2') { menu = MENU_AUTO; return ACT_MENU; }
        else return ACT_MENU;
    } else if (menu == MENU_AUTO) {
        if (c == '1') { menu = MENU_RUN; c = 'L'; }                    /* Learn */
        else if (c == '2') {                                           /* Execute */
            if (recCount < 2) return ACT_NO_REC;
            menu = MENU_RUN; c = 'R';
        }
        else if (c == 'B') { menu = MENU_MAIN; return ACT_MENU; }
        else return ACT_MENU;
    } else if (menu == MENU_RUN) {
        if (c == 'B') {                                                /* back */
            bool wasManual = (mode == MODE_MANUAL);
            if (mode == MODE_LEARN) { finishRecording(); saveReq = true; }
            stopAll();
            mode = MODE_MANUAL;
            menu = wasManual ? MENU_MAIN : MENU_AUTO;
            return ACT_MENU;
        }
        if (c == 'M' || c == 'L' || c == 'R') return ACT_NONE;
    }

    if (c == ' ') {
        stopAll();
        if (mode == MODE_AUTO) {
            mode = MODE_MANUAL;
            if (menu == MENU_RUN) { menu = MENU_AUTO; return ACT_MENU; }
            return ACT_MANUAL;
        }
        return ACT_NONE;
    }
    if (c == '?') return ACT_HELP;
    if (c == '+' || c == '-') {                       /* speed up / down one level */
        speedLevel += (c == '+') ? 1 : -1;
        if (speedLevel < 1) speedLevel = 1;
        if (speedLevel > SPEED_LEVEL_MAX) speedLevel = SPEED_LEVEL_MAX;
        return ACT_SPEED;
    }
    if (c >= '0' && c <= '9') {
        speedLevel = (c == '0') ? 10 : (c - '0');
        return ACT_SPEED;
    }

    /* Mode commands: uppercase only, lowercase (key release) is ignored */
    if (c == 'M') {
        if (mode == MODE_LEARN) { finishRecording(); saveReq = true; }
        mode = MODE_MANUAL;
        stopAll();
        return ACT_MANUAL;
    }
    if (c == 'L') {
        mode = MODE_LEARN;
        stopAll();
        recCount = 0;
        recTick = 0;
        return ACT_LEARN;
    }
    if (c == 'R') {
        if (mode == MODE_LEARN) { finishRecording(); saveReq = true; }
        stopAll();
        if (recCount < 2) { mode = MODE_MANUAL; return ACT_NO_REC; }
        mode = MODE_AUTO;
        baseGain = 1.0f;
        for (int i = 0; i < AXIS_COUNT; ++i) {
            axes[i].gain = 1.0f;
            axes[i].target = rec[0].pos[i];
            axes[i].seeking = true;
        }
        pbState = PB_SEEK;
        pbTick = 0;
        return ACT_AUTO;
    }
    if (c == 'm' || c == 'l' || c == 'r') return ACT_NONE;

    if (mode == MODE_AUTO) return ACT_NONE;   /* manual movement locked during playback */

    if (c == 'H') { goHome(); return ACT_HOME; }
    if (c == 'h') return ACT_NONE;
    if (c == 'G') { goHomePose(); return ACT_HOMEPOSE; }
    if (c == 'g') return ACT_NONE;

    bool pressed = isupper((unsigned char)c);
    char key = (char)toupper((unsigned char)c);
    for (size_t i = 0; i < sizeof(KEYS) / sizeof(KEYS[0]); ++i) {
        const KeyBinding *k = &KEYS[i];
        if (k->key != key) continue;
        int *dir = (k->axis == BASE_AXIS) ? &baseDir : &axes[k->axis].dir;
        if (pressed) {
            cancelSeek();
            *dir = k->dir;
            if (!padInput) {                       /* keys/serial/UDP move at full speed */
                if (k->axis == BASE_AXIS) baseGain = 1.0f; else axes[k->axis].gain = 1.0f;
            }
        } else if (*dir == k->dir) {
            *dir = 0;
        }
        return ACT_NONE;
    }
    return ACT_UNKNOWN;
}

/* ---------------- Status output ---------------- */
static void printMenu(Menu m)
{
    puts("");
    if (m == MENU_MAIN) {
        puts("=== SELECT MODE ===");
        puts("  1 = Manual   (drive the arm with keys)");
        puts("  2 = Auto     (learn a path / execute it in a loop)");
    } else if (m == MENU_AUTO) {
        puts("=== AUTO ===");
        puts("  1 = Learn    (move the arm with keys; the path is recorded)");
        puts("  2 = Execute  (repeat the saved path in a loop)");
        puts("  B = Back");
    }
    fflush(stdout);
}

static void printHelp(void)
{
    if (ttyKeys) {
        puts("Tap or hold a key to move it.  B = finish/back to menu   Space = stop");
    } else {
        puts("MODES:  M = Manual   L = Learn (record)   R = Run recording in a loop");
        puts("Hold a key to move, release to stop.");
    }
    puts("O/P = Base left/right     W/S = Shoulder up/down");
    puts("E/Q = Elbow up/down       Z/C = Wrist 1 up/down");
    puts("A/D = Wrist 2 cw/ccw      X/V = Gripper open/close");
    puts("1-9,0 = Speed level 1-10  H = Straight pose  G = Home pose");
    puts("Space = Stop (and leave Run)   ? = Help + positions");
}

static const char *modeName(Mode m)
{
    return m == MODE_MANUAL ? "MANUAL" : m == MODE_LEARN ? "LEARN" : "AUTO";
}

static void showPositions(void)
{
    float pos[AXIS_COUNT];
    int level;
    long steps;
    Mode m;
    uint32_t n;

    pthread_mutex_lock(&g_lock);
    for (int i = 0; i < AXIS_COUNT; ++i) pos[i] = axes[i].pos;
    level = speedLevel;
    steps = baseSteps;
    m = mode;
    n = recCount;
    pthread_mutex_unlock(&g_lock);

    printf("\n------ CURRENT POSITION ------\n");
    printf("Mode        : %s (%u samples recorded)\n", modeName(m), (unsigned)n);
    printf("Shoulder L  : %ld\n", lroundf(pos[AX_SHOULDER]));
    printf("Shoulder R  : %ld\n", lroundf(SHOULDER_SUM - pos[AX_SHOULDER]));
    printf("Elbow       : %ld\n", lroundf(pos[AX_ELBOW]));
    printf("Wrist 1     : %ld\n", lroundf(pos[AX_WRIST1]));
    printf("Wrist 2     : %ld\n", lroundf(pos[AX_WRIST2]));
    printf("Gripper     : %ld\n", lroundf(pos[AX_GRIPPER]));
    printf("Speed level : %d / %d\n", level, SPEED_LEVEL_MAX);
    printf("Base steps  : %ld (open loop, no feedback)\n", steps);
    puts("------------------------------");
    fflush(stdout);
}

static void doSaveIfRequested(void)
{
    bool want;
    uint32_t n;
    pthread_mutex_lock(&g_lock);
    want = saveReq;
    saveReq = false;
    n = recCount;
    pthread_mutex_unlock(&g_lock);
    if (!want) return;

    int rc = rec_save();
    if (rc) printf("Could not save recording to %s: %s\n", recordFile, strerror(rc));
    else    printf("Saved %u samples (%.1f s) to %s\n", (unsigned)n,
                   n * SAMPLE_TICKS * CONTROL_PERIOD_NS / 1e9, recordFile);
}

/* ---------------- Threads ---------------- */
static void *stepper_thread(void *arg)
{
    (void)arg;
    struct timespec next;
    int pinDir = 0;

    clock_gettime(CLOCK_MONOTONIC, &next);
    while (running) {
        pthread_mutex_lock(&g_lock);
        float spd = baseSpeed;
        pthread_mutex_unlock(&g_lock);

        if (spd == 0) {
            clock_gettime(CLOCK_MONOTONIC, &next);
            ts_add_ns(&next, 1000000L);
            clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
            continue;
        }

        int wantDir = spd < 0 ? -1 : 1;
        if (wantDir != pinDir) {
            gpio_write(DIR_PIN, wantDir < 0 ? 0 : 1);   /* LOW = left */
            pinDir = wantDir;
            nanospin_ns(5000);
        }
        gpio_write(STEP_PIN, 1);
        nanospin_ns(10000);
        gpio_write(STEP_PIN, 0);

        pthread_mutex_lock(&g_lock);
        baseSteps += pinDir;
        pthread_mutex_unlock(&g_lock);

        ts_add_ns(&next, (long)(1e9f / fabsf(spd)));
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }
    gpio_write(STEP_PIN, 0);
    return NULL;
}

/* ---------------- Live state for the screen program (QNX shared memory) ---------------- */
static arm_shared_t *shm;
static volatile int padCount;           /* supported pads attached (set by the HID callbacks) */
static volatile int uiMode;             /* 1 = the on-screen menu has the pad; the arm does not move */

static void shm_init(void)
{
    int fd = shm_open(ARM_SHM_NAME, O_RDWR | O_CREAT, 0644);
    if (fd < 0) { perror("shm_open " ARM_SHM_NAME); return; }
    if (ftruncate(fd, sizeof(arm_shared_t)) != 0) { perror("ftruncate shm"); close(fd); return; }
    void *p = mmap(NULL, sizeof(arm_shared_t), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    if (p == MAP_FAILED) { perror("mmap shm"); return; }
    shm = p;
    memset(shm, 0, sizeof(*shm));
    shm->magic = ARM_SHM_MAGIC;
    shm->version = ARM_SHM_VERSION;
    for (int i = 0; i < AXIS_COUNT && i < ARM_SHM_AXES; ++i) {
        shm->fac_lo[i] = cfgFactory.lo[i];
        shm->fac_hi[i] = cfgFactory.hi[i];
        shm->fac_home[i] = cfgFactory.home[i];
        shm->fac_dps[i] = cfgFactory.dps[i];
    }
    shm->base_fac_speed = cfgFactory.baseSpeed;
    shm->base_accel = (int32_t)BASE_ACCEL_SPS2;
}

/* called by the control task after it released g_lock; never blocks */
static void shm_publish(const float pos[], Mode m, int level, long steps, uint32_t samples, uint32_t playIdx)
{
    if (!shm) return;
    __atomic_store_n(&shm->seq, shm->seq + 1, __ATOMIC_RELEASE);        /* odd: writing */
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    shm->mode = m == MODE_LEARN ? 1 : m == MODE_AUTO ? 2 : 0;
    shm->speed = level;
    for (int i = 0; i < AXIS_COUNT && i < ARM_SHM_AXES; ++i) shm->pos[i] = pos[i];
    shm->base_steps = (int32_t)steps;
    shm->rec_count = (int32_t)samples;
    shm->play_index = (int32_t)playIdx;
    shm->pad_connected = padCount;
    shm->pad_vid = padVid;
    shm->pad_pid = padPid;
    for (int i = 0; i < 12; ++i) shm->pad_raw[i] = padRaw[i];
    shm->pwm_ready = pwmReady;
    shm->ui_mode = uiMode;
    for (int i = 0; i < AXIS_COUNT && i < ARM_SHM_AXES; ++i) {
        shm->lo[i] = cfg.lo[i]; shm->hi[i] = cfg.hi[i]; shm->home[i] = cfg.home[i]; shm->maxdps[i] = cfg.dps[i];
    }
    shm->grip_stop = cfg.gripStop; shm->close_speed = cfg.closeSpeed; shm->backoff = cfg.backoff; shm->hold_s = cfg.holdS;
    shm->base_on = cfg.baseOn; shm->base_lo = (int32_t)cfg.baseLo; shm->base_hi = (int32_t)cfg.baseHi;
    shm->base_speed = cfg.baseSpeed; shm->steps_deg = cfg.stepsDeg;
    shm->cfg_dirty = memcmp(&cfg, &cfgSaved, sizeof(Cfg)) != 0;
    shm->estop = estopLatched;
    shm->estop_source = estopSource;
    shm->estop_pin = gpio ? (int32_t)((gpio[0x34 / 4] >> 22) & 1u) : 0;
    shm->estop_stage = estopMove;
    shm->event_code = evCode;
    shm->event_seq = evSeq;
    shm->ctl_exec_us = ctlExecUs;
    shm->ctl_exec_max_us = ctlExecMaxUs;
    shm->ctl_late_max_us = ctlLateMaxUs;
    shm->ctl_misses = ctlMisses;
    shm->ctl_msgs = ctlMsgs;
    shm->heartbeat++;
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    __atomic_store_n(&shm->seq, shm->seq + 1, __ATOMIC_RELEASE);        /* even: done */
}

/* Base speed while it drives itself to baseTarget (home pose), g_lock held. Returns `want` unchanged when not seeking;
 * a stick command (want != 0) or arriving ends the seek; the soft limits stop it. */
static float base_seek_want(float want, float scale)
{
    if (!baseSeek) return want;
    float err = (float)(baseTarget - baseSteps), mag = fabsf(err);
    if (want != 0 || (mag < 1.0f && baseSpeed == 0)) { baseSeek = false; return want; }
    if (mag >= 1.0f) {
        float v = sqrtf(2.0f * 0.8f * BASE_ACCEL_SPS2 * mag), vmax = cfg.baseSpeed * scale;   /* brake in time */
        if (v > vmax) v = vmax;
        want = err > 0 ? v : -v;
    }
    if (cfg.baseOn && ((want < 0 && baseSteps <= cfg.baseLo) || (want > 0 && baseSteps >= cfg.baseHi))) {
        want = 0;
        baseSeek = false;
    }
    return want;
}

/* ---------------- Emergency stop (GPIO22 button, highest-priority task) ----------------
 * Normally-open button between GPIO22 (header pin 15) and 3.3 V, internal pull-down: pressed = HIGH.
 * Latches: stage 1 stops everything at once; stage 2 (owner 2026-10-23) moves the arm slowly to the home pose (the X
 * button pose, gripper unchanged) and holds it there. A second press during the move freezes the arm where it is.
 * Stays latched until START + BACK are held for 2 s with the button released; the reset never moves the arm. */
#define ESTOP_PIN            22
#define ESTOP_DEBOUNCE_MS    20
#define PRIO_ESTOP           60
#define ESTOP_MOVE_SCALE     0.2f       /* safe move speed = speed level 2 of 10 */

static int estop_pin_high(void) { return gpio ? (int)((gpio[0x34 / 4] >> ESTOP_PIN) & 1u) : 0; }

static void estop_trigger(int source)
{
    int first = 0, abort = 0;
    pthread_mutex_lock(&g_lock);
    if (!estopLatched) {
        first = 1;
        estopLatched = 1;
        estopSource = source;
        if (mode == MODE_LEARN) { finishRecording(); saveReq = true; }
        mode = MODE_MANUAL;
        baseSpeed = 0;
        for (int i = 0; i < AXIS_COUNT; ++i) axes[i].vel = 0;   /* stage 1: stop now */
        goHomePose();                                          /* stage 2 targets, run slowly by the control task */
        estopMove = ESM_MOVING;
        ev_post(EV_ESTOP);
    } else if (estopMove == ESM_MOVING) {                      /* second press: freeze where it is */
        abort = 1;
        stopAll();
        baseSpeed = 0;
        for (int i = 0; i < AXIS_COUNT; ++i) axes[i].vel = 0;
        estopMove = ESM_ABORTED;
        ev_post(EV_ESTOP);
    }
    pthread_mutex_unlock(&g_lock);
    uiMode = 0;
    if (first) printf("E-STOP latched (%s): moving slowly to the home pose. Hold START + BACK for 2 s to reset.\n",
                      source == 1 ? "button" : "test from the screen");
    if (abort) puts("E-STOP pressed again: home-pose move cancelled, arm frozen");
}

static void estop_reset(void)
{
    pthread_mutex_lock(&g_lock);
    stopAll();
    baseSpeed = 0;
    for (int i = 0; i < AXIS_COUNT; ++i) axes[i].vel = 0;
    estopMove = ESM_STOPPED;
    estopLatched = 0;
    pthread_mutex_unlock(&g_lock);
    ev_post(EV_ESTOP_RESET);
    puts("E-STOP reset (the arm did not move)");
}

static void *estop_thread(void *arg)
{
    (void)arg;
    struct timespec next;
    int high = 0;
    clock_gettime(CLOCK_MONOTONIC, &next);
    while (running) {
        ts_add_ns(&next, 1000000L);                      /* 1 kHz poll */
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        high = estop_pin_high() ? high + 1 : 0;
        if (high == ESTOP_DEBOUNCE_MS) estop_trigger(1);   /* once per press: first latches, second cancels the move */
    }
    return NULL;
}

/* Gripper protection (g_lock held): close slowly, stop at the grip stop and back off, limit the closing time.
 * There is no gripper feedback, so the commanded angle must never be driven past the object. */
static void gripper_protect(float scale)
{
    static uint64_t closingSince;
    Axis *g = &axes[AX_GRIPPER];
    if (g->dir >= 0) { closingSince = 0; return; }
    uint64_t now = now_ms();
    if (!closingSince) closingSince = now;
    float full = g->maxSpeed * scale;
    if (full > 0 && g->gain * full > cfg.closeSpeed) g->gain = cfg.closeSpeed / full;
    if (g->pos <= g->minAngle + 0.05f) {
        g->dir = 0;
        g->target = fminf(g->pos + cfg.backoff, g->maxAngle);
        g->seeking = cfg.backoff > 0;
        ev_post(EV_GRIP_STOP);
    } else if ((float)(now - closingSince) > cfg.holdS * 1000.0f) {
        g->dir = 0;
        ev_post(EV_GRIP_TIMEOUT);
    }
}

static void *control_thread(void *arg)
{
    (void)arg;
    struct timespec next;
    bool wasMoving = false;
    const float dt = CONTROL_PERIOD_NS * 1e-9f;

    clock_gettime(CLOCK_MONOTONIC, &next);
    while (running) {
        ts_add_ns(&next, CONTROL_PERIOD_NS);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        struct timespec woke;
        clock_gettime(CLOCK_MONOTONIC, &woke);
        long lateUs = ((long)(woke.tv_sec - next.tv_sec) * 1000000000L + (woke.tv_nsec - next.tv_nsec)) / 1000;
        uint64_t c0 = ClockCycles();

        float pos[AXIS_COUNT];
        bool  moved[AXIS_COUNT];
        bool  moving = false, watchdogFired = false, recFull = false, doShow;
        Mode  m;

        pthread_mutex_lock(&g_lock);
        float scale = (float)speedLevel / SPEED_LEVEL_MAX;

        if (estopLatched && estopMove == ESM_MOVING) {   /* e-stop stage 2: slow move to the home pose */
            mode = MODE_MANUAL;
            baseDir = 0;
            for (int i = 0; i < AXIS_COUNT; ++i) { axes[i].dir = 0; axes[i].gain = 1.0f; }
            rampBase(base_seek_want(0, ESTOP_MOVE_SCALE), dt);
            bool busy = baseSeek || baseSpeed != 0;
            for (int i = 0; i < AXIS_COUNT; ++i) {
                moved[i] = updateAxis(&axes[i], dt, ESTOP_MOVE_SCALE);
                pos[i] = axes[i].pos;
                if (moved[i]) moving = true;
                if (axes[i].seeking) busy = true;
            }
            if (!busy) { estopMove = ESM_SAFE; ev_post(EV_ESTOP_SAFE); }
        } else if (estopLatched) {                       /* e-stop: frozen (stopped, safe pose reached, or cancelled) */
            stopAll();
            mode = MODE_MANUAL;
            baseSpeed = 0;
            for (int i = 0; i < AXIS_COUNT; ++i) { axes[i].vel = 0; moved[i] = false; pos[i] = axes[i].pos; }
        } else if (mode == MODE_AUTO) {
            autoControl(dt, scale, pos, moved);
            moving = true;
        } else {
            if (anyKeyHeld() && now_ms() - lastRxMs > (ttyKeys ? TTY_HOLD_MS : WATCHDOG_MS)) {
                stopAll();
                watchdogFired = true;
            }
            if (cfg.baseOn && ((baseDir < 0 && baseSteps <= cfg.baseLo) || (baseDir > 0 && baseSteps >= cfg.baseHi))) {
                baseDir = 0;                             /* base soft limit */
                ev_post(EV_BASE_LIMIT);
            }
            rampBase(base_seek_want(baseDir * cfg.baseSpeed * scale * baseGain, scale), dt);
            gripper_protect(scale);
            moving = baseSpeed != 0;
            for (int i = 0; i < AXIS_COUNT; ++i) {
                moved[i] = updateAxis(&axes[i], dt, scale);
                pos[i] = axes[i].pos;
                if (moved[i]) moving = true;
            }

            if (mode == MODE_LEARN) {
                if (recTick % SAMPLE_TICKS == 0) {
                    if (recCount >= MAX_SAMPLES) {
                        finishRecording();
                        mode = MODE_MANUAL;
                        if (menu == MENU_RUN) menu = MENU_AUTO;
                        stopAll();
                        saveReq = true;
                        recFull = true;
                    } else {
                        Sample *s = &rec[recCount++];
                        for (int i = 0; i < AXIS_COUNT; ++i) s->pos[i] = axes[i].pos;
                        s->base = (int32_t)baseSteps;
                    }
                }
                recTick++;
            }
        }
        m = mode;
        int pubLevel = speedLevel;
        long pubSteps = baseSteps;
        uint32_t pubSamples = recCount, pubPlay = pbTick / SAMPLE_TICKS;
        pthread_mutex_unlock(&g_lock);

        shm_publish(pos, m, pubLevel, pubSteps, pubSamples, pubPlay);
        if (watchdogFired) puts("No key signal - stopped");
        if (recFull) puts("Recording buffer full - learning stopped");

        /* I2C writes outside g_lock so the stepper thread is never blocked */
        if (pwmReady)
            for (int i = 0; i < AXIS_COUNT; ++i)
                if (moved[i]) writeAxis(i, pos[i]);

        if (recFull) doSaveIfRequested();

        /* Only report in MANUAL: printing during learn/auto would just be noise */
        doShow = wasMoving && !moving && m == MODE_MANUAL;
        if (doShow) showPositions();
        wasMoving = moving;

        /* RTOS monitor: execution time and wake-up lateness of this periodic task */
        static uint64_t cps;
        static int maxE, maxL, ticks;
        if (!cps) cps = SYSPAGE_ENTRY(qtime)->cycles_per_sec;
        int execUs = (int)((ClockCycles() - c0) * 1000000ULL / cps);
        ctlExecUs = (ctlExecUs * 15 + execUs) / 16;
        if (execUs > maxE) maxE = execUs;
        if (lateUs > maxL) maxL = (int)lateUs;
        if (execUs > 3000 || lateUs > 2000) ctlMisses++;
        if (++ticks >= 100) { ctlExecMaxUs = maxE; ctlLateMaxUs = maxL; maxE = maxL = 0; ticks = 0; }
    }
    return NULL;
}

/* ---------------- TFT status display ---------------- */
#define TFT_COLS    26      /* 26 cells of 12 px at text scale 2 = 312 px */
#define TFT_ROWS    15      /* 15 rows of 16 px = 240 px */
#define TFT_X0      4

static bool tftReady = false;

static void tft_dc_pin(int v)  { gpio_write(TFT_DC_PIN, v); }
static void tft_rst_pin(int v) { gpio_write(TFT_RST_PIN, v); }

/* Redraws a row only when its text or colours changed */
static void tft_put(int row, const char *text, uint16_t fg, uint16_t bg)
{
    static struct { char text[TFT_COLS + 1]; uint16_t fg, bg; } shown[TFT_ROWS];
    char buf[TFT_COLS + 1];

    snprintf(buf, sizeof(buf), "%-*.*s", TFT_COLS, TFT_COLS, text);
    if (shown[row].text[0] && !strcmp(shown[row].text, buf) &&
        shown[row].fg == fg && shown[row].bg == bg) return;
    tft_draw_line(TFT_X0, row * 16, buf, TFT_COLS, 2, fg, bg);
    memcpy(shown[row].text, buf, sizeof(buf));
    shown[row].fg = fg;
    shown[row].bg = bg;
}

static void *display_thread(void *arg)
{
    (void)arg;

    while (running) {
        float pos[AXIS_COUNT];
        int level;
        long steps;
        Mode m;
        Menu mn;
        PbState pb;
        uint32_t n, k;

        pthread_mutex_lock(&g_lock);
        for (int i = 0; i < AXIS_COUNT; ++i) pos[i] = axes[i].pos;
        level = speedLevel;
        steps = baseSteps;
        m = mode;
        mn = menu;
        pb = pbState;
        n = recCount;
        k = pbTick / SAMPLE_TICKS;
        pthread_mutex_unlock(&g_lock);

        const char *label, *hint1 = "", *hint2 = "";
        uint16_t lc;
        if (mn == MENU_MAIN) {
            label = "SELECT MODE"; lc = TFT_YELLOW;
            hint1 = "1 = Manual   2 = Auto";
        } else if (mn == MENU_AUTO) {
            label = "AUTO"; lc = TFT_CYAN;
            hint1 = "1 = Learn   2 = Execute";
            hint2 = "B = Back";
        } else {
            label = m == MODE_MANUAL ? "MANUAL" : m == MODE_LEARN ? "LEARN - RECORDING"
                                                                    : "EXECUTE - LOOP";
            lc = m == MODE_MANUAL ? TFT_GREEN : m == MODE_LEARN ? TFT_ORANGE : TFT_CYAN;
            if (mn == MENU_RUN) hint1 = "B = back   Space = stop";
        }

        char b[64];
        tft_put(0, " QNX ROBOT ARM", TFT_WHITE, TFT_BLUE);
        tft_put(1, label, lc, TFT_BLACK);
        tft_put(2, hint1, TFT_GRAY, TFT_BLACK);
        tft_put(3, hint2, TFT_GRAY, TFT_BLACK);

        snprintf(b, sizeof(b), "Base     : %ld steps", steps);                tft_put(5, b, TFT_WHITE, TFT_BLACK);
        snprintf(b, sizeof(b), "Shoulder L/R: %ld / %ld", lroundf(pos[AX_SHOULDER]),
                 lroundf(SHOULDER_SUM - pos[AX_SHOULDER]));                    tft_put(6, b, TFT_WHITE, TFT_BLACK);
        snprintf(b, sizeof(b), "Elbow    : %ld deg", lroundf(pos[AX_ELBOW]));  tft_put(7, b, TFT_WHITE, TFT_BLACK);
        snprintf(b, sizeof(b), "Wrist 1  : %ld deg", lroundf(pos[AX_WRIST1])); tft_put(8, b, TFT_WHITE, TFT_BLACK);
        snprintf(b, sizeof(b), "Wrist 2  : %ld deg", lroundf(pos[AX_WRIST2])); tft_put(9, b, TFT_WHITE, TFT_BLACK);
        snprintf(b, sizeof(b), "Gripper  : %ld deg", lroundf(pos[AX_GRIPPER])); tft_put(10, b, TFT_WHITE, TFT_BLACK);

        char bar[SPEED_LEVEL_MAX + 1];
        for (int i = 0; i < SPEED_LEVEL_MAX; ++i) bar[i] = i < level ? '#' : '-';
        bar[SPEED_LEVEL_MAX] = '\0';
        snprintf(b, sizeof(b), "Speed %d/%d [%s]", level, SPEED_LEVEL_MAX, bar);
        tft_put(12, b, TFT_YELLOW, TFT_BLACK);

        double secs = n * SAMPLE_TICKS * CONTROL_PERIOD_NS / 1e9;
        if (m == MODE_LEARN) {
            snprintf(b, sizeof(b), "REC: %u smp  %.1f s", (unsigned)n, secs);
            tft_put(13, b, TFT_ORANGE, TFT_BLACK);
        } else if (m == MODE_AUTO) {
            if (pb == PB_PLAY) snprintf(b, sizeof(b), "PLAY: %u / %u", (unsigned)k, (unsigned)n);
            else               snprintf(b, sizeof(b), "PLAY: moving to start...");
            tft_put(13, b, TFT_CYAN, TFT_BLACK);
        } else if (n >= 2) {
            snprintf(b, sizeof(b), "Saved path: %u smp %.1f s", (unsigned)n, secs);
            tft_put(13, b, TFT_GRAY, TFT_BLACK);
        } else {
            tft_put(13, "No path recorded", TFT_GRAY, TFT_BLACK);
        }

        tft_put(14, pwmReady ? "Servo driver: OK" : "Servo driver: NOT FOUND",
                pwmReady ? TFT_GRAY : TFT_RED, TFT_BLACK);

        usleep(120000);
    }
    return NULL;
}

static void start_thread(pthread_t *t, void *(*fn)(void *), int prio, const char *name)
{
    pthread_attr_t attr;
    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = prio;

    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    pthread_attr_setschedparam(&attr, &sp);

    if (pthread_create(t, &attr, fn, NULL) != 0) {
        fprintf(stderr, "Warning: could not start %s thread at SCHED_FIFO %d "
                        "(run as root). Using default priority.\n", name, prio);
        if (pthread_create(t, NULL, fn, NULL) != 0) {
            fprintf(stderr, "Fatal: cannot create %s thread\n", name);
            exit(EXIT_FAILURE);
        }
    }
    pthread_attr_destroy(&attr);
}

/* ---------------- Input ---------------- */
static void on_signal(int s) { (void)s; running = 0; }

static void tty_setup(int fd, struct termios *saved, bool set_baud)
{
    struct termios t;
    if (!isatty(fd)) return;
    tcgetattr(fd, saved);
    t = *saved;
    cfmakeraw(&t);
    t.c_lflag |= ISIG;
    t.c_oflag |= OPOST;
    if (set_baud) { cfsetispeed(&t, B115200); cfsetospeed(&t, B115200); }
    t.c_cc[VMIN] = 1;
    t.c_cc[VTIME] = 0;
    tcsetattr(fd, TCSANOW, &t);
}

static int open_udp(int port)
{
    struct sockaddr_in a;
    int s = socket(AF_INET, SOCK_DGRAM, 0);
    if (s < 0) return -1;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons((uint16_t)port);
    if (bind(s, (struct sockaddr *)&a, sizeof(a)) < 0) { close(s); return -1; }
    return s;
}

/* ---------------- USB gamepad (HID via io-hid) ----------------
 * Layout of the supported pad (vendor 0x2563, product 0x057a), 27-byte input report:
 *   b0  buttons: 01 left, 02 bottom, 04 right, 08 top, 10 LB, 20 RB, 40 LT, 80 RT
 *   b1  buttons: 01 Back, 02 Start
 *   b2  D-pad hat (0 up, 2 right, 4 down, 6 left, 8 none)
 *   b3 b4 left stick X,Y   b5 b6 right stick X,Y (0x80 = centre, 0 = left/up)
 *   b17 b18  LT / RT analog
 * It is turned into the same bytes the keyboard sends (uppercase = down, lowercase = up)
 * and fed to the main loop through a pipe. */
#define PAD_VID   0x2563
#define PAD_PID   0x057a
#define PAD2_VID  0x0d22        /* HORI gamepad, same 27-byte report layout (checked with hidprobe) */
#define PAD2_PID  0x0c31

static bool pad_supported(uint16_t vid, uint16_t pid)
{
    return (vid == PAD_VID && pid == PAD_PID) || (vid == PAD2_VID && pid == PAD2_PID);
}

static bool usePad = false;
static int  padPipe[2] = { -1, -1 };
static bool padHeld[26];                 /* indexed by key letter 'A'..'Z' */
static uint8_t padPrev0, padPrev1;
static uint64_t padBeat;

static void pad_emit(char c)
{
    if (padPipe[1] >= 0) { ssize_t r = write(padPipe[1], &c, 1); (void)r; }
}

static void pad_key(char key, bool want)
{
    bool *h = &padHeld[key - 'A'];
    if (want == *h) return;
    if (want) {
        Menu m = menu;                                   /* movement only outside the menus */
        if (m == MENU_MAIN || m == MENU_AUTO) return;
    }
    *h = want;
    pad_emit(want ? key : (char)tolower((unsigned char)key));
}

/* Stick direction with hysteresis: on above 55, off below 35 (of 128) */
static bool pad_dir(char key, int v, int dir)
{
    int d = v * dir;
    return padHeld[key - 'A'] ? d > 35 : d > 55;
}

/* Analog deflection -> share of full speed. Inside the dead zone it is 1 so that
 * non-analog moves (straight pose) still run at full speed. */
#define PAD_DEAD   40
static float pad_gain(int v, int full)
{
    int a = abs(v);
    if (a <= PAD_DEAD) return 1.0f;
    float g = (float)(a - PAD_DEAD) / (float)(full - PAD_DEAD);
    return g > 1.0f ? 1.0f : g < 0.15f ? 0.15f : g;
}

static void pad_release_all(void)
{
    for (char k = 'A'; k <= 'Z'; ++k) pad_key(k, false);
}

/* Send a button press to the screen program as a QNX pulse. Returns -1 when it is not running. */
static int uiCoid = -1;
static int ui_send(int btn)
{
    if (uiCoid < 0) uiCoid = name_open(ARM_UI_NAME, 0);
    if (uiCoid < 0) { printf("menu: screen program not reachable (%s)\n", strerror(errno)); return -1; }
    if (MsgSendPulse(uiCoid, 15, ARM_PULSE_BUTTON, btn) == -1) {
        printf("menu: button %d not delivered (%s)\n", btn, strerror(errno));
        name_close(uiCoid); uiCoid = -1; return -1;
    }
    return 0;
}

static void pad_report(struct hidd_connection *c, struct hidd_report *h, void *data,
                       uint32_t len, uint32_t flags, void *user)
{
    const uint8_t *b = data;
    (void)c; (void)h; (void)flags; (void)user;
    if (len < 19) return;

    int lx = b[3] - 128, ly = b[4] - 128, rx = b[5] - 128, ry = b[6] - 128;
    int hat = b[2] & 0x0F;
    uint8_t r0 = b[0] & ~padPrev0, r1 = b[1] & ~padPrev1;    /* buttons pressed just now */
    padPrev0 = b[0];
    padPrev1 = b[1];
    Menu m = menu;
    bool inMenu = (m == MENU_MAIN || m == MENU_AUTO);

    padRaw[0] = b[0]; padRaw[1] = b[1]; padRaw[2] = b[2]; padRaw[3] = b[3]; padRaw[4] = b[4];
    padRaw[5] = b[5]; padRaw[6] = b[6]; padRaw[7] = b[17]; padRaw[8] = b[18];

    if (estopLatched) {                          /* e-stop: only START + BACK held for 2 s does anything */
        static uint64_t comboSince;
        if ((b[1] & 0x03) == 0x03) {
            uint64_t now = now_ms();
            if (!comboSince) comboSince = now;
            else if (now - comboSince >= 2000) {
                comboSince = 0;
                if (estop_pin_high()) puts("E-STOP: release the button first");
                else estop_reset();
            }
        } else comboSince = 0;
        pad_release_all();
        return;
    }

    if (uiMode) {                                /* on-screen menu: forward the buttons, never move the arm */
        static int lastDir = -1;
        static uint64_t nextRep;
        int dir = (hat == 0 || hat == 1 || hat == 7) ? BTN_UP : (hat == 3 || hat == 4 || hat == 5) ? BTN_DOWN
                : hat == 2 ? BTN_RIGHT : hat == 6 ? BTN_LEFT : -1;
        uint64_t now = now_ms();
        int rc = 0;
        if (dir != lastDir) { if (dir > 0) rc |= ui_send(dir); lastDir = dir; nextRep = now + 400; }
        else if (dir > 0 && now >= nextRep) { rc |= ui_send(dir); nextRep = now + 150; }   /* held: repeat */
        if (r0 & 0x02) rc |= ui_send(BTN_A);
        if (r0 & 0x04) rc |= ui_send(BTN_B);
        if (r0 & 0x01) rc |= ui_send(BTN_X);
        if (r0 & 0x08) rc |= ui_send(BTN_Y);
        if (r0 & 0x10) rc |= ui_send(BTN_LB);
        if (r0 & 0x20) rc |= ui_send(BTN_RB);
        if (r1 & 0x01) rc |= ui_send(BTN_BACK);
        if (r1 & 0x02) { pad_emit(' '); rc |= ui_send(BTN_START); }   /* START always stops the arm */
        if (rc) { uiMode = 0; puts("menu mode off (screen program not reachable)"); }
        return;
    }

    pthread_mutex_lock(&g_lock);                 /* stick/trigger deflection sets the speed */
    if (mode != MODE_AUTO) {
        baseGain = pad_gain(lx, 127);
        axes[AX_SHOULDER].gain = pad_gain(ly, 127);
        axes[AX_ELBOW].gain    = pad_gain(ry, 127);
        axes[AX_WRIST2].gain   = pad_gain(rx, 127);
        axes[AX_WRIST1].gain   = 1.0f;           /* D-pad: full speed */
        axes[AX_GRIPPER].gain  = b[18] > 110 ? pad_gain(b[18] / 2, 127) : pad_gain(b[17] / 2, 127);
    }
    pthread_mutex_unlock(&g_lock);

    pad_key('O', pad_dir('O', lx, -1));          /* left stick: base, shoulder */
    pad_key('P', pad_dir('P', lx, +1));
    pad_key('W', pad_dir('W', ly, -1));
    pad_key('S', pad_dir('S', ly, +1));
    pad_key('E', pad_dir('E', ry, -1));          /* right stick: elbow, wrist 2 */
    pad_key('Q', pad_dir('Q', ry, +1));
    pad_key('A', pad_dir('A', rx, +1));
    pad_key('D', pad_dir('D', rx, -1));
    pad_key('Z', hat == 0 || hat == 1 || hat == 7);   /* D-pad: wrist 1 */
    pad_key('C', hat == 3 || hat == 4 || hat == 5);
    pad_key('X', b[18] > (padHeld['X' - 'A'] ? 60 : 110));   /* RT opens the gripper */
    pad_key('V', b[17] > (padHeld['V' - 'A'] ? 60 : 110));   /* LT closes it */

    if ((r0 & 0x02) && inMenu)  pad_emit('1');               /* bottom: Manual / Learn */
    if ((r0 & 0x04) && inMenu)  pad_emit('2');               /* right: Auto / Execute */
    if ((r0 & 0x08) && !inMenu) pad_emit('H');               /* top (Y): straight pose */
    if ((r0 & 0x01) && !inMenu) pad_emit('G');               /* left (X): home pose */
    if ((r0 & 0x10) && !inMenu) pad_emit('-');               /* LB: slower */
    if ((r0 & 0x20) && !inMenu) pad_emit('+');               /* RB: faster */
    if (r1 & 0x01) {                                         /* Back */
        if (m != MENU_NONE) pad_emit('B');
        else if (ui_send(BTN_BACK) == 0) { pad_release_all(); uiMode = 1; puts("menu mode on"); }   /* open the on-screen menu */
        else pad_emit('M');                                  /* no screen program: Back = Manual, as before */
    }
    if (r1 & 0x02) pad_emit(' ');                            /* Start: stop */

    bool any = false;
    for (int i = 0; i < 26; ++i) any |= padHeld[i];
    if (any) {                                               /* keep the link watchdog fed */
        uint64_t now = now_ms();
        if (now - padBeat >= 100) { pad_emit('.'); padBeat = now; }
    }
}

/* Command task: the screen program sends commands with MsgSend; they reuse the normal command bytes. */
static void *ctl_thread(void *arg)
{
    (void)arg;
    name_attach_t *att = name_attach(NULL, ARM_CTL_NAME, 0);
    if (!att) { perror("name_attach " ARM_CTL_NAME); return NULL; }
    while (running) {
        union { struct _pulse pulse; uint16_t type; arm_ctl_msg_t msg; } u;
        int rcvid = MsgReceive(att->chid, &u, sizeof(u), NULL);
        if (rcvid == -1) continue;
        if (rcvid == 0) {                                    /* pulse from the kernel */
            if (u.pulse.code == _PULSE_CODE_DISCONNECT) ConnectDetach(u.pulse.scoid);
            continue;
        }
        if (u.type == _IO_CONNECT) { MsgReply(rcvid, EOK, NULL, 0); continue; }   /* name_open() */
        if (u.type != ARM_CTL_MSG) { MsgError(rcvid, ENOSYS); continue; }
        int rc = EOK;
        ctlMsgs++;
        if (estopLatched && (u.msg.cmd == CTL_SET_MODE || u.msg.cmd == CTL_SET_SPEED || u.msg.cmd == CTL_HOME)) rc = EBUSY;
        else switch (u.msg.cmd) {
        case CTL_UI_EXIT:   if (uiMode) puts("menu mode off (screen)"); uiMode = 0; break;
        case CTL_SET_MODE:  pad_emit(u.msg.arg == 1 ? 'L' : u.msg.arg == 2 ? 'R' : 'M'); break;
        case CTL_STOP:      pad_emit(' '); break;
        case CTL_SET_SPEED:
            if (u.msg.arg >= 1 && u.msg.arg <= SPEED_LEVEL_MAX) pad_emit(u.msg.arg == 10 ? '0' : (char)('0' + u.msg.arg));
            else rc = EINVAL;
            break;
        case CTL_HOME:      pad_emit('H'); break;
        case CTL_SET_PARAM:
            pthread_mutex_lock(&g_lock);
            rc = cfg_set(u.msg.arg, u.msg.sub, u.msg.val);
            pthread_mutex_unlock(&g_lock);
            break;
        case CTL_SAVE_CFG: {
            pthread_mutex_lock(&g_lock);
            Cfg c = cfg;
            pthread_mutex_unlock(&g_lock);
            rc = cfg_save(&c);                           /* file I/O outside g_lock */
            if (rc == EOK) {
                pthread_mutex_lock(&g_lock);
                cfgSaved = c;
                pthread_mutex_unlock(&g_lock);
                ev_post(EV_SAVED);
                printf("Settings saved to %s\n", configFile);
            }
            break;
        }
        case CTL_RESET_MOTOR:
            pthread_mutex_lock(&g_lock);
            rc = cfg_reset(u.msg.sub);
            pthread_mutex_unlock(&g_lock);
            break;
        case CTL_BASE_ZERO:
            pthread_mutex_lock(&g_lock);
            baseSteps = 0;
            pthread_mutex_unlock(&g_lock);
            puts("Base zero set");
            break;
        case CTL_ESTOP_TEST: estop_trigger(2); break;
        default:            rc = ENOSYS;
        }
        MsgReply(rcvid, rc, NULL, 0);
    }
    return NULL;
}

static void pad_insert(struct hidd_connection *c, hidd_device_instance_t *d)
{
    struct hidd_collection **cols = NULL;
    uint16_t n = 0, up = 0, u = 0;
    int attached = 0;

    if (!pad_supported(d->device_ident.vendor_id, d->device_ident.product_id)) {
        printf("USB device %04x:%04x ignored (not the supported gamepad)\n",
               d->device_ident.vendor_id, d->device_ident.product_id);
        return;
    }
    if (hidd_get_collections(d, NULL, &cols, &n) || n < 1) return;
    hidd_collection_usage(cols[0], &up, &u);
    for (uint16_t ri = 0; ri < 8; ++ri) {
        struct hidd_report_instance *r;
        struct hidd_report *rep;
        uint16_t len = 0;
        if (hidd_get_report_instance(cols[0], ri, HID_INPUT_REPORT, &r)) break;
        hidd_report_len(r, &len);
        if (len >= 19 && hidd_report_attach(c, d, r, 0, 0, &rep) == 0) attached++;
    }
    if (attached) { padCount++; padVid = d->device_ident.vendor_id; padPid = d->device_ident.product_id; }
    if (attached)
        puts("Gamepad connected: left stick = base/shoulder, right stick = elbow/wrist 2, "
             "D-pad = wrist 1, triggers = gripper, LB/RB = speed, Y = straight, X = home pose, Back = menu, Start = stop");
    else
        puts("Gamepad found but no input report could be attached");
}

static void pad_remove(struct hidd_connection *c, hidd_device_instance_t *d)
{
    (void)c;
    if (!pad_supported(d->device_ident.vendor_id, d->device_ident.product_id)) return;
    pad_release_all();
    if (padCount > 0) padCount--;
    puts("Gamepad disconnected");
}

static int pad_start(void)
{
    static struct hidd_connection *conn;
    static hidd_funcs_t funcs = { _HIDDI_NFUNCS, pad_insert, pad_remove, pad_report, NULL };
    hidd_connect_parm_t parm;

    if (pipe(padPipe) != 0) return errno;
    fcntl(padPipe[1], F_SETFL, O_NONBLOCK);
    memset(&parm, 0, sizeof(parm));
    parm.vhid = HID_VERSION;
    parm.vhidd = HIDD_VERSION;
    parm.flags = HIDD_CONNECT_FLAGS_PNP_MONITOR;
    parm.funcs = &funcs;
    parm.connect_wait = 5;
    return hidd_connect(&parm, &conn);
}

int main(int argc, char **argv)
{
    int in_fd = STDIN_FILENO, opt;
    bool is_device = false, is_socket = false, bgMode = false;
    const char *dev = NULL;
    int udp_port = 0;
    struct termios saved;
    pthread_t th_step, th_ctrl, th_tft, th_state, th_ctl, th_estop;

    while ((opt = getopt(argc, argv, "d:u:f:gb")) != -1) {
        switch (opt) {
        case 'd': dev = optarg; break;
        case 'u': udp_port = atoi(optarg); break;
        case 'f': recordFile = optarg; break;
        case 'g': usePad = true; break;
        case 'b': bgMode = true; break;
        default:
            fprintf(stderr, "usage: %s [-d serial_dev | -u udp_port] [-g] [-b] [-f record_file]\n", argv[0]);
            return EXIT_FAILURE;
        }
    }

    setvbuf(stdout, NULL, _IOLBF, 0);
    for (int i = 0; i < AXIS_COUNT; ++i) axes[i].gain = 1.0f;
    cfg_init();                                   /* settings from arm_config.txt (factory values if missing) */
    bool stateRestored = state_load();

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;               /* no SA_RESTART: read() returns on Ctrl+C */
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    if (udp_port) {
        in_fd = open_udp(udp_port);
        if (in_fd < 0) { perror("udp socket"); return EXIT_FAILURE; }
        is_socket = true;
    } else if (dev) {
        in_fd = open(dev, O_RDWR | O_NOCTTY);
        if (in_fd < 0) { perror(dev); return EXIT_FAILURE; }
        is_device = true;
    }
    if (bgMode && !udp_port && !dev) in_fd = -1;      /* boot mode: no stdin; poll() skips fd -1 */
    memset(&saved, 0, sizeof(saved));
    tty_setup(in_fd, &saved, is_device);
    ttyKeys = isatty(in_fd) && !is_device;
    if (ttyKeys) menu = MENU_MAIN;

    if (gpio_init() != 0) {
        perror("GPIO mmap (run as root)");
        return EXIT_FAILURE;
    }
    gpio_set_output(DIR_PIN);
    gpio_set_output(STEP_PIN);
    {   /* e-stop input: GPIO22 as input with the internal pull-down (BCM2711 pull register 0xE8, 2 bits per pin) */
        volatile uint32_t *fs = gpio + ESTOP_PIN / 10;
        *fs &= ~(7u << ((ESTOP_PIN % 10) * 3));
        uint32_t sh = (ESTOP_PIN % 16) * 2;
        gpio[0xE8 / 4] = (gpio[0xE8 / 4] & ~(3u << sh)) | (2u << sh);
    }
    gpio_write(DIR_PIN, 0);
    gpio_write(STEP_PIN, 0);

    g_i2c = open(I2C_DEV, O_RDWR);
    if (g_i2c < 0) {
        perror("open " I2C_DEV);
    } else {
        pwmReady = pca_init();
        if (pwmReady)
            for (int i = 0; i < AXIS_COUNT; ++i) writeAxis(i, axes[i].pos);
    }

    gpio_set_output(TFT_DC_PIN);
    gpio_set_output(TFT_RST_PIN);
    for (int p = 8; p <= 11; ++p) gpio_set_alt0(p);
    {
        int trc = tft_init(TFT_SPI_DEV, TFT_SPI_HZ, tft_dc_pin, tft_rst_pin, TFT_CHIP);
        if (trc) fprintf(stderr, "TFT display unavailable (%s): %s\n", TFT_SPI_DEV, strerror(trc));
        else tftReady = true;
    }

    puts("\n====================================");
    puts(" QNX ROBOTIC ARM - MANUAL/LEARN/AUTO");
    puts("====================================");
    if (pwmReady) puts("PCA9685 ready.");
    else puts("PCA9685 unavailable; check I2C wiring/driver and address. "
              "Stepper commands remain available.");

    if (rec_load() == 0)
        printf("Loaded %u samples from %s (Auto -> Execute runs it)\n", (unsigned)recCount, recordFile);
    printHelp();
    showPositions();
    if (stateRestored)
        printf("Restored last settings from %s (speed %d, joint angles, base %ld steps)\n",
               stateFile, speedLevel, baseSteps);
    puts("Note: the base position is restored from the last run. Do not turn the base by hand\n"
         "while the program is off, or recordings will be offset.");

    if (ttyKeys) printMenu(MENU_MAIN);
    lastRxMs = now_ms();
    start_thread(&th_step, stepper_thread, PRIO_STEPPER, "stepper");
    shm_init();                                   /* live state for the screen program */
    start_thread(&th_ctl, ctl_thread, PRIO_CTL, "command");
    start_thread(&th_estop, estop_thread, PRIO_ESTOP, "e-stop");
    start_thread(&th_ctrl, control_thread, PRIO_CONTROL, "control");
    pthread_create(&th_state, NULL, persist_thread, NULL);
    if (tftReady && pthread_create(&th_tft, NULL, display_thread, NULL) != 0) {
        fprintf(stderr, "Could not start display thread\n");
        tft_close();
        tftReady = false;
    }

    if (usePad) {
        int prc = pad_start();
        if (prc) fprintf(stderr, "Gamepad unavailable: %s\n", strerror(prc));
    }

    while (running) {
        unsigned char buf[64];
        int rfd = in_fd;
        bool fromPad = false;

        if (in_fd < 0 && padPipe[0] < 0) { usleep(200000); continue; }   /* boot mode without a pad */

        if (padPipe[0] >= 0) {
            struct pollfd pf[2] = { { in_fd, POLLIN, 0 }, { padPipe[0], POLLIN, 0 } };
            if (poll(pf, 2, -1) < 0) {
                if (errno == EINTR) continue;
                perror("poll");
                break;
            }
            if (pf[1].revents & POLLIN) { rfd = padPipe[0]; fromPad = true; }
            else if (!(pf[0].revents & (POLLIN | POLLHUP | POLLERR))) continue;
        }

        ssize_t n = read(rfd, buf, sizeof(buf));
        if (n < 0) {
            if (errno == EINTR) continue;
            perror("read");
            break;
        }
        if (n == 0) {
            if (fromPad || isatty(in_fd) || is_socket) continue;
            break;                                 /* EOF on a pipe/file */
        }

        for (ssize_t j = 0; j < n; ++j) {
            char c = (char)buf[j];

            pthread_mutex_lock(&g_lock);
            lastRxMs = now_ms();
            padInput = fromPad;
            Action act = handleByte(c);
            padInput = false;
            int level = speedLevel;
            uint32_t cnt = recCount;
            Menu mn = menu;
            pthread_mutex_unlock(&g_lock);

            switch (act) {
            case ACT_HELP:    printHelp(); showPositions(); break;
            case ACT_SPEED:   printf("Speed level %d / %d\n", level, SPEED_LEVEL_MAX); break;
            case ACT_HOME:    puts("Moving to straight pose"); break;
            case ACT_HOMEPOSE: puts("Moving to home pose"); break;
            case ACT_UNKNOWN: printf("Unknown command '%c'. Send ? for help.\n", c); break;
            case ACT_MENU:    printMenu(mn); break;
            case ACT_MANUAL:  puts(ttyKeys ? "MANUAL mode: move with keys.  B = back to menu" : "MANUAL mode"); break;
            case ACT_LEARN:   puts(ttyKeys ? "LEARN mode: move the arm with keys, everything is recorded.  B = finish and save"
                                           : "LEARN mode: move the arm by hand, everything is recorded. "
                                             "M = finish and save, R = finish and run."); break;
            case ACT_AUTO:    printf("AUTO mode: replaying %u samples in a loop. "
                                     "%s to stop.\n", (unsigned)cnt, ttyKeys ? "Space or B" : "Space or M"); break;
            case ACT_NO_REC:  puts(ttyKeys ? "Nothing recorded yet: choose Learn first."
                                           : "Nothing recorded yet: press L, move the arm, then M or R."); break;
            default: break;
            }
            doSaveIfRequested();
        }
    }

    /* Shutdown: stop the stepper, servos keep holding their last pulse */
    running = 0;
    pthread_mutex_lock(&g_lock);
    if (mode == MODE_LEARN) { finishRecording(); saveReq = true; }
    stopAll();
    mode = MODE_MANUAL;
    baseSpeed = 0;
    pthread_mutex_unlock(&g_lock);
    pthread_join(th_ctrl, NULL);
    pthread_join(th_step, NULL);
    pthread_join(th_state, NULL);
    {
        StateSnap last;
        state_snapshot(&last);
        if (state_save(&last)) printf("Could not save settings to %s\n", stateFile);
    }
    if (tftReady) {
        pthread_join(th_tft, NULL);
        tft_draw_line(TFT_X0, 14 * 16, "PROGRAM STOPPED", TFT_COLS, 2, TFT_RED, TFT_BLACK);
        tft_close();
    }
    doSaveIfRequested();

    if (isatty(in_fd)) tcsetattr(in_fd, TCSANOW, &saved);
    if (g_i2c >= 0) close(g_i2c);
    return EXIT_SUCCESS;
}
