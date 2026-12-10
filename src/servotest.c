/*
 * servotest - QNX robotic arm controller: MANUAL / LEARN / AUTO (loop playback).
 *
 * Target : QNX Neutrino 8.0 on Raspberry Pi 4 Model B (aarch64le).
 * Build  : make PLATFORM=aarch64le        (see Makefile and docs/03-build-and-deploy.md)
 * Docs   : docs/README.md is the entry point for the whole project.
 *
 * Run as root (GPIO mapping, realtime priorities and /dev/io-hid need it):
 *   ./servotest                     commands from the terminal (menu-driven)
 *   ./servotest -g                  also accept USB gamepads (io-hid)
 *   ./servotest -d /dev/ser1        commands from a serial port (115200 baud)
 *   ./servotest -u 5005             commands from UDP port 5005 (gamepad bridge)
 *   ./servotest -u 5005 -f my.bin   also choose the recording file
 *   ./servotest -h                  print usage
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
 *   1..9, 0 = speed level 1..10      + / - = speed up / down one level
 *   H = straight pose (gripper is left where it is)
 *   M / L / R = mode (uppercase only)
 *   space = stop movement (and leave AUTO)    ? = help + positions
 *   .     = heartbeat (keeps the link watchdog alive)
 *
 * HARDWARE
 *   Servos : PCA9685 on /dev/i2c1, 0x40
 *   Stepper: DIR/STEP on BCM GPIO17/27 (memory-mapped)
 *   Pot    : ADS1115 on the same I2C bus, 0x48, AIN0 (display only)
 *   Display: optional ILI9341 2.8" SPI TFT (see tft.c)
 *
 * PERSISTENCE
 *   arm_state.txt  : speed level, joint angles and base step count (restored at start-up).
 *   arm_record.bin : the learned path. Joint limits are never stored.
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
#include <devctl.h>
#include <hw/i2c.h>
#include <poll.h>
#include <sys/hiddi.h>
#include <sys/hidut.h>

#include "tft.h"

/* ---------------- Hardware ---------------- */
#define I2C_DEV              "/dev/i2c1"
#define PCA9685_ADDR         0x40
#define ADS1115_ADDR         0x48

#define SERVO_MIN_US         500
#define SERVO_MAX_US         2500
#define SERVO_FREQUENCY_HZ   50

#define ELBOW_LEFT           0
#define ELBOW_RIGHT          1
#define SHOULDER             2
#define WRIST_1              3
#define WRIST_2              4
#define GRIPPER              5

/* Stepper pins, BCM GPIO numbers (header pins 11 and 13). */
#define DIR_PIN              17
#define STEP_PIN             27
#define BCM2711_GPIO_PHYS    0xFE200000UL
#define GPIO_MAP_SIZE        0x1000
#define GPIO_GPSET0          (0x1C / 4)  /* register index: write 1 to drive a pin high */
#define GPIO_GPCLR0          (0x28 / 4)  /* register index: write 1 to drive a pin low  */
#define GPIO_FSEL_OUTPUT     1u
#define GPIO_FSEL_ALT0       4u

/* 2.8" ILI9341 SPI display on SPI0 (CE0). MOSI=GPIO10, SCLK=GPIO11, CS=GPIO8. */
#define TFT_SPI_DEV          "/dev/io-spi/spi0/dev0"
#define TFT_SPI_HZ           10000000
#define TFT_DC_PIN           25      /* header pin 22 */
#define TFT_RST_PIN          24      /* header pin 18 */
#define TFT_CHIP             TFT_ILI9341   /* or TFT_ST7789 */
#define SPI0_FIRST_PIN       8       /* GPIO8..11 = CE0, MISO, MOSI, SCLK (ALT0) */
#define SPI0_LAST_PIN        11

#define FEEDBACK_ADC_MIN     0
#define FEEDBACK_ADC_MAX     26400

/* ---------------- Limits ---------------- */
#define ELBOW_MIN            10
#define ELBOW_MAX            180
#define SHOULDER_MIN         10
#define SHOULDER_MAX         180
#define WRIST1_MIN           10
#define WRIST1_MAX           180
#define WRIST2_MIN           10
#define WRIST2_MAX           180
#define GRIPPER_MIN          10
#define GRIPPER_MAX          120

/* ---------------- Straight pose (power-on pose) ---------------- */
#define ELBOW_HOME           60
#define SHOULDER_HOME        90
#define WRIST1_HOME          80
#define WRIST2_HOME          60
#define GRIPPER_START        63

#define ELBOW_SUM            (ELBOW_HOME + ELBOW_HOME)
#define MAXF(a, b)           ((a) > (b) ? (a) : (b))
#define MINF(a, b)           ((a) < (b) ? (a) : (b))
#define ELBOW_L_MIN          MAXF(ELBOW_SUM - ELBOW_MAX, ELBOW_MIN)
#define ELBOW_L_MAX          MINF(ELBOW_SUM - ELBOW_MIN, ELBOW_MAX)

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

/* ---------------- Record / playback ---------------- */
#define SAMPLE_TICKS         2           /* one sample per 2 control ticks = 20 ms */
#define MAX_SAMPLES          30000       /* 10 minutes */
#define LOOP_PAUSE_TICKS     50          /* 0.5 s pause between loop cycles */
#define BASE_TRACK_KP        15.0f       /* steps/s of correction per step of error */
#define RECORD_MAGIC         0x41524D31u /* "ARM1" */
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
    float minAngle, maxAngle;  /* hard limits, degrees */
    float home;                /* straight-pose angle */
    float maxSpeed;            /* deg/s at speed level 10 */
    float pos, vel;            /* current angle (deg) and velocity (deg/s) */
    int   dir;                 /* -1 / 0 / +1 while a key is held */
    bool  seeking;             /* moving to `target` (straight pose / playback start) */
    float target;
    float gain;                /* 0..1 share of full speed (analog stick/trigger deflection) */
} Axis;

#define AXIS_INIT(nm, lo, hi, hm, dps) \
    { .name = (nm), .minAngle = (lo), .maxAngle = (hi), .home = (hm), .maxSpeed = (dps), \
      .pos = (hm), .vel = 0, .dir = 0, .seeking = false, .target = 0, .gain = 1.0f }

static Axis axes[AXIS_COUNT] = {
    [AX_SHOULDER] = AXIS_INIT("Shoulder", SHOULDER_MIN, SHOULDER_MAX, SHOULDER_HOME, SHOULDER_MAX_DPS),
    [AX_ELBOW]    = AXIS_INIT("Elbow",    ELBOW_L_MIN,  ELBOW_L_MAX,  ELBOW_HOME,    ELBOW_MAX_DPS),
    [AX_WRIST1]   = AXIS_INIT("Wrist 1",  WRIST1_MIN,   WRIST1_MAX,   WRIST1_HOME,   WRIST1_MAX_DPS),
    [AX_WRIST2]   = AXIS_INIT("Wrist 2",  WRIST2_MIN,   WRIST2_MAX,   WRIST2_HOME,   WRIST2_MAX_DPS),
    [AX_GRIPPER]  = AXIS_INIT("Gripper",  GRIPPER_MIN,  GRIPPER_MAX,  GRIPPER_START, GRIPPER_MAX_DPS),
};

typedef struct { char key; int axis; int dir; } KeyBinding;
static const KeyBinding KEYS[] = {
    {'O', BASE_AXIS, -1},   {'P', BASE_AXIS, +1},
    {'S', AX_SHOULDER, +1}, {'W', AX_SHOULDER, -1},
    {'Q', AX_ELBOW, +1},    {'E', AX_ELBOW, -1},
    {'Z', AX_WRIST1, +1},   {'C', AX_WRIST1, -1},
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
static pthread_mutex_t ads_lock = PTHREAD_MUTEX_INITIALIZER;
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

/* ---------------- GPIO (memory-mapped BCM2711) ---------------- */
static int gpio_init(void)
{
    void *p = mmap_device_memory(NULL, GPIO_MAP_SIZE, PROT_READ | PROT_WRITE | PROT_NOCACHE,
                                 0, BCM2711_GPIO_PHYS);
    if (p == MAP_FAILED) return -1;
    gpio = (volatile uint32_t *)p;
    return 0;
}

/* Each GPFSELn register holds 3 function bits for 10 pins. */
static void gpio_set_function(int pin, uint32_t fsel)
{
    volatile uint32_t *r = gpio + (pin / 10);
    uint32_t sh = (uint32_t)(pin % 10) * 3;
    *r = (*r & ~(7u << sh)) | (fsel << sh);
}

static void gpio_set_output(int pin) { gpio_set_function(pin, GPIO_FSEL_OUTPUT); }
static void gpio_set_alt0(int pin)   { gpio_set_function(pin, GPIO_FSEL_ALT0); }

static inline void gpio_write(int pin, int v)
{
    if (v) gpio[GPIO_GPSET0] = 1u << pin;
    else   gpio[GPIO_GPCLR0] = 1u << pin;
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

static int i2c_recv(uint8_t slave, uint8_t *out, size_t len)
{
    uint8_t buf[sizeof(i2c_recv_t) + 8];
    i2c_recv_t *h = (i2c_recv_t *)buf;
    int rc;

    if (len > 8) return EINVAL;
    h->slave.addr = slave;
    h->slave.fmt  = I2C_ADDRFMT_7BIT;
    h->len        = (uint32_t)len;
    h->stop       = 1;

    pthread_mutex_lock(&i2c_lock);
    rc = devctl(g_i2c, DCMD_I2C_RECV, buf, sizeof(*h) + len, NULL);
    pthread_mutex_unlock(&i2c_lock);
    if (rc == 0) memcpy(out, buf + sizeof(*h), len);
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
    case AX_SHOULDER: setServoAngle(SHOULDER, a); break;
    case AX_ELBOW:
        setServoAngle(ELBOW_LEFT, a);
        setServoAngle(ELBOW_RIGHT, ELBOW_SUM - a);
        break;
    case AX_WRIST1:  setServoAngle(WRIST_1, a); break;
    case AX_WRIST2:  setServoAngle(WRIST_2, a); break;
    case AX_GRIPPER: setServoAngle(GRIPPER, a); break;
    }
}

/* ---------------- ADS1115 pot feedback ---------------- */
static int ads_read_raw(int16_t *out)
{
    const uint8_t cfg[3] = { 0x01, 0xC3, 0xE3 };   /* single-shot AIN0, +/-4.096V, 860 SPS */
    const uint8_t ptr = 0x00;
    uint8_t r[2];
    int rc;

    pthread_mutex_lock(&ads_lock);
    if ((rc = i2c_send(ADS1115_ADDR, cfg, 3)) == 0) {
        usleep(2000);
        if ((rc = i2c_send(ADS1115_ADDR, &ptr, 1)) == 0)
            rc = i2c_recv(ADS1115_ADDR, r, 2);
    }
    pthread_mutex_unlock(&ads_lock);
    if (rc) return rc;
    *out = (int16_t)(((uint16_t)r[0] << 8) | r[1]);
    return 0;
}

static int readServoFeedbackAngle(void)
{
    long total = 0;
    int good = 0;
    for (int i = 0; i < 8; ++i) {
        int16_t v;
        if (ads_read_raw(&v) == 0) { total += v; good++; }
    }
    if (!good) return -1;
    long raw = total / good;
    long ang = (raw - FEEDBACK_ADC_MIN) * 180L / (FEEDBACK_ADC_MAX - FEEDBACK_ADC_MIN);
    if (ang < 0) ang = 0;
    if (ang > 180) ang = 180;
    return (int)ang;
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
    if (fread(&h, sizeof(h), 1, f) != 1 || h.magic != RECORD_MAGIC ||
        h.sampleSize != sizeof(Sample) || h.count > MAX_SAMPLES ||
        fread(rec, sizeof(Sample), h.count, f) != h.count) {
        fclose(f);
        return EINVAL;
    }
    fclose(f);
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
    fprintf(f, "ARMSTATE1 %d %.1f %.1f %.1f %.1f %.1f %ld\n", s->level,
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
    if (n != 8 || strcmp(tag, "ARMSTATE1")) return false;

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
            float vmax = BASE_MAX_SPS * scale;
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
            axes[i].vel = 0;
            axes[i].seeking = false;
            moved[i] = true;
        }
        float tgt = (float)rec[k].base + f * (float)(rec[k + 1].base - rec[k].base);
        float ff  = (float)(rec[k + 1].base - rec[k].base) / (SAMPLE_TICKS * dt);
        float err = tgt - (float)baseSteps;
        if (fabsf(err) >= 1.0f || fabsf(ff) >= 1.0f) {
            want = ff + BASE_TRACK_KP * err;
            if (want >  BASE_MAX_SPS) want =  BASE_MAX_SPS;
            if (want < -BASE_MAX_SPS) want = -BASE_MAX_SPS;
        }
        pbTick++;
        break;
    }
    }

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

typedef enum {
    ACT_NONE, ACT_HELP, ACT_SPEED, ACT_HOME, ACT_UNKNOWN,
    ACT_MANUAL, ACT_LEARN, ACT_AUTO, ACT_NO_REC, ACT_MENU
} Action;

static Action handleByte(char c)
{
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
    puts("1-9,0 = Speed level 1-10  +/- = Speed up/down");
    puts("H = Straight pose (gripper unchanged)");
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
    Mode m;
    uint32_t n;

    pthread_mutex_lock(&g_lock);
    for (int i = 0; i < AXIS_COUNT; ++i) pos[i] = axes[i].pos;
    level = speedLevel;
    m = mode;
    n = recCount;
    pthread_mutex_unlock(&g_lock);

    int fb = readServoFeedbackAngle();

    printf("\n------ CURRENT POSITION ------\n");
    printf("Mode        : %s (%u samples recorded)\n", modeName(m), (unsigned)n);
    printf("Elbow Left  : %ld\n", lroundf(pos[AX_ELBOW]));
    printf("Elbow Right : %ld\n", lroundf(ELBOW_SUM - pos[AX_ELBOW]));
    printf("Shoulder    : %ld\n", lroundf(pos[AX_SHOULDER]));
    printf("Wrist 1     : %ld\n", lroundf(pos[AX_WRIST1]));
    printf("Wrist 2     : %ld\n", lroundf(pos[AX_WRIST2]));
    printf("Gripper     : %ld\n", lroundf(pos[AX_GRIPPER]));
    printf("Speed level : %d / %d\n", level, SPEED_LEVEL_MAX);
    if (fb >= 0) printf("Servo pot   : %d deg (ADS1115 AIN0)\n", fb);
    else         printf("Servo pot   : ADS1115 not responding\n");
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

        float pos[AXIS_COUNT];
        bool  moved[AXIS_COUNT];
        bool  moving = false, watchdogFired = false, recFull = false, doShow;
        Mode  m;

        pthread_mutex_lock(&g_lock);
        float scale = (float)speedLevel / SPEED_LEVEL_MAX;

        if (mode == MODE_AUTO) {
            autoControl(dt, scale, pos, moved);
            moving = true;
        } else {
            if (anyKeyHeld() && now_ms() - lastRxMs > (ttyKeys ? TTY_HOLD_MS : WATCHDOG_MS)) {
                stopAll();
                watchdogFired = true;
            }
            rampBase(baseDir * BASE_MAX_SPS * scale * baseGain, dt);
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
        pthread_mutex_unlock(&g_lock);

        if (watchdogFired) puts("No key signal - stopped");
        if (recFull) puts("Recording buffer full - learning stopped");

        /* I2C writes outside g_lock so the stepper thread is never blocked */
        if (pwmReady)
            for (int i = 0; i < AXIS_COUNT; ++i)
                if (moved[i]) writeAxis(i, pos[i]);

        if (recFull) doSaveIfRequested();

        /* Only report in MANUAL: the ADS1115 read would stall learn/auto timing */
        doShow = wasMoving && !moving && m == MODE_MANUAL;
        if (doShow) showPositions();
        wasMoving = moving;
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
        snprintf(b, sizeof(b), "Shoulder : %ld deg", lroundf(pos[AX_SHOULDER])); tft_put(6, b, TFT_WHITE, TFT_BLACK);
        snprintf(b, sizeof(b), "Elbow L/R: %ld / %ld", lroundf(pos[AX_ELBOW]),
                 lroundf(ELBOW_SUM - pos[AX_ELBOW]));                          tft_put(7, b, TFT_WHITE, TFT_BLACK);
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
 * Both supported pads send the same 27-byte input report:
 *   b0  buttons: 01 left, 02 bottom, 04 right, 08 top, 10 LB, 20 RB, 40 LT, 80 RT
 *   b1  buttons: 01 Back, 02 Start
 *   b2  D-pad hat (0 up, 2 right, 4 down, 6 left, 8 none; 15 = none on the HORI pad)
 *   b3 b4 left stick X,Y   b5 b6 right stick X,Y (0x80 = centre, 0 = left/up)
 *   b17 b18  LT / RT analog
 * It is turned into the same bytes the keyboard sends (uppercase = down, lowercase = up)
 * and fed to the main loop through a pipe. */
#define PAD_VID   0x2563        /* ShanWan / Cosmic Byte Ares */
#define PAD_PID   0x057a
#define PAD2_VID  0x0d22        /* HORI gamepad, same 27-byte report layout (checked with hidprobe) */
#define PAD2_PID  0x0c31

/* Report byte offsets */
#define PAD_B_BUTTONS0       0
#define PAD_B_BUTTONS1       1
#define PAD_B_HAT            2
#define PAD_B_LX             3
#define PAD_B_LY             4
#define PAD_B_RX             5
#define PAD_B_RY             6
#define PAD_B_LT             17
#define PAD_B_RT             18
#define PAD_REPORT_MIN_LEN   19

/* Button masks */
#define PAD_BTN_BOTTOM       0x02      /* byte 0 */
#define PAD_BTN_RIGHT        0x04
#define PAD_BTN_TOP          0x08
#define PAD_BTN_LB           0x10
#define PAD_BTN_RB           0x20
#define PAD_BTN_BACK         0x01      /* byte 1 */
#define PAD_BTN_START        0x02

/* Thresholds (stick values are -128..127 around centre, triggers 0..255) */
#define PAD_AXIS_FULL        127
#define PAD_DEAD             40        /* analog dead zone for the speed gain */
#define PAD_STICK_ON         55        /* direction hysteresis: press above ... */
#define PAD_STICK_OFF        35        /* ... release below */
#define PAD_TRIG_ON          110
#define PAD_TRIG_OFF         60
#define PAD_MIN_GAIN         0.15f     /* slowest analog speed = 15 % of the level */
#define PAD_HEARTBEAT_MS     100       /* feed the link watchdog this often while a key is held */
#define PAD_KEYS             26        /* padHeld[] is indexed by key letter 'A'..'Z' */

static bool pad_supported(uint16_t vid, uint16_t pid)
{
    return (vid == PAD_VID && pid == PAD_PID) || (vid == PAD2_VID && pid == PAD2_PID);
}

static bool usePad = false;
static int  padPipe[2] = { -1, -1 };
static bool padHeld[PAD_KEYS];
static uint8_t padPrev0, padPrev1;
static uint64_t padBeat;

static bool pad_in_menu(Menu m) { return m == MENU_MAIN || m == MENU_AUTO; }

static void pad_emit(char c)
{
    if (padPipe[1] >= 0) { ssize_t r = write(padPipe[1], &c, 1); (void)r; }
}

/* Press/release a virtual key; only changes are sent. Presses are dropped inside menus. */
static void pad_key(char key, bool want, Menu m)
{
    bool *h = &padHeld[key - 'A'];
    if (want == *h) return;
    if (want && pad_in_menu(m)) return;                  /* movement only outside the menus */
    *h = want;
    pad_emit(want ? key : (char)tolower((unsigned char)key));
}

/* Stick direction with hysteresis */
static bool pad_dir(char key, int v, int dir)
{
    int d = v * dir;
    return padHeld[key - 'A'] ? d > PAD_STICK_OFF : d > PAD_STICK_ON;
}

/* Analog deflection -> share of full speed. Inside the dead zone it is 1 so that
 * non-analog moves (straight pose) still run at full speed. */
static float pad_gain(int v, int full)
{
    int a = abs(v);
    if (a <= PAD_DEAD) return 1.0f;
    float g = (float)(a - PAD_DEAD) / (float)(full - PAD_DEAD);
    return g > 1.0f ? 1.0f : g < PAD_MIN_GAIN ? PAD_MIN_GAIN : g;
}

static void pad_release_all(void)
{
    for (char k = 'A'; k <= 'Z'; ++k) pad_key(k, false, MENU_NONE);
}

/* io-hid callback: one input report (~125 Hz) */
static void pad_report(struct hidd_connection *c, struct hidd_report *h, void *data,
                       uint32_t len, uint32_t flags, void *user)
{
    const uint8_t *b = data;
    (void)c; (void)h; (void)flags; (void)user;
    if (len < PAD_REPORT_MIN_LEN) return;

    int lx = b[PAD_B_LX] - 128, ly = b[PAD_B_LY] - 128;
    int rx = b[PAD_B_RX] - 128, ry = b[PAD_B_RY] - 128;
    int hat = b[PAD_B_HAT] & 0x0F;
    uint8_t lt = b[PAD_B_LT], rt = b[PAD_B_RT];
    Menu m;

    pthread_mutex_lock(&g_lock);                 /* stick/trigger deflection sets the speed */
    m = menu;
    if (mode != MODE_AUTO) {
        baseGain = pad_gain(lx, PAD_AXIS_FULL);
        axes[AX_SHOULDER].gain = pad_gain(ly, PAD_AXIS_FULL);
        axes[AX_ELBOW].gain    = pad_gain(ry, PAD_AXIS_FULL);
        axes[AX_WRIST2].gain   = pad_gain(rx, PAD_AXIS_FULL);
        axes[AX_WRIST1].gain   = 1.0f;           /* D-pad: full speed */
        axes[AX_GRIPPER].gain  = rt > PAD_TRIG_ON ? pad_gain(rt / 2, PAD_AXIS_FULL)
                                                  : pad_gain(lt / 2, PAD_AXIS_FULL);
    }
    pthread_mutex_unlock(&g_lock);

    pad_key('O', pad_dir('O', lx, -1), m);       /* left stick: base, shoulder */
    pad_key('P', pad_dir('P', lx, +1), m);
    pad_key('W', pad_dir('W', ly, -1), m);
    pad_key('S', pad_dir('S', ly, +1), m);
    pad_key('E', pad_dir('E', ry, -1), m);       /* right stick: elbow, wrist 2 */
    pad_key('Q', pad_dir('Q', ry, +1), m);
    pad_key('A', pad_dir('A', rx, +1), m);
    pad_key('D', pad_dir('D', rx, -1), m);
    pad_key('Z', hat == 0 || hat == 1 || hat == 7, m);      /* D-pad: wrist 1 */
    pad_key('C', hat == 3 || hat == 4 || hat == 5, m);
    pad_key('X', rt > (padHeld['X' - 'A'] ? PAD_TRIG_OFF : PAD_TRIG_ON), m);   /* RT opens the gripper */
    pad_key('V', lt > (padHeld['V' - 'A'] ? PAD_TRIG_OFF : PAD_TRIG_ON), m);   /* LT closes it */

    /* Buttons pressed since the previous report */
    uint8_t r0 = b[PAD_B_BUTTONS0] & ~padPrev0, r1 = b[PAD_B_BUTTONS1] & ~padPrev1;
    padPrev0 = b[PAD_B_BUTTONS0];
    padPrev1 = b[PAD_B_BUTTONS1];
    bool inMenu = pad_in_menu(m);
    if ((r0 & PAD_BTN_BOTTOM) && inMenu)  pad_emit('1');     /* Manual / Learn */
    if ((r0 & PAD_BTN_RIGHT)  && inMenu)  pad_emit('2');     /* Auto / Execute */
    if ((r0 & PAD_BTN_TOP)    && !inMenu) pad_emit('H');     /* straight pose */
    if ((r0 & PAD_BTN_LB)     && !inMenu) pad_emit('-');     /* slower */
    if ((r0 & PAD_BTN_RB)     && !inMenu) pad_emit('+');     /* faster */
    if (r1 & PAD_BTN_BACK)  pad_emit(m == MENU_NONE ? 'M' : 'B');
    if (r1 & PAD_BTN_START) pad_emit(' ');                   /* stop */

    bool any = false;
    for (int i = 0; i < PAD_KEYS; ++i) any |= padHeld[i];
    if (any) {                                               /* keep the link watchdog fed */
        uint64_t now = now_ms();
        if (now - padBeat >= PAD_HEARTBEAT_MS) { pad_emit('.'); padBeat = now; }
    }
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
        if (len >= PAD_REPORT_MIN_LEN && hidd_report_attach(c, d, r, 0, 0, &rep) == 0) attached++;
    }
    if (attached)
        puts("Gamepad connected: left stick = base/shoulder, right stick = elbow/wrist 2, "
             "D-pad = wrist 1, triggers = gripper, LB/RB = speed, Back = menu, Start = stop");
    else
        puts("Gamepad found but no input report could be attached");
}

static void pad_remove(struct hidd_connection *c, hidd_device_instance_t *d)
{
    (void)c;
    if (!pad_supported(d->device_ident.vendor_id, d->device_ident.product_id)) return;
    pad_release_all();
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

/* ---------------- Start-up / shutdown ---------------- */
typedef struct {
    const char *serialDev;      /* -d */
    int         udpPort;        /* -u, 0 = not used */
} Options;

static void usage(FILE *out, const char *prog)
{
    fprintf(out,
            "usage: %s [-d serial_dev | -u udp_port] [-g] [-f record_file] [-h]\n"
            "  -d dev   read commands from a serial port (115200 baud)\n"
            "  -u port  read commands from a UDP port (gamepad bridge)\n"
            "  -g       enable USB gamepads (io-hid)\n"
            "  -f file  recording file (default %s)\n"
            "  -h       show this help\n"
            "With neither -d nor -u, commands come from the terminal.\n",
            prog, DEFAULT_RECORD_FILE);
}

/* Returns -1 to continue, otherwise the exit status for main(). */
static int parse_args(int argc, char **argv, Options *o)
{
    int opt;
    memset(o, 0, sizeof(*o));
    while ((opt = getopt(argc, argv, "d:u:f:gh")) != -1) {
        switch (opt) {
        case 'd': o->serialDev = optarg; break;
        case 'u': {
            char *end;
            long p = strtol(optarg, &end, 10);
            if (*optarg == '\0' || *end != '\0' || p < 1 || p > 65535) {
                fprintf(stderr, "Invalid UDP port '%s' (expected 1..65535)\n", optarg);
                return EXIT_FAILURE;
            }
            o->udpPort = (int)p;
            break;
        }
        case 'f': recordFile = optarg; break;
        case 'g': usePad = true; break;
        case 'h': usage(stdout, argv[0]); return EXIT_SUCCESS;
        default:  usage(stderr, argv[0]); return EXIT_FAILURE;
        }
    }
    return -1;
}

static void install_signal_handlers(void)
{
    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal;               /* no SA_RESTART: read() returns on Ctrl+C */
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
}

/* Opens the command source. Returns the fd, or -1 after printing an error. */
static int open_input(const Options *o, bool *isDevice, bool *isSocket)
{
    int fd = STDIN_FILENO;
    *isDevice = *isSocket = false;
    if (o->udpPort) {
        fd = open_udp(o->udpPort);
        if (fd < 0) { perror("udp socket"); return -1; }
        *isSocket = true;
    } else if (o->serialDev) {
        fd = open(o->serialDev, O_RDWR | O_NOCTTY);
        if (fd < 0) { perror(o->serialDev); return -1; }
        *isDevice = true;
    }
    return fd;
}

/* GPIO (fatal if it fails), servo driver, display. Servos are driven to the restored pose. */
static bool init_hardware(void)
{
    if (gpio_init() != 0) {
        perror("GPIO mmap (run as root)");
        return false;
    }
    gpio_set_output(DIR_PIN);
    gpio_set_output(STEP_PIN);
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
    for (int p = SPI0_FIRST_PIN; p <= SPI0_LAST_PIN; ++p) gpio_set_alt0(p);
    int trc = tft_init(TFT_SPI_DEV, TFT_SPI_HZ, tft_dc_pin, tft_rst_pin, TFT_CHIP);
    if (trc) fprintf(stderr, "TFT display unavailable (%s): %s\n", TFT_SPI_DEV, strerror(trc));
    else tftReady = true;
    return true;
}

static void print_banner(bool stateRestored)
{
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
}

/* Console feedback for one processed command byte. */
static void report_action(Action act, char c, int level, uint32_t cnt, Menu mn)
{
    switch (act) {
    case ACT_HELP:    printHelp(); showPositions(); break;
    case ACT_SPEED:   printf("Speed level %d / %d\n", level, SPEED_LEVEL_MAX); break;
    case ACT_HOME:    puts("Moving to straight pose"); break;
    case ACT_UNKNOWN: printf("Unknown command '%c'. Send ? for help.\n", c); break;
    case ACT_MENU:    printMenu(mn); break;
    case ACT_MANUAL:
        puts(ttyKeys ? "MANUAL mode: move with keys.  B = back to menu" : "MANUAL mode");
        break;
    case ACT_LEARN:
        puts(ttyKeys ? "LEARN mode: move the arm with keys, everything is recorded.  B = finish and save"
                     : "LEARN mode: move the arm by hand, everything is recorded. "
                       "M = finish and save, R = finish and run.");
        break;
    case ACT_AUTO:
        printf("AUTO mode: replaying %u samples in a loop. %s to stop.\n",
               (unsigned)cnt, ttyKeys ? "Space or B" : "Space or M");
        break;
    case ACT_NO_REC:
        puts(ttyKeys ? "Nothing recorded yet: choose Learn first."
                     : "Nothing recorded yet: press L, move the arm, then M or R.");
        break;
    default: break;
    }
}

/* Main input loop: reads bytes from the command source and the gamepad pipe. */
static void input_loop(int inFd, bool isSocket)
{
    while (running) {
        unsigned char buf[64];
        int rfd = inFd;
        bool fromPad = false;

        if (padPipe[0] >= 0) {
            struct pollfd pf[2] = { { inFd, POLLIN, 0 }, { padPipe[0], POLLIN, 0 } };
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
            if (fromPad || isatty(inFd) || isSocket) continue;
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

            report_action(act, c, level, cnt, mn);
            doSaveIfRequested();
        }
    }
}

int main(int argc, char **argv)
{
    Options opt;
    int inFd;
    bool isDevice, isSocket, persistStarted;
    struct termios saved;
    pthread_t th_step, th_ctrl, th_tft, th_state;

    int rc = parse_args(argc, argv, &opt);
    if (rc >= 0) return rc;

    setvbuf(stdout, NULL, _IOLBF, 0);
    bool stateRestored = state_load();
    install_signal_handlers();

    inFd = open_input(&opt, &isDevice, &isSocket);
    if (inFd < 0) return EXIT_FAILURE;
    memset(&saved, 0, sizeof(saved));
    tty_setup(inFd, &saved, isDevice);
    ttyKeys = isatty(inFd) && !isDevice;
    if (ttyKeys) menu = MENU_MAIN;

    if (!init_hardware()) return EXIT_FAILURE;
    print_banner(stateRestored);

    if (ttyKeys) printMenu(MENU_MAIN);
    lastRxMs = now_ms();
    start_thread(&th_step, stepper_thread, PRIO_STEPPER, "stepper");
    start_thread(&th_ctrl, control_thread, PRIO_CONTROL, "control");
    persistStarted = pthread_create(&th_state, NULL, persist_thread, NULL) == 0;
    if (!persistStarted)
        fprintf(stderr, "Could not start settings thread; settings are saved on exit only\n");
    if (tftReady && pthread_create(&th_tft, NULL, display_thread, NULL) != 0) {
        fprintf(stderr, "Could not start display thread\n");
        tft_close();
        tftReady = false;
    }

    if (usePad) {
        int prc = pad_start();
        if (prc) fprintf(stderr, "Gamepad unavailable: %s\n", strerror(prc));
    }

    input_loop(inFd, isSocket);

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
    if (persistStarted) pthread_join(th_state, NULL);

    StateSnap last;
    state_snapshot(&last);
    if (state_save(&last)) printf("Could not save settings to %s\n", stateFile);

    if (tftReady) {
        pthread_join(th_tft, NULL);
        tft_draw_line(TFT_X0, 14 * 16, "PROGRAM STOPPED", TFT_COLS, 2, TFT_RED, TFT_BLACK);
        tft_close();
    }
    doSaveIfRequested();

    if (isatty(inFd)) tcsetattr(inFd, TCSANOW, &saved);
    if (g_i2c >= 0) close(g_i2c);
    return EXIT_SUCCESS;
}
