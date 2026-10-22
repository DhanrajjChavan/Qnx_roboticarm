/* padmap: guided gamepad mapping test. Prompts for each control, records which report bytes change.
 * Needs root (io-hid). Stop servotest first (padmap.sh does that). Result: ./padmap.txt
 * Build: qcc -Vgcc_ntoaarch64le -Wall -o padmap padmap.c -lhiddi
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <unistd.h>
#include <time.h>
#include <pthread.h>
#include <sys/hiddi.h>
#include <sys/hidut.h>

#define MAXLEN      64
#define HOLD_MS     900
#define STEP_TIMEOUT_MS 9000

static pthread_mutex_t lk = PTHREAD_MUTEX_INITIALIZER;
static uint8_t cur[MAXLEN];
static uint32_t curLen = 0;
static volatile unsigned long rxCount = 0;
static volatile int padSeen = 0;

typedef struct { const char *name; const char *prompt; } Step;
static const Step STEPS[] = {
    {"LeftStick LEFT",   "Push the LEFT stick fully LEFT and hold"},
    {"LeftStick RIGHT",  "Push the LEFT stick fully RIGHT and hold"},
    {"LeftStick UP",     "Push the LEFT stick fully UP (away from you) and hold"},
    {"LeftStick DOWN",   "Push the LEFT stick fully DOWN (towards you) and hold"},
    {"LeftStick CLICK",  "PRESS DOWN the LEFT stick (L3 click) and hold   [skip if it has no click]"},
    {"RightStick LEFT",  "Push the RIGHT stick fully LEFT and hold"},
    {"RightStick RIGHT", "Push the RIGHT stick fully RIGHT and hold"},
    {"RightStick UP",    "Push the RIGHT stick fully UP and hold"},
    {"RightStick DOWN",  "Push the RIGHT stick fully DOWN and hold"},
    {"RightStick CLICK", "PRESS DOWN the RIGHT stick (R3 click) and hold   [skip if it has no click]"},
    {"DPAD UP",          "Press D-pad UP and hold"},
    {"DPAD RIGHT",       "Press D-pad RIGHT and hold"},
    {"DPAD DOWN",        "Press D-pad DOWN and hold"},
    {"DPAD LEFT",        "Press D-pad LEFT and hold"},
    {"Button X",         "Press button X and hold"},
    {"Button Y",         "Press button Y and hold"},
    {"Button B",         "Press button B and hold"},
    {"Button A",         "Press button A and hold"},
    {"LB",               "Press LB (left bumper, top) and hold"},
    {"LT",               "Press LT (left trigger) FULLY and hold"},
    {"RB",               "Press RB (right bumper, top) and hold"},
    {"RT",               "Press RT (right trigger) FULLY and hold"},
    {"EXTRA 1",          "EXTRA button 1: the small button just LEFT of the centre (Back/Select?) - hold"},
    {"EXTRA 2",          "EXTRA button 2: the small button just RIGHT of the centre (Start?) - hold"},
    {"EXTRA 3",          "EXTRA button 3: the CENTRE / logo / Home button - hold"},
    {"EXTRA 4",          "EXTRA button 4: the remaining extra button (any other one) - hold"},
};
#define NSTEPS ((int)(sizeof(STEPS) / sizeof(STEPS[0])))

static uint64_t now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000u + t.tv_nsec / 1000000u;
}

static int supported(uint16_t v, uint16_t p)
{
    return (v == 0x0d22 && p == 0x0c31) || (v == 0x2563 && p == 0x057a);
}

static void on_report(struct hidd_connection *c, struct hidd_report *h, void *data, uint32_t len,
                      uint32_t flags, void *user)
{
    (void)c; (void)h; (void)flags; (void)user;
    if (len < 19) return;
    pthread_mutex_lock(&lk);
    curLen = len > MAXLEN ? MAXLEN : len;
    memcpy(cur, data, curLen);
    rxCount++;
    pthread_mutex_unlock(&lk);
}

static void on_insert(struct hidd_connection *c, hidd_device_instance_t *d)
{
    struct hidd_collection **cols = NULL;
    uint16_t n = 0;
    int attached = 0;
    if (!supported(d->device_ident.vendor_id, d->device_ident.product_id)) return;
    if (hidd_get_collections(d, NULL, &cols, &n) || n < 1) return;
    for (uint16_t ri = 0; ri < 8; ++ri) {
        struct hidd_report_instance *r;
        struct hidd_report *rep;
        uint16_t len = 0;
        if (hidd_get_report_instance(cols[0], ri, HID_INPUT_REPORT, &r)) break;
        hidd_report_len(r, &len);
        if (len >= 19 && hidd_report_attach(c, d, r, 0, 0, &rep) == 0) attached++;
    }
    if (attached) {
        padSeen = 1;
        printf("Pad connected: %04x:%04x\n", d->device_ident.vendor_id, d->device_ident.product_id);
        fflush(stdout);
    }
}

static void on_remove(struct hidd_connection *c, hidd_device_instance_t *d) { (void)c; (void)d; }

static uint32_t snap(uint8_t *b)
{
    uint32_t n;
    pthread_mutex_lock(&lk);
    n = curLen;
    memcpy(b, cur, MAXLEN);
    pthread_mutex_unlock(&lk);
    return n;
}

static uint8_t base[MAXLEN], minb[MAXLEN], maxb[MAXLEN];
static uint32_t baseLen = 0;

/* returns a score > 0 if the report differs from the neutral baseline; fills flag[] */
static int deviation(const uint8_t *v, uint32_t len, int *flag)
{
    int score = 0;
    /* bytes 19.. are motion-sensor data (jitter when the pad is touched): never used for detection */
    for (uint32_t i = 0; i < len && i < baseLen; ++i) {
        int noisy = (maxb[i] - minb[i]) > 2;
        int f = 0;
        if (i < 19) f = noisy ? ((int)v[i] < (int)minb[i] - 6 || (int)v[i] > (int)maxb[i] + 6) : v[i] != base[i];
        flag[i] = f;
        if (f) score += 1 + abs((int)v[i] - (int)base[i]) / 8;
    }
    for (uint32_t i = 19; i < MAXLEN; ++i) flag[i] = 0;
    return score;
}

static void hex(FILE *f, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0; i < n; ++i) fprintf(f, "%02x ", b[i]);
}

int main(void)
{
    static struct hidd_connection *conn;
    static hidd_funcs_t funcs = { _HIDDI_NFUNCS, on_insert, on_remove, on_report, NULL };
    hidd_connect_parm_t parm;
    uint8_t v[MAXLEN];
    int flag[MAXLEN];
    FILE *out;

    memset(&parm, 0, sizeof(parm));
    parm.vhid = HID_VERSION;
    parm.vhidd = HIDD_VERSION;
    parm.flags = HIDD_CONNECT_FLAGS_PNP_MONITOR;
    parm.funcs = &funcs;
    parm.connect_wait = 5;
    if (hidd_connect(&parm, &conn)) { puts("Cannot connect to io-hid (run as root)"); return 1; }

    for (int i = 0; i < 50 && !padSeen; ++i) usleep(100000);
    if (!padSeen) { puts("No supported pad found."); return 1; }
    usleep(600000);
    if (rxCount == 0) puts("WARNING: no reports received yet. Move a stick a little...");

    puts("\n=== PAD MAPPING TEST ===");
    puts("Step 1: put the pad down / keep hands OFF it for 3 seconds (neutral reading).");
    fflush(stdout);
    sleep(1);
    {
        uint64_t t0 = now_ms();
        int first = 1;
        while (now_ms() - t0 < 2500) {
            uint32_t n = snap(v);
            if (n >= 19) {
                if (first) { memcpy(base, v, MAXLEN); memcpy(minb, v, MAXLEN); memcpy(maxb, v, MAXLEN); baseLen = n; first = 0; }
                for (uint32_t i = 0; i < n; ++i) {
                    if (v[i] < minb[i]) minb[i] = v[i];
                    if (v[i] > maxb[i]) maxb[i] = v[i];
                }
            }
            usleep(10000);
        }
        if (first) { puts("No reports from the pad. Press any button and rerun."); return 1; }
    }
    printf("Neutral report (%u bytes, %lu reports so far): ", (unsigned)baseLen, rxCount);
    hex(stdout, base, baseLen);
    puts("\n\nFor every step: do what it says, HOLD it for about 1 second, then let go. A step waits 9 s, then skips.");
    puts("Starting in 3 seconds...\n");
    fflush(stdout);
    sleep(3);

    out = fopen("padmap.txt", "w");
    if (!out) { perror("padmap.txt"); return 1; }
    fprintf(out, "NEUTRAL (%u bytes): ", (unsigned)baseLen); hex(out, base, baseLen); fprintf(out, "\n");
    fprintf(out, "NEUTRAL noisy bytes (min..max):");
    for (uint32_t i = 0; i < baseLen; ++i) if (maxb[i] != minb[i]) fprintf(out, " b%u=%02x..%02x", (unsigned)i, minb[i], maxb[i]);
    fprintf(out, "\n\n");

    for (int s = 0; s < NSTEPS; ++s) {
        uint64_t start, pressedSince = 0;
        int bestScore = 0, got = 0;
        uint8_t best[MAXLEN];
        uint32_t bestLen = 0;

        /* wait until the previous control is released */
        for (int w = 0; w < 300; ++w) {
            uint32_t n = snap(v);
            if (deviation(v, n, flag) == 0) break;
            usleep(20000);
        }
        usleep(500000);
        printf("[%2d/%d] %s\n        >>> %s\n", s + 1, NSTEPS, STEPS[s].name, STEPS[s].prompt);
        fflush(stdout);
        start = now_ms();
        while (now_ms() - start < STEP_TIMEOUT_MS) {
            uint32_t n = snap(v);
            int sc = deviation(v, n, flag);
            if (sc > 0) {
                if (!pressedSince) pressedSince = now_ms();
                if (sc > bestScore) { bestScore = sc; memcpy(best, v, MAXLEN); bestLen = n; }
                if (now_ms() - pressedSince >= HOLD_MS) { got = 1; break; }
            } else {
                pressedSince = 0;
            }
            usleep(10000);
        }
        if (!got && bestScore == 0) {
            printf("        (no change detected - skipped)\n");
            fprintf(out, "%-18s | NO CHANGE DETECTED\n", STEPS[s].name);
        } else {
            deviation(best, bestLen, flag);
            printf("        recorded:");
            fprintf(out, "%-18s |", STEPS[s].name);
            for (uint32_t i = 0; i < bestLen; ++i) {
                if (flag[i]) {
                    printf(" b%u:%02x->%02x", (unsigned)i, base[i], best[i]);
                    fprintf(out, " b%u:%02x->%02x", (unsigned)i, base[i], best[i]);
                }
            }
            printf("\n");
            fprintf(out, " | raw: "); hex(out, best, bestLen); fprintf(out, "\n");
        }
        fflush(out);
        fflush(stdout);
    }
    fclose(out);
    puts("\nDone. Results saved to padmap.txt");
    return 0;
}
