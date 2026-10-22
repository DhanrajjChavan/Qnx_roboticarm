/* nsrumble: Nintendo Switch Pro Controller (057e:2009) USB handshake, player LEDs, rumble.
 *   nsrumble [withid]    "withid" puts the report id as the first data byte */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <stdint.h>
#include <sys/hiddi.h>
#include <sys/hidut.h>

static int withId = 0;
static int inputMode = 0;
static volatile int rxCount = 0;
static uint8_t lastRx[64];
static volatile uint32_t lastLen = 0;
static struct hidd_report *inReps[16];
static int nIn = 0;
static uint8_t pktCounter = 0;
static const uint8_t NEUTRAL[8] = {0x00,0x01,0x40,0x40,0x00,0x01,0x40,0x40};

static struct hidd_report *find_out(struct hidd_connection *c, hidd_device_instance_t *d,
                                    struct hidd_collection *col, int wantId, uint16_t *lenOut)
{
    for (uint16_t ri = 0; ri < 8; ++ri) {
        struct hidd_report_instance *r;
        uint16_t np = 0, len = 0;
        hidd_report_props_t props[4];
        if (hidd_get_report_instance(col, ri, HID_OUTPUT_REPORT, &r)) break;
        hidd_get_num_props(r, &np);
        if (!np || np > 4) continue;
        uint16_t n = np;
        if (hidd_get_report_props(r, props, &n) || props[0].report_id != wantId) continue;
        hidd_report_len(r, &len);
        struct hidd_report *rep = NULL;
        int rc = hidd_report_attach(c, d, r, 0, 0, &rep);
        printf("  attach out id 0x%02x (len %u): rc=%d\n", wantId, len, rc);
        if (rc) return NULL;
        *lenOut = len;
        return rep;
    }
    printf("  output report id 0x%02x not found\n", wantId);
    return NULL;
}

static int send(struct hidd_report *rep, uint16_t len, int id, const uint8_t *payload, int plen)
{
    uint8_t buf[80];
    int off = 0;
    memset(buf, 0, sizeof(buf));
    if (withId) buf[off++] = (uint8_t)id;
    memcpy(buf + off, payload, plen);
    (void)len;
    return hidd_send_report(rep, buf);
}

static void rumble(struct hidd_report *rep, uint16_t len, const uint8_t *side, int ms)
{
    uint8_t p[10];
    for (int t = 0; t < ms; t += 15) {
        p[0] = pktCounter++ & 0x0f;
        memcpy(p + 1, side, 4);
        memcpy(p + 5, side, 4);
        send(rep, len, 0x10, p, 9);
        usleep(15000);
    }
}

static void on_insert(struct hidd_connection *c, hidd_device_instance_t *d)
{
    struct hidd_collection **cols = NULL;
    uint16_t n = 0, l80 = 0, l01 = 0, l10 = 0;
    if (d->device_ident.vendor_id != 0x057e || d->device_ident.product_id != 0x2009) return;
    printf("Pro Controller found (%s)\n", withId ? "report id in data" : "no id in data");
    if (hidd_get_collections(d, NULL, &cols, &n) || n < 1) return;

    struct hidd_report *r80 = find_out(c, d, cols[0], 0x80, &l80);
    struct hidd_report *r01 = find_out(c, d, cols[0], 0x01, &l01);
    struct hidd_report *r10 = find_out(c, d, cols[0], 0x10, &l10);
    uint8_t p[16];
    int rc;

    if (r80) {
        p[0] = 0x02; rc = send(r80, l80, 0x80, p, 1); printf("  handshake 0x80 0x02: rc=%d\n", rc); usleep(200000);
        p[0] = 0x04; rc = send(r80, l80, 0x80, p, 1); printf("  no-timeout 0x80 0x04: rc=%d\n", rc); usleep(200000);
    }

    if (inputMode) {
        for (uint16_t ri = 0; ri < 16; ++ri) {
            struct hidd_report_instance *r; struct hidd_report *rep; uint16_t ln = 0;
            if (hidd_get_report_instance(cols[0], ri, HID_INPUT_REPORT, &r)) break;
            hidd_report_len(r, &ln);
            int arc = hidd_report_attach(c, d, r, 0, 0, &rep);
            printf("  attach input %u (len %u): rc=%d\n", ri, ln, arc);
            if (arc == 0 && nIn < 16) inReps[nIn++] = rep;
        }
        if (r01) {
            memset(p, 0, sizeof(p));
            p[0] = pktCounter++ & 0x0f; memcpy(p + 1, NEUTRAL, 8); p[9] = 0x03; p[10] = 0x30;
            rc = send(r01, l01, 0x01, p, 11);
            printf("  set input mode 0x30: rc=%d\n", rc);
        }
        puts("  >>> PRESS BUTTONS / MOVE STICKS NOW");
        fflush(stdout);
        for (int i = 0; i < 8; ++i) {
            usleep(500000);
            printf("  rx=%d lastLen=%u first bytes:", rxCount, (unsigned)lastLen);
            for (int k = 0; k < 14 && k < (int)lastLen; ++k) printf(" %02x", lastRx[k]);
            printf("\n");

            for (int q = 0; q < nIn; ++q) {
                uint8_t gb[80];
                memset(gb, 0, sizeof(gb));
                int grc = hidd_get_report(inReps[q], gb);
                printf("  poll input %d: rc=%d:", q, grc);
                for (int k = 0; k < 12; ++k) printf(" %02x", gb[k]);
                printf("\n");
            }
            fflush(stdout);
        }
        return;
    }
    if (r01) {
        memset(p, 0, sizeof(p));
        p[0] = pktCounter++ & 0x0f; memcpy(p + 1, NEUTRAL, 8); p[9] = 0x30; p[10] = 0x0f;   /* all 4 player LEDs */
        rc = send(r01, l01, 0x01, p, 11);
        printf("  >>> PLAYER LEDS subcommand 0x30: rc=%d  (all four player LEDs should light)\n", rc);
        fflush(stdout);
        usleep(300000);
        p[0] = pktCounter++ & 0x0f; memcpy(p + 1, NEUTRAL, 8); p[9] = 0x48; p[10] = 0x01;   /* enable vibration */
        rc = send(r01, l01, 0x01, p, 11);
        printf("  enable vibration subcommand 0x48: rc=%d\n", rc);
        usleep(300000);
    }
    if (r10) {
        static const uint8_t A[4] = {0x28,0x88,0x60,0x61};
        static const uint8_t B[4] = {0xc2,0xc8,0x03,0x72};
        static const uint8_t C[4] = {0x74,0xbe,0xbd,0x6f};
        printf("  >>> RUMBLE A (28 88 60 61) now\n"); fflush(stdout); rumble(r10, l10, A, 1500);
        rumble(r10, l10, NEUTRAL, 600);
        printf("  >>> RUMBLE B (c2 c8 03 72) now\n"); fflush(stdout); rumble(r10, l10, B, 1500);
        rumble(r10, l10, NEUTRAL, 600);
        printf("  >>> RUMBLE C (74 be bd 6f) now\n"); fflush(stdout); rumble(r10, l10, C, 1500);
        rumble(r10, l10, NEUTRAL, 300);
    }
    puts("done");
    fflush(stdout);
}

static void on_remove(struct hidd_connection *c, hidd_device_instance_t *d) { (void)c; (void)d; }
static void on_report(struct hidd_connection *c, struct hidd_report *h, void *data, uint32_t len,
                      uint32_t flags, void *user) { (void)c; (void)h; (void)flags; (void)user; rxCount++; lastLen = len; memcpy(lastRx, data, len > 64 ? 64 : len); }

int main(int argc, char **argv)
{
    static struct hidd_connection *conn;
    static hidd_funcs_t funcs = { _HIDDI_NFUNCS, on_insert, on_remove, on_report, NULL };
    hidd_connect_parm_t parm;

    for (int a = 1; a < argc; ++a) {
        if (!strcmp(argv[a], "withid")) withId = 1;
        if (!strcmp(argv[a], "input")) inputMode = 1;
    }
    memset(&parm, 0, sizeof(parm));
    parm.vhid = HID_VERSION;
    parm.vhidd = HIDD_VERSION;
    parm.flags = HIDD_CONNECT_FLAGS_PNP_MONITOR;
    parm.funcs = &funcs;
    parm.connect_wait = 5;
    int rc = hidd_connect(&parm, &conn);
    printf("hidd_connect rc=%d\n", rc);
    if (rc) return 1;
    sleep(inputMode ? 14 : 16);
    return 0;
}
