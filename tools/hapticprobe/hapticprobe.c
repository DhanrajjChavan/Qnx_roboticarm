/* hapticprobe: list output/feature reports of attached pads, optionally send a test report.
 *   hapticprobe                 list only
 *   hapticprobe 00 00 ff ff     send these bytes (hex) as the first output report, then zeros
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <stdint.h>
#include <sys/hiddi.h>
#include <sys/hidut.h>

static uint8_t pattern[64];
static int patLen = 0;
static int sweep = 0;
static const uint8_t PATS[][8] = {
    {0x00,0x08,0x00,0xff,0xff,0x00,0x00,0x00},  /* 1 Xbox-style: len 8, left, right */
    {0x00,0xfe,0xff,0xfe,0xff,0x00,0x00,0x00},  /* 2 PS3-style (no id): dur/pow right, dur/pow left */
    {0x01,0x00,0xff,0xff,0xff,0xff,0x00,0x00},  /* 3 report id 1 + motors */
    {0x00,0x00,0x00,0xff,0xff,0x00,0x00,0x00},  /* 4 motors at bytes 3,4 only */
    {0x00,0x00,0xff,0xff,0x00,0x00,0x00,0x00},  /* 5 motors at bytes 2,3 */
    {0x00,0x01,0xff,0xff,0xff,0xff,0x00,0x00},  /* 6 enable flag + motors */
    {0x00,0x00,0x00,0x00,0x00,0xff,0xff,0x00},  /* 7 motors at bytes 5,6 */
    {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff},  /* 8 everything max */
};
static int multi = 0;


static void dump_type(struct hidd_connection *c, hidd_device_instance_t *d,
                      struct hidd_collection *col, uint16_t type, const char *tname)
{
    for (uint16_t ri = 0; ri < 8; ++ri) {
        struct hidd_report_instance *r;
        uint16_t len = 0, nprops = 0;
        if (hidd_get_report_instance(col, ri, type, &r)) break;
        hidd_report_len(r, &len);
        hidd_get_num_props(r, &nprops);
        printf("  %s report %u: len=%u props=%u\n", tname, ri, len, nprops);
        if (nprops && nprops < 64) {
            hidd_report_props_t props[64];
            uint16_t n = nprops;
            if (hidd_get_report_props(r, props, &n) == 0)
                for (uint16_t i = 0; i < n; ++i)
                    printf("    prop %u: page=0x%04x id=%u size=%u count=%u usage=0x%x..0x%x logical=%d..%d flags=0x%x\n",
                           i, props[i].usage_page, props[i].report_id, props[i].report_size,
                           props[i].report_count, props[i].usage_min, props[i].usage_max,
                           props[i].logical_min, props[i].logical_max, (unsigned)props[i].data_properties);
        }
        if (type == HID_OUTPUT_REPORT && ri == 0 && multi) {
            struct hidd_report *rep;
            int rc = hidd_report_attach(c, d, r, 0, 0, &rep);
            printf("  attach rc=%d\n", rc);
            for (int p = 0; rc == 0 && p < 8; ++p) {
                uint8_t buf[64];
                memset(buf, 0, sizeof(buf));
                memcpy(buf, PATS[p], 8);
                printf("  >>> PATTERN %d  (feel for vibration)\n", p + 1);
                fflush(stdout);
                int sr = hidd_send_report(rep, buf);
                printf("      send rc=%d\n", sr);
                usleep(1500000);
                memset(buf, 0, sizeof(buf));
                hidd_send_report(rep, buf);
                usleep(1000000);
            }
        } else if (type == HID_OUTPUT_REPORT && ri == 0 && sweep) {
            struct hidd_report *rep;
            int rc = hidd_report_attach(c, d, r, 0, 0, &rep);
            printf("  attach rc=%d\n", rc);
            for (int p = 0; rc == 0 && p < (int)len; ++p) {
                uint8_t buf[64];
                memset(buf, 0, sizeof(buf));
                buf[p] = 0xff;
                printf("  >>> STEP %d: byte %d = 0xff  (feel for vibration)\n", p, p);
                fflush(stdout);
                hidd_send_report(rep, buf);
                usleep(1200000);
                memset(buf, 0, sizeof(buf));
                hidd_send_report(rep, buf);
                usleep(800000);
            }
        } else if (type == HID_OUTPUT_REPORT && ri == 0 && patLen > 0) {
            struct hidd_report *rep;
            int rc = hidd_report_attach(c, d, r, 0, 0, &rep);
            printf("  attach output report: rc=%d\n", rc);
            if (rc == 0) {
                uint8_t buf[64];
                memset(buf, 0, sizeof(buf));
                memcpy(buf, pattern, patLen < (int)len ? patLen : len);
                rc = hidd_send_report(rep, buf);
                printf("  send test report (%d bytes): rc=%d -> rumble for 1 s\n", patLen, rc);
                sleep(1);
                memset(buf, 0, sizeof(buf));
                rc = hidd_send_report(rep, buf);
                printf("  send zeros: rc=%d\n", rc);
            }
        }
    }
}

static void on_insert(struct hidd_connection *c, hidd_device_instance_t *d)
{
    struct hidd_collection **cols = NULL;
    uint16_t n = 0;
    printf("DEVICE %04x:%04x\n", d->device_ident.vendor_id, d->device_ident.product_id);
    if (hidd_get_collections(d, NULL, &cols, &n) || n < 1) { puts("  no collections"); return; }
    dump_type(c, d, cols[0], HID_OUTPUT_REPORT, "OUTPUT");
    dump_type(c, d, cols[0], HID_FEATURE_REPORT, "FEATURE");
    fflush(stdout);
}

static void on_remove(struct hidd_connection *c, hidd_device_instance_t *d) { (void)c; (void)d; }
static void on_report(struct hidd_connection *c, struct hidd_report *h, void *data, uint32_t len,
                      uint32_t flags, void *user) { (void)c; (void)h; (void)data; (void)len; (void)flags; (void)user; }

int main(int argc, char **argv)
{
    static struct hidd_connection *conn;
    static hidd_funcs_t funcs = { _HIDDI_NFUNCS, on_insert, on_remove, on_report, NULL };
    hidd_connect_parm_t parm;

    if (argc > 1 && !strcmp(argv[1], "sweep")) { sweep = 1; argc = 1; }
    if (argc > 1 && !strcmp(argv[1], "multi")) { multi = 1; argc = 1; }
    for (int i = 1; i < argc && patLen < 64; ++i) pattern[patLen++] = (uint8_t)strtoul(argv[i], NULL, 16);
    memset(&parm, 0, sizeof(parm));
    parm.vhid = HID_VERSION;
    parm.vhidd = HIDD_VERSION;
    parm.flags = HIDD_CONNECT_FLAGS_PNP_MONITOR;
    parm.funcs = &funcs;
    parm.connect_wait = 5;
    int rc = hidd_connect(&parm, &conn);
    printf("hidd_connect rc=%d\n", rc);
    if (rc) return 1;
    sleep(multi ? 26 : sweep ? 22 : 6);
    return 0;
}
