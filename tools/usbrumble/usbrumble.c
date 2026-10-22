/* usbrumble: write rumble patterns straight to the pad's interrupt OUT endpoint via libusbdi.
 * usage: usbrumble <vid-hex> <pid-hex> */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <stdint.h>
#include <sys/usbdi.h>

static const uint8_t PATS[][8] = {
    {0x00,0x08,0x00,0xff,0xff,0x00,0x00,0x00},
    {0x00,0xfe,0xff,0xfe,0xff,0x00,0x00,0x00},
    {0x01,0x00,0xff,0xff,0xff,0xff,0x00,0x00},
    {0x00,0x00,0x00,0xff,0xff,0x00,0x00,0x00},
    {0x00,0x00,0xff,0xff,0x00,0x00,0x00,0x00},
    {0x00,0x01,0xff,0xff,0xff,0xff,0x00,0x00},
    {0x00,0x00,0x00,0x00,0x00,0xff,0xff,0x00},
    {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff},
};

static volatile int done = 0;

static void insertion(struct usbd_connection *c, usbd_device_instance_t *inst)
{
    struct usbd_device *dev = NULL;
    struct usbd_desc_node *node = NULL;
    struct usbd_pipe *pipe = NULL;
    int rc = usbd_attach(c, inst, 0, &dev);
    printf("usbd_attach rc=%d (%s)\n", rc, rc ? "failed" : "ok");
    if (rc) { done = 1; return; }

    struct usbd_desc_node *inode = NULL;
    usbd_interface_descriptor_t *idesc = usbd_interface_descriptor(dev, 1, 0, 0, &inode);
    printf("interface descriptor: %s\n", idesc ? "found" : "NOT found");
    rc = usbd_select_config(dev, 1);
    printf("usbd_select_config rc=%d\n", rc);
    rc = usbd_select_interface(dev, 0, 0);
    printf("usbd_select_interface rc=%d\n", rc);
    inode = NULL;
    idesc = usbd_interface_descriptor(dev, 1, 0, 0, &inode);
    for (int i = 0; i < 8 && inode; ++i) {
        usbd_descriptors_t *d = usbd_parse_descriptors(dev, inode, USB_DESC_ENDPOINT, i, &node);
        if (!d) break;
        printf("  endpoint desc %d: addr=0x%02x attr=0x%02x\n", i, d->endpoint.bEndpointAddress,
               d->endpoint.bmAttributes);
        if ((d->endpoint.bEndpointAddress & 0x80) == 0 && (d->endpoint.bmAttributes & 3) == 3) {
            rc = usbd_open_pipe(dev, d, &pipe);
            printf("  usbd_open_pipe(OUT intr) rc=%d\n", rc);
            if (rc) pipe = NULL;
            break;
        }
    }
    if (!pipe) { puts("no usable OUT pipe"); done = 1; return; }

    struct usbd_urb *urb = usbd_alloc_urb(NULL);
    uint8_t *buf = usbd_alloc(64);
    for (int p = 0; p < 8; ++p) {
        uint32_t st = 0, len = 0;
        memset(buf, 0, 64);
        memcpy(buf, PATS[p], 8);
        printf(">>> PATTERN %d (feel for vibration)\n", p + 1);
        fflush(stdout);
        usbd_setup_interrupt(urb, URB_DIR_OUT, buf, 8);
        rc = usbd_io(urb, pipe, NULL, NULL, 1000);
        usbd_urb_status(urb, &st, &len);
        printf("    usbd_io rc=%d status=0x%08x len=%u\n", rc, st, len);
        usleep(1500000);
        memset(buf, 0, 64);
        usbd_setup_interrupt(urb, URB_DIR_OUT, buf, 8);
        usbd_io(urb, pipe, NULL, NULL, 1000);
        usleep(1000000);
    }
    done = 1;
}

static void removal(struct usbd_connection *c, usbd_device_instance_t *inst) { (void)c; (void)inst; }

int main(int argc, char **argv)
{
    static struct usbd_connection *conn;
    static usbd_funcs_t funcs = { 4, insertion, removal, NULL };
    usbd_device_ident_t ident = { USBD_CONNECT_WILDCARD, USBD_CONNECT_WILDCARD, USBD_CONNECT_WILDCARD,
                                  USBD_CONNECT_WILDCARD, USBD_CONNECT_WILDCARD };
    usbd_connect_parm_t parm;

    if (argc < 3) { fprintf(stderr, "usage: %s vid pid\n", argv[0]); return 1; }
    ident.vendor = (uint32_t)strtoul(argv[1], NULL, 16);
    ident.device = (uint32_t)strtoul(argv[2], NULL, 16);
    memset(&parm, 0, sizeof(parm));
    parm.vusb = USB_VERSION;
    parm.vusbd = USBD_VERSION;
    parm.ident = &ident;
    parm.funcs = &funcs;
    parm.connect_wait = USBD_CONNECT_WAIT;
    int rc = usbd_connect(&parm, &conn);
    printf("usbd_connect rc=%d\n", rc);
    if (rc) return 1;
    for (int i = 0; i < 400 && !done; ++i) usleep(100000);
    return 0;
}
