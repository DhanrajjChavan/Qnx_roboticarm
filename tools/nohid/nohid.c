/*
 * Dummy libhiddi.so for the QNX display service (screen) ONLY.
 *
 * screen has built-in HID handling: it attaches to every keyboard, mouse and GAMEPAD, which takes the
 * gamepad reports away from servotest (the arm stops responding) and makes screen crash when a pad
 * disconnects. screen loads "libhiddi.so" at start-up; armui.sh and post_startup.sh start screen with
 * LD_LIBRARY_PATH=/data/home/qnxuser/nohid so it finds this file instead. Every call fails with ENODEV,
 * so screen runs without input devices. servotest keeps using the real /usr/lib/libhiddi.so.
 *
 * Build: qcc -Vgcc_ntoaarch64le -Wall -shared -fPIC -Wl,-soname,libhiddi.so.1 -o libhiddi.so nohid.c
 */
#include <errno.h>
#include <stddef.h>

#define FAIL(name) int name(void) { errno = ENODEV; return ENODEV; }

FAIL(hidd_connect)
FAIL(hidd_disconnect)
FAIL(hidd_server_info)
FAIL(hidd_device_lookup)
FAIL(hidd_device_reset)
FAIL(hidd_button_list_diff)
FAIL(hidd_button_list_same)
FAIL(hidd_collection_usage)
FAIL(hidd_get_all_buttons)
FAIL(hidd_get_buttons)
FAIL(hidd_get_collections)
FAIL(hidd_get_idle)
FAIL(hidd_get_indexed_string)
FAIL(hidd_get_interface_string)
FAIL(hidd_get_manufacturer_string)
FAIL(hidd_get_num_props)
FAIL(hidd_get_product_string)
FAIL(hidd_get_protocol)
FAIL(hidd_get_report)
FAIL(hidd_get_report_instance)
FAIL(hidd_get_report_props)
FAIL(hidd_get_scaled_usage_value)
FAIL(hidd_get_serial_number_string)
FAIL(hidd_get_signed_usage_value)
FAIL(hidd_get_usage_value)
FAIL(hidd_get_usage_value_index)
FAIL(hidd_num_buttons)
FAIL(hidd_num_values)
FAIL(hidd_report_attach)
FAIL(hidd_report_collection)
FAIL(hidd_report_desc)
FAIL(hidd_report_detach)
FAIL(hidd_report_len)
FAIL(hidd_reports_detach)
FAIL(hidd_send_report)
FAIL(hidd_set_buttons)
FAIL(hidd_set_idle)
FAIL(hidd_set_protocol)
FAIL(hidd_set_usage_value)

void *hidd_device_lookup_instance(void) { errno = ENODEV; return NULL; }
void *hidd_report_extra(void) { errno = ENODEV; return NULL; }
