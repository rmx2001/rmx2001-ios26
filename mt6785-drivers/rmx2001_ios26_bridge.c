/*
 * RMX2001 (MT6785T) bridge into IOS-26-Hot (xnu-12377.121.6) SweetHID input.
 * Converts normalized 0..65535 coordinates from redwood_nvt.c back to native
 * 1080x2400 pixels expected by SweetHIDTouch, and forwards MT6359/GPIO60 keys
 * to SweetHIDButtons.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <stdbool.h>
#include <stdint.h>
#include <libkern/libkern.h>
#include <sys/systm.h>
#include "redwood_input_compat.h"

extern void sweet_hid_touch(int finger, int down, int x, int y);
extern void sweet_hid_key(int key, int down);

#define RMX2001_PANEL_W 1080u
#define RMX2001_PANEL_H 2400u

void
redwood_keep(const char *format, ...)
{
	(void)format;
}

bool
redwood_mali_ready(void)
{
	return false;
}

void
loader_return_request(void)
{
	/* Hook into mtkloader warm-return trampoline once staged on xnu-12377. */
}

void
redwood_touch_post(uint32_t kind, uint32_t which, uint32_t x, uint32_t y)
{
	if (kind == REDWOOD_TOUCH_DOWN || kind == REDWOOD_TOUCH_MOVE || kind == REDWOOD_TOUCH_UP) {
		int px = (int)((x * (RMX2001_PANEL_W - 1u)) / 65535u);
		int py = (int)((y * (RMX2001_PANEL_H - 1u)) / 65535u);
		sweet_hid_touch((int)which, kind != REDWOOD_TOUCH_UP, px, py);
		return;
	}
	if (kind == REDWOOD_BUTTON_DOWN || kind == REDWOOD_BUTTON_UP) {
		sweet_hid_key((int)which, kind == REDWOOD_BUTTON_DOWN);
	}
}
#endif /* ARM64_BOARD_CONFIG_SWEET */
