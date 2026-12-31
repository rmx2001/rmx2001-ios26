/*
 * Minimal sys/redwood_input.h compatibility header bridging RMX2001 MT6785T
 * drivers (redwood_nvt.c, redwood_mtkkeys.c) onto IOS-26-Hot's SweetHID layer.
 */
#ifndef _SYS_REDWOOD_INPUT_H
#define _SYS_REDWOOD_INPUT_H

#include <stdint.h>

#define REDWOOD_TOUCH_DOWN         1u
#define REDWOOD_TOUCH_MOVE         2u
#define REDWOOD_TOUCH_UP           3u
#define REDWOOD_BUTTON_DOWN        4u
#define REDWOOD_BUTTON_UP          5u

#define REDWOOD_BUTTON_LOCK        0u /* maps to sweet_hid_key(0, ...) = Power */
#define REDWOOD_BUTTON_VOLUME_UP   1u /* maps to sweet_hid_key(1, ...) = VolUp */
#define REDWOOD_BUTTON_VOLUME_DOWN 2u /* maps to sweet_hid_key(2, ...) = VolDown */
#define REDWOOD_BUTTON_HOME        3u /* maps to sweet_hid_key(3, ...) = Home */

extern void redwood_touch_post(uint32_t kind, uint32_t which, uint32_t x, uint32_t y);

#endif /* _SYS_REDWOOD_INPUT_H */
