/* OLED settings menu tables, expanded from shared/settings_params.def.
 * Pure data: no hardware or settings state. */
#include "display_internal.h"
#include "settings.h"

#define MENU_TYPE_INT   PT_INT
#define MENU_TYPE_FLOAT PT_FLOAT
#define MENU_TYPE_BOOL  PT_BOOL
/* uint8_t enums are 0/1 switches today; shown as ON/OFF. */
#define MENU_TYPE_U8    PT_BOOL

#define MENU_IS_SWITCH_INT   0
#define MENU_IS_SWITCH_FLOAT 0
#define MENU_IS_SWITCH_BOOL  1
#define MENU_IS_SWITCH_U8    1

/* An ON/OFF entry can only toggle 0 <-> 1. */
#define SETTINGS_PARAM(key, field, type, lo, hi, ...)                                     \
	_Static_assert(!MENU_IS_SWITCH_##type || ((lo) == 0 && (hi) == 1),                \
		       #key ": ON/OFF menu entry needs range 0..1");
#include "../shared/settings_params.def"

const struct param_desc params[PARAM_COUNT] = {
#define SETTINGS_PARAM(key, field, type, lo, hi, def, step, step_fast, scale, oled, ...)  \
	{#key, oled, MENU_TYPE_##type, (float)(step), (float)(step_fast),               \
	 (float)((lo) * (scale)), (float)((hi) * (scale)),                               \
	 offsetof(struct car_settings, field), (float)(scale)},
#include "../shared/settings_params.def"
};

const struct param_group groups[GROUP_COUNT] = {
#define SETTINGS_GROUP_BEGIN(id, name, icon)                                             \
	{name, MENU_BEGIN_##id, MENU_END_##id - MENU_BEGIN_##id},
#define SETTINGS_PARAM(key, ...)
#include "../shared/settings_params.def"
};
