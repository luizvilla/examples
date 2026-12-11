/*
 * Copyright (c) 2026 OwnTech.
 *
 * SPDX-License-Identifier: LGPL-2.1
 */

/**
 * @file sensors_objects.cpp
 * @brief The board's calibration over ThingSet, written by hand (it calls
 *        functions, which data_objects.yaml cannot express):
 *
 *  - `Sensors/<name>` for each Twist sensor OwnStudio calibrates:
 *    `rGain`, `rOffset` (in use), `rDefaultGain`, `rDefaultOffset` (the
 *    devicetree's), `rOrigin` (devicetree, factory, user or unknown), `rDate`
 *    (ISO date, empty when unknown), `rStatus` (a sentence), and `wGain`,
 *    `wOffset`, `wDate` to write before `!Sensors/<name>/xStore`, which
 *    stores them with origin "user"; `!Sensors/<name>/xForget` erases the
 *    stored calibration. Both are refused while the converter is not idle,
 *    and take effect at the next restart (Core applies a stored calibration
 *    at boot, after checking it was made for this sensor).
 *  - `Converter/wDuty`: the duty cycle used in mode 2 (open loop, the
 *    control loop off), for calibration points.
 *  - `!Device/xReset`: restart the board.
 *
 * It needs Core's calibration metadata (shield.sensors.getCalibrationStatus
 * and the rest: Core-staging, feat/calibration-metadata).
 */

#include <math.h>
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>

#include "ShieldAPI.h"
#include "SpinAPI.h"

#include "sensors_objects.h"

/* Defined in main.cpp */
extern uint8_t mode;

float32_t open_loop_duty = 0.0f;

#define SENSOR_OBJECT_COUNT 6
#define DATE_SIZE    11   /* "2026-12-11" and its NUL */
#define ORIGIN_SIZE  11
#define STATUS_SIZE  80

typedef struct
{
	sensor_t name;
	/* Read before each read of the group */
	float32_t gain, offset, default_gain, default_offset;
	char origin[ORIGIN_SIZE];
	char date[DATE_SIZE];
	char status[STATUS_SIZE];
	/* Written before xStore */
	float32_t w_gain, w_offset;
	char w_date[DATE_SIZE];
	bool staged;
	/* What happened since boot */
	bool stored, forgotten;
} sensor_object_t;

static sensor_object_t objects[SENSOR_OBJECT_COUNT] = {
	{.name = V1_LOW}, {.name = V2_LOW}, {.name = V_HIGH},
	{.name = I1_LOW}, {.name = I2_LOW}, {.name = I_HIGH},
};

/* --- dates: Core keeps seconds since 1970 (UTC), OwnStudio an ISO date ---- */

/* Days since 1970-01-01 of a civil date (H. Hinnant's algorithm). */
static int64_t days_from_civil(int64_t y, unsigned m, unsigned d)
{
	y -= m <= 2;
	const int64_t era = (y >= 0 ? y : y - 399) / 400;
	const unsigned yoe = (unsigned)(y - era * 400);
	const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
	const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
	return era * 146097 + (int64_t)doe - 719468;
}

static void civil_from_days(int64_t z, int* y, unsigned* m, unsigned* d)
{
	z += 719468;
	const int64_t era = (z >= 0 ? z : z - 146096) / 146097;
	const unsigned doe = (unsigned)(z - era * 146097);
	const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
	const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
	const unsigned mp = (5 * doy + 2) / 153;
	*d = doy - (153 * mp + 2) / 5 + 1;
	*m = mp < 10 ? mp + 3 : mp - 9;
	*y = (int)(yoe + era * 400 + (*m <= 2));
}

/* Reads `count` digits at text; -1 if one is not a digit. */
static int digits(const char* text, int count)
{
	int value = 0;
	for (int i = 0 ; i < count ; i++)
	{
		if (text[i] < '0' || text[i] > '9') return -1;
		value = value * 10 + (text[i] - '0');
	}
	return value;
}

/* "YYYY-MM-DD" (or a longer ISO time, read to the day) to seconds; 0 when unreadable. */
static uint32_t date_to_seconds(const char* text)
{
	int y = digits(text, 4);
	if (y < 1970 || text[4] != '-' || text[7] != '-') return 0;
	int m = digits(text + 5, 2), d = digits(text + 8, 2);
	if (m < 1 || m > 12 || d < 1 || d > 31) return 0;
	return (uint32_t)(days_from_civil(y, (unsigned)m, (unsigned)d) * 86400);
}

static void put_digits(char* out, unsigned value, int count)
{
	for (int i = count - 1 ; i >= 0 ; i--)
	{
		out[i] = (char)('0' + value % 10);
		value /= 10;
	}
}

static void seconds_to_date(uint32_t seconds, char* out)
{
	if (seconds == 0)
	{
		out[0] = '\0';
		return;
	}
	int y;
	unsigned m, d;
	civil_from_days(seconds / 86400, &y, &m, &d);
	put_digits(out, (unsigned)y, 4);
	out[4] = '-';
	put_digits(out + 5, m, 2);
	out[7] = '-';
	put_digits(out + 8, d, 2);
	out[10] = '\0';
}

/* --- the group, refreshed before each read ------------------------------ */

static const char* origin_text(calibration_status_t status, calibration_origin_t origin)
{
	if (!calibration_status_applied(status)) return "devicetree";
	if (origin == CALIBRATION_ORIGIN_FACTORY) return "factory";
	if (origin == CALIBRATION_ORIGIN_USER)    return "user";
	return "unknown";
}

static const char* status_text(const sensor_object_t* o, calibration_status_t status)
{
	if (o->stored)    return "stored: in use after a restart";
	if (o->forgotten) return "erased: the devicetree's in use after a restart";
	switch (status)
	{
		case CALIBRATION_STORED:
			return "in use";
		case CALIBRATION_STORED_NO_METADATA:
			return "in use, no metadata: probably the factory's";
		case CALIBRATION_SENSOR_MISMATCH:
			return "made for another sensor: the devicetree's in use";
		case CALIBRATION_OTHER_VERSION:
			return "another Core version's: the devicetree's in use";
		case CALIBRATION_UNREADABLE:
			return "unreadable: the devicetree's in use";
		case CALIBRATION_DEVICETREE:
		default:
			return "none stored: the devicetree's in use";
	}
}

static void refresh(sensor_object_t* o)
{
	o->gain           = shield.sensors.retrieveStoredParameterValue(o->name, gain);
	o->offset         = shield.sensors.retrieveStoredParameterValue(o->name, offset);
	o->default_gain   = shield.sensors.getDefaultParameterValue(o->name, gain);
	o->default_offset = shield.sensors.getDefaultParameterValue(o->name, offset);
}

/* What was in use at boot: a store changes Core's status, not the conversion. */
static calibration_status_t boot_status[SENSOR_OBJECT_COUNT];
static calibration_origin_t boot_origin[SENSOR_OBJECT_COUNT];
static uint32_t boot_date[SENSOR_OBJECT_COUNT];

static void refresh_index(int k)
{
	sensor_object_t* o = &objects[k];
	refresh(o);
	strncpy(o->origin, origin_text(boot_status[k], boot_origin[k]), ORIGIN_SIZE - 1);
	if (calibration_status_applied(boot_status[k]))
	{
		seconds_to_date(boot_date[k], o->date);
	}
	else
	{
		o->date[0] = '\0';
	}
	/* After a store Core's status is the stored one, but the conversion keeps
	 * the calibration it had at boot until the restart: say what boot gave. */
	strncpy(o->status, status_text(o, boot_status[k]), STATUS_SIZE - 1);
}

void sensors_objects_init()
{
	for (int k = 0 ; k < SENSOR_OBJECT_COUNT ; k++)
	{
		sensor_object_t* o = &objects[k];
		boot_status[k] = shield.sensors.getCalibrationStatus(o->name);
		boot_origin[k] = shield.sensors.getCalibrationOrigin(o->name);
		boot_date[k]   = shield.sensors.getCalibrationDate(o->name);
		refresh_index(k);
		o->w_gain   = o->gain;
		o->w_offset = o->offset;
		strncpy(o->w_date, o->date, DATE_SIZE - 1);
		o->staged = false;
	}
}

/* --- functions ------------------------------------------------------------ */

static int32_t store(int k)
{
	sensor_object_t* o = &objects[k];
	if (mode != 0) return -1;            /* never write the memory while switching */
	if (!o->staged) return -2;           /* write wGain and wOffset first */

	/* Core stores the parameters in use: put the new ones in use for the
	 * store, then the old ones back, so the conversion changes at restart. */
	float32_t old_gain   = shield.sensors.retrieveStoredParameterValue(o->name, gain);
	float32_t old_offset = shield.sensors.retrieveStoredParameterValue(o->name, offset);
	shield.sensors.setConversionParametersLinear(o->name, o->w_gain, o->w_offset);
	int8_t ret = shield.sensors.storeParametersInMemory(o->name, CALIBRATION_ORIGIN_USER,
														date_to_seconds(o->w_date));
	shield.sensors.setConversionParametersLinear(o->name, old_gain, old_offset);

	o->staged = false;
	if (ret != 0) return -3;
	o->stored = true;
	o->forgotten = false;
	return 0;
}

static int32_t forget(int k)
{
	sensor_object_t* o = &objects[k];
	if (mode != 0) return -1;
	if (shield.sensors.forgetParametersInMemory(o->name) != 0) return -3;
	o->forgotten = true;
	o->stored = false;
	return 0;
}

static void reboot_work_handler(struct k_work* work)
{
	ARG_UNUSED(work);
	sys_reboot(SYS_REBOOT_COLD);
}
static K_WORK_DELAYABLE_DEFINE(reboot_work, reboot_work_handler);

static void device_reset()
{
	/* Later, so the answer leaves before the board restarts */
	k_work_schedule(&reboot_work, K_MSEC(100));
}

/* --- ThingSet ------------------------------------------------------------ */

#if defined(CONFIG_THINGSET)

#include <thingset.h>

#define ID_ROOT        0x00
#define ID_DEVICE      0x04     /* Core's Device group (owntech_communication) */
#define ID_CONVERTER   0x06     /* data_objects.yaml */
#define ID_SENSORS     0x09
#define SUBSET_SER     (1U << 0)

THINGSET_ADD_ITEM_FLOAT(ID_CONVERTER, 0x63, "wDuty", &open_loop_duty, 4, THINGSET_ANY_RW, SUBSET_SER);
THINGSET_ADD_FN_VOID(ID_DEVICE, 0x44, "xReset", &device_reset, THINGSET_ANY_RW);

THINGSET_ADD_GROUP(ID_ROOT, ID_SENSORS, "Sensors", THINGSET_NO_CALLBACK);

/* IDs are pasted (ThingSet builds names from them): group 0x9k, items 0x9k0 to 0x9kB */
#define SENSOR_GROUP(k, NAME)                                                                          \
	static void sensor_cb_##k(enum thingset_callback_reason reason)                                    \
	{                                                                                                  \
		if (reason == THINGSET_CALLBACK_PRE_READ) refresh_index(k);                                    \
		if (reason == THINGSET_CALLBACK_POST_WRITE) objects[k].staged = true;                          \
	}                                                                                                  \
	static int32_t store_##k(void) { return store(k); }                                               \
	static int32_t forget_##k(void) { return forget(k); }                                             \
	THINGSET_ADD_GROUP(ID_SENSORS, 0x9 ## k, NAME, &sensor_cb_##k);                                    \
	THINGSET_ADD_ITEM_FLOAT(0x9 ## k, 0x9 ## k ## 0, "rGain", &objects[k].gain, 6,              \
							THINGSET_ANY_R, SUBSET_SER);                                               \
	THINGSET_ADD_ITEM_FLOAT(0x9 ## k, 0x9 ## k ## 1, "rOffset", &objects[k].offset, 4,          \
							THINGSET_ANY_R, SUBSET_SER);                                               \
	THINGSET_ADD_ITEM_FLOAT(0x9 ## k, 0x9 ## k ## 2, "rDefaultGain", &objects[k].default_gain,  \
							6, THINGSET_ANY_R, SUBSET_SER);                                            \
	THINGSET_ADD_ITEM_FLOAT(0x9 ## k, 0x9 ## k ## 3, "rDefaultOffset",                          \
							&objects[k].default_offset, 4, THINGSET_ANY_R, SUBSET_SER);                \
	THINGSET_ADD_ITEM_STRING(0x9 ## k, 0x9 ## k ## 4, "rOrigin", objects[k].origin,             \
							 ORIGIN_SIZE, THINGSET_ANY_R, SUBSET_SER);                                 \
	THINGSET_ADD_ITEM_STRING(0x9 ## k, 0x9 ## k ## 5, "rDate", objects[k].date, DATE_SIZE,      \
							 THINGSET_ANY_R, SUBSET_SER);                                              \
	THINGSET_ADD_ITEM_STRING(0x9 ## k, 0x9 ## k ## 6, "rStatus", objects[k].status,             \
							 STATUS_SIZE, THINGSET_ANY_R, SUBSET_SER);                                 \
	THINGSET_ADD_ITEM_FLOAT(0x9 ## k, 0x9 ## k ## 7, "wGain", &objects[k].w_gain, 6,            \
							THINGSET_ANY_RW, SUBSET_SER);                                              \
	THINGSET_ADD_ITEM_FLOAT(0x9 ## k, 0x9 ## k ## 8, "wOffset", &objects[k].w_offset, 4,        \
							THINGSET_ANY_RW, SUBSET_SER);                                              \
	THINGSET_ADD_ITEM_STRING(0x9 ## k, 0x9 ## k ## 9, "wDate", objects[k].w_date, DATE_SIZE,    \
							 THINGSET_ANY_RW, SUBSET_SER);                                             \
	THINGSET_ADD_FN_INT32(0x9 ## k, 0x9 ## k ## A, "xStore", &store_##k, THINGSET_ANY_RW);     \
	THINGSET_ADD_FN_INT32(0x9 ## k, 0x9 ## k ## B, "xForget", &forget_##k, THINGSET_ANY_RW);

SENSOR_GROUP(0, "V1_LOW")
SENSOR_GROUP(1, "V2_LOW")
SENSOR_GROUP(2, "V_HIGH")
SENSOR_GROUP(3, "I1_LOW")
SENSOR_GROUP(4, "I2_LOW")
SENSOR_GROUP(5, "I_HIGH")

#endif /* CONFIG_THINGSET */
