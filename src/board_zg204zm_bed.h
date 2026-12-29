/********************************************************************************************************
 * @file    board_zg204zm_bed.h
 *
 * @brief   Tuya ZG-204ZM (TS0601 _TZE200_juzago6i) PIR + Skyrelay RC2412FR 24GHz mmWave radar,
 *          bed occupancy firmware (bed_logic.c).
 *
 *******************************************************************************************************/
#ifndef _BOARD_ZG204ZM_BED_H_
#define _BOARD_ZG204ZM_BED_H_

#include "version_cfg.h"

#if (BOARD == BOARD_ZG204ZM_BED)

/* Pin assignments, measured on a Tuya TS0601 _TZE200_juzago6i PCB (TLSR8258F512ET32, QFN32 pin numbers):
   pin 3  GPIO_PA0 - Radar OUT ("O", presence, active HIGH)
   pin 5  GPIO_PA7 - SWS (debug / flash)
   pin 6  GPIO_PB1 - Radar UART TX (MCU TX -> radar R, 115200 8N1)
   pin 16 GPIO_PB6 - Illuminance sensor (ADC), raw voltage test (USE_BED_LIGHT)
   pin 17 GPIO_PB7 - Radar UART RX (MCU RX <- radar T)
   pin 21 GPIO_PC1 - PIR motion input (Active HIGH)
   pin 23 GPIO_PC3 - KEY / Button (Active LOW)
   pin 32 GPIO_PD3 - LED (Active LOW assumed, as on the other ZG-204 boards)
   No radar power switch found: the radar is always powered and runs its own low power cycle
   (AT+FTIME / AT+STIME of the stock firmware).
*/

#define DEV_SERVICES (SERVICE_ZIGBEE | SERVICE_OTA | SERVICE_PIR | SERVICE_LED)

#define USE_BED_LOGIC		1
#define USE_RC2412_CMDS		1	// radar RC2412FR: command set of the Tuya stock firmware

#define BLE_MODEL_STR		"ZG-204ZM-bed"
#define BLE_MAN_STR			"ZigbeeTLc"

#define ZCL_BASIC_MFG_NAME     {9,'Z','i','g','b','e','e','T','L','c'} // ZigbeeTLc
#define ZCL_BASIC_MODEL_ID	   {12,'Z','G','-','2','0','4','Z','M','-','b','e','d'} // ZG-204ZM-bed
#define PRESENCE_MODEL_ID	   {17,'Z','G','-','2','0','4','Z','M','-','p','r','e','s','e','n','c','e'} // ZG-204ZM-presence

/* PRESENCE mode (two short button presses while joining, one = back to BED, see bed_logic.c): room presence up to ~5 m.
 * Same radar and state logic as BED, with these defaults; the PIR is not used. Not tested on hardware yet. */
#define PRES_ZONE2_M_THRES		10	// zone 2 (2-5 m) motion: factory value of the radar per Docs/radar AT commands.txt
#define PRES_ZONE2_S_THRES		6	// zone 2 (2-5 m) still: same source (upstream ZG-204ZS: 4)
#define PRES_LEAVE_SEC			45	// + ~10 s radar hold + 3 s check = ~60 s from leaving to "unoccupied"
#define PRES_CONFIRM			0	// no extra check, no 2 min verification: they are for a sleeper
#define PRES_VERIFY_MIN			0

// Bed logic defaults
#define DEF_BED_HEARTBEAT_MIN	30	// minutes: radar check in IN_BED without PIR activity
#define DEF_BED_SETTLE_SEC		0	// radar always on: no warm-up needed
#define DEF_BED_SAMPLE_SEC		3	// seconds watching OUT
#define DEF_BED_CONFIRM			1	// extra checks before IN_BED -> OFF_BED
#define DEF_BED_LEAVE_SEC		30	// IN_BED: radar OUT low this long before the OFF_BED check (0x5127);
									// a still sleeper drops out of the radar for a while (2026-12-15)
#if RADAR_STRESS_TEST
#define DEF_VERIFY_MIN			0	// test build: the stress test sends the verification sequences itself
#else
#define DEF_VERIFY_MIN			2	// min (0x5129): OFF_BED only after 2 min without confirmed presence at verify thresholds
#endif
#define DEF_VERIFY_TH_AUTO		0	// 0x512A: 0 = calibration empty value + 1, uncalibrated DEF_VERIFY_TH
#define DEF_VERIFY_TH			9	// R1TH while verifying, uncalibrated unit (0x50F6: empty-bed limit 8)
#define DEF_VERIFY_HITS			5	// 0x512B: OUT high in 5 of the 1 s samples of 30 s = presence
#define DEF_BED_REJOIN_MIN		15	// after OFF_BED: radar presence -> check at once for this long (0x5128)
#define DEF_BED_RADAR_ONLY		1	// radar presence starts the quiet timer too: works without the PIR
#define DEF_BED_RADAR_HOLD_SEC	10	// AT+HOLD: radar OUT falls 10 s after the last detection (0x5118)
#define DEF_RADAR_FTIME			500	// AT+FTIME ms, stock value (0x5116)
#define DEF_RADAR_STIME			1000	// AT+STIME ms (0x5117): empty-room scan period; stock 200 ms = ~5x current in an empty room, 1000 tested OK 2026-12-15
#define DEF_RADAR_R1			0	// AT+R1 (0x5119), 0 = not sent: radar keeps its own range. 250 in v0145 stopped the
										// detection on 0x50F6 (2026-12-20): unit/format of AT+R1 unknown
#define DEF_RADAR_ONTH			1	// AT+ONTH, stock value (0x511A)
#define DEF_RADAR_RESET			0	// AT+RESET at the end: off, not in the stock firmware (0x511B)
#define DEF_MOTION_LED			0	// no LED blink on motion in the bedroom

// Battery & RF Power
#define USE_BATTERY 	BATTERY_2AAA

#define USE_REMOTE_ONOFF	1

// DISPLAY
#define	USE_DISPLAY			0

// KEY, BUTTON
#define BUTTON1				GPIO_PC3
#define BUTTON1_ON			0
#define PC3_INPUT_ENABLE	1
#define PC3_DATA_OUT		0
#define PC3_OUTPUT_ENABLE	0
#define PC3_FUNC			AS_GPIO
#define PULL_WAKEUP_SRC_PC3 PM_PIN_PULLUP_10K

// LED
#define USE_BLINK_LED		1
#define PAIRING_WINDOW_SEC	46	// (40 s joining after PAIRING_CHOICE_MS) after a factory reset: LED blinks, no sleep, joining until joined or 40 s; then no joining until a button press
#define PAIRING_CHOICE_MS	6000	// start of the window: no joining yet, time for the mode choice (1 or 2 presses); the
										// coordinator reads the model name right after the join
#define LED_ON				0
#define LED_OFF				1
#define GPIO_LED			GPIO_PD3
#define PD3_FUNC	  		AS_GPIO
#define PD3_OUTPUT_ENABLE	1
#define PD3_INPUT_ENABLE	1
#define PD3_DATA_OUT		LED_OFF

// I2C
#define	USE_I2C_DRV			I2C_DRV_NONE

// PIR
#define DEF_OCCUPANCY_DELAY		60	// sec: PIR quiet time before a radar check
#define DEF_OCCUPANCY_THRES		5	// radar sensitivity (1..10)

#define GPIO_PIR			GPIO_PC1
#define PIR_ON				1
#define PC1_FUNC			AS_GPIO
#define PC1_OUTPUT_ENABLE	0
#define PC1_INPUT_ENABLE	1
#define PULL_WAKEUP_SRC_PC1	PM_PIN_PULLDOWN_100K	// PIR often not populated on this PCB: no floating input

// RC2412 Default Zone Thresholds: only the bed (zone 1, 0-2 m) should count
#define DEF_RC2417_ZONE1_M_THRES	14	// Zone 1 (0-2m) Motion threshold (0..99)
#define DEF_RC2417_ZONE1_S_THRES	12	// Zone 1 (0-2m) Still threshold (0..99): 2 = false presence, 30 = misses a person (tested)
#define DEF_RC2417_ZONE2_M_THRES	99	// Zone 2 (2-5m) Motion threshold (0..99)
#define DEF_RC2417_ZONE2_S_THRES	99	// Zone 2 (2-5m) Still threshold (0..99)
#define DEF_RC2417_ZONE3_M_THRES	99	// Zone 3 (5-10m) Motion threshold (0..99)
#define DEF_RC2417_ZONE3_S_THRES	99	// Zone 3 (5-10m) Still threshold (0..99)
#define DEF_RC2417_TRITH			2	// as the stock firmware
#define DEF_RC2417_ENABLE			1

// RC2412 mmWave Radar (no power switch: RC2417_PWR_PIN not defined = always powered)
#if RADAR_PWR_FET
/* Test (stress build, user's mod 2026-12-23): P-FET in the radar's supply, gate on pin 22 = PC2, active LOW
 * (0 = radar on). gpio_init() runs at every wake-up, so the defaults here are the ON state; the internal
 * 100k pull-down holds the gate low while the MCU sleeps (needs an external gate pull-up >= 1 MOhm). */
#define RC2417_PWR_PIN		GPIO_PC2
#define PC2_FUNC			AS_GPIO
#define PC2_OUTPUT_ENABLE	1
#define PC2_INPUT_ENABLE	0
#define PC2_DATA_OUT		0
#define PULL_WAKEUP_SRC_PC2	PM_PIN_PULLDOWN_100K
#endif
#define USE_SENSOR_RC2417	1

// Radar Digital OUT: PA0 (1 = Presence detected, 0 = Clear)
#define RC2417_OUT_PIN		GPIO_PA0
#define PA0_FUNC			AS_GPIO
#define PA0_OUTPUT_ENABLE	0
#define PA0_INPUT_ENABLE	1
#define PULL_WAKEUP_SRC_PA0	PM_PIN_PULLDOWN_100K

// Radar UART Pins: PB1 (TX) and PB7 (RX)
#define RC2417_UART_TX_PIN	GPIO_PB1
#define PB1_FUNC			AS_GPIO
#define PB1_OUTPUT_ENABLE	1
#define PB1_INPUT_ENABLE	1
#define PB1_DATA_OUT		1
#define PULL_WAKEUP_SRC_PB1	PM_PIN_PULLUP_10K

#define RC2417_UART_RX_PIN	GPIO_PB7
#define PB7_FUNC			AS_GPIO
#define PB7_OUTPUT_ENABLE	0
#define PB7_INPUT_ENABLE	1
#define PULL_WAKEUP_SRC_PB7	PM_PIN_PULLUP_10K

// Illuminance sensor on PB6 (pin 16): raw ADC test, no power switch known (always powered)
#define USE_SENSOR_LX		0
#define init_sensor()
#define USE_BED_LIGHT		1	// bed_logic: Illuminance cluster 0x0400 measuredValue = PB6 voltage in mV / 10
#define ZCL_ILLUMINANCE_MEASUREMENT_SUPPORT	1
#define GPIO_LIGHT_ADC		GPIO_PB6
#define SHL_ADC_LIGHT		B6P
#define DEF_LIGHT_INTERVAL	600	// s (0x511C): measure every 10 min, sent only on a change > 10 %
#define DEF_LIGHT_ON_OCC	1	// 0x511D

// VBAT
#define SHL_ADC_VBAT		C5P // see in adc.h ADC_InputPchTypeDef
#define GPIO_VBAT			GPIO_PC5
#define PC5_INPUT_ENABLE	0
#define PC5_DATA_OUT		1
#define PC5_OUTPUT_ENABLE	1
#define PC5_FUNC			AS_GPIO

// UART
#if ZBHCI_UART
	#error please configurate uart PIN!!!!!!
#endif

// DEBUG
#if UART_PRINTF_MODE
	#define	DEBUG_INFO_TX_PIN	    GPIO_SWS //print
#endif

#endif // (BOARD == BOARD_ZG204ZM_BED)
#endif // _BOARD_ZG204ZM_BED_H_
