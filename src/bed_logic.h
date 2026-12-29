/**
 * @file bed_logic.h
 * @brief Bed occupancy logic for ZG-204ZM (PIR + RC24xx mmWave radar), battery friendly.
 */
#ifndef _BED_LOGIC_H_
#define _BED_LOGIC_H_

#if USE_BED_LOGIC

/* Occupancy attribute (0x0406/0x0000) bits in bed mode */
#define BED_OCC_IN_BED		0x01	// Bit 0: someone is in bed
#define BED_OCC_DBG_PIR		0x02	// Bit 1: PIR level, only with the debug attribute (0x5114)
#define BED_OCC_DBG_RADAR	0x04	// Bit 2: radar OUT level, only with the debug attribute

void task_pir(void);			// main loop: PIR edges, measurement phases (replaces sensor_pir.c)
void bed_cfg_changed(void);		// a bed setting was written
void bed_button_report(void);
void bed_onoff_cmd(void);
void bed_aps_cnf(u16 cluster, u8 status);	// APS data confirm of endpoint 1
void bed_pair_start(void);		// pairing window opened: BED unless two short presses follow
void bed_joined(void);			// joined: the chosen mode is stored, a new device's radar is configured now
void bed_cfg_report(u32 ms);	// send all 0x0406 settings 'ms' from now
void bed_button_press(void);	// every button press: 3 short ones start the radar calibration		// On/Off command received: answer with the bed state	// button press: send the occupancy attribute, also without a reporting setup

#endif // USE_BED_LOGIC
#endif // _BED_LOGIC_H_
