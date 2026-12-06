/**
 * @file bed_logic.h
 * @brief Bed occupancy logic for ZG-204ZM (PIR + RC24xx mmWave radar), battery friendly.
 */
#ifndef _BED_LOGIC_H_
#define _BED_LOGIC_H_

#if USE_BED_LOGIC

/* Occupancy attribute (0x0406/0x0000) bits in bed mode */
#define BED_OCC_IN_BED		0x01	// Bit 0: someone is in bed (the only bit that changes the reported state)

void task_pir(void);			// main loop: PIR edges, measurement phases (replaces sensor_pir.c)
void bed_cfg_changed(void);		// a bed setting was written

#endif // USE_BED_LOGIC
#endif // _BED_LOGIC_H_
