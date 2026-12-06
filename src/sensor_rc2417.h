/**
 * @file sensor_rc2417.h
 * @brief Driver header for Skyrelay RC2417FR 24GHz mmWave radar sensor
 */

#ifndef _SENSOR_RC2417_H_
#define _SENSOR_RC2417_H_

#ifndef RC2417_PWR_PIN
#define RC2417_ALWAYS_ON	1	// no power switch on the board: radar always powered
#else
#define RC2417_ALWAYS_ON	0
#endif

void rc2417_init(void);
void rc2417_wake_and_start(void);
void rc2417_go_sleep(void);
u8 rc2417_read_out(void);
u8 rc2417_is_powered(void);
void rc2417_task(void);			// main loop: advances the configuration
u8 rc2417_busy(void);			// configuration running: no low power
void rc2417_cfg_changed(void);	// a setting changed: restart a running radar after 3 s
void rc2417_set_enable(void);

#endif // _SENSOR_RC2417_H_
