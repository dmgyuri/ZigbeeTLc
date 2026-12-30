/**
 * @file sensor_rc2417.h
 * @brief Driver header for Skyrelay RC2417FR 24GHz mmWave radar sensor
 */

#ifndef _SENSOR_RC2417_H_
#define _SENSOR_RC2417_H_

#if !defined(RC2417_PWR_PIN) || RADAR_PWR_FET
#define RC2417_ALWAYS_ON	1	// no power switch on the board (or the test FET only for restarts): radar always powered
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
#if USE_BED_LOGIC
u8 rc2417_cfg_running(void);	// a configuration is being sent
void rc2417_release(void);		// joined: do the boot configuration held back while unpaired
void rc2417_cal_set(u8 th, u8 mth);	// calibration step: zone 1 thresholds, fast timing
void rc2417_cal_end(void);		// calibration over: normal configuration
void rc2417_verify_set(u8 on, u8 th, u8 mth);	// OFF_BED verification: sensitive zone 1, fast scan
extern u8 rc2417_r1_ack;		// AT+R1 reply: 0 not sent, 1 OK, 2 no OK
extern u8 rc2417_fault;			// 1 = the radar did not answer
extern u8 rc2417_recover_step;	// recovery step that brought it back: 1 AT+RESET, 2 BREAK, 3 configuration, 255 none
#if RADAR_STRESS_TEST
extern u8 rc2417_stress_mode;	// 1..11, see sensor_rc2417.c
u8 rc2417_uart_kept(void);	// mode 9: UART on, stay awake
extern u16 rc2417_run_missing, rc2417_run_recovered;
extern u16 rc2417_off_ms;	// power-cycle off time (test FET)
void rc2417_power_cycle(void);
u8 rc2417_cfg_try(void);	// try (1..3) of the last configuration	// power off rc2417_off_ms, then full configuration (up to 3 times while silent)	// modes 10/11: "RUN" missing / restored by the recovery
void rc2417_stress_seq(u8 alt);
void rc2417_rx_tail(u8 *zstr, u8 max);	// last received bytes as ZCL string
#endif
#if RADAR_PWR_FET && !RADAR_STRESS_TEST
extern u16 rc2417_pc_count;		// power-cycles for a fault
u8 rc2417_listen_start(void);	// passive 6 s listen while measuring (a hung radar writes "RUN"); 0 = busy
u8 rc2417_fet_restart(void);	// preventive power-cycle + configuration; 0 = busy
#endif
u8 rc2417_probe(void);			// "AT" health check, 0 = radar busy (try later)
#endif

#endif // _SENSOR_RC2417_H_
