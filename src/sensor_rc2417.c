/**
 * @file sensor_rc2417.c
 * @brief Driver implementation for Skyrelay RC2417FR 24GHz mmWave radar
 *        Features power gating via A19T P-MOSFET and UART AT commands.
 */

#include "tl_common.h"
#if USE_SENSOR_RC2417
#include "app_main.h"
#include "sensor_rc2417.h"
#if USE_BED_LOGIC
#include "zb_api.h"
#endif

_attribute_data_retention_ static u8 s_rc2417_powered = 0;

#ifndef RC2417_PWR_PIN
/* No power switch on the board: the radar is always powered (it runs its own low power cycle).
 * "Power on" only marks it ready; "off" keeps it running, a restart just configures it again. */
static void rc2417_power_on_hw(void) {
	s_rc2417_powered = 1;
}
static void rc2417_power_off_hw(void) {
}
#else
static void rc2417_power_on_hw(void) {
	gpio_set_func(RC2417_PWR_PIN, AS_GPIO);
	gpio_set_output_en(RC2417_PWR_PIN, 1);
	gpio_set_input_en(RC2417_PWR_PIN, 0);
	gpio_write(RC2417_PWR_PIN, 0); // Active LOW: 0 = Radar ON
#if RADAR_PWR_FET
	gpio_setup_up_down_resistor(RC2417_UART_TX_PIN, PM_PIN_PULLUP_10K);	// UART lines idle high again
	gpio_setup_up_down_resistor(RC2417_UART_RX_PIN, PM_PIN_PULLUP_10K);
#endif
	gpio_setup_up_down_resistor(RC2417_PWR_PIN, PM_PIN_PULLDOWN_100K); // Maintain LOW across deep retention sleep
	s_rc2417_powered = 1;
	// the 150 ms for power stabilization & radar MCU boot are a state of the configuration below (non-blocking)
}

static void rc2417_power_off_hw(void) {
#if RADAR_PWR_FET
	/* no pull-ups on the radar's UART lines while it is off: they would feed it through its I/O pins */
	gpio_set_func(RC2417_UART_TX_PIN, AS_GPIO);
	gpio_set_output_en(RC2417_UART_TX_PIN, 0);
	gpio_setup_up_down_resistor(RC2417_UART_TX_PIN, PM_PIN_UP_DOWN_FLOAT);
	gpio_set_func(RC2417_UART_RX_PIN, AS_GPIO);
	gpio_set_output_en(RC2417_UART_RX_PIN, 0);
	gpio_setup_up_down_resistor(RC2417_UART_RX_PIN, PM_PIN_UP_DOWN_FLOAT);
#endif
	gpio_set_func(RC2417_PWR_PIN, AS_GPIO);
	gpio_set_output_en(RC2417_PWR_PIN, 1);
	gpio_set_input_en(RC2417_PWR_PIN, 0);
	gpio_write(RC2417_PWR_PIN, 1); // Active LOW: 1 = Radar OFF
	gpio_setup_up_down_resistor(RC2417_PWR_PIN, PM_PIN_PULLUP_10K); // Maintain HIGH across deep retention sleep
	s_rc2417_powered = 0;
}
#endif

/* UART receive by DMA (drv_uart): the hardware FIFO holds only 4 bytes, and the main loop that reads the
 * replies can be busy for longer than 4 bytes take at 115200 baud (~0.35 ms). The DMA RX interrupt copies
 * each received burst into a ring buffer, which rc2417_task() reads at its leisure. */
#define RC2417_RX_DMA_LEN	64		// 4-byte length + data; radar lines are < 30 bytes
#define RC2417_RING_LEN		128		// power of 2
__attribute__((aligned(4))) static u8 s_rx_dma[RC2417_RX_DMA_LEN];
static u8 s_ring[RC2417_RING_LEN];
static volatile u8 s_ring_head, s_ring_tail;

static void rc2417_uart_rx_cb(void) {	// IRQ
	u32 n;
	memcpy(&n, s_rx_dma, 4);	// DMA writes the received length into the first 4 bytes
	if(n > RC2417_RX_DMA_LEN - 4)
		n = RC2417_RX_DMA_LEN - 4;
	for(u32 i = 0; i < n; i++) {
		u8 next = (s_ring_head + 1) & (RC2417_RING_LEN - 1);
		if(next == s_ring_tail)
			break;	// overflow: drop
		s_ring[s_ring_head] = s_rx_dma[4 + i];
		s_ring_head = next;
	}
	memset(s_rx_dma, 0, 4);
}

/* Next received byte, or -1 if none. */
#if RADAR_STRESS_TEST
/* Last bytes received from the radar (stress test: shows after what it hung), CR/LF as '|' */
#define RX_TAIL_LEN	32
static u8 s_rx_tail[RX_TAIL_LEN];
static u8 s_rx_tail_pos;
static void rx_tail_add(u8 c) {
	if(c == '\r')
		return;
	if(c == '\n')
		c = '|';
	else if(c < ' ' || c > '~')
		c = '?';
	s_rx_tail[s_rx_tail_pos] = c;
	s_rx_tail_pos = (s_rx_tail_pos + 1) % RX_TAIL_LEN;
}

/* ZCL char string (len + text, oldest first) of the last received bytes */
void rc2417_rx_tail(u8 *zstr, u8 max) {
	u8 n = 0;
	for(u8 i = 0; i < RX_TAIL_LEN && n < max; i++) {
		u8 c = s_rx_tail[(s_rx_tail_pos + i) % RX_TAIL_LEN];
		if(c)
			zstr[1 + n++] = c;
	}
	zstr[0] = n;
}
#endif

static int rc2417_uart_getc(void) {
	if(s_ring_tail == s_ring_head)
		return -1;
	u8 c = s_ring[s_ring_tail];
	s_ring_tail = (s_ring_tail + 1) & (RC2417_RING_LEN - 1);
#if RADAR_STRESS_TEST
	rx_tail_add(c);
#endif
	return c;
}

static void rc2417_uart_flush_rx(void) {
	s_ring_tail = s_ring_head;
}

#if RADAR_STRESS_TEST
u8 rc2417_stress_mode = 5;
/* Stress mode 9: the UART is switched on once and never off (PB1 stays a UART TX pin, the MCU stays
 * awake): tests whether switching the pins between sequences upsets the radar */
#define UART_KEEP()	(rc2417_stress_mode == 9)
static u8 s_uart_on;
/* Modes 10 / 11: AT only (as 1), and when "RUN" does not come within 8 s: AT+RESET (10) or AT+ONTH (11) at
 * once, then 8 s more for "RUN"; still none = fault (test stops) */
#define RUN_WATCH()	(rc2417_stress_mode >= 10 && rc2417_stress_mode <= 12)
u8 rc2417_uart_kept(void) {
	return UART_KEEP() && s_uart_on;
}
#endif

#if USE_BED_LOGIC
#if !RADAR_STRESS_TEST
/* v0154: after every configuration (boot, setting write, calibration step) "RUN" is awaited for 8 s; without
 * it the radar stays in command mode and does not measure (OUT frozen; stress test 2026-12-23). Then
 * AT+RESET at once (it brought "RUN" back in the stress test), 8 s more; still none = fault (0x512E). */
#define RUN_WATCH()	1
#endif
static u8 s_run_rec;	// AT+RESET sent for a missing "RUN"
u16 rc2417_run_missing, rc2417_run_recovered;
#endif

static void rc2417_uart_init(void) {
#if RADAR_STRESS_TEST
	if(UART_KEEP() && s_uart_on) {
		rc2417_uart_flush_rx();
		return;
	}
	s_uart_on = 1;
#endif
	reg_clk_en0 |= FLD_CLK0_UART_EN; // Enable UART peripheral clock
	uart_gpio_set(UART_TX_PB1, UART_RX_PB7);
	s_ring_head = s_ring_tail = 0;
	drv_uart_init(115200, s_rx_dma, sizeof(s_rx_dma), rc2417_uart_rx_cb);	// RX and TX by DMA
}

static void rc2417_uart_deinit(void) {
#if RADAR_STRESS_TEST
	if(UART_KEEP())
		return;
	s_uart_on = 0;
#endif
	dma_chn_irq_enable(FLD_DMA_CHN_UART_RX | FLD_DMA_CHN_UART_TX, 0);
	dma_chn_irq_status_clr(FLD_DMA_CHN_UART_RX | FLD_DMA_CHN_UART_TX);
	uart_dma_enable(0, 0);
	uart_reset();
	reg_clk_en0 &= ~FLD_CLK0_UART_EN; // Disable UART peripheral clock to conserve power
	gpio_set_func(RC2417_UART_TX_PIN, AS_GPIO);
	gpio_set_output_en(RC2417_UART_TX_PIN, 0);
	gpio_set_input_en(RC2417_UART_TX_PIN, 1);
	gpio_setup_up_down_resistor(RC2417_UART_TX_PIN, PM_PIN_PULLUP_10K);
	gpio_set_func(RC2417_UART_RX_PIN, AS_GPIO);
	gpio_set_output_en(RC2417_UART_RX_PIN, 0);
	gpio_set_input_en(RC2417_UART_RX_PIN, 1);
	gpio_setup_up_down_resistor(RC2417_UART_RX_PIN, PM_PIN_PULLUP_10K);
}

/* One command line "<cmd><val>\r\n" (val RC2417_NO_VAL: none) by DMA. Returns 0 if the driver had no buffer. */
#define RC2417_NO_VAL	0xffffffff
static u8 rc2417_uart_send_line(const char *cmd, u32 val) {
	char line[32];
	u32 n = 0;
	while(*cmd && n < sizeof(line) - 13)
		line[n++] = *cmd++;
	if(val != RC2417_NO_VAL) {
		char digits[10];
		u32 d = 0;
		do {
			digits[d++] = '0' + (val % 10);
			val /= 10;
		} while(val);
		while(d)
			line[n++] = digits[--d];
	}
	line[n++] = '\r';
	line[n++] = '\n';
	return drv_uart_tx_start((u8 *)line, n);
}

/* ---- radar configuration as a state machine, driven by rc2417_task() from the main loop ----
 *
 * The radar answers each AT command with "OK" (or "STOP": try again) and ignores commands sent while it is
 * still busy with the previous one (pvvx/ZigbeeTLc#320). The configuration therefore waits for each reply,
 * which takes ~3.5 s in all. Every wait is a state here, so the main loop keeps running (the occupancy report
 * of the PIR event that powered the radar goes out at once). While a configuration runs the device does not
 * enter low power (rc2417_busy()); replies are received by DMA.
 *
 * Timing: power on, 150 ms; boot banner "SW=" (max 1 s), 500 ms; each command: send, wait for "OK" up to
 * 600 ms, then 100 ms; "STOP" or no reply: send again, 3 attempts; 500 ms extra after AT+RESET.
 * If AT+HOLD (the first command) gets no reply, the radar is silent (seen on ~1 in 4 power-ups): the rest is
 * sent without waiting (20 ms apart). A silent radar also ignores AT+START, and AT+START can fail on its own
 * (STOP 3 times); either way the radar is not tracking, so it is power-cycled and configured again,
 * CFG_TRIES configurations in all.
 * The command list is built after power-on, so a setting written during a power-cycle is included. */
#if USE_BED_LOGIC
#define CFG_MAX_CMDS	18	// + R1, CFAR, NMF
#else
#define CFG_MAX_CMDS	16
#endif
#define CFG_TRIES	3

typedef struct {
	const char *cmd;
	u32 val;
	u16 post_ms;	// extra pause after this command
} rc2417_cmd_t;

enum {
	CFG_IDLE = 0,
	CFG_OFF_WAIT,		// restart: radar off for 300 ms
	CFG_POWER_WAIT,		// 150 ms after power on
	CFG_BANNER,			// wait for "SW=" (max 1 s)
	CFG_PAUSE,			// fixed pause, then send the next command
	CFG_REPLY,			// wait for "OK" (max 600 ms)
};

static struct {
	u8 state;
	u8 n, idx, attempt, silent, tries, start_failed;
	u8 got;		// this command got a reply (OK, STOP or ERR): the radar is alive
	u32 t0, wait_ms, w;
	rc2417_cmd_t cmds[CFG_MAX_CMDS];
} s_cfg;

#if RADAR_PWR_FET
u16 rc2417_off_ms = 1000;	// power-cycle off time (first try; x3, x10 for the next ones)
#endif
#if USE_BED_LOGIC
static u32 s_bn_t0, s_bn_last;	// power-on, last byte of the start-up printout
#define BN_MIN_MS	1500
#define BN_MAX_MS	5000
#define BN_QUIET_MS	300
#endif
static void cfg_wait(u8 state, u32 ms) {
	s_cfg.state = state;
	s_cfg.t0 = clock_time();
	s_cfg.wait_ms = ms;
	s_cfg.w = 0;
}

static void cfg_add(const char *cmd, u32 val, u16 post_ms) {
	if(s_cfg.n < CFG_MAX_CMDS)
		s_cfg.cmds[s_cfg.n++] = (rc2417_cmd_t){ cmd, val, post_ms };
}

/* Command list from the current settings, in the order of the stock firmware: parameters, AT+RESET, then
 * AT+OUTTRI and AT+START (AT+RESET before the parameters, as before, made the radar ignore the following
 * commands). */
#if USE_BED_LOGIC
/* Calibration (bed_logic.c): fast radar timing and test thresholds. The first configuration of a
 * calibration is complete, the next ones only change the zone 1 thresholds. */
static u8 s_cal, s_cal_full, s_cal_th, s_cal_mth;
/* The radar answers the first command with STOP (configuration mode) and only goes back to tracking
 * with "RUN" some time after the last command (seen in the user's UART log 2026-12-13): during a
 * calibration the UART stays on after the commands until "RUN" arrives (s_run_wait). */
static u8 s_run_wait;
static u32 s_run_w;
static u32 s_run_t0;	// start of the wait for "RUN" (gives up after RUN_WAIT_MAX_MS)
#define RUN_WAIT_MAX_MS	8000
/* OFF_BED verification (bed_logic.c): more sensitive zone 1 thresholds, fast scan, short hold.
 * Applies to every configuration while set; a change sends only these values (s_part). */
static u8 s_verify, s_ver_th, s_ver_mth, s_part;
#if RADAR_STRESS_TEST
/* Stress test sequence (0x5132): 1 AT, 2 AT + AT+RESET, 3 AT + one setting (same value),
 * 4 AT + one setting (alternating value), 5 verification on/off (as v0145..v0151), 6 = 5 + AT+RESET,
 * 7 = 5 with slow timing (300 ms between commands, 500 ms after STOP), 8 = 1 with a wake-up
 * "\r\n" and 100 ms before the "AT", 9 = 1 with the UART kept on (no pin switching, MCU awake),
 * 10 / 11 = 1 with a "RUN" watchdog (see RUN_WATCH) */
static u8 s_stress_alt;
#define STOP_RETRY_MS	(rc2417_stress_mode == 7 ? 500 : 100)
#else
#define STOP_RETRY_MS	100
#endif
#define VERIFY_STIME	200		// ms: empty-room scan period while verifying (stock value)
#define VERIFY_HOLD		1		// OUT follows the detections (a single blip = a short pulse)
/* AT+R1 reply of the last full configuration: 0 not sent, 1 OK, 2 no OK (ERR / no reply) */
u8 rc2417_r1_ack;
static u8 s_r1_idx;		// index of AT+R1 in the command list, 0xff = none
/* Radar health (user 2026-12-21: a radar hung overnight, only a long power removal helped):
 * 1 = the radar did not answer (last configuration silent, or the "AT" probe got nothing) */
u8 rc2417_fault;
static u8 s_probe;		// "AT" probe running: any received byte = the radar is alive
static u32 s_probe_t0;
#define PROBE_WAIT_MS	1000
/* Recovery of a silent radar without a power switch (user 2026-12-21, experimental): AT+RESET,
 * then a UART BREAK (TX low 1 s), then a complete configuration. rc2417_recover_step tells which
 * step brought it back: 1 AT+RESET, 2 BREAK, 3 configuration, 255 none (0 = no recovery yet). */
u8 rc2417_recover_step;
enum { REC_IDLE = 0, REC_RESET, REC_BREAK, REC_BREAK_WAIT, REC_BREAK_AT, REC_CFG };
static u8 s_rec;
static u32 s_rec_t0;
#define REC_RESET_WAIT_MS	2000
#define REC_BREAK_MS		1000
#define REC_BOOT_WAIT_MS	1500
#endif

static u8 eff_th(void) {
	if(s_verify)
		return s_ver_th;
	return zcl_occupAttr.zone1_s_thres ? zcl_occupAttr.zone1_s_thres : DEF_RC2417_ZONE1_S_THRES;
}
static u32 eff_mth(void) {
	if(s_verify)
		return s_ver_mth;
	return zcl_occupAttr.zone1_m_thres ? zcl_occupAttr.zone1_m_thres : 1000;	// 0 = zone 1 motion off
}
static u32 eff_hold(void) {
	if(s_verify)
		return VERIFY_HOLD;
	return zcl_occupAttr.radar_hold ? zcl_occupAttr.radar_hold : DEF_BED_RADAR_HOLD_SEC;
}
static u32 eff_stime(void) {
	if(s_verify)
		return VERIFY_STIME;
	return zcl_occupAttr.radar_stime ? zcl_occupAttr.radar_stime : DEF_RADAR_STIME;
}

static void cfg_build(void) {
	s_cfg.n = 0;
#if USE_BED_LOGIC
	s_r1_idx = 0xff;
#if RADAR_STRESS_TEST
	if(s_part && !s_cal && rc2417_stress_mode != 5 && rc2417_stress_mode != 6 && rc2417_stress_mode != 7) {	// 1-4, 8
		cfg_add("AT", RC2417_NO_VAL, 0);
		switch(rc2417_stress_mode) {
		case 2:
			cfg_add("AT+RESET", RC2417_NO_VAL, 500);
			break;
		case 3:
			cfg_add("AT+ONTH=", zcl_occupAttr.radar_onth ? zcl_occupAttr.radar_onth : DEF_RADAR_ONTH, 0);
			break;
		case 4:
			cfg_add("AT+HOLD=", eff_hold() + s_stress_alt, 0);	// 10 / 11
			break;
		default:	// 1: "AT" only
			break;
		}
		return;
	}
#endif
	if(s_part && !s_cal) {	// verification on/off: only what it changes, ends with ONTH (then RUN)
		cfg_add("AT", RC2417_NO_VAL, 0);
		cfg_add("AT+HOLD=", eff_hold(), 0);
		cfg_add("AT+MR1TH=", eff_mth(), 0);
		cfg_add("AT+R1TH=", eff_th(), 0);
		cfg_add("AT+STIME=", eff_stime(), 0);
		cfg_add("AT+ONTH=", zcl_occupAttr.radar_onth ? zcl_occupAttr.radar_onth : DEF_RADAR_ONTH, 0);
#if RADAR_STRESS_TEST
		if(rc2417_stress_mode == 6)
			cfg_add("AT+RESET", RC2417_NO_VAL, 500);
#endif
		return;
	}
	if(s_cal && !s_cal_full) {
		cfg_add("AT", RC2417_NO_VAL, 0);
		cfg_add("AT+MR1TH=", s_cal_mth, 0);
		cfg_add("AT+R1TH=", s_cal_th, 0);
		cfg_add("AT+ONTH=", 1, 0);	// the full configuration ends with ONTH and is followed by RUN
		return;
	}
#endif
#if USE_RC2412_CMDS
	/* RC2412FR (Tuya TS0601 _TZE200_juzago6i stock firmware, sniffed): "AT" probe, parameters, no
	 * AT+RESET / AT+OUTTRI / AT+START: the radar tracks and drives OUT on its own. */
	cfg_add("AT", RC2417_NO_VAL, 0);
#if USE_BED_LOGIC
	rc2417_r1_ack = 0;
	if(zcl_occupAttr.radar_r1 && !s_cal) {
		s_r1_idx = s_cfg.n;
		cfg_add("AT+R1=", zcl_occupAttr.radar_r1, 0);
	}
#endif
#endif
#if USE_BED_LOGIC
	/* Bed logic: OUT must fall soon after the bed is left, the PIR quiet time does the waiting */
	cfg_add("AT+HOLD=", s_cal ? 1 : eff_hold(), 0);
#else
	cfg_add("AT+HOLD=", zcl_occupAttr.delay ? zcl_occupAttr.delay : DEF_OCCUPANCY_DELAY, 0);
#endif
#if USE_BED_LOGIC	// 0 = zone 1 motion off
	cfg_add("AT+MR1TH=", s_cal ? s_cal_mth : eff_mth(), 0);
#else
	cfg_add("AT+MR1TH=", 1000, 0);
#endif
	cfg_add("AT+MR2TH=", zcl_occupAttr.zone2_m_thres ? zcl_occupAttr.zone2_m_thres : DEF_RC2417_ZONE2_M_THRES, 0);
	cfg_add("AT+MR3TH=", zcl_occupAttr.zone3_m_thres ? zcl_occupAttr.zone3_m_thres : DEF_RC2417_ZONE3_M_THRES, 0);
#if USE_BED_LOGIC
	cfg_add("AT+R1TH=", s_cal ? s_cal_th : eff_th(), 0);
#else
	cfg_add("AT+R1TH=", zcl_occupAttr.zone1_s_thres ? zcl_occupAttr.zone1_s_thres : DEF_RC2417_ZONE1_S_THRES, 0);
#endif
	cfg_add("AT+R2TH=", zcl_occupAttr.zone2_s_thres ? zcl_occupAttr.zone2_s_thres : DEF_RC2417_ZONE2_S_THRES, 0);
	cfg_add("AT+R3TH=", zcl_occupAttr.zone3_s_thres ? zcl_occupAttr.zone3_s_thres : DEF_RC2417_ZONE3_S_THRES, 0);
#if USE_RC2412_CMDS
#if USE_BED_LOGIC
	cfg_add("AT+FTIME=", s_cal ? 500 : (zcl_occupAttr.radar_ftime ? zcl_occupAttr.radar_ftime : DEF_RADAR_FTIME), 0);
	cfg_add("AT+STIME=", s_cal ? 200 : eff_stime(), 0);
#else
	cfg_add("AT+FTIME=", 500, 0);	// values of the stock firmware
	cfg_add("AT+STIME=", 200, 0);
#endif
	cfg_add("AT+TAGOUT=", 0, 0);	// no UART streaming
	cfg_add("AT+TRITH=", zcl_occupAttr.trith ? zcl_occupAttr.trith : DEF_RC2417_TRITH, 0);
#if USE_BED_LOGIC
	if(zcl_occupAttr.radar_cfar)	// experimental: command name guessed from the boot banner
		cfg_add("AT+CFAR=", zcl_occupAttr.radar_cfar, 0);
	if(zcl_occupAttr.radar_nmf)
		cfg_add("AT+NMF=", zcl_occupAttr.radar_nmf, 0);
	cfg_add("AT+ONTH=", s_cal ? 1 : (zcl_occupAttr.radar_onth ? zcl_occupAttr.radar_onth : DEF_RADAR_ONTH), 0);
	if(zcl_occupAttr.radar_reset && !s_cal)
		cfg_add("AT+RESET", RC2417_NO_VAL, 500);	// not in the stock firmware: optional
#else
	cfg_add("AT+ONTH=", 1, 0);
#endif
#else
	cfg_add("AT+TAGOUT=", 0, 0);	// no UART streaming
	cfg_add("AT+RESET", RC2417_NO_VAL, 500);
	cfg_add("AT+OUTTRI=", 1, 0);	// hardware output on pin O (PB6)
	cfg_add("AT+START", RC2417_NO_VAL, 0);
#endif
}

static void cfg_send_current(void) {
	const rc2417_cmd_t *c = &s_cfg.cmds[s_cfg.idx];
	rc2417_uart_flush_rx();
	if(!rc2417_uart_send_line(c->cmd, c->val)) {
		cfg_wait(CFG_PAUSE, 2);	// UART driver still busy: send the same command again shortly
		return;
	}
	if(s_cfg.silent) {
		// no reply expected: next command after 20 ms
		s_cfg.idx++;
		cfg_wait(CFG_PAUSE, 20 + c->post_ms);
	} else {
		cfg_wait(CFG_REPLY, 600);
	}
}

/* The current command is finished (acknowledged or given up): pause, then the next one or the end. */
static void cfg_next(u8 ok) {
	const rc2417_cmd_t *c = &s_cfg.cmds[s_cfg.idx];
#if USE_BED_LOGIC
	if(s_cfg.idx == s_r1_idx && !s_cfg.silent)
		rc2417_r1_ack = ok ? 1 : 2;
#endif
	if(!ok) {
		if(s_cfg.idx == 0 && !s_cfg.got)
			s_cfg.silent = 1;	// AT+HOLD unanswered: don't wait 3 x 600 ms per command
#if !USE_RC2412_CMDS	// RC2412: no AT+START at the end
		if(s_cfg.idx == s_cfg.n - 1)
			s_cfg.start_failed = 1;
#endif	// AT+START (last command) not acknowledged: radar not tracking
	}
	s_cfg.idx++;
	s_cfg.attempt = 0;
	s_cfg.got = 0;
#if RADAR_STRESS_TEST
	if(rc2417_stress_mode == 7) {	// slow: 300 ms between commands
		cfg_wait(CFG_PAUSE, 300 + c->post_ms);
		return;
	}
#endif
	cfg_wait(CFG_PAUSE, (ok ? 100 : 0) + c->post_ms);
}

static void cfg_start(u8 restart);

static void cfg_done(void) {
#if USE_BED_LOGIC
	if(!s_cfg.silent)
		rc2417_fault = 0;
	else if(s_cal || s_part || s_cfg.tries + 1 >= CFG_TRIES)
		rc2417_fault = 1;	// no answer, no more tries
	if(s_cal || s_part || !(s_cfg.silent || s_cfg.start_failed) || s_cfg.tries + 1 >= CFG_TRIES) {
		// keep the UART on: wait for "RUN" (also after boot and setting writes since v0154)
		s_part = 0;
		s_run_rec = 0;
		s_run_wait = 1;
		s_run_w = 0;
		s_run_t0 = clock_time();
		s_cfg.state = CFG_IDLE;
		return;
	}
#endif
	rc2417_uart_deinit();
	if((s_cfg.silent || s_cfg.start_failed) && ++s_cfg.tries < CFG_TRIES) {
		cfg_start(1);	// silent radar: power-cycle and configure again
		return;
	}
	s_cfg.state = CFG_IDLE;
}

/* Start configuring a powered radar (or power-cycle first when restart != 0). s_cfg.tries is not touched:
 * callers outside the silent retry use cfg_begin(). */
static void cfg_start(u8 restart) {
	s_cfg.idx = s_cfg.attempt = s_cfg.silent = s_cfg.start_failed = s_cfg.got = 0;
	if(restart) {
		rc2417_uart_deinit();
		rc2417_power_off_hw();
#if RADAR_PWR_FET
#if !RADAR_STRESS_TEST
		// v0162: 3 s (user 2026-12-30: 3 s off freed a radar stuck in IN_BED), then 6 s, 10 s
		cfg_wait(CFG_OFF_WAIT, s_cfg.tries == 0 ? 3000 : (s_cfg.tries == 1 ? 6000 : 10000));
#else
		// growing off time: x1, x3, x10 for the 1st, 2nd, 3rd try
		cfg_wait(CFG_OFF_WAIT, (u32)rc2417_off_ms * (s_cfg.tries == 0 ? 1 : (s_cfg.tries == 1 ? 3 : 10)));
#endif
#else
		cfg_wait(CFG_OFF_WAIT, 300);
#endif
	} else {
		cfg_wait(CFG_POWER_WAIT, 150);
	}
}

static void cfg_begin(u8 restart) {
	s_cfg.tries = 0;
	cfg_start(restart);
}

#if RADAR_PWR_FET
/* try of the last configuration, from 1 (with CFG_TRIES: the last one) */
u8 rc2417_cfg_try(void) {
	return s_cfg.tries + 1;
}
/* Stress test with the FET: power off for rc2417_off_ms, then a full configuration (again while silent,
 * CFG_TRIES in all); rc2417_fault shows the result */
void rc2417_power_cycle(void) {
	if(s_cal || s_cfg.state != CFG_IDLE)
		return;
	s_run_wait = 0;
	s_run_rec = 0;
	s_part = 0;
	cfg_begin(1);
}
#endif

#define FET_AUTO	(RADAR_PWR_FET && !RADAR_STRESS_TEST)
#if FET_AUTO
/* Normal build with the FET: after a configuration (boot, setting write, calibration end) a deaf radar, or
 * one that stays without "RUN" even after AT+RESET, is power-cycled (twice at most, then 0x512E = 1) */
static u8 s_pc_auto;
u16 rc2417_pc_count;	// power-cycles for a fault (0x513A)
static u8 fet_auto_cycle(void) {
	if(!rc2417_fault || s_cal || s_pc_auto >= 2)
		return 0;
	s_pc_auto++;
	rc2417_pc_count++;
	s_run_wait = 0;
	rc2417_uart_deinit();
	rc2417_power_cycle();
	return 1;
}

/* Passive check while the radar measures: the UART only listens for LISTEN_MS, nothing is sent. A measuring
 * radar writes nothing (TAGOUT=0); a hung one was seen repeating "RUN" every ~5 s (2026-12-21). */
#define LISTEN_MS		6000
#define LISTEN_BYTES	3
static u8 s_listen, s_listen_n;
static u32 s_listen_t0;
static u8 s_hold;
u8 rc2417_listen_start(void) {
	if(s_hold || s_cal || s_cfg.state != CFG_IDLE || s_run_wait || s_listen || !s_rc2417_powered)
		return 0;
	rc2417_uart_init();
	rc2417_uart_flush_rx();
	s_listen = 1;
	s_listen_n = 0;
	s_listen_t0 = clock_time();
	return 1;
}

/* Preventive restart (no normal bed cycle for 24 h, or OUT unchanged: high 8 h, low 18 h): power-cycle and full configuration */
u8 rc2417_fet_restart(void) {
	if(s_hold || s_cal || s_cfg.state != CFG_IDLE || s_run_wait || s_listen)
		return 0;
	s_pc_auto = 0;
	rc2417_power_cycle();
	return 1;
}
#endif

#if USE_BED_LOGIC
static void rec_set(u8 state) {
	s_rec = state;
	s_rec_t0 = clock_time();
}

static void rec_start(void) {
	rc2417_uart_init();
	rc2417_uart_flush_rx();
	rc2417_uart_send_line("AT+RESET", RC2417_NO_VAL);
	rec_set(REC_RESET);
}

/* The radar answered after recovery step 'step': fault off, configure it again (its settings) */
static void rec_done(u8 step) {
	rc2417_recover_step = step;
	rc2417_fault = 0;
	s_rec = REC_IDLE;
	rc2417_uart_deinit();
	cfg_begin(0);
}

/* Recovery step machine (called by rc2417_task while s_rec != REC_IDLE) */
static void rec_task(void) {
	int alive = 0;
	if(s_rec == REC_RESET || s_rec == REC_BREAK_WAIT || s_rec == REC_BREAK_AT)
		while(rc2417_uart_getc() >= 0)
			alive = 1;
	switch(s_rec) {
	case REC_RESET:
		if(alive)
			rec_done(1);
		else if(clock_time_exceed(s_rec_t0, REC_RESET_WAIT_MS * 1000)) {
			rc2417_uart_deinit();
			gpio_set_func(RC2417_UART_TX_PIN, AS_GPIO);	// BREAK: TX low
			gpio_set_input_en(RC2417_UART_TX_PIN, 0);
			gpio_write(RC2417_UART_TX_PIN, 0);
			gpio_set_output_en(RC2417_UART_TX_PIN, 1);
			rec_set(REC_BREAK);
		}
		break;
	case REC_BREAK:
		if(clock_time_exceed(s_rec_t0, REC_BREAK_MS * 1000)) {
			gpio_write(RC2417_UART_TX_PIN, 1);
			rc2417_uart_init();	// TX idle high again, listen for a boot banner
			rc2417_uart_flush_rx();
			rec_set(REC_BREAK_WAIT);
		}
		break;
	case REC_BREAK_WAIT:
		if(alive)
			rec_done(2);
		else if(clock_time_exceed(s_rec_t0, REC_BOOT_WAIT_MS * 1000)) {
			rc2417_uart_send_line("AT", RC2417_NO_VAL);
			rec_set(REC_BREAK_AT);
		}
		break;
	case REC_BREAK_AT:
		if(alive)
			rec_done(2);
		else if(clock_time_exceed(s_rec_t0, PROBE_WAIT_MS * 1000)) {
			rc2417_uart_deinit();
			rec_set(REC_CFG);
			cfg_begin(0);	// last try: complete configuration (3 tries); cfg_done sets the fault
		}
		break;
	case REC_CFG:
		if(s_cfg.state == CFG_IDLE && !s_run_wait) {
			rc2417_recover_step = rc2417_fault ? 255 : 3;
			s_rec = REC_IDLE;
		}
		break;
	}
}
#endif

/* Main loop: advance the configuration. Never blocks longer than one command string (~2 ms at 115200). */
void rc2417_task(void) {
#if USE_BED_LOGIC
	if(s_rec != REC_IDLE && s_rec != REC_CFG) {
		rec_task();
		return;
	}
	if(s_rec == REC_CFG)
		rec_task();	// watches the configuration below
	if(s_probe) {
		int alive = 0, c;
		while((c = rc2417_uart_getc()) >= 0) {
			s_run_w = (s_run_w << 8) | (u8)c;
			/* an answer to "AT": OK, STOP or ERR. A radar repeating only "RUN" was hung (2026-12-21) */
			if((s_run_w & 0xffff) == (('O' << 8) | 'K') || s_run_w == (((u32)'S' << 24) | ('T' << 16) | ('O' << 8) | 'P')
				|| (s_run_w & 0xffffff) == (('E' << 16) | ('R' << 8) | 'R'))
				alive = 1;
		}
		if(alive) {
			s_probe = 0;
			rc2417_fault = 0;
			rc2417_uart_deinit();	// v0152: no wait for "RUN" (kept MCU and radar at 7-8 mA); bed_logic ignores OUT 8 s
		} else if(clock_time_exceed(s_probe_t0, PROBE_WAIT_MS * 1000)) {
			s_probe = 0;
			rc2417_uart_deinit();
			rc2417_fault = 1;
			rc2417_recover_step = 0;
			rec_start();	// silent: AT+RESET, BREAK, configuration
		}
		return;
	}
#if FET_AUTO
	if(s_listen) {
		while(rc2417_uart_getc() >= 0)
			s_listen_n++;
		if(s_listen_n >= LISTEN_BYTES) {	// the radar writes on its own: hung
			s_listen = 0;
			rc2417_fault = 1;
			s_pc_auto = 0;
			fet_auto_cycle();
		} else if(clock_time_exceed(s_listen_t0, LISTEN_MS * 1000)) {
			s_listen = 0;
			rc2417_uart_deinit();
		}
		return;
	}
#endif
	if(s_run_wait && s_cfg.state == CFG_IDLE) {
		int c;
		while((c = rc2417_uart_getc()) >= 0) {
			s_run_w = (s_run_w << 8) | (u8)c;
			if((s_run_w & 0xffffff) == (('R' << 16) | ('U' << 8) | 'N')) {
				if(s_run_rec) {
					s_run_rec = 0;
					rc2417_run_recovered++;
					rc2417_recover_step = 1;	// 0x512F: AT+RESET brought "RUN" back
				}
#if FET_AUTO
				if(fet_auto_cycle())	// "RUN", but the radar did not answer the configuration (deaf)
					return;
				if(!rc2417_fault && (s_pc_auto || s_cfg.tries))
					rc2417_recover_step = 2;	// 0x512F: a power-cycle brought it back
				if(!rc2417_fault)
					s_pc_auto = 0;
#endif
				s_run_wait = 0;
				rc2417_uart_deinit();
				break;
			}
		}
		if(s_run_wait && clock_time_exceed(s_run_t0, RUN_WAIT_MAX_MS * 1000)) {
			if(RUN_WATCH() && !s_run_rec) {	// no "RUN": try to restart tracking at once
				rc2417_run_missing++;
				s_run_rec = 1;
				rc2417_uart_flush_rx();
#if RADAR_STRESS_TEST
				if(rc2417_stress_mode == 11)
					rc2417_uart_send_line("AT+ONTH=", zcl_occupAttr.radar_onth ? zcl_occupAttr.radar_onth : DEF_RADAR_ONTH);
				else
#endif
					rc2417_uart_send_line("AT+RESET", RC2417_NO_VAL);
				s_run_w = 0;
				s_run_t0 = clock_time();	// wait for "RUN" again
				return;
			}
			if(s_run_rec) {	// the recovery did not bring "RUN" either: radar not measuring
				s_run_rec = 0;
				rc2417_fault = 1;
				rc2417_recover_step = 255;
			}
#if FET_AUTO
			if(fet_auto_cycle())
				return;
#endif
			s_run_wait = 0;	// no "RUN": stop listening (the radar tracks anyway or the next change retries)
			rc2417_uart_deinit();
		}
	}
#endif
	if(s_cfg.state == CFG_IDLE)
		return;
	if(s_cfg.state == CFG_BANNER || s_cfg.state == CFG_REPLY) {
		int c;
		while((c = rc2417_uart_getc()) >= 0) {
			s_cfg.w = (s_cfg.w << 8) | (u8)c;
			if(s_cfg.state == CFG_BANNER) {
#if USE_BED_LOGIC
				s_bn_last = clock_time();	// wait for the whole start-up printout (see CFG_BANNER below)
				continue;
#endif
				if((s_cfg.w & 0xffffff) == (('S' << 16) | ('W' << 8) | '=')) {
					cfg_wait(CFG_PAUSE, 500);
					return;
				}
			} else if((s_cfg.w & 0xffff) == (('O' << 8) | 'K')) {
				s_cfg.got = 1;
				cfg_next(1);
				return;
			} else if(s_cfg.w == (((u32)'S' << 24) | ('T' << 16) | ('O' << 8) | 'P')) {
				s_cfg.got = 1;
#if USE_RC2412_CMDS
				// "STOP" (radar enters configuration mode): try again after 100 ms (sent at once, the
				// repeated command was sometimes garbled: "AT+ERR")
				s_cfg.t0 = clock_time();
				s_cfg.wait_ms = STOP_RETRY_MS;
#else
				s_cfg.wait_ms = 0;	// answer "STOP" = try again now
#endif
				break;
			}
#if USE_RC2412_CMDS
			else if((s_cfg.w & 0xffffff) == (('E' << 16) | ('R' << 8) | 'R')) {
				s_cfg.got = 1;
				s_cfg.t0 = clock_time();	// "AT+ERR": command garbled or refused, again after 100 ms
				s_cfg.wait_ms = 100;
				break;
			}
#endif
		}
	}
	if(!clock_time_exceed(s_cfg.t0, s_cfg.wait_ms * 1000))
		return;
	switch(s_cfg.state) {
	case CFG_OFF_WAIT:
		rc2417_power_on_hw();
		cfg_wait(CFG_POWER_WAIT, 150);
		break;
	case CFG_POWER_WAIT:
		cfg_build();	// current settings (also those written while the radar was off)
		rc2417_uart_init();
#if USE_BED_LOGIC
#if RADAR_STRESS_TEST
		if(s_part && rc2417_stress_mode == 8) {	// wake-up bytes, 100 ms, then "AT"
			rc2417_uart_send_line("", RC2417_NO_VAL);
			cfg_wait(CFG_PAUSE, 100);
			break;
		}
#endif
		if(s_cal || s_part) {
			cfg_wait(CFG_PAUSE, 50);	// calibration / verification: radar already running, no banner
			break;
		}
#endif
#if USE_BED_LOGIC
		s_bn_t0 = s_bn_last = clock_time();
		cfg_wait(CFG_BANNER, 20);
		break;
#endif
		cfg_wait(CFG_BANNER, 1000);
		break;
	case CFG_BANNER:	// no banner within 1 s: go on after the usual 500 ms
#if USE_BED_LOGIC
		/* FET test: the first command only after the start-up printout has ended (line quiet 300 ms, at
		 * least 1.5 s after power-on, at most 5 s): an "AT" during the printout went unanswered (2026-12-23) */
		if(!clock_time_exceed(s_bn_t0, BN_MAX_MS * 1000)
			&& (!clock_time_exceed(s_bn_t0, BN_MIN_MS * 1000) || !clock_time_exceed(s_bn_last, BN_QUIET_MS * 1000))) {
			cfg_wait(CFG_BANNER, 20);
			break;
		}
		cfg_wait(CFG_PAUSE, 0);
		break;
#endif
		cfg_wait(CFG_PAUSE, 500);
		break;
	case CFG_PAUSE:
		if(s_cfg.idx >= s_cfg.n)
			cfg_done();
		else
			cfg_send_current();
		break;
	case CFG_REPLY:		// timeout or "STOP"
		/* a STOP/ERR answer is not a failure: more attempts then (a single missed OK made a live
		 * radar "silent" in the stress test 2026-12-23) */
		if(++s_cfg.attempt < (s_cfg.got ? 6 : 3))
			cfg_send_current();
		else
			cfg_next(0);
		break;
	}
}

/* A configuration is running: the main loop must not enter low power. */
u8 rc2417_busy(void) {
#if USE_BED_LOGIC
	if(s_cal || s_run_wait || s_probe || s_rec)
		return 1;	// calibration, or waiting for "RUN": stay awake (UART by DMA)
#if FET_AUTO
	if(s_listen)
		return 1;	// passive listening (UART by DMA)
#endif
#endif
	return s_cfg.state != CFG_IDLE;
}

#if USE_BED_LOGIC
/* Unpaired device: the radar gets its boot configuration only after the join, when the mode (BED or
 * PRESENCE) is known: one configuration instead of two, as each one can leave the radar deaf */
static u8 s_hold;
void rc2417_release(void) {
	if(!s_hold)
		return;
	s_hold = 0;
	cfg_begin(0);
}

/* Calibration: configuration sent and the radar not yet back to tracking ("RUN") */
u8 rc2417_cfg_running(void) {
	return s_hold || s_cfg.state != CFG_IDLE || s_run_wait || s_probe || s_rec;
}

/* Health check: send "AT", any answer within 1 s = alive. Returns 0 if the radar is busy (try later). */
u8 rc2417_probe(void) {
	if(s_cal || s_cfg.state != CFG_IDLE || s_run_wait || s_probe || s_rec || !s_rc2417_powered)
		return 0;
	rc2417_uart_init();
	rc2417_uart_flush_rx();
	if(!rc2417_uart_send_line("AT", RC2417_NO_VAL)) {
		rc2417_uart_deinit();
		return 0;
	}
	s_probe = 1;
	s_run_w = 0;
	s_probe_t0 = clock_time();
	return 1;
}

/* Calibration step: configure zone 1 thresholds (the first call also sets fast timing, HOLD 1 s) */
void rc2417_cal_set(u8 th, u8 mth) {
	if(s_run_wait) {
		s_run_wait = 0;
		rc2417_uart_deinit();
	}
	s_cal_full = !s_cal;
	s_cal = 1;
	s_cal_th = th;
	s_cal_mth = mth;
	cfg_begin(0);
}

#if RADAR_STRESS_TEST
/* Stress test: one sequence of the selected mode; alt alternates 0/1 */
void rc2417_stress_seq(u8 alt) {
	s_stress_alt = alt;
	if(rc2417_stress_mode >= 5 && rc2417_stress_mode <= 7) {
		s_verify = alt;	// verification values on/off
		s_ver_th = 9;
		s_ver_mth = 11;
	}
	if(s_cal || !s_rc2417_powered || s_cfg.state != CFG_IDLE)
		return;
	if(s_run_wait) {
		s_run_wait = 0;
		rc2417_uart_deinit();
	}
	s_part = 1;
	cfg_begin(0);
}
#endif

/* OFF_BED verification on (th/mth: zone 1 thresholds) or off: only the changed values are sent */
void rc2417_verify_set(u8 on, u8 th, u8 mth) {
	if(s_verify == on && (!on || (s_ver_th == th && s_ver_mth == mth)))
		return;
	s_verify = on;
	s_ver_th = th;
	s_ver_mth = mth;
	if(s_cal || !s_rc2417_powered)
		return;	// applied by the next full configuration
	if(s_cfg.state != CFG_IDLE) {
		rc2417_cfg_changed();	// a configuration is running: full one again after 3 s
		return;
	}
	if(s_run_wait) {
		s_run_wait = 0;
		rc2417_uart_deinit();
	}
	s_part = 1;
	cfg_begin(0);
}

/* Calibration over: configure the radar from the settings again */
void rc2417_cal_end(void) {
	if(s_run_wait) {
		s_run_wait = 0;
		rc2417_uart_deinit();
	}
	s_cal = 0;
	cfg_begin(0);
}
#endif

/* Power-cycle a running radar and configure it again. */
static void rc2417_restart(void) {
	if(s_rc2417_powered)
		cfg_begin(1);
}

/* A setting changed: running radar -> restart after 3 s without further changes (a slider or several
 * writes cause one restart); radar off -> applied at its next wake. */
static ev_timer_event_t *s_restart_timer;
static s32 rc2417_restart_timer_cb(void *arg) {
	s_restart_timer = NULL;
	rc2417_restart();
	return -1;
}

void rc2417_cfg_changed(void) {
	if(!s_rc2417_powered)
		return;
	if(s_restart_timer)
		TL_ZB_TIMER_CANCEL(&s_restart_timer);
	s_restart_timer = TL_ZB_TIMER_SCHEDULE(rc2417_restart_timer_cb, NULL, 3000);
}

void rc2417_wake_and_start(void) {
	if(!zcl_occupAttr.radar_en)	// radar off: PIR only
		return;
#if RC2417_ALWAYS_ON
	return;	// configured at boot (rc2417_init), always running
#endif
	if(!s_rc2417_powered && !rc2417_busy()) {	// (busy and unpowered: a power-cycle, which powers it on itself)
		rc2417_power_on_hw();
		cfg_begin(0);
#if PM_ENABLE
		cpu_set_gpio_wakeup(RC2417_OUT_PIN, Level_High, 1);
#endif
	}
}

void rc2417_go_sleep(void) {
#if RC2417_ALWAYS_ON
	return;	// always powered: keep it running and configured (a running configuration finishes)
#endif
	s_cfg.state = CFG_IDLE;	// abort a running configuration
	if(s_restart_timer)
		TL_ZB_TIMER_CANCEL(&s_restart_timer);
	if(s_rc2417_powered) {
#if !USE_RC2412_CMDS	// the RC2412 stock firmware just cuts the power
		rc2417_uart_init();
		rc2417_uart_send_line("AT+SLEEP", RC2417_NO_VAL);
		sleep_ms(5);	// let the last byte leave the UART
		rc2417_uart_deinit();
#endif
		rc2417_power_off_hw();
#if PM_ENABLE
		cpu_set_gpio_wakeup(RC2417_OUT_PIN, 0, 0);
#endif
	}
}

/* Radar enable attribute written */
void rc2417_set_enable(void) {
	if(zcl_occupAttr.radar_en) {
		if(s_rc2417_powered)	// already on: apply the current settings
			rc2417_cfg_changed();
		else if(zcl_occupAttr.timerEvt)	// occupied: radar on at once
			rc2417_wake_and_start();
	} else {
		rc2417_go_sleep();
		if(zcl_occupAttr.occupancy & 0x04) {
			zcl_occupAttr.occupancy &= ~0x04; // occupancy ends with the hold timer
			g_sensorAppCtx.reportFlg = FLG_CHECK_REPORT; // check report table
		}
	}
}

u8 rc2417_read_out(void) {
	if(!s_rc2417_powered)
		return 0;
	return gpio_read(RC2417_OUT_PIN) ? 1 : 0; // Active HIGH: 1 = presence detected
}

u8 rc2417_is_powered(void) {
	return s_rc2417_powered;
}

void rc2417_init(void) {
#if RC2417_ALWAYS_ON
	gpio_set_func(RC2417_OUT_PIN, AS_GPIO);
	gpio_set_output_en(RC2417_OUT_PIN, 0);
	gpio_set_input_en(RC2417_OUT_PIN, 1);
	gpio_setup_up_down_resistor(RC2417_OUT_PIN, PM_PIN_PULLDOWN_100K);
	rc2417_uart_deinit();
	rc2417_power_on_hw();
#if USE_BED_LOGIC
	s_hold = zb_isDeviceFactoryNew();
	if(!s_hold)
#endif
	cfg_begin(0);	// configure once: 150 ms, "AT" probe, parameters
#else
	// Configure power gate pin (PB5) as output, set HIGH (OFF)
	gpio_set_func(RC2417_PWR_PIN, AS_GPIO);
	gpio_set_input_en(RC2417_PWR_PIN, 0);
	gpio_set_output_en(RC2417_PWR_PIN, 1);
	gpio_write(RC2417_PWR_PIN, 1); // Radar unpowered at cold boot
	gpio_setup_up_down_resistor(RC2417_PWR_PIN, PM_PIN_PULLUP_10K);

	// Configure radar digital detection output pin (PB6) as input
	gpio_set_func(RC2417_OUT_PIN, AS_GPIO);
	gpio_set_output_en(RC2417_OUT_PIN, 0);
	gpio_set_input_en(RC2417_OUT_PIN, 1);
	gpio_setup_up_down_resistor(RC2417_OUT_PIN, PM_PIN_PULLDOWN_100K);

	// Configure UART pins into safe low-power state
	rc2417_uart_deinit();

	s_rc2417_powered = 0;
#endif
}

#endif // USE_SENSOR_RC2417
