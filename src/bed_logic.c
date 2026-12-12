/**
 * @file bed_logic.c
 * @brief Bed occupancy logic for ZG-204ZM (PIR + RC24xx mmWave radar), battery friendly.
 *
 * Idea: the radar is powered only for short checks, the PIR decides when a check is worth doing.
 *
 *  1. Rest: radar unpowered, MCU in low power, PIR wakes it (GPIO wakeup on both levels).
 *  2. Every PIR edge (re)starts the "quiet" timer (Occupied-to-Unoccupied delay, 0x0406/0x0010, default 60 s).
 *     A PIR edge during a radar check aborts the check (radar off) and restarts the quiet timer.
 *  3. Quiet timer expired with no PIR activity: radar check.
 *     Radar on + configuration (sensor_rc2417.c, ~3.5 s, also the warm-up of the radar),
 *     then 'settle' seconds (OUT ignored), then at most 'sample' seconds watching the radar OUT pin
 *     (presence ends the check at once). Radar off.
 *  4. Presence seen: IN_BED. Nothing seen: OFF_BED (from IN_BED only after 'confirm' extra checks also
 *     saw nothing). The occupancy attribute changes (and is reported) only when the state changes.
 *  5. In IN_BED a heartbeat timer ('heartbeat' minutes) starts a check without any PIR activity, so a
 *     motionless sleeper keeps IN_BED and an empty bed is noticed even if the PIR missed the leaving.
 *
 * Which distance counts as "the bed" is set with the radar zone thresholds (0x5101..0x5106):
 * the defaults of the bed build make zones 2 (2-5 m) and 3 (5-10 m) as insensitive as possible.
 */

#include "tl_common.h"
#if USE_BED_LOGIC
#include "app_main.h"
#ifdef ZCL_ON_OFF
#include "app_onoff.h"
#endif
#include "sensor_rc2417.h"
#include "app_ui.h"
#include "bed_logic.h"
#if USE_BED_LIGHT
#include "battery.h"
#include "sensor_lx.h"
static void light_measure_send(int force);
static void light_arm(void);
#ifndef ADC_BAT_VREF_MV
#define ADC_BAT_VREF_MV		1175	// as in adc_drv.c
#endif
#endif

enum {
	MEAS_IDLE = 0,
	MEAS_CFG,		// radar powered, sensor_rc2417.c is configuring it
	MEAS_SETTLE,	// configured, waiting 'settle' s
	MEAS_SAMPLE,	// watching OUT for at most 'sample' s
	MEAS_WAIT,		// radar off for a moment before a confirming check
};

static ev_timer_event_t *s_quiet_timer;	// PIR quiet time (retriggered by every PIR edge)
static ev_timer_event_t *s_hb_timer;	// heartbeat, only in IN_BED
static ev_timer_event_t *s_meas_timer;	// settle / sample phase
static u8 s_meas;			// MEAS_*
static u8 s_absent;			// consecutive checks without presence while IN_BED
static u8 s_last_pir = 0xff;	// 0xff: first call
static u8 s_in_bed;			// bed state (bit 0 of the occupancy attribute)
static u8 s_last_out;		// radar OUT level seen by the last task_pir()

static void meas_start(void);
static s32 meas_timer_cb(void *arg);

static u32 quiet_ms(void) {
	return (u32)(zcl_occupAttr.delay ? zcl_occupAttr.delay : DEF_OCCUPANCY_DELAY) * 1000;
}

static u32 heartbeat_ms(void) {
	return (u32)(zcl_occupAttr.bed_heartbeat ? zcl_occupAttr.bed_heartbeat : DEF_BED_HEARTBEAT_MIN) * 60 * 1000;
}

static void timer_cancel(ev_timer_event_t **t) {
	if(*t)
		TL_ZB_TIMER_CANCEL(t);
}

/*******************************************************************
 * State change and report
 */
/* Occupancy attribute: bit 0 = IN_BED; with the debug attribute (0x5114) also
 * bit 1 = PIR level, bit 2 = radar OUT level, both live. */
static void occ_update(void) {
	u8 occ = s_in_bed ? BED_OCC_IN_BED : 0;
	if(zcl_occupAttr.bed_debug) {
		if(gpio_read(GPIO_PIR) ? PIR_ON : !PIR_ON)
			occ |= BED_OCC_DBG_PIR;
		if(rc2417_read_out())
			occ |= BED_OCC_DBG_RADAR;
	}
	if(zcl_occupAttr.occupancy != occ) {
		zcl_occupAttr.occupancy = occ;
		g_sensorAppCtx.reportFlg = FLG_CHECK_REPORT; // check report table -> report goes out
	}
}

static void bed_send_attr(u16 cluster, u16 attr);

/* Reporting entry for this attribute: with on_change it counts when it reports changes,
 * else only when a button press makes it report (minInterval > 0, see app_set_thb_report) */
static int has_report(u16 cluster, u16 attr, int on_change) {
	for(int i = 0; i < ZCL_REPORTING_TABLE_NUM; i++) {
		reportCfgInfo_t *e = &reportingTab.reportCfgInfo[i];
		if(e->used && e->clusterID == cluster && e->attrID == attr
			&& e->endPoint == SENSOR_DEVICE_ENDPOINT && e->maxInterval != 0xFFFF
			&& (on_change || e->minInterval != 0))
			return 1;
	}
	return 0;
}

#ifdef ZCL_ON_OFF
/* On/Off attribute = IN_BED, so Tasmota's main page shows the last bed state as Power ON/OFF.
 * The remote On/Off commands of upstream are not used in the bed build. */
static void onoff_update(int button) {
	u8 v = s_in_bed ? ZCL_ONOFF_STATUS_ON : ZCL_ONOFF_STATUS_OFF;
	int changed = (g_zcl_onOffAttrs.onOff != v);
	g_zcl_onOffAttrs.onOff = v;
	if(button ? !has_report(ZCL_CLUSTER_GEN_ON_OFF, ZCL_ATTRID_ONOFF, 0)
		: (changed && !has_report(ZCL_CLUSTER_GEN_ON_OFF, ZCL_ATTRID_ONOFF, 1)))
		bed_send_attr(ZCL_CLUSTER_GEN_ON_OFF, ZCL_ATTRID_ONOFF);
	if(changed)
		g_sensorAppCtx.reportFlg = FLG_CHECK_REPORT;	// a reporting entry, if any, sends it
}

/* On/Off/Toggle command from the coordinator (e.g. Tasmota's button): not a setting
 * in the bed build, answer with the real state */
void bed_onoff_cmd(void) {
	g_zcl_onOffAttrs.onOff = 0xff;	// force a send
	onoff_update(0);
}
#else
#define onoff_update(b)
#endif

static void bed_set_state(u8 in_bed) {
	if(s_in_bed == in_bed)
		return;	// no change: no radio traffic
	s_in_bed = in_bed;
	occ_update();
#if USE_BED_LIGHT
	if(zcl_occupAttr.light_on_occ)
		light_measure_send(1);	// goes out with the new bed state
#endif
	onoff_update(0);	// On/Off attribute (Tasmota "Power") follows IN_BED
}

/*******************************************************************
 * Heartbeat (IN_BED only)
 */
static s32 hb_timer_cb(void *arg) {
	s_hb_timer = NULL;
	/* A pending quiet timer or a running check ends in a check, which re-arms the heartbeat. */
	if(!s_quiet_timer && s_meas == MEAS_IDLE)
		meas_start();
	return -1;
}

static void hb_arm(void) {
	timer_cancel(&s_hb_timer);
	s_hb_timer = TL_ZB_TIMER_SCHEDULE(hb_timer_cb, NULL, heartbeat_ms());
}

/*******************************************************************
 * Radar check
 */
static void meas_stop(void) {
	timer_cancel(&s_meas_timer);
	s_meas = MEAS_IDLE;
	rc2417_go_sleep();	// AT+SLEEP, radar unpowered, OUT wakeup off
}

/* result: 1 = presence, 0 = none, 2 = no answer (radar disabled): keep the state */
static void meas_finish(u8 result) {
	meas_stop();
	if(result == 1) {
		s_absent = 0;
		bed_set_state(1);
	} else if(result == 0) {
		if(s_in_bed && s_absent < zcl_occupAttr.bed_confirm) {
			s_absent++;
			/* confirm the empty bed with another check: radar off for 1 s first (a clean power-up) */
			s_meas = MEAS_WAIT;
			s_meas_timer = TL_ZB_TIMER_SCHEDULE(meas_timer_cb, NULL, 1000);
			return;
		}
		s_absent = 0;
		bed_set_state(0);
	}
	if(s_in_bed)
		hb_arm();
	else
		timer_cancel(&s_hb_timer);
}

static s32 meas_timer_cb(void *arg) {
	if(s_meas == MEAS_WAIT) {
		s_meas_timer = NULL;
		meas_start();
		return -1;
	}
	if(s_meas == MEAS_SETTLE) {
		s_meas = MEAS_SAMPLE;
		return (zcl_occupAttr.bed_sample ? zcl_occupAttr.bed_sample : DEF_BED_SAMPLE_SEC) * 1000; // new period
	}
	// end of the sample window (presence would have ended it already)
	s_meas_timer = NULL;
	meas_finish(rc2417_read_out() ? 1 : 0);
	return -1;
}

static void meas_start(void) {
	if(!zcl_occupAttr.radar_en) {	// radar switched off (0x5108): no check possible
		meas_finish(2);
		return;
	}
	timer_cancel(&s_meas_timer);
	s_meas = MEAS_CFG;
	rc2417_wake_and_start();	// power on + non-blocking configuration (rc2417_task)
}

/* Main loop part of a check */
static void meas_task(void) {
	switch(s_meas) {
	case MEAS_CFG:
		if(rc2417_busy())
			break;
		if(!rc2417_is_powered()) {	// radar disabled meanwhile
			meas_finish(2);
			break;
		}
		if(zcl_occupAttr.bed_settle) {
			s_meas = MEAS_SETTLE;
			s_meas_timer = TL_ZB_TIMER_SCHEDULE(meas_timer_cb, NULL, zcl_occupAttr.bed_settle * 1000);
		} else {	// no warm-up (radar always running): straight to the sample window
			s_meas = MEAS_SAMPLE;
			s_meas_timer = TL_ZB_TIMER_SCHEDULE(meas_timer_cb, NULL,
					(zcl_occupAttr.bed_sample ? zcl_occupAttr.bed_sample : DEF_BED_SAMPLE_SEC) * 1000);
		}
		break;
	case MEAS_SAMPLE:
		if(rc2417_read_out())
			meas_finish(1);	// presence: no need to wait for the rest of the window
		break;
	default:
		break;
	}
}

/*******************************************************************
 * PIR quiet timer
 */
static s32 quiet_timer_cb(void *arg) {
	if(gpio_read(GPIO_PIR) ? PIR_ON : !PIR_ON)
		return 0;	// PIR still active: wait another period
	s_quiet_timer = NULL;
	meas_start();
	return -1;
}

static void pir_activity(u8 rising) {
	if(s_meas != MEAS_IDLE)
		meas_stop();	// movement: no radar while someone moves
	s_absent = 0;
	timer_cancel(&s_quiet_timer);
	s_quiet_timer = TL_ZB_TIMER_SCHEDULE(quiet_timer_cb, NULL, quiet_ms());
#if USE_BLINK_LED
	if(rising && zcl_occupAttr.led_motion)
		light_blink_start(1, 50, 50);
#endif
}

/*******************************************************************
 * @brief	Task PIR / bed logic, called from the main loop
 */
void task_pir(void) {
	if(s_last_pir == 0xff) {	// first call
#ifdef ZCL_ON_OFF
		g_zcl_onOffAttrs.onOff = ZCL_ONOFF_STATUS_OFF;	// not the NV value: follows IN_BED
#endif
#if USE_BED_LIGHT
		light_arm();
#endif
	}
	u8 pir_on = gpio_read(GPIO_PIR) ? PIR_ON : !PIR_ON;
	if(pir_on != s_last_pir) {
		if(s_last_pir != 0xff || pir_on)
			pir_activity(pir_on);
		s_last_pir = pir_on;
	}
	meas_task();
#if RC2417_ALWAYS_ON
	/* The radar runs all the time: when it stops seeing presence while IN_BED, check at once
	 * instead of waiting for the heartbeat (leaving the bed can be quicker than the radar's hold). */
	u8 out = rc2417_read_out();
	if(s_last_out && !out && s_in_bed && s_meas == MEAS_IDLE && !s_quiet_timer)
		meas_start();
	/* Radar-only (0x5115): OFF_BED and the radar starts seeing someone -> quiet timer, as a PIR edge would
	 * (no LED, no abort); presence gone before it expires -> no check. IN_BED is then reached after
	 * 'delay' s of continuous radar presence even without a PIR. */
	if(zcl_occupAttr.bed_radar_only && !s_in_bed && s_meas == MEAS_IDLE) {
		if(out && !s_last_out && !s_quiet_timer)
			s_quiet_timer = TL_ZB_TIMER_SCHEDULE(quiet_timer_cb, NULL, quiet_ms());
		else if(!out && s_last_out && s_quiet_timer && !(gpio_read(GPIO_PIR) ? PIR_ON : !PIR_ON))
			TL_ZB_TIMER_CANCEL(&s_quiet_timer);
	}
	s_last_out = out;
#endif
	if(zcl_occupAttr.bed_debug)
		occ_update();
#if PM_ENABLE
#if (!PIR_ON)
	cpu_set_gpio_wakeup(GPIO_PIR, pir_on, 1);
#else
	cpu_set_gpio_wakeup(GPIO_PIR, !pir_on, 1);	// wake up on the next PIR edge
#endif
	if(s_meas == MEAS_SAMPLE)
		cpu_set_gpio_wakeup(RC2417_OUT_PIN, Level_High, 1);	// presence ends the window at once
	else if(zcl_occupAttr.bed_debug)
		cpu_set_gpio_wakeup(RC2417_OUT_PIN, !rc2417_read_out(), 1);	// debug: every OUT change
#if RC2417_ALWAYS_ON
	else if(s_in_bed || zcl_occupAttr.bed_radar_only)
		cpu_set_gpio_wakeup(RC2417_OUT_PIN, !rc2417_read_out(), 1);	// wake up on OUT changes
#endif
	else
		cpu_set_gpio_wakeup(RC2417_OUT_PIN, 0, 0);
#endif
}

/* A bed setting was written: a running heartbeat gets the new period */
void bed_cfg_changed(void) {
	if(s_hb_timer)
		hb_arm();
#if USE_BED_LIGHT
	light_arm();	// new period
#endif
	occ_update();	// debug bits on/off
}

/* Send one attribute of endpoint 1 now: to the binding if there is one, else to the coordinator */
static void bed_send_attr(u16 cluster, u16 attr) {
	if(!zb_isDeviceJoinedNwk() || g_sensorAppCtx.linkDown)
		return;
	zclAttrInfo_t *a = zcl_findAttribute(SENSOR_DEVICE_ENDPOINT, cluster, attr);
	if(!a)
		return;
	epInfo_t dst;
	TL_SETSTRUCTCONTENT(dst, 0);
	dst.profileId = HA_PROFILE_ID;
	if(zb_bindingTblSearched(cluster, SENSOR_DEVICE_ENDPOINT)) {
		dst.dstAddrMode = APS_DSTADDR_EP_NOTPRESETNT;
	} else {
		dst.dstAddrMode = APS_SHORT_DSTADDR_WITHEP;
		dst.dstAddr.shortAddr = 0x0000;
		dst.dstEp = 1;
	}
	zcl_sendReportCmd(SENSOR_DEVICE_ENDPOINT, &dst, TRUE, ZCL_FRAME_SERVER_CLIENT_DIR,
		cluster, a->id, a->type, a->data);
}

#if USE_BED_LIGHT
/*******************************************************************
 * Light sensor test (PB6): measuredValue of cluster 0x0400 = voltage in mV / 10
 * (voltage * 100), sent every 'light_interval' s and on IN_BED changes.
 */
static ev_timer_event_t *s_light_timer;

/* Light sensor = resistor from Vbat to PB6, photo element from PB6 to GND (dark: PB6 = Vbat).
 * r = U / (Ubat - U) is proportional to the photo element's resistance, and log(lux) is
 * close to linear in log(r). Calibration by the user (2026-12-12, Ubat 3.20 V):
 * 2 lux = 0.15 V, 13 lux = 0.07 V, 77 lux = 0.03 V.
 * Table: 10000*log10(r*1e6) -> 10000*log10(lux), descending r; linear in between,
 * end slopes outside. */
static const s32 light_cal[][2] = {
	{ 46918,  3010 },	//  2 lux
	{ 43496, 11139 },	// 13 lux
	{ 39761, 18865 },	// 77 lux
};
#define LIGHT_CAL_N	(sizeof(light_cal) / sizeof(light_cal[0]))

static u16 light_zlx(u32 adc_bat, u32 adc_lx) {
	if(adc_lx >= adc_bat || adc_bat - adc_lx < (adc_bat >> 6))
		return 0;	// dark (photo element blocks): too low to be measured
	u32 r = (adc_lx * 100000) / (adc_bat - adc_lx);	// r * 1e5 (adc values < 32768: no overflow)
	if(r < 1)
		r = 1;
	s32 lr = (s32)calk_10000_log10(r) + 10000;	// 10000*log10(r * 1e6)
	int i = 0;
	while(i < (int)LIGHT_CAL_N - 2 && lr < light_cal[i + 1][0])
		i++;
	s32 x0 = light_cal[i][0], y0 = light_cal[i][1];
	s32 x1 = light_cal[i + 1][0], y1 = light_cal[i + 1][1];
	s32 ll = y0 + (lr - x0) * (y1 - y0) / (x1 - x0);	// 10000*log10(lux)
	if(ll < 0)
		return 0;	// below 1 lux
	if(ll > 0xfffd)
		ll = 0xfffd;
	return (u16)(ll + 1);	// ZCL: MeasuredValue = 10000*log10(lux) + 1
}

#define LIGHT_SEND_DELTA	414	// 10000*log10(1.1): send only on a light change above 10 %
static u16 s_light_sent = 0xffff;	// last value sent, 0xffff = none yet

/* Measure; send when forced (IN_BED change, button) or when the light changed by more than 10 % */
static void light_measure_send(int force) {
	gpio_set_func(GPIO_LIGHT_ADC, AS_GPIO);
	gpio_set_output_en(GPIO_LIGHT_ADC, 0);
	gpio_set_input_en(GPIO_LIGHT_ADC, 0);
	gpio_setup_up_down_resistor(GPIO_LIGHT_ADC, PM_PIN_UP_DOWN_FLOAT);
	battery_detect(0);
	u32 adc_bat = adc_average;	// same scale as adc_lx
	adc_channel_init(SHL_ADC_LIGHT);
	u32 adc_lx = get_adc_mv(1);
	u32 mv = (adc_lx * ADC_BAT_VREF_MV) >> 12;
	if(zcl_occupAttr.bed_debug)
		g_zcl_illuminanceAttrs.measuredVal = (u16)((mv + 5) / 10);	// debug: raw voltage * 100
	else
		g_zcl_illuminanceAttrs.measuredVal = light_zlx(adc_bat, adc_lx);
	u16 v = g_zcl_illuminanceAttrs.measuredVal;
	sws_printf("Light: %d mV, %d zlx\n", mv, v);
	if(!force && !zcl_occupAttr.bed_debug && s_light_sent != 0xffff) {
		u16 d = (v > s_light_sent) ? v - s_light_sent : s_light_sent - v;
		if(d <= LIGHT_SEND_DELTA && (v == 0) == (s_light_sent == 0))
			return;	// change within 10 %: no radio traffic
	}
	if(zb_isDeviceJoinedNwk() && !g_sensorAppCtx.linkDown)
		s_light_sent = v;
	bed_send_attr(ZCL_CLUSTER_MS_ILLUMINANCE_MEASUREMENT, ZCL_ATTRID_MEASURED_VALUE);
}

static s32 light_timer_cb(void *arg) {
	light_measure_send(0);
	return 0;	// same period
}

static void light_arm(void) {
	timer_cancel(&s_light_timer);
	if(zcl_occupAttr.light_interval)
		s_light_timer = TL_ZB_TIMER_SCHEDULE(light_timer_cb, NULL, (u32)zcl_occupAttr.light_interval * 1000);
}
#endif

/* Button press: report occupancy. app_set_thb_report() covers only reporting entries with
 * minInterval > 0 (minInterval 0 = on change only), and a freshly paired device may have none:
 * send it here then, to the binding if there is one, else to the coordinator. */
void bed_button_report(void) {
	if(!zb_isDeviceJoinedNwk() || g_sensorAppCtx.linkDown)
		return;
#if USE_BED_LIGHT
	light_measure_send(1);	// button: always sent
#endif
	onoff_update(1);
	if(has_report(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, ZCL_ATTRID_OCCUPANCY, 0))
		return;	// app_set_thb_report() sends it
	bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, ZCL_ATTRID_OCCUPANCY);
}

#endif // USE_BED_LOGIC
