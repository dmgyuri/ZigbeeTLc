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
 * PRESENCE mode (chosen while joining, 0x513D = 1): the same state machine as a room sensor. "IN_BED" is
 * then "occupied"; only the radar decides (zones 1 and 2, up to ~5 m), the PIR is ignored: its edges
 * would restart the quiet time and a person moving about would never count. ~60 s to enter and to leave.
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
#include "sensor_pir.h"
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
static ev_timer_event_t *s_leave_timer;	// IN_BED, radar OUT low: OFF_BED check when it expires
static ev_timer_event_t *s_rejoin_timer;	// running after OFF_BED: presence -> immediate check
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

static u8 presence_mode(void) {
	return zcl_occupAttr.dev_mode == BED_MODE_PRESENCE;
}

/* PIR level as the logic sees it: never active in PRESENCE mode */
static u8 pir_active(void) {
	return !presence_mode() && (gpio_read(GPIO_PIR) ? PIR_ON : !PIR_ON);
}

static u8 radar_only(void) {
	return zcl_occupAttr.bed_radar_only || presence_mode();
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
static void state_send(void);
#if RADAR_STRESS_TEST
static void stress_start(void);
#endif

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

static s32 rejoin_timer_cb(void *arg) {
	s_rejoin_timer = NULL;
	return -1;
}

/*******************************************************************
 * Bed state delivery: Occupancy (0x0406/0x0000) and On/Off are sent directly, with APS ack (end to end:
 * the coordinator's Zigbee chip acknowledges; the stack retries ~3x). v0156: resent until BOTH frames are
 * acknowledged, with no limit: a watchdog timer sends the current state again after 15 s, then 30 s, 60 s
 * ... at most every 5 min; also while the link is down (the attempt then waits for the rejoin) and when a
 * frame got no confirm at all. A newer state replaces the pending one. (v0143: max 8 resends, dropped
 * while the link was down; a lost IN_BED waited for the button, 2026-12-25.)
 * The reporting table would send the same unacknowledged: its entries are marked as sent.
 */
#define STATE_RETRY_MS		15000
#define STATE_RETRY_MAX_MS	300000
#ifdef ZCL_ON_OFF
#define STATE_ACK_ALL		3	// bit 0 Occupancy, bit 1 On/Off
#else
#define STATE_ACK_ALL		1
#endif
static ev_timer_event_t *s_state_retry_timer;
static u32 s_state_backoff;
static u8 s_state_pending;	// 1 = the current state is not acknowledged yet
static u8 s_state_acked;	// frames acknowledged (STATE_ACK_ALL = done)

/* Reporting entries of this attribute: value counts as reported (no second, unacknowledged copy) */
static void rep_mark_sent(u16 cluster, u16 attr) {
	zclAttrInfo_t *a = zcl_findAttribute(SENSOR_DEVICE_ENDPOINT, cluster, attr);
	if(!a)
		return;
	u8 len = zcl_getAttrSize(a->type, a->data);
	if(len > REPORTABLE_CHANGE_MAX_ANALOG_SIZE)
		len = REPORTABLE_CHANGE_MAX_ANALOG_SIZE;
	for(int i = 0; i < ZCL_REPORTING_TABLE_NUM; i++) {
		reportCfgInfo_t *e = &reportingTab.reportCfgInfo[i];
		if(e->used && e->clusterID == cluster && e->attrID == attr && e->endPoint == SENSOR_DEVICE_ENDPOINT)
			memcpy(e->prevData, a->data, len);
	}
}

static s32 state_retry_cb(void *arg);

/* Send the current state (both frames) and arm the watchdog for the next attempt */
static void state_send(void) {
	s_state_pending = 1;
	s_state_acked = 0;
	timer_cancel(&s_state_retry_timer);
	s_state_retry_timer = TL_ZB_TIMER_SCHEDULE(state_retry_cb, NULL, s_state_backoff);
	if(!zb_isDeviceJoinedNwk() || g_sensorAppCtx.linkDown)
		return;	// no network now: the watchdog tries again
	bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, ZCL_ATTRID_OCCUPANCY);
	rep_mark_sent(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, ZCL_ATTRID_OCCUPANCY);
#ifdef ZCL_ON_OFF
	bed_send_attr(ZCL_CLUSTER_GEN_ON_OFF, ZCL_ATTRID_ONOFF);
	rep_mark_sent(ZCL_CLUSTER_GEN_ON_OFF, ZCL_ATTRID_ONOFF);
#endif
}

static s32 state_retry_cb(void *arg) {
	s_state_retry_timer = NULL;
	if(!s_state_pending)
		return -1;
	zcl_occupAttr.state_resends++;	// 0x513C
	s_state_backoff <<= 1;
	if(s_state_backoff > STATE_RETRY_MAX_MS)
		s_state_backoff = STATE_RETRY_MAX_MS;
	state_send();
	return -1;
}

/* A new bed state: send it, retries from 15 s again */
static void state_send_new(void) {
	s_state_backoff = STATE_RETRY_MS;
	state_send();
	app_rejoinHint();	// network lost: try to rejoin now
}

/* Network (back): a state that could not be delivered goes out in 2 s, not after the rest of the backoff */
static void state_joined(void) {
	if(!s_state_pending)
		return;
	s_state_backoff = STATE_RETRY_MS / 2;	// doubled by state_retry_cb()
	timer_cancel(&s_state_retry_timer);
	s_state_retry_timer = TL_ZB_TIMER_SCHEDULE(state_retry_cb, NULL, 2000);
}

/* APS data confirm of endpoint 1 (zcl_appCb.c): both bed state frames acknowledged -> done */
void bed_aps_cnf(u16 cluster, u8 status) {
	u8 bit;
	if(cluster == ZCL_CLUSTER_MS_OCCUPANCY_SENSING)
		bit = 1;
#ifdef ZCL_ON_OFF
	else if(cluster == ZCL_CLUSTER_GEN_ON_OFF)
		bit = 2;
#endif
	else
		return;
	if(!s_state_pending)
		return;
	if(status != APS_STATUS_SUCCESS) {
		sws_printf("bed: state not acked %04x:%02x\n", cluster, status);
		return;	// the watchdog sends it again
	}
	/* (an Occupancy confirm can also belong to another 0x0406 attribute sent at the same time, e.g. a
	 * radar fault flag: rare; then a lost state frame would not be resent) */
	s_state_acked |= bit;
	if(s_state_acked == STATE_ACK_ALL) {
		s_state_pending = 0;
		timer_cancel(&s_state_retry_timer);
	}
}

#if RADAR_PWR_FET && !RADAR_STRESS_TEST
/* FET build: every 10 min a tick; every 30 min the radar's serial line is listened to for 6 s (nothing
 * sent); after 24 h without a normal bed cycle (IN_BED for >= 1 h, then OFF_BED) the radar is restarted
 * by a power-cycle. A working radar in normal use sees such a cycle every day: no restart, no battery.
 * v0162 (user 2026-12-30: a silently hung radar kept IN_BED): also after radar OUT stayed high for 8 h
 * (v0162: 12 h) without any change, and again every 8 h; every OUT change (also a dropout that IN_BED tolerates) starts
 * the 8 h again, it shows that the radar works.
 * v0164 (user 2026-12-30): the same after OUT stayed low for 18 h (hung in OFF_BED). The state is kept: OUT is ignored until RADAR_SETTLE_MS after the configuration, then a
 * sleeper is seen again, or OUT low goes the normal way to OFF_BED (leave time, check, verification). */
#define FET_TICK_MS			(10 * 60 * 1000)
#define FET_LISTEN_TICKS	3		// 30 min
#define FET_INBED_TICKS		6		// 1 h
#define FET_DAILY_TICKS		144		// 24 h
#define FET_STUCK_TICKS		49		// 8 h (+ up to 10 min: OUT rises between two ticks)
#define FET_STUCK_LOW_TICKS	109		// 18 h, OUT low
static u16 s_fet_now, s_fet_in_start, s_fet_nocycle;
static u16 s_fet_out_ref;	// last change of radar OUT, or last configuration
static u8 s_verify;			// (defined below: verification running)
static s32 fet_timer_cb(void *arg) {
	s_fet_now++;
	s_fet_nocycle++;
	u8 stuck = (u16)(s_fet_now - s_fet_out_ref) >= (s_last_out ? FET_STUCK_TICKS : FET_STUCK_LOW_TICKS);
	/* not during a check or verification (they read OUT), refused during a calibration: next tick then */
	if((stuck || s_fet_nocycle >= FET_DAILY_TICKS) && zcl_occupAttr.radar_en
		&& s_meas == MEAS_IDLE && !s_verify && rc2417_fet_restart()) {
		s_fet_nocycle = 0;
		s_fet_out_ref = s_fet_now;
		if(stuck) {
			zcl_occupAttr.radar_stuck++;
			bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x513F);
		} else {
			zcl_occupAttr.radar_daily++;
			bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x513B);
		}
	} else if(s_fet_now % FET_LISTEN_TICKS == 0)
		rc2417_listen_start();
	return 0;
}
static void fet_start(void) {
	TL_ZB_TIMER_SCHEDULE(fet_timer_cb, NULL, FET_TICK_MS);
}
#endif

static void bed_set_state(u8 in_bed) {
	if(s_in_bed == in_bed)
		return;	// no change: no radio traffic
	s_in_bed = in_bed;
#if RADAR_PWR_FET && !RADAR_STRESS_TEST
	if(in_bed)
		s_fet_in_start = s_fet_now;
	else if(presence_mode() || (u16)(s_fet_now - s_fet_in_start) >= FET_INBED_TICKS)
		s_fet_nocycle = 0;	// normal bed cycle: the radar works
#endif
	timer_cancel(&s_leave_timer);
	timer_cancel(&s_rejoin_timer);
	/* OFF_BED from a sleeper the radar lost for a while: when it sees him again soon, IN_BED comes
	 * back after one check instead of the quiet time (a sleeper's presence flickers, the quiet time
	 * restarted with each gap: ~10 min OFF_BED at night, 2026-12-15) */
	if(!in_bed && zcl_occupAttr.bed_rejoin)
		s_rejoin_timer = TL_ZB_TIMER_SCHEDULE(rejoin_timer_cb, NULL, (u32)zcl_occupAttr.bed_rejoin * 60000);
	occ_update();
#if USE_BED_LIGHT
	if(zcl_occupAttr.light_on_occ)
		light_measure_send(1);	// goes out with the new bed state
#endif
#ifdef ZCL_ON_OFF
	g_zcl_onOffAttrs.onOff = in_bed ? ZCL_ONOFF_STATUS_ON : ZCL_ONOFF_STATUS_OFF;	// Tasmota "Power"
#endif
	state_send_new();
}

/*******************************************************************
 * Heartbeat (IN_BED only)
 */
static s32 hb_timer_cb(void *arg) {
	s_hb_timer = NULL;
	/* A pending quiet timer, leave timer or a running check ends in a check, which re-arms the heartbeat. */
	if(!s_quiet_timer && !s_leave_timer && s_meas == MEAS_IDLE)
		meas_start();
	return -1;
}

static void hb_arm(void) {
	timer_cancel(&s_hb_timer);
	s_hb_timer = TL_ZB_TIMER_SCHEDULE(hb_timer_cb, NULL, heartbeat_ms());
}

/*******************************************************************
 * OFF_BED verification (0x5129 min, 0 = off)
 *
 * A still sleeper drops out of the radar at the normal thresholds now and then. So when a check finds
 * the bed empty in IN_BED, OFF_BED is not reported at once: OUT is sampled every second for 0x5129
 * min; presence = OUT high in at least 0x512B samples of the last 30 s. Presence ends the
 * verification (IN_BED kept, normal checks again), OFF_BED after 0x5129 min without presence.
 * v0152: no radar commands any more (v0145..v0151 switched the radar to sensitive settings here:
 * every runtime reconfiguration kept the MCU and the radar at 7-8 mA for ~5 s, and the radars hung,
 * user's measurements 2026-12-23). 0x512A is not used.
 */
#define VERIFY_TICK_MS		1000
#define VERIFY_SKIP_MS		4000	// after (re)configuration: the radar reports a short presence after a restart
static ev_timer_event_t *s_verify_timer;
static u8 s_verify;			// 1 = verification running
static u32 s_verify_hits;	// bit i = OUT high i s ago (last 30 samples)
static u16 s_verify_left;	// s without presence until OFF_BED
static u16 s_verify_skip;	// samples ignored after a reconfiguration
static ev_timer_event_t *s_settle_timer;	// running: the radar was just configured/checked, OUT not valid
static u8 s_cfg_was_running;
#define RADAR_SETTLE_MS		8000	// after commands the radar resumes tracking ("RUN") only after a while

static s32 settle_timer_cb(void *arg) {
	s_settle_timer = NULL;
	return -1;
}

static void verify_state_send(void) {
	if(zcl_occupAttr.verify_state != s_verify) {
		zcl_occupAttr.verify_state = s_verify;
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x512D);
	}
}

static void verify_radar(u8 on) {
	(void)on;	// v0152: the radar keeps its settings (no runtime AT commands)
	s_verify_skip = 0;
}

static void verify_stop(void) {
	if(!s_verify)
		return;
	timer_cancel(&s_verify_timer);
	s_verify = 0;
	verify_radar(0);	// normal thresholds and timing again
	verify_state_send();
}

static u8 popcount30(u32 v) {
	u8 n = 0;
	v &= 0x3fffffff;
	while(v) {
		n += v & 1;
		v >>= 1;
	}
	return n;
}

static s32 verify_timer_cb(void *arg) {
	if(rc2417_cfg_running()) {
		s_verify_skip = VERIFY_SKIP_MS / VERIFY_TICK_MS;	// radar not tracking yet
		return 0;
	}
	if(s_verify_skip) {
		s_verify_skip--;
		return 0;
	}
	s_verify_hits = (s_verify_hits << 1) | (rc2417_read_out() ? 1 : 0);
	if(popcount30(s_verify_hits) >= (zcl_occupAttr.verify_hits ? zcl_occupAttr.verify_hits : DEF_VERIFY_HITS)) {
		/* presence: still in bed; sensitive mode only for the window (user 2026-12-20): normal
		 * settings and checks again, a new drop-out starts a new verification */
		sws_puts("bed: verify presence\n");
		s_verify_timer = NULL;
		verify_stop();
		if(s_in_bed)
			hb_arm();
		return -1;
	}
	if(s_verify_left > VERIFY_TICK_MS / 1000) {
		s_verify_left -= VERIFY_TICK_MS / 1000;
		return 0;
	}
	// no presence for the whole window: the bed is empty
	s_verify_timer = NULL;
	verify_stop();
	s_absent = 0;
	bed_set_state(0);
	timer_cancel(&s_hb_timer);
	return -1;
}

/* IN_BED and a check found nobody: verify instead of OFF_BED. Returns 0 if verification is off. */
static int verify_start(void) {
	if(!zcl_occupAttr.verify_min || !zcl_occupAttr.radar_en)
		return 0;
	if(!s_verify) {
		s_verify = 1;
		verify_radar(1);
		verify_state_send();
	}
	s_verify_hits = 0;
	s_verify_left = (u16)zcl_occupAttr.verify_min * 60;
	timer_cancel(&s_verify_timer);
	s_verify_timer = TL_ZB_TIMER_SCHEDULE(verify_timer_cb, NULL, VERIFY_TICK_MS);
	timer_cancel(&s_hb_timer);	// the verification watches all the time
	return 1;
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
		if(s_in_bed && verify_start())
			return;	// OFF_BED only after the verification window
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
	if(s_verify)
		return;	// the verification watches the radar already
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
		if(rc2417_busy() || s_settle_timer)
			break;	// (just configured: a sleeper is not seen at once)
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

/* IN_BED: radar OUT stayed low for bed_leave s */
static s32 leave_timer_cb(void *arg) {
	s_leave_timer = NULL;
	if(s_in_bed && s_meas == MEAS_IDLE && !s_quiet_timer)
		meas_start();
	return -1;
}

/*******************************************************************
 * PIR quiet timer
 */
/* Radar-only entry: OUT may drop for a few seconds now and then (a still person, a weaker radar:
 * unit 0x1250 2026-12-20 flickered and never reached IN_BED because each drop cancelled the quiet
 * time). A drop cancels the quiet time only after ENTRY_GAP_MS without presence. */
#define ENTRY_GAP_MS	20000
static ev_timer_event_t *s_gone_timer;	// OUT low in OFF_BED: runs ENTRY_GAP_MS, then quiet time off

static s32 gone_timer_cb(void *arg) {
	s_gone_timer = NULL;
	if(!pir_active())
		timer_cancel(&s_quiet_timer);	// nobody for ENTRY_GAP_MS: no IN_BED
	return -1;
}

static s32 quiet_timer_cb(void *arg) {
	if(pir_active())
		return 0;	// PIR still active: wait another period
	s_quiet_timer = NULL;
#if RC2417_ALWAYS_ON
	/* radar-only: presence (with gaps < ENTRY_GAP_MS) for the whole quiet time is the proof itself;
	 * a 3 s check could fall into a gap */
	if(radar_only() && !s_in_bed && s_meas == MEAS_IDLE && !s_verify
		&& (rc2417_read_out() || s_gone_timer)) {
		timer_cancel(&s_gone_timer);
		s_absent = 0;
		bed_set_state(1);
		hb_arm();
		return -1;
	}
#endif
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
 * Radar calibration for the place under the bed (3 short button presses, at most 2 min)
 *
 * Bed frames damp the radar very differently (wood + foam vs a metal spring mesh), so the zone 1
 * thresholds (R1TH static, MR1TH motion; higher = less sensitive) are found on the spot:
 *  0..5 s: the user walks away (radar configured with fast timing and HOLD 1 s, not observed).
 *  Empty phase (LED breathes slowly): binary search for the lowest R1TH without presence (E). The phase
 *    ends only when the radar has reported "empty" at E: while it sees something even at the least
 *    sensitive threshold, that test is repeated.
 *  Occupied phase (LED breathes fast = lie down now): R1TH = E, wait until the radar reports presence,
 *    then binary search above E for the highest R1TH still seeing the person (O).
 *  At 2 min the upward search ends with the best threshold so far; the person never seen (or the bed
 *  never empty) within 2 min: failed, 10 fast blinks, settings unchanged.
 * Each step configures only the two thresholds, waits for the radar's "RUN" (back to tracking), then
 * CAL_SETTLE_MS, and watches OUT.
 * Result R1TH = E + (O - E) / 8 (closer to the empty-bed limit: a still sleeper is weaker than someone
 * lying down), MR1TH = R1TH + 4; saved, reported in 0x511E (status), 0x511F (E), 0x5120 (O), 0x5102.
 */
#define CAL_MAX_MS			120000
#define CAL_LEAVE_MS		5000	// no observation before: the user walks out of the radar range
#define CAL_SETTLE_MS		2000	// after "RUN": the radar reports a short presence after a restart
#define CAL_SEEN_PCT		30		// presence = OUT high in at least this share of the observation
#define CAL_OBS_EMPTY_MS	8000	// a false static presence builds up slowly (3 s: clean even at R1TH 1,
										// while 2 gave false presence in normal operation)
#define CAL_EMPTY_MAX_MS	65000	// empty phase ends here with the best clean threshold so far
#define CAL_OBS_OCC_MS		3000
#define CAL_OCC_WIN_MS		2000	// occupied phase, waiting for the person: window of the presence share
#define CAL_TICK_MS			20
#define CAL_TH_MIN			1
#define CAL_TH_MAX			99
#define CAL_MARGIN_OK		6
#define CAL_R_MAX			12	// R1TH 12 / MR1TH 14 detect a still sleeper; calibrated 14/18 lost him at night (2026-12-17)

enum { CAL_IDLE = 0, CAL_CFG, CAL_SETTLE, CAL_OBS, CAL_WAIT_OCC, CAL_WAIT_EMPTY };
#define CAL_EMPTY_QUIET_MS	3000	// start: OUT low this long at the start threshold = room empty, radar settled
#define CAL_TH_START		40
#define CAL_TH_SEARCH_MIN	4	// empty search range: R1TH 2 was too sensitive in practice

static struct {
	u8 state;
	u8 occ_phase;	// 0: empty bed, 1: occupied
	u8 lo, hi, th, seen;
	u8 empty_ok;	// a test at hi saw nothing in the empty bed
	u8 occ_seen;	// occupied phase: the person was seen at E
	u8 empty_wait;	// start: waiting for a quiet radar at CAL_TH_START
	u8 occ_max;	// occupied phase, waiting at E: best presence share of a window, % (logged on failure)
	u16 n_obs, n_high;	// OUT samples in the observation / high ones
	u32 t_start, t_phase, t_occ;
} s_cal;

/* LED breathing: PD3 = PWM1_N (TLSR8258), LED active low -> brightness ~ duty */
#define CAL_PWM_ID		1
#define CAL_PWM_CYCLE	24000	// 1 kHz at 24 MHz
static void cal_led_start(void) {
	light_blink_stop();
	reg_clk_en0 |= FLD_CLK0_PWM_EN;
	reg_pwm_clk = 0;	// = system clock
	pwm_set_mode(CAL_PWM_ID, PWM_NORMAL_MODE);
	pwm_set_phase(CAL_PWM_ID, 0);
	pwm_set_cycle_and_duty(CAL_PWM_ID, CAL_PWM_CYCLE, 0);
	pwm_start(CAL_PWM_ID);
	gpio_set_func(GPIO_LED, AS_PWM1_N);
}

/* Empty phase: slow breath (3 s); occupied phase (lie down now): fast (1 s) */
static void cal_led_update(u32 t_ms) {
	u32 period = s_cal.occ_phase ? 1000 : 3000;
	u32 p = (s_cal.occ_phase ? t_ms - s_cal.t_occ : t_ms) % period;
	u32 x = (p < period / 2 ? p : period - p) * 2000 / period;	// 0..1000..0
	u32 duty = (x * x / 1000) * (CAL_PWM_CYCLE / 1000);	// square: looks smooth to the eye
	pwm_set_cmp(CAL_PWM_ID, duty);
}

static void cal_led_stop(void) {
	pwm_stop(CAL_PWM_ID);
	gpio_set_func(GPIO_LED, AS_GPIO);
	gpio_set_output_en(GPIO_LED, 1);
	light_off();
}

/* Calibration progress for the coordinator: 1 empty phase, 2 occupied phase, 100 ok, 0 failed */
static void cal_progress(u8 v) {
	zcl_occupAttr.cal_progress = v;
	bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5123);
}

static u32 cal_ms(void) {
	return (clock_time() - s_cal.t_start) / CLOCK_16M_SYS_TIMER_CLK_1MS;
}

/* Trace for the coordinator (0x5126): "th:pct " per test, "|" when the occupied phase starts */
static void cal_log_add(const char *txt) {
	u8 *l = zcl_occupAttr.cal_log;
	while(*txt && l[0] < sizeof(zcl_occupAttr.cal_log) - 1)
		l[1 + l[0]++] = *txt++;
}

static void cal_log_step(u8 th, u32 pct) {
	char b[10];
	int n = 0;
	if(th >= 10) b[n++] = '0' + th / 10;
	b[n++] = '0' + th % 10;
	b[n++] = ':';
	if(pct >= 100) { b[n++] = '1'; b[n++] = '0'; b[n++] = '0'; }
	else { if(pct >= 10) b[n++] = '0' + pct / 10; b[n++] = '0' + pct % 10; }
	b[n++] = ' ';
	b[n] = 0;
	cal_log_add(b);
}

static void cal_test(u8 th) {
	s_cal.th = th;
	// occupied phase: motion threshold = static one (lying down counts too)
	rc2417_cal_set(th, s_cal.occ_phase ? th : ((th + 4 > CAL_TH_MAX) ? CAL_TH_MAX : th + 4));
	s_cal.seen = 0;
	s_cal.n_obs = s_cal.n_high = 0;
	s_cal.state = CAL_CFG;
	s_cal.t_phase = clock_time();
	/* progress again with every step: a report of the button press (occupancy) can arrive after the
	 * first one and overwrite it in Tasmota (both shown as Humidity) */
	cal_progress(s_cal.occ_phase ? 2 : 1);
	sws_printf("CAL: %d ms, %s test %d\n", cal_ms(), s_cal.occ_phase ? "occ" : "empty", th);
}

/* Next action after a finished test; returns 1 when the calibration is complete */
static int cal_next(void) {
	if(!s_cal.occ_phase) {
		if(s_cal.seen) {
			if(s_cal.th >= s_cal.hi) {	// presence even at the least sensitive candidate
				s_cal.empty_ok = 0;
				s_cal.hi = CAL_TH_MAX;	// widen the range up to the least sensitive threshold
				s_cal.lo = (s_cal.th < CAL_TH_MAX) ? s_cal.th + 1 : CAL_TH_MAX;
			} else
				s_cal.lo = s_cal.th + 1;
		} else {
			s_cal.hi = s_cal.th;	// clean: hi is always a tested clean threshold from here on
			s_cal.empty_ok = 1;
		}
		if(s_cal.lo < s_cal.hi && !(s_cal.empty_ok && cal_ms() >= CAL_EMPTY_MAX_MS)) {
			cal_test((s_cal.lo + s_cal.hi) / 2);
			return 0;
		}
		if(!s_cal.empty_ok) {
			cal_test(s_cal.hi);	// repeat until the radar reports empty
			return 0;
		}
		// empty phase done: E = hi; occupied phase: wait for presence at E
		zcl_occupAttr.cal_empty = s_cal.hi;
		s_cal.occ_phase = 1;
		s_cal.t_occ = cal_ms();
		cal_log_add("| ");
		s_cal.lo = s_cal.hi;
		s_cal.hi = CAL_TH_MAX;
		cal_test(s_cal.lo);	// already configured, but restarts settle
		return 0;
	}
	if(s_cal.state == CAL_WAIT_OCC)
		return 0;
	if(s_cal.seen)
		s_cal.lo = s_cal.th;
	else
		s_cal.hi = s_cal.th - 1;
	if(s_cal.lo < s_cal.hi) {
		cal_test((s_cal.lo + s_cal.hi + 1) / 2);
		return 0;
	}
	return 1;
}

/* status 1/2: apply; status 3: failed, keep the settings */
static void cal_finish(u8 status) {
	s_cal.state = CAL_IDLE;
	cal_led_stop();
	u8 e = zcl_occupAttr.cal_empty;
	u8 o = s_cal.lo;
	if(status != 3) {
		u8 r = e + (o - e) / 8;	// close to the empty-bed limit: O is measured on someone just lying down
		if(r < e + 2 && e + 2 <= CAL_TH_MAX)
			r = e + 2;
		/* Stock Tuya firmware sensitivity table (flash 0x3fe00, levels 1..10): MR1TH/R1TH from 25/19
		 * (least sensitive) to 9/7, default 14/11. A result above its least sensitive level only comes
		 * from a disturbed measurement: limit it there. MR1TH in the table's ratio, ~R1TH * 4/3. */
		if(r > CAL_R_MAX)
			r = CAL_R_MAX;
		zcl_occupAttr.zone1_s_thres = r;
		zcl_occupAttr.zone1_m_thres = r + (r + 5) / 6;	// 12 -> 14, as the working default
		zcl_occupAttr.cal_occ = o;
		status = (o >= e + CAL_MARGIN_OK) ? 1 : 2;
	} else {
		if(s_cal.occ_phase) {	// "o<best share %>": how close the person came to being seen at E
			char b[6];
			int n = 0;
			b[n++] = 'o';
			if(s_cal.occ_max >= 100) b[n++] = '1';
			if(s_cal.occ_max >= 10) b[n++] = '0' + (s_cal.occ_max / 10) % 10;
			b[n++] = '0' + s_cal.occ_max % 10;
			b[n] = 0;
			cal_log_add(b);
		}
		if(!s_cal.occ_phase)
			zcl_occupAttr.cal_empty = 0;	// never empty
		zcl_occupAttr.cal_occ = 0;
	}
	zcl_occupAttr.cal_status = status;
	sws_printf("CAL: status %d, E %d, O %d\n", status, zcl_occupAttr.cal_empty, zcl_occupAttr.cal_occ);
	zcl_occupanceConfig_save(0);
	rc2417_cal_end();	// radar back to the normal settings
	/* bed logic resumes: someone already present must count as a new radar edge (radar-only mode
	 * starts its quiet timer on a rising OUT; the level before the calibration is stale) */
	s_last_out = 0;
#if USE_BLINK_LED
	if(status == 3)
		light_blink_start(10, 100, 100);	// failed: 10 fast blinks
	else
		light_blink_start(status, 600, 400);	// 1 = ok, 2 = small margin
#endif
	bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x511E);
	bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x511F);
	bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5120);
	bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5102);
	bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5126);
	cal_progress(status == 3 ? 0 : 100);
}

static s32 cal_timer_cb(void *arg) {
	u32 t = cal_ms();
	cal_led_update(t);
	int done = 0;
	switch(s_cal.state) {
	case CAL_CFG:	// commands sent and "RUN" received (or no "RUN" within 8 s)
		if(!rc2417_cfg_running() || clock_time_exceed(s_cal.t_phase, 8000 * 1000)) {
			s_cal.state = CAL_SETTLE;
			s_cal.t_phase = clock_time();
		}
		break;
	case CAL_SETTLE:	// the first observation waits until CAL_LEAVE_MS: time to walk away
		if(clock_time_exceed(s_cal.t_phase, CAL_SETTLE_MS * 1000) && t >= CAL_LEAVE_MS) {
			// occupied phase, first test at E: wait for presence, as long as it takes
			s_cal.state = s_cal.empty_wait ? CAL_WAIT_EMPTY
				: (s_cal.occ_phase && s_cal.th == zcl_occupAttr.cal_empty && s_cal.lo == s_cal.th
				&& s_cal.hi == CAL_TH_MAX) ? CAL_WAIT_OCC : CAL_OBS;
			s_cal.n_high = 0;
			s_cal.n_obs = 0;
			s_cal.t_phase = clock_time();
		}
		break;
	case CAL_WAIT_EMPTY:	/* the search starts only from a quiet radar: early tests were spoiled by the user
		 * walking away and by the radar settling after the restart (trace 2026-12-13: 32:100 48:42, then
		 * 49..56:0) */
		if(rc2417_read_out())
			s_cal.n_high = 0;	// here: count of quiet samples in a row
		else
			s_cal.n_high++;
		if(s_cal.n_high >= CAL_EMPTY_QUIET_MS / CAL_TICK_MS) {
			char b[8];
			u32 sec = t / 1000;
			int n = 0;
			b[n++] = 'w';
			if(sec >= 100) b[n++] = '0' + (sec / 100) % 10;
			if(sec >= 10) b[n++] = '0' + (sec / 10) % 10;
			b[n++] = '0' + sec % 10;
			b[n++] = ' ';
			b[n] = 0;
			cal_log_add(b);
			s_cal.empty_wait = 0;
			s_cal.hi = s_cal.th;	// quiet here
			s_cal.empty_ok = 1;
			cal_test((s_cal.lo + s_cal.hi) / 2);
		} else if(s_cal.th < CAL_TH_MAX && clock_time_exceed(s_cal.t_phase, 30000 * 1000)) {
			cal_log_add("w! ");
			cal_test(CAL_TH_MAX);	// not quiet in 30 s: least sensitive threshold
		}
		break;
	case CAL_WAIT_OCC:	/* presence at E: OUT high in >= CAL_SEEN_PCT of a 2 s window. Through the housing the
		 * fast-timing OUT (HOLD 1 frame) only flickers: "1 s high in a row" never came (trace 2026-12-13 in
		 * the box: "w19 22:0 13:0 8:0 | " and nothing for a minute). */
		s_cal.n_obs++;
		if(rc2417_read_out())
			s_cal.n_high++;
		if(s_cal.n_obs >= CAL_OCC_WIN_MS / CAL_TICK_MS) {
			u32 pct = (u32)s_cal.n_high * 100 / s_cal.n_obs;
			if(pct > s_cal.occ_max)
				s_cal.occ_max = pct;
			s_cal.n_obs = 0;
			s_cal.n_high = 0;
			if(pct >= CAL_SEEN_PCT) {
				sws_printf("CAL: %d ms, occupied\n", t);
				s_cal.state = CAL_OBS;
				s_cal.seen = 1;
				s_cal.occ_seen = 1;
				done = cal_next();
			}
		}
		break;
	case CAL_OBS:	// a short OUT pulse (radar restart, noise) is not presence: share of high samples
		s_cal.n_obs++;
		if(rc2417_read_out())
			s_cal.n_high++;
		if(clock_time_exceed(s_cal.t_phase, (s_cal.occ_phase ? CAL_OBS_OCC_MS : CAL_OBS_EMPTY_MS) * 1000)) {
			u32 pct = s_cal.n_obs ? (u32)s_cal.n_high * 100 / s_cal.n_obs : 0;
			cal_log_step(s_cal.th, pct);
			if(pct >= CAL_SEEN_PCT)
				s_cal.seen = 1;
			sws_printf("CAL: %d -> %d\n", s_cal.th, s_cal.seen);
			done = cal_next();
		}
		break;
	default:
		break;
	}
	if(done) {
		cal_finish(1);
		return -1;
	}
	if(t >= CAL_MAX_MS) {	// 2 min: the person was seen -> best result so far (lo), else failed
		cal_finish(s_cal.occ_seen ? 1 : 3);
		return -1;
	}
	return 0;
}

static void bed_cal_start(void) {
	if(s_cal.state != CAL_IDLE || !zcl_occupAttr.radar_en)
		return;
	if(presence_mode())
		return;	// it finds the zone 1 threshold of a bed: meaningless for a room
	// bed logic paused: no checks, no timers
	if(s_meas != MEAS_IDLE)
		meas_stop();
	timer_cancel(&s_quiet_timer);
	timer_cancel(&s_leave_timer);
	verify_stop();	// IN_BED kept, normal checks after the calibration
	memset(&s_cal, 0, sizeof(s_cal));
	zcl_occupAttr.cal_log[0] = 0;
	s_cal.t_start = clock_time();
	s_cal.lo = CAL_TH_SEARCH_MIN;
	s_cal.empty_wait = 1;
	cal_led_start();
	cal_test(CAL_TH_START);	// complete configuration with fast timing, then wait for a quiet radar
	TL_ZB_TIMER_SCHEDULE(cal_timer_cb, NULL, CAL_TICK_MS);
}

/*******************************************************************
 * Mode choice in the pairing window: one short press = BED, two = PRESENCE (button up again within 1.5 s,
 * at most 2 s apart); none = the mode stays as it was (user 2026-12-29), BED on a new device. The choice
 * is stored at once, with the default settings of the mode when it changes; the coordinator reads the
 * model name right after the join.
 */
#define SEL_GAP_MS		2000
extern u8 app_pairing;			// zb_appCb.c
void app_pairingChosen(void);
static struct {
	u8 raw, stable, valid, n;
	u32 t_raw, t_down, t_up;
} s_sel;

static void sel_mode(u8 mode) {
	s_sel.n = 0;
	if(mode != zcl_occupAttr.dev_mode) {	// same mode: its settings are kept
		bed_mode_store(mode);
#if USE_BED_LIGHT
		light_arm();
#endif
	}
}

void bed_pair_start(void) {
	memset(&s_sel, 0, sizeof(s_sel));
	// a press that is still held (it opened the window) does not count
	s_sel.raw = s_sel.stable = (gpio_read(BUTTON1) ? BUTTON1_ON : !BUTTON1_ON);
	s_sel.t_raw = clock_time();
}

/* Main loop while the window is open (the device stays awake); 30 ms debounce */
static void bed_pair_task(void) {
	u8 down = gpio_read(BUTTON1) ? BUTTON1_ON : !BUTTON1_ON;
	if(down != s_sel.raw) {
		s_sel.raw = down;
		s_sel.t_raw = clock_time();
		return;
	}
	if(down == s_sel.stable) {
		if(s_sel.n == 1 && !down && clock_time_exceed(s_sel.t_up, SEL_GAP_MS * 1000)) {
			sel_mode(BED_MODE_BED);	// no second press
			app_pairingChosen();
		}
		return;
	}
	if(!clock_time_exceed(s_sel.t_raw, 30 * 1000))
		return;
	s_sel.stable = down;
	if(down) {
		s_sel.t_down = clock_time();
		s_sel.valid = 1;
		return;
	}
	if(!s_sel.valid || clock_time_exceed(s_sel.t_down, 1500 * 1000)) {
		s_sel.n = 0;
		return;
	}
	s_sel.t_up = clock_time();
	if(++s_sel.n >= 2) {
		sel_mode(BED_MODE_PRESENCE);
		app_pairingChosen();
	}
}

/* Joined (also a rejoin) */
void bed_joined(void) {
	if(app_pairing && s_sel.n == 1)
		sel_mode(BED_MODE_BED);	// joined while waiting for a second press
	rc2417_release();
	state_joined();
}

/* Button pressed (app_ui.c): 3 short presses within ~0.8 s of each other start the calibration */
void bed_button_press(void) {
	static u32 t_last;
	static u8 n;
	if(app_pairing)
		return;	// the presses choose the mode
	if(n && !clock_time_exceed(t_last, 800 * 1000))
		n++;
	else
		n = 1;
	t_last = clock_time();
	if(n >= 3) {
		n = 0;
		bed_cal_start();
	}
}

/*******************************************************************
 * @brief	Task PIR / bed logic, called from the main loop
 */
void task_pir(void) {
	if(app_pairing)
		bed_pair_task();
	if(s_last_pir == 0xff) {	// first call
#if USE_BLINK_LED
		/* After power-on (battery inserted): battery state, 2.8 V = 1 blink .. 3.2 V = 4 blinks */
		battery_detect(0);
		u32 mv = measured_battery.mv;
		u8 n = (mv >= 3200) ? 4 : (mv <= 2800) ? 1 : 1 + ((mv - 2800) * 3 + 200) / 400;
		if(!app_pairing) {	// (the pairing blinking goes on)
			light_blink_stop();
			light_blink_start(n, 150, 200);	// fast: battery state
		}
#endif
#ifdef ZCL_ON_OFF
		g_zcl_onOffAttrs.onOff = ZCL_ONOFF_STATUS_OFF;	// not the NV value: follows IN_BED
#endif
#if USE_BED_LIGHT
		light_arm();
#endif
#if RADAR_STRESS_TEST
		stress_start();
#elif RADAR_PWR_FET
		fet_start();
#endif
	}
	zcl_occupAttr.radar_r1_ack = rc2417_r1_ack;
	if(zcl_occupAttr.radar_fault != rc2417_fault) {
		zcl_occupAttr.radar_fault = rc2417_fault;
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x512E);	// acknowledged
	}
#if RADAR_PWR_FET && !RADAR_STRESS_TEST
	if(zcl_occupAttr.radar_pc_count != rc2417_pc_count) {
		zcl_occupAttr.radar_pc_count = rc2417_pc_count;
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x513A);
	}
#endif
	if(zcl_occupAttr.radar_recover != rc2417_recover_step) {
		zcl_occupAttr.radar_recover = rc2417_recover_step;
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x512F);	// acknowledged
	}
	if(rc2417_cfg_running())
		s_cfg_was_running = 1;	// radar being configured: its OUT is not valid yet
	else if(s_cfg_was_running) {	// commands over: OUT valid again after RADAR_SETTLE_MS (MCU may sleep)
		s_cfg_was_running = 0;
#if RADAR_PWR_FET && !RADAR_STRESS_TEST
		s_fet_out_ref = s_fet_now;
#endif
		timer_cancel(&s_settle_timer);
		s_settle_timer = TL_ZB_TIMER_SCHEDULE(settle_timer_cb, NULL, RADAR_SETTLE_MS);
	}
	if(s_cal.state != CAL_IDLE)
		return;	// calibration running: bed logic paused
	u8 pir_on = pir_active();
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
	if(rc2417_cfg_running() || s_settle_timer)
		out = s_last_out;	// configuration or "AT" check (and RADAR_SETTLE_MS after): OUT not valid
#if RADAR_PWR_FET && !RADAR_STRESS_TEST
	if(out != s_last_out)
		s_fet_out_ref = s_fet_now;	// the radar works
#endif
	if(s_verify)
		;	// verification: verify_timer_cb samples OUT
	else if(s_last_out && !out && s_in_bed && s_meas == MEAS_IDLE && !s_quiet_timer && !s_leave_timer) {
		/* a still sleeper drops out of the radar for a while: OUT must stay low bed_leave s first */
		if(zcl_occupAttr.bed_leave)
			s_leave_timer = TL_ZB_TIMER_SCHEDULE(leave_timer_cb, NULL, (u32)zcl_occupAttr.bed_leave * 1000);
		else
			meas_start();
	} else if(out && s_leave_timer)
		TL_ZB_TIMER_CANCEL(&s_leave_timer);	// seen again: still in bed
	/* Radar-only (0x5115): OFF_BED and the radar starts seeing someone -> quiet timer, as a PIR edge would
	 * (no LED, no abort); presence gone before it expires -> no check. IN_BED is then reached after
	 * 'delay' s of continuous radar presence even without a PIR. */
	/* (not for 4 s after a configuration: the radar reports a short presence after a restart,
	 * e.g. when the verification settings are taken back at OFF_BED) */
	if(radar_only() && zcl_occupAttr.radar_en && !s_in_bed && s_meas == MEAS_IDLE
) {
		/* level, not edge: a rising edge during the 4 s after a configuration (e.g. at boot, someone
		 * in the room) was lost, and an OUT staying high never gave another one -> never IN_BED
		 * (new unit 0x1250, 2026-12-20) */
		if(out && s_rejoin_timer)
			meas_start();	// just after OFF_BED: one check decides
		else if(out) {
			timer_cancel(&s_gone_timer);	// seen again: the gap is over
			if(!s_quiet_timer)
				s_quiet_timer = TL_ZB_TIMER_SCHEDULE(quiet_timer_cb, NULL, quiet_ms());
		} else if(s_last_out && s_quiet_timer && !s_gone_timer)
			s_gone_timer = TL_ZB_TIMER_SCHEDULE(gone_timer_cb, NULL, ENTRY_GAP_MS);
	}
	s_last_out = out;
#endif
	if(zcl_occupAttr.bed_debug)
		occ_update();
#if PM_ENABLE
	if(presence_mode())	// PIR not used: no wake-ups (debug: its next edge)
		cpu_set_gpio_wakeup(GPIO_PIR, !gpio_read(GPIO_PIR), zcl_occupAttr.bed_debug ? 1 : 0);
	else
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
	else if(s_in_bed || radar_only())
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
	if(s_verify) {
		if(!zcl_occupAttr.verify_min || !zcl_occupAttr.radar_en) {
			verify_stop();	// switched off: back to the normal checks
			if(s_in_bed)
				hb_arm();
		}
	}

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
	dst.txOptions = APS_TX_OPT_ACK_TX;	// acknowledged: the stack retries, a final failure -> bed_aps_cnf()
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

/* Radar health: rc2417_fault comes from the configurations (boot, settings, calibration); v0150..v0152
 * also sent "AT" checks, which could themselves break the radar's command interface (v0153: none). */

#if RADAR_STRESS_TEST
/*******************************************************************
 * Radar stress test (separate test build, user 2026-12-23): does the OFF_BED verification's runtime
 * reconfiguration hang the radar? Every STRESS_PERIOD_MS the verification settings are switched on or
 * off (the same partial AT sequence as v0145+: AT, HOLD, MR1TH, R1TH, STIME, ONTH, then "RUN").
 * The radar not answering "OK" (silent, or only repeating "RUN") = hung: the test stops, no recovery,
 * the LED flashes briefly every 10 s. 0x5130 = sequences sent, 0x5131 = s after boot at the hang.
 */
#define STRESS_PERIOD_MS	30000
#define STRESS_REPORT_EVERY	120		// cycles (1 h): progress report of 0x5130
static ev_timer_event_t *s_stress_timer;
static u32 s_stress_ticks;
static u8 s_stress_on;
#if RADAR_PWR_FET
static u8 s_pc_pending;	// mode 12: power-cycle running
#endif

static s32 stress_led_cb(void *arg) {
	light_blink_start(1, 30, 30);	// short flash: radar hung
	return 0;
}

static s32 stress_timer_cb(void *arg) {
	s_stress_ticks++;
	zcl_occupAttr.run_missing = rc2417_run_missing;
	zcl_occupAttr.run_recovered = rc2417_run_recovered;
	if(zcl_occupAttr.stress_fail_s)
		return -1;	// hung: stopped
#if RADAR_PWR_FET
	/* mode 12: a fault (deaf radar, or no "RUN" even after AT+RESET) -> power-cycle through the FET and go on */
	if(s_pc_pending) {
		if(rc2417_cfg_running())
			return 0;
		s_pc_pending = 0;
		if(zcl_occupAttr.pc_tries < 100000000)
			zcl_occupAttr.pc_tries = zcl_occupAttr.pc_tries * 10 + (rc2417_fault ? 0 : rc2417_cfg_try());
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5139);
		if(!rc2417_fault) {
			zcl_occupAttr.pc_recovered++;
			bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5137);
			bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5138);
			return 0;
		}
		// power-cycles did not help: stop below
	} else if(rc2417_fault && rc2417_stress_mode == 12) {
		if(rc2417_cfg_running())
			return 0;	// still waiting for "RUN" / AT+RESET
		zcl_occupAttr.pc_faults++;
		rc2417_rx_tail(zcl_occupAttr.stress_rx, sizeof(zcl_occupAttr.stress_rx) - 2);	// what it hung after
		s_pc_pending = 1;
		rc2417_power_cycle();
		return 0;
	}
#endif
	if(rc2417_fault) {
		zcl_occupAttr.stress_fail_s = s_stress_ticks * (STRESS_PERIOD_MS / 1000);
		rc2417_rx_tail(zcl_occupAttr.stress_rx, sizeof(zcl_occupAttr.stress_rx) - 2);
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5130);
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5131);
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5133);
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5134);
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5135);
#if RADAR_PWR_FET
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5137);
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5138);
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5139);
#endif
		TL_ZB_TIMER_SCHEDULE(stress_led_cb, NULL, 10000);
		s_stress_timer = NULL;
		return -1;
	}
	if(rc2417_cfg_running() || s_cal.state != CAL_IDLE)
		return 0;	// previous sequence (or a calibration) still running
	s_stress_on ^= 1;
	rc2417_stress_mode = (zcl_occupAttr.verify_th >= 1 && zcl_occupAttr.verify_th <= 12) ? zcl_occupAttr.verify_th : 5;
	rc2417_stress_seq(s_stress_on);
	zcl_occupAttr.stress_cycles++;
	if(zcl_occupAttr.stress_cycles % STRESS_REPORT_EVERY == 0)
		bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, 0x5130);
	return 0;
}

static void stress_start(void) {
	s_stress_timer = TL_ZB_TIMER_SCHEDULE(stress_timer_cb, NULL, STRESS_PERIOD_MS);
}
#endif

/*******************************************************************
 * Settings report: all settings of cluster 0x0406 in a few report frames, so the coordinator
 * sees them without a Read (a sleepy end device answers a Read only if it polls within the
 * parent's buffer time). Sent ~1 s after the last write to 0x0406 and 2 s after a button press.
 */
static const u16 cfg_frame1[] = { 0x5101, 0x5102, 0x5107, 0x5108, 0x5116, 0x5117, 0x5118, 0x5119, 0x511A, 0x5124, 0x5125, 0x512E, 0x512F,
#if RADAR_PWR_FET && !RADAR_STRESS_TEST
	0x513F,
#endif
	0 };
static const u16 cfg_frame2[] = { 0x513D, 0x5103, 0x5104, ZCL_ATTRID_PIR_OCCU2UNOCCU_DELAY, 0x5110, 0x5111, 0x5112, 0x5113, 0x5114, 0x5115, 0x5127, 0x5128, 0 };
static const u16 cfg_frame3[] = { 0x511C, 0x511D, 0x511E, 0x511F, 0x5120, 0x5129, 0x512A, 0x512B, 0x512C, 0x512D,
#if RADAR_STRESS_TEST
	0x5130, 0x5131, 0x5132,
#if RADAR_PWR_FET
	0x5136,
#endif
#elif RADAR_PWR_FET
	0x513C, 0x513E, 0x513A, 0x513B,
#else
	0x513C, 0x513E,
#endif
	0 };
#if RADAR_STRESS_TEST
static const u16 cfg_frame4[] = { 0x5133, 0x5134, 0x5135,
#if RADAR_PWR_FET
	0x5137, 0x5138, 0x5139,
#endif
	0 };	// last radar bytes (up to 34 bytes alone)
static const u16 * const cfg_frames[] = { cfg_frame1, cfg_frame2, cfg_frame3, cfg_frame4 };
#else
static const u16 * const cfg_frames[] = { cfg_frame1, cfg_frame2, cfg_frame3 };
#endif
#define CFG_FRAMES	(sizeof(cfg_frames) / sizeof(cfg_frames[0]))
#define CFG_FRAME_MAX	14
static ev_timer_event_t *s_cfg_timer;
static u8 s_cfg_frame;

static void cfg_send_frame(const u16 *ids) {
	struct {
		u8 numAttr;
		zclReport_t attr[CFG_FRAME_MAX];
	} rep;
	rep.numAttr = 0;
	for(; *ids && rep.numAttr < CFG_FRAME_MAX; ids++) {
		zclAttrInfo_t *a = zcl_findAttribute(SENSOR_DEVICE_ENDPOINT, ZCL_CLUSTER_MS_OCCUPANCY_SENSING, *ids);
		if(!a)
			continue;
		rep.attr[rep.numAttr].attrID = a->id;
		rep.attr[rep.numAttr].dataType = a->type;
		rep.attr[rep.numAttr].attrData = a->data;
		rep.numAttr++;
	}
	if(!rep.numAttr)
		return;
	epInfo_t dst;
	TL_SETSTRUCTCONTENT(dst, 0);
	dst.profileId = HA_PROFILE_ID;
	dst.txOptions = APS_TX_OPT_ACK_TX;	// weak link: APS retries
	dst.dstAddrMode = APS_SHORT_DSTADDR_WITHEP;	// always the coordinator (settings are not bound data)
	dst.dstAddr.shortAddr = 0x0000;
	dst.dstEp = 1;
	zcl_sendReportAttrsCmd(SENSOR_DEVICE_ENDPOINT, &dst, TRUE, ZCL_FRAME_SERVER_CLIENT_DIR,
		ZCL_CLUSTER_MS_OCCUPANCY_SENSING, (zclReportCmd_t *)&rep);
}

static s32 cfg_timer_cb(void *arg) {
	if(!zb_isDeviceJoinedNwk() || g_sensorAppCtx.linkDown || s_cfg_frame >= CFG_FRAMES) {
		s_cfg_timer = NULL;
		return -1;
	}
	cfg_send_frame(cfg_frames[s_cfg_frame++]);
	if(s_cfg_frame >= CFG_FRAMES) {
		s_cfg_timer = NULL;
		return -1;
	}
	return 400;	// next frame: one at a time through the parent
}

/* Send all settings 'ms' from now (a new call restarts the wait: several writes = one report) */
void bed_cfg_report(u32 ms) {
#if RADAR_STRESS_TEST
	rc2417_rx_tail(zcl_occupAttr.stress_rx, sizeof(zcl_occupAttr.stress_rx) - 2);	// current last radar bytes
	zcl_occupAttr.run_missing = rc2417_run_missing;
	zcl_occupAttr.run_recovered = rc2417_run_recovered;
#endif
	timer_cancel(&s_cfg_timer);
	s_cfg_frame = 0;
	s_cfg_timer = TL_ZB_TIMER_SCHEDULE(cfg_timer_cb, NULL, ms);
}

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
	bed_cfg_report(2000);	// settings too, after the presses (3 presses = calibration)
	/* v0153: no "AT" check after a button press: even a single runtime "AT" left a radar's command
	 * interface dead (stress test mode 1, 2026-12-23); faults show at configurations only */
	if(has_report(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, ZCL_ATTRID_OCCUPANCY, 0))
		return;	// app_set_thb_report() sends it
	bed_send_attr(ZCL_CLUSTER_MS_OCCUPANCY_SENSING, ZCL_ATTRID_OCCUPANCY);
}

#endif // USE_BED_LOGIC
