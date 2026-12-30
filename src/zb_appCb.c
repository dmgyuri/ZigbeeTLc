/********************************************************************************************************
 * @file    zb_appCb.c
 *
 * @brief   This is the source file for zb_appCb
 *
 *
 *******************************************************************************************************/


/**********************************************************************
 * INCLUDES
 */
#include "tl_common.h"
#include "zb_api.h"
#include "zcl_include.h"
#include "bdb.h"
#include "ota.h"
#include "app_main.h"
#include "app_ui.h"
#include "lcd.h"
#include "reporting.h"
#if USE_BED_LOGIC
#include "bed_logic.h"
#endif

#ifdef ZCL_OTA
extern ota_ctx_t g_otaCtx;

/* OTA from the trust center only: the SDK otherwise takes the first device answering its broadcast Match Descriptor */
static void sensorDevice_otaQueryStart(void) {
	if(zcl_attr_imageUpgradeStatus == IMAGE_UPGRADE_STATUS_NORMAL
		&& !ZB_IEEE_ADDR_CMP(zcl_attr_upgradeServerID, ss_ib.trust_center_address)) {
		ZB_IEEE_ADDR_INVALID(zcl_attr_upgradeServerID);
		ota_serverAddrPerprogrammed(ss_ib.trust_center_address, 1);
		g_otaCtx.otaServerEpInfo.profileId = HA_PROFILE_ID;
	}
	ota_queryStart(OTA_QUERY_INTERVAL);
}
#endif
#if USE_BLE
#include "zigbee_ble_switch.h"
#include "stack/ble/ble.h"
#include "ble_cfg.h"
#endif
/**********************************************************************
 * LOCAL CONSTANTS
 */


/**********************************************************************
 * TYPEDEFS
 */


/**********************************************************************
 * LOCAL FUNCTIONS
 */
void zb_bdbInitCb(u8 status, u8 joinedNetwork);
void zb_bdbCommissioningCb(u8 status, void *arg);
void zb_bdbIdentifyCb(u8 endpoint, u16 srcAddr, u16 identifyTime);
void zb_bdbFindBindSuccessCb(findBindDst_t *pDstInfo);

/**********************************************************************
 * LOCAL VARIABLES
 */
bdb_appCb_t g_zbDemoBdbCb =
{
	zb_bdbInitCb,
	zb_bdbCommissioningCb,
	zb_bdbIdentifyCb,
	zb_bdbFindBindSuccessCb
};

#ifdef ZCL_OTA
ota_callBack_t sensorDevice_otaCb =
{
	sensorDevice_otaProcessMsgHandler,
};
#endif

/**********************************************************************
 * FUNCTIONS
 */
#ifdef PAIRING_WINDOW_SEC
/* Pairing window: after a factory reset (long press) or a first start the LED blinks and the
 * device stays awake, steering every few seconds, until it joins or the window ends. */
#ifdef PAIRING_CHOICE_MS
#define PAIRING_FIRST_MS	PAIRING_CHOICE_MS
#else
#define PAIRING_FIRST_MS	100
#endif
static ev_timer_event_t *timerPairEvt;
u8 app_pairing;

static void app_pairingStop(void) {
	app_pairing = 0;
	if(timerPairEvt)
		TL_ZB_TIMER_CANCEL(&timerPairEvt);
	light_blink_stop();
	light_off();
}

static s32 app_pairingTimeoutCb(void *arg) {
	timerPairEvt = NULL;
	app_pairingStop();
	// window over without a join: stop steering until the next button press
	if(!zb_isDeviceJoinedNwk() && g_sensorAppCtx.timerSteerEvt)
		TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerSteerEvt);
	return -1;
}

#if USE_BED_LOGIC
/* Shows the current mode: fast blinking = BED, long flashes with short gaps = PRESENCE */
static void pairing_blink(void) {
	if(zcl_occupAttr.dev_mode == BED_MODE_PRESENCE)
		light_blink_start(255, 900, 100);
	else
		light_blink_start(255, 250, 250);
}
#endif

static void app_pairingStart(void) {
	app_pairing = 1;
#if USE_BED_LOGIC
	bed_pair_start();
#endif
	light_blink_stop();
#if USE_BED_LOGIC
	pairing_blink();	// stopped by app_pairingStop()
#else
	light_blink_start(255, 250, 250);	// fast blink, stopped by app_pairingStop()
#endif
	if(timerPairEvt)
		TL_ZB_TIMER_CANCEL(&timerPairEvt);
	timerPairEvt = TL_ZB_TIMER_SCHEDULE(app_pairingTimeoutCb, NULL, PAIRING_WINDOW_SEC * 1000);
}

s32 sensorDevice_bdbNetworkSteerStart(void *arg);

/* Short press on a device that is not paired: new pairing window */
void app_pairingRestart(void) {
	if(app_pairing)
		return;
	g_sensorAppCtx.rejoin_cnt = 0;
	if(g_sensorAppCtx.timerSteerEvt)
		TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerSteerEvt);
	g_sensorAppCtx.timerSteerEvt = TL_ZB_TIMER_SCHEDULE(sensorDevice_bdbNetworkSteerStart, NULL, PAIRING_FIRST_MS);
	app_pairingStart();
}

#if USE_BED_LOGIC
/* Mode chosen with the button (bed_logic.c): the LED shows it, a waiting join starts now */
void app_pairingChosen(void) {
	light_blink_stop();
	pairing_blink();
	if(g_sensorAppCtx.timerSteerEvt) {
		TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerSteerEvt);
		g_sensorAppCtx.timerSteerEvt = TL_ZB_TIMER_SCHEDULE(sensorDevice_bdbNetworkSteerStart, NULL, 100);
	}
}
#endif
#endif

s32 sensorDevice_bdbNetworkSteerStart(void *arg){

	if(bdb_networkSteerStart() == BDB_STATE_COMMISSIONING_BUSY)
		return 5000;

	g_sensorAppCtx.timerSteerEvt = NULL;
	return -1; // delete timer
}

#if FIND_AND_BIND_SUPPORT
s32 sensorSwitch_bdbFindAndBindStart(void *arg){
	BDB_ATTR_GROUP_ID_SET(0x1234);//only for initiator
	bdb_findAndBindStart(BDB_COMMISSIONING_ROLE_INITIATOR);

	g_sensorAppCtx.bdbFBTimerEvt = NULL;
	return -1; // delete timer
}
#endif

#define REJOIN_FAILURE_COUNT  4 // рестарт с 2-x периодов по 10 sec
/*
 * Первые 6 периодов по 10.24 секунд (~1 минута)
 * Далее 25 периодов по 56.32 секунды (~22 минуты)
 * Далее 96 пероиодов с увеличением на 2 секунды от 65 секунды до 522 секунды
 * Далее бесконечно с периодом в 522 секунды (8.7 минуты)
 */
inline void sensorDevice_rejoin_faillure_timer_set(void) {
	u32 period;
	if(g_sensorAppCtx.timerSteerEvt) {
		TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerSteerEvt);
	}
	if(++g_sensorAppCtx.rejoin_cnt > 255) // max 255<<11 = 522240 ms = 522.24 sec
		g_sensorAppCtx.rejoin_cnt = 255;

	if(g_sensorAppCtx.rejoin_cnt < 7)
		period = 10 << 10; // 10.24 sec
	else if(g_sensorAppCtx.rejoin_cnt < (7+25))
		period = 55 << 10; // (ms), 56.32 sec
	else // g_sensorAppCtx.rejoin_cnt > 32 ...
		period = g_sensorAppCtx.rejoin_cnt << 11; //(ms), 32*2048..255*2048, 65..522 sec
#ifdef PAIRING_WINDOW_SEC
	if(app_pairing)
		period = 3000;	// pairing window: try again soon
	else if(zb_isDeviceFactoryNew())
		return;	// window over: no more steering until the next button press
#endif
	g_sensorAppCtx.timerSteerEvt = TL_ZB_TIMER_SCHEDULE(sensorDevice_bdbNetworkSteerStart, NULL, period);
}

/* Rejoin period, ms. The full channel mask is scanned on every 4th attempt (bed build: 4th, then every 12th). */
static const u32 rejoinBackoffTbl[] = {
#if USE_BED_LOGIC
	30*1000, 60*1000, 2*60*1000, 5*60*1000	// v0161: at most 5 min, a bed state must not wait 30 min
#else
	30*1000, 60*1000, 2*60*1000, 5*60*1000, 10*60*1000, 20*60*1000, 30*60*1000
#endif
};
#define REJOIN_BACKOFF_STEPS	(sizeof(rejoinBackoffTbl)/sizeof(rejoinBackoffTbl[0]))

#if USE_BED_LOGIC
#define REJOIN_FULL_SCAN()	(rj_step % 12 == 3)	// ~hourly: a full scan costs the most
#define REJOIN_STEP_WRAP	0xf0	// multiple of 12 and of 4
#define REJOIN_HINT_GAP_MS	(2*60*1000)	// min. time from the last attempt to one started by a new bed state
static u32 rj_period;	// current wait of timerRejoinBackoffEvt, ms
static bool rj_hint;	// next attempt comes from a new bed state: secured (an unsecured one is mostly denied)
#else
#define REJOIN_FULL_SCAN()	((rj_step & 3) == 3)
#define REJOIN_STEP_WRAP	0xfc
#endif

static u8 rj_step;
static u8 rj_chan; // network channel, 0 - unknown
#if !USE_BLE
/* Secured rejoins, plus a TC (unsecured) rejoin on attempts 1, 5, 9, ... and once
 * after BAD_KEY_SEQUENCE_NUMBER. Alternating on every attempt made half the attempts
 * unsecured; ZHA/EmberZNet deny those outside permit-join. The TC slot is not the
 * full channel mask slot (3, 7, ...), so the full-mask scans stay secured (a missed
 * channel change), and after a button press the TC attempt comes ~60 s later, inside
 * a permit-join window (a missed network key switch). */
static bool rj_tcRejoin;	// next attempt: TC rejoin, even while joined (missed key switch)
#endif

static void app_saveNwkChannel(void) {
	u8 ch = g_zbMacPib.phyChannelCur;
	if(ch >= 11 && ch <= 26)
		rj_chan = ch;
}

static u32 app_rejoinChannelMask(void) {
	if(rj_chan && !REJOIN_FULL_SCAN())
		return 1UL << rj_chan;
	return zb_apsChannelMaskGet();
}

static s32 sensorDevice_rejoinBackoff(void *arg){

    if (zb_isDeviceFactoryNew()) {
    	g_sensorAppCtx.timerRejoinBackoffEvt = NULL;
        return -1; // delete timer
    }

    /* Joined again with the link up (by any path): stop. Each zb_rejoinReq clears the
     * stack's joined flag, so a failed attempt keeps this timer running. */
    if (zb_isDeviceJoinedNwk() && !g_sensorAppCtx.linkDown
#if !USE_BLE
	&& !rj_tcRejoin
#endif
	) {
    	g_sensorAppCtx.timerRejoinBackoffEvt = NULL;
    	rj_step = 0;
    	return -1; // delete timer
    }

#if !USE_BLE
    bool secure = !rj_tcRejoin && (rj_step & 3) != 1;
#if USE_BED_LOGIC
    if(rj_hint && !rj_tcRejoin)
    	secure = 1;
    rj_hint = 0;
#endif
    rj_tcRejoin = 0;
    sws_printf("rejoinBackoff(%d,%d)\n", secure, rj_step);
    zb_rejoinSecModeSet(secure ? REJOIN_SECURITY : REJOIN_INSECURITY);
#else
    sws_printf("rejoinBackoff()\n");
#endif

    zb_rejoinReq(app_rejoinChannelMask(), g_bdbAttrs.scanDuration);

    if(++rj_step == 0)
    	rj_step = REJOIN_STEP_WRAP;
    u32 period = rejoinBackoffTbl[(rj_step < REJOIN_BACKOFF_STEPS) ? rj_step : (REJOIN_BACKOFF_STEPS - 1)];
#if USE_BED_LOGIC
    rj_period = period;
#endif
    return period;
}

static void app_rejoinSchedule(u32 first_ms) {
	if(!g_sensorAppCtx.timerRejoinBackoffEvt) {
#if USE_BED_LOGIC
		rj_period = first_ms;
#endif
		g_sensorAppCtx.timerRejoinBackoffEvt = TL_ZB_TIMER_SCHEDULE(sensorDevice_rejoinBackoff, NULL, first_ms);
	}
}

#if USE_BED_LOGIC
/* A new bed state while the network is lost: the next attempt comes now, but not sooner than
 * REJOIN_HINT_GAP_MS after the previous one. The step is kept, so full scans still get their turn. */
void app_rejoinHint(void) {
	ev_timer_event_t *t = g_sensorAppCtx.timerRejoinBackoffEvt;
	if(!g_sensorAppCtx.linkDown || zb_isDeviceFactoryNew())
		return;
	u32 ms = 100;
	rj_hint = 1;
	if(t) {
		u32 elapsed = (rj_period > t->timeout) ? rj_period - t->timeout : 0;
		if(elapsed < REJOIN_HINT_GAP_MS)
			ms = REJOIN_HINT_GAP_MS - elapsed;
		if(t->timeout <= ms)
			return;	// due soon anyway
		TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerRejoinBackoffEvt);
		app_rejoinSchedule(ms);
		rj_period = elapsed + ms;	// still counted from the last attempt
		return;
	}
	app_rejoinSchedule(ms);
}
#endif

void app_rejoinNow(void) {
	rj_step = 0;
	if(g_sensorAppCtx.timerRejoinBackoffEvt)
		TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerRejoinBackoffEvt);
	app_rejoinSchedule(100);
}

#if !USE_BLE
static ev_timer_event_t *timerDevAnnceEvt;
static s32 app_devAnnceTimerCb(void *arg) {
	timerDevAnnceEvt = NULL;
	if(zb_isDeviceJoinedNwk())
		zb_zdoSendDevAnnance();
	return -1;
}
#endif

/*********************************************************************
 * @fn      zbdemo_bdbInitCb
 *
 * @brief   application callback for bdb initiation
 *
 * @param   status - the status of bdb init BDB_INIT_STATUS_SUCCESS or BDB_INIT_STATUS_FAILURE
 *
 * @param   joinedNetwork  - 1: node is on a network, 0: node isn't on a network
 *
 * @return  None
 */
void zb_bdbInitCb(u8 status, u8 joinedNetwork){
	sws_printf("BDB: InitCb: %02x\n", status);
	if(status == BDB_INIT_STATUS_SUCCESS){
		/*
		 * for non-factory-new device:
		 * 		load zcl data from NV, start poll rate, start ota query, bdb_networkSteerStart
		 *
		 * for factory-new device:
		 * 		steer a network
		 *
		 */
		if(joinedNetwork){

			g_sensorAppCtx.linkDown = 0;
			app_saveNwkChannel();

			set_PollRate(); // zb_setPollRate(DEFAULT_POLL_RATE);

#ifdef ZCL_OTA
			sensorDevice_otaQueryStart();
#endif

#ifdef ZCL_POLL_CTRL
			sensorDevice_zclCheckInStart();
#endif
			app_fastPollWindow(30*1000);
		} else {
			u16 jitter = 0;
			do {
				jitter = zb_random() % 0x0fff;
			}while(jitter == 0);
#ifdef PAIRING_CHOICE_MS
			jitter = PAIRING_CHOICE_MS;	// time to choose the mode with the button
#endif

			if(g_sensorAppCtx.timerSteerEvt){
				TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerSteerEvt);
			}

			g_sensorAppCtx.timerSteerEvt = TL_ZB_TIMER_SCHEDULE(sensorDevice_bdbNetworkSteerStart, NULL, jitter);
#ifdef PAIRING_WINDOW_SEC
			app_pairingStart();
#endif

#if USE_BLE
			g_dualModeInfo.bleStart = 1;
#endif
		}
	} else {
		if(joinedNetwork) {
			g_sensorAppCtx.linkDown = 1;
			app_rejoinSchedule(rejoinBackoffTbl[0]);
#if USE_BLE
			g_dualModeInfo.bleStart = 1;
#endif
		}
	}
}

/*********************************************************************
 * @fn      set_PollRate
 *
 * @brief   set timer PollRate
 *   (g_zcl_thermostatUICfgAttrs.measureInterval * (4 * POLL_RATE_QUARTERSECONDS)))
 *
 * @param   none
 *
 * @return  None
 */
void set_PollRate(void) {
#if	!USE_BLE
	if(g_sensorAppCtx.timerTaskEvt) {
		TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerTaskEvt);
	}
#endif
	app_pollRateApply();
	sws_printf("set_PollRate: %dqt\n", g_zcl_pollCtrlAttrs.longPollInterval);
}

static ev_timer_event_t *timerFastPollEvt;

/*********************************************************************
 * @fn      app_pollRateApply
 *
 * @brief   Set poll rate: OTA > PollControl fast poll > app fast poll > long poll
 */
void app_pollRateApply(void) {
	u32 rate;
#ifdef ZCL_OTA
	if(zcl_attr_imageUpgradeStatus == IMAGE_UPGRADE_STATUS_DOWNLOAD_IN_PROGRESS)
		rate = QUEUE_POLL_RATE;
	else
#endif
#ifdef ZCL_POLL_CTRL
	if(poll_ctrl_wrk.isFastPollMode)
		rate = g_zcl_pollCtrlAttrs.shortPollInterval * POLL_RATE_QUARTERSECONDS;
	else
#endif
	if(timerFastPollEvt)
		rate = 1000;
	else
		rate = g_zcl_pollCtrlAttrs.longPollInterval * POLL_RATE_QUARTERSECONDS;
	zb_setPollRate(rate);
}

static s32 app_fastPollTimerCb(void *arg) {
	timerFastPollEvt = NULL;
	app_pollRateApply();
	return -1;
}

/*********************************************************************
 * @fn      app_fastPollWindow
 *
 * @brief   Poll every second for 'ms'
 */
void app_fastPollWindow(u32 ms) {
	if(!zb_isDeviceJoinedNwk() || g_sensorAppCtx.linkDown)
		return;
	if(timerFastPollEvt) {
		if(timerFastPollEvt->timeout >= ms)
			return;
		TL_ZB_TIMER_CANCEL(&timerFastPollEvt);
	}
	timerFastPollEvt = TL_ZB_TIMER_SCHEDULE(app_fastPollTimerCb, NULL, ms);
	app_pollRateApply();
}

/*********************************************************************
 * @fn      zbdemo_bdbCommissioningCb
 *
 * @brief   application callback for bdb commissioning
 *
 * @param   status - the status of bdb commissioning
 *
 * @param   arg
 *
 * @return  None
 */
void zb_bdbCommissioningCb(u8 status, void *arg){
	sws_printf("BDB Status: %02x\n", status);
	switch(status){
		case BDB_COMMISSION_STA_SUCCESS:
			sws_puts("BDB: join\n");
#if	USE_BLE
			ble_task_stop();	// BLE off
#endif
			if(g_sensorAppCtx.timerSteerEvt) {
				TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerSteerEvt);
			}

			if(g_sensorAppCtx.timerRejoinBackoffEvt) {
				TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerRejoinBackoffEvt);
			}

			g_sensorAppCtx.rejoin_cnt = REJOIN_FAILURE_COUNT;
			g_sensorAppCtx.linkDown = 0;
			rj_step = 0;
#if !USE_BLE
			rj_tcRejoin = 0;
#endif
			app_saveNwkChannel();
#if USE_BED_LOGIC
			bed_joined();
#endif
#ifdef PAIRING_WINDOW_SEC
			if(app_pairing)
				app_pairingStop();
#endif
#if USE_BLINK_LED
#if USE_BED_LOGIC
			light_blink_start(zcl_occupAttr.dev_mode == BED_MODE_PRESENCE ? 2 : 1, 500, 500);	// joined: 1 slow blink BED, 2 PRESENCE
#elif defined(PAIRING_WINDOW_SEC)
			light_blink_start(2, 500, 500);	// joined: 2 slow blinks
#else
			light_blink_start(10, 500, 500);
#endif
#endif
			//zb_setPollRate(POLL_RATE * 3);
			set_PollRate();

#ifdef ZCL_POLL_CTRL
		    sensorDevice_zclCheckInStart();
#endif
#ifdef ZCL_OTA
			sensorDevice_otaQueryStart();
#endif
#if	USE_DISPLAY
			show_connected_symbol(true);
#endif
			app_fastPollWindow(60*1000);
			app_set_thb_report();
#if !USE_BLE
			if(timerDevAnnceEvt)
				TL_ZB_TIMER_CANCEL(&timerDevAnnceEvt);
			timerDevAnnceEvt = TL_ZB_TIMER_SCHEDULE(app_devAnnceTimerCb, NULL, 500);
#endif
#if FIND_AND_BIND_SUPPORT
			//start Finding & Binding
			if (!g_switchAppCtx.bdbFBTimerEvt) {
				g_switchAppCtx.bdbFBTimerEvt = TL_ZB_TIMER_SCHEDULE(sampleSwitch_bdbFindAndBindStart, NULL, 50);
			}
#endif
			break;
		case BDB_COMMISSION_STA_IN_PROGRESS:
			break;
		case BDB_COMMISSION_STA_NOT_AA_CAPABLE:
			break;
		case BDB_COMMISSION_STA_NO_NETWORK:
		case BDB_COMMISSION_STA_TCLK_EX_FAILURE:
		case BDB_COMMISSION_STA_TARGET_FAILURE:
			sws_puts("BDB: join\n");
			sensorDevice_rejoin_faillure_timer_set();
			g_sensorAppCtx.linkDown = 1;
#if	USE_BLE
			g_dualModeInfo.bleStart = 1;
#else
#if	USE_DISPLAY
			show_connected_symbol(false);
			if(!g_sensorAppCtx.timerTaskEvt)
				g_sensorAppCtx.timerTaskEvt = TL_ZB_TIMER_SCHEDULE(sensors_timer_cb, NULL, READ_SENSOR_TIMER_MS);
#endif
#endif
			break;
		case BDB_COMMISSION_STA_FORMATION_FAILURE:
			break;
		case BDB_COMMISSION_STA_NO_IDENTIFY_QUERY_RESPONSE:
			break;
		case BDB_COMMISSION_STA_BINDING_TABLE_FULL:
			break;
		case BDB_COMMISSION_STA_NOT_PERMITTED:
			break;
		case BDB_COMMISSION_STA_NO_SCAN_RESPONSE:
		case BDB_COMMISSION_STA_PARENT_LOST:
			sws_puts("BDB: no scan response or parent lost\n");
#if USE_BED_LOGIC
			if(!g_sensorAppCtx.linkDown && !zb_isDeviceFactoryNew())
				zcl_occupAttr.link_losses++;	// 0x513E
#endif
#if	USE_BLE
			g_dualModeInfo.bleStart = 1;
#endif
			g_sensorAppCtx.linkDown = 1;
			if(!zb_isDeviceFactoryNew() && !g_sensorAppCtx.timerRejoinBackoffEvt) {
#if	!USE_BLE
				zb_rejoinSecModeSet(REJOIN_SECURITY);
#endif
				zb_rejoinReq(app_rejoinChannelMask(), g_bdbAttrs.scanDuration);
				app_rejoinSchedule(rejoinBackoffTbl[0]);
			}
#if	!USE_BLE && USE_DISPLAY
			show_connected_symbol(false);
			if(!g_sensorAppCtx.timerTaskEvt)
				g_sensorAppCtx.timerTaskEvt = TL_ZB_TIMER_SCHEDULE(sensors_timer_cb, NULL, READ_SENSOR_TIMER_MS);
#endif
			break;
		case BDB_COMMISSION_STA_REJOIN_FAILURE:
			sws_puts("BDB: rejoin failure\n");
			g_sensorAppCtx.linkDown = 1;
			if(!zb_isDeviceFactoryNew()) {
				app_rejoinSchedule(rejoinBackoffTbl[(rj_step < REJOIN_BACKOFF_STEPS) ? rj_step : (REJOIN_BACKOFF_STEPS - 1)]);
			}
#if	USE_BLE
			g_dualModeInfo.bleStart = 1;
#endif
#if	!USE_BLE && USE_DISPLAY
			show_connected_symbol(false);
			if(!g_sensorAppCtx.timerTaskEvt)
				g_sensorAppCtx.timerTaskEvt = TL_ZB_TIMER_SCHEDULE(sensors_timer_cb, NULL, READ_SENSOR_TIMER_MS);
#endif
			break;
		default:
			break;
	}
}


extern void sensorDevice_zclIdentifyCmdHandler(u8 endpoint, u16 srcAddr, u16 identifyTime);
void zb_bdbIdentifyCb(u8 endpoint, u16 srcAddr, u16 identifyTime){
#if FIND_AND_BIND_SUPPORT
	sensorDevice_zclIdentifyCmdHandler(endpoint, srcAddr, identifyTime);
#endif
}

/*********************************************************************
 * @fn      zbdemo_bdbFindBindSuccessCb
 *
 * @brief   application callback for finding & binding
 *
 * @param   pDstInfo
 *
 * @return  None
 */
void zb_bdbFindBindSuccessCb(findBindDst_t *pDstInfo){
#if FIND_AND_BIND_SUPPORT
	epInfo_t dstEpInfo;
	TL_SETSTRUCTCONTENT(dstEpInfo, 0);

	dstEpInfo.dstAddrMode = APS_SHORT_DSTADDR_WITHEP;
	dstEpInfo.dstAddr.shortAddr = pDstInfo->addr;
	dstEpInfo.dstEp = pDstInfo->endpoint;
	dstEpInfo.profileId = HA_PROFILE_ID;

	zcl_identify_identifyCmd(SENSOR_DEVICE_ENDPOINT, &dstEpInfo, FALSE, 0, 0);
#endif
}


#ifdef ZCL_OTA
void sensorDevice_otaProcessMsgHandler(u8 evt, u8 status)
{
	if(evt == OTA_EVT_START){
		if(status == ZCL_STA_SUCCESS){
			app_pollRateApply();
		}else{

		}
	}else if(evt == OTA_EVT_COMPLETE){
		set_PollRate(); // zb_setPollRate(DEFAULT_POLL_RATE);

		if(status == ZCL_STA_SUCCESS){
			ota_mcuReboot();
		}else{
			sensorDevice_otaQueryStart();
		}
	}else if(evt == OTA_EVT_IMAGE_DONE){
		set_PollRate(); // zb_setPollRate(DEFAULT_POLL_RATE);
	}
}
#endif

/*********************************************************************
 * @fn      sensorDevice_leaveCnfHandler
 *
 * @brief   Handler for ZDO Leave Confirm message.
 *
 * @param   pRsp - parameter of leave confirm
 *
 * @return  None
 */
void sensorDevice_leaveCnfHandler(nlme_leave_cnf_t *pLeaveCnf)
{
    if(pLeaveCnf->status == SUCCESS){
/*
		if(g_sensorAppCtx.timerRejoinBackoffEvt){
			TL_ZB_TIMER_CANCEL(&g_sensorAppCtx.timerRejoinBackoffEvt);
		}
*/
    	SYSTEM_RESET();
    }
}

/*********************************************************************
 * @fn      sensorDevice_leaveIndHandler
 *
 * @brief   Handler for ZDO leave indication message.
 *
 * @param   pInd - parameter of leave indication
 *
 * @return  None
 */
void sensorDevice_leaveIndHandler(nlme_leave_ind_t *pLeaveInd)
{
    sws_printf("leaveIndHandler, rejoin = %d, %8p\n", pLeaveInd->rejoin, pLeaveInd->deviceAddr);
}

#if !USE_BLE
/*********************************************************************
 * @fn      sensorDevice_nwkStatusIndHandler
 *
 * @brief   Handler for NWK status indication message.
 *
 * @param   pInd - parameter of NWK status indication
 *
 * @return  None
 */
void sensorDevice_nwkStatusIndHandler(zdo_nwk_status_ind_t *pNwkStatusInd)
{
    sws_printf("nwkStatusIndHandler: addr = %x, status = %x\n", pNwkStatusInd->shortAddr, pNwkStatusInd->status);

    if (pNwkStatusInd->status == NWK_COMMAND_STATUS_BAD_FRAME_COUNTER) {
        tl_zb_normal_neighbor_entry_t *nbe = nwk_neTblGetByShortAddr(pNwkStatusInd->shortAddr);
        if (nbe) {
            sws_printf("curFC = %d, rcvFC = %d, failCnt = %d\n", nbe->incomingFrameCnt, nbe->receivedFrameCnt, nbe->frameCounterFailCnt);
        }
    } else if (pNwkStatusInd->status == NWK_COMMAND_STATUS_BAD_KEY_SEQUENCE_NUMBER) {
        rj_tcRejoin = 1;
        app_rejoinSchedule(1000);
    }
}
#endif

