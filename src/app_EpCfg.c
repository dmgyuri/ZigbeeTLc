/**********************************************************************
 * INCLUDES
 */
#include "tl_common.h"
#include "zcl_include.h"
#include "zcl_relative_humidity.h"
#include "zcl_thermostat_ui_cfg.h"
#ifdef ZCL_DIHUMIDIFICATION_CONTROL
#include "zcl_dehumidification_control.h"
#endif
#include "app_main.h"
#include "lcd.h"
#if USE_BLE
#include "zigbee_ble_switch.h"
#endif
#ifdef ZCL_ON_OFF
#include "app_onoff.h"
#endif
#if USE_TRIGGER
#include "trigger.h"
#endif
#if USE_SENSOR_LX
#include "zcl_illuminance_level_sensing.h"
#include "sensor_lx.h"
#elif USE_BED_LIGHT
#include "sensor_lx.h"
#endif
#if USE_SENSOR_XBR818
#include "sensor_xbr818.h"
#endif
#if USE_SENSOR_RC2417
#include "sensor_rc2417.h"
#endif
#if USE_BED_LOGIC
#include "bed_logic.h"
#endif

/**********************************************************************
 * LOCAL CONSTANTS
 */

#if !defined(ZCL_BASIC_MFG_NAME) || !defined(ZCL_BASIC_MODEL_ID)
#error "defined ZCL_BASIC_MODEL_ID & ZCL_BASIC_MFG_NAME !"
#endif

#ifndef ZCL_BASIC_SW_BUILD_ID

#define ZCL_BASIC_SW_BUILD_ID	{9 \
								,'0'+(STACK_RELEASE>>4) \
								,'0'+(STACK_RELEASE & 0xf) \
								,'0'+(STACK_BUILD>>4) \
								,'0'+(STACK_BUILD & 0xf) \
								,'-' \
								,'0'+(APP_RELEASE>>4) \
								,'0'+(APP_RELEASE & 0xf) \
								,'0'+(APP_BUILD>>4) \
								,'0'+(APP_BUILD & 0xf) \
								}

#endif

#ifndef ZCL_BASIC_DATE_CODE
#define ZCL_BASIC_DATE_CODE     {8,'0','0','0','0','0','0','0','0'}
#endif

/**********************************************************************
 * TYPEDEFS
 */


/**********************************************************************
 * GLOBAL VARIABLES
 */
// Set the number of clusters to ZCL_CLUSTER_NUM_MAX !
/**
 *  @brief Definition for Incoming cluster / Sever Cluster
 */
const u16 sensorDevice_inClusterList[] =
{
	ZCL_CLUSTER_GEN_BASIC,
#ifdef ZCL_POWER_CFG
	ZCL_CLUSTER_GEN_POWER_CFG,
#endif
#ifdef ZCL_IDENTIFY
	ZCL_CLUSTER_GEN_IDENTIFY,
#endif
#ifdef ZCL_ON_OFF
#if !NOT_INPYT_ONOFF
	ZCL_CLUSTER_GEN_ON_OFF,
#endif
#endif
#ifdef ZCL_POLL_CTRL
	ZCL_CLUSTER_GEN_POLL_CONTROL,
#endif
#ifdef ZCL_DIHUMIDIFICATION_CONTROL
	ZCL_CLUSTER_HAVC_DIHUMIDIFICATION_CONTROL,
#endif
#ifdef ZCL_THERMOSTAT_UI_CFG
	ZCL_CLUSTER_HAVC_USER_INTERFACE_CONFIG,
#endif
#ifdef ZCL_ILLUMINANCE_MEASUREMENT
	ZCL_CLUSTER_MS_ILLUMINANCE_MEASUREMENT,
#endif
#ifdef ZCL_ILLUMINANCE_LEVEL_SENSING
	ZCL_CLUSTER_MS_ILLUMINANCE_LEVEL_SENSING_CONFIG,
#endif
#ifdef ZCL_TEMPERATURE_MEASUREMENT
	ZCL_CLUSTER_MS_TEMPERATURE_MEASUREMENT,
#endif
#ifdef ZCL_RELATIVE_HUMIDITY_MEASUREMENT
    ZCL_CLUSTER_MS_RELATIVE_HUMIDITY,
#endif
#ifdef ZCL_OCCUPANCY_SENSING
	ZCL_CLUSTER_MS_OCCUPANCY_SENSING,
#endif
#ifdef ZCL_IAS_ZONE
	ZCL_CLUSTER_SS_IAS_ZONE,
#endif
};

#if (DEV_SERVICES & SERVICE_PLM)
const u16 sensorDevice_inClusterList2[] =
{
    ZCL_CLUSTER_MS_RELATIVE_HUMIDITY
};
#endif

/**
 *  @brief Definition for Outgoing cluster / Client Cluster
 */
const u16 sensorDevice_outClusterList[] =
{
#ifdef ZCL_GROUP
	ZCL_CLUSTER_GEN_GROUPS,
#endif
#if defined(ZCL_ON_OFF) || (USE_REMOTE_ONOFF)
	ZCL_CLUSTER_GEN_ON_OFF,
#endif
#ifdef ZCL_OTA
    ZCL_CLUSTER_OTA,
#endif
};

/**
 *  @brief Definition for Server cluster number and Client cluster number
 */
#define sensorDevice_IN_CLUSTER_NUM		(sizeof(sensorDevice_inClusterList)/sizeof(sensorDevice_inClusterList[0]))
#define sensorDevice_OUT_CLUSTER_NUM	(sizeof(sensorDevice_outClusterList)/sizeof(sensorDevice_outClusterList[0]))
#if (DEV_SERVICES & SERVICE_PLM)
#define sensorDevice_IN_CLUSTER_NUM2		(sizeof(sensorDevice_inClusterList2)/sizeof(sensorDevice_inClusterList2[0]))
#endif

/**
 *  @brief Definition for simple description for HA profile
 */
const af_simple_descriptor_t sensorDevice_simpleDesc =
{
	HA_PROFILE_ID,                      	/* Application profile identifier */
	HA_DEV_TEMPERATURE_SENSOR,              /* Application device identifier */
	SENSOR_DEVICE_ENDPOINT,         		/* Endpoint */
	1,										/* Application device version */
	0,										/* Reserved */
	sensorDevice_IN_CLUSTER_NUM,           	/* Application input cluster count */
	sensorDevice_OUT_CLUSTER_NUM,          	/* Application output cluster count */
	(u16 *)sensorDevice_inClusterList,    	/* Application input cluster list */
	(u16 *)sensorDevice_outClusterList,   	/* Application output cluster list */
};

#if (DEV_SERVICES & SERVICE_PLM)
const af_simple_descriptor_t sensorDevice_simpleDesc2 =
{
	HA_PROFILE_ID,                      	/* Application profile identifier */
	HA_DEV_TEMPERATURE_SENSOR,              		/* Application device identifier */
	SENSOR_DEVICE_ENDPOINT2,         		/* Endpoint */
	1,										/* Application device version */
	0,										/* Reserved */
	sensorDevice_IN_CLUSTER_NUM2,           	/* Application input cluster count */
	0,//	sensorDevice_OUT_CLUSTER_NUM2,          	/* Application output cluster count */
	(u16 *)sensorDevice_inClusterList2,    	/* Application input cluster list */
	0 //	(u16 *)sensorDevice_outClusterList1,   	/* Application output cluster list */
};
#endif

/* Basic */
zcl_basicAttr_t g_zcl_basicAttrs =
{
	.zclVersion 	= 0x03,
	.appVersion 	= APP_BUILD,
	.stackVersion 	= (STACK_RELEASE|STACK_BUILD),
	.hwVersion		= BOARD,
	.manuName		= ZCL_BASIC_MFG_NAME,
	.modelId		= ZCL_BASIC_MODEL_ID,
#ifdef ZCL_BASIC_SW_BUILD_ID
	.swBuildId		= ZCL_BASIC_SW_BUILD_ID,
#endif
#ifdef ZCL_BASIC_DATE_CODE
	.dateCode 		= ZCL_BASIC_DATE_CODE,
#endif
	.powerSource	= POWER_SOURCE_BATTERY,
	.deviceEnable	= TRUE,
};

const zclAttrInfo_t basic_attrTbl[] =
{
	{ ZCL_ATTRID_BASIC_ZCL_VER,      		ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ,  						(u8*)&g_zcl_basicAttrs.zclVersion},
	{ ZCL_ATTRID_BASIC_APP_VER,      		ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ,  						(u8*)&g_zcl_basicAttrs.appVersion},
	{ ZCL_ATTRID_BASIC_STACK_VER,    		ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ,  						(u8*)&g_zcl_basicAttrs.stackVersion},
	{ ZCL_ATTRID_BASIC_HW_VER,       		ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ,  						(u8*)&g_zcl_basicAttrs.hwVersion},
#if USE_CHG_NAME
	{ ZCL_ATTRID_BASIC_MFR_NAME,     		ZCL_DATA_TYPE_CHAR_STR, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,	(u8*)g_zcl_basicAttrs.manuName},
	{ ZCL_ATTRID_BASIC_MODEL_ID,     		ZCL_DATA_TYPE_CHAR_STR, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,	(u8*)g_zcl_basicAttrs.modelId},
#else
	{ ZCL_ATTRID_BASIC_MFR_NAME,     		ZCL_DATA_TYPE_CHAR_STR, ACCESS_CONTROL_READ,  						(u8*)g_zcl_basicAttrs.manuName},
	{ ZCL_ATTRID_BASIC_MODEL_ID,     		ZCL_DATA_TYPE_CHAR_STR, ACCESS_CONTROL_READ,						(u8*)g_zcl_basicAttrs.modelId},
#endif
	{ ZCL_ATTRID_BASIC_DATE_CODE,           ZCL_DATA_TYPE_CHAR_STR, ACCESS_CONTROL_READ,                        (u8*)g_zcl_basicAttrs.dateCode},
	{ ZCL_ATTRID_BASIC_POWER_SOURCE, 		ZCL_DATA_TYPE_ENUM8,    ACCESS_CONTROL_READ,  						(u8*)&g_zcl_basicAttrs.powerSource},
	{ ZCL_ATTRID_BASIC_DEV_ENABLED,  		ZCL_DATA_TYPE_BOOLEAN,  ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_basicAttrs.deviceEnable},
	{ ZCL_ATTRID_BASIC_SW_BUILD_ID,  		ZCL_DATA_TYPE_CHAR_STR, ACCESS_CONTROL_READ,  						(u8*)&g_zcl_basicAttrs.swBuildId},

	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, 	ZCL_DATA_TYPE_UINT16,  	ACCESS_CONTROL_READ,  						(u8*)&zcl_attr_global_clusterRevision},
};

#define ZCL_BASIC_ATTR_NUM 				sizeof(basic_attrTbl) / sizeof(zclAttrInfo_t)

#ifdef ZCL_IDENTIFY
/* Identify */
zcl_identifyAttr_t g_zcl_identifyAttrs =
{
	.identifyTime	= 0x0000,
};

const zclAttrInfo_t identify_attrTbl[] =
{
	{ ZCL_ATTRID_IDENTIFY_TIME,  			ZCL_DATA_TYPE_UINT16,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_identifyAttrs.identifyTime },

	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, 	ZCL_DATA_TYPE_UINT16,  	ACCESS_CONTROL_READ,  						(u8*)&zcl_attr_global_clusterRevision},
};

#define ZCL_IDENTIFY_ATTR_NUM			sizeof(identify_attrTbl) / sizeof(zclAttrInfo_t)
#endif

#ifdef ZCL_POWER_CFG
/* power */
zcl_powerAttr_t g_zcl_powerAttrs =
{
    .batteryVoltage    = 0xff, //in 100 mV units, 0xff - unknown
    .batteryPercentage = 0xff //in 0,5% units, 0xff - unknown
};

const zclAttrInfo_t powerCfg_attrTbl[] =
{
	{ ZCL_ATTRID_BATTERY_VOLTAGE,      		   ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE,	(u8*)&g_zcl_powerAttrs.batteryVoltage},
	{ ZCL_ATTRID_BATTERY_PERCENTAGE_REMAINING, ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE, (u8*)&g_zcl_powerAttrs.batteryPercentage},

	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, 	ZCL_DATA_TYPE_UINT16,  	ACCESS_CONTROL_READ,  						(u8*)&zcl_attr_global_clusterRevision},
};

#define	ZCL_POWER_CFG_ATTR_NUM		 sizeof(powerCfg_attrTbl) / sizeof(zclAttrInfo_t)
#endif

#if defined(ZCL_ON_OFF) || (USE_REMOTE_ONOFF)
/* On/Off */
zcl_onOffAttr_t g_zcl_onOffAttrs =
{
	.onOff				= 0,
//	.globalSceneControl	= 1,
//	.onTime				= 0x0000,
//	.offWaitTime		= 0x0000,
	.startUpOnOff 		= ZCL_START_UP_ONOFF_SET_ONOFF_TO_OFF,
};
const zclAttrInfo_t onOff_attrTbl[] =
{
	{ ZCL_ATTRID_ONOFF,  					ZCL_DATA_TYPE_BOOLEAN,  ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE,  (u8*)&g_zcl_onOffAttrs.onOff},
//	{ ZCL_ATTRID_GLOBAL_SCENE_CONTROL, 		ZCL_DATA_TYPE_BOOLEAN, 	ACCESS_CONTROL_READ, 							  (u8*)&g_zcl_onOffAttrs.globalSceneControl},
//	{ ZCL_ATTRID_ON_TIME, 					ZCL_DATA_TYPE_UINT16, 	ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, 	  (u8*)&g_zcl_onOffAttrs.onTime},
//	{ ZCL_ATTRID_OFF_WAIT_TIME, 			ZCL_DATA_TYPE_UINT16, 	ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, 	  (u8*)&g_zcl_onOffAttrs.offWaitTime},
	{ ZCL_ATTRID_START_UP_ONOFF, 			ZCL_DATA_TYPE_ENUM8, 	ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, 	  (u8*)&g_zcl_onOffAttrs.startUpOnOff},
	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, 	ZCL_DATA_TYPE_UINT16,  	ACCESS_CONTROL_READ,  							  (u8*)&zcl_attr_global_clusterRevision},
};
#define ZCL_ONOFF_ATTR_NUM	 sizeof(onOff_attrTbl) / sizeof(zclAttrInfo_t)

#endif

#ifdef ZCL_IAS_ZONE
/* IAS Zone */
zcl_iasZoneAttr_t g_zcl_iasZoneAttrs =
{
	.zoneState		= ZONE_STATE_NOT_ENROLLED,
	.zoneType		= ZONE_TYPE_CONTACT_SWITCH,
	.zoneStatus		= 0x00,
	.iasCieAddr		= {0x00},
	.zoneId 		= ZCL_ZONE_ID_INVALID,
};

const zclAttrInfo_t iasZone_attrTbl[] =
{
	{ ZCL_ATTRID_ZONE_STATE,   ZCL_DATA_TYPE_ENUM8,     ACCESS_CONTROL_READ,  						(u8*)&g_zcl_iasZoneAttrs.zoneState },
	{ ZCL_ATTRID_ZONE_TYPE,    ZCL_DATA_TYPE_ENUM16,    ACCESS_CONTROL_READ,  						(u8*)&g_zcl_iasZoneAttrs.zoneType },
	{ ZCL_ATTRID_ZONE_STATUS,  ZCL_DATA_TYPE_BITMAP16,  ACCESS_CONTROL_READ,  						(u8*)&g_zcl_iasZoneAttrs.zoneStatus },
	{ ZCL_ATTRID_IAS_CIE_ADDR, ZCL_DATA_TYPE_IEEE_ADDR, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)g_zcl_iasZoneAttrs.iasCieAddr },
	{ ZCL_ATTRID_ZONE_ID,	   ZCL_DATA_TYPE_UINT8,     ACCESS_CONTROL_READ,  						(u8*)&g_zcl_iasZoneAttrs.zoneId},

	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  				(u8*)&zcl_attr_global_clusterRevision},
};

#define	ZCL_IASZONE_ATTR_NUM		 sizeof(iasZone_attrTbl) / sizeof(zclAttrInfo_t)
#endif

#ifdef ZCL_ILLUMINANCE_MEASUREMENT
zcl_illuminanceAttr_t	g_zcl_illuminanceAttrs = {
		.cfg = {
			.z = ADC_LX_ZERO_DEF,
			.k = ADC_LX_COEF_DEF,
#if !ZCL_THERMOSTAT_UI_CFG
			.measureInterval = READ_SENSOR_TIMER_SEC
#endif
		},
		.measuredVal = 0xffff,
		.minMeasuredVal = 1,
		.maxMeasuredVal = 0xfffe,
#ifdef ZCL_ATTR_TOLERANCE_ENABLE
		.tolerance = 0,
#endif
#ifdef ZCL_ATTR_LIGHT_SENSOR_TYPE_ENABLE
		.lightSensorType = 0,
#endif
#ifdef ZCL_ILLUMINANCE_LEVEL_SENSING
		.TargetLevelzLx = 0xffff,
		.levelStatus = ILSC_NONE, // {ILSC_NONE, ILSC_NONE, ILSC_NONE},
#endif
};

const zclAttrInfo_t illuminanceMeasure_attrTbl[] = {
    { ZCL_ATTRID_MEASURED_VALUE,          ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE, (u8*)&g_zcl_illuminanceAttrs.measuredVal},
    { ZCL_ATTRID_MIN_MEASURED_VALUE,      ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ, (u8*)&g_zcl_illuminanceAttrs.minMeasuredVal },
    { ZCL_ATTRID_MAX_MEASURED_VALUE,      ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ, (u8*)&g_zcl_illuminanceAttrs.maxMeasuredVal },
#ifdef ZCL_ATTR_TOLERANCE_ENABLE
    { ZCL_ATTRID_TOLERANCE,               ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ, (u8*)&g_zcl_illuminanceAttrs.tolerance },
#endif
#ifdef ZCL_ATTR_LIGHT_SENSOR_TYPE_ENABLE
    { ZCL_ATTRID_LIGHT_SENSOR_TYPE,       ZCL_DATA_TYPE_ENUM8,  ACCESS_CONTROL_READ, (u8*)&g_zcl_illuminanceAttrs.lightSensorType },
#endif
    { ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ, (u8*)&zcl_attr_global_clusterRevision},
};

#define ZCL_ILLUMINANCE_ATTR_NUM  (sizeof(illuminanceMeasure_attrTbl) / sizeof(zclAttrInfo_t))

#ifdef ZCL_ILLUMINANCE_LEVEL_SENSING
// Cluster 0x0401: ZCL_CLUSTER_MS_ILLUMINANCE_LEVEL_SENSING_CONFIG

const zclAttrInfo_t ilsc_attrTbl[] = {
    { ZCL_ATTRID_ILSC_LEVEL_STATUS,       ZCL_DATA_TYPE_ENUM8,  ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE, (u8*)&g_zcl_illuminanceAttrs.levelStatus},
#ifdef ZCL_ATTR_LIGHT_SENSOR_TYPE_ENABLE
    { ZCL_ATTRID_ILSC_LIGHT_SENSOR_TYPE,  ZCL_DATA_TYPE_ENUM8,  ACCESS_CONTROL_READ, (u8*)&g_zcl_illuminanceAttrs.lightSensorType },
#endif
    { ZCL_ATTRID_ILSC_TARGET_LEVEL,       ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_illuminanceAttrs.TargetLevelzLx},
#if !ZCL_THERMOSTAT_UI_CFG
	{ ZCL_CUSTOM_ATTRID_MEASURE_INTERVAL, ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_illuminanceAttrs.cfg.measureInterval},
#endif
    { ZCL_CUSTOM_ATTRID_LX_SENSOR_ZERO,   ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_illuminanceAttrs.cfg.z},
    { ZCL_CUSTOM_ATTRID_LX_SENSOR_COEF,   ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_illuminanceAttrs.cfg.k},
    { ZCL_CUSTOM_ATTRID_LX_SENSOR_TAGET,  ZCL_DATA_TYPE_UINT24, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_illuminanceAttrs.lxTargetLevel},
    { ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ, (u8*)&zcl_attr_global_clusterRevision },
};

#define ZCL_ILSC_ATTR_NUM  (sizeof(ilsc_attrTbl) / sizeof(zclAttrInfo_t))

#endif // ZCL_ILLUMINANCE_LEVEL_SENSING
#endif // ZCL_ILLUMINANCE_MEASUREMENT

#ifdef ZCL_TEMPERATURE_MEASUREMENT
zcl_temperatureAttr_t g_zcl_temperatureAttrs =
{
	.measuredValue	= 0x8000,
	.minValue 		= -5000,
	.maxValue		= 17500,
	.tolerance		= 0,
};

const zclAttrInfo_t temperature_measurement_attrTbl[] =
{
	{ ZCL_TEMPERATURE_MEASUREMENT_ATTRID_MEASUREDVALUE,       	ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE, (u8*)&g_zcl_temperatureAttrs.measuredValue },
	{ ZCL_TEMPERATURE_MEASUREMENT_ATTRID_MINMEASUREDVALUE,      ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ, (u8*)&g_zcl_temperatureAttrs.minValue },
	{ ZCL_TEMPERATURE_MEASUREMENT_ATTRID_MAXMEASUREDVALUE,      ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ, (u8*)&g_zcl_temperatureAttrs.maxValue },
	{ ZCL_TEMPERATURE_MEASUREMENT_ATTRID_TOLERANCE,       		ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE, (u8*)&g_zcl_temperatureAttrs.tolerance },

	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, 	ZCL_DATA_TYPE_UINT16,  	ACCESS_CONTROL_READ,  						(u8*)&zcl_attr_global_clusterRevision},
};

#define	ZCL_TEMPERATURE_MEASUREMENT_ATTR_NUM		 sizeof(temperature_measurement_attrTbl) / sizeof(zclAttrInfo_t)
#endif


#ifdef ZCL_RELATIVE_HUMIDITY
zcl_relHumidityAttr_t g_zcl_relHumidityAttrs =
{
	.measuredValue	= 0xffff,
	.minValue 		= 0,
	.maxValue		= 9999,
	.tolerance		= 0,
};

const zclAttrInfo_t relative_humdity_attrTbl[] =
{
	{ ZCL_RELATIVE_HUMIDITY_ATTRID_MEASUREDVALUE,       ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE, (u8*)&g_zcl_relHumidityAttrs.measuredValue },
	{ ZCL_RELATIVE_HUMIDITY_ATTRID_MINMEASUREDVALUE,    ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ, (u8*)&g_zcl_relHumidityAttrs.minValue },
	{ ZCL_RELATIVE_HUMIDITY_ATTRID_MAXMEASUREDVALUE,    ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ, (u8*)&g_zcl_relHumidityAttrs.maxValue },
	{ ZCL_RELATIVE_HUMIDITY_ATTRID_TOLERANCE,      		ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE, (u8*)&g_zcl_relHumidityAttrs.tolerance },

	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, 	ZCL_DATA_TYPE_UINT16,  	ACCESS_CONTROL_READ,  						(u8*)&zcl_attr_global_clusterRevision},
};

#define	ZCL_RELATIVE_HUMIDITY_ATTR_NUM		 sizeof(relative_humdity_attrTbl) / sizeof(zclAttrInfo_t)

#if (DEV_SERVICES & SERVICE_PLM)

zcl_MoistureAttr_t g_zcl_MoistureAttrs =
{
	.measuredValue	= 0xffff,
	.minValue 		= 0,
	.maxValue		= 9999,
	.tolerance		= 0,
};

const zclAttrInfo_t relative_humdity_attrTbl2[] =
{
	{ ZCL_RELATIVE_HUMIDITY_ATTRID_MEASUREDVALUE,       ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE, (u8*)&g_zcl_MoistureAttrs.measuredValue },
	{ ZCL_RELATIVE_HUMIDITY_ATTRID_MINMEASUREDVALUE,    ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ, (u8*)&g_zcl_MoistureAttrs.minValue },
	{ ZCL_RELATIVE_HUMIDITY_ATTRID_MAXMEASUREDVALUE,    ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ, (u8*)&g_zcl_MoistureAttrs.maxValue },
	{ ZCL_RELATIVE_HUMIDITY_ATTRID_TOLERANCE,      		ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE, (u8*)&g_zcl_MoistureAttrs.tolerance },

	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, 	ZCL_DATA_TYPE_UINT16,  	ACCESS_CONTROL_READ,  						(u8*)&zcl_attr_global_clusterRevision},
};
#endif

#define	ZCL_RELATIVE_HUMIDITY_ATTR_NUM2		 sizeof(relative_humdity_attrTbl2) / sizeof(zclAttrInfo_t)

#endif // ZCL_RELATIVE_HUMIDITY

#ifdef ZCL_THERMOSTAT_UI_CFG
zcl_thermostatUICfgAttr_t g_zcl_thermostatUICfgAttrs;
const zcl_thermostatUICfgAttr_t g_zcl_thermostatUICfgDefault = {
		.temp_offset = 0,
		.humi_offset = 0,
		.measureInterval = READ_SENSOR_TIMER_SEC,
#if	USE_DISPLAY
		.TemperatureDisplayMode = 0,
#if SHOW_SMILEY
		.showSmiley = 0,
		.temp_comfort_min = 2000,  // +20.00 C  параметры ГОСТ, СНиП
		.temp_comfort_max = 2500,  // +25.00 C
		.humi_comfort_min = 4000,  // 40.00 %
		.humi_comfort_max = 6000  // 60.00 %
#endif
#endif
};

const zclAttrInfo_t thermostat_ui_cfg_attrTbl[] =
{
#if	USE_DISPLAY
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_TEMPERATUREDISPLAYMODE,       ZCL_DATA_TYPE_ENUM8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_thermostatUICfgAttrs.TemperatureDisplayMode },
#endif
#if SHOW_SMILEY
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_SCHEDULEPROGRAMMINGVISIBILITY,   ZCL_DATA_TYPE_ENUM8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_thermostatUICfgAttrs.showSmiley },
#endif
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_OFFSET_TEMP,   ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_thermostatUICfgAttrs.temp_offset },
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_OFFSET_HUMI,   ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_thermostatUICfgAttrs.humi_offset },
#if	SHOW_SMILEY
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_COMFORT_MIN_T,   ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_thermostatUICfgAttrs.temp_comfort_min },
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_COMFORT_MAX_T,   ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_thermostatUICfgAttrs.temp_comfort_max },

	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_COMFORT_MIN_H,   ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_thermostatUICfgAttrs.humi_comfort_min },
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_COMFORT_MAX_H,   ZCL_DATA_TYPE_UINT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_thermostatUICfgAttrs.humi_comfort_max },
#endif
#if	USE_DISPLAY
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_DISPLAY_OFF,   ZCL_DATA_TYPE_ENUM8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_thermostatUICfgAttrs.display_off },
#endif
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_MEASURE_INTERVAL,   ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_thermostatUICfgAttrs.measureInterval },

#if USE_TRIGGER
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_TRIGGER_TRH_T,   ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&trg.temp_threshold },
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_TRIGGER_HST_T,   ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&trg.temp_hysteresis },
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_TRIGGER_TRH_H,   ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&trg.humi_threshold },
	{ ZCL_THERMOSTAT_UI_CFG_ATTRID_TRIGGER_HST_H,   ZCL_DATA_TYPE_INT16,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&trg.humi_hysteresis },
#endif
	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, 	ZCL_DATA_TYPE_UINT16,  	ACCESS_CONTROL_READ,  						(u8*)&zcl_attr_global_clusterRevision},
};

#define	ZCL_THERMOSTAT_UI_CFG_ATTR_NUM		 sizeof(thermostat_ui_cfg_attrTbl) / sizeof(zclAttrInfo_t)
#endif // ZCL_THERMOSTAT_UI_CFG


#ifdef ZCL_DIHUMIDIFICATION_CONTROL
// Cluster 0x0203: ZCL_CLUSTER_HAVC_DIHUMIDIFICATION_CONTROL
// #include "zcl_dehumidification_control.h"

zcl_dhumCfgAttr_t zcl_dhumCfgAttr = {
		.rh = 0,
		.cooling = 0, // 0..DHUM_MaxCoolMax
		.setpoint = DHUM_SetpointDef,
		.rhmode = DHUM_RH_ModeLocale,
		.lockout = DHUM_LockoutNotAllowed,
		.hysteresis = DHUM_HysteresisDef,
		.maxcool =  DHUM_MaxCoolMax,
		.display = DHUM_NotDisplayed
};

zcl_dhumSaveCfg_t zcl_dhumSaveCfg = {
		.setpoint = DHUM_SetpointDef,
		.hysteresis = DHUM_HysteresisDef
};

const zclAttrInfo_t dhum_attrTbl[] =
{
	{ ZCL_ATTRID_DHUM_RELATIVE_HUMIDITY, ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ, (u8*)&zcl_dhumCfgAttr.rh },
	{ ZCL_ATTRID_DHUM_COOLING,       ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE, (u8*)&zcl_dhumCfgAttr.cooling },
	{ ZCL_ATTRID_DHUM_RH_SETPOINT,   ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&zcl_dhumCfgAttr.setpoint },
	{ ZCL_ATTRID_DHUM_RH_MODE,       ZCL_DATA_TYPE_ENUM8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&zcl_dhumCfgAttr.rhmode },
	{ ZCL_ATTRID_DHUM_LOCKOUT,       ZCL_DATA_TYPE_ENUM8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&zcl_dhumCfgAttr.lockout },
	{ ZCL_ATTRID_DHUM_HYSTERESIS,    ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&zcl_dhumCfgAttr.hysteresis },
	{ ZCL_ATTRID_DHUM_MAXCOOL,       ZCL_DATA_TYPE_UINT8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&zcl_dhumCfgAttr.maxcool },
	{ ZCL_ATTRID_DHUM_DISPLAY,       ZCL_DATA_TYPE_ENUM8,    ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&zcl_dhumCfgAttr.display },
	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, 	ZCL_DATA_TYPE_UINT16,  	ACCESS_CONTROL_READ,  						(u8*)&zcl_attr_global_clusterRevision},
};

#define	ZCL_DHUM_ATTR_NUM		 sizeof(dhum_attrTbl) / sizeof(zclAttrInfo_t)
#endif // ZCL_HVAC_DIHUMIDIFICATION_CONTROL

#ifdef ZCL_OCCUPANCY_SENSING
#if USE_SENSOR_RC2417
#define ZCL_ATTRID_RADAR_ZONE1_M_THRES	0x5101
#define ZCL_ATTRID_RADAR_ZONE1_S_THRES	0x5102
#define ZCL_ATTRID_RADAR_ZONE2_M_THRES	0x5103
#define ZCL_ATTRID_RADAR_ZONE2_S_THRES	0x5104
#define ZCL_ATTRID_RADAR_ZONE3_M_THRES	0x5105
#define ZCL_ATTRID_RADAR_ZONE3_S_THRES	0x5106
#define ZCL_ATTRID_RADAR_TRITH			0x5107
#define ZCL_ATTRID_RADAR_ENABLE			0x5108
#endif
#if USE_BLINK_LED
#define ZCL_ATTRID_MOTION_LED			0x5109
#ifndef DEF_MOTION_LED
#define DEF_MOTION_LED					1
#endif
#endif

#if USE_BED_LOGIC
#define ZCL_ATTRID_BED_HEARTBEAT		0x5110	// UINT16, minutes (1..1440)
#define ZCL_ATTRID_BED_SETTLE			0x5111	// UINT8, seconds (0..30)
#define ZCL_ATTRID_BED_SAMPLE			0x5112	// UINT8, seconds (1..60)
#define ZCL_ATTRID_BED_CONFIRM			0x5113	// UINT8, extra checks (0..5)
#define ZCL_ATTRID_BED_DEBUG			0x5114	// BOOLEAN, report PIR / radar OUT levels (not saved)
#define ZCL_ATTRID_BED_RADAR_ONLY		0x5115	// BOOLEAN, radar presence also starts the quiet timer
#define ZCL_ATTRID_RADAR_FTIME			0x5116	// UINT16, AT+FTIME ms
#define ZCL_ATTRID_RADAR_STIME			0x5117	// UINT16, AT+STIME ms
#define ZCL_ATTRID_RADAR_HOLD			0x5118	// UINT16, AT+HOLD s
#define ZCL_ATTRID_RADAR_R1				0x5119	// UINT16, AT+R1 cm (0 = not sent)
#define ZCL_ATTRID_RADAR_ONTH			0x511A	// UINT8, AT+ONTH
#define ZCL_ATTRID_RADAR_RESET			0x511B	// BOOLEAN, AT+RESET at the end of the configuration
#define ZCL_ATTRID_LIGHT_INTERVAL		0x511C	// UINT16, s: light sensor send period, 0 = off
#define ZCL_ATTRID_LIGHT_ON_OCC			0x511D	// BOOLEAN, light value also on IN_BED change
#define ZCL_ATTRID_CAL_STATUS			0x511E	// UINT8, radar calibration result (read only)
#define ZCL_ATTRID_CAL_EMPTY			0x511F	// UINT8, calibration: lowest clean R1TH, empty bed
#define ZCL_ATTRID_CAL_OCC				0x5120	// UINT8, calibration: highest detecting R1TH, occupied
#define ZCL_ATTRID_CAL_PROGRESS			0x5123	// UINT8, calibration progress 1/2/100/0 (sent)
#define ZCL_ATTRID_CAL_LOG				0x5126	// CHAR_STR, calibration trace (read only)
#define ZCL_ATTRID_RADAR_CFAR			0x5124	// UINT8, AT+CFAR (experimental), 0 = not sent
#define ZCL_ATTRID_RADAR_NMF			0x5125	// UINT8, AT+NMF (experimental), 0 = not sent
#define ZCL_ATTRID_BED_LEAVE			0x5127	// UINT16, s: radar OUT low this long in IN_BED before the OFF check
#define ZCL_ATTRID_BED_REJOIN			0x5128	// UINT8, min after OFF_BED: presence -> immediate check, 0 = off
#define ZCL_ATTRID_VERIFY_MIN			0x5129	// UINT8, min: OFF_BED verification window, 0 = off
#define ZCL_ATTRID_VERIFY_TH			0x512A	// UINT8, R1TH while verifying, 0 = auto
#define ZCL_ATTRID_VERIFY_HITS			0x512B	// UINT8, 1 s samples with OUT high within 30 s = presence
#define ZCL_ATTRID_RADAR_R1_ACK			0x512C	// UINT8, AT+R1 reply: 0 not sent, 1 OK, 2 no OK (read only)
#define ZCL_ATTRID_VERIFY_STATE			0x512D	// UINT8, verification running (read only, sent on change)
#define ZCL_ATTRID_RADAR_FAULT			0x512E	// UINT8, radar did not answer: 0 ok, 1 fault (read only, sent on change)
#define ZCL_ATTRID_RADAR_RECOVER		0x512F	// UINT8, recovery step that helped: 1 AT+RESET, 2 BREAK, 3 config, 255 none
#endif

zcl_occupancyAttr_t zcl_occupAttr = {
	.occupancy		= 0, // bitmap
#if (BOARD == BOARD_ZG204ZS) || (BOARD == BOARD_ZG204ZM_BED)
	.sensor_type	= 2, // 2 = PIR and Radar (Dual)
#else
	.sensor_type	= 0, // = PIR
#endif
	.delay	= DEF_OCCUPANCY_DELAY,
#if USE_SENSOR_XBR818 || USE_SENSOR_RC2417
	.oc2un_delay	= 0,
	.thres	= DEF_OCCUPANCY_THRES,
#endif
#if USE_SENSOR_RC2417
	.zone1_m_thres	= DEF_RC2417_ZONE1_M_THRES,
	.zone1_s_thres	= DEF_RC2417_ZONE1_S_THRES,
	.zone2_m_thres	= DEF_RC2417_ZONE2_M_THRES,
	.zone2_s_thres	= DEF_RC2417_ZONE2_S_THRES,
	.zone3_m_thres	= DEF_RC2417_ZONE3_M_THRES,
	.zone3_s_thres	= DEF_RC2417_ZONE3_S_THRES,
	.trith			= DEF_RC2417_TRITH,
	.radar_en		= DEF_RC2417_ENABLE,
#endif
#if USE_BLINK_LED
	.led_motion		= DEF_MOTION_LED,
#endif
#if USE_BED_LOGIC
	.bed_heartbeat	= DEF_BED_HEARTBEAT_MIN,
	.bed_settle		= DEF_BED_SETTLE_SEC,
	.bed_sample		= DEF_BED_SAMPLE_SEC,
	.bed_confirm	= DEF_BED_CONFIRM,
	.bed_radar_only	= DEF_BED_RADAR_ONLY,
	.bed_leave		= DEF_BED_LEAVE_SEC,
	.bed_rejoin		= DEF_BED_REJOIN_MIN,
	.verify_min		= DEF_VERIFY_MIN,
	.verify_th		= DEF_VERIFY_TH_AUTO,
	.verify_hits	= DEF_VERIFY_HITS,
	.radar_ftime	= DEF_RADAR_FTIME,
	.radar_stime	= DEF_RADAR_STIME,
	.radar_hold		= DEF_BED_RADAR_HOLD_SEC,
	.radar_r1		= DEF_RADAR_R1,
	.radar_onth		= DEF_RADAR_ONTH,
	.radar_reset	= DEF_RADAR_RESET,
	.light_interval	= DEF_LIGHT_INTERVAL,
	.light_on_occ	= DEF_LIGHT_ON_OCC,
#endif
};
/* Attribute record list */
const zclAttrInfo_t occupancy_attrTbl[] = {
	{ ZCL_ATTRID_OCCUPANCY,  ZCL_DATA_TYPE_BITMAP8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_REPORTABLE,  (u8*)&zcl_occupAttr.occupancy},
	{ ZCL_ATTRID_OCCUPANCY_SENSOR_TYPE,  ZCL_DATA_TYPE_ENUM8,   ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.sensor_type},
	{ ZCL_ATTRID_PIR_OCCU2UNOCCU_DELAY,  ZCL_DATA_TYPE_UINT16,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.delay},
#if USE_SENSOR_XBR818 || USE_SENSOR_RC2417
	{ ZCL_ATTRID_PIR_UNOCCU2OCCU_DELAY,  ZCL_DATA_TYPE_UINT16,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.oc2un_delay},
	{ ZCL_ATTRID_PIR_UNOCCU2OCCU_THRES,  ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.thres},
#endif
#if USE_SENSOR_RC2417
	{ ZCL_ATTRID_RADAR_ZONE1_M_THRES,  ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.zone1_m_thres},
	{ ZCL_ATTRID_RADAR_ZONE1_S_THRES,  ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.zone1_s_thres},
	{ ZCL_ATTRID_RADAR_ZONE2_M_THRES,  ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.zone2_m_thres},
	{ ZCL_ATTRID_RADAR_ZONE2_S_THRES,  ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.zone2_s_thres},
	{ ZCL_ATTRID_RADAR_ZONE3_M_THRES,  ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.zone3_m_thres},
	{ ZCL_ATTRID_RADAR_ZONE3_S_THRES,  ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.zone3_s_thres},
	{ ZCL_ATTRID_RADAR_TRITH,          ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.trith},
	{ ZCL_ATTRID_RADAR_ENABLE,         ZCL_DATA_TYPE_BOOLEAN, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.radar_en},
#endif
#if USE_BLINK_LED
	{ ZCL_ATTRID_MOTION_LED,           ZCL_DATA_TYPE_BOOLEAN, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.led_motion},
#endif
#if USE_BED_LOGIC
	{ ZCL_ATTRID_BED_HEARTBEAT,        ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.bed_heartbeat},
	{ ZCL_ATTRID_BED_SETTLE,           ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.bed_settle},
	{ ZCL_ATTRID_BED_SAMPLE,           ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.bed_sample},
	{ ZCL_ATTRID_BED_CONFIRM,          ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.bed_confirm},
	{ ZCL_ATTRID_BED_DEBUG,            ZCL_DATA_TYPE_BOOLEAN, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.bed_debug},
	{ ZCL_ATTRID_BED_RADAR_ONLY,       ZCL_DATA_TYPE_BOOLEAN, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.bed_radar_only},
	{ ZCL_ATTRID_RADAR_FTIME,          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.radar_ftime},
	{ ZCL_ATTRID_RADAR_STIME,          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.radar_stime},
	{ ZCL_ATTRID_RADAR_HOLD,           ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.radar_hold},
	{ ZCL_ATTRID_RADAR_R1,             ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.radar_r1},
	{ ZCL_ATTRID_RADAR_ONTH,           ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.radar_onth},
	{ ZCL_ATTRID_RADAR_RESET,          ZCL_DATA_TYPE_BOOLEAN, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.radar_reset},
	{ ZCL_ATTRID_LIGHT_INTERVAL,       ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.light_interval},
	{ ZCL_ATTRID_LIGHT_ON_OCC,         ZCL_DATA_TYPE_BOOLEAN, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.light_on_occ},
	{ ZCL_ATTRID_CAL_STATUS,           ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.cal_status},
	{ ZCL_ATTRID_CAL_EMPTY,            ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.cal_empty},
	{ ZCL_ATTRID_CAL_OCC,              ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.cal_occ},
	{ ZCL_ATTRID_CAL_PROGRESS,         ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.cal_progress},
	{ ZCL_ATTRID_CAL_LOG,              ZCL_DATA_TYPE_CHAR_STR, ACCESS_CONTROL_READ, (u8*)zcl_occupAttr.cal_log},
	{ ZCL_ATTRID_RADAR_CFAR,           ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.radar_cfar},
	{ ZCL_ATTRID_RADAR_NMF,            ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.radar_nmf},
	{ ZCL_ATTRID_BED_LEAVE,            ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.bed_leave},
	{ ZCL_ATTRID_BED_REJOIN,           ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.bed_rejoin},
	{ ZCL_ATTRID_VERIFY_MIN,           ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.verify_min},
	{ ZCL_ATTRID_VERIFY_TH,            ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.verify_th},
	{ ZCL_ATTRID_VERIFY_HITS,          ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.verify_hits},
	{ ZCL_ATTRID_RADAR_R1_ACK,         ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.radar_r1_ack},
	{ ZCL_ATTRID_VERIFY_STATE,         ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.verify_state},
	{ ZCL_ATTRID_RADAR_FAULT,          ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.radar_fault},
	{ ZCL_ATTRID_RADAR_RECOVER,        ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.radar_recover},
	{ 0x513D,                          ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.dev_mode},	// 0 BED, 1 PRESENCE
	{ 0x513C,                          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.state_resends},
	{ 0x513E,                          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.link_losses},
#if RADAR_PWR_FET && !RADAR_STRESS_TEST
	{ 0x513A,                          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.radar_pc_count},
	{ 0x513B,                          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.radar_daily},
	{ 0x513F,                          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.radar_stuck},
#endif
#if RADAR_STRESS_TEST
	{ 0x5130,                          ZCL_DATA_TYPE_UINT32,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.stress_cycles},
	{ 0x5131,                          ZCL_DATA_TYPE_UINT32,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.stress_fail_s},
	{ 0x5132,                          ZCL_DATA_TYPE_UINT8,   ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&zcl_occupAttr.verify_th},	// test mode, saved in the (unused) 0x512A field
	{ 0x5133,                          ZCL_DATA_TYPE_CHAR_STR, ACCESS_CONTROL_READ, (u8*)zcl_occupAttr.stress_rx},
	{ 0x5134,                          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.run_missing},
	{ 0x5135,                          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.run_recovered},
#if RADAR_PWR_FET
	{ 0x5136,                          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE,  (u8*)&rc2417_off_ms},	// not saved
	{ 0x5137,                          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.pc_faults},
	{ 0x5138,                          ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.pc_recovered},
	{ 0x5139,                          ZCL_DATA_TYPE_UINT32,  ACCESS_CONTROL_READ,  (u8*)&zcl_occupAttr.pc_tries},
#endif
#endif
#endif
	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  (u8*)&zcl_attr_global_clusterRevision},
};

#define	ZCL_OCCUPANCY_ATTR_NUM sizeof(occupancy_attrTbl) / sizeof(zclAttrInfo_t)

#endif // ZCL_OCCUPANCY_SENSING

#ifdef ZCL_POLL_CTRL
/* Poll Control */
zcl_pollCtrlAttr_t g_zcl_pollCtrlAttrs =
{
		.chkInInterval			= 3600*4, // 3600 sec, 1 hr
		.longPollInterval		= READ_SENSOR_TIMER_SEC*4,  // 3..240 sec
		.shortPollInterval		= 2, 	// 2 qs
		.fastPollTimeout		= 10*4,  // 10 sec
		.chkInIntervalMin		= 0,
		.longPollIntervalMin	= READ_SENSOR_TIMER_MIN_SEC*4, // 3 sec
		.fastPollTimeoutMax		= 60*4 // 60 sec
};

const zclAttrInfo_t pollCtrl_attrTbl[] =
{
	{ ZCL_ATTRID_CHK_IN_INTERVAL,  		ZCL_DATA_TYPE_UINT32, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_pollCtrlAttrs.chkInInterval },
	{ ZCL_ATTRID_LONG_POLL_INTERVAL, 	ZCL_DATA_TYPE_UINT32, ACCESS_CONTROL_READ, 						  (u8*)&g_zcl_pollCtrlAttrs.longPollInterval },
	{ ZCL_ATTRID_SHORT_POLL_INTERVAL, 	ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ, 						  (u8*)&g_zcl_pollCtrlAttrs.shortPollInterval },
	{ ZCL_ATTRID_FAST_POLL_TIMEOUT, 	ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (u8*)&g_zcl_pollCtrlAttrs.fastPollTimeout },
	{ ZCL_ATTRID_CHK_IN_INTERVAL_MIN, 	ZCL_DATA_TYPE_UINT32, ACCESS_CONTROL_READ, 						  (u8*)&g_zcl_pollCtrlAttrs.chkInIntervalMin},
	{ ZCL_ATTRID_LONG_POLL_INTERVAL_MIN,ZCL_DATA_TYPE_UINT32, ACCESS_CONTROL_READ, 						  (u8*)&g_zcl_pollCtrlAttrs.longPollIntervalMin },
	{ ZCL_ATTRID_FAST_POLL_TIMEOUT_MAX, ZCL_DATA_TYPE_UINT16, ACCESS_CONTROL_READ, 						  (u8*)&g_zcl_pollCtrlAttrs.fastPollTimeoutMax},

	{ ZCL_ATTRID_GLOBAL_CLUSTER_REVISION, ZCL_DATA_TYPE_UINT16,  ACCESS_CONTROL_READ,  					  (u8*)&zcl_attr_global_clusterRevision},
};

#define	ZCL_POLLCTRL_ATTR_NUM		 sizeof(pollCtrl_attrTbl) / sizeof(zclAttrInfo_t)

#endif // ZCL_POLL_CTRL

/**
 *  @brief Definition for simple contact sensor ZCL specific cluster
 */
const zcl_specClusterInfo_t g_sensorDeviceClusterList[] =
{
	{ZCL_CLUSTER_GEN_BASIC,			MANUFACTURER_CODE_NONE, ZCL_BASIC_ATTR_NUM, 	basic_attrTbl,  	zcl_basic_register,		sensorDevice_basicCb},
#ifdef ZCL_POWER_CFG
	{ZCL_CLUSTER_GEN_POWER_CFG,		MANUFACTURER_CODE_NONE,	ZCL_POWER_CFG_ATTR_NUM,	powerCfg_attrTbl,	zcl_powerCfg_register,	sensorDevice_powerCfgCb},
#endif
#ifdef ZCL_IDENTIFY
	{ZCL_CLUSTER_GEN_IDENTIFY,		MANUFACTURER_CODE_NONE, ZCL_IDENTIFY_ATTR_NUM,	identify_attrTbl,	zcl_identify_register,	sensorDevice_identifyCb},
#endif
#ifdef ZCL_GROUP
	{ZCL_CLUSTER_GEN_GROUPS,		MANUFACTURER_CODE_NONE,	0, 						NULL,  				zcl_group_register,		sensorDevice_groupCb},
#endif
#if defined(ZCL_ON_OFF) || (USE_REMOTE_ONOFF)
	{ZCL_CLUSTER_GEN_ON_OFF, MANUFACTURER_CODE_NONE, ZCL_ONOFF_ATTR_NUM, onOff_attrTbl, zcl_onOff_register, app_onOffCb},
#endif
#ifdef ZCL_POLL_CTRL
	{ZCL_CLUSTER_GEN_POLL_CONTROL,  MANUFACTURER_CODE_NONE, ZCL_POLLCTRL_ATTR_NUM, 	pollCtrl_attrTbl,   zcl_pollCtrl_register,	sensorDevice_pollCtrlCb},
#endif
#ifdef ZCL_DIHUMIDIFICATION_CONTROL
	{ZCL_CLUSTER_HAVC_DIHUMIDIFICATION_CONTROL, MANUFACTURER_CODE_NONE, ZCL_DHUM_ATTR_NUM, dhum_attrTbl, zcl_dehumidification_control_register,	NULL},
#endif
#ifdef ZCL_THERMOSTAT_UI_CFG
	{ZCL_CLUSTER_HAVC_USER_INTERFACE_CONFIG, MANUFACTURER_CODE_NONE, ZCL_THERMOSTAT_UI_CFG_ATTR_NUM, thermostat_ui_cfg_attrTbl,	zcl_thermostat_ui_cfg_register, 	NULL},
#endif
#ifdef ZCL_ILLUMINANCE_MEASUREMENT
	{ZCL_CLUSTER_MS_ILLUMINANCE_MEASUREMENT, MANUFACTURER_CODE_NONE, ZCL_ILLUMINANCE_ATTR_NUM, illuminanceMeasure_attrTbl, zcl_illuminanceMeasure_register, NULL},
#endif
#ifdef ZCL_ILLUMINANCE_LEVEL_SENSING
	{ZCL_CLUSTER_MS_ILLUMINANCE_LEVEL_SENSING_CONFIG, MANUFACTURER_CODE_NONE, ZCL_ILSC_ATTR_NUM, ilsc_attrTbl, zcl_illuminanceLevelSensing_register, NULL},
#endif
#ifdef ZCL_TEMPERATURE_MEASUREMENT
	{ZCL_CLUSTER_MS_TEMPERATURE_MEASUREMENT,	MANUFACTURER_CODE_NONE, ZCL_TEMPERATURE_MEASUREMENT_ATTR_NUM, temperature_measurement_attrTbl, 	zcl_temperature_measurement_register, 	NULL},
#endif
#ifdef ZCL_RELATIVE_HUMIDITY
	{ZCL_CLUSTER_MS_RELATIVE_HUMIDITY,	MANUFACTURER_CODE_NONE, ZCL_RELATIVE_HUMIDITY_ATTR_NUM, 		relative_humdity_attrTbl,	zcl_relative_humidity_register, 	NULL},
#endif
#ifdef ZCL_OCCUPANCY_SENSING
	{ZCL_CLUSTER_MS_OCCUPANCY_SENSING, MANUFACTURER_CODE_NONE, ZCL_OCCUPANCY_ATTR_NUM,	occupancy_attrTbl, zcl_occupancySensing_register, 	NULL},
#endif
#ifdef ZCL_IAS_ZONE
	{ZCL_CLUSTER_SS_IAS_ZONE,		MANUFACTURER_CODE_NONE, ZCL_IASZONE_ATTR_NUM,	iasZone_attrTbl,	zcl_iasZone_register,	sensorDevice_iasZoneCb},
#endif
};

const u8 SENSOR_DEVICE_CB_CLUSTER_NUM = (sizeof(g_sensorDeviceClusterList)/sizeof(g_sensorDeviceClusterList[0]));

#if (DEV_SERVICES & SERVICE_PLM)

const zcl_specClusterInfo_t g_sensorDeviceClusterList2[] =
{
//	{ZCL_CLUSTER_GEN_BASIC,			MANUFACTURER_CODE_NONE, ZCL_BASIC_ATTR_NUM, 	basic_attrTbl,  	zcl_basic_register,		sensorDevice_basicCb},
	{ZCL_CLUSTER_MS_RELATIVE_HUMIDITY,	MANUFACTURER_CODE_NONE, ZCL_RELATIVE_HUMIDITY_ATTR_NUM2, relative_humdity_attrTbl2,	zcl_relative_humidity_register, 	NULL}
};

const u8 SENSOR_DEVICE_CB_CLUSTER_NUM2 = (sizeof(g_sensorDeviceClusterList2)/sizeof(g_sensorDeviceClusterList2[0]));

#endif // DEV_SERVICES & SERVICE_PLM


#if NV_ENABLE
/**********************************************************************
 * FUNCTIONS NV
 */

#if USE_CHG_NAME
static const u8 modelId[] = ZCL_BASIC_MODEL_ID;
static const u8 manuName[] = ZCL_BASIC_MFG_NAME;

void read_dev_name(void) {
	if(NV_SUCC != nv_flashReadNew(1, NV_MODULE_APP, NV_ITEM_APP_DEV_NAME,
			ZCL_BASIC_MAX_LENGTH, g_zcl_basicAttrs.modelId)
			|| g_zcl_basicAttrs.modelId[0] == 0
			|| g_zcl_basicAttrs.modelId[0] >= ZCL_BASIC_MAX_LENGTH) {
		memcpy(g_zcl_basicAttrs.modelId, modelId, sizeof(modelId));
	}
	if(NV_SUCC != nv_flashReadNew(1, NV_MODULE_APP, NV_ITEM_APP_MAN_NAME,
			ZCL_BASIC_MAX_LENGTH, g_zcl_basicAttrs.manuName)
			|| g_zcl_basicAttrs.manuName[0] == 0
			|| g_zcl_basicAttrs.manuName[0] >= ZCL_BASIC_MAX_LENGTH) {
		memcpy(g_zcl_basicAttrs.manuName, manuName, sizeof(manuName));
	}
}


void save_dev_name(u16 attrID) {
	u8 buf[ZCL_BASIC_MAX_LENGTH];
	if(attrID == ZCL_ATTRID_BASIC_MODEL_ID) {
		if(g_zcl_basicAttrs.modelId[0] == 0 || g_zcl_basicAttrs.modelId[0] >= ZCL_BASIC_MAX_LENGTH)
			memcpy(g_zcl_basicAttrs.modelId, modelId, sizeof(modelId));
		else {
			if(NV_SUCC != nv_flashReadNew(1, NV_MODULE_APP, NV_ITEM_APP_DEV_NAME, ZCL_BASIC_MAX_LENGTH, buf)
				|| memcmp(g_zcl_basicAttrs.modelId, buf, g_zcl_basicAttrs.modelId[0] + 1)) {
				nv_flashWriteNew(1, NV_MODULE_APP, NV_ITEM_APP_DEV_NAME,
						ZCL_BASIC_MAX_LENGTH, g_zcl_basicAttrs.modelId);
			}
		}
	} else if (attrID == ZCL_ATTRID_BASIC_MFR_NAME) {
		if(g_zcl_basicAttrs.manuName[0] == 0 || g_zcl_basicAttrs.manuName[0] >= ZCL_BASIC_MAX_LENGTH)
			memcpy(g_zcl_basicAttrs.manuName, manuName, sizeof(manuName));
		else {
			if(NV_SUCC != nv_flashReadNew(1, NV_MODULE_APP, NV_ITEM_APP_MAN_NAME, ZCL_BASIC_MAX_LENGTH, buf)
				|| memcmp(g_zcl_basicAttrs.manuName, buf, g_zcl_basicAttrs.manuName[0] + 1)) {
				nv_flashWriteNew(1, NV_MODULE_APP, NV_ITEM_APP_DEV_NAME,
						ZCL_BASIC_MAX_LENGTH, g_zcl_basicAttrs.manuName);
			}
		}
	}
}

#endif // USE_CHG_NAME


#ifdef ZCL_ILLUMINANCE_LEVEL_SENSING
void zcl_illuminanceLevel_save(int init) {
	u16  TargetLevelzLx;
	if(nv_flashReadNew(1, NV_MODULE_APP,  NV_ITEM_APP_ILLUMI_LEVEL,
			sizeof(TargetLevelzLx), (u8*)&TargetLevelzLx) != NV_SUCC){
		TargetLevelzLx = DEF_MIN_LEVEL_ZLX;
	}
	if(init) {
		g_zcl_illuminanceAttrs.TargetLevelzLx = TargetLevelzLx;
		g_zcl_illuminanceAttrs.lxTargetLevel = pow10_fixed(g_zcl_illuminanceAttrs.TargetLevelzLx);
	} else {
		if(g_zcl_illuminanceAttrs.TargetLevelzLx != TargetLevelzLx) {
			nv_flashWriteNew(1, NV_MODULE_APP, NV_ITEM_APP_ILLUMI_LEVEL,
					sizeof(g_zcl_illuminanceAttrs.TargetLevelzLx), (u8*)&g_zcl_illuminanceAttrs.TargetLevelzLx);
	    	sws_puts("NV: TargetLevelzLx saved\n");
		}
	}
}

void zcl_illuminanceConfig_save(int init) {
	ilumi_cfg_t icfg;
	if(nv_flashReadNew(1, NV_MODULE_APP,  NV_ITEM_APP_ILLUMI_CFG,
			sizeof(icfg), (u8*)&icfg) != NV_SUCC){
		icfg.z  = ADC_LX_ZERO_DEF;
		icfg.k  = ADC_LX_COEF_DEF;
#if !ZCL_THERMOSTAT_UI_CFG
		icfg.measureInterval = READ_SENSOR_TIMER_SEC;
#endif
	}
#if (BOARD == BOARD_ZG204ZS) || (BOARD == BOARD_ZG204ZM_BED)
	if(icfg.z == 29400) {
		icfg.z = ADC_LX_ZERO_DEF;
	}
#endif
	if(init) {
		g_zcl_illuminanceAttrs.cfg.z = icfg.z;
		g_zcl_illuminanceAttrs.cfg.k = icfg.k;
#if !ZCL_THERMOSTAT_UI_CFG
		g_zcl_illuminanceAttrs.cfg.measureInterval = icfg.measureInterval;
#endif
	} else {
		if(memcmp(&g_zcl_illuminanceAttrs.cfg, &icfg, sizeof(icfg))) {
#if !ZCL_THERMOSTAT_UI_CFG
			if(g_zcl_illuminanceAttrs.cfg.measureInterval != icfg.measureInterval) {
				 test_set_measure_longpoll_interval(g_zcl_illuminanceAttrs.cfg.measureInterval);
			}
#endif
			if(memcmp(&g_zcl_illuminanceAttrs.cfg, &icfg, sizeof(icfg))) {
				nv_flashWriteNew(1, NV_MODULE_APP, NV_ITEM_APP_ILLUMI_CFG,
						sizeof(g_zcl_illuminanceAttrs.cfg), (u8*)&g_zcl_illuminanceAttrs.cfg);
		    	sws_puts("NV: illumiCfg saved\n");
			}
		}
	}
}
#endif // ZCL_ILLUMINANCE_LEVEL_SENSING

#ifdef ZCL_OCCUPANCY_SENSING
#if USE_BED_LOGIC
/* Build stamp (compile date and time of this file): settings saved by another build are not used,
 * so every newly flashed firmware starts with the defaults below (user request 2026-12-20) */
static u32 bed_fw_stamp(void) {
	const char *s = __DATE__ " " __TIME__;
	u32 h = 2166136261u;
	while(*s)
		h = (h ^ (u8)*s++) * 16777619u;
	return h;
}

/* Defaults of the PRESENCE mode where they differ from the bed ones */
static void mode_defaults(zcl_occupancy_save_t *s) {
	if(zcl_occupAttr.dev_mode != BED_MODE_PRESENCE)
		return;
	s->zone2_m_thres = PRES_ZONE2_M_THRES;
	s->zone2_s_thres = PRES_ZONE2_S_THRES;
	s->bed_leave = PRES_LEAVE_SEC;
	s->bed_confirm = PRES_CONFIRM;
	s->verify_min = PRES_VERIFY_MIN;
}

static void bed_model_set(u8 mode) {
	static const u8 id_bed[] = ZCL_BASIC_MODEL_ID;
	static const u8 id_presence[] = PRESENCE_MODEL_ID;
	if(mode == BED_MODE_PRESENCE)
		memcpy(g_zcl_basicAttrs.modelId, id_presence, sizeof(id_presence));
	else
		memcpy(g_zcl_basicAttrs.modelId, id_bed, sizeof(id_bed));
}

static void bed_mode_load(void) {
	u8 mode = BED_MODE_BED;
	if(nv_flashReadNew(1, NV_MODULE_APP, NV_ITEM_APP_BED_MODE, sizeof(mode), &mode) != NV_SUCC
		|| mode != BED_MODE_PRESENCE)
		mode = BED_MODE_BED;
	zcl_occupAttr.dev_mode = mode;
	bed_model_set(mode);
}

void bed_mode_store(u8 mode) {
	// settings first: after a power loss in between the old mode comes back with its defaults
	nv_flashSingleItemRemove(NV_MODULE_APP, NV_ITEM_APP_PIR_CFG, sizeof(zcl_occupancy_save_t));
	nv_flashWriteNew(1, NV_MODULE_APP, NV_ITEM_APP_BED_MODE, sizeof(mode), &mode);
	zcl_occupAttr.dev_mode = mode;
	bed_model_set(mode);
	zcl_occupanceConfig_save(1);	// no saved settings: defaults of the mode
}
#endif

void zcl_occupanceConfig_save(int init) {
	zcl_occupancy_save_t occupancy_save;
	u16 old_len = 0;
	u16 len = sizeof(occupancy_save);
	// Defaults for fields absent from shorter NV items saved by older builds
	occupancy_save.delay = DEF_OCCUPANCY_DELAY;
#if USE_SENSOR_XBR818 || USE_SENSOR_RC2417
	occupancy_save.thres = DEF_OCCUPANCY_THRES;
#endif
#if USE_SENSOR_RC2417
	occupancy_save.zone1_m_thres = DEF_RC2417_ZONE1_M_THRES;
	occupancy_save.zone1_s_thres = DEF_RC2417_ZONE1_S_THRES;
	occupancy_save.zone2_m_thres = DEF_RC2417_ZONE2_M_THRES;
	occupancy_save.zone2_s_thres = DEF_RC2417_ZONE2_S_THRES;
	occupancy_save.zone3_m_thres = DEF_RC2417_ZONE3_M_THRES;
	occupancy_save.zone3_s_thres = DEF_RC2417_ZONE3_S_THRES;
	occupancy_save.trith = DEF_RC2417_TRITH;
	occupancy_save.radar_en = DEF_RC2417_ENABLE;
#endif
#if USE_BLINK_LED
	occupancy_save.led_motion = DEF_MOTION_LED;
#endif
#if USE_BED_LOGIC
	occupancy_save.bed_heartbeat = DEF_BED_HEARTBEAT_MIN;
	occupancy_save.bed_settle = DEF_BED_SETTLE_SEC;
	occupancy_save.bed_sample = DEF_BED_SAMPLE_SEC;
	occupancy_save.bed_confirm = DEF_BED_CONFIRM;
	occupancy_save.bed_radar_only = DEF_BED_RADAR_ONLY;
	occupancy_save.radar_ftime = DEF_RADAR_FTIME;
	occupancy_save.radar_stime = DEF_RADAR_STIME;
	occupancy_save.radar_hold = DEF_BED_RADAR_HOLD_SEC;
	occupancy_save.radar_r1 = DEF_RADAR_R1;
	occupancy_save.radar_onth = DEF_RADAR_ONTH;
	occupancy_save.radar_reset = DEF_RADAR_RESET;
	occupancy_save.light_interval = DEF_LIGHT_INTERVAL;
	occupancy_save.light_on_occ = DEF_LIGHT_ON_OCC;
	occupancy_save.cal_status = occupancy_save.cal_empty = occupancy_save.cal_occ = 0;
	occupancy_save.radar_cfar = occupancy_save.radar_nmf = 0;
	occupancy_save.bed_leave = DEF_BED_LEAVE_SEC;
	occupancy_save.bed_rejoin = DEF_BED_REJOIN_MIN;
	occupancy_save.verify_min = DEF_VERIFY_MIN;
	occupancy_save.verify_th = DEF_VERIFY_TH_AUTO;
	occupancy_save.verify_hits = DEF_VERIFY_HITS;
	occupancy_save.fw_stamp = 0;
	mode_defaults(&occupancy_save);
#endif
	if(nv_flashSingleItemSizeGet(NV_MODULE_APP, NV_ITEM_APP_PIR_CFG, &old_len) == NV_SUCC) {
		if(old_len == sizeof(occupancy_save)
#if USE_BED_LOGIC
			|| old_len == __builtin_offsetof(zcl_occupancy_save_t, bed_leave)
			|| old_len == __builtin_offsetof(zcl_occupancy_save_t, radar_cfar)
			|| old_len == __builtin_offsetof(zcl_occupancy_save_t, cal_status)
			|| old_len == __builtin_offsetof(zcl_occupancy_save_t, light_interval)
			|| old_len == __builtin_offsetof(zcl_occupancy_save_t, radar_ftime)
			|| old_len == __builtin_offsetof(zcl_occupancy_save_t, bed_radar_only)
			|| old_len == __builtin_offsetof(zcl_occupancy_save_t, bed_heartbeat)
#endif
#if USE_BLINK_LED
			|| old_len == __builtin_offsetof(zcl_occupancy_save_t, led_motion)
#endif
#if USE_SENSOR_RC2417
			|| old_len == __builtin_offsetof(zcl_occupancy_save_t, radar_en)
#endif
		) {
			len = old_len;
		}
	} else {
		old_len = 0;
	}
	nv_sts_t ret = nv_flashReadNew(1, NV_MODULE_APP,  NV_ITEM_APP_PIR_CFG,
			len, (u8*)&occupancy_save);
#if USE_BED_LOGIC
	if(ret == NV_SUCC && occupancy_save.fw_stamp != bed_fw_stamp())
		ret = NV_ITEM_NOT_FOUND;	// saved by another firmware build (or an older layout): defaults
#endif
	if(ret != NV_SUCC) {
		occupancy_save.delay = DEF_OCCUPANCY_DELAY;
#if USE_SENSOR_XBR818 || USE_SENSOR_RC2417
		occupancy_save.thres = DEF_OCCUPANCY_THRES;
#endif
#if USE_SENSOR_RC2417
		occupancy_save.zone1_m_thres = DEF_RC2417_ZONE1_M_THRES;
		occupancy_save.zone1_s_thres = DEF_RC2417_ZONE1_S_THRES;
		occupancy_save.zone2_m_thres = DEF_RC2417_ZONE2_M_THRES;
		occupancy_save.zone2_s_thres = DEF_RC2417_ZONE2_S_THRES;
		occupancy_save.zone3_m_thres = DEF_RC2417_ZONE3_M_THRES;
		occupancy_save.zone3_s_thres = DEF_RC2417_ZONE3_S_THRES;
		occupancy_save.trith = DEF_RC2417_TRITH;
		occupancy_save.radar_en = DEF_RC2417_ENABLE;
#endif
#if USE_BLINK_LED
		occupancy_save.led_motion = DEF_MOTION_LED;
#endif
#if USE_BED_LOGIC
		occupancy_save.bed_heartbeat = DEF_BED_HEARTBEAT_MIN;
		occupancy_save.bed_settle = DEF_BED_SETTLE_SEC;
		occupancy_save.bed_sample = DEF_BED_SAMPLE_SEC;
		occupancy_save.bed_confirm = DEF_BED_CONFIRM;
		occupancy_save.bed_radar_only = DEF_BED_RADAR_ONLY;
		occupancy_save.radar_ftime = DEF_RADAR_FTIME;
		occupancy_save.radar_stime = DEF_RADAR_STIME;
		occupancy_save.radar_hold = DEF_BED_RADAR_HOLD_SEC;
		occupancy_save.radar_r1 = DEF_RADAR_R1;
		occupancy_save.radar_onth = DEF_RADAR_ONTH;
		occupancy_save.radar_reset = DEF_RADAR_RESET;
		occupancy_save.light_interval = DEF_LIGHT_INTERVAL;
		occupancy_save.light_on_occ = DEF_LIGHT_ON_OCC;
		occupancy_save.cal_status = occupancy_save.cal_empty = occupancy_save.cal_occ = 0;
		occupancy_save.radar_cfar = occupancy_save.radar_nmf = 0;
		occupancy_save.bed_leave = DEF_BED_LEAVE_SEC;
		occupancy_save.bed_rejoin = DEF_BED_REJOIN_MIN;
		occupancy_save.verify_min = DEF_VERIFY_MIN;
		occupancy_save.verify_th = DEF_VERIFY_TH_AUTO;
		occupancy_save.verify_hits = DEF_VERIFY_HITS;
		mode_defaults(&occupancy_save);
#endif
	}
	if(init) {
		zcl_occupAttr.delay = occupancy_save.delay;
#if USE_SENSOR_XBR818 || USE_SENSOR_RC2417
		zcl_occupAttr.thres = occupancy_save.thres;
#endif
#if USE_SENSOR_RC2417
		if(occupancy_save.zone1_m_thres > 99) occupancy_save.zone1_m_thres = DEF_RC2417_ZONE1_M_THRES;
		if(occupancy_save.zone1_s_thres > 99) occupancy_save.zone1_s_thres = DEF_RC2417_ZONE1_S_THRES;
		if(occupancy_save.zone2_m_thres > 99) occupancy_save.zone2_m_thres = DEF_RC2417_ZONE2_M_THRES;
		if(occupancy_save.zone2_s_thres > 99) occupancy_save.zone2_s_thres = DEF_RC2417_ZONE2_S_THRES;
		if(occupancy_save.zone3_m_thres > 99) occupancy_save.zone3_m_thres = DEF_RC2417_ZONE3_M_THRES;
		if(occupancy_save.zone3_s_thres > 99) occupancy_save.zone3_s_thres = DEF_RC2417_ZONE3_S_THRES;
		if(occupancy_save.trith == 0 || occupancy_save.trith > 10) occupancy_save.trith = DEF_RC2417_TRITH;

		zcl_occupAttr.zone1_m_thres = occupancy_save.zone1_m_thres;
		zcl_occupAttr.zone1_s_thres = occupancy_save.zone1_s_thres;
		zcl_occupAttr.zone2_m_thres = occupancy_save.zone2_m_thres;
		zcl_occupAttr.zone2_s_thres = occupancy_save.zone2_s_thres;
		zcl_occupAttr.zone3_m_thres = occupancy_save.zone3_m_thres;
		zcl_occupAttr.zone3_s_thres = occupancy_save.zone3_s_thres;
		zcl_occupAttr.trith = occupancy_save.trith;
		zcl_occupAttr.radar_en = occupancy_save.radar_en ? 1 : 0;
#endif
#if USE_BLINK_LED
		zcl_occupAttr.led_motion = occupancy_save.led_motion ? 1 : 0;
#endif
#if USE_BED_LOGIC
		zcl_occupAttr.bed_heartbeat = occupancy_save.bed_heartbeat;
		zcl_occupAttr.bed_settle = occupancy_save.bed_settle;
		zcl_occupAttr.bed_sample = occupancy_save.bed_sample;
		zcl_occupAttr.bed_confirm = occupancy_save.bed_confirm;
		zcl_occupAttr.bed_radar_only = occupancy_save.bed_radar_only ? 1 : 0;
		zcl_occupAttr.radar_ftime = occupancy_save.radar_ftime;
		zcl_occupAttr.radar_stime = occupancy_save.radar_stime;
		zcl_occupAttr.radar_hold = occupancy_save.radar_hold;
		zcl_occupAttr.radar_r1 = occupancy_save.radar_r1;
		zcl_occupAttr.radar_onth = occupancy_save.radar_onth;
		zcl_occupAttr.radar_reset = occupancy_save.radar_reset ? 1 : 0;
		zcl_occupAttr.light_interval = occupancy_save.light_interval;
		zcl_occupAttr.light_on_occ = occupancy_save.light_on_occ ? 1 : 0;
		zcl_occupAttr.cal_status = occupancy_save.cal_status;
		zcl_occupAttr.cal_empty = occupancy_save.cal_empty;
		zcl_occupAttr.cal_occ = occupancy_save.cal_occ;
		zcl_occupAttr.radar_cfar = occupancy_save.radar_cfar;
		zcl_occupAttr.radar_nmf = occupancy_save.radar_nmf;
		zcl_occupAttr.bed_leave = occupancy_save.bed_leave;
		zcl_occupAttr.bed_rejoin = occupancy_save.bed_rejoin;
		zcl_occupAttr.verify_min = occupancy_save.verify_min;
		zcl_occupAttr.verify_th = occupancy_save.verify_th;
		zcl_occupAttr.verify_hits = occupancy_save.verify_hits;
#endif
	} else {
#if USE_SENSOR_RC2417
		if(zcl_occupAttr.radar_en) zcl_occupAttr.radar_en = 1;
#endif
#if USE_BLINK_LED
		if(zcl_occupAttr.led_motion) zcl_occupAttr.led_motion = 1;
#endif
#if USE_BED_LOGIC
		if(zcl_occupAttr.bed_heartbeat == 0 || zcl_occupAttr.bed_heartbeat > 1440) zcl_occupAttr.bed_heartbeat = DEF_BED_HEARTBEAT_MIN;
		if(zcl_occupAttr.bed_settle > 30) zcl_occupAttr.bed_settle = 30;
		if(zcl_occupAttr.bed_sample == 0 || zcl_occupAttr.bed_sample > 60) zcl_occupAttr.bed_sample = DEF_BED_SAMPLE_SEC;
		if(zcl_occupAttr.bed_confirm > 5) zcl_occupAttr.bed_confirm = 5;
		if(zcl_occupAttr.bed_leave > 3600) zcl_occupAttr.bed_leave = 3600;
		if(zcl_occupAttr.bed_rejoin > 120) zcl_occupAttr.bed_rejoin = 120;
		if(zcl_occupAttr.verify_th > 99) zcl_occupAttr.verify_th = 99;
		if(zcl_occupAttr.verify_hits == 0) zcl_occupAttr.verify_hits = 1;
		if(zcl_occupAttr.verify_hits > 30) zcl_occupAttr.verify_hits = 30;
		int bed_changed = (occupancy_save.bed_heartbeat != zcl_occupAttr.bed_heartbeat
			|| occupancy_save.bed_settle != zcl_occupAttr.bed_settle
			|| occupancy_save.bed_sample != zcl_occupAttr.bed_sample
			|| occupancy_save.bed_confirm != zcl_occupAttr.bed_confirm
			|| occupancy_save.bed_radar_only != zcl_occupAttr.bed_radar_only
			|| occupancy_save.light_interval != zcl_occupAttr.light_interval
			|| occupancy_save.light_on_occ != zcl_occupAttr.light_on_occ
			|| occupancy_save.cal_status != zcl_occupAttr.cal_status
			|| occupancy_save.cal_empty != zcl_occupAttr.cal_empty
			|| occupancy_save.cal_occ != zcl_occupAttr.cal_occ
			|| occupancy_save.bed_leave != zcl_occupAttr.bed_leave
			|| occupancy_save.bed_rejoin != zcl_occupAttr.bed_rejoin
			|| occupancy_save.verify_min != zcl_occupAttr.verify_min
			|| occupancy_save.verify_th != zcl_occupAttr.verify_th
			|| occupancy_save.verify_hits != zcl_occupAttr.verify_hits);
		if(zcl_occupAttr.light_interval && zcl_occupAttr.light_interval < 5) zcl_occupAttr.light_interval = 5;
		if(zcl_occupAttr.light_on_occ) zcl_occupAttr.light_on_occ = 1;
		if(zcl_occupAttr.radar_reset) zcl_occupAttr.radar_reset = 1;
		int radar_changed = (occupancy_save.radar_ftime != zcl_occupAttr.radar_ftime
			|| occupancy_save.radar_stime != zcl_occupAttr.radar_stime
			|| occupancy_save.radar_hold != zcl_occupAttr.radar_hold
			|| occupancy_save.radar_r1 != zcl_occupAttr.radar_r1
			|| occupancy_save.radar_onth != zcl_occupAttr.radar_onth
			|| occupancy_save.radar_reset != zcl_occupAttr.radar_reset
			|| occupancy_save.radar_cfar != zcl_occupAttr.radar_cfar
			|| occupancy_save.radar_nmf != zcl_occupAttr.radar_nmf
			|| occupancy_save.zone1_m_thres != zcl_occupAttr.zone1_m_thres
			|| occupancy_save.trith != zcl_occupAttr.trith);
		if(radar_changed)
			rc2417_cfg_changed();	// radar reconfigured after 3 s
		bed_changed |= radar_changed;
		if(zcl_occupAttr.bed_debug) zcl_occupAttr.bed_debug = 1;
		if(zcl_occupAttr.bed_radar_only) zcl_occupAttr.bed_radar_only = 1;
		bed_cfg_changed();	// cheap: heartbeat period, debug bits
#endif
		int cfg_changed = (occupancy_save.delay != zcl_occupAttr.delay
#if USE_SENSOR_XBR818 || USE_SENSOR_RC2417
			|| occupancy_save.thres != zcl_occupAttr.thres
#endif
#if USE_SENSOR_RC2417
			|| occupancy_save.zone1_m_thres != zcl_occupAttr.zone1_m_thres
			|| occupancy_save.zone1_s_thres != zcl_occupAttr.zone1_s_thres
			|| occupancy_save.zone2_m_thres != zcl_occupAttr.zone2_m_thres
			|| occupancy_save.zone2_s_thres != zcl_occupAttr.zone2_s_thres
			|| occupancy_save.zone3_m_thres != zcl_occupAttr.zone3_m_thres
			|| occupancy_save.zone3_s_thres != zcl_occupAttr.zone3_s_thres
			|| occupancy_save.trith != zcl_occupAttr.trith
			|| occupancy_save.radar_en != zcl_occupAttr.radar_en
#endif
		);
		if(cfg_changed
#if USE_BED_LOGIC
			|| bed_changed
#endif
#if USE_BLINK_LED
			|| occupancy_save.led_motion != zcl_occupAttr.led_motion
#endif
		) {
			if(cfg_changed) {
#if USE_SENSOR_XBR818
				xbr818_set_cfg();
#elif USE_SENSOR_RC2417
				if(occupancy_save.radar_en != zcl_occupAttr.radar_en) {
					rc2417_set_enable(); // radar off, or on (and configured) at once if occupied
				} else if(occupancy_save.delay != zcl_occupAttr.delay
					|| occupancy_save.zone1_s_thres != zcl_occupAttr.zone1_s_thres
					|| occupancy_save.zone2_m_thres != zcl_occupAttr.zone2_m_thres
					|| occupancy_save.zone2_s_thres != zcl_occupAttr.zone2_s_thres
					|| occupancy_save.zone3_m_thres != zcl_occupAttr.zone3_m_thres
					|| occupancy_save.zone3_s_thres != zcl_occupAttr.zone3_s_thres) {
					/* only for values the radar gets (see cfg_build): it ignores commands while tracking, so a change
					 * power-cycles it (debounced) */
					rc2417_cfg_changed();
				}
#endif
			}
			occupancy_save.delay = zcl_occupAttr.delay;
#if USE_SENSOR_XBR818 || USE_SENSOR_RC2417
			occupancy_save.thres = zcl_occupAttr.thres;
#endif
#if USE_SENSOR_RC2417
			occupancy_save.zone1_m_thres = zcl_occupAttr.zone1_m_thres;
			occupancy_save.zone1_s_thres = zcl_occupAttr.zone1_s_thres;
			occupancy_save.zone2_m_thres = zcl_occupAttr.zone2_m_thres;
			occupancy_save.zone2_s_thres = zcl_occupAttr.zone2_s_thres;
			occupancy_save.zone3_m_thres = zcl_occupAttr.zone3_m_thres;
			occupancy_save.zone3_s_thres = zcl_occupAttr.zone3_s_thres;
			occupancy_save.trith = zcl_occupAttr.trith;
			occupancy_save.radar_en = zcl_occupAttr.radar_en;
#endif
#if USE_BLINK_LED
			occupancy_save.led_motion = zcl_occupAttr.led_motion;
#endif
#if USE_BED_LOGIC
			occupancy_save.bed_heartbeat = zcl_occupAttr.bed_heartbeat;
			occupancy_save.bed_settle = zcl_occupAttr.bed_settle;
			occupancy_save.bed_sample = zcl_occupAttr.bed_sample;
			occupancy_save.bed_confirm = zcl_occupAttr.bed_confirm;
			occupancy_save.bed_radar_only = zcl_occupAttr.bed_radar_only;
			occupancy_save.radar_ftime = zcl_occupAttr.radar_ftime;
			occupancy_save.radar_stime = zcl_occupAttr.radar_stime;
			occupancy_save.radar_hold = zcl_occupAttr.radar_hold;
			occupancy_save.radar_r1 = zcl_occupAttr.radar_r1;
			occupancy_save.radar_onth = zcl_occupAttr.radar_onth;
			occupancy_save.radar_reset = zcl_occupAttr.radar_reset;
			occupancy_save.light_interval = zcl_occupAttr.light_interval;
			occupancy_save.light_on_occ = zcl_occupAttr.light_on_occ;
			occupancy_save.cal_status = zcl_occupAttr.cal_status;
			occupancy_save.cal_empty = zcl_occupAttr.cal_empty;
			occupancy_save.cal_occ = zcl_occupAttr.cal_occ;
			occupancy_save.radar_cfar = zcl_occupAttr.radar_cfar;
			occupancy_save.radar_nmf = zcl_occupAttr.radar_nmf;
			occupancy_save.bed_leave = zcl_occupAttr.bed_leave;
			occupancy_save.bed_rejoin = zcl_occupAttr.bed_rejoin;
			occupancy_save.verify_min = zcl_occupAttr.verify_min;
			occupancy_save.verify_th = zcl_occupAttr.verify_th;
			occupancy_save.verify_hits = zcl_occupAttr.verify_hits;
			occupancy_save.fw_stamp = bed_fw_stamp();
#endif
			ret = nv_flashWriteNew(1, NV_MODULE_APP, NV_ITEM_APP_PIR_CFG,
					sizeof(occupancy_save), (u8*)&occupancy_save);
			if(ret == NV_SUCC && old_len && old_len != sizeof(occupancy_save))
				nv_flashSingleItemRemove(NV_MODULE_APP, NV_ITEM_APP_PIR_CFG, old_len);
			sws_puts("NV: OccupDelay saved\n");
		}
	}
}
#endif // ZCL_OCCUPANCY_SENSING

#ifdef ZCL_THERMOSTAT_UI_CFG
// cmp buf
zcl_thermostatUICfgAttr_t zcl_nv_thermostatUiCfg;
/*********************************************************************
 * @fn      zcl_thermostatConfig_save
 *
 * @brief
 *
 * @param   None
 *
 * @return
 */
nv_sts_t zcl_thermostatConfig_save(int init)
{
	nv_sts_t st = NV_SUCC;
	if(init) {
		if(nv_flashReadNew(1, NV_MODULE_APP,  NV_ITEM_APP_THERMOSTAT_UI_CFG,
				sizeof(zcl_nv_thermostatUiCfg), (u8*)&zcl_nv_thermostatUiCfg) != NV_SUCC){
			memcpy(&zcl_nv_thermostatUiCfg, &g_zcl_thermostatUICfgDefault,
					sizeof(zcl_nv_thermostatUiCfg));
		}
		memcpy(&g_zcl_thermostatUICfgAttrs, &zcl_nv_thermostatUiCfg,
				sizeof(g_zcl_thermostatUICfgAttrs));
#if USE_TRIGGER
		st = trigger_save(1);
#endif
	} else {
		if(memcmp(&zcl_nv_thermostatUiCfg, &g_zcl_thermostatUICfgAttrs,
				sizeof(g_zcl_thermostatUICfgAttrs))) {
#if USE_DISPLAY
			if(zcl_nv_thermostatUiCfg.display_off != g_zcl_thermostatUICfgAttrs.display_off) {
				init_lcd();
				update_lcd();
			}
#endif
			if(zcl_nv_thermostatUiCfg.measureInterval != g_zcl_thermostatUICfgAttrs.measureInterval) {
				test_set_measure_longpoll_interval(g_zcl_thermostatUICfgAttrs.measureInterval);
			}
			memcpy(&zcl_nv_thermostatUiCfg, &g_zcl_thermostatUICfgAttrs,
					sizeof(g_zcl_thermostatUICfgAttrs));
			st = nv_flashWriteNew(1, NV_MODULE_APP,  NV_ITEM_APP_THERMOSTAT_UI_CFG,
					sizeof(zcl_thermostatUICfgAttr_t), (u8*)&zcl_nv_thermostatUiCfg);
		}
#if USE_TRIGGER
		else
			st = trigger_save(0);
#endif
	}
	return st;
}

#endif // ZCL_THERMOSTAT_UI_CFG

#ifdef ZCL_DIHUMIDIFICATION_CONTROL

nv_sts_t zcl_dhumConfig_save(int init) {
	nv_sts_t st = NV_SUCC;
	if(init) {
		if(nv_flashReadNew(1, NV_MODULE_APP,  NV_ITEM_APP_DHUM_CFG,
				sizeof(zcl_dhumSaveCfg), (u8*)&zcl_dhumSaveCfg) != NV_SUCC){
			zcl_dhumCfgAttr.setpoint = DHUM_SetpointDef;
			zcl_dhumCfgAttr.hysteresis = DHUM_HysteresisDef;
			zcl_dhumCfgAttr.lockout = DHUM_LockoutNotAllowed;
		}
		zcl_dhumCfgAttr.setpoint = zcl_dhumSaveCfg.setpoint;
		zcl_dhumCfgAttr.hysteresis = zcl_dhumSaveCfg.hysteresis;
		zcl_dhumCfgAttr.lockout = zcl_dhumSaveCfg.lockout;
	} else {
		if(zcl_dhumSaveCfg.setpoint != zcl_dhumCfgAttr.setpoint
		|| zcl_dhumSaveCfg.hysteresis != zcl_dhumCfgAttr.hysteresis
		|| zcl_dhumSaveCfg.lockout != zcl_dhumCfgAttr.lockout) {
			zcl_dhumSaveCfg.setpoint = zcl_dhumCfgAttr.setpoint;
			zcl_dhumSaveCfg.hysteresis = zcl_dhumCfgAttr.hysteresis;
			zcl_dhumSaveCfg.lockout = zcl_dhumCfgAttr.lockout;
			st = nv_flashWriteNew(1, NV_MODULE_APP,  NV_ITEM_APP_DHUM_CFG,
					sizeof(zcl_dhumSaveCfg), (u8*)&zcl_dhumSaveCfg);
		}
	}
	return st;
}
#endif // ZCL_DIHUMIDIFICATION_CONTROL

#ifdef ZCL_ON_OFF
void zcl_onoffConfig_save(int init) {
	zcl_nv_onOff_t zcl_nv_onOff;
	if(nv_flashReadNew(1, NV_MODULE_APP,  NV_ITEM_APP_ONOFF_CFG, sizeof(zcl_nv_onOff), (u8 *)&zcl_nv_onOff) != NV_SUCC) {
		g_zcl_onOffAttrs.onOff = ZCL_ONOFF_STATUS_ON;
		g_zcl_onOffAttrs.startUpOnOff = ZCL_START_UP_ONOFF_SET_ONOFF_TO_ON;
	}
	if(init) {
		g_zcl_onOffAttrs.onOff = zcl_nv_onOff.onOff;
		g_zcl_onOffAttrs.startUpOnOff = zcl_nv_onOff.startUpOnOff;
	} else {
		if(g_zcl_onOffAttrs.onOff != zcl_nv_onOff.onOff
				|| g_zcl_onOffAttrs.startUpOnOff != zcl_nv_onOff.startUpOnOff) {
			zcl_nv_onOff.onOff = g_zcl_onOffAttrs.onOff;
			zcl_nv_onOff.startUpOnOff = g_zcl_onOffAttrs.startUpOnOff;
			nv_flashWriteNew(1, NV_MODULE_APP, NV_ITEM_APP_ONOFF_CFG, sizeof(zcl_nv_onOff), (u8 *)&zcl_nv_onOff);
	    	sws_puts("NV: OnOff saved\n");
		}
	}
}
#endif

/*********************************************************************
 * @fn      init_nv_app
 *
 * @brief
 *
 * @param   None
 *
 * @return
 */
void init_nv_app(void) {
	u32 ver = 0;
	if(nv_flashReadNew(1, NV_MODULE_APP, NV_ITEM_APP_DEV_VER, sizeof(ver), (u8 *)&ver) != NV_SUCC
		|| ver != USE_NV_APP) {
		nv_resetAll();
		nv_resetModule(NV_MODULE_APP);
		ver = USE_NV_APP;
		nv_flashWriteNew(1, NV_MODULE_APP, NV_ITEM_APP_DEV_VER, sizeof(ver), (u8 *)&ver);
		drv_pm_sleep(PM_SLEEP_MODE_DEEPSLEEP, PM_WAKEUP_SRC_TIMER, 1000);
	}
#ifdef ZCL_ILLUMINANCE_LEVEL_SENSING
	zcl_illuminanceLevel_save(1);
#endif
#if USE_SENSOR_LX
	zcl_illuminanceConfig_save(1);
#endif
#ifdef ZCL_OCCUPANCY_SENSING
#if USE_BED_LOGIC
	bed_mode_load();	// before the settings: their defaults depend on it
#endif
	zcl_occupanceConfig_save(1);
#endif
#ifdef ZCL_ON_OFF
#if !NOT_INPYT_ONOFF
	zcl_onoffConfig_save(1);
#endif
#endif
#ifdef ZCL_THERMOSTAT_UI_CFG
	zcl_thermostatConfig_save(1);
#endif
#ifdef ZCL_DIHUMIDIFICATION_CONTROL
	zcl_dhumConfig_save(1);
#endif
#ifdef ZCL_THERMOSTAT_UI_CFG
	nv_flashWriteNew(1, NV_MODULE_APP,  NV_ITEM_APP_THERMOSTAT_UI_CFG, sizeof(zcl_nv_thermostatUiCfg), (u8*)&zcl_nv_thermostatUiCfg);
#endif
#if	USE_DISPLAY
	if(!g_zcl_thermostatUICfgAttrs.display_off) {
		show_reset_screen();
	}
#endif // USE_DISPLAY
	// set measureInterval
#if ZCL_THERMOSTAT_UI_CFG
	test_set_measure_longpoll_interval((u32)g_zcl_thermostatUICfgAttrs.measureInterval);
#elif defined(ZCL_ILLUMINANCE_LEVEL_SENSING)
	test_set_measure_longpoll_interval((u32)g_zcl_illuminanceAttrs.cfg.measureInterval);
#else
	test_set_measure_longpoll_interval(g_zcl_pollCtrlAttrs.longPollInterval >> 2);
#endif
#if USE_CHG_NAME
	read_dev_name();
#endif
}

#endif // #if NV_ENABLE


