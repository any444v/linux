// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2019 The Linux Foundation. All rights reserved.
 * Copyright (c) 2023, Linaro Ltd.
 * Author: Casey Connolly <casey.connolly@linaro.org>
 *
 * This driver is for the switch-mode battery charger and boost
 * hardware found in pmi8998 and related PMICs.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/types.h>
#include <linux/usb/role.h>
#include <linux/workqueue.h>

/* clang-format off */
#define BATTERY_CHARGER_STATUS_1			0x06
#define BVR_INITIAL_RAMP_BIT				BIT(7)
#define CC_SOFT_TERMINATE_BIT				BIT(6)
#define STEP_CHARGING_STATUS_SHIFT			3
#define STEP_CHARGING_STATUS_MASK			GENMASK(5, 3)
#define BATTERY_CHARGER_STATUS_MASK			GENMASK(2, 0)

#define BATTERY_CHARGER_STATUS_2			0x07
#define INPUT_CURRENT_LIMITED_BIT			BIT(7)
#define CHARGER_ERROR_STATUS_SFT_EXPIRE_BIT		BIT(6)
#define CHARGER_ERROR_STATUS_BAT_OV_BIT			BIT(5)
#define CHARGER_ERROR_STATUS_BAT_TERM_MISSING_BIT	BIT(4)
#define BAT_TEMP_STATUS_MASK				GENMASK(3, 0)
#define BAT_TEMP_STATUS_SOFT_LIMIT_MASK			GENMASK(3, 2)
#define BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT		BIT(3)
#define BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT		BIT(2)
#define BAT_TEMP_STATUS_TOO_HOT_BIT			BIT(1)
#define BAT_TEMP_STATUS_TOO_COLD_BIT			BIT(0)

#define BATTERY_CHARGER_STATUS_4			0x0A
#define CHARGE_CURRENT_POST_JEITA_MASK			GENMASK(7, 0)

#define BATTERY_CHARGER_STATUS_7			0x0D
#define ENABLE_TRICKLE_BIT				BIT(7)
#define ENABLE_PRE_CHARGING_BIT				BIT(6)
#define ENABLE_FAST_CHARGING_BIT			BIT(5)
#define ENABLE_FULLON_MODE_BIT				BIT(4)
#define TOO_COLD_ADC_BIT				BIT(3)
#define TOO_HOT_ADC_BIT					BIT(2)
#define HOT_SL_ADC_BIT					BIT(1)
#define COLD_SL_ADC_BIT					BIT(0)

#define CHARGING_ENABLE_CMD				0x42
#define CHARGING_ENABLE_CMD_BIT				BIT(0)

#define CHGR_CFG2					0x51
#define CHG_EN_SRC_BIT					BIT(7)
#define CHG_EN_POLARITY_BIT				BIT(6)
#define PRETOFAST_TRANSITION_CFG_BIT			BIT(5)
#define BAT_OV_ECC_BIT					BIT(4)
#define I_TERM_BIT					BIT(3)
#define AUTO_RECHG_BIT					BIT(2)
#define EN_ANALOG_DROP_IN_VBATT_BIT			BIT(1)
#define CHARGER_INHIBIT_BIT				BIT(0)

#define PRE_CHARGE_CURRENT_CFG				0x60
#define PRE_CHARGE_CURRENT_SETTING_MASK			GENMASK(5, 0)

#define FAST_CHARGE_CURRENT_CFG				0x61
#define FAST_CHARGE_CURRENT_SETTING_MASK		GENMASK(7, 0)

#define FLOAT_VOLTAGE_CFG				0x70
#define FLOAT_VOLTAGE_SETTING_MASK			GENMASK(7, 0)

#define FG_UPDATE_CFG_2_SEL				0x7D
#define SOC_LT_OTG_THRESH_SEL_BIT			BIT(3)
#define SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(2)
#define VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT		BIT(1)
#define IBT_LT_CHG_TERM_THRESH_SEL_BIT			BIT(0)

#define JEITA_EN_CFG					0x90
#define JEITA_EN_HARDLIMIT_BIT				BIT(4)
#define JEITA_EN_HOT_SL_FCV_BIT				BIT(3)
#define JEITA_EN_COLD_SL_FCV_BIT			BIT(2)
#define JEITA_EN_HOT_SL_CCC_BIT				BIT(1)
#define JEITA_EN_COLD_SL_CCC_BIT			BIT(0)

#define INT_RT_STS					0x310
#define TYPE_C_CHANGE_RT_STS_BIT			BIT(7)
#define USBIN_ICL_CHANGE_RT_STS_BIT			BIT(6)
#define USBIN_SOURCE_CHANGE_RT_STS_BIT			BIT(5)
#define USBIN_PLUGIN_RT_STS_BIT				BIT(4)
#define USBIN_OV_RT_STS_BIT				BIT(3)
#define USBIN_UV_RT_STS_BIT				BIT(2)
#define USBIN_LT_3P6V_RT_STS_BIT			BIT(1)
#define USBIN_COLLAPSE_RT_STS_BIT			BIT(0)

#define RID_CC_CONTROL_7_0				0x108
#define EN_MICRO_USB_MODE_BIT				BIT(5)

#define OTG_STATUS					0x109
#define BOOST_SOFTSTART_DONE_BIT			BIT(3)

#define CMD_OTG						0x140
#define OTG_EN_BIT					BIT(0)

#define OTG_CURRENT_LIMIT_CFG				0x152
#define OTG_CURRENT_LIMIT_MASK				GENMASK(2, 0)

#define OTG_CFG						0x153
#define OTG_RESERVED_MASK				GENMASK(7, 6)
#define DIS_OTG_ON_TLIM_BIT				BIT(5)
#define QUICKSTART_OTG_FASTROLESWAP_BIT			BIT(4)
#define INCREASE_DFP_TIME_BIT				BIT(3)
#define ENABLE_OTG_IN_DEBUG_MODE_BIT			BIT(2)
#define OTG_EN_SRC_CFG_BIT				BIT(1)
#define CONCURRENT_MODE_CFG_BIT				BIT(0)

#define OTG_ENG_OTG_CFG					0x1C0
#define ENG_BUCKBOOST_HALT1_8_MODE_BIT			BIT(0)

#define APSD_STATUS					0x307
#define APSD_STATUS_7_BIT				BIT(7)
#define HVDCP_CHECK_TIMEOUT_BIT				BIT(6)
#define SLOW_PLUGIN_TIMEOUT_BIT				BIT(5)
#define ENUMERATION_DONE_BIT				BIT(4)
#define VADP_CHANGE_DONE_AFTER_AUTH_BIT			BIT(3)
#define QC_AUTH_DONE_STATUS_BIT				BIT(2)
#define QC_CHARGER_BIT					BIT(1)
#define APSD_DTC_STATUS_DONE_BIT			BIT(0)

#define APSD_RESULT_STATUS				0x308
#define ICL_OVERRIDE_LATCH_BIT				BIT(7)
#define APSD_RESULT_STATUS_MASK				GENMASK(6, 0)
#define QC_3P0_BIT					BIT(6)
#define QC_2P0_BIT					BIT(5)
#define FLOAT_CHARGER_BIT				BIT(4)
#define DCP_CHARGER_BIT					BIT(3)
#define CDP_CHARGER_BIT					BIT(2)
#define OCP_CHARGER_BIT					BIT(1)
#define SDP_CHARGER_BIT					BIT(0)

#define USBIN_CMD_IL					0x340
#define USBIN_SUSPEND_BIT				BIT(0)

#define TYPE_C_STATUS_1					0x30B
#define UFP_TYPEC_MASK					GENMASK(7, 5)
#define UFP_TYPEC_RDSTD_BIT				BIT(7)
#define UFP_TYPEC_RD1P5_BIT				BIT(6)
#define UFP_TYPEC_RD3P0_BIT				BIT(5)
#define UFP_TYPEC_FMB_255K_BIT				BIT(4)
#define UFP_TYPEC_FMB_301K_BIT				BIT(3)
#define UFP_TYPEC_FMB_523K_BIT				BIT(2)
#define UFP_TYPEC_FMB_619K_BIT				BIT(1)
#define UFP_TYPEC_OPEN_OPEN_BIT				BIT(0)

#define TYPE_C_STATUS_2					0x30C
#define DFP_RA_OPEN_BIT					BIT(7)
#define TIMER_STAGE_BIT					BIT(6)
#define EXIT_UFP_MODE_BIT				BIT(5)
#define EXIT_DFP_MODE_BIT				BIT(4)
#define DFP_TYPEC_MASK					GENMASK(3, 0)
#define DFP_RD_OPEN_BIT					BIT(3)
#define DFP_RD_RA_VCONN_BIT				BIT(2)
#define DFP_RD_RD_BIT					BIT(1)
#define DFP_RA_RA_BIT					BIT(0)

#define TYPE_C_STATUS_3					0x30D
#define ENABLE_BANDGAP_BIT				BIT(7)
#define U_USB_GND_NOVBUS_BIT				BIT(6)
#define U_USB_FLOAT_NOVBUS_BIT				BIT(5)
#define U_USB_GND_BIT					BIT(4)
#define U_USB_FMB1_BIT					BIT(3)
#define U_USB_FLOAT1_BIT				BIT(2)
#define U_USB_FMB2_BIT					BIT(1)
#define U_USB_FLOAT2_BIT				BIT(0)

#define TYPE_C_STATUS_4					0x30E
#define UFP_DFP_MODE_STATUS_BIT				BIT(7)
#define TYPEC_VBUS_STATUS_BIT				BIT(6)
#define TYPEC_VBUS_ERROR_STATUS_BIT			BIT(5)
#define TYPEC_DEBOUNCE_DONE_STATUS_BIT			BIT(4)
#define TYPEC_UFP_AUDIO_ADAPT_STATUS_BIT		BIT(3)
#define TYPEC_VCONN_OVERCURR_STATUS_BIT			BIT(2)
#define CC_ORIENTATION_BIT				BIT(1)
#define CC_ATTACHED_BIT					BIT(0)

#define TYPE_C_STATUS_5					0x30F
#define TRY_SOURCE_FAILED_BIT				BIT(6)
#define TRY_SINK_FAILED_BIT				BIT(5)
#define TIMER_STAGE_2_BIT				BIT(4)
#define TYPEC_LEGACY_CABLE_STATUS_BIT			BIT(3)
#define TYPEC_NONCOMP_LEGACY_CABLE_STATUS_BIT		BIT(2)
#define TYPEC_TRYSOURCE_DETECT_STATUS_BIT		BIT(1)
#define TYPEC_TRYSINK_DETECT_STATUS_BIT			BIT(0)

#define CMD_APSD					0x341
#define ICL_OVERRIDE_BIT				BIT(1)
#define APSD_RERUN_BIT					BIT(0)

#define TYPE_C_CFG					0x358
#define APSD_START_ON_CC_BIT				BIT(7)
#define WAIT_FOR_APSD_BIT				BIT(6)
#define FACTORY_MODE_DETECTION_EN_BIT			BIT(5)
#define FACTORY_MODE_ICL_3A_4A_BIT			BIT(4)
#define FACTORY_MODE_DIS_CHGING_CFG_BIT			BIT(3)
#define SUSPEND_NON_COMPLIANT_CFG_BIT			BIT(2)
#define VCONN_OC_CFG_BIT				BIT(1)
#define TYPE_C_OR_U_USB_BIT				BIT(0)

#define TYPE_C_CFG_2					0x359
#define TYPE_C_DFP_CURRSRC_MODE_BIT			BIT(7)
#define DFP_CC_1P4V_OR_1P6V_BIT				BIT(6)
#define VCONN_SOFTSTART_CFG_MASK			GENMASK(5, 4)
#define EN_TRY_SOURCE_MODE_BIT				BIT(3)
#define USB_FACTORY_MODE_ENABLE_BIT			BIT(2)
#define TYPE_C_UFP_MODE_BIT				BIT(1)
#define EN_80UA_180UA_CUR_SOURCE_BIT			BIT(0)

#define TYPE_C_CFG_3					0x35A
#define TVBUS_DEBOUNCE_BIT				BIT(7)
#define TYPEC_LEGACY_CABLE_INT_EN_BIT			BIT(6)
#define TYPEC_NONCOMPLIANT_LEGACY_CABLE_INT_EN_B	BIT(5)
#define TYPEC_TRYSOURCE_DETECT_INT_EN_BIT		BIT(4)
#define TYPEC_TRYSINK_DETECT_INT_EN_BIT			BIT(3)
#define EN_TRYSINK_MODE_BIT				BIT(2)
#define EN_LEGACY_CABLE_DETECTION_BIT			BIT(1)
#define ALLOW_PD_DRING_UFP_TCCDB_BIT			BIT(0)

#define HVDCP_PULSE_COUNT_MAX				0x35B
#define PULSE_COUNT_QC2P0_12V				BIT(7)
#define PULSE_COUNT_QC2P0_9V				BIT(6)
#define PULSE_COUNT_QC3P0_MASK				GENMASK(5, 0)

#define USBIN_ADAPTER_ALLOW_CFG				0x360
#define USBIN_ADAPTER_ALLOW_MASK			GENMASK(3, 0)
#define USBIN_ADAPTER_ALLOW_5V_TO_9V			8

#define USBIN_OPTIONS_1_CFG				0x362
#define CABLE_R_SEL_BIT					BIT(7)
#define HVDCP_AUTH_ALG_EN_CFG_BIT			BIT(6)
#define HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT		BIT(5)
#define INPUT_PRIORITY_BIT				BIT(4)
#define AUTO_SRC_DETECT_BIT				BIT(3)
#define HVDCP_EN_BIT					BIT(2)
#define VADP_INCREMENT_VOLTAGE_LIMIT_BIT		BIT(1)
#define VADP_TAPER_TIMER_EN_BIT				BIT(0)

#define USBIN_OPTIONS_2_CFG				0x363
#define WIPWR_RST_EUD_CFG_BIT				BIT(7)
#define SWITCHER_START_CFG_BIT				BIT(6)
#define DCD_TIMEOUT_SEL_BIT				BIT(5)
#define OCD_CURRENT_SEL_BIT				BIT(4)
#define SLOW_PLUGIN_TIMER_EN_CFG_BIT			BIT(3)
#define FLOAT_OPTIONS_MASK				GENMASK(2, 0)
#define FLOAT_DIS_CHGING_CFG_BIT			BIT(2)
#define SUSPEND_FLOAT_CFG_BIT				BIT(1)
#define FORCE_FLOAT_SDP_CFG_BIT				BIT(0)

#define TAPER_TIMER_SEL_CFG				0x364
#define TYPEC_SPARE_CFG_BIT				BIT(7)
#define TYPEC_DRP_DFP_TIME_CFG_BIT			BIT(5)
#define TAPER_TIMER_SEL_MASK				GENMASK(1, 0)

#define USBIN_LOAD_CFG					0x365
#define USBIN_OV_CH_LOAD_OPTION_BIT			BIT(7)
#define ICL_OVERRIDE_AFTER_APSD_BIT			BIT(4)

#define USBIN_ICL_OPTIONS				0x366
#define CFG_USB3P0_SEL_BIT				BIT(2)
#define USB51_MODE_BIT					BIT(1)
#define USBIN_MODE_CHG_BIT				BIT(0)

#define TYPE_C_INTRPT_ENB_SOFTWARE_CTRL			0x368
#define EXIT_SNK_BASED_ON_CC_BIT			BIT(7)
#define VCONN_EN_ORIENTATION_BIT			BIT(6)
#define TYPEC_VCONN_OVERCURR_INT_EN_BIT			BIT(5)
#define VCONN_EN_SRC_BIT				BIT(4)
#define VCONN_EN_VALUE_BIT				BIT(3)
#define TYPEC_POWER_ROLE_CMD_MASK			GENMASK(2, 0)
#define UFP_EN_CMD_BIT					BIT(2)
#define DFP_EN_CMD_BIT					BIT(1)
#define TYPEC_DISABLE_CMD_BIT				BIT(0)

#define USBIN_CURRENT_LIMIT_CFG				0x370
#define USBIN_CURRENT_LIMIT_MASK			GENMASK(7, 0)

#define USBIN_AICL_OPTIONS_CFG				0x380
#define SUSPEND_ON_COLLAPSE_USBIN_BIT			BIT(7)
#define USBIN_AICL_HDC_EN_BIT				BIT(6)
#define USBIN_AICL_START_AT_MAX_BIT			BIT(5)
#define USBIN_AICL_RERUN_EN_BIT				BIT(4)
#define USBIN_AICL_ADC_EN_BIT				BIT(3)
#define USBIN_AICL_EN_BIT				BIT(2)
#define USBIN_HV_COLLAPSE_RESPONSE_BIT			BIT(1)
#define USBIN_LV_COLLAPSE_RESPONSE_BIT			BIT(0)

#define USBIN_5V_AICL_THRESHOLD_CFG			0x381
#define USBIN_5V_AICL_THRESHOLD_CFG_MASK		GENMASK(2, 0)

#define USBIN_CONT_AICL_THRESHOLD_CFG			0x384
#define USBIN_CONT_AICL_THRESHOLD_CFG_MASK		GENMASK(5, 0)

#define DC_ENG_SSUPPLY_CFG2				0x4C1
#define ENG_SSUPPLY_IVREF_OTG_SS_MASK			GENMASK(2, 0)
#define OTG_SS_SLOW					0x3

#define DCIN_AICL_REF_SEL_CFG				0x481
#define DCIN_CONT_AICL_THRESHOLD_CFG_MASK		GENMASK(5, 0)

#define WI_PWR_OPTIONS					0x495
#define CHG_OK_BIT					BIT(7)
#define WIPWR_UVLO_IRQ_OPT_BIT				BIT(6)
#define BUCK_HOLDOFF_ENABLE_BIT				BIT(5)
#define CHG_OK_HW_SW_SELECT_BIT				BIT(4)
#define WIPWR_RST_ENABLE_BIT				BIT(3)
#define DCIN_WIPWR_IRQ_SELECT_BIT			BIT(2)
#define AICL_SWITCH_ENABLE_BIT				BIT(1)
#define ZIN_ICL_ENABLE_BIT				BIT(0)

#define ICL_STATUS					0x607
#define INPUT_CURRENT_LIMIT_MASK			GENMASK(7, 0)

#define POWER_PATH_STATUS				0x60B
#define P_PATH_INPUT_SS_DONE_BIT			BIT(7)
#define P_PATH_USBIN_SUSPEND_STS_BIT			BIT(6)
#define P_PATH_DCIN_SUSPEND_STS_BIT			BIT(5)
#define P_PATH_USE_USBIN_BIT				BIT(4)
#define P_PATH_USE_DCIN_BIT				BIT(3)
#define P_PATH_POWER_PATH_MASK				GENMASK(2, 1)
#define P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT		BIT(0)

#define BARK_BITE_WDOG_PET				0x643
#define BARK_BITE_WDOG_PET_BIT				BIT(0)

#define WD_CFG						0x651
#define WATCHDOG_TRIGGER_AFP_EN_BIT			BIT(7)
#define BARK_WDOG_INT_EN_BIT				BIT(6)
#define BITE_WDOG_INT_EN_BIT				BIT(5)
#define SFT_AFTER_WDOG_IRQ_MASK				GENMASK(4, 3)
#define WDOG_IRQ_SFT_BIT				BIT(2)
#define WDOG_TIMER_EN_ON_PLUGIN_BIT			BIT(1)
#define WDOG_TIMER_EN_BIT				BIT(0)

#define SNARL_BARK_BITE_WD_CFG				0x653
#define BITE_WDOG_DISABLE_CHARGING_CFG_BIT		BIT(7)
#define SNARL_WDOG_TIMEOUT_MASK				GENMASK(6, 4)
#define BARK_WDOG_TIMEOUT_MASK				GENMASK(3, 2)
#define BITE_WDOG_TIMEOUT_MASK				GENMASK(1, 0)

#define AICL_RERUN_TIME_CFG				0x661
#define AICL_RERUN_TIME_MASK				GENMASK(1, 0)

#define STAT_CFG					0x690
#define STAT_SW_OVERRIDE_VALUE_BIT			BIT(7)
#define STAT_SW_OVERRIDE_CFG_BIT			BIT(6)
#define STAT_PARALLEL_OFF_DG_CFG_MASK			GENMASK(5, 4)
#define STAT_POLARITY_CFG_BIT				BIT(3)
#define STAT_PARALLEL_CFG_BIT				BIT(2)
#define STAT_FUNCTION_CFG_BIT				BIT(1)
#define STAT_IRQ_PULSING_EN_BIT				BIT(0)

#define SDP_CURRENT_UA					500000
#define CDP_CURRENT_UA					1500000
#define DCP_CURRENT_UA					1500000
#define CURRENT_MAX_UA					DCP_CURRENT_UA
/* Fast charge current without a constant-charge-current-max-microamp */
#define FCC_DEFAULT_UA					1950000
/*
 * QC 3.0 steps of 200 mV above 5 V: 15 give 8 V, the limit of the vendor
 * driver for the micro-USB SDM636 phones (whyred, tulip)
 */
#define HVDCP3_MAX_PULSES				15

/* pmi8998 registers represent current in increments of 1/40th of an amp */
#define CURRENT_SCALE_FACTOR				25000
#define SMB2_FLOAT_VOLTAGE_MIN_UV			3487500
#define SMB2_FLOAT_VOLTAGE_MAX_UV			4920000
#define SMB2_FLOAT_VOLTAGE_STEP_UV			7500

/* OTG boost current limit: 250 mA to 2 A in 250 mA steps */
#define OTG_CURRENT_LIMIT_MIN_UA			250000
#define OTG_CURRENT_LIMIT_STEP_UA			250000
#define OTG_CURRENT_LIMIT_UA				1500000
#define OTG_SOFTSTART_POLLS				15
/* ID pin debounce, the vendor driver's default "otg-deglitch-time-ms" */
#define OTG_DEGLITCH_MS					50

/* QC 2.0 through the USB PHY, see smb_qc_start() */
#define QC_APSD_POLL_MS					100
#define QC_APSD_POLLS					40
/* An adapter goes into QC mode after 1.25 s of D+ at 0.6 V, D- low */
#define QC_ENTER_MS					2000
#define QC_9V_POLL_MS					100
#define QC_9V_POLLS					30
#define QC_9V_MIN_UV					7000000
/* APSD rerun and the work after it, as for the plug-in interrupt */
#define APSD_RERUN_MS					1500
/* Status work runs, 1 s apart, before APSD is run again */
#define APSD_WAITS					5
/* clang-format on */

/* QC 2.0 through the USB PHY, see smb_qc_start() */
enum smb_qc_state {
	SMB_QC_IDLE,
	SMB_QC_DETECT,		/* pulldowns on, APSD rerun: waiting for DCP */
	SMB_QC_ENTER,		/* DCP: the adapter goes into QC mode */
	SMB_QC_REQUEST,		/* 9 V requested */
	SMB_QC_9V,		/* the adapter is at 9 V */
	SMB_QC_FAILED,		/* nothing more until the next plug-in */
};

enum charger_status {
	TRICKLE_CHARGE = 0,
	PRE_CHARGE,
	FAST_CHARGE,
	FULLON_CHARGE,
	TAPER_CHARGE,
	TERMINATE_CHARGE,
	INHIBIT_CHARGE,
	DISABLE_CHARGE,
};

struct smb_init_register {
	u16 addr;
	u8 mask;
	u8 val;
};

/**
 * struct smb_chip - smb chip structure
 * @dev:		Device reference for power_supply
 * @name:		The platform device name
 * @base:		Base address for smb registers
 * @regmap:		Register map
 * @batt_info:		Battery data from DT
 * @initial_charge_enable: Charging enable state before hardware setup
 * @status_change_work: Worker to handle plug/unplug events
 * @cable_irq:		USB plugin IRQ
 * @wakeup_enabled:	If the cable IRQ will cause a wakeup
 * @usb_in_i_chan:	USB_IN current measurement channel
 * @usb_in_v_chan:	USB_IN voltage measurement channel
 * @chg_psy:		Charger power supply instance
 * @role_sw:		USB role switch of the micro-USB connector, or NULL
 * @otg_work:		Worker that follows the micro-USB ID pin
 * @otg_lock:		Protects @otg_active and @usbin_suspend_req
 * @otg_active:		The OTG boost drives VBUS and the port is a host
 * @usbin_suspend_req:	USB input suspend state requested through the power
 *			supply class, applied once the OTG boost is off
 * @usb_role:		Role last set on @role_sw
 * @usb_role_done:	The driver is going away: leave the role alone
 * @dcp_icl_ua:		Input current limit on a dedicated charger (DCP, QC)
 * @fcc_lock:		Protects @charge_type and the fast charge current setting
 * @fcc_ua:		Fast charge current of the Fast charge type, 0 until set
 * @charge_type:	POWER_SUPPLY_CHARGE_TYPE_FAST or _STANDARD
 * @hvdcp_rerun:	QC detection was enabled at probe: run the detection
 *			again for a dedicated charger already plugged in
 * @usb_phy:		USB 2.0 PHY of the connector, for QC 2.0 on ports that
 *			bias the data lines, or NULL
 * @usb_phy_on:		@usb_phy initialized by the driver, see smb_qc_phy()
 * @qc_work:		Steps of the QC 2.0 handshake through @usb_phy
 * @qc_lock:		Protects the QC fields below and HVDCP_EN
 * @qc_state:		Step of the QC 2.0 handshake through @usb_phy
 * @qc_polls:		APSD or VBUS polls left in SMB_QC_DETECT or SMB_QC_REQUEST
 * @qc_done:		The driver is going away: start nothing
 * @hvdcp_off:		HVDCP_EN cleared by the driver, see smb_qc_check()
 * @apsd_fresh:		APSD ran again on free data lines since the last plug
 *			event
 * @apsd_waits:		Status work runs that found APSD not done
 */
struct smb_chip {
	struct device *dev;
	const char *name;
	unsigned int base;
	struct regmap *regmap;
	struct power_supply_battery_info *batt_info;
	u8 initial_charge_enable;

	struct delayed_work status_change_work;
	int cable_irq;
	bool wakeup_enabled;

	struct iio_channel *usb_in_i_chan;
	struct iio_channel *usb_in_v_chan;

	struct power_supply *chg_psy;

	struct usb_role_switch *role_sw;
	struct delayed_work otg_work;
	struct mutex otg_lock;
	bool otg_active;
	bool usbin_suspend_req;
	enum usb_role usb_role;
	bool usb_role_done;

	u32 dcp_icl_ua;
	struct mutex fcc_lock;
	int fcc_ua;
	int charge_type;
	bool hvdcp_rerun;

	struct phy *usb_phy;
	bool usb_phy_on;
	struct delayed_work qc_work;
	struct mutex qc_lock;
	enum smb_qc_state qc_state;
	unsigned int qc_polls;
	bool qc_done;
	bool hvdcp_off;
	bool apsd_fresh;
	unsigned int apsd_waits;
};

static enum power_supply_property smb_properties[] = {
	POWER_SUPPLY_PROP_MANUFACTURER,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_TYPES,
};

static int smb_get_prop_usb_online(struct smb_chip *chip, int *val)
{
	unsigned int stat;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + POWER_PATH_STATUS, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read power path status: %d\n", rc);
		return rc;
	}

	*val = (stat & P_PATH_USE_USBIN_BIT) &&
	       (stat & P_PATH_VALID_INPUT_POWER_SOURCE_STS_BIT);
	return 0;
}

static int smb_write_usbin_suspend(struct smb_chip *chip, bool suspend)
{
	return regmap_update_bits(chip->regmap, chip->base + USBIN_CMD_IL,
				  USBIN_SUSPEND_BIT,
				  suspend ? USBIN_SUSPEND_BIT : 0);
}

/*
 * The USB input stays suspended while the OTG boost drives VBUS, so that the
 * charger does not take its own output as input. A suspend state requested
 * meanwhile is kept and applied when the boost turns off.
 */
static int smb_set_usbin_suspend(struct smb_chip *chip, bool suspend)
{
	int rc = 0;

	mutex_lock(&chip->otg_lock);
	chip->usbin_suspend_req = suspend;
	if (!chip->otg_active)
		rc = smb_write_usbin_suspend(chip, suspend);
	mutex_unlock(&chip->otg_lock);

	return rc;
}

static int smb_get_usbin_suspend(struct smb_chip *chip, bool *suspend)
{
	unsigned int val;
	int rc = 0;

	mutex_lock(&chip->otg_lock);
	if (chip->otg_active) {
		*suspend = chip->usbin_suspend_req;
	} else {
		rc = regmap_read(chip->regmap, chip->base + USBIN_CMD_IL, &val);
		*suspend = !rc && (val & USBIN_SUSPEND_BIT);
	}
	mutex_unlock(&chip->otg_lock);

	return rc;
}

static int smb_get_prop_charge_behaviour(struct smb_chip *chip, int *val)
{
	unsigned int chg_en;
	bool usb_susp;
	int rc;

	rc = smb_get_usbin_suspend(chip, &usb_susp);
	if (rc < 0)
		return rc;

	if (usb_susp) {
		*val = POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE;
		return 0;
	}

	rc = regmap_read(chip->regmap, chip->base + CHARGING_ENABLE_CMD,
			 &chg_en);
	if (rc < 0)
		return rc;

	*val = (chg_en & CHARGING_ENABLE_CMD_BIT) ?
		POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO :
		POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;

	return 0;
}

/*
 * Qualcomm "automatic power source detection" aka APSD
 * tells us what type of charger we're connected to.
 */
static int smb_apsd_get_charger_type(struct smb_chip *chip, int *val)
{
	unsigned int apsd_stat, stat;
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		return rc;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_STATUS, &apsd_stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd status, rc = %d", rc);
		return rc;
	}
	if (!(apsd_stat & APSD_DTC_STATUS_DONE_BIT)) {
		dev_dbg(chip->dev, "Apsd not ready");
		return -EAGAIN;
	}

	rc = regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read apsd result, rc = %d", rc);
		return rc;
	}

	stat &= APSD_RESULT_STATUS_MASK;

	if (stat & CDP_CHARGER_BIT)
		*val = POWER_SUPPLY_USB_TYPE_CDP;
	else if (stat & (DCP_CHARGER_BIT | OCP_CHARGER_BIT | FLOAT_CHARGER_BIT))
		*val = POWER_SUPPLY_USB_TYPE_DCP;
	else /* SDP_CHARGER_BIT (or others) */
		*val = POWER_SUPPLY_USB_TYPE_SDP;

	return 0;
}

static int smb_get_prop_status(struct smb_chip *chip, int *val)
{
	unsigned char stat[2];
	int usb_online = 0;
	int rc;

	rc = smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online) {
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		return rc;
	}

	rc = regmap_bulk_read(chip->regmap,
			      chip->base + BATTERY_CHARGER_STATUS_1, &stat, 2);
	if (rc < 0) {
		dev_err(chip->dev, "Failed to read charging status ret=%d\n",
			rc);
		return rc;
	}

	if (stat[1] & CHARGER_ERROR_STATUS_BAT_OV_BIT) {
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	stat[0] = stat[0] & BATTERY_CHARGER_STATUS_MASK;

	switch (stat[0]) {
	case TRICKLE_CHARGE:
	case PRE_CHARGE:
	case FAST_CHARGE:
	case FULLON_CHARGE:
	case TAPER_CHARGE:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		return rc;
	case DISABLE_CHARGE:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return rc;
	case TERMINATE_CHARGE:
	case INHIBIT_CHARGE:
		*val = POWER_SUPPLY_STATUS_FULL;
		return rc;
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
		return rc;
	}
}

static inline int smb_get_current_limit(struct smb_chip *chip,
					 unsigned int *val)
{
	int rc = regmap_read(chip->regmap, chip->base + ICL_STATUS, val);

	if (rc >= 0)
		*val *= CURRENT_SCALE_FACTOR;
	return rc;
}

static int smb_set_current_limit(struct smb_chip *chip, unsigned int val)
{
	unsigned char val_raw;

	if (val > 4800000) {
		dev_err(chip->dev,
			"Can't set current limit higher than 4800000uA");
		return -EINVAL;
	}
	val_raw = val / CURRENT_SCALE_FACTOR;

	return regmap_write(chip->regmap, chip->base + USBIN_CURRENT_LIMIT_CFG,
			    val_raw);
}

/*
 * In micro-USB mode with the ID pin floating, be a USB device only on a port
 * with data lines (SDP, CDP), as the vendor driver does. On a dedicated
 * charger the controller would hold D+ up, which breaks the QC handshake:
 * QC 3.0 needs D+ at 0.6 V, and D+ and D- both at 3.3 V ask a QC 2.0 class B
 * adapter for 20 V.
 */
static void smb_update_usb_role(struct smb_chip *chip)
{
	enum usb_role role = USB_ROLE_NONE;
	unsigned int stat;
	int rc;

	if (!chip->role_sw)
		return;

	rc = regmap_read(chip->regmap, chip->base + INT_RT_STS, &stat);
	if (rc < 0)
		goto err;
	if (stat & USBIN_PLUGIN_RT_STS_BIT) {
		rc = regmap_read(chip->regmap, chip->base + APSD_STATUS, &stat);
		if (rc < 0)
			goto err;
		if (stat & APSD_DTC_STATUS_DONE_BIT) {
			rc = regmap_read(chip->regmap,
					 chip->base + APSD_RESULT_STATUS, &stat);
			if (rc < 0)
				goto err;
			if (stat & (SDP_CHARGER_BIT | CDP_CHARGER_BIT))
				role = USB_ROLE_DEVICE;
		}
	}

	mutex_lock(&chip->otg_lock);
	if (!chip->otg_active && !chip->usb_role_done &&
	    role != chip->usb_role) {
		rc = usb_role_switch_set_role(chip->role_sw, role);
		if (rc < 0)
			dev_err(chip->dev, "Couldn't set USB role: %d\n", rc);
		else
			chip->usb_role = role;
	}
	mutex_unlock(&chip->otg_lock);
	return;

err:
	dev_err(chip->dev, "Couldn't read the charger type: %d\n", rc);
}

static int smb_apsd_rerun(struct smb_chip *chip)
{
	return regmap_update_bits(chip->regmap, chip->base + CMD_APSD,
				  APSD_RERUN_BIT, APSD_RERUN_BIT);
}

/*
 * The PHY is kept initialized while it holds the data lines. The USB
 * controller exits it in system suspend, and unpowered, the PHY clamps the
 * port's bias on D+ to about 0.6 V: next to a low D-, the QC 2.0 5 V request.
 * A state the PHY did not take is given up. Called with qc_lock held.
 */
static int smb_qc_phy(struct smb_chip *chip, enum phy_usb_chg_state state)
{
	union phy_notify notify = { .usb_chg_state = state };
	int rc;

	if (state != PHY_USB_CHG_RELEASE && !chip->usb_phy_on) {
		rc = phy_init(chip->usb_phy);
		if (rc < 0)
			return rc;
		chip->usb_phy_on = true;
	}

	rc = phy_notify_state(chip->usb_phy, notify);
	if (rc < 0 && state != PHY_USB_CHG_RELEASE) {
		notify.usb_chg_state = PHY_USB_CHG_RELEASE;
		phy_notify_state(chip->usb_phy, notify);
	}

	if (chip->usb_phy_on && (rc < 0 || state == PHY_USB_CHG_RELEASE)) {
		phy_exit(chip->usb_phy);
		chip->usb_phy_on = false;
	}

	return rc;
}

static int smb_hvdcp_enable(struct smb_chip *chip, bool enable)
{
	int rc;

	rc = regmap_update_bits(chip->regmap, chip->base + USBIN_OPTIONS_1_CFG,
				HVDCP_EN_BIT, enable ? HVDCP_EN_BIT : 0);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't %s QC detection: %d\n",
			enable ? "enable" : "disable", rc);
		return rc;
	}
	chip->hvdcp_off = !enable;

	return 0;
}

/*
 * The system stays awake while the handshake runs: a suspend in between gives
 * the data lines back for its duration. Called with qc_lock held.
 */
static void smb_qc_set_state(struct smb_chip *chip, enum smb_qc_state state)
{
	switch (state) {
	case SMB_QC_DETECT:
	case SMB_QC_ENTER:
	case SMB_QC_REQUEST:
		pm_stay_awake(chip->dev);
		break;
	default:
		pm_relax(chip->dev);
		break;
	}

	chip->qc_state = state;
}

/*
 * QC 2.0 on ports that bias D+ and D- (Apple or Samsung levels): APSD finds
 * OCP there, or FLOAT while the adapter is in QC mode, as the PMIC's 0.6 V
 * sources cannot pull the lines down, and no QC handshake can start. With the
 * PHY's pulldowns, as on a host port, APSD finds the DCP short, and the PMIC's
 * 0.6 V on D+ after it takes the adapter into QC mode. The PMIC's own QC
 * detection stays off: its QC 3.0 check holds D- at 3.3 V, which next to the
 * biased D+ is the 20 V request of a QC 2.0 class B adapter. The PHY asks for
 * 9 V itself instead (D+ pulled up, D- at 0.6 V), so D- is never above 0.6 V.
 *
 * HVDCP_EN stays clear until the adapter goes: set with this DCP result
 * latched, it starts the PMIC's QC detection on the biased lines at once.
 * Called with qc_lock held.
 */
static void smb_qc_start(struct smb_chip *chip)
{
	int rc;

	rc = smb_qc_phy(chip, PHY_USB_CHG_PULLDOWN);
	if (rc < 0)
		goto err;

	rc = smb_hvdcp_enable(chip, false);
	if (rc < 0)
		goto err_release;

	rc = smb_apsd_rerun(chip);
	if (rc < 0)
		goto err_release;

	dev_dbg(chip->dev, "QC 2.0 through the USB PHY: detection\n");
	smb_qc_set_state(chip, SMB_QC_DETECT);
	chip->qc_polls = QC_APSD_POLLS;
	mod_delayed_work(system_freezable_wq, &chip->qc_work,
			 msecs_to_jiffies(QC_APSD_POLL_MS));
	return;

err_release:
	smb_qc_phy(chip, PHY_USB_CHG_RELEASE);
err:
	dev_err(chip->dev, "Couldn't start QC 2.0 detection: %d\n", rc);
	smb_qc_set_state(chip, SMB_QC_FAILED);
}

static void smb_qc_work(struct work_struct *work)
{
	struct smb_chip *chip = container_of(work, struct smb_chip,
					     qc_work.work);
	unsigned int stat;
	int rc, uv;

	mutex_lock(&chip->qc_lock);

	switch (chip->qc_state) {
	case SMB_QC_DETECT:
		rc = regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS,
				 &stat);
		if (rc < 0)
			goto err;
		if (!(stat & DCP_CHARGER_BIT)) {
			if (--chip->qc_polls) {
				mod_delayed_work(system_freezable_wq,
						 &chip->qc_work,
						 msecs_to_jiffies(QC_APSD_POLL_MS));
				break;
			}
			/* Detect again without the pulldowns, for the ICL */
			dev_info(chip->dev,
				 "No DCP with the D+/D- pulldowns (APSD %#x)\n",
				 stat);
			smb_qc_phy(chip, PHY_USB_CHG_RELEASE);
			smb_qc_set_state(chip, SMB_QC_FAILED);
			smb_apsd_rerun(chip);
			mod_delayed_work(system_percpu_wq,
					 &chip->status_change_work,
					 msecs_to_jiffies(APSD_RERUN_MS));
			break;
		}
		smb_qc_set_state(chip, SMB_QC_ENTER);
		mod_delayed_work(system_freezable_wq, &chip->qc_work,
				 msecs_to_jiffies(QC_ENTER_MS));
		break;

	case SMB_QC_ENTER:
		/* Refused by the PHY unless D+ reads high and D- low */
		rc = smb_qc_phy(chip, PHY_USB_CHG_QC2_9V);
		if (rc < 0)
			goto err;
		smb_qc_set_state(chip, SMB_QC_REQUEST);
		chip->qc_polls = QC_9V_POLLS;
		mod_delayed_work(system_freezable_wq, &chip->qc_work,
				 msecs_to_jiffies(QC_9V_POLL_MS));
		break;

	case SMB_QC_REQUEST:
		rc = iio_read_channel_processed(chip->usb_in_v_chan, &uv);
		if (rc < 0)
			goto err;
		if (uv < QC_9V_MIN_UV) {
			/* Mostly within 0.2 s, at times only after 1-2 s */
			if (--chip->qc_polls) {
				mod_delayed_work(system_freezable_wq,
						 &chip->qc_work,
						 msecs_to_jiffies(QC_9V_POLL_MS));
				break;
			}
			dev_info(chip->dev,
				 "Adapter at %d mV after the QC 2.0 9 V request\n",
				 uv / 1000);
			rc = -ENODEV;
			goto err;
		}
		/*
		 * No AICL restart: it would start low again and stay at
		 * 0.6-0.8 A for up to 2 min; AICL follows VBUS by itself.
		 */
		dev_info(chip->dev, "QC 2.0 adapter at %d mV\n", uv / 1000);
		smb_qc_set_state(chip, SMB_QC_9V);
		power_supply_changed(chip->chg_psy);
		break;

	default:
		break;
	}

	mutex_unlock(&chip->qc_lock);
	return;

err:
	dev_dbg(chip->dev, "QC 2.0 through the USB PHY failed: %d\n", rc);
	smb_qc_phy(chip, PHY_USB_CHG_RELEASE);
	smb_qc_set_state(chip, SMB_QC_FAILED);
	mutex_unlock(&chip->qc_lock);
}

/*
 * After a charger type is known: start QC 2.0 through the PHY on a biased
 * port, or set HVDCP_EN again where that cannot start the PMIC's QC
 * detection on biased lines. The PMIC only starts it on a DCP result, and on
 * a biased port APSD finds DCP only with the pulldowns. So with a DCP result
 * latched, HVDCP_EN is set only after APSD ran again on the free lines.
 */
static void smb_qc_check(struct smb_chip *chip)
{
	unsigned int stat;
	int rc;

	if (!chip->usb_phy)
		return;

	mutex_lock(&chip->qc_lock);

	if (chip->qc_done || chip->qc_state != SMB_QC_IDLE)
		goto out;

	rc = regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS, &stat);
	if (rc < 0)
		goto out;

	if (stat & (OCP_CHARGER_BIT | FLOAT_CHARGER_BIT)) {
		smb_qc_start(chip);
	} else if (chip->hvdcp_off) {
		if (!(stat & DCP_CHARGER_BIT)) {
			smb_hvdcp_enable(chip, true);
		} else if (!chip->apsd_fresh) {
			dev_dbg(chip->dev, "DCP from before: rerun apsd\n");
			chip->apsd_fresh = true;
			smb_apsd_rerun(chip);
			mod_delayed_work(system_percpu_wq,
					 &chip->status_change_work,
					 msecs_to_jiffies(APSD_RERUN_MS));
		} else if (!smb_hvdcp_enable(chip, true)) {
			dev_dbg(chip->dev, "DCP: rerun apsd for QC detection\n");
			smb_apsd_rerun(chip);
			mod_delayed_work(system_percpu_wq,
					 &chip->status_change_work,
					 msecs_to_jiffies(APSD_RERUN_MS));
		}
	}

out:
	mutex_unlock(&chip->qc_lock);
}

/*
 * On each plug or unplug event: give the data lines back, and with VBUS gone
 * set HVDCP_EN again, as no QC detection can start without it.
 */
static void smb_qc_reset(struct smb_chip *chip)
{
	unsigned int stat;
	int rc;

	if (!chip->usb_phy)
		return;

	mutex_lock(&chip->qc_lock);

	if (chip->qc_state != SMB_QC_IDLE) {
		smb_qc_phy(chip, PHY_USB_CHG_RELEASE);
		smb_qc_set_state(chip, SMB_QC_IDLE);
	}
	chip->apsd_fresh = false;

	rc = regmap_read(chip->regmap, chip->base + INT_RT_STS, &stat);
	if (!rc && !(stat & USBIN_PLUGIN_RT_STS_BIT) && chip->hvdcp_off &&
	    !chip->qc_done)
		smb_hvdcp_enable(chip, true);

	mutex_unlock(&chip->qc_lock);
}

static void smb_status_change_work(struct work_struct *work)
{
	unsigned int charger_type, current_ua;
	int usb_online = 0;
	int count, rc;
	struct smb_chip *chip;

	chip = container_of(work, struct smb_chip, status_change_work.work);

	smb_update_usb_role(chip);

	smb_get_prop_usb_online(chip, &usb_online);
	if (!usb_online)
		return;

	for (count = 0; count < 3; count++) {
		dev_dbg(chip->dev, "get charger type retry %d\n", count);
		rc = smb_apsd_get_charger_type(chip, &charger_type);
		if (rc != -EAGAIN)
			break;
		msleep(100);
	}

	if (rc < 0 && rc != -EAGAIN) {
		dev_err(chip->dev, "get charger type failed: %d\n", rc);
		return;
	}

	/*
	 * APSD may still be running: with D+ biased high and D- pulled down
	 * (a QC adapter in QC mode on a biased port) it takes over 2 s, until
	 * its slow plug-in timeout. Run it again only once it had the time.
	 */
	if (rc < 0) {
		if (++chip->apsd_waits < APSD_WAITS) {
			dev_dbg(chip->dev, "apsd not done, waiting\n");
		} else {
			chip->apsd_waits = 0;
			smb_apsd_rerun(chip);
			dev_dbg(chip->dev, "get charger type failed, rerun apsd\n");
		}
		schedule_delayed_work(&chip->status_change_work,
				      msecs_to_jiffies(1000));
		return;
	}
	chip->apsd_waits = 0;

	switch (charger_type) {
	case POWER_SUPPLY_USB_TYPE_CDP:
		current_ua = CDP_CURRENT_UA;
		break;
	case POWER_SUPPLY_USB_TYPE_DCP:
		current_ua = chip->dcp_icl_ua;
		break;
	case POWER_SUPPLY_USB_TYPE_SDP:
	default:
		current_ua = SDP_CURRENT_UA;
		break;
	}

	smb_set_current_limit(chip, current_ua);

	/*
	 * A dedicated charger plugged in before probe was detected without QC
	 * detection: run it again, now that D+ is free (see smb_init_hvdcp()).
	 */
	if (chip->hvdcp_rerun) {
		chip->hvdcp_rerun = false;
		if (charger_type == POWER_SUPPLY_USB_TYPE_DCP) {
			dev_dbg(chip->dev, "rerun apsd for QC detection\n");
			mutex_lock(&chip->qc_lock);
			chip->apsd_fresh = true;
			mutex_unlock(&chip->qc_lock);
			smb_apsd_rerun(chip);
			schedule_delayed_work(&chip->status_change_work,
					      msecs_to_jiffies(APSD_RERUN_MS));
			goto out;
		}
	}

	smb_qc_check(chip);

out:
	power_supply_changed(chip->chg_psy);
}

static int smb_get_iio_chan(struct smb_chip *chip, struct iio_channel *chan,
			     int *val)
{
	int rc, status;

	rc = smb_get_prop_status(chip, &status);
	if (rc < 0 || status != POWER_SUPPLY_STATUS_CHARGING) {
		*val = 0;
		return 0;
	}

	if (IS_ERR(chan)) {
		dev_err(chip->dev, "Failed to chan, err = %li", PTR_ERR(chan));
		return PTR_ERR(chan);
	}

	return iio_read_channel_processed(chan, val);
}

static int smb_get_prop_health(struct smb_chip *chip, int *val)
{
	int rc;
	unsigned int stat;

	rc = regmap_read(chip->regmap, chip->base + BATTERY_CHARGER_STATUS_2,
			 &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status rc=%d\n", rc);
		return rc;
	}

	if (stat & CHARGER_ERROR_STATUS_BAT_OV_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else if (stat & BAT_TEMP_STATUS_TOO_COLD_BIT)
		*val = POWER_SUPPLY_HEALTH_COLD;
	else if (stat & BAT_TEMP_STATUS_TOO_HOT_BIT)
		*val = POWER_SUPPLY_HEALTH_OVERHEAT;
	else if (stat & BAT_TEMP_STATUS_COLD_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_COOL;
	else if (stat & BAT_TEMP_STATUS_HOT_SOFT_LIMIT_BIT)
		*val = POWER_SUPPLY_HEALTH_WARM;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

static int smb_get_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Qualcomm";
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = chip->name;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_get_current_limit(chip, &val->intval);
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		return smb_get_iio_chan(chip, chip->usb_in_i_chan,
					 &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return smb_get_iio_chan(chip, chip->usb_in_v_chan,
					 &val->intval);
	case POWER_SUPPLY_PROP_ONLINE:
		return smb_get_prop_usb_online(chip, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return smb_get_prop_status(chip, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return smb_get_prop_health(chip, &val->intval);
	case POWER_SUPPLY_PROP_USB_TYPE:
		return smb_apsd_get_charger_type(chip, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return smb_get_prop_charge_behaviour(chip, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPES:
		mutex_lock(&chip->fcc_lock);
		val->intval = chip->charge_type;
		mutex_unlock(&chip->fcc_lock);
		return 0;
	default:
		dev_err(chip->dev, "invalid property: %d\n", psp);
		return -EINVAL;
	}
}

/*
 * The charge behaviour is controlled by two bits:
 *
 *   CHARGING_ENABLE_CMD_BIT - when clear, the battery is not charged.
 *   USBIN_SUSPEND_BIT       - when set, the USB input is suspended, forcing
 *                             the system to run from the battery.
 *
 * AUTO            - normal firmware-controlled charging (input active,
 *                   charging enabled).
 * INHIBIT_CHARGE  - stop charging but keep the USB input active, so the
 *                   system keeps running from the charger (battery idle).
 * FORCE_DISCHARGE - suspend the USB input so the system drains the battery
 *                   even while a charger is connected.
 */
static int smb_set_charge_behaviour(struct smb_chip *chip, int behaviour)
{
	unsigned int chg_en;
	bool usb_susp;
	int rc;

	switch (behaviour) {
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO:
		chg_en = CHARGING_ENABLE_CMD_BIT;
		usb_susp = false;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE:
		chg_en = 0;
		usb_susp = false;
		break;
	case POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE:
		chg_en = 0;
		usb_susp = true;
		break;
	default:
		return -EINVAL;
	}

	rc = regmap_update_bits(chip->regmap,
				chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT, chg_en);
	if (rc < 0)
		return rc;

	return smb_set_usbin_suspend(chip, usb_susp);
}

/*
 * Fast charges the battery at the fast charge current of the battery node,
 * Standard at half of it, to charge slower and cooler. The JEITA compensation
 * still takes its fixed amount off in the cool and warm ranges, so a Standard
 * charge is slower than half there.
 */
static int smb_set_charge_type(struct smb_chip *chip, int type)
{
	int fcc_ua, rc;

	mutex_lock(&chip->fcc_lock);
	switch (type) {
	case POWER_SUPPLY_CHARGE_TYPE_FAST:
		fcc_ua = chip->fcc_ua;
		break;
	case POWER_SUPPLY_CHARGE_TYPE_STANDARD:
		fcc_ua = chip->fcc_ua / 2;
		break;
	default:
		rc = -EINVAL;
		goto out;
	}
	if (!fcc_ua) {
		rc = -EAGAIN;
		goto out;
	}

	rc = regmap_write(chip->regmap, chip->base + FAST_CHARGE_CURRENT_CFG,
			  fcc_ua / CURRENT_SCALE_FACTOR);
	if (!rc)
		chip->charge_type = type;
out:
	mutex_unlock(&chip->fcc_lock);
	return rc;
}

static int smb_set_property(struct power_supply *psy,
			     enum power_supply_property psp,
			     const union power_supply_propval *val)
{
	struct smb_chip *chip = power_supply_get_drvdata(psy);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		return smb_set_usbin_suspend(chip, !val->intval);
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		return smb_set_current_limit(chip, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		return smb_set_charge_behaviour(chip, val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPES:
		return smb_set_charge_type(chip, val->intval);
	default:
		dev_err(chip->dev, "No setter for property: %d\n", psp);
		return -EINVAL;
	}
}

static int smb_property_is_writable(struct power_supply *psy,
				     enum power_supply_property psp)
{
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
	case POWER_SUPPLY_PROP_CHARGE_TYPES:
		return 1;
	default:
		return 0;
	}
}

static irqreturn_t smb_handle_batt_overvoltage(int irq, void *data)
{
	struct smb_chip *chip = data;
	unsigned int status;
	int rc;

	rc = regmap_read(chip->regmap,
			 chip->base + BATTERY_CHARGER_STATUS_2, &status);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read charger status: %d\n", rc);
		return IRQ_HANDLED;
	}

	if (status & CHARGER_ERROR_STATUS_BAT_OV_BIT) {
		/* The hardware stops charging automatically */
		dev_err(chip->dev, "battery overvoltage detected\n");
	}

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_usb_plugin(int irq, void *data)
{
	struct smb_chip *chip = data;

	smb_qc_reset(chip);

	power_supply_changed(chip->chg_psy);

	schedule_delayed_work(&chip->status_change_work,
			      msecs_to_jiffies(1500));

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_usb_icl_change(int irq, void *data)
{
	struct smb_chip *chip = data;

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_chg_state_change(int irq, void *data)
{
	struct smb_chip *chip = data;

	power_supply_changed(chip->chg_psy);

	return IRQ_HANDLED;
}

static irqreturn_t smb_handle_wdog_bark(int irq, void *data)
{
	struct smb_chip *chip = data;
	int rc;

	power_supply_changed(chip->chg_psy);

	rc = regmap_write(chip->regmap, chip->base + BARK_BITE_WDOG_PET,
			  BARK_BITE_WDOG_PET_BIT);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't pet the dog rc=%d\n", rc);

	return IRQ_HANDLED;
}

static int smb_otg_set_current_limit(struct smb_chip *chip, unsigned int ua)
{
	return regmap_update_bits(chip->regmap,
				  chip->base + OTG_CURRENT_LIMIT_CFG,
				  OTG_CURRENT_LIMIT_MASK,
				  (ua - OTG_CURRENT_LIMIT_MIN_UA) /
					  OTG_CURRENT_LIMIT_STEP_UA);
}

static void smb_otg_disable(struct smb_chip *chip)
{
	int rc;

	rc = smb_otg_set_current_limit(chip, OTG_CURRENT_LIMIT_MIN_UA);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't set OTG current limit: %d\n", rc);

	rc = regmap_write(chip->regmap, chip->base + CMD_OTG, 0);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't disable OTG boost: %d\n", rc);

	rc = regmap_update_bits(chip->regmap, chip->base + OTG_ENG_OTG_CFG,
				ENG_BUCKBOOST_HALT1_8_MODE_BIT, 0);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't leave halt 1 in 8 mode: %d\n", rc);
}

/*
 * The PM660 boost may not finish its soft start into a device with a large
 * input capacitance. Like the vendor driver, start it with a low current
 * limit and raise the limit step by step until the soft start completes.
 */
static const unsigned int smb_otg_softstart_ua[] = {
	250000, 500000, 1000000, 1500000,
};

static int smb_otg_enable(struct smb_chip *chip)
{
	unsigned int stat;
	int i, poll, rc;

	rc = regmap_update_bits(chip->regmap, chip->base + OTG_ENG_OTG_CFG,
				ENG_BUCKBOOST_HALT1_8_MODE_BIT,
				ENG_BUCKBOOST_HALT1_8_MODE_BIT);
	if (rc < 0)
		return rc;

	for (i = 0; i < ARRAY_SIZE(smb_otg_softstart_ua); i++) {
		rc = smb_otg_set_current_limit(chip, smb_otg_softstart_ua[i]);
		if (rc < 0)
			goto err;

		rc = regmap_write(chip->regmap, chip->base + CMD_OTG,
				  OTG_EN_BIT);
		if (rc < 0)
			goto err;

		for (poll = 0; poll < OTG_SOFTSTART_POLLS; poll++) {
			if (poll > 5)
				usleep_range(9000, 9100);
			else
				usleep_range(2000, 2100);

			rc = regmap_read(chip->regmap, chip->base + OTG_STATUS,
					 &stat);
			if (rc < 0)
				goto err;

			if (stat & BOOST_SOFTSTART_DONE_BIT) {
				rc = smb_otg_set_current_limit(chip,
							       OTG_CURRENT_LIMIT_UA);
				if (rc < 0)
					goto err;
				return 0;
			}
		}

		dev_dbg(chip->dev, "OTG soft start failed at %u uA\n",
			smb_otg_softstart_ua[i]);
		rc = regmap_write(chip->regmap, chip->base + CMD_OTG, 0);
		if (rc < 0)
			goto err;
	}

	rc = -ETIMEDOUT;
err:
	smb_otg_disable(chip);
	return rc;
}

static void smb_otg_work(struct work_struct *work)
{
	struct smb_chip *chip = container_of(work, struct smb_chip,
					     otg_work.work);
	unsigned int stat;
	bool host;
	int rc;

	rc = regmap_read(chip->regmap, chip->base + TYPE_C_STATUS_3, &stat);
	if (rc < 0) {
		dev_err(chip->dev, "Couldn't read TYPE_C_STATUS_3: %d\n", rc);
		return;
	}

	host = stat & (U_USB_GND_NOVBUS_BIT | U_USB_GND_BIT);
	dev_dbg(chip->dev, "TYPE_C_STATUS_3 0x%02x, ID %s\n", stat,
		host ? "grounded" : "floating");

	mutex_lock(&chip->otg_lock);
	if (host == chip->otg_active)
		goto unlock;

	if (host) {
		rc = smb_write_usbin_suspend(chip, true);
		if (rc < 0) {
			dev_err(chip->dev, "Couldn't suspend USB input: %d\n",
				rc);
			goto unlock;
		}

		rc = smb_otg_enable(chip);
		if (rc < 0) {
			dev_err(chip->dev, "Couldn't enable OTG boost: %d\n",
				rc);
			smb_write_usbin_suspend(chip, chip->usbin_suspend_req);
			goto unlock;
		}

		chip->otg_active = true;
		rc = usb_role_switch_set_role(chip->role_sw, USB_ROLE_HOST);
		if (!rc)
			chip->usb_role = USB_ROLE_HOST;
	} else {
		/* smb_update_usb_role() below picks the device role if needed */
		rc = usb_role_switch_set_role(chip->role_sw, USB_ROLE_NONE);
		if (!rc)
			chip->usb_role = USB_ROLE_NONE;
		smb_otg_disable(chip);
		chip->otg_active = false;
		smb_write_usbin_suspend(chip, chip->usbin_suspend_req);
	}

	if (rc < 0)
		dev_err(chip->dev, "Couldn't set USB role: %d\n", rc);
	dev_info(chip->dev, "micro-USB ID %s, OTG boost %s\n",
		 host ? "grounded" : "floating", host ? "on" : "off");

unlock:
	mutex_unlock(&chip->otg_lock);
	if (!host)
		smb_update_usb_role(chip);
	power_supply_changed(chip->chg_psy);
}

static irqreturn_t smb_handle_type_c_change(int irq, void *data)
{
	struct smb_chip *chip = data;

	/* In micro-USB mode this interrupt reports ID pin changes */
	mod_delayed_work(system_percpu_wq, &chip->otg_work,
			 msecs_to_jiffies(OTG_DEGLITCH_MS));

	return IRQ_HANDLED;
}

static void smb_otg_teardown(void *data)
{
	struct smb_chip *chip = data;

	mutex_lock(&chip->otg_lock);
	if (chip->otg_active) {
		smb_otg_disable(chip);
		chip->otg_active = false;
		smb_write_usbin_suspend(chip, chip->usbin_suspend_req);
	}
	/*
	 * Back to the default role of the controller. The status work can still
	 * run (its interrupt goes later), but leaves the role alone from now on:
	 * the role switch is put next.
	 */
	usb_role_switch_set_role(chip->role_sw, USB_ROLE_DEVICE);
	chip->usb_role = USB_ROLE_DEVICE;
	chip->usb_role_done = true;
	mutex_unlock(&chip->otg_lock);
}

/*
 * Restart the Type-C state machine in micro-USB mode, with the sequence of
 * the vendor driver. Selecting the mode alone is not enough: left in another
 * state, as by the bootloader after "fastboot boot", the machine stays in
 * micro-USB mode without sensing the ID pin at all.
 */
static int smb_restart_micro_usb_fsm(struct smb_chip *chip)
{
	static const struct {
		u16 addr;
		u8 mask;
		u8 val;
		unsigned int delay_ms;
	} seq[] = {
		/* stop the state machine, then go through Type-C mode */
		{ TYPE_C_INTRPT_ENB_SOFTWARE_CTRL,
		  TYPEC_DISABLE_CMD_BIT | UFP_EN_CMD_BIT, TYPEC_DISABLE_CMD_BIT,
		  200 },
		{ TYPE_C_CFG, TYPE_C_OR_U_USB_BIT, 0, 10 },
		{ TYPE_C_INTRPT_ENB_SOFTWARE_CTRL, TYPEC_DISABLE_CMD_BIT, 0,
		  100 },
		/* stop it again and start it in micro-USB mode */
		{ TYPE_C_INTRPT_ENB_SOFTWARE_CTRL, TYPEC_DISABLE_CMD_BIT,
		  TYPEC_DISABLE_CMD_BIT, 200 },
		{ TYPE_C_CFG, TYPE_C_OR_U_USB_BIT, TYPE_C_OR_U_USB_BIT, 10 },
		{ TYPE_C_INTRPT_ENB_SOFTWARE_CTRL, TYPEC_DISABLE_CMD_BIT, 0, 0 },
	};
	int i, rc;

	for (i = 0; i < ARRAY_SIZE(seq); i++) {
		rc = regmap_update_bits(chip->regmap, chip->base + seq[i].addr,
					seq[i].mask, seq[i].val);
		if (rc < 0)
			return rc;
		if (seq[i].delay_ms)
			msleep(seq[i].delay_ms);
	}

	return 0;
}

static void smb_put_role_switch(void *data)
{
	usb_role_switch_put(data);
}

/*
 * PMICs strapped for a micro-USB connector run the Type-C block in micro-USB
 * mode, where it reports the ID pin. With a connector described, follow the
 * ID pin: drive VBUS from the OTG boost and switch the USB controller to host
 * while the ID pin is grounded.
 */
static int smb_init_micro_usb_otg(struct smb_chip *chip)
{
	struct fwnode_handle *connector;
	unsigned int val;
	int irq, rc;

	rc = regmap_read(chip->regmap, chip->base + RID_CC_CONTROL_7_0, &val);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read RID_CC_CONTROL_7_0\n");
	if (!(val & EN_MICRO_USB_MODE_BIT))
		return 0;

	connector = device_get_named_child_node(chip->dev, "connector");
	if (!connector)
		return 0;

	chip->role_sw = fwnode_usb_role_switch_get(connector);
	fwnode_handle_put(connector);
	if (IS_ERR(chip->role_sw))
		return dev_err_probe(chip->dev, PTR_ERR(chip->role_sw),
				     "Couldn't get the USB role switch\n");
	if (!chip->role_sw)
		return dev_err_probe(chip->dev, -ENODEV,
				     "Connector has no USB role switch\n");

	rc = devm_add_action_or_reset(chip->dev, smb_put_role_switch,
				      chip->role_sw);
	if (rc)
		return rc;
	chip->usb_role = usb_role_switch_get_role(chip->role_sw);

	rc = smb_restart_micro_usb_fsm(chip);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't start micro-USB mode\n");

	rc = regmap_read(chip->regmap, chip->base + USBIN_CMD_IL, &val);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read USBIN_CMD_IL\n");
	chip->usbin_suspend_req = val & USBIN_SUSPEND_BIT;

	/* Registered before the work, so it runs after the work is cancelled */
	rc = devm_add_action_or_reset(chip->dev, smb_otg_teardown, chip);
	if (rc)
		return rc;

	rc = devm_delayed_work_autocancel(chip->dev, &chip->otg_work,
					  smb_otg_work);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init OTG work\n");

	irq = platform_get_irq_byname(to_platform_device(chip->dev),
				      "type-c-change");
	if (irq < 0)
		return irq;

	rc = devm_request_threaded_irq(chip->dev, irq, NULL,
				       smb_handle_type_c_change, IRQF_ONESHOT,
				       "type-c-change", chip);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't request irq type-c-change\n");

	/* Pick up an adapter that was plugged in before probe */
	schedule_delayed_work(&chip->otg_work,
			      msecs_to_jiffies(OTG_DEGLITCH_MS));

	return 0;
}

static void smb_qc_teardown(void *data)
{
	struct smb_chip *chip = data;
	unsigned int stat;
	int rc;

	mutex_lock(&chip->qc_lock);
	chip->qc_done = true;
	mutex_unlock(&chip->qc_lock);

	/* With qc_done set nothing queues the work again */
	cancel_delayed_work_sync(&chip->qc_work);

	mutex_lock(&chip->qc_lock);

	if (chip->qc_state != SMB_QC_IDLE) {
		smb_qc_phy(chip, PHY_USB_CHG_RELEASE);
		smb_qc_set_state(chip, SMB_QC_IDLE);
	}

	/* HVDCP_EN again only without a DCP result from the pulldowns */
	if (chip->hvdcp_off) {
		smb_apsd_rerun(chip);
		msleep(APSD_RERUN_MS);
		rc = regmap_read(chip->regmap, chip->base + APSD_RESULT_STATUS,
				 &stat);
		if (!rc && !(stat & DCP_CHARGER_BIT))
			smb_hvdcp_enable(chip, true);
		else
			dev_warn(chip->dev, "QC detection left disabled\n");
	}

	mutex_unlock(&chip->qc_lock);
}

/*
 * QC 2.0 through the USB PHY of the micro-USB connector (see smb_qc_start()),
 * with the USB role under our control, as for the PMIC's QC detection.
 */
static int smb_init_qc(struct smb_chip *chip)
{
	int rc;

	if (!chip->role_sw)
		return 0;

	chip->usb_phy = devm_phy_optional_get(chip->dev, NULL);
	if (IS_ERR(chip->usb_phy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_phy),
				     "Couldn't get the USB PHY\n");
	if (!chip->usb_phy)
		return 0;

	rc = smb_qc_phy(chip, PHY_USB_CHG_RELEASE);
	if (rc == -EOPNOTSUPP) {
		dev_info(chip->dev, "USB PHY without charger line states\n");
		chip->usb_phy = NULL;
		return 0;
	}
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't release the data lines\n");

	INIT_DELAYED_WORK(&chip->qc_work, smb_qc_work);

	/* Cancels the work */
	return devm_add_action_or_reset(chip->dev, smb_qc_teardown, chip);
}

/*
 * Detect QC adapters on dedicated charger ports and let the charger raise
 * VBUS by itself (autonomous mode, as the vendor driver does in micro-USB
 * mode): QC 2.0 to 9 V, QC 3.0 by HVDCP3_MAX_PULSES steps. Only with the USB
 * role under our control, so that the controller leaves D+ alone on a
 * dedicated charger (see smb_update_usb_role()).
 */
static int smb_init_hvdcp(struct smb_chip *chip)
{
	u8 hvdcp = HVDCP_AUTH_ALG_EN_CFG_BIT |
		   HVDCP_AUTONOMOUS_MODE_EN_CFG_BIT | HVDCP_EN_BIT;
	unsigned int stat;
	int rc;

	if (!chip->role_sw)
		return 0;

	/*
	 * A DCP result may be latched from QC 2.0 through the PHY before (a
	 * reload, a warm reboot): set HVDCP_EN once APSD ran again on the free
	 * lines (see smb_qc_check()).
	 */
	if (chip->usb_phy) {
		rc = regmap_read(chip->regmap, chip->base + INT_RT_STS, &stat);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "Couldn't read INT_RT_STS\n");
		if (stat & USBIN_PLUGIN_RT_STS_BIT) {
			rc = regmap_read(chip->regmap,
					 chip->base + APSD_RESULT_STATUS,
					 &stat);
			if (rc < 0)
				return dev_err_probe(chip->dev, rc,
						     "Couldn't read the APSD result\n");
			if (stat & DCP_CHARGER_BIT) {
				rc = smb_hvdcp_enable(chip, false);
				if (rc < 0)
					return rc;
				hvdcp &= ~HVDCP_EN_BIT;
			}
		}
	}

	rc = regmap_update_bits(chip->regmap,
				chip->base + HVDCP_PULSE_COUNT_MAX,
				PULSE_COUNT_QC2P0_12V | PULSE_COUNT_QC2P0_9V |
				PULSE_COUNT_QC3P0_MASK,
				PULSE_COUNT_QC2P0_9V | HVDCP3_MAX_PULSES);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't set the QC voltage limits\n");

	rc = regmap_update_bits(chip->regmap,
				chip->base + USBIN_ADAPTER_ALLOW_CFG,
				USBIN_ADAPTER_ALLOW_MASK,
				USBIN_ADAPTER_ALLOW_5V_TO_9V);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't set the allowed adapters\n");

	/* Leave the device role on a dedicated charger before the detection */
	smb_update_usb_role(chip);

	rc = regmap_update_bits(chip->regmap, chip->base + USBIN_OPTIONS_1_CFG,
				hvdcp, hvdcp);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't enable QC detection\n");

	chip->hvdcp_rerun = true;

	return 0;
}

static const struct power_supply_desc smb_psy_desc = {
	.name = "pmi8998_charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_FORCE_DISCHARGE),
	.charge_types = BIT(POWER_SUPPLY_CHARGE_TYPE_FAST) |
			BIT(POWER_SUPPLY_CHARGE_TYPE_STANDARD),
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = smb_properties,
	.num_properties = ARRAY_SIZE(smb_properties),
	.get_property = smb_get_property,
	.set_property = smb_set_property,
	.property_is_writeable = smb_property_is_writable,
};

/* Init sequence derived from vendor downstream driver */
static const struct smb_init_register smb_init_seq[] = {
	{ .addr = AICL_RERUN_TIME_CFG, .mask = AICL_RERUN_TIME_MASK, .val = 0 },
	/*
	 * By default configure us as an upstream facing port
	 * FIXME: This will be handled by the type-c driver
	 */
	{ .addr = TYPE_C_INTRPT_ENB_SOFTWARE_CTRL,
	  .mask = TYPEC_POWER_ROLE_CMD_MASK | VCONN_EN_SRC_BIT |
		  VCONN_EN_VALUE_BIT,
	  .val = VCONN_EN_SRC_BIT },
	/*
	 * Disable Type-C factory mode and stay in Attached.SRC state when VCONN
	 * over-current happens
	 */
	{ .addr = TYPE_C_CFG,
	  .mask = FACTORY_MODE_DETECTION_EN_BIT | VCONN_OC_CFG_BIT,
	  .val = 0 },
	/* Configure VBUS for software control */
	{ .addr = OTG_CFG, .mask = OTG_EN_SRC_CFG_BIT, .val = 0 },
	/*
	 * Use VBAT to determine the recharge threshold when battery is full
	 * rather than the state of charge.
	 */
	{ .addr = FG_UPDATE_CFG_2_SEL,
	  .mask = SOC_LT_CHG_RECHARGE_THRESH_SEL_BIT |
		  VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT,
	  .val = VBT_LT_CHG_RECHARGE_THRESH_SEL_BIT },
	{ .addr = USBIN_OPTIONS_1_CFG, .mask = HVDCP_EN_BIT, .val = 0 },
	/*
	 * Match downstream defaults
	 * CHG_EN_SRC_BIT - charger enable is controlled by software
	 * CHG_EN_POLARITY_BIT - polarity of charge enable pin when in HW control
	 *                       pulled low on OnePlus 6 and SHIFT6mq
	 * PRETOFAST_TRANSITION_CFG_BIT -
	 * BAT_OV_ECC_BIT -
	 * I_TERM_BIT - Current termination ?? 0 = enabled
	 * AUTO_RECHG_BIT - Enable automatic recharge when battery is full
	 *                  0 = enabled
	 * EN_ANALOG_DROP_IN_VBATT_BIT
	 * CHARGER_INHIBIT_BIT - Inhibit charging based on battery voltage
	 *                       instead of ??
	 */
	{ .addr = CHGR_CFG2,
	  .mask = CHG_EN_SRC_BIT | CHG_EN_POLARITY_BIT |
		  PRETOFAST_TRANSITION_CFG_BIT | BAT_OV_ECC_BIT | I_TERM_BIT |
		  AUTO_RECHG_BIT | EN_ANALOG_DROP_IN_VBATT_BIT |
		  CHARGER_INHIBIT_BIT,
	  .val = CHARGER_INHIBIT_BIT },
	/*
	 * Set the enable command only once CHGR_CFG2 has selected software
	 * control, or a charger its watchdog has disabled stays disabled.
	 */
	{ .addr = CHARGING_ENABLE_CMD,
	  .mask = CHARGING_ENABLE_CMD_BIT,
	  .val = CHARGING_ENABLE_CMD_BIT },
	/* STAT pin software override, match downstream. Parallel charging? */
	{ .addr = STAT_CFG,
	  .mask = STAT_SW_OVERRIDE_CFG_BIT,
	  .val = STAT_SW_OVERRIDE_CFG_BIT },
	/* Set the default SDP charger type to a 500ma USB 2.0 port */
	{ .addr = USBIN_ICL_OPTIONS,
	  .mask = USB51_MODE_BIT | USBIN_MODE_CHG_BIT,
	  .val = USB51_MODE_BIT },
	/* Disable watchdog */
	{ .addr = SNARL_BARK_BITE_WD_CFG, .mask = 0xff, .val = 0 },
	{ .addr = WD_CFG,
	  .mask = WATCHDOG_TRIGGER_AFP_EN_BIT | WDOG_TIMER_EN_ON_PLUGIN_BIT |
		  BARK_WDOG_INT_EN_BIT,
	  .val = 0 },
	/* These bits aren't documented anywhere */
	{ .addr = USBIN_5V_AICL_THRESHOLD_CFG,
	  .mask = USBIN_5V_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	{ .addr = USBIN_CONT_AICL_THRESHOLD_CFG,
	  .mask = USBIN_CONT_AICL_THRESHOLD_CFG_MASK,
	  .val = 0x3 },
	/*
	 * Enable Automatic Input Current Limit, this will slowly ramp up the current
	 * When connected to a wall charger, and automatically stop when it detects
	 * the charger current limit (voltage drop?) or it reaches the programmed limit.
	 */
	{ .addr = USBIN_AICL_OPTIONS_CFG,
	  .mask = USBIN_AICL_START_AT_MAX_BIT | USBIN_AICL_ADC_EN_BIT |
		  USBIN_AICL_EN_BIT | SUSPEND_ON_COLLAPSE_USBIN_BIT |
		  USBIN_HV_COLLAPSE_RESPONSE_BIT |
		  USBIN_LV_COLLAPSE_RESPONSE_BIT,
	  .val = USBIN_HV_COLLAPSE_RESPONSE_BIT |
		 USBIN_LV_COLLAPSE_RESPONSE_BIT | USBIN_AICL_EN_BIT },
	/*
	 * Set pre charge current to default, the OnePlus 6 bootloader
	 * sets this very conservatively.
	 */
	{ .addr = PRE_CHARGE_CURRENT_CFG,
	  .mask = PRE_CHARGE_CURRENT_SETTING_MASK,
	  .val = 500000 / CURRENT_SCALE_FACTOR },
};

static int smb_init_hw(struct smb_chip *chip)
{
	int rc, i;

	for (i = 0; i < ARRAY_SIZE(smb_init_seq); i++) {
		dev_dbg(chip->dev, "%d: Writing 0x%02x to 0x%02x\n", i,
			smb_init_seq[i].val, smb_init_seq[i].addr);
		rc = regmap_update_bits(chip->regmap,
					chip->base + smb_init_seq[i].addr,
					smb_init_seq[i].mask,
					smb_init_seq[i].val);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "%s: init command %d failed\n",
					     __func__, i);
	}

	return 0;
}

static void smb_restore_charge_enable(void *data)
{
	struct smb_chip *chip = data;
	int rc;

	rc = regmap_update_bits(chip->regmap,
				chip->base + CHARGING_ENABLE_CMD,
				CHARGING_ENABLE_CMD_BIT,
				chip->initial_charge_enable);
	if (rc < 0)
		dev_err(chip->dev, "Couldn't restore charging state: %d\n", rc);
}

static int smb_init_irq(struct smb_chip *chip, int *irq, const char *name,
			 irqreturn_t (*handler)(int irq, void *data))
{
	int irqnum;
	int rc;

	irqnum = platform_get_irq_byname(to_platform_device(chip->dev), name);
	if (irqnum < 0)
		return irqnum;

	rc = devm_request_threaded_irq(chip->dev, irqnum, NULL, handler,
				       IRQF_ONESHOT, name, chip);
	if (rc < 0)
		return rc;

	if (irq)
		*irq = irqnum;

	return 0;
}

static int smb_probe(struct platform_device *pdev)
{
	struct power_supply_config supply_config = {};
	struct power_supply_desc *desc;
	struct smb_chip *chip;
	unsigned int charge_enable;
	unsigned int float_voltage_sel;
	int float_voltage_uv;
	int fcc_ua;
	int rc, irq;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	chip->name = pdev->name;

	rc = devm_mutex_init(chip->dev, &chip->otg_lock);
	if (rc)
		return rc;

	rc = devm_mutex_init(chip->dev, &chip->fcc_lock);
	if (rc)
		return rc;
	chip->charge_type = POWER_SUPPLY_CHARGE_TYPE_FAST;

	rc = devm_mutex_init(chip->dev, &chip->qc_lock);
	if (rc)
		return rc;

	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap)
		return dev_err_probe(chip->dev, -ENODEV,
				     "failed to locate the regmap\n");

	rc = device_property_read_u32(chip->dev, "reg", &chip->base);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read base address\n");

	chip->usb_in_v_chan = devm_iio_channel_get(chip->dev, "usbin_v");
	if (IS_ERR(chip->usb_in_v_chan))
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_v_chan),
				     "Couldn't get usbin_v IIO channel\n");

	chip->usb_in_i_chan = devm_iio_channel_get(chip->dev, "usbin_i");
	if (IS_ERR(chip->usb_in_i_chan)) {
		return dev_err_probe(chip->dev, PTR_ERR(chip->usb_in_i_chan),
				     "Couldn't get usbin_i IIO channel\n");
	}

	rc = regmap_read(chip->regmap, chip->base + CHARGING_ENABLE_CMD,
			 &charge_enable);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't read charging state\n");

	chip->initial_charge_enable = charge_enable & CHARGING_ENABLE_CMD_BIT;
	rc = devm_add_action_or_reset(chip->dev, smb_restore_charge_enable, chip);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't register charging state rollback\n");

	rc = smb_init_hw(chip);
	if (rc < 0)
		return rc;

	supply_config.drv_data = chip;
	supply_config.fwnode = dev_fwnode(&pdev->dev);

	desc = devm_kzalloc(chip->dev, sizeof(smb_psy_desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;
	memcpy(desc, &smb_psy_desc, sizeof(smb_psy_desc));
	desc->name =
		devm_kasprintf(chip->dev, GFP_KERNEL, "%s-charger",
			       (const char *)device_get_match_data(chip->dev));
	if (!desc->name)
		return -ENOMEM;

	chip->chg_psy =
		devm_power_supply_register(chip->dev, desc, &supply_config);
	if (IS_ERR(chip->chg_psy))
		return dev_err_probe(chip->dev, PTR_ERR(chip->chg_psy),
				     "failed to register power supply\n");

	rc = power_supply_get_battery_info(chip->chg_psy, &chip->batt_info);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to get battery info\n");
	if (chip->batt_info->constant_charge_current_max_ua == -EINVAL) {
		chip->batt_info->constant_charge_current_max_ua = DCP_CURRENT_UA;
		fcc_ua = FCC_DEFAULT_UA;
	} else {
		fcc_ua = chip->batt_info->constant_charge_current_max_ua;
	}
	if (fcc_ua <= 0 ||
	    fcc_ua > FAST_CHARGE_CURRENT_SETTING_MASK * CURRENT_SCALE_FACTOR)
		return dev_err_probe(chip->dev, -EINVAL,
				     "fast charge current %d uA out of range\n",
				     fcc_ua);

	/* Without its own limit a dedicated charger gets the charge current */
	if (device_property_read_u32(chip->dev, "input-current-limit-microamp",
				     &chip->dcp_icl_ua))
		chip->dcp_icl_ua =
			chip->batt_info->constant_charge_current_max_ua;
	if (chip->dcp_icl_ua > 4800000)
		return dev_err_probe(chip->dev, -EINVAL,
				     "input current limit %u uA over 4800000 uA\n",
				     chip->dcp_icl_ua);

	rc = devm_delayed_work_autocancel(chip->dev, &chip->status_change_work,
					  smb_status_change_work);
	if (rc)
		return dev_err_probe(chip->dev, rc,
				     "Failed to init status change work\n");

	if (power_supply_battery_info_has_prop(chip->batt_info,
					       POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX)) {
		float_voltage_uv =
			chip->batt_info->constant_charge_voltage_max_uv;
	} else if (power_supply_battery_info_has_prop(chip->batt_info,
					      POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN)) {
		float_voltage_uv = chip->batt_info->voltage_max_design_uv;
	} else {
		dev_warn(chip->dev, "No battery float voltage; preserving hardware setting\n");
		goto skip_float_voltage;
	}

	if (float_voltage_uv < SMB2_FLOAT_VOLTAGE_MIN_UV ||
	    float_voltage_uv > SMB2_FLOAT_VOLTAGE_MAX_UV)
		return dev_err_probe(chip->dev, -EINVAL,
				     "float voltage %d uV outside %d-%d uV\n",
				     float_voltage_uv,
				     SMB2_FLOAT_VOLTAGE_MIN_UV,
				     SMB2_FLOAT_VOLTAGE_MAX_UV);

	float_voltage_sel =
		(float_voltage_uv - SMB2_FLOAT_VOLTAGE_MIN_UV) /
		SMB2_FLOAT_VOLTAGE_STEP_UV;
	rc = regmap_update_bits(chip->regmap, chip->base + FLOAT_VOLTAGE_CFG,
				FLOAT_VOLTAGE_SETTING_MASK, float_voltage_sel);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set vbat max\n");

skip_float_voltage:
	rc = smb_init_irq(chip, &irq, "bat-ov", smb_handle_batt_overvoltage);
	if (rc < 0)
		return rc;

	rc = smb_init_irq(chip, &chip->cable_irq, "usb-plugin",
			   smb_handle_usb_plugin);
	if (rc < 0)
		return rc;

	rc = smb_init_irq(chip, &irq, "usbin-icl-change",
			   smb_handle_usb_icl_change);
	if (rc < 0)
		return rc;
	rc = smb_init_irq(chip, &irq, "wdog-bark", smb_handle_wdog_bark);
	if (rc < 0)
		return rc;

	/* Optional: not every device tree lists it */
	irq = platform_get_irq_byname_optional(pdev, "chg-state-change");
	if (irq > 0) {
		rc = devm_request_threaded_irq(chip->dev, irq, NULL,
					       smb_handle_chg_state_change,
					       IRQF_ONESHOT, "chg-state-change",
					       chip);
		if (rc < 0)
			return dev_err_probe(chip->dev, rc,
					     "Couldn't request irq chg-state-change\n");
	} else if (irq != -ENXIO) {
		return dev_err_probe(chip->dev, irq,
				     "Couldn't get irq chg-state-change\n");
	}

	rc = smb_init_micro_usb_otg(chip);
	if (rc < 0)
		return rc;

	rc = smb_init_qc(chip);
	if (rc < 0)
		return rc;

	rc = smb_init_hvdcp(chip);
	if (rc < 0)
		return rc;

	devm_device_init_wakeup(chip->dev);

	rc = devm_pm_set_wake_irq(chip->dev, chip->cable_irq);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc, "Couldn't set wake irq\n");

	devm_remove_action(chip->dev, smb_restore_charge_enable, chip);

	platform_set_drvdata(pdev, chip);

	/*
	 * This overrides all of the other current limits and is expected
	 * to be used for setting limits based on temperature. Without a
	 * battery limit we set some relatively safe default value while still
	 * allowing a comfortably fast charging rate. Once temperature
	 * monitoring is hooked up we would expect this to be changed
	 * dynamically based on temperature reporting; until then the JEITA
	 * hardware limits apply.
	 */
	mutex_lock(&chip->fcc_lock);
	chip->fcc_ua = fcc_ua;
	mutex_unlock(&chip->fcc_lock);
	rc = smb_set_charge_type(chip, POWER_SUPPLY_CHARGE_TYPE_FAST);
	if (rc < 0)
		return dev_err_probe(chip->dev, rc,
				     "Couldn't write fast charge current cfg");

	/* Initialise charger state */
	schedule_delayed_work(&chip->status_change_work, 0);

	return 0;
}

static const struct of_device_id smb_match_id_table[] = {
	{ .compatible = "qcom,pmi8998-charger", .data = "pmi8998" },
	{ .compatible = "qcom,pm660-charger", .data = "pm660" },
	{ /* sentinal */ }
};
MODULE_DEVICE_TABLE(of, smb_match_id_table);

static struct platform_driver qcom_spmi_smb = {
	.probe = smb_probe,
	.driver = {
		.name = "qcom-smbx-charger",
		.of_match_table = smb_match_id_table,
		},
};

module_platform_driver(qcom_spmi_smb);

MODULE_AUTHOR("Casey Connolly <casey.connolly@linaro.org>");
MODULE_DESCRIPTION("Qualcomm SMB2 Charger Driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("IIO_CONSUMER");
