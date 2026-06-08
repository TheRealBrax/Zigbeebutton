#include "zcomdef.h"
#include "zcl.h"
#include "zcl_ss.h"
#include "bdb.h"
#include "bdb_interface.h"
#include "gp_interface.h"
#include <ti/drivers/GPIO.h>
#include <ti/drivers/PIN.h>
#include <ti/sysbios/knl/Clock.h>
#include <ti/sysbios/knl/Event.h>
#include <ti/sysbios/knl/Task.h>
#include <ti/drivers/NVS.h>
#include "zcl_ms.h"
#include "Board.h"


/* -----------------------------------------------------------------------
 * PIN DEFINITIONS  <-- Adjust these to match your exact PCB routing
 * ----------------------------------------------------------------------- */
#define BTN1_PIN            IOID_22   /* SW1 */
#define BTN2_PIN            IOID_23   /* SW2 */
#define WS2812_PIN          IOID_7    /* WS2812B DIN */

/* -----------------------------------------------------------------------
 * TIMING
 * ----------------------------------------------------------------------- */
#define LONG_PRESS_MS       3000      /* 3s = long press */
#define DEBOUNCE_MS         50
#define LED_FLASH_MS        150
#define LED_BREATHE_STEP_MS 20

/* -----------------------------------------------------------------------
 * ZIGBEE / ZCL ENDPOINT
 * ----------------------------------------------------------------------- */
#define BUTTON_ENDPOINT     1
#define BUTTON_DEVICE_ID    ZCL_SS_DEVICEID_IAS_ZONE  /* 0x0402 */

/* IAS Zone Type: Personal Emergency Response Device (generic remote) */
#define IAS_ZONE_TYPE       SS_IAS_ZONE_TYPE_REMOTE_CONTROL

/* -----------------------------------------------------------------------
 * EVENTS
 * ----------------------------------------------------------------------- */
#define EVT_BTN1_PRESS      (1 << 0)
#define EVT_BTN1_LONG       (1 << 1)
#define EVT_BTN2_PRESS      (1 << 2)
#define EVT_BTN2_LONG       (1 << 3)
#define EVT_LED_UPDATE      (1 << 4)
#define EVT_JOIN_TIMEOUT    (1 << 5)

/* -----------------------------------------------------------------------
 * LED STATES
 * ----------------------------------------------------------------------- */
typedef enum {
    LED_OFF = 0,
    LED_GREEN_FLASH,      /* paired OK */
    LED_BLUE_BREATHE,     /* joining */
    LED_RED_BLINK,        /* no network */
    LED_RED_FAST_BLINK,   /* factory reset */
    LED_WHITE_FLASH,      /* btn1 press */
} LedState_t;

/* -----------------------------------------------------------------------
 * WS2812B BIT-BANG (software)
 * The CC2652P runs at 48 MHz. WS2812B requires:
 *   T0H=0.4us, T0L=0.85us, T1H=0.8us, T1L=0.45us  (+/-150ns)
 * We use CPU delay loops; disable interrupts during transmission.
 * ----------------------------------------------------------------------- */
#define NOP4()  __asm(" NOP\n NOP\n NOP\n NOP\n")
#define NOP8()  NOP4(); NOP4()
#define NOP16() NOP8(); NOP8()
#define NOP20() NOP16(); NOP4()

static void ws2812_send_byte(uint8_t byte) {
    for (int i = 7; i >= 0; i--) {
        if ((byte >> i) & 0x01) {
            /* T1H ~0.8us @ 48MHz = ~38 NOPs */
            GPIO_write(WS2812_PIN, 1);
            NOP16(); NOP16(); NOP8();
            GPIO_write(WS2812_PIN, 0);
            /* T1L ~0.45us = ~22 NOPs */
            NOP16(); NOP4();
        } else {
            /* T0H ~0.4us @ 48MHz = ~19 NOPs */
            GPIO_write(WS2812_PIN, 1);
            NOP16(); NOP4();
            GPIO_write(WS2812_PIN, 0);
            /* T0L ~0.85us = ~41 NOPs */
            NOP16(); NOP16(); NOP8();
        }
    }
}

/**
 * ws2812_set_color - Send a single GRB pixel to the WS2812B
 * @r: Red   0-255
 * @g: Green 0-255
 * @b: Blue  0-255
 */
static void ws2812_set_color(uint8_t r, uint8_t g, uint8_t b) {
    uint32_t key = HwiP_disable();
    ws2812_send_byte(g);   /* WS2812B order is GRB */
    ws2812_send_byte(r);
    ws2812_send_byte(b);
    HwiP_restore(key);
    /* Reset pulse: hold LOW for >50us */
    Task_sleep(1);         /* RTOS tick, safe here */
}

static void ws2812_off(void) {
    ws2812_set_color(0, 0, 0);
}

/* -----------------------------------------------------------------------
 * ZCL ATTRIBUTE TABLE
 * ----------------------------------------------------------------------- */
/* IAS Zone attributes */
static uint16_t zoneState    = SS_IAS_ZONE_STATE_NOT_ENROLLED;
static uint16_t zoneType     = IAS_ZONE_TYPE;
static uint16_t zoneStatus   = 0;
static uint8_t  iasZoneId    = 0;
static uint8_t  iasExtAddr[8] = {0};

CONST zclAttrRec_t zoneAttrs[] = {
    { ZCL_CLUSTER_ID_SS_IAS_ZONE,
      { ATTRID_SS_IAS_ZONE_STATE, ZCL_DATATYPE_ENUM8,
        ACCESS_CONTROL_READ, (void *)&zoneState } },
    { ZCL_CLUSTER_ID_SS_IAS_ZONE,
      { ATTRID_SS_IAS_ZONE_TYPE, ZCL_DATATYPE_ENUM16,
        ACCESS_CONTROL_READ, (void *)&zoneType } },
    { ZCL_CLUSTER_ID_SS_IAS_ZONE,
      { ATTRID_SS_IAS_ZONE_STATUS, ZCL_DATATYPE_BITMAP16,
        ACCESS_CONTROL_READ, (void *)&zoneStatus } },
    { ZCL_CLUSTER_ID_SS_IAS_ZONE,
      { ATTRID_SS_IAS_CIE_ADDRESS, ZCL_DATATYPE_IEEE_ADDR,
        ACCESS_CONTROL_READ | ACCESS_CONTROL_WRITE, (void *)iasExtAddr } },
    { ZCL_CLUSTER_ID_SS_IAS_ZONE,
      { ATTRID_SS_IAS_ZONE_ID, ZCL_DATATYPE_UINT8,
        ACCESS_CONTROL_READ, (void *)&iasZoneId } },
};
uint8_t ZONE_ATTR_COUNT = sizeof(zoneAttrs) / sizeof(zoneAttrs[0]);

/* Basic cluster attributes */
static uint8_t  zcl_ZCLVersion      = ZCL_VERSION;
static uint8_t  zcl_PowerSource     = POWER_SOURCE_BATTERY;
static uint8_t  zcl_HWRevision      = 1;
static uint8_t  zcl_SWBuildID[]     = "1.0.0";
static uint8_t  zcl_ManufacturerName[] = "DIY";
static uint8_t  zcl_ModelId[]       = "ZB-Button-2CH";

CONST zclAttrRec_t basicAttrs[] = {
    { ZCL_CLUSTER_ID_GEN_BASIC,
      { ATTRID_BASIC_ZCL_VERSION, ZCL_DATATYPE_UINT8,
        ACCESS_CONTROL_READ, (void *)&zcl_ZCLVersion } },
    { ZCL_CLUSTER_ID_GEN_BASIC,
      { ATTRID_BASIC_HW_VERSION, ZCL_DATATYPE_UINT8,
        ACCESS_CONTROL_READ, (void *)&zcl_HWRevision } },
    { ZCL_CLUSTER_ID_GEN_BASIC,
      { ATTRID_BASIC_MANUFACTURER_NAME, ZCL_DATATYPE_CHAR_STR,
        ACCESS_CONTROL_READ, (void *)zcl_ManufacturerName } },
    { ZCL_CLUSTER_ID_GEN_BASIC,
      { ATTRID_BASIC_MODEL_ID, ZCL_DATATYPE_CHAR_STR,
        ACCESS_CONTROL_READ, (void *)zcl_ModelId } },
    { ZCL_CLUSTER_ID_GEN_BASIC,
      { ATTRID_BASIC_POWER_SOURCE, ZCL_DATATYPE_ENUM8,
        ACCESS_CONTROL_READ, (void *)&zcl_PowerSource } },
    { ZCL_CLUSTER_ID_GEN_BASIC,
      { ATTRID_BASIC_SW_BUILD_ID, ZCL_DATATYPE_CHAR_STR,
        ACCESS_CONTROL_READ, (void *)zcl_SWBuildID } },
};
uint8_t BASIC_ATTR_COUNT = sizeof(basicAttrs) / sizeof(basicAttrs[0]);

/* -----------------------------------------------------------------------
 * CLUSTER & ENDPOINT REGISTRATION
 * ----------------------------------------------------------------------- */
CONST cId_t inClusters[] = {
    ZCL_CLUSTER_ID_GEN_BASIC,
    ZCL_CLUSTER_ID_SS_IAS_ZONE,
};

CONST cId_t outClusters[] = {
    ZCL_CLUSTER_ID_SS_IAS_ZONE,  /* Zone Status Change Notification */
};

SimpleDescriptionFormat_t buttonSimpleDesc = {
    .EndPoint          = BUTTON_ENDPOINT,
    .AppProfId         = ZCL_HA_PROFILE_ID,
    .AppDeviceId       = BUTTON_DEVICE_ID,
    .AppDevVer         = 1,
    .Reserved          = 0,
    .AppNumInClusters  = sizeof(inClusters) / sizeof(inClusters[0]),
    .pAppInClusterList = inClusters,
    .AppNumOutClusters = sizeof(outClusters) / sizeof(outClusters[0]),
    .pAppOutClusterList= outClusters,
};

/* -----------------------------------------------------------------------
 * STATE
 * ----------------------------------------------------------------------- */
static uint8_t   appTaskId;
static Event_Handle appEvents;
static LedState_t  currentLedState = LED_OFF;
static bool        networkJoined   = false;
static Clock_Handle btn1Clock;
static Clock_Handle btn2Clock;
static Clock_Handle ledClock;

/* -----------------------------------------------------------------------
 * BUTTON ISR
 * ----------------------------------------------------------------------- */
static void btn1_isr(uint_least8_t index) {
    /* Debounce via clock - start a 50ms one-shot */
    Clock_start(btn1Clock);
}

static void btn2_isr(uint_least8_t index) {
    Clock_start(btn2Clock);
}

static void btn1_clock_cb(UArg a0) {
    bool pressed = (GPIO_read(BTN1_PIN) == 0);
    if (pressed) {
        Event_post(appEvents, EVT_BTN1_PRESS);
    }
}

static void btn2_clock_cb(UArg a0) {
    bool pressed = (GPIO_read(BTN2_PIN) == 0);
    if (pressed) {
        Event_post(appEvents, EVT_BTN2_PRESS);
    }
}

/* -----------------------------------------------------------------------
 * SEND IAS ZONE STATUS NOTIFICATION
 * ----------------------------------------------------------------------- */
static void send_zone_status(uint16_t alarm_bits) {
    zclSS_IAS_Send_ZoneStatusChangeNotificationCmd_t cmd = {0};
    cmd.zoneStatus = alarm_bits;
    cmd.extendedStatus = 0;
    cmd.zoneID = iasZoneId;
    cmd.delay  = 0;

    /* Send to CIE (coordinator / IAS CIE address) */
    afAddrType_t dstAddr;
    dstAddr.addrMode = (afAddrMode_t)Addr16Bit;
    dstAddr.addr.shortAddr = 0x0000;  /* coordinator */
    dstAddr.endPoint = 1;

    zclSS_Send_IAS_Zone_StatusChangeNotificationCmd(
        BUTTON_ENDPOINT,
        &dstAddr,
        &cmd,
        TRUE,   /* disable default response */
        bdb_getZCLFrameCounter()
    );
}

/* -----------------------------------------------------------------------
 * LED CONTROL
 * ----------------------------------------------------------------------- */
static uint8_t breatheVal = 0;
static int8_t  breatheDir = 5;
static int     flashCount = 0;

static void set_led_state(LedState_t state) {
    currentLedState = state;
    breatheVal = 0;
    breatheDir = 5;
    flashCount = 0;
    Clock_start(ledClock);
}

/* Called every LED_BREATHE_STEP_MS via ledClock */
static void led_clock_cb(UArg a0) {
    Event_post(appEvents, EVT_LED_UPDATE);
}

static void handle_led_update(void) {
    switch (currentLedState) {
        case LED_OFF:
            ws2812_off();
            return;

        case LED_WHITE_FLASH:
            if (flashCount == 0) {
                ws2812_set_color(255, 255, 255);
            } else if (flashCount == 1) {
                ws2812_off();
            } else {
                currentLedState = LED_OFF;
                return;
            }
            flashCount++;
            Clock_start(ledClock);
            break;

        case LED_GREEN_FLASH:
            if (flashCount < 4) {
                if (flashCount % 2 == 0)
                    ws2812_set_color(0, 200, 0);
                else
                    ws2812_off();
                flashCount++;
                Clock_start(ledClock);
            } else {
                currentLedState = networkJoined ? LED_OFF : LED_RED_BLINK;
                if (currentLedState == LED_RED_BLINK)
                    Clock_start(ledClock);
            }
            break;

        case LED_BLUE_BREATHE:
            ws2812_set_color(0, 0, breatheVal);
            breatheVal += breatheDir;
            if (breatheVal >= 200 || breatheVal <= 0) breatheDir = -breatheDir;
            Clock_start(ledClock);
            break;

        case LED_RED_BLINK:
            if (flashCount % 2 == 0)
                ws2812_set_color(200, 0, 0);
            else
                ws2812_off();
            flashCount++;
            if (flashCount > 200) flashCount = 0;  /* keep blinking forever */
            Clock_start(ledClock);
            break;

        case LED_RED_FAST_BLINK:
            if (flashCount < 10) {
                if (flashCount % 2 == 0)
                    ws2812_set_color(255, 0, 0);
                else
                    ws2812_off();
                flashCount++;
                Clock_start(ledClock);
            } else {
                ws2812_off();
                currentLedState = LED_OFF;
                /* Trigger factory reset after animation */
                bdb_resetLocalAction(BDBRESETTOFN);
            }
            break;
    }
}

/* -----------------------------------------------------------------------
 * BDB CALLBACKS
 * ----------------------------------------------------------------------- */
void zb_TopLevelAppTask(void) {
    /* Called by BDB on network join success */
}

void bdb_CBs_t_nwkFormationCB(uint8_t status) {}

void bdb_CBs_t_nwkSteeringCB(uint8_t status) {
    if (status == BDB_COMMISSIONING_SUCCESS) {
        networkJoined = true;
        set_led_state(LED_GREEN_FLASH);
    } else {
        networkJoined = false;
        set_led_state(LED_RED_BLINK);
    }
}

void bdb_CBs_t_findingAndBindingCB(uint8_t status) {}

void bdb_CBs_t_initializationCB(uint8_t status) {
    if (status == BDB_INITIATION_FAILED) {
        /* Not on a network yet */
        set_led_state(LED_RED_BLINK);
    }
}

/* -----------------------------------------------------------------------
 * ZCL CALLBACKS
 * ----------------------------------------------------------------------- */
static uint8_t zb_ProcessInDefaultRspCmd(zclIncomingMsg_t *pInMsg) {
    return TRUE;
}

static ZStatus_t zb_handleClusterSpecificCmd(zclIncomingMsg_t *pInMsg) {
    /* Handle IAS Zone Enroll Request from coordinator */
    if (pInMsg->clusterId == ZCL_CLUSTER_ID_SS_IAS_ZONE) {
        if (pInMsg->zclHdr.commandID == COMMAND_SS_IAS_ZONE_RESPONSE_ZONE_ENROLL) {
            zclSS_IAS_Zone_EnrollResponse_t *rsp =
                (zclSS_IAS_Zone_EnrollResponse_t *)pInMsg->attrCmd;
            if (rsp->responseCode == SS_IAS_ZONE_STATUS_ENROLL_RESP_SUCCESS) {
                zoneState = SS_IAS_ZONE_STATE_ENROLLED;
                iasZoneId = rsp->zoneID;
                zclSS_UpdateAttr(BUTTON_ENDPOINT,
                                 ZCL_CLUSTER_ID_SS_IAS_ZONE,
                                 ATTRID_SS_IAS_ZONE_STATE,
                                 &zoneState);
            }
        }
    }
    return ZSuccess;
}

static zclApp_CBs_t zb_CBs = {
    zb_handleClusterSpecificCmd,
    NULL,  /* read attribute response */
    NULL,  /* write attribute response */
    NULL,  /* config report response */
    NULL,  /* report attribute response */
    NULL,  /* discover attribute response */
    zb_ProcessInDefaultRspCmd,
    NULL,
};

/* -----------------------------------------------------------------------
 * APP TASK
 * ----------------------------------------------------------------------- */
static void app_task_fn(UArg a0, UArg a1) {
    /* --- GPIO setup --- */
    GPIO_init();

    GPIO_setConfig(BTN1_PIN, GPIO_CFG_INPUT_INTERNAL | GPIO_CFG_IN_PU |
                              GPIO_CFG_IN_INT_FALLING);
    GPIO_setConfig(BTN2_PIN, GPIO_CFG_INPUT_INTERNAL | GPIO_CFG_IN_PU |
                              GPIO_CFG_IN_INT_FALLING);
    GPIO_setConfig(WS2812_PIN, GPIO_CFG_OUTPUT | GPIO_CFG_OUT_LOW);

    GPIO_setCallback(BTN1_PIN, btn1_isr);
    GPIO_setCallback(BTN2_PIN, btn2_isr);
    GPIO_enableInt(BTN1_PIN);
    GPIO_enableInt(BTN2_PIN);

    /* --- Clocks --- */
    Clock_Params cp;
    Clock_Params_init(&cp);
    cp.period = 0;
    cp.startFlag = FALSE;
    cp.arg = 0;

    btn1Clock = Clock_create((Clock_FuncPtr)btn1_clock_cb, 
                              DEBOUNCE_MS * 1000 / Clock_tickPeriod, &cp, NULL);
    btn2Clock = Clock_create((Clock_FuncPtr)btn2_clock_cb,
                              DEBOUNCE_MS * 1000 / Clock_tickPeriod, &cp, NULL);
    ledClock  = Clock_create((Clock_FuncPtr)led_clock_cb,
                              LED_BREATHE_STEP_MS * 1000 / Clock_tickPeriod, &cp, NULL);

    /* --- Zigbee / ZCL init --- */
    ZMacInit();
    ZDApp_Init(appTaskId);

    /* Register endpoint */
    zclHA_Init(&buttonSimpleDesc);
    zcl_registerForMsg(appTaskId);
    zcl_registerAttrList(BUTTON_ENDPOINT, ZONE_ATTR_COUNT, zoneAttrs);
    zcl_registerAttrList(BUTTON_ENDPOINT, BASIC_ATTR_COUNT, basicAttrs);
    zcl_registerPlugin(ZCL_CLUSTER_ID_SS_IAS_ZONE, ZCL_CLUSTER_ID_SS_IAS_ZONE,
                       zb_handleClusterSpecificCmd);

    /* BDB init */
    bdb_RegisterCommissioningStatusCB(bdb_CBs_t_nwkSteeringCB);
    bdb_StartCommissioning(BDB_COMMISSIONING_MODE_NWK_STEERING);

    /* LED: blue breathe until joined */
    set_led_state(LED_BLUE_BREATHE);

    /* --- Main event loop --- */
    for (;;) {
        uint32_t events = Event_pend(appEvents, Event_Id_NONE,
                                     EVT_BTN1_PRESS | EVT_BTN1_LONG |
                                     EVT_BTN2_PRESS | EVT_BTN2_LONG |
                                     EVT_LED_UPDATE  | EVT_JOIN_TIMEOUT,
                                     BIOS_WAIT_FOREVER);

        if (events & EVT_BTN1_PRESS) {
            if (networkJoined) {
                set_led_state(LED_WHITE_FLASH);
                send_zone_status(SS_IAS_ZONE_STATUS_ALARM1_SET);  /* 0x0001 */
            } else {
                /* Not joined: trigger join */
                set_led_state(LED_BLUE_BREATHE);
                bdb_StartCommissioning(BDB_COMMISSIONING_MODE_NWK_STEERING);
            }
        }

        if (events & EVT_BTN2_PRESS) {
            /* SW2 is the reset button — short press starts factory reset sequence */
            set_led_state(LED_RED_FAST_BLINK);
        }

        if (events & EVT_BTN1_LONG) {
            /* Long press SW1: toggle join/leave network */
            if (!networkJoined) {
                set_led_state(LED_BLUE_BREATHE);
                bdb_StartCommissioning(BDB_COMMISSIONING_MODE_NWK_STEERING);
            } else {
                ZDOInitDevice(0);
                networkJoined = false;
                set_led_state(LED_RED_BLINK);
            }
        }

        if (events & EVT_BTN2_LONG) {
            /* Long press SW2: also factory reset (belt-and-braces) */
            set_led_state(LED_RED_FAST_BLINK);
        }

        if (events & EVT_LED_UPDATE) {
            handle_led_update();
        }
    }
}

/* -----------------------------------------------------------------------
 * ENTRY
 * ----------------------------------------------------------------------- */
void zb_ButtonApp_Init(uint8_t task_id) {
    appTaskId = task_id;
    appEvents = Event_create(NULL, NULL);
    app_task_fn(0, 0);  /* In real Z-Stack this registers OSAL task */
}

uint16_t zb_ButtonApp_ProcessEvent(uint8_t task_id, uint16_t events) {
    /* OSAL event dispatch - handled via RTOS Events above */
    return 0;
}