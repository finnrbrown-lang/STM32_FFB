/**
  ******************************************************************************
  * @file    usbd_hid.c
  * @author  MCD Application Team
  * @brief   This file provides the HID core functions.
  *
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2015 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  * @verbatim
  *
  *          ===================================================================
  *                                HID Class  Description
  *          ===================================================================
  *           This module manages the HID class V1.11 following the "Device Class Definition
  *           for Human Interface Devices (HID) Version 1.11 Jun 27, 2001".
  *           This driver implements the following aspects of the specification:
  *             - The Boot Interface Subclass
  *             - The Mouse protocol
  *             - Usage Page : Generic Desktop
  *             - Usage : Joystick
  *             - Collection : Application
  *
  * @note     In HS mode and when the DMA is used, all variables and data structures
  *           dealing with the DMA during the transaction process should be 32-bit aligned.
  *
  *
  *  @endverbatim
  *
  ******************************************************************************
  */

/* BSPDependencies
- "stm32xxxxx_{eval}{discovery}{nucleo_144}.c"
- "stm32xxxxx_{eval}{discovery}_io.c"
EndBSPDependencies */

/* Includes ------------------------------------------------------------------*/
#include "usbd_hid.h"
#include "usbd_ctlreq.h"
#include <string.h>

/* ---------------------------------------------------------------------------
 * Variables shared with main.c (defined in main.c)
 * --------------------------------------------------------------------------- */
extern volatile uint8_t FFB_report[64];
extern volatile uint8_t FFB_updated;
extern volatile uint8_t actuators_enabled;

/* ---------------------------------------------------------------------------
 * Internal HID / FFB state — all private to this file
 * --------------------------------------------------------------------------- */
/* ep0_count and hid_dataout_count are intentionally non-static so they
 * appear as named global symbols — watch them in the debugger to verify
 * FFB reports are arriving on each path. */
uint32_t ep0_count           = 0U;   /* incremented in EP0_RxReady   */
uint32_t hid_dataout_count   = 0U;   /* incremented in DataOut        */
static uint16_t hid_set_report_wvalue = 0U;
static uint8_t  next_effect_id      = 0U;
static uint32_t setRep              = 0U;
static uint32_t getRep              = 0U;
static uint8_t  last_get_report_id  = 0U;
static uint8_t  last_get_report_type = 0U;
static uint8_t  ep0_report[8]       = {0U};

/* ---------------------------------------------------------------------------
 * hid_normalize_set_report_payload
 *
 * Windows includes the Report ID as the first byte of the SET_REPORT data
 * phase when there are multiple reports.  This helper ensures dst[0] is
 * always the report ID from wValue so the rest of the code can rely on it.
 * --------------------------------------------------------------------------- */
static void hid_normalize_set_report_payload(uint8_t *dst, const uint8_t *src,
                                             uint32_t len, uint16_t wvalue)
{
    uint8_t report_id = (uint8_t)(wvalue & 0xFFU);

    if (len == 0U)
    {
        dst[0] = report_id;
        return;
    }

    if (src[0] == report_id)
    {
        /* Report ID already present — copy verbatim */
        (void)memcpy(dst, src, len);
    }
    else
    {
        /* Report ID missing (unusual) — prepend it */
        dst[0] = report_id;
        (void)memcpy(dst + 1U, src, len);
    }
}


/** @addtogroup STM32_USB_DEVICE_LIBRARY
  * @{
  */


/** @defgroup USBD_HID
  * @brief usbd core module
  * @{
  */

/** @defgroup USBD_HID_Private_TypesDefinitions
  * @{
  */
/**
  * @}
  */


/** @defgroup USBD_HID_Private_Defines
  * @{
  */

/**
  * @}
  */


/** @defgroup USBD_HID_Private_Macros
  * @{
  */
/**
  * @}
  */


/** @defgroup USBD_HID_Private_FunctionPrototypes
  * @{
  */

static uint8_t USBD_HID_Init(USBD_HandleTypeDef *pdev, uint8_t cfgidx);
static uint8_t USBD_HID_DeInit(USBD_HandleTypeDef *pdev, uint8_t cfgidx);
static uint8_t USBD_HID_Setup(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req);
static uint8_t USBD_HID_EP0_RxReady(USBD_HandleTypeDef *pdev);
static uint8_t USBD_HID_DataIn(USBD_HandleTypeDef *pdev, uint8_t epnum);
static uint8_t USBD_HID_DataOut(USBD_HandleTypeDef *pdev, uint8_t epnum);
#ifndef USE_USBD_COMPOSITE
static uint8_t *USBD_HID_GetFSCfgDesc(uint16_t *length);
static uint8_t *USBD_HID_GetHSCfgDesc(uint16_t *length);
static uint8_t *USBD_HID_GetOtherSpeedCfgDesc(uint16_t *length);
static uint8_t *USBD_HID_GetDeviceQualifierDesc(uint16_t *length);
#endif /* USE_USBD_COMPOSITE  */
/**
  * @}
  */

/** @defgroup USBD_HID_Private_Variables
  * @{
  */

USBD_ClassTypeDef USBD_HID =
{
  USBD_HID_Init,
  USBD_HID_DeInit,
  USBD_HID_Setup,
  NULL,              /* EP0_TxSent */
  USBD_HID_EP0_RxReady, /* EP0_RxReady */
  USBD_HID_DataIn,   /* DataIn */
  USBD_HID_DataOut,  /* DataOut */
  NULL,              /* SOF */
  NULL,
  NULL,
#ifdef USE_USBD_COMPOSITE
  NULL,
  NULL,
  NULL,
  NULL,
#else
  USBD_HID_GetHSCfgDesc,
  USBD_HID_GetFSCfgDesc,
  USBD_HID_GetOtherSpeedCfgDesc,
  USBD_HID_GetDeviceQualifierDesc,
#endif /* USE_USBD_COMPOSITE  */
};

#ifndef USE_USBD_COMPOSITE
/* USB HID device FS Configuration Descriptor */
__ALIGN_BEGIN static uint8_t USBD_HID_CfgDesc[USB_HID_CONFIG_DESC_SIZ] __ALIGN_END =
{
  0x09,                                               /* bLength: Configuration Descriptor size */
  USB_DESC_TYPE_CONFIGURATION,                        /* bDescriptorType: Configuration */
  USB_HID_CONFIG_DESC_SIZ,                            /* wTotalLength: Bytes returned */
  0x00,
  0x01,                                               /* bNumInterfaces: 1 interface */
  0x01,                                               /* bConfigurationValue: Configuration value */
  0x00,                                               /* iConfiguration: Index of string descriptor
                                                         describing the configuration */
#if (USBD_SELF_POWERED == 1U)
  0xE0,                                               /* bmAttributes: Bus Powered according to user configuration */
#else
  0xA0,                                               /* bmAttributes: Bus Powered according to user configuration */
#endif /* USBD_SELF_POWERED */
  USBD_MAX_POWER,                                     /* MaxPower (mA) */

  /************** Descriptor of Joystick Mouse interface ****************/
  /* 09 */
  0x09,                                               /* bLength: Interface Descriptor size */
  USB_DESC_TYPE_INTERFACE,                            /* bDescriptorType: Interface descriptor type */
  0x00,                                               /* bInterfaceNumber: Number of Interface */
  0x00,                                               /* bAlternateSetting: Alternate setting */
  0x02,                                               /* bNumEndpoints: IN + OUT */
  0x03,                                               /* bInterfaceClass: HID */
  0x01,                                               /* bInterfaceSubClass : 1=BOOT, 0=no boot */
  0x00,                                               /* nInterfaceProtocol : 0=none, 1=keyboard, 2=mouse */
  0,                                                  /* iInterface: Index of string descriptor */
  /******************** Descriptor of Joystick Mouse HID ********************/
  /* 18 */
  0x09,                                               /* bLength: HID Descriptor size */
  HID_DESCRIPTOR_TYPE,                                /* bDescriptorType: HID */
  0x11,                                               /* bcdHID: HID Class Spec release number */
  0x01,
  0x00,                                               /* bCountryCode: Hardware target country */
  0x01,                                               /* bNumDescriptors: Number of HID class descriptors to follow */
  0x22,                                               /* bDescriptorType */
  (uint8_t)(HID_MOUSE_REPORT_DESC_SIZE & 0xFF),        // Low byte
  (uint8_t)((HID_MOUSE_REPORT_DESC_SIZE >> 8) & 0xFF), // High byte wItemLength: Total length of Report descriptor
  /******************** Descriptor of Mouse endpoint ********************/
  /* 27 */
  0x07,                                               /* bLength: Endpoint Descriptor size */
  USB_DESC_TYPE_ENDPOINT,                             /* bDescriptorType:*/

  HID_EPIN_ADDR,                                      /* bEndpointAddress: Endpoint Address (IN) */
  0x03,                                               /* bmAttributes: Interrupt endpoint */
  HID_EPIN_SIZE,                                      /* wMaxPacketSize: 4 Bytes max */
  0x00,
  HID_FS_BINTERVAL,                                   /* bInterval: Polling Interval */
  /* 34 */

  /******************** Descriptor of interrupt OUT endpoint *****************/
  0x07,                                               /* bLength: Endpoint Descriptor size */
  USB_DESC_TYPE_ENDPOINT,                             /* bDescriptorType: Endpoint */
  HID_EPOUT_ADDR,                                     /* bEndpointAddress: OUT, 0x01 */
  0x03,                                               /* bmAttributes: Interrupt */
  HID_EPOUT_SIZE,                                     /* wMaxPacketSize: 64 bytes */
  0x00,
  HID_FS_BINTERVAL,                                   /* bInterval: Polling Interval */
  /* 41 */
};
#endif /* USE_USBD_COMPOSITE  */

/* USB HID device Configuration Descriptor */
__ALIGN_BEGIN static uint8_t USBD_HID_Desc[USB_HID_DESC_SIZ] __ALIGN_END =
{
  /* 18 */
  0x09,                                               /* bLength: HID Descriptor size */
  HID_DESCRIPTOR_TYPE,                                /* bDescriptorType: HID */
  0x11,                                               /* bcdHID: HID Class Spec release number */
  0x01,
  0x00,                                               /* bCountryCode: Hardware target country */
  0x01,                                               /* bNumDescriptors: Number of HID class descriptors to follow */
  0x22,                                               /* bDescriptorType */
  (uint8_t)(HID_MOUSE_REPORT_DESC_SIZE & 0xFF),        // Low byte
  (uint8_t)((HID_MOUSE_REPORT_DESC_SIZE >> 8) & 0xFF), // High byte wItemLength: Total length of Report descriptor
};

#ifndef USE_USBD_COMPOSITE
/* USB Standard Device Descriptor */
__ALIGN_BEGIN static uint8_t USBD_HID_DeviceQualifierDesc[USB_LEN_DEV_QUALIFIER_DESC] __ALIGN_END =
{
  USB_LEN_DEV_QUALIFIER_DESC,
  USB_DESC_TYPE_DEVICE_QUALIFIER,
  0x00,
  0x02,
  0x00,
  0x00,
  0x00,
  0x40,
  0x01,
  0x00,
};
#endif /* USE_USBD_COMPOSITE  */

/* No explicit size — compiler counts the actual initializer bytes.
 * The runtime patch (USBD_HID_PatchDescSizes) writes the real size into
 * USBD_HID_CfgDesc and USBD_HID_Desc before USB enumeration starts. */
__ALIGN_BEGIN static uint8_t HID_MOUSE_ReportDesc[] __ALIGN_END =
{
		0x05, 0x01,        /* Usage Page (Generic Desktop)           */
				0x09, 0x04,        /* Usage (Joystick)                       */
				0xA1, 0x01,        /* Collection (Application)               */
				0x85, 0x01,        /* Report ID (1)                          */

				/* Axes */
				0x05, 0x01,        /* Usage Page (Generic Desktop)           */
				0x09, 0x30,        /* Usage (X) - Steering                   */
				0x09, 0x31,        /* Usage (Y)                              */
				0x09, 0x32,        /* Usage (Z)                              */
				0x09, 0x35,        /* Usage (Rz)                             */
				0x09, 0x34,        /* Usage (Ry)                             */
				0x16, 0x00, 0x80,  /* Logical Minimum (-32768)               */
				0x26, 0xFF, 0x7F,  /* Logical Maximum (32767)                */
				0x75, 0x10,        /* Report Size (16)                       */
				0x95, 0x05,        /* Report Count (4)                       */
				0x81, 0x02,        /* Input (Data, Var, Abs)                 */

				/* Buttons */
				0x05, 0x09,        /* Usage Page (Button)                    */
				0x19, 0x01,        /* Usage Minimum (1)                      */
				0x29, 0x08,        /* Usage Maximum (8)                      */
				0x15, 0x00,        /* Logical Minimum (0)                    */
				0x25, 0x01,        /* Logical Maximum (1)                    */
				0x75, 0x01,        /* Report Size (1)                        */
				0x95, 0x08,        /* Report Count (8)                       */
				0x81, 0x02,        /* Input (Data, Var, Abs)                 */

				/* --- PID/FFB reports flat inside the Joystick Application --- */
				/* Each PID sub-report has its own Logical collection below.   */

				  // PIDStateReport
				  0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
				  0x09, 0x92,          // USAGE (PID State Report)
				  0xA1, 0x02,          // COLLECTION (Logical)
					0x85, 0x0F,          // REPORT_ID (15)
					0x09, 0x9F,          // USAGE (Device Paused)
					0x09, 0xA0,          // USAGE (Actuators Enabled)
					0x09, 0xA4,          // USAGE (Safety Switch)
					0x09, 0xA5,          // USAGE (Actuator Override Switch)
					0x09, 0xA6,          // USAGE (Actuator Power)
					0x15, 0x00,          // LOGICAL_MINIMUM (00)
					0x25, 0x01,           //  Logical Maximum (1)
					0x35, 0x00,           //  Physical Minimum (0)
					0x45, 0x01,           //  Physical Maximum (1)
					0x75, 0x01,           //  Report Size (1)
					0x95, 0x05,           //  Report Count (5)
					0x81, 0x02,           //  Input (variable,absolute)
					0x95, 0x03,           //  Report Count (3)
					0x81, 0x03,           //  Input (Constant, Variable)
					0x09, 0x94,           //  Usage (Effect Playing)
					0x15, 0x00,           //  Logical Minimum (0)
					0x25, 0x01,           //  Logical Maximum (1)
					0x35, 0x00,           //  Physical Minimum (0)
					0x45, 0x01,           //  Physical Maximum (1)
					0x75, 0x01,           //  Report Size (1)
					0x95, 0x01,           //  Report Count (1)
					0x81, 0x02,           //  Input (variable,absolute)
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //  Logical Minimum (1)
					0x25, 0x28,           //  Logical Maximum (40)
					0x35, 0x01,           //  Physical Minimum (1)
					0x45, 0x28,           //  Physical Maximum (40)
					0x75, 0x07,           //  Report Size (7)
					0x95, 0x01,           //  Report Count (1)
					0x81, 0x02,           //  Input (variable,absolute)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					//================================OutputReport======================================//

					// SetEffectReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x21,           //Usage (Set Effect Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x10,           //Report ID 16
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x28,           //   Logical Maximum (40)
					0x35, 0x01,           //   Physical Minimum (1)
					0x45, 0x28,           //   Physical Maximum (40)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x25,           //  Usage (Effect Type)
					0xA1, 0x02,           //    Collection Datalink (Logical)
					0x09, 0x26,           // USAGE (26)
					0x09, 0x27,           // USAGE (27)
					0x09, 0x30,           // USAGE (30)
					0x09, 0x31,           // USAGE (31)
					0x09, 0x32,           // USAGE (32)
					0x09, 0x33,           // USAGE (33)
					0x09, 0x34,           // USAGE (34)
					0x09, 0x40,           // USAGE (40)
					0x09, 0x41,           // USAGE (41)
					0x09, 0x42,           // USAGE (42)
					0x09, 0x43,           // USAGE (43)
					0x09, 0x28,           //      Usage (ET Custom Force Data)
					0x15, 0x01,           //       Logical Minimum (1)
					0x25, 0x0C,           //       Logical Maximum (12)
					0x35, 0x01,           //       Physical Minimum (1)
					0x45, 0x0C,           //       Physical Maximum (12)
					0x75, 0x08,           //       Report Size (8)
					0x95, 0x01,           //       Report Count (1)
					0x91, 0x00,           //       Output (Data)
					0xC0,                 //    End Collection Datalink (Logical)
					0x09, 0x50,           //    Usage (Duration)
					0x09, 0x54,           //    Usage (Trigger Repeat Interval)
					0x09, 0x51,           //    Usage (Sample Period)
					0x15, 0x00,           //     Logical Minimum (0)
					0x26, 0xFF, 0x7F,     //     Logical Maximum (32767)
					0x35, 0x00,           //     Physical Minimum (1)
					0x46, 0xFF, 0x7F,     //     Physical Maximum (32767)
					0x66, 0x03, 0x10,     //     Unit (4099)
					0x55, 0xFD,           //     Unit Exponent (253)
					0x75, 0x10,           //     Report Size (16)
					0x95, 0x03,           //     Report Count (3)
					0x91, 0x02,           //     Output (Data,Var,Abs)
					0x55, 0x00,           //     Unit Exponent (0)
					0x66, 0x00, 0x00,     //     Unit (0)
					0x09, 0x52,           //    Usage (Gain)
					0x15, 0x00,           //     Logical Minimum (0)
					0x26, 0xFF, 0x00,     //     Logical Maximum (255)
					0x35, 0x00,           //     Physical Minimum (1)
					0x46, 0x10, 0x27,     //     Physical Maximum (10000)
					0x75, 0x08,           //     Report Size (8)
					0x95, 0x01,           //     Report Count (1)
					0x91, 0x02,           //     Output (Data,Var,Abs)
					0x09, 0x53,           //    Usage (Trigger Button)
					0x15, 0x01,           //     Logical Minimum (1)
					0x25, 0x08,           //     Logical Maximum (8)
					0x35, 0x01,           //     Physical Minimum (1)
					0x45, 0x08,           //     Physical Maximum (8)
					0x75, 0x08,           //     Report Size (8)
					0x95, 0x01,           //     Report Count (1)
					0x91, 0x02,           //     Output (Data,Var,Abs)
					0x09, 0x55,           /* Usage (Axes Enable) */
					0xA1, 0x02,           /* Collection (Logical) */
					    0x05, 0x0A,       /* USAGE_PAGE (Ordinals) <-- Use Ordinals Page instead of Generic Desktop */
					    0x09, 0x01,       /* Usage (Instance 1) - This maps to your 1st axis (X) */
					    0x09, 0x02,       /* Usage (Instance 2) - This maps to your 2nd axis (Y) */
					    0x15, 0x00,       /* Logical Minimum (0) */
					    0x25, 0x01,       /* Logical Maximum (1) */
					    0x75, 0x01,       /* Report Size (1) */
					    0x95, 0x02,       /* Report Count (2) */
					    0x91, 0x02,       /* Output (Data,Var,Abs) */
					0xC0,                 /* End Collection */

					0x05, 0x0F,           //    Usage Page (Physical Interface)
					0x09, 0x56,           //      Usage (Direction Enable)
					0x95, 0x01,           //        Report Count (1)
					0x91, 0x02,           //        Output (Data,Var,Abs)
					0x95, 0x05,           //        Report Count (5)
					0x91, 0x03,           //        Output (Constant, Variable)
					0x09, 0x57,           //      Usage (Direction)
					0xA1, 0x02,           //        Collection Datalink (Logical)
					0x0B, 0x01, 0, 0x0A, 0,  //          Usage (Ordinals: Instance 1)
					0x0B, 0x02, 0, 0x0A, 0,  //          Usage (Ordinals: Instance 2)
					0x66, 0x14, 0x00,     //          Unit (20)
					0x55, 0xFE,           //          Unit Exponent (254)
					0x15, 0x00,           //          Logical Minimum (0)
					0x26, 0xFF, 0x00,     //          Logical Maximum (255)
					0x35, 0x00,           //          Physical Minimum (1)
					0x47, 0xA0, 0x8C, 0, 0, //          Physical Maximum (36000)
					0x66, 0x00, 0x00,     //          Unit (0)
					0x75, 0x08,           //          Report Size (8)
					0x95, 0x02,           //          Report Count (2)
					0x91, 0x02,           //          Output (Data,Var,Abs)
					0x55, 0x00,           //          Unit Exponent (0)
					0x66, 0x00, 0x00,     //          Unit (0)
					0xC0,                 //        End Collection Datalink (Logical)


					0x05, 0x0F,           //    Usage Page (Physical Interface)
					0x09, 0x58,           //      Usage (Type Specific Block Offset)
					0xA1, 0x02,           //        Collection (Logical)
					0x0B, 0x01, 0, 0x0A, 0,  //          Usage (Ordinals: Instance 1)
					0x0B, 0x02, 0, 0x0A, 0,  //          Usage (Ordinals: Instance 2)
					0x26, 0xFD, 0x7F,     //          Logical Maximum (32765); 32K RAM or ROM max.
					0x75, 0x10,           //          Report Size (16)
					0x95, 0x02,           //          Report Count (2)
					0x91, 0x02,           //          Output (Data,Var,Abs)
					0xC0,                 //        End Collection (Logical)

					0xC0,                 //End Collection Datalink (Logical) (OK)

					// SetEnvelopeReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x5A,           //Usage (Set Envelope Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x11,           //Report ID 17
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x28,           //   Logical Maximum (40)
					0x35, 0x01,           //   Physical Minimum (1)
					0x45, 0x28,           //   Physical Maximum (40)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x5B,           //  Usage (Attack Level)
					0x09, 0x5D,           //  Usage (Fade Level)
					0x16, 0x00, 0x00,     //   Logical Minimum (0)
					0x26, 0x10, 0x27,     //   Logical Maximum (10000)
					0x36, 0x00, 0x00,     //   Physical Minimum (0)
					0x46, 0x10, 0x27,     //   Physical Maximum (10000)
					0x75, 0x10,           //   Report Size (16)
					0x95, 0x02,           //   Report Count (2)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x5C,           //  Usage (Attack Time)
					0x09, 0x5E,           //  Usage (Fade Time)
					0x66, 0x03, 0x10,     //   Unit (1003h) English Linear, Seconds
					0x55, 0xFD,           //   Unit Exponent (FDh) (X10^-3 ==> Milisecond)
					0x27, 0xFF, 0x7F, 0, 0, //   Logical Maximum (4294967295)
					0x47, 0xFF, 0x7F, 0, 0, //   Physical Maximum (4294967295)
					0x75, 0x20,           //   Report Size (32)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x45, 0x00,           //   Physical Maximum (0)
					0x66, 0x00, 0x00,     //   Unit (0)
					0x55, 0x00,           //   Unit Exponent (0)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					// SetConditionReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x5F,           //Usage (Set Condition Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x12,           //Report ID 18
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x28,           //   Logical Maximum (40)
					0x35, 0x01,           //   Physical Minimum (1)
					0x45, 0x28,           //   Physical Maximum (40)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x23,           //  Usage (Parameter Block Offset)
					0x15, 0x00,           //   Logical Minimum (0)
					0x25, 0x03,           //   Logical Maximum (3)
					0x35, 0x00,           //   Physical Minimum (0)
					0x45, 0x03,           //   Physical Maximum (3)
					0x75, 0x04,           //   Report Size (4)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x58,           //  Usage (Type Specific Block Off...)
					0xA1, 0x02,           //  Collection Datalink (Logical)
					0x0B, 0x01, 0, 0x0A, 0,  //    Usage (Ordinals: Instance 1)
					0x0B, 0x02, 0, 0x0A, 0,  //    Usage (Ordinals: Instance 2)
					0x75, 0x02,           //     Report Size (2)
					0x95, 0x02,           //     Report Count (2)
					0x91, 0x02,           //     Output (Data,Var,Abs)
					0xC0,                 //  End Collection Datalink (Logical)
					0x16, 0xF0, 0xD8,       //  Logical Minimum (-10000)
					0x26, 0x10, 0x27,       //  Logical Maximum (10000)
					0x36, 0xF0, 0xD8,       //  Physical Minimum (-10000)
					0x46, 0x10, 0x27,       //  Physical Maximum (10000)
					0x09, 0x60,           //  Usage (CP Offset)
					0x75, 0x10,           //   Report Size (16)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x36, 0xF0, 0xD8,       //  Physical Minimum (-10000)
					0x46, 0x10, 0x27,       //  Physical Maximum (10000)
					0x09, 0x61,           //  Usage (Positive Coefficient)
					0x09, 0x62,           //  Usage (Negative Coefficient)
					0x95, 0x02,           //   Report Count (2)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x16, 0x00, 0x00,       //   Logical Minimum (0)
					0x26, 0x10, 0x27,       //   Logical Maximum (10000)
					0x36, 0x00, 0x00,       //   Physical Minimum (0)
					0x46, 0x10, 0x27,       //   Physical Maximum (10000)
					0x09, 0x63,           //  Usage (Positive Saturation)
					0x09, 0x64,           //  Usage (Negative Saturation)
					0x75, 0x10,           //   Report Size (16)
					0x95, 0x02,           //   Report Count (2)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x65,           //  Usage (Dead Band)
					0x46, 0x10, 0x27,       //   Physical Maximum (10000)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					// SetPeriodicReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x6E,           //Usage (Set Periodic Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x04,           //Report ID 4
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x28,           //   Logical Maximum (40)
					0x35, 0x01,           //   Physical Minimum (1)
					0x45, 0x28,           //   Physical Maximum (40)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x70,           //  Usage (Magnitude)
					0x16, 0x00, 0x00,     //   Logical Minimum (0)
					0x26, 0x10, 0x27,     //   Logical Maximum (10000)
					0x36, 0x00, 0x00,     //   Physical Minimum (0)
					0x46, 0x10, 0x27,     //   Physical Maximum (10000)
					0x75, 0x10,           //   Report Size (16)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x6F,           //  Usage (Offset)
					0x16, 0xF0, 0xD8,     //   Logical Minimum (-10000)
					0x26, 0x10, 0x27,     //   Logical Maximum (10000)
					0x36, 0xF0, 0xD8,     //   Physical Minimum (-10000)
					0x46, 0x10, 0x27,     //   Physical Maximum (10000)
					0x95, 0x01,           //   Report Count (1)
					0x75, 0x10,           //   Report Size (16)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x71,           //  Usage (Phase)
					0x66, 0x14, 0x00,     //   Unit (14h) (Eng Rotation, Degrees)
					0x55, 0xFE,           //   Unit Exponent (FEh) (X10^-2)
					0x15, 0x00,           //   Logical Minimum (0)
					0x27, 0x9F, 0x8C, 0, 0, //   Logical Maximum (35999)
					0x35, 0x00,           //   Physical Minimum (0)
					0x47, 0x9F, 0x8C, 0, 0, //   Physical Maximum (35999)
					0x75, 0x10,           //   Report Size (16)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x72,           //  Usage (Period)
					0x15, 0x00,           //   Logical Minimum (0)
					0x27, 0xFF, 0x7F, 0, 0, //   Logical Maximum (32K)
					0x35, 0x00,           //   Physical Minimum (0)
					0x47, 0xFF, 0x7F, 0, 0, //   Physical Maximum (32K)
					0x66, 0x03, 0x10,     //   Unit (1003h) (English Linear, Seconds)
					0x55, 0xFD,           //   Unit Exponent (FDh) (X10^-3 ==> Milisecond)
					0x75, 0x20,           //   Report Size (32)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x66, 0x00, 0x00,     //  Unit (0)
					0x55, 0x00,           //  Unit Exponent (0)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					// SetConstantForceReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x73,           //Usage (Set Constant Force Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x05,           // Report ID 5
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x28,           //   Logical Maximum (40)
					0x35, 0x01,           //   Physical Minimum (1)
					0x45, 0x28,           //   Physical Maximum (40)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x70,           //  Usage (Magnitude)
					0x16, 0xF0, 0xD8,     //   Logical Minimum (-10000)
					0x26, 0x10, 0x27,     //   Logical Maximum (10000)
					0x36, 0xF0, 0xD8,     //   Physical Minimum (-10000)
					0x46, 0x10, 0x27,     //   Physical Maximum (10000)
					0x75, 0x10,           //   Report Size (16)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					// SetRampForceReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x74,           //Usage (Set Ramp Force Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x06,           // Report ID 6
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x28,           //   Logical Maximum (40)
					0x35, 0x01,           //   Physical Minimum (1)
					0x45, 0x28,           //   Physical Maximum (40)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x75,           //  Usage (Ramp Start)
					0x09, 0x76,           //  Usage (Ramp End)
					0x16, 0xF0, 0xD8,     //   Logical Minimum (-10000)
					0x26, 0x10, 0x27,     //   Logical Maximum (10000)
					0x36, 0xF0, 0xD8,     //   Physical Minimum (-10000)
					0x46, 0x10, 0x27,     //   Physical Maximum (10000)
					0x75, 0x10,           //   Report Size (16)
					0x95, 0x02,           //   Report Count (2)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					// CustomForceDataReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x68,           //Usage (Custom Force Data Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x07,           // Report ID 7
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x28,           //   Logical Maximum (40)
					0x35, 0x01,           //   Physical Minimum (1)
					0x45, 0x28,           //   Physical Maximum (40)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x6C,           //  Usage (Custom Force Data Offset)
					0x15, 0x00,           //   Logical Minimum (0)
					0x26, 0x10, 0x27,     //   Logical Maximum (10000)
					0x35, 0x00,           //   Physical Minimum (0)
					0x46, 0x10, 0x27,     //   Physical Maximum (10000)
					0x75, 0x10,           //   Report Size (16)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x69,           //  Usage (Custom Force Data)
					0x15, 0x81,           //   Logical Minimum (-127)
					0x25, 0x7F,           //   Logical Maximum (127)
					0x35, 0x00,           //   Physical Minimum (0)
					0x46, 0xFF, 0x00,     //   Physical Maximum (255)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x0C,           //   Report Count (12)
					0x92, 0x02, 0x01,     //   Output (Variable, Buffered)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					// DownloadForceSample
					0x05, 0x0F,           /*Usage Page (Physical Interface)*/
					0x09, 0x66,           //Usage (Download Force Sample)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x08,           //Report ID 8
					0x05, 0x01,           //  Usage Page (Generic Desktop)
					0x09, 0x30,           //    Usage (X)
					0x09, 0x31,           //    Usage (Y)
					0x15, 0x81,           //     Logical Minimum (-127)
					0x25, 0x7F,           //     Logical Maximum (127)
					0x35, 0x00,           //     Physical Minimum (0)
					0x46, 0xFF, 0x00,     //     Physical Maximum (255)
					0x75, 0x08,           //     Report Size (8)
					0x95, 0x02,           //     Report Count (2)
					0x91, 0x02,           //     Output (Data,Var,Abs)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					// EffectOperationReport
					0x05, 0x0F,           //Usage Page (Physical Interface)
					0x09, 0x77,           //Usage (Effect Operation Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x0A,          //Report ID 10
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x28,           //   Logical Maximum (40)
					0x35, 0x01,           //   Physical Minimum (1)
					0x45, 0x28,           //   Physical Maximum (40)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x78,           //  Usage (Effect Operation)
					0xA1, 0x02,           //  Collection Datalink (Logical)
					0x09, 0x79,           //    Usage (Op Effect Start)
					0x09, 0x7A,           //    Usage (Op Effect Start Solo)
					0x09, 0x7B,           //    Usage (Op Effect Stop)
					0x15, 0x01,           //     Logical Minimum (1)
					0x25, 0x03,           //     Logical Maximum (3)
					0x75, 0x08,           //     Report Size (8)
					0x95, 0x01,           //     Report Count (1)
					0x91, 0x00,           //     Output (Data)
					0xC0,                 //  End Collection Datalink (Logical)
					0x09, 0x7C,           //  Usage (Loop Count)
					0x15, 0x00,           //   Logical Minimum (0)
					0x26, 0xFF, 0x00,     //   Logical Maximum (255)
					0x35, 0x00,           //   Physical Minimum (0)
					0x46, 0xFF, 0x00,     //   Physical Maximum (255)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					// PIDBlockFreeReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x90,           //Usage (PID Block Free Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x0B,           // Report ID 11
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x28,           //   Logical Maximum (40)
					0x35, 0x01,           //   Physical Minimum (1)
					0x45, 0x28,           //   Physical Maximum (40)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					//PIDDeviceControl
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x96,           //Usage (PID Device Control)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x0C,           // Report ID 12
					0x09, 0x97,           //  Usage (DC Enable Actuators)
					0x09, 0x98,           //  Usage (DC Disable Actuators)
					0x09, 0x99,           //  Usage (DC Stop All Effects)
					0x09, 0x9A,           //  Usage (DC Device Reset)
					0x09, 0x9B,           //  Usage (DC Device Pause)
					0x09, 0x9C,           //  Usage (DC Device Continue)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x06,           //   Logical Maximum (6)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					// DeviceGainReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x7D,           //Usage (Device Gain Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x0D,           //Report ID 13
					0x09, 0x7E,           //  Usage (Device Gain)
					0x15, 0x00,           //   Logical Minimum (0)
					0x26, 0xFF, 0x00,     //   Logical Maximum (255)
					0x35, 0x00,           //   Physical Minimum (0)
					0x46, 0x10, 0x27,     //   Physical Maximum (10000)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0xC0,                 //End Collection Datalink (Logical) (OK)

					//SetCustomForceReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0x6B,           //Usage (Set Custom Force Report)
					0xA1, 0x02,           //Collection Datalink (Logical)
					0x85, 0x0E,           // Report ID 14
					0x09, 0x22,           //  Usage (Effect Block Index)
					0x15, 0x01,           //   Logical Minimum (1)
					0x25, 0x28,           //   Logical Maximum (40)
					0x35, 0x01,           //   Physical Minimum (1)
					0x45, 0x28,           //   Physical Maximum (40)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x6D,           //  Usage (Sample Count)
					0x15, 0x00,           //   Logical Minimum (0)
					0x26, 0xFF, 0x00,     //   Logical Maximum (255)
					0x35, 0x00,           //   Physical Minimum (0)
					0x46, 0xFF, 0x00,     //   Physical Maximum (255)
					0x75, 0x08,           //   Report Size (8)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x09, 0x51,           //  Usage (Sample Period)
					0x66, 0x03, 0x10,     //   Unit 4099
					0x55, 0xFD,           //   Unit (Exponent 253)
					0x15, 0x00,           //   Logical Minimum (0)
					0x26, 0xFF, 0x7F,     //   Logical Maximum (32767)
					0x35, 0x00,           //   Physical Minimum (0)
					0x46, 0xFF, 0x7F,     //   Physical Maximum (32767)
					0x75, 0x10,           //   Report Size (16)
					0x95, 0x01,           //   Report Count (1)
					0x91, 0x02,           //   Output (Data,Var,Abs)
					0x55, 0x00,           //   Unit (Exponent 0)
					0x66, 0x00, 0x00,     //   Unit 0
					0xC0,                 //End Collection Datalink (Logical) (OK)

					//=========================================FeatureReport======================================//

					//CreateNewEffectReport
					0x05, 0x0F,          // USAGE_PAGE (Physical Interface)
					0x09, 0xAB, // USAGE (Create New Effect Report)
					0xA1, 0x02, // COLLECTION (Logical)
					0x85, 0x13, // REPORT_ID (19)
					0x09, 0x25, // USAGE (Effect Type)
					0xA1, 0x02, // COLLECTION (Logical)
					0x09, 0x26, // USAGE (26)
					0x09, 0x27, // USAGE (27)
					0x09, 0x30, // USAGE (30)
					0x09, 0x31, // USAGE (31)
					0x09, 0x32, // USAGE (32)
					0x09, 0x33, // USAGE (33)
					0x09, 0x34, // USAGE (34)
					0x09, 0x40, // USAGE (40)
					0x09, 0x41, // USAGE (41)
					0x09, 0x42, // USAGE (42)
					0x09, 0x43, // USAGE (43)
					0x09, 0x28, // USAGE (28)
					0x25, 0x0C, // LOGICAL_MAXIMUM (0C)
					0x15, 0x01, // LOGICAL_MINIMUM (01)
					0x35, 0x01, // PHYSICAL_MINIMUM (01)
					0x45, 0x0C, // PHYSICAL_MAXIMUM (0C)
					0x75, 0x08, // REPORT_SIZE (08)
					0x95, 0x01, // REPORT_COUNT (01)
					0xB1, 0x00, // FEATURE (Data)
					0xC0, // END COLLECTION ()
					0x05, 0x01, // USAGE_PAGE (Generic Desktop)
					0x09, 0x3B, // USAGE (Byte Count)
					0x15, 0x00, // LOGICAL_MINIMUM (00)
					0x26, 0xFF, 0x01, // LOGICAL_MAXIMUM (511)
					0x35, 0x00, // PHYSICAL_MINIMUM (00)
					0x46, 0xFF, 0x01, // PHYSICAL_MAXIMUM (511)
					0x75, 0x0A, // REPORT_SIZE (0A)
					0x95, 0x01, // REPORT_COUNT (01)
					0xB1, 0x02, // FEATURE (Data,Var,Abs)
					0x75, 0x06, // REPORT_SIZE (06)
					0xB1, 0x01, // FEATURE (Constant,Ary,Abs)
					0xC0, // END COLLECTION ()

					// PIDBlockLoadReport
					0x05, 0x0F, // USAGE_PAGE (Physical Interface)
					0x09, 0x89, // USAGE (PID Block Load Report)
					0xA1, 0x02, // COLLECTION (Logical)
					0x85, 0x14, // REPORT_ID (20)
					0x09, 0x22, // USAGE (Effect Block Index)
					0x25, 0x28, // LOGICAL_MAXIMUM (28)
					0x15, 0x01, // LOGICAL_MINIMUM (01)
					0x35, 0x01, // PHYSICAL_MINIMUM (01)
					0x45, 0x28, // PHYSICAL_MAXIMUM (28)
					0x75, 0x08, // REPORT_SIZE (08)
					0x95, 0x01, // REPORT_COUNT (01)
					0xB1, 0x02, // FEATURE (Data,Var,Abs)
					0x09, 0x8B, // USAGE (Block Load Status)
					0xA1, 0x02, // COLLECTION (Logical)
					0x09, 0x8C, // USAGE (Block Load Success)
					0x09, 0x8D, // USAGE (Block Load Full)
					0x09, 0x8E, // USAGE (Block Load Error)
					0x25, 0x03, // LOGICAL_MAXIMUM (03)
					0x15, 0x01, // LOGICAL_MINIMUM (01)
					0x35, 0x01, // PHYSICAL_MINIMUM (01)
					0x45, 0x03, // PHYSICAL_MAXIMUM (03)
					0x75, 0x08, // REPORT_SIZE (08)
					0x95, 0x01, // REPORT_COUNT (01)
					0xB1, 0x00, // FEATURE (Data)
					0xC0, // END COLLECTION ()
					0x09, 0xAC, // USAGE (RAM Pool Available)
					0x15, 0x00, // LOGICAL_MINIMUM (00)
					0x27, 0xFF, 0xFF, 0x00, 0x00, // LOGICAL_MAXIMUM (00 00 FF FF)
					0x35, 0x00, // PHYSICAL_MINIMUM (00)
					0x47, 0xFF, 0xFF, 0x00, 0x00, // PHYSICAL_MAXIMUM (00 00 FF FF)
					0x75, 0x10, // REPORT_SIZE (10)
					0x95, 0x01, // REPORT_COUNT (01)
					0xB1, 0x02, // FEATURE (Data)
					0xC0, // END COLLECTION ()

					// PIDPoolReport
					0x05, 0x0F, // USAGE_PAGE (Physical Interface)
					0x09, 0x7F, // USAGE (PID Pool Report)
					0xA1, 0x02, // COLLECTION (Logical)
					0x85, 0x15, // REPORT_ID (21)
					0x09, 0x80, // USAGE (RAM Pool Size)
					0x75, 0x10, // REPORT_SIZE (10)
					0x95, 0x01, // REPORT_COUNT (01)
					0x15, 0x00, // LOGICAL_MINIMUM (00)
					0x35, 0x00, // PHYSICAL_MINIMUM (00)
					0x27, 0xFF, 0xFF, 0x00, 0x00, // LOGICAL_MAXIMUM (00 00 FF FF)
					0x47, 0xFF, 0xFF, 0x00, 0x00, // PHYSICAL_MAXIMUM (00 00 FF FF)
					0xB1, 0x02, // FEATURE (Data,Var,Abs)
					0x09, 0x83, // USAGE (Simultaneous Effects Max)
					0x26, 0xFF, 0x00, // LOGICAL_MAXIMUM (00 FF)
					0x46, 0xFF, 0x00, // PHYSICAL_MAXIMUM (00 FF)
					0x75, 0x08, // REPORT_SIZE (08)
					0x95, 0x01, // REPORT_COUNT (01)
					0xB1, 0x02, // FEATURE (Data,Var,Abs)
					0x09, 0xA9, // USAGE (Device Managed Pool)
					0x09, 0xAA, // USAGE (Shared Parameter Blocks)
					0x75, 0x01, // REPORT_SIZE (01)
					0x95, 0x02, // REPORT_COUNT (02)
					0x15, 0x00, // LOGICAL_MINIMUM (00)
					0x25, 0x01, // LOGICAL_MAXIMUM (01)
					0x35, 0x00, // PHYSICAL_MINIMUM (00)
					0x45, 0x01, // PHYSICAL_MAXIMUM (01)
					0xB1, 0x02, // FEATURE (Data,Var,Abs)
					0x75, 0x06, // REPORT_SIZE (06)
					0x95, 0x01, // REPORT_COUNT (01)
					0xB1, 0x03, // FEATURE ( Cnst,Var,Abs)
					0xC0, // END COLLECTION ()

					0xC0,   /* End Collection (Application - Joystick) */
};

/* Compile-time guard: fires if HID_MOUSE_REPORT_DESC_SIZE in usbd_hid.h
 * doesn't match the actual byte count above.  If the build fails here,
 * update the define to sizeof(HID_MOUSE_ReportDesc). */
_Static_assert(sizeof(HID_MOUSE_ReportDesc) == HID_MOUSE_REPORT_DESC_SIZE,
               "HID_MOUSE_REPORT_DESC_SIZE in usbd_hid.h does not match "
               "the actual descriptor byte count — update the define!");

/* ---------------------------------------------------------------------------
 * USBD_HID_PatchDescSizes
 *
 * Call this BEFORE MX_USB_DEVICE_Init().  It writes the true report descriptor
 * byte count into the wItemLength fields of USBD_HID_CfgDesc (bytes 25-26)
 * and USBD_HID_Desc (bytes 7-8) so the host receives the correct size during
 * enumeration.  Without this, HID_MOUSE_REPORT_DESC_SIZE being wrong causes
 * Windows to get a descriptor padded with 0x00 bytes it can't parse.
 * --------------------------------------------------------------------------- */
void USBD_HID_PatchDescSizes(void)
{
    uint16_t sz = (uint16_t)sizeof(HID_MOUSE_ReportDesc);
    /* Config descriptor: HID descriptor wItemLength at bytes 25-26 */
    USBD_HID_CfgDesc[25] = (uint8_t)(sz & 0xFFU);
    USBD_HID_CfgDesc[26] = (uint8_t)((sz >> 8U) & 0xFFU);
    /* Standalone HID descriptor: wItemLength at bytes 7-8 */
    USBD_HID_Desc[7]     = (uint8_t)(sz & 0xFFU);
    USBD_HID_Desc[8]     = (uint8_t)((sz >> 8U) & 0xFFU);
}

static uint8_t HIDInEpAdd = HID_EPIN_ADDR;

/**
  * @}
  */

/** @defgroup USBD_HID_Private_Functions
  * @{
  */

/**
  * @brief  USBD_HID_Init
  *         Initialize the HID interface
  * @param  pdev: device instance
  * @param  cfgidx: Configuration index
  * @retval status
  */
static uint8_t USBD_HID_Init(USBD_HandleTypeDef *pdev, uint8_t cfgidx)
{
  UNUSED(cfgidx);

  USBD_HID_HandleTypeDef *hhid;

  hhid = (USBD_HID_HandleTypeDef *)USBD_malloc(sizeof(USBD_HID_HandleTypeDef));

  if (hhid == NULL)
  {
    pdev->pClassDataCmsit[pdev->classId] = NULL;
    return (uint8_t)USBD_EMEM;
  }

  pdev->pClassDataCmsit[pdev->classId] = (void *)hhid;
  pdev->pClassData = pdev->pClassDataCmsit[pdev->classId];

#ifdef USE_USBD_COMPOSITE
  /* Get the Endpoints addresses allocated for this class instance */
  HIDInEpAdd  = USBD_CoreGetEPAdd(pdev, USBD_EP_IN, USBD_EP_TYPE_INTR, (uint8_t)pdev->classId);
#endif /* USE_USBD_COMPOSITE */

  if (pdev->dev_speed == USBD_SPEED_HIGH)
  {
    pdev->ep_in[HIDInEpAdd & 0xFU].bInterval = HID_HS_BINTERVAL;
  }
  else   /* LOW and FULL-speed endpoints */
  {
    pdev->ep_in[HIDInEpAdd & 0xFU].bInterval = HID_FS_BINTERVAL;
  }

  /* Open EP IN */
  (void)USBD_LL_OpenEP(pdev, HIDInEpAdd, USBD_EP_TYPE_INTR, HID_EPIN_SIZE);
  pdev->ep_in[HIDInEpAdd & 0xFU].is_used = 1U;

  /* Open EP OUT for host→device FFB output reports */
  (void)USBD_LL_OpenEP(pdev, HID_EPOUT_ADDR, USBD_EP_TYPE_INTR, HID_EPOUT_SIZE);
  pdev->ep_out[HID_EPOUT_ADDR & 0xFU].is_used = 1U;

  /* Arm the first receive */
  (void)USBD_LL_PrepareReceive(pdev, HID_EPOUT_ADDR, hhid->Report_buf, HID_EPOUT_SIZE);

  hhid->state = USBD_HID_IDLE;

  return (uint8_t)USBD_OK;
}

/**
  * @brief  USBD_HID_DeInit
  *         DeInitialize the HID layer
  * @param  pdev: device instance
  * @param  cfgidx: Configuration index
  * @retval status
  */
static uint8_t USBD_HID_DeInit(USBD_HandleTypeDef *pdev, uint8_t cfgidx)
{
  UNUSED(cfgidx);

#ifdef USE_USBD_COMPOSITE
  /* Get the Endpoints addresses allocated for this class instance */
  HIDInEpAdd  = USBD_CoreGetEPAdd(pdev, USBD_EP_IN, USBD_EP_TYPE_INTR, (uint8_t)pdev->classId);
#endif /* USE_USBD_COMPOSITE */

  /* Close HID EPs */
  (void)USBD_LL_CloseEP(pdev, HIDInEpAdd);
  pdev->ep_in[HIDInEpAdd & 0xFU].is_used = 0U;
  pdev->ep_in[HIDInEpAdd & 0xFU].bInterval = 0U;

  (void)USBD_LL_CloseEP(pdev, HID_EPOUT_ADDR);
  pdev->ep_out[HID_EPOUT_ADDR & 0xFU].is_used = 0U;

  /* Free allocated memory */
  if (pdev->pClassDataCmsit[pdev->classId] != NULL)
  {
    (void)USBD_free(pdev->pClassDataCmsit[pdev->classId]);
    pdev->pClassDataCmsit[pdev->classId] = NULL;
  }

  return (uint8_t)USBD_OK;
}

/**
  * @brief  USBD_HID_Setup
  *         Handle the HID specific requests
  * @param  pdev: instance
  * @param  req: usb requests
  * @retval status
  */
static uint8_t USBD_HID_Setup(USBD_HandleTypeDef *pdev, USBD_SetupReqTypedef *req)
{
  USBD_HID_HandleTypeDef *hhid = (USBD_HID_HandleTypeDef *)pdev->pClassDataCmsit[pdev->classId];
  USBD_StatusTypeDef ret = USBD_OK;
  uint16_t len;
  uint8_t *pbuf;
  uint16_t status_info = 0U;

  if (hhid == NULL)
  {
    return (uint8_t)USBD_FAIL;
  }

  switch (req->bmRequest & USB_REQ_TYPE_MASK)
  {
    case USB_REQ_TYPE_CLASS :
      switch (req->bRequest)
      {
        case USBD_HID_REQ_SET_PROTOCOL:
          hhid->Protocol = (uint8_t)(req->wValue);
          break;

        case USBD_HID_REQ_GET_PROTOCOL:
          (void)USBD_CtlSendData(pdev, (uint8_t *)&hhid->Protocol, 1U);
          break;

        case USBD_HID_REQ_SET_IDLE:
          hhid->IdleState = (uint8_t)(req->wValue >> 8);
          break;

        case USBD_HID_REQ_GET_IDLE:
          (void)USBD_CtlSendData(pdev, (uint8_t *)&hhid->IdleState, 1U);
          break;

        case USBD_HID_REQ_SET_REPORT:
			{
				uint16_t len = req->wLength;

				setRep++;

				if (len == 0U)
				{
					(void)USBD_CtlSendStatus(pdev);
				}
				else
				{
					uint32_t rxlen = (uint32_t)len;

					if (rxlen > HID_EPOUT_SIZE)
					{
						rxlen = HID_EPOUT_SIZE;
					}

					/* Save this for EP0_RxReady so we know which report is arriving over EP0 */
					hid_set_report_wvalue = req->wValue;

					/* Prepare to receive the payload (e.g., the 0x13 Create Effect payload) */
					(void)USBD_CtlPrepareRx(pdev, hhid->Report_buf, rxlen);
				}
				break;
			}

        case USBD_HID_REQ_GET_REPORT:
			{
				uint8_t report_type = (uint8_t)(req->wValue >> 8);
				uint8_t report_id   = (uint8_t)(req->wValue & 0xFF);

				getRep++;
				last_get_report_id   = report_id;
				last_get_report_type = report_type;

				if (report_type == 0x03) // 0x03 = FEATURE_REPORT
				{
					if (report_id == 0x15)  // PID Pool
					{
						// Must be exactly 5 bytes to match descriptor:
						// ID(1) + RAM(2) + MaxEffects(1) + Flags(1)
						static uint8_t pool[5] = {
							0x15,           // Report ID
							0xFF, 0xFF,     // RAM Pool Size = 65535 (unlimited)
							MAX_EFFECTS,    // Maximum simultaneous effects (16)
							0x00            // Host managed pool (bit0=0), not shared (bit1=0)
						};
						(void)USBD_CtlSendData(pdev, pool, sizeof(pool));
					}
					else if (report_id == 0x14)  // PID Block Load
					{
						// Must be exactly 5 bytes:
						// ID(1) + EffectIndex(1) + Status(1) + RAM_Free(2)
						static uint8_t load[5];

						load[0] = 0x14;             // Report ID
						load[1] = next_effect_id;   // The ID assigned during the last 0x13 SET_REPORT
						load[2] = 0x01;             // 1 = Success
						load[3] = 0x00;             // RAM Available LSB
						load[4] = 0x20;             // RAM Available MSB

						(void)USBD_CtlSendData(pdev, load, sizeof(load));
						// DO NOT increment next_effect_id here!
					}
					else
					{
						// Send empty data matching the host's requested length to prevent USB stalls
						static uint8_t empty[64] = {0};
						empty[0] = report_id;
						(void)USBD_CtlSendData(pdev, empty, req->wLength);
					}
				}
				break;
			}

        case 0x15:  // PID Pool
			{
				// Total size: 5 bytes
				// Byte 0: Report ID (0x15)
				// Byte 1-2: RAM Pool Size (0x2000 = 8192 bytes)
				// Byte 3: Max Simultaneous Effects (16)
				// Byte 4: Flags (Bit 0: Device Managed, Bit 1: Shared, Bits 2-7: Padding)

				static uint8_t pool[5];
				pool[0] = 0x15;
				pool[1] = 0x00; // RAM Size LSB (Low byte of 0x2000)
				pool[2] = 0x20; // RAM Size MSB (High byte of 0x2000)
				pool[3] = MAX_EFFECTS; // Usually 16 (0x10)
				pool[4] = 0x01; // Bit 0 set (Device Managed Pool = Yes), Bit 1 (Shared = No)

				(void)USBD_CtlSendData(pdev, pool, sizeof(pool));
				break;
			}

        default:
          USBD_CtlError(pdev, req);
          ret = USBD_FAIL;
          break;
      }
      break;
    case USB_REQ_TYPE_STANDARD:
      switch (req->bRequest)
      {
        case USB_REQ_GET_STATUS:
          if (pdev->dev_state == USBD_STATE_CONFIGURED)
          {
            (void)USBD_CtlSendData(pdev, (uint8_t *)&status_info, 2U);
          }
          else
          {
            USBD_CtlError(pdev, req);
            ret = USBD_FAIL;
          }
          break;

        case USB_REQ_GET_DESCRIPTOR:
          if ((req->wValue >> 8) == HID_REPORT_DESC)
          {
            len = MIN((uint16_t)sizeof(HID_MOUSE_ReportDesc), req->wLength);
            pbuf = HID_MOUSE_ReportDesc;
          }
          else if ((req->wValue >> 8) == HID_DESCRIPTOR_TYPE)
          {
            pbuf = USBD_HID_Desc;
            len = MIN(USB_HID_DESC_SIZ, req->wLength);
          }
          else
          {
            USBD_CtlError(pdev, req);
            ret = USBD_FAIL;
            break;
          }
          (void)USBD_CtlSendData(pdev, pbuf, len);
          break;

        case USB_REQ_GET_INTERFACE :
          if (pdev->dev_state == USBD_STATE_CONFIGURED)
          {
            (void)USBD_CtlSendData(pdev, (uint8_t *)&hhid->AltSetting, 1U);
          }
          else
          {
            USBD_CtlError(pdev, req);
            ret = USBD_FAIL;
          }
          break;

        case USB_REQ_SET_INTERFACE:
          if (pdev->dev_state == USBD_STATE_CONFIGURED)
          {
            hhid->AltSetting = (uint8_t)(req->wValue);
          }
          else
          {
            USBD_CtlError(pdev, req);
            ret = USBD_FAIL;
          }
          break;

        case USB_REQ_CLEAR_FEATURE:
          break;

        default:
          USBD_CtlError(pdev, req);
          ret = USBD_FAIL;
          break;
      }
      break;

    default:
      USBD_CtlError(pdev, req);
      ret = USBD_FAIL;
      break;
  }

  return (uint8_t)ret;
}


/**
  * @brief  USBD_HID_SendReport
  *         Send HID Report
  * @param  pdev: device instance
  * @param  buff: pointer to report
  * @param  ClassId: The Class ID
  * @retval status
  */
#ifdef USE_USBD_COMPOSITE
uint8_t USBD_HID_SendReport(USBD_HandleTypeDef *pdev, uint8_t *report, uint16_t len, uint8_t ClassId)
{
  USBD_HID_HandleTypeDef *hhid = (USBD_HID_HandleTypeDef *)pdev->pClassDataCmsit[ClassId];
#else
uint8_t USBD_HID_SendReport(USBD_HandleTypeDef *pdev, uint8_t *report, uint16_t len)
{
  USBD_HID_HandleTypeDef *hhid = (USBD_HID_HandleTypeDef *)pdev->pClassDataCmsit[pdev->classId];
#endif /* USE_USBD_COMPOSITE */

  if (hhid == NULL)
  {
    return (uint8_t)USBD_FAIL;
  }

#ifdef USE_USBD_COMPOSITE
  /* Get the Endpoints addresses allocated for this class instance */
  HIDInEpAdd = USBD_CoreGetEPAdd(pdev, USBD_EP_IN, USBD_EP_TYPE_INTR, ClassId);
#endif /* USE_USBD_COMPOSITE */

  if (pdev->dev_state == USBD_STATE_CONFIGURED)
  {
    if (hhid->state == USBD_HID_IDLE)
    {
      hhid->state = USBD_HID_BUSY;
      (void)USBD_LL_Transmit(pdev, HIDInEpAdd, report, len);
    }
  }

  return (uint8_t)USBD_OK;
}

/**
  * @brief  USBD_HID_GetPollingInterval
  *         return polling interval from endpoint descriptor
  * @param  pdev: device instance
  * @retval polling interval
  */
uint32_t USBD_HID_GetPollingInterval(USBD_HandleTypeDef *pdev)
{
  uint32_t polling_interval;

  /* HIGH-speed endpoints */
  if (pdev->dev_speed == USBD_SPEED_HIGH)
  {
    /* Sets the data transfer polling interval for high speed transfers.
     Values between 1..16 are allowed. Values correspond to interval
     of 2 ^ (bInterval-1). This option (8 ms, corresponds to HID_HS_BINTERVAL */
    polling_interval = (((1U << (HID_HS_BINTERVAL - 1U))) / 8U);
  }
  else   /* LOW and FULL-speed endpoints */
  {
    /* Sets the data transfer polling interval for low and full
    speed transfers */
    polling_interval =  HID_FS_BINTERVAL;
  }

  return ((uint32_t)(polling_interval));
}

#ifndef USE_USBD_COMPOSITE
/**
  * @brief  USBD_HID_GetCfgFSDesc
  *         return FS configuration descriptor
  * @param  speed : current device speed
  * @param  length : pointer data length
  * @retval pointer to descriptor buffer
  */
static uint8_t *USBD_HID_GetFSCfgDesc(uint16_t *length)
{
  USBD_EpDescTypeDef *pEpDesc = USBD_GetEpDesc(USBD_HID_CfgDesc, HID_EPIN_ADDR);

  if (pEpDesc != NULL)
  {
    pEpDesc->bInterval = HID_FS_BINTERVAL;
  }

  *length = (uint16_t)sizeof(USBD_HID_CfgDesc);
  return USBD_HID_CfgDesc;
}

/**
  * @brief  USBD_HID_GetCfgHSDesc
  *         return HS configuration descriptor
  * @param  speed : current device speed
  * @param  length : pointer data length
  * @retval pointer to descriptor buffer
  */
static uint8_t *USBD_HID_GetHSCfgDesc(uint16_t *length)
{
  USBD_EpDescTypeDef *pEpDesc = USBD_GetEpDesc(USBD_HID_CfgDesc, HID_EPIN_ADDR);

  if (pEpDesc != NULL)
  {
    pEpDesc->bInterval = HID_HS_BINTERVAL;
  }

  *length = (uint16_t)sizeof(USBD_HID_CfgDesc);
  return USBD_HID_CfgDesc;
}

/**
  * @brief  USBD_HID_GetOtherSpeedCfgDesc
  *         return other speed configuration descriptor
  * @param  speed : current device speed
  * @param  length : pointer data length
  * @retval pointer to descriptor buffer
  */
static uint8_t *USBD_HID_GetOtherSpeedCfgDesc(uint16_t *length)
{
  USBD_EpDescTypeDef *pEpDesc = USBD_GetEpDesc(USBD_HID_CfgDesc, HID_EPIN_ADDR);

  if (pEpDesc != NULL)
  {
    pEpDesc->bInterval = HID_FS_BINTERVAL;
  }

  *length = (uint16_t)sizeof(USBD_HID_CfgDesc);
  return USBD_HID_CfgDesc;
}
#endif /* USE_USBD_COMPOSITE  */

/**
  * @brief  USBD_HID_DataIn
  *         handle data IN Stage
  * @param  pdev: device instance
  * @param  epnum: endpoint index
  * @retval status
  */
static uint8_t USBD_HID_DataIn(USBD_HandleTypeDef *pdev, uint8_t epnum)
{
  UNUSED(epnum);
  /* Ensure that the FIFO is empty before a new transfer, this condition could
  be caused by  a new transfer before the end of the previous transfer */
  ((USBD_HID_HandleTypeDef *)pdev->pClassDataCmsit[pdev->classId])->state = USBD_HID_IDLE;

  return (uint8_t)USBD_OK;
}

#ifndef USE_USBD_COMPOSITE
/**
  * @brief  DeviceQualifierDescriptor
  *         return Device Qualifier descriptor
  * @param  length : pointer data length
  * @retval pointer to descriptor buffer
  */
static uint8_t *USBD_HID_GetDeviceQualifierDesc(uint16_t *length)
{
  *length = (uint16_t)sizeof(USBD_HID_DeviceQualifierDesc);

  return USBD_HID_DeviceQualifierDesc;
}
#endif /* USE_USBD_COMPOSITE  */

static uint8_t USBD_HID_EP0_RxReady(USBD_HandleTypeDef *pdev)
{

	ep0_count++;

	USBD_HID_HandleTypeDef *hhid = (USBD_HID_HandleTypeDef *)pdev->pClassDataCmsit[pdev->classId];

    if (hhid == NULL) return (uint8_t)USBD_FAIL;

    // Use the actual received count from the endpoint
    uint32_t n = USBD_GetRxCount(pdev, 0x00U);
    if (n > HID_EPOUT_SIZE) n = HID_EPOUT_SIZE;

    // Normalize the payload into your FFB_report buffer
    // This handles cases where Windows omits the Report ID in the data phase
    hid_normalize_set_report_payload((uint8_t *)FFB_report, hhid->Report_buf, n, hid_set_report_wvalue);

    // 1. Handle Feature Report 0x13 (Create New Effect)
    // We MUST increment the ID here so that the subsequent GET_REPORT(0x14)
    // returns the ID the game just "created".
    if (FFB_report[0] == 0x13U)
    {
        // Simple circular allocation
        if (next_effect_id < 16U)
        {
            next_effect_id++;
        }
        else
        {
            next_effect_id = 1U;
        }
    }

    // 2. Handle PID Device Control (0x0C)
    // Note: While 0x0C is usually an Output Report (sent via Interrupt OUT),
    // some hosts may send it via SET_REPORT on EP0 during init.
    if (FFB_report[0] == 0x0CU)
    {
        uint8_t control_code = FFB_report[1];
        if (control_code == 0x01U)      // Enable Actuators
            actuators_enabled = 1U;
        else if (control_code == 0x02U) // Disable Actuators
            actuators_enabled = 0U;
        else if (control_code == 0x04U) // Device Reset
            next_effect_id = 0U;        // Reset the allocator
    }

    /* Copy first 8 bytes to debug snapshot */
    for (int i = 0; i < 8; i++)
    {
        ep0_report[i] = FFB_report[i];
    }

    // Signal main loop that a control-plane update occurred
    FFB_updated = 1U;

    return (uint8_t)USBD_OK;
}

static uint8_t USBD_HID_DataOut(USBD_HandleTypeDef *pdev, uint8_t epnum)
{
  UNUSED(epnum);

  hid_dataout_count++;
  HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);  /* PC13 LED — GPIOC must be clocked (see MX_GPIO_Init) */

  USBD_HID_HandleTypeDef *hhid =
      (USBD_HID_HandleTypeDef *)pdev->pClassDataCmsit[pdev->classId];

  if (hhid == NULL)
  {
    return (uint8_t)USBD_FAIL;
  }

  (void)memcpy((uint8_t *)FFB_report, hhid->Report_buf, HID_EPOUT_SIZE);
  FFB_updated = 1U;

  (void)USBD_LL_PrepareReceive(pdev, HID_EPOUT_ADDR,
                                hhid->Report_buf,
                                HID_EPOUT_SIZE);
  return (uint8_t)USBD_OK;
}
/**
  * @}
  */


/**
  * @}
  */


/**
  * @}
  */

