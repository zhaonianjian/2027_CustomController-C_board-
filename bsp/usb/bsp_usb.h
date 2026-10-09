/**
 * @file bsp_usb.h
 * @author your name (you@domain.com)
 * @brief 提供对usb vpc(virtal com port)的操作接口,hid和msf考虑后续添加
 * @attention 这一版usb修改了usbd_cdc_if.c中的CDC_Receive_FS函数,若使用cube生成后会被覆盖.后续需要由usbcdciftemplate创建一套自己的模板
 * @version 0.1
 * @date 2023-02-09
 *
 * @copyright Copyright (c) 2023
 *
 */
#pragma once
#include "usb_device.h"
#include "usbd_cdc.h"
#include "usbd_conf.h"
#include "usbd_desc.h"
#include "usbd_cdc_if.h"

typedef struct
{
    USBCallback tx_cbk;
    USBCallback rx_cbk;
} USB_Init_Config_s;

/* @note 虚拟串口的波特率/校验位/数据位等动态可变,取决于上位机的设定 */
/* 使用时不需要关心这些设置(作为从机) */

uint8_t *USBInit(USB_Init_Config_s usb_conf); // bsp初始化时调用会重新枚举设备

/* USB 是否已完成枚举, 可以安全发送。
 *
 * ! 发送前必须过这一关: CDC_Transmit_FS 里没有判空, 它直接解引用
 *   hUsbDeviceFS.pClassData (见 Src/usbd_cdc_if.c), 而这个指针只在主机完成枚举、
 *   USBD_CDC_Init 跑过之后才被分配。MX_USB_DEVICE_Init 只是启动外设, 枚举是主机
 *   异步完成的, 所以中间有一段窗口 pClassData == NULL, 此时发送会 HardFault。 */
uint8_t USBIsReady(void);

/* 通过usb发送数据, 非阻塞。
 *
 * @note 与 CDC_Transmit_FS 一样不拷贝数据: buffer 在本函数返回后仍被 USB 协议栈占用,
 *       直到发送完成回调 (CDCInitRxbufferNcallback 注册的那个) 触发为止。
 *       调用方必须保证 buffer 在此期间不被改写。
 *
 * @return USBD_OK   已提交
 *         USBD_BUSY 上一次传输尚未完成, 本次未提交
 *         USBD_FAIL USB 未就绪(未枚举完成 / pClassData 为空), 本次未提交 */
uint8_t USBTransmit(uint8_t *buffer, uint16_t len);