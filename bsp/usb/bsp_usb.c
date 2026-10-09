/**
 * @file bsp_usb.c
 * @author your name (you@domain.com)
 * @brief usb是单例bsp,因此不保存实例
 * @version 0.1
 * @date 2023-02-09
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "bsp_usb.h"
#include "bsp_log.h"
#include "bsp_dwt.h"

/* 定义在 Src/usb_device.c:44。声明方式与 Src/usbd_cdc_if.c:110 一致 ——
 * hUsbDeviceFS 只定义在 .c 里, 没有对外声明的头文件 */
extern USBD_HandleTypeDef hUsbDeviceFS;

static uint8_t *bsp_usb_rx_buffer; // 接收到的数据会被放在这里,buffer size为2048
// 注意usb单个数据包(Full speed模式下)最大为64byte,超出可能会出现丢包情况

uint8_t *USBInit(USB_Init_Config_s usb_conf)
{
    // usb的软件复位(模拟拔插)在usbd_conf.c中的HAL_PCD_MspInit()中
    bsp_usb_rx_buffer = CDCInitRxbufferNcallback(usb_conf.tx_cbk, usb_conf.rx_cbk); // 获取接收数据指针
    // usb的接收回调函数会在这里被设置,并将数据保存在bsp_usb_rx_buffer中
    LOGINFO("USB init success");
    return bsp_usb_rx_buffer;
}

uint8_t USBIsReady(void)
{
    return (hUsbDeviceFS.pClassData != NULL) &&
           (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED);
}

uint8_t USBTransmit(uint8_t *buffer, uint16_t len)
{
    if (!USBIsReady())
    {
        return USBD_FAIL; // 堵住 CDC_Transmit_FS 里 hcdc->TxState 的空指针解引用
    }
    return CDC_Transmit_FS(buffer, len);
}
