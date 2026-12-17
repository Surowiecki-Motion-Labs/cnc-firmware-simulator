/*
 * Minimal fake STM32 USB CDC device header for compiling the real
 * CM7 USB_DEVICE/App/usbd_cdc_if.c on the host.
 */
#ifndef USBD_CDC_H
#define USBD_CDC_H

#include <stdint.h>

typedef struct
{
    uint32_t TxState;
    uint8_t *TxBuffer;
    uint32_t TxLength;
    uint8_t *RxBuffer;
} USBD_CDC_HandleTypeDef;

typedef struct
{
    void *pClassData;
} USBD_HandleTypeDef;

typedef struct
{
    int8_t (*Init)(void);
    int8_t (*DeInit)(void);
    int8_t (*Control)(uint8_t cmd, uint8_t *pbuf, uint16_t length);
    int8_t (*Receive)(uint8_t *Buf, uint32_t *Len);
    int8_t (*TransmitCplt)(uint8_t *Buf, uint32_t *Len, uint8_t epnum);
} USBD_CDC_ItfTypeDef;

#define USBD_OK   0
#define USBD_BUSY 1
#define USBD_FAIL 2

#define CDC_SEND_ENCAPSULATED_COMMAND 0x00
#define CDC_GET_ENCAPSULATED_RESPONSE 0x01
#define CDC_SET_COMM_FEATURE          0x02
#define CDC_GET_COMM_FEATURE          0x03
#define CDC_CLEAR_COMM_FEATURE        0x04
#define CDC_SET_LINE_CODING           0x20
#define CDC_GET_LINE_CODING           0x21
#define CDC_SET_CONTROL_LINE_STATE    0x22
#define CDC_SEND_BREAK                0x23

extern USBD_HandleTypeDef hUsbDeviceFS;

uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *pdev, uint8_t *pbuff, uint16_t length);
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *pdev, uint8_t *pbuff);
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *pdev);
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *pdev);

#ifndef UNUSED
#define UNUSED(X) (void)(X)
#endif

#ifndef __NOP
#define __NOP() ((void)0)
#endif

#endif /* USBD_CDC_H */
