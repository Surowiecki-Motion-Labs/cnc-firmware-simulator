#include "usbd_cdc.h"
#include "sim_firmware.h"

#include <string.h>

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef sim_cdc_class;

/* configurable USB CDC IN transfer time model (0 = transfer completes instantly) */
static uint32_t sim_tx_busy_us = 0U;
static uint64_t sim_tx_busy_until_us = 0U;

void sim_usbd_set_tx_busy_us(uint32_t busy_us)
{
    sim_tx_busy_us = busy_us;
}

int sim_usbd_tx_busy(void)
{
    return (sim_cdc_class.TxState != 0U) ? 1 : 0;
}

void sim_usbd_poll(uint64_t now_us)
{
    if (sim_cdc_class.TxState != 0U && now_us >= sim_tx_busy_until_us)
    {
        sim_cdc_class.TxState = 0U;
    }
}

void sim_usbd_stub_init(void)
{
    memset(&hUsbDeviceFS, 0, sizeof(hUsbDeviceFS));
    memset(&sim_cdc_class, 0, sizeof(sim_cdc_class));
    hUsbDeviceFS.pClassData = &sim_cdc_class;
    sim_tx_busy_us = 0U;
    sim_tx_busy_until_us = 0U;
}

uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *pdev, uint8_t *pbuff, uint16_t length)
{
    (void)pdev;
    sim_cdc_class.TxBuffer = pbuff;
    sim_cdc_class.TxLength = length;
    return USBD_OK;
}

uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *pdev, uint8_t *pbuff)
{
    (void)pdev;
    sim_cdc_class.RxBuffer = pbuff;
    return USBD_OK;
}

uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *pdev)
{
    (void)pdev;

    if (sim_cdc_class.TxState != 0U)
    {
        return USBD_BUSY;
    }

    if (sim_cdc_class.TxBuffer != 0 && sim_cdc_class.TxLength > 0U)
    {
        sim_usb_tx_capture((const char *)sim_cdc_class.TxBuffer, (size_t)sim_cdc_class.TxLength);
    }

    if (sim_tx_busy_us > 0U)
    {
        /* emulate the IN transfer occupying the endpoint for a while */
        sim_cdc_class.TxState = 1U;
        sim_tx_busy_until_us = sim_now_us() + (uint64_t)sim_tx_busy_us;
    }

    return USBD_OK;
}

uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *pdev)
{
    (void)pdev;
    return USBD_OK;
}
