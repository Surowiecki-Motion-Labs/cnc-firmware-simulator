#include "usbd_cdc.h"
#include "sim_firmware.h"

#include <string.h>

USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef sim_cdc_class;

void sim_usbd_stub_init(void)
{
    memset(&hUsbDeviceFS, 0, sizeof(hUsbDeviceFS));
    memset(&sim_cdc_class, 0, sizeof(sim_cdc_class));
    hUsbDeviceFS.pClassData = &sim_cdc_class;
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

    if (sim_cdc_class.TxBuffer != 0 && sim_cdc_class.TxLength > 0U)
    {
        sim_usb_tx_capture((const char *)sim_cdc_class.TxBuffer, (size_t)sim_cdc_class.TxLength);
    }

    return USBD_OK;
}

uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *pdev)
{
    (void)pdev;
    return USBD_OK;
}
