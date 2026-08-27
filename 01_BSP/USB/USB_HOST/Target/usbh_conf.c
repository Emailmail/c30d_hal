#include "usbh_core.h"
#include "stm32f4xx_hal.h"

HCD_HandleTypeDef hhcd_USB_OTG_FS;
void Error_Handler(void);

void HAL_HCD_MspInit(HCD_HandleTypeDef *hcd)
{
    if (hcd->Instance != USB_OTG_FS) {
        return;
    }
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USB_OTG_FS_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_11 | GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF10_OTG_FS;
    HAL_GPIO_Init(GPIOA, &gpio);
    HAL_NVIC_SetPriority(OTG_FS_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
}
void HAL_HCD_MspDeInit(HCD_HandleTypeDef *hcd)
{
    if (hcd->Instance != USB_OTG_FS) {
        return;
    }
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11 | GPIO_PIN_12);
    __HAL_RCC_USB_OTG_FS_CLK_DISABLE();
    HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
}
void HAL_HCD_SOF_Callback(HCD_HandleTypeDef *hcd)
{
    USBH_LL_IncTimer(hcd->pData);
}
void HAL_HCD_Connect_Callback(HCD_HandleTypeDef *hcd)
{
    USBH_LL_Connect(hcd->pData);
}
void HAL_HCD_Disconnect_Callback(HCD_HandleTypeDef *hcd)
{
    USBH_LL_Disconnect(hcd->pData);
}
void HAL_HCD_HC_NotifyURBChange_Callback(HCD_HandleTypeDef *hcd, uint8_t ch, HCD_URBStateTypeDef state)
{
    (void)ch;
    (void)state;
#if USBH_USE_OS
    USBH_LL_NotifyURBChange(hcd->pData);
#endif
}
void HAL_HCD_PortEnabled_Callback(HCD_HandleTypeDef *hcd)
{
    USBH_LL_PortEnabled(hcd->pData);
}
void HAL_HCD_PortDisabled_Callback(HCD_HandleTypeDef *hcd)
{
    USBH_LL_PortDisabled(hcd->pData);
}

USBH_StatusTypeDef USBH_LL_Init(USBH_HandleTypeDef *phost)
{
    if (phost->id != HOST_FS) {
        return USBH_FAIL;
    }
    hhcd_USB_OTG_FS.Instance = USB_OTG_FS;
    hhcd_USB_OTG_FS.pData = phost;
    phost->pData = &hhcd_USB_OTG_FS;
    hhcd_USB_OTG_FS.Init.Host_channels = 8;
    hhcd_USB_OTG_FS.Init.speed = HCD_SPEED_FULL;
    hhcd_USB_OTG_FS.Init.dma_enable = DISABLE;
    hhcd_USB_OTG_FS.Init.phy_itface = HCD_PHY_EMBEDDED;
    hhcd_USB_OTG_FS.Init.Sof_enable = DISABLE;
    if (HAL_HCD_Init(&hhcd_USB_OTG_FS) != HAL_OK) {
        Error_Handler();
    }
    USBH_LL_SetTimer(phost, HAL_HCD_GetCurrentFrame(&hhcd_USB_OTG_FS));
    return USBH_OK;
}
USBH_StatusTypeDef USBH_LL_DeInit(USBH_HandleTypeDef *phost)
{
    return HAL_HCD_DeInit((HCD_HandleTypeDef *)phost->pData) == HAL_OK?USBH_OK:USBH_FAIL;
}
USBH_StatusTypeDef USBH_LL_Start(USBH_HandleTypeDef *phost)
{
    return HAL_HCD_Start((HCD_HandleTypeDef *)phost->pData) == HAL_OK?USBH_OK:USBH_FAIL;
}
USBH_StatusTypeDef USBH_LL_Stop(USBH_HandleTypeDef *phost)
{
    return HAL_HCD_Stop((HCD_HandleTypeDef *)phost->pData) == HAL_OK?USBH_OK:USBH_FAIL;
}
USBH_StatusTypeDef USBH_LL_SubmitURB(USBH_HandleTypeDef *phost, uint8_t pipe, uint8_t direction, uint8_t ep_type, uint8_t token, uint8_t *pbuff, uint16_t length, uint8_t do_ping)
{
    (void)do_ping;
    HCD_HandleTypeDef *h = (HCD_HandleTypeDef *)phost->pData;
    return HAL_HCD_HC_SubmitRequest(h, pipe, direction, ep_type, token, pbuff, length, 0) == HAL_OK?USBH_OK:USBH_FAIL;
}
USBH_URBStateTypeDef USBH_LL_GetURBState(USBH_HandleTypeDef *phost, uint8_t pipe)
{
    return (USBH_URBStateTypeDef)HAL_HCD_HC_GetState((HCD_HandleTypeDef *)phost->pData, pipe);
}
uint32_t USBH_LL_GetLastXferSize(USBH_HandleTypeDef *phost, uint8_t pipe)
{
    return HAL_HCD_HC_GetXferCount((HCD_HandleTypeDef *)phost->pData, pipe);
}
USBH_StatusTypeDef USBH_LL_DriverVBUS(USBH_HandleTypeDef *phost, uint8_t state)
{
    (void)phost;
    (void)state;
    return USBH_OK;
}
USBH_StatusTypeDef USBH_LL_OpenPipe(USBH_HandleTypeDef *phost, uint8_t pipe, uint8_t ep, uint8_t dev, uint8_t speed, uint8_t type, uint16_t mps)
{
    return HAL_HCD_HC_Init((HCD_HandleTypeDef *)phost->pData, pipe, ep, dev, speed, type, mps) == HAL_OK?USBH_OK:USBH_FAIL;
}
USBH_StatusTypeDef USBH_LL_ClosePipe(USBH_HandleTypeDef *phost, uint8_t pipe)
{
    (void)phost;
    (void)pipe;
    return USBH_OK;
}
USBH_StatusTypeDef USBH_LL_ResetPort(USBH_HandleTypeDef *phost)
{
    return HAL_HCD_ResetPort((HCD_HandleTypeDef *)phost->pData) == HAL_OK?USBH_OK:USBH_FAIL;
}
USBH_SpeedTypeDef USBH_LL_GetSpeed(USBH_HandleTypeDef *phost)
{
    return (USBH_SpeedTypeDef)HAL_HCD_GetCurrentSpeed((HCD_HandleTypeDef *)phost->pData);
}
void USBH_LL_Delay(uint32_t ms)
{
    HAL_Delay(ms);
}
USBH_StatusTypeDef USBH_LL_SetToggle(USBH_HandleTypeDef *phost, uint8_t pipe, uint8_t toggle)
{
    (void)phost;
    if (pipe < 16) {
        hhcd_USB_OTG_FS.hc[pipe].toggle_in = toggle;
        hhcd_USB_OTG_FS.hc[pipe].toggle_out = toggle;
    }
    return USBH_OK;
}
uint8_t USBH_LL_GetToggle(USBH_HandleTypeDef *phost, uint8_t pipe)
{
    (void)phost;
    return pipe < 16?hhcd_USB_OTG_FS.hc[pipe].toggle_in:0;
}
void USBH_Delay(uint32_t ms)
{
    HAL_Delay(ms);
}
