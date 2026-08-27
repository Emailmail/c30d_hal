add_library(C30D_BSP OBJECT
    bsp.c
    bsp_delay.c
    adc.c
    encoder.c
    exti.c
    I2C.c
    ICM20948/ICM20948.c
    led.c
    MPU6050/MPU6050.c
    key.c
    motor.c
    oled.c
    pstwo.c
    stmflash.c
    timer.c
    usartx.c
    USB/STM32_USB_Host_Library/Core/Src/usbh_core.c
    USB/STM32_USB_Host_Library/Core/Src/usbh_ctlreq.c
    USB/STM32_USB_Host_Library/Core/Src/usbh_ioreq.c
    USB/STM32_USB_Host_Library/Core/Src/usbh_pipes.c
    USB/STM32_USB_Host_Library/Class/HID/Src/usbh_hid.c
    USB/STM32_USB_Host_Library/Class/HID/Src/usbh_hid_parser.c
    USB/USB_HOST/App/usb_host.c
    USB/USB_HOST/App/bsp_ps2.c
    USB/USB_HOST/Target/usbh_conf.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_adc_ex.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c_ex.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_hcd.c
    ${CMAKE_SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_ll_usb.c
)

target_link_libraries(C30D_BSP PUBLIC stm32cubemx)
