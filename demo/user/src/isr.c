#include "zf_common_headfile.h"
#include "isr.h"
#include "main.h"

volatile int16 encoder_left = 0;
volatile int16 encoder_right = 0;
volatile uint8 pit_control_flag = 0;

void CSI_IRQHandler(void)
{
    CSI_DriverIRQHandler();
    __DSB();
}

void PIT_IRQHandler(void)
{
    if (pit_flag_get(CONTROL_PIT_CH))
    {
        /* 读取左右编码器并清零（根据实车安装方向调整正负号） */
        encoder_left = -encoder_get_count(ENCODER_1);
        encoder_clear_count(ENCODER_1);

        encoder_right = +encoder_get_count(ENCODER_2);
        encoder_clear_count(ENCODER_2);

        /* 通知主循环执行周期控制（当前所有算法已归零） */
        pit_control_flag = 1;

        pit_flag_clear(CONTROL_PIT_CH);
    }

    if (pit_flag_get(PIT_CH1))
    {
        pit_flag_clear(PIT_CH1);
    }

    if (pit_flag_get(PIT_CH2))
    {
        pit_flag_clear(PIT_CH2);
    }

    if (pit_flag_get(PIT_CH3))
    {
        pit_flag_clear(PIT_CH3);
    }

    __DSB();
}

void LPUART1_IRQHandler(void)
{
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART1))
    {
#if DEBUG_UART_USE_INTERRUPT
        debug_interrupr_handler();
#endif
    }
    LPUART_ClearStatusFlags(LPUART1, kLPUART_RxOverrunFlag);
}

void LPUART2_IRQHandler(void)
{
    LPUART_ClearStatusFlags(LPUART2, kLPUART_RxOverrunFlag);
}

void LPUART3_IRQHandler(void)
{
    LPUART_ClearStatusFlags(LPUART3, kLPUART_RxOverrunFlag);
}

void LPUART4_IRQHandler(void)
{
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART4))
    {
        if (NULL != flexio_camera_uart_handler)
        {
            flexio_camera_uart_handler();
        }
    }
    LPUART_ClearStatusFlags(LPUART4, kLPUART_RxOverrunFlag);
}

void LPUART5_IRQHandler(void)
{
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART5))
    {
        if (NULL != camera_uart_handler)
        {
            camera_uart_handler();
        }
    }
    LPUART_ClearStatusFlags(LPUART5, kLPUART_RxOverrunFlag);
}

void LPUART6_IRQHandler(void)
{
    LPUART_ClearStatusFlags(LPUART6, kLPUART_RxOverrunFlag);
}

void LPUART8_IRQHandler(void)
{
    if (kLPUART_RxDataRegFullFlag & LPUART_GetStatusFlags(LPUART8))
    {
        if (NULL != wireless_module_uart_handler)
        {
            wireless_module_uart_handler();
        }
    }
    LPUART_ClearStatusFlags(LPUART8, kLPUART_RxOverrunFlag);
}

void GPIO1_Combined_0_15_IRQHandler(void)
{
    if (exti_flag_get(B0)) exti_flag_clear(B0);
}

void GPIO1_Combined_16_31_IRQHandler(void)
{
    if (exti_flag_get(B16)) exti_flag_clear(B16);
}

void GPIO2_Combined_0_15_IRQHandler(void)
{
    if (NULL != flexio_camera_vsync_handler)
    {
        flexio_camera_vsync_handler();
    }
    if (exti_flag_get(C0)) exti_flag_clear(C0);
}

void GPIO2_Combined_16_31_IRQHandler(void)
{
    if (exti_flag_get(C16)) exti_flag_clear(C16);
}

void GPIO3_Combined_0_15_IRQHandler(void)
{
    if (exti_flag_get(D4)) exti_flag_clear(D4);
}
