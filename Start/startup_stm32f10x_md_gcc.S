/* GCC 版启动文件, 对应 STM32F103C8T6 (中容量 MD)
 * Keil 用户请使用同目录的 startup_stm32f10x_md.s, 本文件仅供 GCC/Makefile 编译。
 */

  .syntax unified
  .cpu cortex-m3
  .thumb

  .global g_pfnVectors
  .global Reset_Handler

  .section .text.Reset_Handler
  .weak Reset_Handler
  .type Reset_Handler, %function
Reset_Handler:
  ldr   r0, =_sdata
  ldr   r1, =_edata
  ldr   r2, =_sidata
  movs  r3, #0
  b     LoopCopyDataInit

CopyDataInit:
  ldr   r4, [r2, r3]
  str   r4, [r0, r3]
  adds  r3, r3, #4

LoopCopyDataInit:
  adds  r4, r0, r3
  cmp   r4, r1
  bcc   CopyDataInit

  ldr   r2, =_sbss
  ldr   r4, =_ebss
  movs  r3, #0
  b     LoopFillZerobss

FillZerobss:
  str   r3, [r2]
  adds  r2, r2, #4

LoopFillZerobss:
  cmp   r2, r4
  bcc   FillZerobss

  bl    SystemInit
  bl    __libc_init_array
  bl    main
  bx    lr

  .size Reset_Handler, .-Reset_Handler

  .section .text.Default_Handler,"ax",%progbits
Default_Handler:
Infinite_Loop:
  b     Infinite_Loop
  .size Default_Handler, .-Default_Handler

  .macro IRQ handler
  .weak \handler
  .set  \handler, Default_Handler
  .endm

  .weak NMI_Handler
  .set  NMI_Handler, Default_Handler
  .weak HardFault_Handler
  .set  HardFault_Handler, Default_Handler
  .weak MemManage_Handler
  .set  MemManage_Handler, Default_Handler
  .weak BusFault_Handler
  .set  BusFault_Handler, Default_Handler
  .weak UsageFault_Handler
  .set  UsageFault_Handler, Default_Handler
  .weak SVC_Handler
  .set  SVC_Handler, Default_Handler
  .weak DebugMon_Handler
  .set  DebugMon_Handler, Default_Handler
  .weak PendSV_Handler
  .set  PendSV_Handler, Default_Handler
  .weak SysTick_Handler
  .set  SysTick_Handler, Default_Handler

  /* 使用 -nostartfiles 时不链接 crti.o, 需自行提供 _init/_fini 供
   * __libc_init_array 使用 (本工程为纯 C, 留空即可)。 */
  .weak _init
  .weak _fini
  .section .text._init,"ax",%progbits
_init:
  bx    lr
  .section .text._fini,"ax",%progbits
_fini:
  bx    lr

  .section .isr_vector,"a",%progbits
  .type g_pfnVectors, %object
g_pfnVectors:
  .word _estack
  .word Reset_Handler
  .word NMI_Handler
  .word HardFault_Handler
  .word MemManage_Handler
  .word BusFault_Handler
  .word UsageFault_Handler
  .word 0
  .word 0
  .word 0
  .word 0
  .word SVC_Handler
  .word DebugMon_Handler
  .word 0
  .word PendSV_Handler
  .word SysTick_Handler
  .word WWDG_IRQHandler
  .word PVD_IRQHandler
  .word TAMPER_IRQHandler
  .word RTC_IRQHandler
  .word FLASH_IRQHandler
  .word RCC_IRQHandler
  .word EXTI0_IRQHandler
  .word EXTI1_IRQHandler
  .word EXTI2_IRQHandler
  .word EXTI3_IRQHandler
  .word EXTI4_IRQHandler
  .word DMA1_Channel1_IRQHandler
  .word DMA1_Channel2_IRQHandler
  .word DMA1_Channel3_IRQHandler
  .word DMA1_Channel4_IRQHandler
  .word DMA1_Channel5_IRQHandler
  .word DMA1_Channel6_IRQHandler
  .word DMA1_Channel7_IRQHandler
  .word ADC1_2_IRQHandler
  .word USB_HP_CAN1_TX_IRQHandler
  .word USB_LP_CAN1_RX0_IRQHandler
  .word CAN1_RX1_IRQHandler
  .word CAN1_SCE_IRQHandler
  .word EXTI9_5_IRQHandler
  .word TIM1_BRK_IRQHandler
  .word TIM1_UP_IRQHandler
  .word TIM1_TRG_COM_IRQHandler
  .word TIM1_CC_IRQHandler
  .word TIM2_IRQHandler
  .word TIM3_IRQHandler
  .word TIM4_IRQHandler
  .word I2C1_EV_IRQHandler
  .word I2C1_ER_IRQHandler
  .word I2C2_EV_IRQHandler
  .word I2C2_ER_IRQHandler
  .word SPI1_IRQHandler
  .word SPI2_IRQHandler
  .word USART1_IRQHandler
  .word USART2_IRQHandler
  .word USART3_IRQHandler
  .word EXTI15_10_IRQHandler
  .word RTCAlarm_IRQHandler
  .word USBWakeUp_IRQHandler
  .size g_pfnVectors, .-g_pfnVectors

  .macro IRQDEF name
  .weak \name
  .set  \name, Default_Handler
  .endm

  IRQDEF WWDG_IRQHandler
  IRQDEF PVD_IRQHandler
  IRQDEF TAMPER_IRQHandler
  IRQDEF RTC_IRQHandler
  IRQDEF FLASH_IRQHandler
  IRQDEF RCC_IRQHandler
  IRQDEF EXTI0_IRQHandler
  IRQDEF EXTI1_IRQHandler
  IRQDEF EXTI2_IRQHandler
  IRQDEF EXTI3_IRQHandler
  IRQDEF EXTI4_IRQHandler
  IRQDEF DMA1_Channel1_IRQHandler
  IRQDEF DMA1_Channel2_IRQHandler
  IRQDEF DMA1_Channel3_IRQHandler
  IRQDEF DMA1_Channel4_IRQHandler
  IRQDEF DMA1_Channel5_IRQHandler
  IRQDEF DMA1_Channel6_IRQHandler
  IRQDEF DMA1_Channel7_IRQHandler
  IRQDEF ADC1_2_IRQHandler
  IRQDEF USB_HP_CAN1_TX_IRQHandler
  IRQDEF USB_LP_CAN1_RX0_IRQHandler
  IRQDEF CAN1_RX1_IRQHandler
  IRQDEF CAN1_SCE_IRQHandler
  IRQDEF EXTI9_5_IRQHandler
  IRQDEF TIM1_BRK_IRQHandler
  IRQDEF TIM1_UP_IRQHandler
  IRQDEF TIM1_TRG_COM_IRQHandler
  IRQDEF TIM1_CC_IRQHandler
  IRQDEF TIM2_IRQHandler
  IRQDEF TIM3_IRQHandler
  IRQDEF TIM4_IRQHandler
  IRQDEF I2C1_EV_IRQHandler
  IRQDEF I2C1_ER_IRQHandler
  IRQDEF I2C2_EV_IRQHandler
  IRQDEF I2C2_ER_IRQHandler
  IRQDEF SPI1_IRQHandler
  IRQDEF SPI2_IRQHandler
  IRQDEF USART1_IRQHandler
  IRQDEF USART2_IRQHandler
  IRQDEF USART3_IRQHandler
  IRQDEF EXTI15_10_IRQHandler
  IRQDEF RTCAlarm_IRQHandler
  IRQDEF USBWakeUp_IRQHandler

  .end
