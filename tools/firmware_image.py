"""Validate the linked STM32F103 medium-density image, without hardware access."""
from __future__ import annotations
from pathlib import Path
import re
import struct

FLASH_BASE=0x08000000
CODE_LIMIT=0x0800F800
STACK_TOP=0x20005000
# ARMv7-M exception slots followed by STM32F103 medium-density interrupt slots.
VECTORS=('__initial_sp','Reset_Handler','NMI_Handler','HardFault_Handler','MemManage_Handler',
    'BusFault_Handler','UsageFault_Handler','0','0','0','0','SVC_Handler','DebugMon_Handler','0',
    'PendSV_Handler','SysTick_Handler','WWDG_IRQHandler','PVD_IRQHandler','TAMPER_IRQHandler',
    'RTC_IRQHandler','FLASH_IRQHandler','RCC_IRQHandler','EXTI0_IRQHandler','EXTI1_IRQHandler',
    'EXTI2_IRQHandler','EXTI3_IRQHandler','EXTI4_IRQHandler','DMA1_Channel1_IRQHandler',
    'DMA1_Channel2_IRQHandler','DMA1_Channel3_IRQHandler','DMA1_Channel4_IRQHandler',
    'DMA1_Channel5_IRQHandler','DMA1_Channel6_IRQHandler','DMA1_Channel7_IRQHandler',
    'ADC1_2_IRQHandler','USB_HP_CAN1_TX_IRQHandler','USB_LP_CAN1_RX0_IRQHandler','CAN1_RX1_IRQHandler',
    'CAN1_SCE_IRQHandler','EXTI9_5_IRQHandler','TIM1_BRK_IRQHandler','TIM1_UP_IRQHandler',
    'TIM1_TRG_COM_IRQHandler','TIM1_CC_IRQHandler','TIM2_IRQHandler','TIM3_IRQHandler','TIM4_IRQHandler',
    'I2C1_EV_IRQHandler','I2C1_ER_IRQHandler','I2C2_EV_IRQHandler','I2C2_ER_IRQHandler',
    'SPI1_IRQHandler','SPI2_IRQHandler','USART1_IRQHandler','USART2_IRQHandler','USART3_IRQHandler',
    'EXTI15_10_IRQHandler','RTCAlarm_IRQHandler','USBWakeUp_IRQHandler')
ACTIVE_IRQS=('TIM1_UP_IRQHandler','USART1_IRQHandler','DMA1_Channel4_IRQHandler')


def verify_image(binary: bytes,map_text: str,startup_text: str, active_irqs=ACTIVE_IRQS):
    if not len(VECTORS)*4<=len(binary)<=CODE_LIMIT-FLASH_BASE:
        raise ValueError('BIN is truncated or reaches the reserved parameter journal')
    table=re.search(r'^__Vectors\s+DCD\b.*?^__Vectors_End\s*$',startup_text,re.M|re.S)
    if table is None:raise ValueError('Cannot identify the startup vector table')
    declarations=tuple(re.findall(r'\bDCD\s+([A-Za-z_0-9]+)',table[0]))
    if declarations!=VECTORS:raise ValueError('Startup vector order is not STM32F103 medium density')
    symbols={}
    for match in re.finditer(r'^\s+(\w+)\s+(0x[0-9a-f]+)\s+(Thumb Code|Data|Number)\s+(\d+)\s+([^\r\n]+)',map_text,re.M|re.I):
        name,address,kind,size,source=match.groups();symbols[name]=(int(address,16),kind,int(size),source)
    if symbols.get('__Vectors',(None,))[0]!=FLASH_BASE:raise ValueError('Vectors are not at flash origin')
    if symbols.get('__initial_sp',(None,))[0]!=STACK_TOP:raise ValueError('Unexpected initial stack pointer')
    words=struct.unpack_from('<'+'I'*len(VECTORS),binary);handlers={}
    for index,(name,address) in enumerate(zip(VECTORS,words)):
        if name=='0':
            if address:raise ValueError('Reserved vector is nonzero: '+str(index))
            continue
        if name not in symbols or address!=symbols[name][0]:raise ValueError('Vector/map mismatch: '+name)
        if index==0:continue
        if address&1==0 or not FLASH_BASE<=(address&~1)<FLASH_BASE+len(binary):
            raise ValueError('Handler is outside the Thumb image: '+name)
        if symbols[name][1]!='Thumb Code':raise ValueError('Handler is not code: '+name)
        if name in active_irqs:
            if symbols[name][2]<=2 or 'startup_stm32f10x_md' in symbols[name][3]:
                raise ValueError('Active IRQ resolved to the weak startup stub: '+name)
            handlers[name]=dict(slot=index,address=hex(address),code_bytes=symbols[name][2])
    return dict(vector_count=len(VECTORS),initial_sp=hex(words[0]),reset=hex(words[1]),
        binary_bytes=len(binary),flash_limit_exclusive=hex(CODE_LIMIT),active_handlers=handlers,
        verified_from='binary_startup_and_linker_map',hardware_tested=False)


def verify_files(binary: Path,map_path: Path,startup: Path, active_irqs=ACTIVE_IRQS):
    return verify_image(binary.read_bytes(),map_path.read_text(encoding='utf-8',errors='replace'),
                        startup.read_text(encoding='utf-8'),active_irqs)
