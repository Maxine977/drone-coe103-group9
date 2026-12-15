from pathlib import Path
import struct
import unittest
from tools.firmware_image import verify_image,VECTORS,FLASH_BASE,STACK_TOP,CODE_LIMIT


class FirmwareImageTests(unittest.TestCase):
    def setUp(self):
        self.startup=(Path('work')/'自主飞行程序/Start/startup_stm32f10x_md.s').read_text(encoding='utf-8')
        self.words=[STACK_TOP]+[0 if name=='0' else FLASH_BASE+256+index*8+1 for index,name in enumerate(VECTORS[1:],1)]
        self.binary=bytearray(1024);struct.pack_into('<'+'I'*len(VECTORS),self.binary,0,*self.words)
        self.symbols=f'    __Vectors 0x{FLASH_BASE:08x} Data 0 startup.o(RESET)\n'
        for name,address in zip(VECTORS,self.words):
            if name!='0':self.symbols+=f'    {name} 0x{address:08x} '+('Data 0 startup.o(STACK)' if name=='__initial_sp' else 'Thumb Code 8 lto-llvm-test.o(.text)')+'\n'

    def verify(self):return verify_image(bytes(self.binary),self.symbols,self.startup)

    def test_vector_order_and_linked_handler_addresses(self):
        result=self.verify();self.assertEqual(result['vector_count'],59)
        self.assertEqual(result['active_handlers']['TIM1_UP_IRQHandler']['slot'],41)
        self.assertEqual(result['active_handlers']['USART1_IRQHandler']['slot'],53)
        self.assertEqual(result['active_handlers']['DMA1_Channel4_IRQHandler']['slot'],30)

    def test_reserved_entry_and_wrong_target_rejected(self):
        for index,value in ((0,STACK_TOP-8),(7,1),(41,self.words[41]+2),(53,self.words[53]&~1)):
            with self.subTest(index=index):
                altered=bytearray(self.binary);struct.pack_into('<I',altered,index*4,value)
                with self.assertRaises(ValueError):verify_image(altered,self.symbols,self.startup)
        with self.assertRaises(ValueError):verify_image(self.binary,self.symbols,self.startup.replace('DCD     TIM1_UP_IRQHandler','DCD     TIM1_CC_IRQHandler'))

    def test_weak_irq_and_flash_overlap_rejected(self):
        self.symbols=self.symbols.replace(f'TIM1_UP_IRQHandler 0x{self.words[41]:08x} Thumb Code 8 lto-llvm-test.o(.text)',
                                         f'TIM1_UP_IRQHandler 0x{self.words[41]:08x} Thumb Code 2 startup_stm32f10x_md.o(.text)')
        with self.assertRaises(ValueError):self.verify()
        self.setUp();self.binary.extend(bytes(CODE_LIMIT-FLASH_BASE+1-len(self.binary)))
        with self.assertRaises(ValueError):self.verify()


if __name__=='__main__':unittest.main()
