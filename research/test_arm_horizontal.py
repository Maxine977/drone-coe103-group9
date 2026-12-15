"""Optional checks for the current production XY method and fixed-global LTO ABI."""
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from research import arm_core as arm
from research.arm_horizontal import run_image,compare_outputs

FIXTURES=Path(os.environ.get('G9_ARM_FIXTURES',arm.ROOT/'build/phase27-paired-fixtures'))


class HorizontalImageChecks(unittest.TestCase):
    def core(self):
        c=arm.ArmCore(profile='horizontal')
        c.cpu.mem_write(c.object_address,(FIXTURES/'short_window-before.bin').read_bytes())
        c.cpu.mem_write(arm.OPTICAL,(FIXTURES/'short_window-optical.bin').read_bytes())
        return c

    def test_nine_native_and_unhooked_transactions(self):
        report=run_image(arm.ROOT/'build/firmware-lto',arm.FLIGHT,FIXTURES)
        self.assertEqual(len(report['cases']),9)
        self.assertTrue(all(c['uninstrumented_bytes_equal'] for c in report['cases']))

    def test_budget_and_unmapped_input(self):
        for pointer,budget in ((arm.OPTICAL,1),(arm.RAM,1000000)):
            with self.subTest(pointer=hex(pointer)):
                c=self.core()
                with self.assertRaisesRegex(RuntimeError,'execution fault|within budget'):c.call('fuse',[pointer],limit=budget)

    def test_global_guard(self):
        c=self.core();c.cpu.mem_write(c.object_address-1,b'\0')
        with self.assertRaisesRegex(RuntimeError,'guard'):c.call('fuse',[arm.OPTICAL])

    def test_register_preservation(self):
        c=self.core()
        def corrupt(cpu,address,size,data):
            if address==c.functions['fuse']&~1:cpu.reg_write(c.arm.UC_ARM_REG_R11,123)
        c.cpu.hook_add(c.ucmod.UC_HOOK_CODE,corrupt)
        with self.assertRaisesRegex(RuntimeError,'callee-saved'):c.call('fuse',[arm.OPTICAL])

    def test_unknown_binding_and_fixture_layout(self):
        with patch.dict(arm.HORIZONTAL_BINARIES,{},clear=True):
            with self.assertRaisesRegex(ValueError,'Unbound LTO'):self.core()
        with tempfile.TemporaryDirectory() as directory:
            target=Path(directory);metadata=json.loads((FIXTURES/'fixtures.json').read_text())
            metadata['cases'][0]['x']+=4
            (target/'fixtures.json').write_text(json.dumps(metadata),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'fixture layout mismatch'):
                run_image(arm.ROOT/'build/firmware-lto',arm.FLIGHT,target)

    def test_cross_image_comparison_rejects_counter_corruption(self):
        with tempfile.TemporaryDirectory() as directory:
            target=Path(directory);name='full_history'
            (target/'fixtures.json').write_bytes((FIXTURES/'fixtures.json').read_bytes())
            (target/(name+'-shared.bin')).write_bytes((FIXTURES/(name+'-shared.bin')).read_bytes())
            new=bytearray((FIXTURES/(name+'-factored.bin')).read_bytes());new[0]^=1
            (target/(name+'-factored.bin')).write_bytes(new)
            with self.assertRaisesRegex(ValueError,'Non-numeric transaction mismatch'):
                compare_outputs(target,name,'shared','factored',True)


if __name__=='__main__':unittest.main()
