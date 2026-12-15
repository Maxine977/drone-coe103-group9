"""Optional target-image checks: run with research/arm-requirements.txt installed."""
from pathlib import Path
import json
import math
import os
import shutil
import struct
import tempfile
import unittest
from unittest.mock import patch
from research import arm_core as arm

# The scalar methods are inlined away by the shared production implementation.
# These historical checks deliberately require the archived scalar image/sources.
BUILD=Path(os.environ.get('G9_ARM_AXIS_BUILD',arm.ROOT/'build/phase26-before/firmware-lto'))
SOURCE=Path(os.environ.get('G9_ARM_AXIS_SOURCE',arm.ROOT/'build/phase26-before/flight'))
def historical_core(**kwargs):return arm.ArmCore(BUILD,source_root=SOURCE,**kwargs)


class ImageChecks(unittest.TestCase):
    def test_hash_mismatch_and_unbound_abi(self):
        source=BUILD
        with tempfile.TemporaryDirectory() as d:
            target=Path(d)
            for name in ('manifest.json','drone.bin','drone.axf'):
                shutil.copyfile(source/name,target/name)
            arm.verified_image(target,SOURCE)
            binary=bytearray((target/'drone.bin').read_bytes());binary[-1]^=1
            (target/'drone.bin').write_bytes(binary)
            with self.assertRaisesRegex(ValueError,'Manifest mismatch'):arm.verified_image(target,SOURCE)
            shutil.copyfile(source/'drone.bin',target/'drone.bin')
            manifest=json.loads((target/'manifest.json').read_text(encoding='utf-8'))
            name=next(iter(manifest['sources_sha256']));manifest['sources_sha256'][name]='0'*64
            (target/'manifest.json').write_text(json.dumps(manifest),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'Stale firmware input'):arm.verified_image(target,SOURCE)
        with patch.object(arm,'BOUND_BINARY','0'*64):
            with self.assertRaisesRegex(ValueError,'Unbound LTO'):historical_core()

    def test_nested_softfloat_and_hook_equivalence(self):
        states=[]
        for measured in (False,True):
            c=historical_core(instruction_hook=measured)
            c.call('reset',[arm.OBJECT,0,0,0])
            ok,stats=c.call('predict',[arm.OBJECT,8,arm.word(1)])
            p,v,b=struct.unpack('<3f',c.cpu.mem_read(arm.OBJECT,12))
            self.assertEqual(ok,1);self.assertAlmostEqual(p,.000032,places=10)
            self.assertAlmostEqual(v,.008,places=9);self.assertEqual(b,0)
            self.assertEqual(stats['instruction_hooks'] is None,not measured)
            states.append(c.object_bytes())
        self.assertEqual(*states)

    def test_nan_invalidates_until_reset(self):
        c=historical_core();c.call('reset',[arm.OBJECT,0,0,0])
        self.assertEqual(c.event('P 8 nan')[0][0:2],[0,0])
        self.assertEqual(c.event('P 16 0')[0][0:2],[0,0])
        self.assertTrue(all(math.isfinite(x) for x in c.row(0)[8:20]))
        c.call('reset',[arm.OBJECT,16,0,0])
        self.assertEqual(c.event('P 24 0')[0][0:2],[1,1])

    def test_instruction_budget(self):
        c=historical_core()
        with self.assertRaisesRegex(RuntimeError,'within budget'):c.call('reset',[arm.OBJECT,0,0,0],limit=1)

    def test_permissions_and_object_guard(self):
        for address in (arm.FLASH,arm.RAM,arm.OBJECT+800):
            with self.subTest(address=hex(address)):
                c=historical_core()
                with self.assertRaisesRegex(RuntimeError,'execution fault|guard'):
                    c.call('reset',[address,0,0,0])

    def test_register_violation(self):
        c=historical_core()
        def corrupt(cpu,address,size,data):
            if address==c.functions['reset']&~1:cpu.reg_write(c.arm.UC_ARM_REG_R11,123)
        c.cpu.hook_add(c.ucmod.UC_HOOK_CODE,corrupt)
        with self.assertRaisesRegex(RuntimeError,'callee-saved'):
            c.call('reset',[arm.OBJECT,0,0,0])

    def test_specialized_gate_rejects_nonproduction_argument(self):
        c=historical_core();c.call('reset',[arm.OBJECT,0,0,0])
        with self.assertRaisesRegex(ValueError,'zero position and velocity'):
            c.call('reset',[arm.OBJECT,0,0,arm.word(.25)])
        with self.assertRaisesRegex(ValueError,'specialized to 5'):c.event('E 0 0 .01 100')
        self.assertEqual(c.event('E 0 0 .01 5')[0][0],1)


if __name__=='__main__':unittest.main()
