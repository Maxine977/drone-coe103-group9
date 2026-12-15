import json
from pathlib import Path
import tempfile
import unittest
import numpy as np
from research.flow_timing import run_case,main


class FlowTimingTests(unittest.TestCase):
    def test_coordinate_fix_reduces_turn_error_without_claiming_delay_removal(self):
        r,_=run_case('turning',0,.008,scale=.0001)
        m=r['metrics'];self.assertLess(m['current_world_filter']['current_velocity']['rms'],m['previous_body_filter']['current_velocity']['rms']*.3)
        r,_=run_case('acceleration',48,.008,scale=.0001)
        m=r['metrics'];self.assertGreater(m['current_world_filter']['current_velocity']['rms'],.07)
        self.assertAlmostEqual(m['current_world_filter']['current_velocity']['rms'],m['previous_body_filter']['current_velocity']['rms'],places=8)

    def test_height_oracle_improves_geometry_but_not_acceleration_delay(self):
        r,_=run_case('height',48,.032,scale=.0001)
        m=r['metrics'];self.assertLess(m['midpoint_geometry_raw']['current_velocity']['rms'],m['current_geometry_raw']['current_velocity']['rms']*.1)
        _,trace=run_case('constant',0,.008)
        # Known constant motion integrated over all windows must survive quantization.
        displacement=-trace[:,2:4].sum(axis=0)*.002131944*.477
        np.testing.assert_allclose(displacement,[.35,.1]*np.array([len(trace)*.008]*2),atol=.0011)

    def test_cli_retains_explicit_synthetic_and_oracle_limits(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td);self.assertEqual(main(['--output',str(root)]),0)
            r=json.loads((root/'report.json').read_text());self.assertTrue(r['synthetic']);self.assertEqual(len(r['cases']),5)
            self.assertTrue(any('not on-board' in v for v in r['limitations']))
            for c in r['cases']:self.assertTrue((root/(c['scenario']+'.csv')).exists());self.assertEqual(len(c['native_sha256']),64)


if __name__=='__main__':unittest.main()
