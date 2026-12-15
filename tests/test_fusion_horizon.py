import unittest
import numpy as np
from research.delayed_horizontal import scenario


class FusionHorizonTests(unittest.TestCase):
    def test_maximum_latency_and_same_tick_arrival_order(self):
        options=dict(image_delay_ms=0,window_ms=8,seconds=4,external=True,travel=True,flow_scale_error=.08,
                     external_latency_ms=100,position_lag_ms=100,flush_ms=160)
        before,a=scenario(**options);after,b=scenario(**options,external_after_flow=True)
        # Rows are emitted at the optical call, so on 40ms external ticks the
        # after-flow trace intentionally precedes that tick's position update.
        # Compare candidate states on the next prediction tick, after both
        # event orders have finished. The immediate baseline has other semantics.
        complete=a[:,0]%40!=0
        np.testing.assert_allclose(a[complete,3:9],b[complete,3:9],rtol=1e-6,atol=1e-7)
        self.assertEqual(after['native']['external_rejected'],0)
        self.assertEqual(after['native']['external_accepted'],98)
        self.assertEqual(after['native']['pending_flow'],0)
        self.assertEqual(after['native']['submitted_flow'],len(b))
        self.assertEqual(after['native']['fused_flow'],len(b))
        self.assertTrue((b[:,1]==2).all())
        self.assertLessEqual(after['native']['maximum_pending_flow'],13)
        options['position_lag_ms']=0
        immediate,_=scenario(**options,external_after_flow=True)
        self.assertGreater(immediate['native']['external_rejected'],80)
        self.assertLess(after['metrics']['candidate']['position_rmse_m'],.035)

    def test_no_external_data_and_disconnection_do_not_starve_flow(self):
        for external,stop in ((False,None),(True,2000)):
            report,trace=scenario(0,24,8,seconds=4,position_lag_ms=100,external=external,external_stop_ms=stop,
                                  external_latency_ms=96,flush_ms=400)
            native=report['native'];self.assertEqual(native['pending_flow'],0)
            self.assertEqual(native['fused_flow'],len(trace));self.assertEqual(native['rejected_queue'],0)
            self.assertEqual(native['rejected_innovation_total'],0)
            self.assertEqual(native['fused_read_ms'],4000);self.assertEqual(native['evaluated_ms'],4400)
            self.assertFalse(native['horizontal_healthy'])
            self.assertLess(report['counters']['accepted_count'],native['fused_flow']) # live trace != tail-drained status

    def test_long_image_delay_is_not_added_to_position_reservation(self):
        report,trace=scenario(160,48,50,seconds=4,position_lag_ms=100,external=True,external_latency_ms=100,
                              external_after_flow=True,flush_ms=160)
        self.assertTrue((trace[:,1]==1).all());self.assertEqual(report['native']['maximum_pending_flow'],0)
        self.assertEqual(report['native']['external_rejected'],0)
        self.assertEqual(report['native']['fused_flow'],len(trace))


if __name__=='__main__':unittest.main()
