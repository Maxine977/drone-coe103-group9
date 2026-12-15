import copy
import unittest
from groundstation.freshness import annotate


def row(sample, age=0, **values):
    return dict(sample_ms=sample, received_age_ms=age, values=values)


def health(sample, age=0, ready=31, seen=31, **values):
    return row(sample, age, ready_mask=ready, seen_mask=seen, imu_raw_age_ms=0,
               range_raw_age_ms=0, flow_raw_age_ms=0, baro_raw_age_ms=0, mag_raw_age_ms=0, **values)


class FreshnessTests(unittest.TestCase):
    def test_old_sample_fresh_receipt_and_exact_imu_age(self):
        data={'status':row(10000), 'sensor_health':health(10000),
              'raw_imu':row(6000,imu_age_ms=4000), 'magnetic':row(9000)}
        original=copy.deepcopy(data)
        annotate(data)
        self.assertEqual(data['raw_imu']['sample_age_ms'],4000)
        self.assertEqual(data['raw_imu']['sample_state'],'stale')
        self.assertEqual(data['magnetic']['sample_state'],'stale')
        for key in data:self.assertEqual(data[key]['values'],original[key]['values'])
        data['raw_imu']=row(9950,imu_age_ms=50);annotate(data)
        self.assertEqual(data['raw_imu']['sample_state'],'stale')

    def test_slow_poll_does_not_fake_fast_sensor_failure(self):
        data={'status':row(10000), 'sensor_health':health(9200,800),
              'raw_imu':row(9100,900,imu_age_ms=0)}
        annotate(data)
        self.assertEqual(data['raw_imu']['sample_age_ms'],900)
        self.assertEqual(data['raw_imu']['sample_age_at_receive_ms'],0)
        self.assertEqual(data['raw_imu']['sample_state'],'current')

    def test_missing_reference_future_clock_and_stale_reference(self):
        data={'raw_imu':row(0,imu_age_ms=0)};annotate(data)
        self.assertIsNone(data['raw_imu']['sample_age_ms'])
        data={'status':row(1000),'sensor_health':health(1000),'raw_imu':row(2000,imu_age_ms=0)}
        annotate(data);self.assertIsNone(data['raw_imu']['sample_age_ms'])
        self.assertEqual(data['raw_imu']['sample_state'],'unknown')
        data={'status':row(1000,3000),'navigation':row(1000)};annotate(data)
        self.assertEqual(data['navigation']['sample_state'],'unknown')

    def test_wrap_zero_sample_and_initialization(self):
        data={'status':row(16), 'sensor_health':health(16),'raw_imu':row(0,imu_age_ms=16)}
        annotate(data);self.assertEqual(data['raw_imu']['sample_age_ms'],16)
        self.assertEqual(data['raw_imu']['sample_state'],'current')
        data['raw_imu']=row(0xfffffff8,imu_age_ms=24);annotate(data)
        self.assertEqual(data['raw_imu']['sample_age_ms'],24)
        data['sensor_health']['values']['seen_mask']=0;annotate(data)
        self.assertEqual(data['raw_imu']['sample_state'],'unseen')
        data['sensor_health']['values']['ready_mask']=0;annotate(data)
        self.assertEqual(data['raw_imu']['sample_state'],'init_failed')

    def test_mixed_barometer_time_uses_explicit_raw_age(self):
        data={'barometer':row(1000,pressure_pa=101325),'sensor_health':health(1000)}
        data['sensor_health']['values']['baro_raw_age_ms']=600
        annotate(data);self.assertEqual(data['barometer']['sample_state'],'stale')
        self.assertEqual(data['barometer']['sample_age_ms'],0)

    def test_old_firmware_does_not_claim_sensor_initialized(self):
        data={'status':row(1000),'raw_imu':row(1000,imu_age_ms=0)};annotate(data)
        self.assertEqual(data['raw_imu']['sample_state'],'unknown')

if __name__=='__main__': unittest.main()
