"""Display metadata only: never change telemetry values or recorded evidence.

A current-time group supplies a coarse aircraft clock. Receipt jitter up to 250ms
is allowed; these estimates are not one-way RF latency measurements. Sensor
health ages are evaluated AT that diagnostic snapshot, not extrapolated between
slow polls as if the onboard sensor had stopped sampling.
"""
CURRENT_GROUPS = {'flight', 'status', 'timing', 'barometer', 'link', 'origin', 'resources', 'phases', 'sensor_health', 'navigation_health', 'flow_health', 'zero_health', 'controller_gains'}
SENSORS = {'raw_imu': (0, 'imu', 20), 'calibrated_imu': (0, 'imu', 20),
           'flow': (2, 'flow', 120), 'barometer': (3, 'baro', 500), 'magnetic': (4, 'mag', 120)}
DISPLAY_LIMIT_MS = 2500

def annotate(latest):
    references = [r for n, r in latest.items() if n in CURRENT_GROUPS and r.get('sample_ms') is not None]
    reference = min(references, key=lambda r: r['received_age_ms'], default=None)
    for row in latest.values():
        row['sample_age_ms'] = row['sample_age_at_receive_ms'] = None
        if reference and reference['received_age_ms'] < DISPLAY_LIMIT_MS:
            delta = (reference['sample_ms'] - row['sample_ms'] + 0x80000000) % 0x100000000 - 0x80000000
            age = delta + reference['received_age_ms']
            at_receive = age - row['received_age_ms']
            if age >= -250 and at_receive >= -250:
                row['sample_age_ms'] = max(0, age)
                row['sample_age_at_receive_ms'] = max(0, at_receive)
        age = row['sample_age_ms']
        row['sample_state'] = ('unknown' if age is None else 'stale' if
            max(age, row['received_age_ms']) >= DISPLAY_LIMIT_MS else 'current')
    health = latest.get('sensor_health', {})
    health_current = health.get('sample_state') == 'current'
    for name, (bit, sensor, limit) in SENSORS.items():
        row = latest.get(name)
        if row is None: continue
        if not health_current:
            row['sample_state'] = 'unknown' if not health else 'stale'
            continue
        values = health['values']
        if not values['ready_mask'] & (1 << bit): row['sample_state'] = 'init_failed'
        elif not values['seen_mask'] & (1 << bit): row['sample_state'] = 'unseen'
        elif values.get(sensor + '_raw_age_ms') is None or values[sensor + '_raw_age_ms'] > limit:
            row['sample_state'] = 'stale'
        elif row.get('sample_age_at_receive_ms') is not None and name != 'barometer' and row['sample_age_at_receive_ms'] > limit + 250:
            row['sample_state'] = 'stale'
        # IMU groups carry exact age at packing, independent of receipt jitter.
        elif name in ('raw_imu', 'calibrated_imu') and (row['values'].get('imu_age_ms') is None or row['values']['imu_age_ms'] > limit):
            row['sample_state'] = 'stale'
