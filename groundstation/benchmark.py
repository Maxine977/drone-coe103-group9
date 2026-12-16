"""Read-only telemetry load experiment; never sends ARM/START/STOP or claims a session."""
from __future__ import annotations
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import time
from .client import Client, Rejected
from .protocol import USB_V2
from .recording import QueuedRecorder
from .telemetry import GROUPS, MODES, RATES
from .transport import NativeTransport, SerialTransport, PROFILES

class CountedTransport:
    def __init__(self, inner):
        self.inner=inner; self.radio=getattr(inner,"radio",False); self.tx_bytes=0; self.rx_bytes=0
    def write(self, data):
        self.inner.write(data); self.tx_bytes += 31 if self.radio == USB_V2 else len(data)
    def read(self, timeout):
        data=self.inner.read(timeout); self.rx_bytes+=len(data); return data
    def close(self): self.inner.close()

def distribution(values):
    if not values: return dict(count=0,mean=None,p50=None,p95=None,maximum=None)
    ordered=sorted(values)
    return dict(count=len(values),mean=sum(values)/len(values),
                p50=ordered[math.ceil(.5*len(values))-1],p95=ordered[math.ceil(.95*len(values))-1],maximum=ordered[-1])

def run_stage(client, rate, duration, groups, *, clock=time.monotonic, sleep=time.sleep):
    if not 1<=rate<=60 or not .1<=duration<=600: raise ValueError('Rate must be 1..60 Hz; duration 0.1..600 s')
    if not groups or any(g not in GROUPS for g in groups): raise ValueError('Select supported telemetry groups')
    start=clock(); slot=0; skipped=0; rows=[]; latest={}; gaps=[]; last_success=None
    initial=dict(sent=client.sent,retries=client.retries,tx_bytes=client.transport.tx_bytes,rx_bytes=client.transport.rx_bytes)
    while clock()<start+duration:
        scheduled=start+slot/rate
        now=clock()
        if scheduled>=start+duration:
            sleep(min(.05,start+duration-now)); continue
        if now<scheduled:
            sleep(min(.05,scheduled-now)); continue
        group=groups[len(rows)%len(groups)]; before=clock(); sent=client.sent; retries=client.retries
        row=dict(slot=slot,group=group,scheduled_s=scheduled-start,started_s=before-start)
        try:
            sample=client.poll(group); latest[sample['name']]=sample
            row.update(ok=True,sample_ms=sample['sample_ms'],sequence=sample['sequence'])
            received=clock()
            if last_success is not None: gaps.append((received-last_success)*1000)
            last_success=received
        except (OSError,TimeoutError,ValueError,Rejected) as e:
            row.update(ok=False,error=f'{type(e).__name__}: {e}')
        after=clock(); row.update(completion_ms=(after-before)*1000,sent=client.sent-sent,retries=client.retries-retries)
        rows.append(row)
        # Never burst accumulated requests after a timeout/slow host.
        next_slot=max(slot+1,math.floor((after-start)*rate)+1)
        skipped+=max(0,min(next_slot,math.ceil(duration*rate))-(slot+1)); slot=next_slot
    elapsed=clock()-start; successful=[row for row in rows if row['ok']]
    counts=dict(sent=client.sent-initial['sent'],retries=client.retries-initial['retries'],
                tx_bytes=client.transport.tx_bytes-initial['tx_bytes'],rx_bytes=client.transport.rx_bytes-initial['rx_bytes'])
    return dict(rate_hz=rate,requested_seconds=duration,elapsed_seconds=elapsed,requests=len(rows),
                successful=len(successful),failed=len(rows)-len(successful),skipped_slots=skipped,
                successful_replies_per_second=len(successful)/elapsed if elapsed else 0,
                valid_frame_bytes_per_second=(31 if getattr(client.transport, "radio", False)==USB_V2 else 32)*len(successful)/elapsed if elapsed else 0,
                counts=counts,completion_ms=distribution([r['completion_ms'] for r in rows]),
                successful_completion_ms=distribution([r['completion_ms'] for r in successful]),
                successful_reply_gap_ms=distribution(gaps),latest=latest,requests_detail=rows)

def run_stream(client,mode,rate,duration):
    latest={}; counts={}; distinct={}; max_gap={}
    start_seq=client.stream_frames; lost=client.stream_lost
    initial_tx=client.transport.tx_bytes; initial_rx=client.transport.rx_bytes
    def collect(item):
        name=item['name']; counts[name]=counts.get(name,0)+1
        prior=latest.get(name)
        gap=(item['sample_ms']-prior['sample_ms'])&0xffffffff if prior else 0
        if not prior or gap: distinct[name]=distinct.get(name,0)+1
        max_gap[name]=max(max_gap.get(name,0),gap)
        latest[name]=item
    client.on_sample=collect
    try:
        client.subscribe(mode,rate)
        start=time.monotonic(); renew=start+.75
        while time.monotonic()-start<duration:
            client.receive_stream(.002)
            if time.monotonic()>=renew:
                client.subscribe(mode,rate)
                renew=time.monotonic()+.75
        elapsed=time.monotonic()-start
        successful=client.stream_frames-start_seq
        gaps=client.stream_lost-lost
        return dict(mode=mode,rate_hz=rate,elapsed_seconds=elapsed,successful=successful,
                    failed=gaps or int(not successful),sequence_gaps=gaps,skipped_slots=None,
                    frames_per_second=successful/elapsed,counts=counts,
                    tx_bytes=client.transport.tx_bytes-initial_tx,rx_bytes=client.transport.rx_bytes-initial_rx,
                    distinct_hz={k:v/elapsed for k,v in distinct.items()},max_sample_gap_ms=max_gap,latest=latest)
    finally:
        client.on_sample=None
        if client.stream_config: client.subscribe('overview',0)

def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--simulate',action='store_true')
    parser.add_argument('--profile',choices=PROFILES)
    parser.add_argument('--port')
    parser.add_argument('--baud',type=int,default=115200)
    parser.add_argument('--stream',choices=MODES,help='Subscribe without claiming the command session')
    parser.add_argument('--rates')
    parser.add_argument('--duration',type=float,default=10,help='seconds per rate')
    parser.add_argument('--groups',default='32,39,45,48,49')
    parser.add_argument('--timeout',type=float,default=.12)
    parser.add_argument('--attempts',type=int,default=3)
    parser.add_argument('--output',required=True,type=Path,help='new output directory; existing paths rejected')
    args=parser.parse_args(argv)
    rates_text=args.rates or ('250' if args.stream else '5,10,25,50')
    rates=[float(v) for v in rates_text.split(',')]; groups=[int(v) for v in args.groups.split(',')]
    if not 1<=len(rates)<=10 or not .1<=args.duration<=600: parser.error('Use 1..10 rates and duration 0.1..600 s')
    if args.stream:
        if any(r not in RATES or (MODES.index(args.stream)>=8 and r!=250) for r in rates):
            parser.error('Use 50,100,125,200,250 for streaming, 250 only for scope')
        rates=list(map(int,rates))
    elif any(not 1<=r<=60 for r in rates): parser.error('Use 1..60 Hz for polling')
    if not 1<=len(groups)<=18 or any(g not in GROUPS for g in groups): parser.error('Invalid telemetry groups')
    if not .001<=args.timeout<=5 or not 1<=args.attempts<=10: parser.error('Invalid timeout/attempts')
    if args.simulate and (args.profile or args.port): parser.error('Simulation cannot also select a serial device')
    if not args.simulate and (not args.profile or not args.port or '://' in args.port): parser.error('Select explicit profile and local serial port')
    args.output.mkdir(parents=True,exist_ok=False)
    transport=CountedTransport(NativeTransport() if args.simulate else SerialTransport(args.port,profile=args.profile,baud=args.baud))
    recorder=QueuedRecorder(args.output/'raw',dict(simulation=args.simulate,profile=args.profile or 'simulation',purpose='read_only_benchmark'))
    client=Client(transport,timeout=args.timeout,attempts=args.attempts,logger=recorder)
    report=dict(schema='g9.link-benchmark.v1',utc=datetime.now(timezone.utc).isoformat(),simulation=args.simulate,
                hardware_tested=False,profile=args.profile or 'simulation',port=args.port,baud=args.baud,
                timeout=args.timeout,attempts=args.attempts,groups=groups,stages=[],interrupted=False,
                interpretation=['Completion time includes serial transport, scheduling and retries; not one-way radio latency.',
                                'RC gaps, DWT and stack readings are lifetime maxima/minima since reset, not per-stage deltas.',
                                'Host reply gaps are not RC control-update gaps. Missing board metrics remain null.',
                                'No command ownership claimed. No control commands transmitted. Firmware identity not read back.'])
    try:
        for rate in rates:
            stage=run_stream(client,args.stream,rate,args.duration) if args.stream else run_stage(client,rate,args.duration,groups)
            report['stages'].append(stage)
            recorder.event('benchmark_stage',dict(rate_hz=rate,successful=stage['successful'],failed=stage['failed']))
            if args.stream:
                print(f"{args.stream}: {stage['frames_per_second']:.1f} frames/s, {stage['sequence_gaps']} gaps, {stage['distinct_hz']}")
                continue
            print(f"{rate:g} Hz: {stage['successful']} replies, {stage['failed']} failures, {stage['skipped_slots']} skipped slots",flush=True)
    except KeyboardInterrupt: report['interrupted']=True
    except Exception as e: report['error']=f'{type(e).__name__}: {e}'
    finally:
        try: client.close()
        except Exception as e: report['close_error']=f'{type(e).__name__}: {e}'
        recorder.close()
        report['recording']=recorder.status()
        report['hardware_tested']=not args.simulate and any(s['successful'] for s in report['stages'])
        root=Path(__file__).resolve().parent
        report['source_sha256']={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in
                                (root/n for n in ('benchmark.py','client.py','protocol.py','telemetry.py','transport.py','recording.py'))}
        (args.output/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    return 130 if report['interrupted'] else 1 if (report.get('error') or report.get('close_error') or
        report['recording']['error'] or any(s['failed'] for s in report['stages'])) else 0

if __name__=='__main__': raise SystemExit(main())
