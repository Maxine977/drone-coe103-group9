from __future__ import annotations
import argparse
from pathlib import Path
import sys
import threading
import webbrowser
from .recording import export_file

def main():
    parser=argparse.ArgumentParser(description='Group 9 flight laboratory; local UI, serial telemetry and native simulation')
    sub=parser.add_subparsers(dest='mode')
    export=sub.add_parser('export',help='Convert a raw recording into long-form CSV')
    export.add_argument('source',type=Path); export.add_argument('destination',type=Path)
    parser.add_argument('--port',type=int,default=8765,help='Local HTTP port')
    parser.add_argument('--simulate',action='store_true',help='Connect the real C++ core to the simulated sensor/plant rig')
    parser.add_argument('--no-browser',action='store_true')
    parser.add_argument('--logs',type=Path,default=Path('build/recordings'))
    args=parser.parse_args()
    if args.mode=='export':
        try: export_file(args.source,args.destination)
        except (ValueError,OSError) as e: parser.error(str(e))
        print(args.destination); return 0
    from .station import Station
    from .server import make_server
    station=Station(args.logs)
    try:
        server=make_server(station,args.port)
        if args.simulate: station.submit('connect',{'profile':'simulation'})
        url=f'http://127.0.0.1:{server.server_port}/'
        print(f'Group 9 Flight Lab: {url}',flush=True)
        print('Local access only. Ctrl+C closes the link; it does not issue a flight command.',flush=True)
        if not args.no_browser: threading.Timer(.6,lambda:webbrowser.open(url)).start()
        try: server.serve_forever(poll_interval=.2)
        except KeyboardInterrupt: pass
        finally: server.server_close()
    finally: station.close()
    return 0

if __name__=='__main__': sys.exit(main())
