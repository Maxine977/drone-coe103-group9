"""Local-only HTTP application. All aircraft actions go through Station's worker."""
from __future__ import annotations
import io
import json
import mimetypes
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import queue
import secrets
import tempfile
import zipfile
from urllib.parse import urlsplit, unquote, quote, parse_qs
from .parameters import CATALOG
from .recording import export_csv, recording_parts
from .transport import PROFILES

WEB=Path(__file__).with_name('web')

def make_server(station, port=8765):
    token=secrets.token_urlsafe(32)
    class Handler(BaseHTTPRequestHandler):
        def log_message(self,*args): pass
        def begin_response(self,code,size,content_type,filename=None):
            self.send_response(code); self.send_header('Content-Type',content_type); self.send_header('Content-Length',str(size))
            self.send_header('Cache-Control','no-store'); self.send_header('X-Content-Type-Options','nosniff')
            self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; img-src 'self' data:; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'; form-action 'self'")
            if filename: self.send_header('Content-Disposition',f"attachment; filename*=UTF-8''{quote(filename)}")
            self.end_headers()
        def send_data(self,code,data,content_type='application/json; charset=utf-8'):
            if not isinstance(data,bytes): data=json.dumps(data,ensure_ascii=False,allow_nan=False).encode('utf-8')
            self.begin_response(code,len(data),content_type)
            self.wfile.write(data)
        def download(self,stream,content_type,name):
            size=stream.seek(0,2)
            stream.seek(0)
            self.begin_response(200,size,content_type,name)
            try:
                while size:
                    chunk=stream.read(min(size,65536))
                    if not chunk: break
                    self.wfile.write(chunk)
                    size-=len(chunk)
            except OSError:
                self.close_connection=True
        def allowed_host(self):
            return self.headers.get('Host') in (f'127.0.0.1:{self.server.server_port}',f'localhost:{self.server.server_port}')
        def do_GET(self):
            if not self.allowed_host(): self.send_data(403,{'error':'Invalid host'}); return
            path=unquote(urlsplit(self.path).path)
            try:
                if path=='/api/state':
                    query=parse_qs(urlsplit(self.path).query)
                    if 'after' in query:
                        cursor=query['after'][0]
                        if not cursor.isdecimal() or len(cursor)>20:
                            self.send_data(400,{'error':'Invalid cursor'}); return
                        snapshot=station.snapshot(int(cursor),query.get('epoch',[None])[0])
                    else:
                        snapshot=station.snapshot()
                    self.send_data(200,dict(snapshot,token=token)); return
                if path=='/api/catalog': self.send_data(200,dict(parameters=station.parameter_catalog(),profiles=PROFILES)); return
                if path=='/api/logs': self.send_data(200,station.logs()); return
                if path=='/api/ports':
                    try:
                        from serial.tools.list_ports import comports
                        ports=[dict(device=p.device,description=p.description) for p in comports()]
                    except ImportError: ports=[]
                    self.send_data(200,ports); return
                if path.startswith('/api/job/'): self.send_data(200,station.result(path[9:])); return
                if path.startswith('/api/log/'):
                    parts=recording_parts(station.log_path(path[9:]))
                    if len(parts)==1:
                        with parts[0].open('rb') as raw:
                            self.download(raw,'application/x-ndjson',parts[0].name)
                    else:
                        with tempfile.TemporaryFile() as raw:
                            with zipfile.ZipFile(raw,'w') as archive:
                                for part in parts: archive.write(part,part.name)
                            self.download(raw,'application/zip',parts[0].stem.rsplit('-',1)[0]+'.zip')
                    return
                if path.startswith('/api/csv/'):
                    p=station.log_path(path[9:])
                    # Validate through the terminal record before committing HTTP 200.
                    with tempfile.TemporaryFile() as raw:
                        with io.TextIOWrapper(raw,encoding='utf-8-sig',newline='') as output:
                            export_csv(p,output)
                            output.flush()
                            self.download(raw,'text/csv; charset=utf-8',p.stem+'.csv')
                    return
                relative='index.html' if path=='/' else path.lstrip('/')
                file=(WEB/relative).resolve()
                if not file.is_relative_to(WEB.resolve()) or not file.is_file(): self.send_data(404,{'error':'Not found'}); return
                self.send_data(200,file.read_bytes(),mimetypes.guess_type(file.name)[0] or 'application/octet-stream')
            except (ValueError,KeyError,OSError) as e: self.send_data(400,{'error':str(e)})
        def do_POST(self):
            origin=self.headers.get('Origin')
            if not self.allowed_host() or self.headers.get('X-G9-Token')!=token or (
                origin and origin not in (f'http://127.0.0.1:{self.server.server_port}',f'http://localhost:{self.server.server_port}')):
                self.send_data(403,{'error':'Local session token required'}); return
            if self.path!='/api/action': self.send_data(404,{'error':'Not found'}); return
            try:
                size=int(self.headers.get('Content-Length','0'))
                if not 1<=size<=65536: raise ValueError('Request must be 1..65536 bytes')
                request=json.loads(self.rfile.read(size))
                if not isinstance(request,dict) or not isinstance(request.get('action'),str) or not isinstance(request.get('args',{}),dict):
                    raise ValueError('Invalid action request')
                key=station.submit(request['action'],request.get('args',{}),request.get('key'))
                self.send_data(202,{'job':key})
            except queue.Full: self.send_data(429,{'error':'Operation queue full'})
            except (ValueError,KeyError,TypeError) as e: self.send_data(400,{'error':str(e)})
    server=ThreadingHTTPServer(('127.0.0.1',port),Handler)
    server.daemon_threads=True
    return server
