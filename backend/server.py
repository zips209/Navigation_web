"""Same-origin local web adapter. BXI credentials never leave this process."""
import argparse
import gzip
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
from pathlib import Path
import secrets
import time
from urllib.parse import urlsplit, parse_qs, unquote
from backend.navigation.state import Adapter
from backend.robot.client import NavigationClient, ApiError

STATIC=Path(__file__).resolve().parents[1]/'frontend'
ASSETS = {
    "app.js": "app.js",
    "demo.js": "demo/demo.js",
    "index.html": "index.html",
    "library.js": "maps/library.js",
    "map-input.js": "shared/map-input.js",
    "map-renderer.js": "shared/map-renderer.js",
    "navigation.js": "navigation/app.js",
    "style.css": "style.css",
    "table-grasp.css": "demo/table-grasp.css",
    "table-grasp.js": "demo/table-grasp.js",
}

class Server(ThreadingHTTPServer):
    daemon_threads=True
    def __init__(self,address,adapter):
        self.adapter=adapter
        self.obstacles=None
        from backend.demo.workbench import WorkbenchGrasp
        self.grasp=WorkbenchGrasp(adapter,Path('/opt/bxi/config/grasp_web.json'))
        self.token=secrets.token_urlsafe(32)
        super().__init__(address,Handler)

class Handler(BaseHTTPRequestHandler):
    def log_message(self,*args):pass

    def reply(self,status,data,content_type='application/json; charset=utf-8'):
        raw=data if isinstance(data,bytes) else json.dumps(data,ensure_ascii=False,allow_nan=False,separators=(',',':')).encode()
        compressed=len(raw)>4096 and 'gzip' in self.headers.get('Accept-Encoding','')
        if compressed:raw=gzip.compress(raw,compresslevel=3)
        self.send_response(status)
        self.send_header('Content-Type',content_type)
        self.send_header('Content-Length',str(len(raw)))
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Content-Type-Options','nosniff')
        self.send_header('Content-Security-Policy',"default-src 'self'; script-src 'self'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'")
        self.send_header('Vary','Accept-Encoding')
        if compressed:self.send_header('Content-Encoding','gzip')
        self.end_headers();self.wfile.write(raw)

    def do_GET(self):self.handle_request(False)
    def do_POST(self):self.handle_request(True)

    def stream_motion(self,adapter):
        self.send_response(200)
        self.send_header('Content-Type','text/event-stream; charset=utf-8')
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Accel-Buffering','no')
        self.send_header('Connection','close')
        self.end_headers()
        last_seq=-1
        last_sent=0.0
        last_ping=time.monotonic()
        try:
            while not adapter.stop.is_set() and not getattr(self.server,'_BaseServer__shutdown_request',False):
                snap=adapter.wait_motion(last_seq,timeout=0.5)
                if snap is None:break
                now=time.monotonic()
                if snap['seq']!=last_seq or self.server.obstacles:
                    wait=0.033-(now-last_sent)
                    if wait>0:time.sleep(wait);snap=adapter.motion_snapshot()
                    if self.server.obstacles:
                        snap['obstacles']=self.server.obstacles.snapshot()
                    payload=json.dumps(snap,ensure_ascii=False,allow_nan=False,separators=(',',':'))
                    self.wfile.write(f'data:{payload}\n\n'.encode())
                    self.wfile.flush()
                    last_seq=snap['seq'];last_sent=time.monotonic();last_ping=last_sent
                elif now-last_ping>=10.0:
                    self.wfile.write(b': ping\n\n')
                    self.wfile.flush()
                    last_ping=now
        except (BrokenPipeError,ConnectionResetError,OSError):
            pass

    def stream_grasp(self):
        self.send_response(200)
        self.send_header('Content-Type','text/event-stream; charset=utf-8')
        self.send_header('Cache-Control','no-store')
        self.send_header('X-Accel-Buffering','no')
        self.send_header('Connection','close')
        self.end_headers()
        last=None
        last_send=time.monotonic()
        try:
            while not self.server.adapter.stop.is_set():
                current=self.server.grasp.snapshot()
                if current!=last:
                    payload=json.dumps(current,ensure_ascii=False,allow_nan=False,separators=(',',':'))
                    self.wfile.write(f'data:{payload}\n\n'.encode())
                    self.wfile.flush()
                    last=current;last_send=time.monotonic()
                elif time.monotonic()-last_send>=10:
                    self.wfile.write(b': ping\n\n');self.wfile.flush();last_send=time.monotonic()
                self.server.adapter.stop.wait(.25)
        except OSError:
            pass

    def handle_request(self,write):
        try:
            url=urlsplit(self.path);path=url.path;a=self.server.adapter
            if write:
                if not secrets.compare_digest(self.headers.get('X-CSRF-Token',''),self.server.token):
                    return self.reply(403,{'error':'页面会话已失效，请刷新页面'})
                length=int(self.headers.get('Content-Length','0'))
                if path=='/api/estop':
                    if length>0:self.rfile.read(length)
                    self.server.grasp.cancel()
                    return self.reply(200,a.emergency_stop())
                if length<=0:raise ValueError('请求内容为空')
                if path=='/api/command':
                    body=json.loads(self.rfile.read(length))
                    if not isinstance(body,dict) or not isinstance(body.get('op'),str):raise ValueError('操作格式不正确')
                    if body['op']=='estop':
                        self.server.grasp.cancel();result=a.emergency_stop()
                    elif body['op'] in ('start_mapping','save_mapping','select_map','relocate','demo_plan','demo_localize_scan',
                                         'navigate','demo_navigate','pause','resume','cancel','clear_estop','stop_services') and self.server.grasp.snapshot()['active']:
                        return self.reply(409,{'error':'抓取任务正在运行，可使用结束抓取任务或导航急停'})
                    elif body['op']=='demo_navigate' and body.get('auto_grasp') is True:
                        self.server.grasp.start(body)
                        result=a.snapshot()
                    else:
                        if body['op']=='select_map' and body.get('demo_init') is True:
                            self.server.grasp.initialize()
                        result=a.command(body['op'],body)
                elif path=='/api/table-grasp':
                    body=json.loads(self.rfile.read(length))
                    result=self.server.grasp.command(body)
                elif path=='/api/library/import':
                    result=a.library.import_pcd(self.rfile,length,unquote(self.headers.get('X-Filename','')))
                    a.library.catalog(a.maps)
                else:return self.reply(404,{'error':'接口不存在'})
                return self.reply(200,result)
            asset = 'index.html' if path == '/' else path.removeprefix('/')
            if asset in ASSETS:
                file = STATIC / ASSETS[asset]
                mime={'.html':'text/html; charset=utf-8','.js':'text/javascript; charset=utf-8','.css':'text/css; charset=utf-8'}
                return self.reply(200,file.read_bytes(),mime[file.suffix])
            if path=='/api/session':result={'token':self.server.token}
            elif path=='/api/stream':return self.stream_motion(a)
            elif path=='/api/state':result=a.snapshot()
            elif path=='/api/table-grasp':result=self.server.grasp.snapshot()
            elif path=='/api/table-grasp/stream':return self.stream_grasp()
            elif path=='/api/cloud':
                q=parse_qs(url.query,keep_blank_values=True)
                result=a.cloud(q.get('map_version',[None])[0])
            elif path=='/api/library/maps':result=a.library.catalog(a.maps)
            elif path=='/api/library/cloud':
                q=parse_qs(url.query)
                result=a.library.cloud(q.get('id',[''])[0],q.get('quality',['normal'])[0])
            else:return self.reply(404,{'error':'接口不存在'})
            self.reply(200,result)
        except (BrokenPipeError,ConnectionResetError):pass
        except ApiError as exc:self.reply(exc.status if 400<=exc.status<600 else 502,{'error':str(exc)})
        except (ValueError,KeyError,TypeError,UnicodeError) as exc:self.reply(400,{'error':str(exc)})
        except Exception:
            logging.exception('Local adapter request failed')
            self.reply(502,{'error':'本地适配后台处理失败，请检查服务日志'})


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--host',default='0.0.0.0');parser.add_argument('--port',type=int,default=8090)
    parser.add_argument('--data-root',default='/var/lib/bxi/navigation-web')
    parser.add_argument('--maps-root',default='/var/lib/bxi/maps')
    args=parser.parse_args()
    adapter=Adapter(NavigationClient(),args.data_root,args.maps_root)
    from backend.robot.ownership import ControlOwnership
    adapter.ownership=ControlOwnership(adapter.receive_ownership,adapter.receive_gait)
    from backend.robot.head_scan import HeadScan
    adapter.head_scan=HeadScan(adapter.ownership.node)
    adapter.start()
    server=Server((args.host,args.port),adapter)
    from backend.robot.perception.obstacles import ObstacleMonitor
    server.obstacles=adapter.obstacles=ObstacleMonitor.subscribe(adapter.ownership.node)
    try:server.serve_forever()
    finally:
        adapter.stop.set()
        adapter.scan_cancel.set()
        with adapter._stream_cond:adapter._stream_cond.notify_all()
        adapter.ownership.close();server.server_close()

if __name__=='__main__':main()
