"""Loopback-only editor for points bound to an official AimDK map."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit
import cv2
import yaml
from .official_map import load_binding, world_to_pixel
from .navigation_parameters import validate_navigation

PAGE = '''<!doctype html><meta charset="utf-8"><title>官方地图地点编辑</title>
<style>body{font:16px sans-serif;background:#f3f4f5;margin:24px}button,input,select{font:inherit;margin:5px;padding:7px}canvas{max-width:100%;background:#ccc;touch-action:none}#note{white-space:pre-wrap}</style>
<h2>官方地图地点编辑</h2><p>选择地点或新增地点，在地图上按住并拖动：起点为机器人站位，箭头为朝向。修改后点击保存。</p>
<select id="points"></select><button id="add">新增地点</button><button id="remove">删除所选地点</button>
<input id="name" placeholder="地点名称，例如桌子"><button id="save">保存</button><button id="reload">重新加载</button>
<p>去程速度（m/s，留空使用启动参数）<input id="speed" type="number" min="0.01" max="0.8" step="0.01">目标受阻范围（m，留空使用启动参数）<input id="radius" type="number" min="0.25" step="0.05"></p>
<p id="note"></p><canvas id="map"></canvas>
<script>
const c=document.querySelector('#map'),ctx=c.getContext('2d'),sel=document.querySelector('#points'),nameInput=document.querySelector('#name'),note=document.querySelector('#note');
let state,points=[],selected=0,start=null;const image=new Image();
function pixel(p){const m=state.map;return [m.origin_u+p.x*m.pixels_per_meter,m.origin_v-p.y*m.pixels_per_meter]}
function render(){ctx.drawImage(image,0,0);points.forEach((p,i)=>{const [x,y]=pixel(p);ctx.strokeStyle=i===selected?'#e23b20':'#09864c';ctx.fillStyle=ctx.strokeStyle;ctx.lineWidth=3;ctx.beginPath();ctx.arc(x,y,5,0,2*Math.PI);ctx.fill();ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(x+24*Math.cos(p.yaw),y-24*Math.sin(p.yaw));ctx.stroke();ctx.font='15px sans-serif';ctx.fillText(p.name,x+8,y+15)})}
function settings(){const n=points[selected]?.navigation||{};document.querySelector('#speed').value=n.max_speed??'';document.querySelector('#radius').value=n.target_radius??''}
for(const [id,key] of [['speed','max_speed'],['radius','target_radius']])document.querySelector('#'+id).onchange=e=>{const p=points[selected];if(!p)return;const n={...(p.navigation||{})};if(e.target.value==='')delete n[key];else n[key]=Number(e.target.value);p.navigation=n;note.textContent='已修改导航参数，点击保存生效'};
function list(){sel.replaceChildren();points.forEach((p,i)=>{let o=document.createElement('option');o.value=i;o.textContent=p.name;sel.append(o)});selected=Math.max(0,Math.min(selected,points.length-1));sel.value=selected;nameInput.value=points[selected]?.name||'';settings();render()}
async function load(){let r=await fetch('/api/state');if(!r.ok)throw Error(await r.text());state=await r.json();points=state.route.waypoints;image.onload=()=>{c.width=image.width;c.height=image.height;list()};image.src='/api/map-image?t='+Date.now();note.textContent='地图：'+state.map.map_name+'；地点数：'+points.length}
function coords(e){let r=c.getBoundingClientRect();return [(e.clientX-r.left)*c.width/r.width,(e.clientY-r.top)*c.height/r.height]}
c.onpointerdown=e=>{if(!points[selected])return;start=coords(e);c.setPointerCapture(e.pointerId)};
c.onpointerup=e=>{if(!start)return;let end=coords(e),m=state.map,p=points[selected];p.x=(start[0]-m.origin_u)/m.pixels_per_meter;p.y=-(start[1]-m.origin_v)/m.pixels_per_meter;if(Math.hypot(end[0]-start[0],end[1]-start[1])>2)p.yaw=Math.atan2(start[1]-end[1],end[0]-start[0]);start=null;render();note.textContent='已修改，点击保存生效'};
sel.onchange=()=>{selected=Number(sel.value);nameInput.value=points[selected].name;settings();render()};
nameInput.onchange=()=>{if(points[selected]){points[selected].name=nameInput.value.trim();list()}};
document.querySelector('#add').onclick=()=>{let label=prompt('请输入地点名称');if(!label?.trim())return;points.push({id:'point_'+Date.now(),name:label.trim(),x:0,y:0,yaw:0});selected=points.length-1;list();note.textContent='请在地图中拖动设置位置和朝向，然后保存'};
document.querySelector('#remove').onclick=()=>{if(points[selected]&&confirm('删除 '+points[selected].name+'？')){points.splice(selected,1);list()}};
document.querySelector('#save').onclick=async()=>{try{let r=await fetch('/api/waypoints',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({revision:state.route.revision,waypoints:points})});let d=await r.json();if(!r.ok)throw Error(d.error);state.route=d.route;note.textContent='保存成功'}catch(e){note.textContent=e.message}};
document.querySelector('#reload').onclick=()=>load().catch(e=>note.textContent=e.message);load().catch(e=>note.textContent=e.message);
</script>'''


class Store:
    def __init__(self, scene):
        self.scene = Path(scene)
        self.path = self.scene/'points.yaml'
        self.lock = threading.RLock()
        self.binding = load_binding(self.scene/'official_map.json',self.path)

    def read(self):
        with self.lock:
            load_binding(self.scene/'official_map.json',self.path)
            data = self.path.read_bytes()
            doc = yaml.safe_load(data)
            return dict(map=self.binding, route=dict(revision=hashlib.sha256(data).hexdigest(),
                name=doc.get('name',''), frame_id='map', waypoints=doc['waypoints']))

    def save(self, payload):
        with self.lock:
            state = self.read()
            if payload.get('revision') != state['route']['revision']:
                raise ValueError('文件已被修改，请重新加载再保存')
            points = payload.get('waypoints')
            if not isinstance(points,list): raise ValueError('waypoints必须为列表')
            ids, names = set(), set()
            for p in points:
                if not isinstance(p,dict): raise ValueError('地点格式无效')
                identifier, name = p.get('id'), p.get('name')
                if isinstance(identifier,bool) or not isinstance(identifier,(str,int)) or not str(identifier).strip():
                    raise ValueError('地点ID无效')
                if not isinstance(name,str) or not name.strip(): raise ValueError('地点名称不能为空')
                p['name'] = name.strip()
                if str(identifier) in ids or p['name'] in names: raise ValueError('地点ID或名称重复')
                ids.add(str(identifier)); names.add(p['name'])
                validate_navigation(p.get('navigation', {}))
                for k in ('x','y','yaw'):
                    v=p.get(k)
                    if isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v):
                        raise ValueError('位置与朝向必须为有限数字')
                u,v=world_to_pixel(self.binding,p['x'],p['y'])
                if not 0<=u<self.binding['width'] or not 0<=v<self.binding['height']:
                    raise ValueError('地点位置超出地图范围')
            doc = yaml.safe_load(self.path.read_text())
            doc['waypoints'] = points
            backup = self.path.with_suffix('.yaml.bak')
            backup.write_bytes(self.path.read_bytes())
            with tempfile.NamedTemporaryFile(mode='w',dir=self.scene,delete=False) as f:
                yaml.safe_dump(doc,f,allow_unicode=True,sort_keys=False)
                temporary=f.name
            os.replace(temporary,self.path)
            return dict(ok=True,route=self.read()['route'])


def handler(store):
    class Handler(BaseHTTPRequestHandler):
        def respond(self,code,data,kind='application/json; charset=utf-8'):
            if not isinstance(data,bytes): data=json.dumps(data,ensure_ascii=False).encode()
            self.send_response(code);self.send_header('Content-Type',kind)
            self.send_header('Content-Length',str(len(data)));self.send_header('Cache-Control','no-store')
            self.end_headers();self.wfile.write(data)

        def do_GET(self):
            try:
                path=urlsplit(self.path).path
                if path=='/': self.respond(200,PAGE.encode(),'text/html; charset=utf-8')
                elif path=='/api/state': self.respond(200,store.read())
                elif path=='/api/map-image':
                    img=cv2.imread(str(store.scene/'map.pgm'),cv2.IMREAD_GRAYSCALE)
                    if img is None: raise ValueError('地图图像不可用')
                    ok,png=cv2.imencode('.png',img)
                    if not ok: raise ValueError('地图编码失败')
                    self.respond(200,png.tobytes(),'image/png')
                else: self.respond(404,dict(error='Not found'))
            except Exception as exc: self.respond(400,dict(error=str(exc)))

        def do_POST(self):
            try:
                if urlsplit(self.path).path!='/api/waypoints': return self.respond(404,dict(error='Not found'))
                origin=self.headers.get('Origin')
                if origin and origin!='http://'+self.headers.get('Host',''):
                    return self.respond(403,dict(error='Origin rejected'))
                length=int(self.headers.get('Content-Length','0'))
                if not 0<length<=1048576: raise ValueError('请求大小无效')
                payload=json.loads(self.rfile.read(length))
                if not isinstance(payload,dict): raise ValueError('请求格式无效')
                self.respond(200,store.save(payload))
            except Exception as exc: self.respond(400,dict(error=str(exc)))
    return Handler


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--map-yaml',required=True)
    parser.add_argument('--route-file',required=True)
    parser.add_argument('--port',type=int,default=8092)
    parser.add_argument('--no-browser',action='store_true')
    args=parser.parse_args()
    scene=Path(args.route_file).resolve().parent
    if Path(args.map_yaml).resolve()!=scene/'map.yaml' or Path(args.route_file).name!='points.yaml':
        parser.error('请指定同一官方场景的map.yaml和points.yaml')
    server=ThreadingHTTPServer(('127.0.0.1',args.port),handler(Store(scene)))
    print(f'官方地图地点编辑：http://127.0.0.1:{args.port}/',flush=True)
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally: server.server_close()


if __name__=='__main__': main()
