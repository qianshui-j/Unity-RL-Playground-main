"""Interactive ROS camera viewer: scan graspable objects and click to grasp.

Serves an MJPEG preview with grasp-region overlays. ``POST /scan`` detects every
catalog target; click a box (or ``POST /grasp``) publishes a forced bbox and
sends the Grasp action so grounding uses that click instead of re-selecting.
"""
from __future__ import annotations

import argparse
import base64
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time
import traceback
import uuid
from pathlib import Path
from urllib.parse import urlparse

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Point32, PolygonStamped
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String, Header
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from tf2_ros import Buffer, TransformListener
import yaml

from x2_arm import ArmSide, X2IKConfig, create_ik_solver
from x2_arm.hardware_node import joint_states_to_arm_pos
from x2_grasp.action import ExecuteCommand, Grasp
from x2_grasp.ark_http import ArkHttpClient, completion_content
from x2_grasp.grounding import (
    build_catalog_prompt,
    detect_mime_type,
)
from .scan_response import completion_text, parse_scan_response, persist_scan_response
from x2_grasp.target_catalog import (
    DEFAULT_TARGET_ALIASES,
    DEFAULT_TARGET_DESCRIPTIONS,
    DEFAULT_TARGET_NAMES,
    build_target_catalog,
)

GRASP_X = (0.18, 0.42)
CENTERLINE = 0.10
TARGET_Y = (-0.60, 0.60)
GRASP_Z = 0.18223001108115544
DISPLAY_MAX_W = 960
# Field standing posture measured on this robot (base_link joint order).
STAND_ARM_POS = [
    0.374, -0.045, -0.016, -1.139, 0.011, 0.005, -0.007,
    0.391, 0.051, 0.000, -1.140, 0.000, 0.150, 0.000,
]

PAGE = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>X2 点击抓取</title><style>
:root{--bg:#111820;--card:#1a2430;--text:#e5edf4;--muted:#9bacbc;--ok:#73e3b0;--warn:#ffca79;--accent:#4ea1ff}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:15px/1.45 system-ui;padding:20px}
main{max-width:1100px;margin:auto}h1{font:600 22px system-ui;margin:0 0 8px}
.toolbar{display:flex;flex-wrap:wrap;gap:10px;align-items:center;margin:12px 0}
button{background:var(--accent);color:#061018;border:0;border-radius:8px;padding:10px 16px;font-weight:600;cursor:pointer}
button:disabled{opacity:.5;cursor:wait}.ghost{background:#2a3644;color:var(--text)}
#status{color:var(--warn);min-height:1.4em}.ok{color:var(--ok)!important}
.legend{display:flex;flex-wrap:wrap;gap:12px;color:var(--muted);font-size:13px;margin:8px 0 12px}
.sw{display:inline-block;width:12px;height:12px;border-radius:3px;margin-right:5px;vertical-align:-1px}
.stage{position:relative;background:#000;border-radius:12px;overflow:hidden;aspect-ratio:16/9}
.stage img,.stage canvas{position:absolute;inset:0;width:100%;height:100%;object-fit:contain}
.stage canvas{cursor:crosshair}
#list{margin-top:14px;display:grid;gap:8px}
.item{background:var(--card);border-radius:10px;padding:10px 12px;display:flex;justify-content:space-between;gap:12px;align-items:center;cursor:pointer;border:1px solid transparent}
.item:hover,.item.active{border-color:var(--accent)}
small{color:var(--muted);overflow-wrap:anywhere}
</style><main>
<h1>X2 · 点击抓取</h1>
<div class="legend">
  <span><i class="sw" style="background:#2ecc71"></i>右臂可抓区</span>
  <span><i class="sw" style="background:#777"></i>左侧无夹爪，不可抓取</span>
  <span><i class="sw" style="background:#e74c3c"></i>中线禁区</span>
  <span><i class="sw" style="background:#f1c40f"></i>可点击目标</span>
</div>
<div class="toolbar">
  <button id="scan">立即扫描</button>
  <button id="auto" class="ghost">停止自动扫描</button>
  <button id="clear" class="ghost">清除框选</button>
  <button id="reset" class="ghost" hidden>手臂复位</button>
  <span id="status">等待相机画面…</span>
</div>
<div class="stage"><img id="feed" alt="camera"><canvas id="overlay"></canvas></div>
<div id="list"></div>
<p><small id="topic"></small></p>
</main>
<script>
const feed=document.getElementById('feed');
const canvas=document.getElementById('overlay');
const ctx=canvas.getContext('2d');
const statusEl=document.getElementById('status');
const listEl=document.getElementById('list');
const autoBtn=document.getElementById('auto');
let detections=[];
let meta={raw_width:1280,raw_height:720,display_width:960,display_height:540,rotated:true};
let autoScan=true;
let scanning=false;
let grasping=false;
let resetting=false;
let serverBusy=false;
let graspEnabled=false;
let scanFeedback='';
let fetchStage='';
// Poll snapshots instead of multipart MJPEG — more reliable through SSH/Electron.
let feedObjectUrl='';
async function tickFrame(){
  if(document.hidden) return;
  try{
    const r=await fetch('/frame.jpg?t='+Date.now(),{cache:'no-store'});
    if(!r.ok) return; // Keep the last frame; status explains a paused/disconnected feed.
    const blob=await r.blob();
    const url=URL.createObjectURL(blob);
    feed.src=url;
    if(feedObjectUrl) URL.revokeObjectURL(feedObjectUrl);
    feedObjectUrl=url;
  }catch(e){}
}
tickFrame();
setInterval(tickFrame, 200);
document.addEventListener('visibilitychange', ()=>{ if(!document.hidden) tickFrame(); });

function setStatus(text, ok=false){
  statusEl.textContent=text;
  statusEl.className=ok?'ok':'';
}

function syncAutoBtn(){
  autoBtn.textContent=autoScan?'停止自动扫描':'开启自动扫描';
}

function mapRawToDisplay(x,y){
  const sx=meta.display_width/meta.raw_width;
  const sy=meta.display_height/meta.raw_height;
  let u=x*sx, v=y*sy;
  if(meta.rotated){
    u=meta.display_width-1-u;
    v=meta.display_height-1-v;
  }
  return [u,v];
}

function mapClientToRaw(cx,cy){
  const rect=canvas.getBoundingClientRect();
  const uDisp=(cx-rect.left)/rect.width*meta.display_width;
  const vDisp=(cy-rect.top)/rect.height*meta.display_height;
  let u=uDisp, v=vDisp;
  if(meta.rotated){
    u=meta.display_width-1-uDisp;
    v=meta.display_height-1-vDisp;
  }
  return [u*meta.raw_width/meta.display_width, v*meta.raw_height/meta.display_height];
}

function draw(){
  canvas.width=meta.display_width;
  canvas.height=meta.display_height;
  ctx.clearRect(0,0,canvas.width,canvas.height);
  detections.forEach((d,i)=>{
    const [x0,y0]=mapRawToDisplay(d.x_min,d.y_min);
    const [x1,y1]=mapRawToDisplay(d.x_max,d.y_max);
    const left=Math.min(x0,x1), top=Math.min(y0,y1);
    const w=Math.abs(x1-x0), h=Math.abs(y1-y0);
    ctx.strokeStyle='#f1c40f';
    ctx.lineWidth=3;
    ctx.strokeRect(left,top,w,h);
    ctx.fillStyle='rgba(241,196,15,0.18)';
    ctx.fillRect(left,top,w,h);
    ctx.fillStyle='#f1c40f';
    ctx.font='600 16px system-ui';
    ctx.fillText(`${i+1}. ${d.target}`, left+6, Math.max(18, top-6));
  });
}

function renderList(){
  listEl.innerHTML='';
  if(!detections.length){
    listEl.innerHTML='<div class="item">尚未扫描到可抓物体</div>';
    return;
  }
  detections.forEach((d,i)=>{
    const el=document.createElement('div');
    el.className='item';
    el.innerHTML=`<div><strong>${i+1}. ${d.target}</strong><br><small>${d.label||''} · (${d.x_min},${d.y_min})-(${d.x_max},${d.y_max})</small></div><button>抓取</button>`;
    el.querySelector('button').onclick=(ev)=>{ev.stopPropagation(); grasp(i);};
    el.querySelector('button').disabled=!graspEnabled;
    el.onclick=()=>grasp(i);
    listEl.appendChild(el);
  });
}

async function refreshDetections(){
  try{
    const s=await (await fetch('/detections',{cache:'no-store'})).json();
    detections=s.detections||[];
    renderList(); draw();
  }catch(e){}
}

async function refreshStatus(){
  try{
    const s=await (await fetch('/status',{cache:'no-store'})).json();
    meta={
      raw_width:s.raw_width||s.width||1280,
      raw_height:s.raw_height||s.height||720,
      display_width:s.display_width||960,
      display_height:s.display_height||Math.round((s.raw_height||720)*960/(s.raw_width||1280)),
      rotated:!!s.rotated
    };
    serverBusy=!!(s.grasp_busy||s.scan_busy);
    graspEnabled=!!s.fetch_enabled;
    if(fetchStage!==s.fetch_stage){ scanFeedback=''; fetchStage=s.fetch_stage; }
    document.getElementById('topic').textContent=s.topic||'';
    if(grasping) return;
    if(s.age_seconds==null) setStatus('等待相机画面…');
    else if(s.age_seconds>2) setStatus('画面已中断');
    else if(scanning||s.scan_busy) setStatus(`实时扫描中 · ${detections.length} 个目标`, true);
    else if(autoScan) setStatus(`等待下一轮扫描 · ${detections.length} 个目标`, true);
    else setStatus(`实时 · ${s.width}×${s.height} · ${detections.length} 个目标`, true);
    if(!s.fetch_enabled) setStatus(s.fetch_message||'当前仅可扫描查看目标');
    if(scanFeedback && !scanning && !s.scan_busy) setStatus(scanFeedback);
    if((s.detections||0)!==detections.length || s.scan_seq!==meta._scanSeq){
      meta._scanSeq=s.scan_seq;
      await refreshDetections();
    } else draw();
  }catch(e){ if(!grasping) setStatus('连接中断'); }
}

async function scan(manual=false){
  if(grasping||resetting||scanning){
    if(manual) setStatus(scanning?'已有识别进行中，请等待结果':'任务正在执行，请稍后扫描');
    return false;
  }
  const btn=document.getElementById('scan');
  scanning=true;
  scanFeedback='';
  if(manual) btn.disabled=true;
  if(!autoScan||manual) setStatus('正在扫描可抓物体…');
  try{
    const s=await (await fetch('/scan',{method:'POST'})).json();
    if(!s.ok){
      if(s.busy && !manual) return false;
      throw new Error(s.error||'扫描失败');
    }
    detections=s.detections||[];
    renderList(); draw();
    if(!autoScan||manual){
      scanFeedback=detections.length?`扫描到 ${detections.length} 个物体，${graspEnabled?'点击框或列表抓取':'当前仅可查看，抓取未就绪'}`:'未识别到可抓物体';
      setStatus(scanFeedback, !!detections.length);
    }
    return true;
  }catch(e){
    scanFeedback=String(e.message||e);
    if(!grasping) setStatus(scanFeedback);
    return false;
  }finally{
    scanning=false;
    btn.disabled=false;
  }
}

async function autoScanLoop(){
  while(true){
    // The fetch workflow owns recognition during visual_search/search_approach.
    // A stale status snapshot can leave graspEnabled true for one polling
    // cycle, so the stage must also explicitly be the user-selection stage
    // before the browser starts another scan.
    const fetchAllowsAutoScan = !graspEnabled || fetchStage === 'waiting_for_selection';
    if(!document.hidden && autoScan && graspEnabled && fetchAllowsAutoScan && !grasping && !resetting && !scanning){
      await scan(false);
      await new Promise(r=>setTimeout(r, 400));
    }else{
      await new Promise(r=>setTimeout(r, 300));
    }
  }
}

async function grasp(index){
  if(grasping||resetting) return;
  if(!graspEnabled){ setStatus('当前仅可扫描查看目标，抓取任务未就绪'); return; }
  scanFeedback='';
  grasping=true;
  setStatus(`正在抓取目标 ${index+1}…`);
  try{
    const s=await (await fetch('/grasp',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({index})})).json();
    if(!s.ok) throw new Error(s.error||'抓取失败');
    if(s.success){
      setStatus(`抓取成功：${s.target}`, true);
    }else{
      const detail=(s.error||'规划/执行失败').trim();
      setStatus(`抓取失败：${s.target} · ${detail}`);
    }
  }catch(e){ setStatus(String(e.message||e)); }
  finally{ grasping=false; }
}

async function resetArms(){
  if(grasping||resetting) return;
  resetting=true;
  const btn=document.getElementById('reset');
  btn.disabled=true;
  setStatus('正在手臂复位…');
  try{
    const s=await (await fetch('/reset_arms',{method:'POST'})).json();
    if(!s.ok) throw new Error(s.error||'复位失败');
    setStatus(`手臂已复位${s.lifted?'（先抬离桌面）':''}`, true);
  }catch(e){ setStatus(String(e.message||e)); }
  finally{
    resetting=false;
    btn.disabled=false;
  }
}

canvas.addEventListener('click', (ev)=>{
  if(!detections.length||grasping||resetting) return;
  const [rx,ry]=mapClientToRaw(ev.clientX,ev.clientY);
  let best=-1, bestArea=Infinity;
  detections.forEach((d,i)=>{
    if(rx>=d.x_min && rx<=d.x_max && ry>=d.y_min && ry<=d.y_max){
      const area=(d.x_max-d.x_min)*(d.y_max-d.y_min);
      if(area<bestArea){best=i; bestArea=area;}
    }
  });
  if(best>=0) grasp(best);
});
document.getElementById('scan').onclick=()=>scan(true);
autoBtn.onclick=()=>{
  autoScan=!autoScan;
  syncAutoBtn();
  setStatus(autoScan?'已开启抓取前自动扫描':'已停止自动扫描', true);
};
document.getElementById('clear').onclick=()=>{detections=[]; renderList(); draw(); setStatus('已清除框选', true);};
document.getElementById('reset').onclick=()=>resetArms();
syncAutoBtn();
setInterval(refreshStatus, 700);
refreshDetections().then(refreshStatus);
autoScanLoop();
</script></html>'''


def _quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def _project(points_base, transform, camera_info):
    R = _quat_to_R(transform.transform.rotation)
    t = transform.transform.translation
    tvec = np.array([t.x, t.y, t.z], dtype=np.float64)
    fx, fy = camera_info.k[0], camera_info.k[4]
    cx, cy = camera_info.k[2], camera_info.k[5]
    pixels = []
    for p in points_base:
        cam = R @ np.asarray(p, dtype=np.float64) + tvec
        if cam[2] <= 0.05:
            return None
        pixels.append((fx * cam[0] / cam[2] + cx, fy * cam[1] / cam[2] + cy))
    return np.array(pixels, dtype=np.float32)


def _fill_poly(frame, pts, color, alpha=0.28):
    if pts is None or len(pts) < 3:
        return
    overlay = frame.copy()
    cv2.fillPoly(overlay, [pts.astype(np.int32)], color)
    cv2.addWeighted(overlay, alpha, frame, 1 - alpha, 0, frame)
    cv2.polylines(frame, [pts.astype(np.int32)], True, color, 2, cv2.LINE_AA)


def _load_catalog_and_ark(config_path: str | None):
    names = list(DEFAULT_TARGET_NAMES)
    descriptions = list(DEFAULT_TARGET_DESCRIPTIONS)
    aliases = list(DEFAULT_TARGET_ALIASES)
    api_key = ""
    api_key_file = ""
    model = "doubao-seed-2-1-pro-260628"
    base_url = "https://ark.cn-beijing.volces.com/api/v3"
    timeout = 30.0
    if config_path:
        data = yaml.safe_load(Path(config_path).read_text()) or {}
        params = ((data.get("/**") or {}).get("ros__parameters")) or {}
        gparams = ((data.get("x2_grounding") or {}).get("ros__parameters")) or {}
        names = list(params.get("target_names") or names)
        descriptions = list(params.get("target_descriptions") or descriptions)
        aliases = list(params.get("target_aliases") or aliases)
        api_key = str(gparams.get("api_key") or "").strip()
        api_key_file = str(gparams.get("api_key_file") or "").strip()
        model = str(gparams.get("model") or model)
        base_url = str(gparams.get("base_url") or base_url)
        timeout = float(gparams.get("request_timeout_seconds") or timeout)
    catalog = build_target_catalog(names, descriptions, aliases)
    if not api_key:
        import os
        api_key = os.environ.get("ARK_API_KEY", "").strip()
    if not api_key and api_key_file:
        path = Path(api_key_file).expanduser()
        if path.is_file():
            payload = yaml.safe_load(path.read_text()) or {}
            api_key = str(payload.get("api_key") or "").strip()
    if not api_key:
        # Common on-robot secret location used by field configs.
        for candidate in (
            Path.home() / ".x2_arm/api_key.yaml",
            Path.home() / ".config/x2_grasp/api_key.yaml",
        ):
            if candidate.is_file():
                payload = yaml.safe_load(candidate.read_text()) or {}
                api_key = str(payload.get("api_key") or "").strip()
                if api_key:
                    break
    if not api_key:
        raise RuntimeError("缺少 ARK API Key，无法扫描物体")
    client = ArkHttpClient(api_key=api_key, base_url=base_url, timeout=timeout)
    return catalog, client, model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/aima/hal/sensor/rgbd_head_front/rgb_image')
    parser.add_argument('--camera-info', default='/aima/hal/sensor/rgbd_head_front/rgb_camera_info')
    parser.add_argument('--forced-bbox-topic', default='/x2_grasp/forced_bbox')
    parser.add_argument('--grounding-command-topic', default='/x2_grasp/grounding_target')
    parser.add_argument('--grasp-action', default='/x2_fetch/web_grasp')
    parser.add_argument('--config', default='')
    parser.add_argument('--port', type=int, default=18880)
    parser.add_argument('--grasp-z', type=float, default=None)
    parser.add_argument('--low-cpu', action='store_true')
    args = parser.parse_args()
    if args.grasp_z is None:
        args.grasp_z = GRASP_Z
        if args.config:
            with Path(args.config).expanduser().open(encoding='utf-8') as stream:
                config = yaml.safe_load(stream)
            args.grasp_z = float(config['x2_grasp_node']['ros__parameters']['grasp_plane_z'])

    catalog, ark, model = _load_catalog_and_ark(args.config or None)
    condition = threading.Condition()
    closing = threading.Event()
    state = dict(
        jpeg=None, frames=0, received=None, width=0, height=0, stamp_ns=0,
        raw_width=0, raw_height=0, display_width=0, display_height=0,
        detections=[], detections_n=0, grasp_busy=False, scan_busy=False,
        reset_busy=False, scan_seq=0, last_error='', viewers_at=0.0, epoch=0,
    )
    scan_lock = threading.Lock()
    reset_lock = threading.Lock()
    latest = dict(camera_info=None, image=None, image_cv=None)
    tracking = dict(tracker=None, id='', error='', frozen=False, message=None, last_at=0.)
    scan_image = [None]
    bridge = CvBridge()
    rclpy.init()
    node = rclpy.create_node('x2_grasp_camera_viewer')
    fetch_state = dict(enabled=False, vision=False, received=0.0, stage='waiting', error='')
    depth_ready = dict(stamp=0.0, received=0.0)
    def on_fetch_status(message):
        try:
            data = json.loads(message.data)
            was_vision=fetch_state['vision']
            fetch_state.update(enabled=bool(data.get('web_grasp_enabled')), received=time.monotonic(),
                               vision=data.get('vision_enabled') is True,
                               stage=data.get('stage', ''), error=data.get('error', ''),
                               selection_id=data.get('selection_id', ''),
                               startup_destination=data.get('startup_destination', ''),
                               destination=data.get('destination', ''),
                               visual_approach=data.get('visual_approach', False),
                               camera_update_timeout=data.get('camera_update_timeout',5.),
                               approach_snapshot=data.get('approach_snapshot', False),
                               approach_backend=data.get('approach_backend','calibrated_mc'),
                               selection_snapshot=data.get('selection_snapshot'),
                               search_session=data.get('search_session',''),
                               approach_progress=data.get('approach_progress', {}))
            if was_vision and not fetch_state['vision']:
                with condition:
                    # Retain preview pixels, but never reuse old detections for a new task.
                    state.update(detections=[],detections_n=0,scan_seq=state['scan_seq']+1,
                                 epoch=state['epoch']+1)
                    scan_image[0]=None
        except (ValueError, TypeError):
            fetch_state.update(enabled=False, vision=False)
    status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/x2_fetch/status', on_fetch_status, status_qos)
    def on_depth_ready(message):
        stamp=message.stamp.sec+message.stamp.nanosec/1e9
        if stamp>depth_ready['stamp']:
            depth_ready.update(stamp=stamp,received=time.monotonic())
    if args.low_cpu:
        node.create_subscription(Header, '/x2_rgbd_localizer/frame_ready', on_depth_ready,
                                 qos_profile_sensor_data)
    def vision_active():
        return not args.low_cpu or (fetch_state['vision'] and time.monotonic()-fetch_state['received'] < 2.5)
    def preview_active():
        return vision_active() or time.monotonic()-state['viewers_at'] < 2.0
    def preselection_active():
        return ((fetch_state['stage'] in ('visual_search','search_approach')
                 or (fetch_state['stage']=='waiting_for_selection' and fetch_state.get('search_session')))
                and vision_active() and time.monotonic()-fetch_state['received']<2.5)
    def fetch_enabled():
        ready = fetch_state['enabled'] and time.monotonic() - fetch_state['received'] < 2.5
        if args.low_cpu:
            ready = (ready and vision_active() and state['received'] is not None
                     and time.monotonic()-state['received'] < 1.0
                     and depth_ready['stamp']>0
                     and time.monotonic()-depth_ready['received'] < fetch_state.get('camera_update_timeout',5.)
                     and node.get_clock().now().nanoseconds/1e9>=depth_ready['stamp'])
        return ready
    tf_buffer = Buffer()
    TransformListener(tf_buffer, node)
    forced_pub = node.create_publisher(PolygonStamped, args.forced_bbox_topic, 10)
    tracked_bbox_pub = node.create_publisher(PolygonStamped, '/x2_rgbd_localizer/detection_bbox', 10)
    selection_pub = node.create_publisher(String, '/x2_fetch/selection', 10)
    hold_pub = node.create_publisher(Header, '/x2_grasp/grounding_image_stamp', 10)
    search_frame_pub=node.create_publisher(Header,'/x2_fetch/search_frame',qos_profile_sensor_data)
    search_result_pub=node.create_publisher(String,'/x2_fetch/search_result',10)

    def selection_snapshot_ready():
        pinned = fetch_state.get('selection_snapshot')
        return (fetch_state.get('approach_backend') == 'rgbd_odom_mc'
                and isinstance(pinned,dict) and pinned.get('id') == tracking['id']
                and type(pinned.get('stamp_ns')) is int and pinned['stamp_ns'] > 0)

    def publish_selection(msg, valid=True, error=''):
        data = dict(id=tracking['id'], stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                    valid=valid, error=error)
        selection_pub.publish(String(data=json.dumps(data)))
        if valid:
            tracked_bbox_pub.publish(msg)
        return data

    def lock_selected(_request, response):
        with condition:
            msg = tracking['message']
            if (not state['grasp_busy'] or tracking['error'] or msg is None
                    or time.monotonic()-tracking['last_at'] > .6):
                response.success, response.message = False, tracking['error'] or '没有新鲜选定目标'
                return response
            tracking['frozen'] = True
            data = publish_selection(msg)
            hold_pub.publish(msg.header)
            forced_pub.publish(msg)
            response.success, response.message = True, json.dumps(data)
            return response
    node.create_service(Trigger, '/x2_fetch/lock_selection', lock_selected)
    grasp_client = ActionClient(node, Grasp, args.grasp_action)
    command_client = ActionClient(node, ExecuteCommand, '/x2_grasp/execute_command')
    from aimdk_msgs.srv import GetAllJointState

    joint_client = node.create_client(
        GetAllJointState, '/aimdk_5Fmsgs/srv/GetAllJointState'
    )
    reset_solver = create_ik_solver(
        X2IKConfig.default_omnipicker(), backend='native'
    )

    def on_info(msg):
        latest['camera_info'] = msg

    def draw_reach(frame, camera_info, transform, z):
        regions = (
            ((0, 200, 80),
             [(GRASP_X[0], TARGET_Y[0], z), (GRASP_X[1], TARGET_Y[0], z),
              (GRASP_X[1], -CENTERLINE, z), (GRASP_X[0], -CENTERLINE, z)]),
            ((100, 100, 100),
             [(GRASP_X[0], CENTERLINE, z), (GRASP_X[1], CENTERLINE, z),
              (GRASP_X[1], TARGET_Y[1], z), (GRASP_X[0], TARGET_Y[1], z)]),
            ((40, 40, 220),
             [(GRASP_X[0], -CENTERLINE, z), (GRASP_X[1], -CENTERLINE, z),
              (GRASP_X[1], CENTERLINE, z), (GRASP_X[0], CENTERLINE, z)]),
        )
        for color, corners in regions:
            _fill_poly(frame, _project(corners, transform, camera_info), color,
                       0.22 if color != (40, 40, 220) else 0.30)

    def callback(msg):
        now = time.monotonic()
        if not preview_active() or (args.low_cpu and now-state['viewers_at'] > 2.0
                                   and not state['scan_busy'] and not state['grasp_busy'] and not preselection_active()):
            return
        if state['received'] is not None and now - state['received'] < (.2 if args.low_cpu else .1):
            return
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        if args.low_cpu and not 0 <= node.get_clock().now().nanoseconds/1e9-stamp < 1.0:
            return
        try:
            frame = bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            with condition:
                latest['image'] = msg
                latest['image_cv'] = frame.copy()
                if vision_active():
                    search_frame_pub.publish(msg.header)
                if (vision_active() and tracking['tracker'] is not None and not tracking['frozen']
                        and not fetch_state.get('approach_snapshot') and not selection_snapshot_ready()):
                    try:
                        if tracking['error']:
                            raise RuntimeError(tracking['error'])
                        if tracking['last_at'] and now-tracking['last_at'] > .8:
                            raise RuntimeError('水瓶跟踪帧间隔过大')
                        box = tracking['tracker'].update(latest['image_cv'])
                        bbox = PolygonStamped(header=msg.header)
                        bbox.polygon.points = [Point32(x=float(box[0]), y=float(box[1])),
                                               Point32(x=float(box[2]), y=float(box[3]))]
                        tracking.update(message=bbox, last_at=now)
                        publish_selection(bbox)
                    except RuntimeError as exc:
                        tracking['error'] = str(exc)
                        publish_selection(PolygonStamped(header=msg.header), False, str(exc))
            camera_info = latest['camera_info']
            if camera_info is not None:
                try:
                    transform = tf_buffer.lookup_transform(
                        camera_info.header.frame_id, 'base_link', rclpy.time.Time())
                    draw_reach(frame, camera_info, transform, args.grasp_z)
                except Exception:
                    pass
            raw_h, raw_w = frame.shape[:2]
            display = frame
            max_width = 640 if args.low_cpu else DISPLAY_MAX_W
            if display.shape[1] > max_width:
                scale = max_width / display.shape[1]
                display = cv2.resize(
                    display, (max_width, round(display.shape[0] * scale)))
            display = cv2.rotate(display, cv2.ROTATE_180)
            ok, encoded = cv2.imencode('.jpg', display, [cv2.IMWRITE_JPEG_QUALITY, 70 if args.low_cpu else 80])
            if not ok:
                return
            with condition:
                state.update(
                    jpeg=encoded.tobytes(), frames=state['frames'] + 1, received=now,
                    width=msg.width, height=msg.height,
                    raw_width=raw_w, raw_height=raw_h,
                    display_width=display.shape[1], display_height=display.shape[0],
                    stamp_ns=msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec,
                    detections_n=len(state['detections']),
                )
                condition.notify_all()
        except Exception as error:
            node.get_logger().error(str(error))

    image_subscription = None
    def update_video():
        nonlocal image_subscription
        wanted = preview_active() and (not args.low_cpu or time.monotonic()-state['viewers_at'] < 2.0
                                     or state['scan_busy'] or state['grasp_busy'] or preselection_active())
        if wanted and image_subscription is None:
            image_subscription = node.create_subscription(Image, args.topic, callback, qos_profile_sensor_data)
        elif not wanted and image_subscription is not None:
            node.destroy_subscription(image_subscription)
            image_subscription = None
            with condition:
                state.update(detections=[], detections_n=0,
                             scan_seq=state['scan_seq']+1, epoch=state['epoch']+1)
                latest.update(image=None, image_cv=None)
    node.create_timer(.25, update_video)
    node.create_subscription(CameraInfo, args.camera_info, on_info, qos_profile_sensor_data)

    def reacquire_active(request):
        return (not closing.is_set() and state['grasp_busy']
                and fetch_state['stage']=='final_target_lock'
                and fetch_state.get('approach_snapshot')
                and time.monotonic()-fetch_state['received']<2.5
                and request['selection_id']==tracking['id'])

    def run_scan(search_session='',after_ns=0,reacquire=None,request_id=''):
        def allowed():
            if closing.is_set():
                return False
            if reacquire is not None:
                return reacquire_active(reacquire)
            if search_session:
                return (preselection_active() and fetch_state['stage']=='visual_search'
                        and fetch_state.get('search_session')==search_session)
            return True  # Manual perception does not require permission to grasp.
        if search_session or reacquire is not None:
            # Status and request use different DDS topics; their delivery order is not guaranteed.
            end=time.monotonic()+2.
            while not allowed() and time.monotonic()<end and rclpy.ok():
                time.sleep(.03)
        if not allowed():
            return None, '识别会话已结束，请重新扫描'
        if state.get('grasp_busy') and reacquire is None:
            return None, 'grasp_busy'
        if state.get('reset_busy'):
            return None, 'reset_busy'
        # A browser auto-scan can already be in flight when the workflow
        # publishes its preselection request.  The workflow request owns the
        # next recognition and waits for that scan to release the lock instead
        # of turning a harmless overlap into SEARCH_RECOGNITION_FAILED.
        waiting_for_workflow_scan = bool(search_session or reacquire is not None)
        if waiting_for_workflow_scan:
            while not scan_lock.acquire(blocking=False):
                if not allowed() or closing.is_set() or not rclpy.ok():
                    return None, '识别会话已结束，请重新扫描'
                time.sleep(.03)
        elif not scan_lock.acquire(blocking=False):
            return None, 'scan_busy'
        state['scan_busy'] = True
        scan_epoch = state['epoch']
        record = dict(scan_id=uuid.uuid4().hex, time_ns=time.time_ns(),
            stage=fetch_state['stage'], model=model, search_session=search_session,
            request_id=reacquire['request_id'] if reacquire is not None else request_id,
            selection_id=reacquire['selection_id'] if reacquire is not None else tracking['id'],
            image_stamp_ns=None, response_id=None, finish_reason=None,
            raw_content=None, text='', parsed_count=0, detections=[], error='')
        try:
            end=time.monotonic()+2.
            with condition:
                while True:
                    message=latest.get('image')
                    stamp_ns=0 if message is None else message.header.stamp.sec*10**9+message.header.stamp.nanosec
                    image=latest.get('image_cv')
                    if image is not None and stamp_ns>after_ns and 0<=(node.get_clock().now().nanoseconds-stamp_ns)/1e9<1.:
                        image=image.copy()
                        break
                    if not allowed() or time.monotonic()>=end:
                        raise RuntimeError('尚未收到本次识别所需的新鲜相机图像')
                    condition.wait(.03)
            record['image_stamp_ns'] = stamp_ns
            ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if not ok:
                raise RuntimeError('JPEG 编码失败')
            image_data = jpeg.tobytes()
            mime = detect_mime_type(image_data, 'jpeg')
            prompt = build_catalog_prompt(catalog.descriptions)
            response = ark.create_chat_completion(
                model=model,
                messages=[{
                    'role': 'user',
                    'content': [
                        {'type': 'image_url',
                         'image_url': {'url': f'data:{mime};base64,{base64.b64encode(image_data).decode()}'}},
                        {'type': 'text', 'text': prompt},
                    ],
                }],
            )
            record['response_id'] = response.get('id')
            choices = response.get('choices')
            if isinstance(choices, list) and choices and isinstance(choices[0], dict):
                record['finish_reason'] = choices[0].get('finish_reason')
            raw_content = completion_content(response)
            # Store text blocks only, not arbitrary multimodal payloads.
            content = completion_text(raw_content)
            record['raw_content'] = raw_content if isinstance(raw_content, str) else content
            record['text'] = content
            height, width = image.shape[:2]
            detections = []
            parsed = parse_scan_response(content)
            record['parsed_count'] = len(parsed)
            for name, box in parsed:
                target = catalog.normalize(name)
                if target is None:
                    continue
                pixel = box.to_pixels(width, height)
                if pixel is None:
                    continue
                detections.append({
                    'target': target,
                    'label': catalog.spec(target).description,
                    'x_min': pixel['x_min'],
                    'y_min': pixel['y_min'],
                    'x_max': pixel['x_max'],
                    'y_max': pixel['y_max'],
                })
            record['detections'] = detections
            if (search_session or reacquire is not None) and len(detections)!=len(parsed):
                raise RuntimeError('搜索识别包含未知类别或无效框，未继续移动')
            with condition:
                # Drop late scan results if a grasp already started.
                if scan_epoch != state['epoch'] or not allowed():
                    record['error'] = '任务状态已变化，请重新识别'
                    return None, record['error']
                if reacquire is not None:
                    return detections, dict(image=image,header=message.header,info=latest['camera_info'])
                if not state.get('grasp_busy'):
                    scan_image[0] = image.copy()
                    state['detections'] = detections
                    state['detections_n'] = len(detections)
                    state['scan_seq'] = state.get('scan_seq', 0) + 1
                    state['last_scan_stamp_ns']=stamp_ns
            return detections, content
        except Exception as exc:
            record['error'] = str(exc)
            raise
        finally:
            state['scan_busy'] = False
            scan_lock.release()
            persist_scan_response(record, node.get_logger())

    def search_request(message):
        try:
            request=json.loads(message.data)
            if (not isinstance(request['id'],str) or not request['id']
                    or not isinstance(request['session'],str) or not request['session']
                    or type(request['after_ns']) is not int):
                raise ValueError('invalid search request')
        except (ValueError,KeyError,TypeError):
            return
        def work():
            result=dict(id=request['id'],session=request['session'],ok=False)
            try:
                detections,error=run_scan(request['session'],request['after_ns'],request_id=request['id'])
                if detections is None:
                    raise RuntimeError(error)
                result.update(ok=True,stamp_ns=state['last_scan_stamp_ns'],
                              bottle_count=sum(d['target']=='bottle' for d in detections))
                node.get_logger().info(f'选瓶前识别完成 id={request["id"]} bottle_count={result["bottle_count"]}')
            except Exception as exc:
                result['error']=str(exc)
                node.get_logger().warning('选瓶前识别失败：'+str(exc))
            with condition:
                if not closing.is_set() and rclpy.ok():
                    search_result_pub.publish(String(data=json.dumps(result)))
        threading.Thread(target=work,name='preselection-scan',daemon=True).start()
    node.create_subscription(String,'/x2_fetch/search_request',search_request,10)

    reacquire_pub = node.create_publisher(String,'/x2_fetch/reacquire_result',10)
    reacquire_busy = threading.Lock()
    def reacquire_request(message):
        try:
            request=json.loads(message.data)
            if (not isinstance(request['request_id'],str) or not request['request_id']
                    or not isinstance(request['selection_id'],str) or not request['selection_id']
                    or type(request['after_ns']) is not int):
                raise ValueError('invalid request')
        except (ValueError,KeyError,TypeError):
            return
        if not reacquire_busy.acquire(blocking=False):
            return
        def work():
            result=dict(request_id=request['request_id'],selection_id=request['selection_id'],ok=False)
            try:
                detections,frame=run_scan(after_ns=request['after_ns'],reacquire=request)
                if detections is None:
                    raise RuntimeError(frame)
                from .selection_tracker import SelectionTracker, current_bottle
                det=current_bottle(detections)
                node.get_logger().info('停车后重新识别：'
                    f"bottles={sum(d['target']=='bottle' for d in detections)} "
                    f"selected_bbox={[det[k] for k in ('x_min','y_min','x_max','y_max')]}")
                tracker=SelectionTracker(frame['image'],[det[k] for k in ('x_min','y_min','x_max','y_max')])
                with condition:
                    if not reacquire_active(request):
                        raise RuntimeError('到位核对会话已结束')
                    msg=latest['image'];image=latest['image_cv']
                    if msg is None or image is None or not 0 <= (node.get_clock().now().nanoseconds-
                            msg.header.stamp.sec*10**9-msg.header.stamp.nanosec)/1e9 < .8:
                        raise RuntimeError('到位核对没有新鲜图像')
                    box=tracker.update(image)  # One refresh after the API call; no tracking during travel.
                    bbox=PolygonStamped(header=msg.header)
                    bbox.polygon.points=[Point32(x=float(box[0]),y=float(box[1])),
                                         Point32(x=float(box[2]),y=float(box[3]))]
                    tracking.update(tracker=tracker,error='',frozen=True,message=bbox,last_at=time.monotonic())
                    data=publish_selection(bbox)
                    hold_pub.publish(msg.header);forced_pub.publish(bbox)
                    result.update(ok=True,stamp_ns=data['stamp_ns'])
                    node.get_logger().info('停车后重新识别完成，已发送当前水瓶框获取新RGB-D坐标')
            except Exception as exc:
                result['error']=str(exc)
                node.get_logger().warning('停车后重新识别失败：'+str(exc))
            finally:
                with condition:
                    if not closing.is_set() and rclpy.ok():
                        reacquire_pub.publish(String(data=json.dumps(result)))
                reacquire_busy.release()
        threading.Thread(target=work,name='arrival-target-check',daemon=True).start()
    node.create_subscription(String,'/x2_fetch/reacquire_request',reacquire_request,10)

    def run_grasp(index: int):
        if not fetch_enabled():
            raise RuntimeError('当前任务未就绪，可扫描查看目标，但不能发起抓取')
        with condition:
            detections = list(state['detections'])
            if state['grasp_busy'] or state['reset_busy']:
                raise RuntimeError('已有抓取或复位任务进行中')
            if index < 0 or index >= len(detections):
                raise RuntimeError('目标索引无效，请先扫描')
            # Freeze further detection updates for this grasp selection.
            state['grasp_busy'] = True
            det = dict(detections[index])
            if det['target'] != 'bottle':
                state['grasp_busy'] = False
                raise RuntimeError('取水任务请选择水瓶（bottle）')
        handle = None
        try:
            if not grasp_client.wait_for_server(timeout_sec=2.0):
                raise RuntimeError(f'抓取 Action 不可用: {args.grasp_action}')
            if fetch_state.get('visual_approach'):
                from .selection_tracker import SelectionTracker
                with condition:
                    if scan_image[0] is None:
                        raise RuntimeError('识别图像已失效，请重新识别')
                    tracker = SelectionTracker(scan_image[0],
                        [det[k] for k in ('x_min','y_min','x_max','y_max')])
                    tracking.update(tracker=tracker, id=uuid.uuid4().hex, error='',
                                    frozen=False, message=None, last_at=0.)
                deadline = time.monotonic()+4.
                snapshot_mode = fetch_state.get('approach_backend') == 'rgbd_odom_mc'
                while True:
                    with condition:
                        if (selection_snapshot_ready() if snapshot_mode else
                                fetch_state.get('selection_id') == tracking['id']):
                            break
                        # A depth result for an already valid image can arrive
                        # after a later tracking failure. Await its acknowledgement.
                        if tracking['error'] and (not snapshot_mode or tracking['message'] is None):
                            raise RuntimeError(tracking['error'])
                        if time.monotonic() >= deadline:
                            raise RuntimeError(tracking['error'] or '选瓶同帧RGB-D确认超时')
                    if closing.is_set() or not rclpy.ok():
                        raise RuntimeError('选瓶已取消')
                    time.sleep(.03)
            else:
                msg = PolygonStamped()
                msg.header = latest['image'].header
                p0, p1 = Point32(), Point32()
                p0.x, p0.y = float(det['x_min']), float(det['y_min'])
                p1.x, p1.y = float(det['x_max']), float(det['y_max'])
                msg.polygon.points = [p0, p1]
                forced_pub.publish(msg)
                tracked_bbox_pub.publish(msg)
                time.sleep(0.05)
            goal = Grasp.Goal()
            goal.target = det['target']
            send_future = grasp_client.send_goal_async(goal)
            if not _wait_future(send_future, 10.0):
                def cancel_late(future):
                    accepted = future.result()
                    if accepted is not None and accepted.accepted:
                        accepted.cancel_goal_async()
                send_future.add_done_callback(cancel_late)
                raise RuntimeError('抓取目标确认超时')
            handle = send_future.result()
            if not handle.accepted:
                raise RuntimeError('抓取目标被拒绝')
            result_future = handle.get_result_async()
            if not _wait_future(result_future, 300.0):
                handle.cancel_goal_async()
                raise RuntimeError('抓取执行超时')
            result = result_future.result().result
            return {
                'target': det['target'],
                'success': bool(result.success),
                'error': result.error or '',
            }
        except Exception:
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            raise
        finally:
            with condition:
                state['grasp_busy'] = False
                tracking.update(tracker=None, message=None, frozen=False)

    def _read_arm_pos():
        if not joint_client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError('关节状态服务不可用')
        future = joint_client.call_async(GetAllJointState.Request())
        if not _wait_future(future, 3.0):
            raise RuntimeError('读取关节状态超时')
        reply = future.result()
        if reply is None:
            raise RuntimeError('读取关节状态失败')
        faults = [
            f'{joint.name}:{joint.error_code}'
            for joint in reply.arm_joints
            if getattr(joint, 'error_code', 0)
        ]
        if faults:
            raise RuntimeError('手臂关节故障: ' + ', '.join(faults))
        return joint_states_to_arm_pos(reply.arm_joints)

    def _move_arms(start, goal, duration):
        if not command_client.wait_for_server(timeout_sec=2.0):
            raise RuntimeError('命令发布 Action 不可用，请先启动抓取服务')
        safe_start = reset_solver.clip_arm_pos(list(start))
        safe_goal = reset_solver.clip_arm_pos(list(goal))
        delta = max(abs(a - b) for a, b in zip(safe_start, safe_goal))
        duration = max(float(duration), delta / 0.25, 2.0)
        goal_msg = ExecuteCommand.Goal()
        goal_msg.kind = ExecuteCommand.Goal.ARM_TRAJECTORY
        goal_msg.start_arm_pos = [float(v) for v in safe_start]
        goal_msg.goal_arm_pos = [float(v) for v in safe_goal]
        goal_msg.duration = float(duration)
        goal_msg.left_hand_position = 1.0
        goal_msg.right_hand_position = 1.0
        send_future = command_client.send_goal_async(goal_msg)
        if not _wait_future(send_future, 5.0):
            raise RuntimeError('手臂复位目标确认超时')
        handle = send_future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError('手臂复位命令被拒绝')
        result_future = handle.get_result_async()
        if not _wait_future(result_future, max(duration + 5.0, 10.0)):
            raise RuntimeError('手臂复位执行超时')
        result = result_future.result().result
        if result is None:
            raise RuntimeError('手臂复位无结果')
        if getattr(result, 'canceled', False):
            raise RuntimeError('手臂复位被取消')
        if not getattr(result, 'success', False):
            raise RuntimeError(result.error or '手臂复位失败')
        time.sleep(0.2)
        return _read_arm_pos()

    def run_reset_arms():
        if not reset_lock.acquire(blocking=False):
            raise RuntimeError('手臂复位进行中')
        with condition:
            if state['grasp_busy'] or state['reset_busy']:
                reset_lock.release()
                raise RuntimeError('已有抓取或复位任务进行中')
            state['reset_busy'] = True
        lifted = False
        try:
            current = _read_arm_pos()
            # If either hand is near the table, lift clear before returning home.
            for side in (ArmSide.RIGHT, ArmSide.LEFT):
                xyz = reset_solver.fk_xyz(side, current)
                if xyz[2] < args.grasp_z + 0.04:
                    lift = list(xyz)
                    lift[0] = max(0.05, lift[0] - 0.04)
                    lift[2] = max(args.grasp_z + 0.08, lift[2] + 0.08)
                    pose = reset_solver.solve_axis(
                        side,
                        lift,
                        [1.0, 0.0, 0.0],
                        current,
                        orientation_weight=0.5,
                        orientation_eps=0.15,
                    )
                    if pose.success:
                        current = _move_arms(current, pose.arm_pos, 3.0)
                        lifted = True
            final = _move_arms(current, STAND_ARM_POS, 5.0)
            err = max(abs(a - b) for a, b in zip(final, STAND_ARM_POS))
            if err > 0.20:
                raise RuntimeError(f'复位未到位，最大关节误差 {err:.3f} rad')
            return {'lifted': lifted, 'max_joint_error': err}
        finally:
            state['reset_busy'] = False
            reset_lock.release()

    def _wait_future(fut, timeout):
        """Wait without calling spin_once (executor thread owns spinning)."""
        deadline = time.monotonic() + timeout
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        return fut.done()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _json(self, code, payload):
            body = json.dumps(payload, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlparse(self.path).path
            if path == '/stream.mjpg':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                previous = -1
                try:
                    while rclpy.ok():
                        state['viewers_at'] = time.monotonic()
                        with condition:
                            condition.wait_for(
                                lambda: state['frames'] != previous and state['jpeg'],
                                timeout=2)
                            if state['frames'] == previous or not state['jpeg']:
                                continue
                            previous, data = state['frames'], state['jpeg']
                        self.wfile.write(
                            b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' +
                            str(len(data)).encode() + b'\r\n\r\n' + data + b'\r\n')
                        self.wfile.flush()
                except (BrokenPipeError, ConnectionResetError):
                    pass
                return
            if path == '/frame.jpg':
                state['viewers_at'] = time.monotonic()
                with condition:
                    data = state['jpeg']
                if not data:
                    return self.send_error(503, 'no frame yet')
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return
            if path == '/status':
                with condition:
                    payload = dict(
                        topic=args.topic, frames=state['frames'],
                        width=state['width'], height=state['height'],
                        raw_width=state['raw_width'], raw_height=state['raw_height'],
                        display_width=state['display_width'],
                        display_height=state['display_height'],
                        rotated=True, detections=state['detections_n'],
                        grasp_busy=bool(state['grasp_busy']),
                        scan_busy=bool(state['scan_busy']),
                        reset_busy=bool(state['reset_busy']),
                        scan_seq=int(state.get('scan_seq', 0)),
                        fetch_enabled=fetch_enabled(),
                        fetch_stage=fetch_state['stage'],
                        approach_progress=fetch_state.get('approach_progress', {}),
                        video_paused=not preview_active(),
                        preview_stale=(state['received'] is None or time.monotonic()-state['received']>2.),
                        fetch_message=fetch_state['error'] or {
                            'idle': (f"等待定位就绪，随后自动去{fetch_state['startup_destination']}取水"
                                     if fetch_state.get('startup_destination') else '等待语音取水指令'),
                            'accepting': '正在启动取水任务',
                            'outbound': f"正在前往{fetch_state.get('destination') or '目标地点'}",
                            'settling': '到站，正在准备抓取',
                            'visual_search': '正在寻找水瓶，找到后可点击选择',
                            'search_approach': '正在接近观察位置，最多移动两段',
                            'waiting_for_selection': '请点击水瓶抓取，仅使用右手',
                            'approach_assessment': '正在检查水瓶位置和接近条件',
                            'visual_align': '正在调整到水瓶前方',
                            'final_target_lock': '停车后重新识别水瓶，获取当前位置',
                            'grasp_ready': '已到可抓取范围，正在帮你拿物品',
                            'grasping': '正在抓取', 'holding_return': '持物回位检查',
                            'returning': '正在持物返回出发点', 'arrived': '已返回，正在站稳',
                            'handover': '正在准备递送', 'handover_extending': '正在伸手递送',
                            'handover_retracting': '已松爪，正在收臂',
                            'releasing': '正在松开右爪', 'completed': '任务完成',
                            'failed': '任务已停止，请查看错误',
                        }.get(fetch_state['stage'], '等待机器人到达厨房'),
                        age_seconds=None if state['received'] is None else
                        time.monotonic() - state['received'],
                    )
                if args.low_cpu and fetch_state['enabled'] and not payload['fetch_enabled']:
                    payload['fetch_message'] = '正在准备抓取画面，请稍候'
                progress = payload['approach_progress']
                if fetch_state['stage']=='visual_search' and progress.get('search_status'):
                    payload['fetch_message']=progress['search_status']
                if fetch_state['stage']=='failed':
                    detail=fetch_state['error'] or '请查看任务日志'
                    view='画面已暂停，显示最后一帧' if payload['preview_stale'] else '可重新扫描，抓取已禁用'
                    payload['fetch_message']=f'任务已停止：{detail}（{view}）'
                if fetch_state['stage'] in ('visual_align','search_approach') and not fetch_state['error'] and 'travelled' in progress:
                    label = "正在调整到右手抓取范围" if progress.get("correction") else "正在调整"
                    payload['fetch_message'] = f"{label}，累计移动 {float(progress['travelled'])*100:.0f} 厘米"
                return self._json(200, payload)
            if path == '/detections':
                with condition:
                    return self._json(200, {'detections': list(state['detections'])})
            if path == '/':
                body = PAGE.encode()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            self.send_error(404)

        def do_POST(self):
            path = urlparse(self.path).path
            length = int(self.headers.get('Content-Length', '0') or 0)
            raw = self.rfile.read(length) if length else b'{}'
            try:
                body = json.loads(raw.decode() or '{}')
            except json.JSONDecodeError:
                body = {}
            try:
                if path == '/scan':
                    state['viewers_at'] = time.monotonic()
                    detections, content = run_scan()
                    if detections is None:
                        with condition:
                            current = list(state['detections'])
                        return self._json(200, {
                            'ok': False, 'busy': content in ('scan_busy','grasp_busy','reset_busy'),
                            'error': {'scan_busy':'已有识别进行中，请等待结果',
                                      'grasp_busy':'任务正在执行，暂不能发起手动扫描',
                                      'reset_busy':'手臂正在复位，请稍后扫描'}.get(content,content),
                            'detections': current,
                        })
                    return self._json(200, {
                        'ok': True, 'detections': detections,
                        'scan_seq': state.get('scan_seq', 0),
                    })
                if path == '/grasp':
                    index = int(body.get('index', -1))
                    result = run_grasp(index)
                    return self._json(200, {'ok': True, **result})
                if path == '/reset_arms':
                    raise RuntimeError('取水流程由任务程序管理手臂，网页复位已禁用')
                self.send_error(404)
            except Exception as exc:
                return self._json(200, {'ok': False, 'error': str(exc)})

    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(
        f'交互抓取预览: http://127.0.0.1:{args.port}/ targets={",".join(catalog.names)}'
    )
    # Subscription creation/destruction and take() must share one thread.
    # Recognition and HTTP action waits already run outside the ROS executor.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        node.get_logger().error('网页ROS执行器异常：\n'+traceback.format_exc())
        raise
    finally:
        with condition:
            closing.set()
            condition.notify_all()
        server.shutdown()
        server.server_close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
