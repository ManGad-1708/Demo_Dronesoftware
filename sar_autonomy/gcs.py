"""Ground-station bridge (BUILD_PLAN 4.5).

Holds what the operator sees (status, map, path, detections feed with image
crop, position and confidence) and the operator's commands (pause, resume,
go-to, return, land). In simulation the operator is a script or a test; after a
mission ``export_html`` writes a self-contained replay page of the same feed.
"""
from __future__ import annotations

import json
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass
class OperatorCommand:
    kind: str                         # pause | resume | goto | rtl | land
    target: tuple[float, float] | None = None
    t_issue: float | None = None      # sim time the operator script sends it (None = now)


@dataclass
class GroundStation:
    events: list[dict] = field(default_factory=list)
    detections: list[dict] = field(default_factory=list)
    path: list[tuple[float, float, float]] = field(default_factory=list)
    queue: deque = field(default_factory=deque)
    scheduled: list[OperatorCommand] = field(default_factory=list)
    link_up: bool = True

    # --- operator side ----------------------------------------------------------
    def command(self, cmd: OperatorCommand) -> None:
        if cmd.t_issue is None:
            self.queue.append(cmd)
        else:
            self.scheduled.append(cmd)

    # --- vehicle side -----------------------------------------------------------
    def poll(self, t: float) -> OperatorCommand | None:
        """Next operator command the vehicle receives (only while the link is up)."""
        for c in list(self.scheduled):
            if c.t_issue <= t:
                self.scheduled.remove(c)
                self.queue.append(c)
        if self.link_up and self.queue:
            return self.queue.popleft()
        return None

    def log(self, t: float, kind: str, text: str) -> None:
        self.events.append({"t": round(t, 2), "kind": kind, "text": text})

    def report(self, t: float, track, crop: np.ndarray | None) -> None:
        self.detections.append({
            "t": round(t, 2), "id": track.id, "x": round(float(track.p[0]), 2), "y": round(float(track.p[1]), 2),
            "confidence": round(track.confidence, 2), "hits": track.hits, "sources": sorted(track.sources),
            "crop": None if crop is None else np.round(crop, 1).tolist(),
        })
        self.log(t, "victim", f"victim {track.id} at ({track.p[0]:.1f}, {track.p[1]:.1f}) conf {track.confidence:.2f}")

    def track_path(self, p: np.ndarray, every: int = 20) -> None:
        self._k = getattr(self, "_k", 0) + 1
        if self._k % every == 0:
            self.path.append((round(float(p[0]), 2), round(float(p[1]), 2), round(float(p[2]), 2)))

    # --- replay page --------------------------------------------------------------
    def export_html(self, path: str | Path, title: str, occupancy: dict | None = None,
                    truth_victims: list | None = None, bounds=None) -> None:
        data = {"title": title, "events": self.events, "detections": self.detections, "path": self.path,
                "occupancy": occupancy, "truth": truth_victims or [], "bounds": bounds}
        html = _TEMPLATE.replace("__DATA__", json.dumps(data)).replace("__TITLE__", title)
        Path(path).write_text(html, encoding="utf-8")


_TEMPLATE = """<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>__TITLE__</title>
<style>
body{font-family:system-ui,sans-serif;margin:0;display:grid;grid-template-columns:minmax(0,1fr) 340px;height:100vh;color:#0f1411;background:#f3f8f5}
#map{width:100%;height:100%;display:block}
aside{overflow:auto;border-left:1px solid #e2e8e4;padding:12px;background:#fff}
h1{font-size:15px;margin:0 0 8px} h2{font-size:13px;margin:14px 0 6px;color:#4b5a51}
.det{border:1px solid #e2e8e4;border-radius:6px;padding:6px;margin-bottom:6px;display:flex;gap:8px;align-items:center;font-size:12px}
.ev{font-size:12px;padding:2px 0;border-bottom:1px solid #eef2ef} .ev b{color:#4b5a51;font-weight:500;margin-right:6px}
canvas.crop{image-rendering:pixelated;width:64px;height:48px;border-radius:3px;background:#222}
.key{font-size:12px;color:#4b5a51} .key span{display:inline-block;width:10px;height:10px;border-radius:2px;margin:0 4px 0 10px;vertical-align:-1px}
</style></head><body>
<canvas id="map"></canvas>
<aside><h1>__TITLE__</h1>
<div class="key"><span style="background:#2a8a57"></span>flight path<span style="background:#0a0d0b;border-radius:50%"></span>confirmed victim<span style="border:2px solid #0a0d0b;width:7px;height:7px"></span>true position</div>
<h2>Detections feed</h2><div id="dets"></div><h2>Mission log</h2><div id="evs"></div></aside>
<script>
const D=__DATA__;
const cv=document.getElementById('map'),ctx=cv.getContext('2d');
function draw(){const W=cv.clientWidth,H=cv.clientHeight;cv.width=W*devicePixelRatio;cv.height=H*devicePixelRatio;ctx.setTransform(devicePixelRatio,0,0,devicePixelRatio,0,0);
 ctx.fillStyle='#eef2ef';ctx.fillRect(0,0,W,H);
 let xs=D.path.map(p=>p[0]),ys=D.path.map(p=>p[1]);
 if(D.bounds){xs.push(D.bounds[0],D.bounds[2]);ys.push(D.bounds[1],D.bounds[3]);}
 if(D.occupancy){const o=D.occupancy;xs.push(o.x0,o.x0+o.nx*o.res);ys.push(o.y0,o.y0+o.ny*o.res);}
 const x0=Math.min(...xs)-2,x1=Math.max(...xs)+2,y0=Math.min(...ys)-2,y1=Math.max(...ys)+2;
 const s=Math.min((W-20)/(x1-x0),(H-20)/(y1-y0));const X=x=>10+(x-x0)*s,Y=y=>H-10-(y-y0)*s;
 if(D.occupancy){const o=D.occupancy;for(let i=0;i<o.nx;i++)for(let j=0;j<o.ny;j++){const v=o.cells[i*o.ny+j];if(v===0)continue;
   ctx.fillStyle=v===2?'#0f3d26':'#ffffff';ctx.fillRect(X(o.x0+i*o.res),Y(o.y0+(j+1)*o.res),o.res*s+0.5,o.res*s+0.5);}}
 if(D.bounds){ctx.strokeStyle='#7c8a82';ctx.setLineDash([5,4]);ctx.strokeRect(X(D.bounds[0]),Y(D.bounds[3]),(D.bounds[2]-D.bounds[0])*s,(D.bounds[3]-D.bounds[1])*s);ctx.setLineDash([]);}
 ctx.strokeStyle='#2a8a57';ctx.lineWidth=1.6;ctx.beginPath();D.path.forEach((p,i)=>i?ctx.lineTo(X(p[0]),Y(p[1])):ctx.moveTo(X(p[0]),Y(p[1])));ctx.stroke();
 D.truth.forEach(t=>{ctx.strokeStyle='#0a0d0b';ctx.lineWidth=1.5;ctx.strokeRect(X(t[0])-5,Y(t[1])-5,10,10);});
 D.detections.forEach(d=>{ctx.fillStyle='#0a0d0b';ctx.strokeStyle='#fff';ctx.lineWidth=2;ctx.beginPath();ctx.arc(X(d.x),Y(d.y),5,0,7);ctx.fill();ctx.stroke();ctx.fillStyle='#0f1411';ctx.font='11px system-ui';ctx.fillText('#'+d.id,X(d.x)+7,Y(d.y)-6);});}
function crop(c,el){if(!c)return;const h=c.length,w=c[0].length;el.width=w;el.height=h;const g=el.getContext('2d'),im=g.createImageData(w,h);
 let lo=Infinity,hi=-Infinity;c.flat().forEach(v=>{lo=Math.min(lo,v);hi=Math.max(hi,v)});
 c.flat().forEach((v,k)=>{const q=(v-lo)/((hi-lo)||1);im.data[k*4]=255*Math.min(1,q*1.5);im.data[k*4+1]=255*Math.max(0,q*1.5-0.5);im.data[k*4+2]=255*Math.max(0,1-q*2)*0.6;im.data[k*4+3]=255;});g.putImageData(im,0,0);}
const dl=document.getElementById('dets');
D.detections.forEach(d=>{const e=document.createElement('div');e.className='det';const c=document.createElement('canvas');c.className='crop';crop(d.crop,c);
 if(d.crop)e.append(c);const t=document.createElement('div');t.innerHTML=`<b>Victim #${d.id}</b><br>(${d.x}, ${d.y}) m<br>confidence ${d.confidence} · ${d.hits} hits · ${d.sources.join('+')}<br>t = ${d.t} s`;e.append(t);dl.append(e);});
if(!D.detections.length)dl.textContent='No victims reported.';
const el=document.getElementById('evs');D.events.forEach(v=>{const e=document.createElement('div');e.className='ev';e.innerHTML=`<b>${v.t}s</b>${v.text}`;el.append(e);});
addEventListener('resize',draw);draw();
</script></body></html>"""
