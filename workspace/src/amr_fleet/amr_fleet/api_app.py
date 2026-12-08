"""관제 REST API (FastAPI). 백엔드만 바꾸면 ROS 연동·단독 실행 모두 같은 API 를 쓴다.

  GET    /robots                 로봇 상태 목록
  GET    /robots/{id}            로봇 1대
  GET    /tasks?status=RUNNING   작업 목록
  POST   /tasks                  {"type": "goto", "targets": ["packing"], "priority": 5, "robot_id": ""}
  DELETE /tasks/{id}?reason=...  작업 취소
  GET    /zones                  구역 점유·대기 현황
  GET    /events?robot=robot1&n=20
  GET    /places                 장소 이름·별칭
  POST   /inject                 고장 주입 (교육용)
  GET    /                       간이 관제 화면 (1초 갱신)

현장 관제 시스템(WMS/MES 연동 포함)은 대부분 이런 REST 또는 MQTT 인터페이스를 Fleet Manager 앞에 둔다.
13회차 AI 에이전트도 이 API 를 도구로 호출한다.
"""
from __future__ import annotations

from fastapi import FastAPI, HTTPException
from fastapi.responses import HTMLResponse
from pydantic import BaseModel


class TaskIn(BaseModel):
    type: str
    targets: list[str] = []
    priority: int = 5
    robot_id: str = ""
    requested_by: str = "api"


def create_app(backend) -> FastAPI:
    app = FastAPI(title="AMR Fleet API", version="1.0")

    @app.get("/robots")
    def robots():
        return backend.snapshot()["robots"]

    @app.get("/robots/{robot_id}")
    def robot(robot_id: str):
        for r in backend.snapshot()["robots"]:
            if r["robot_id"] == robot_id:
                return r
        raise HTTPException(404, f"로봇 {robot_id} 없음")

    @app.get("/tasks")
    def tasks(status: str = ""):
        return [t for t in backend.snapshot()["tasks"] if not status or t["status"] == status]

    @app.get("/tasks/{task_id}")
    def task(task_id: str):
        for t in backend.snapshot()["tasks"]:
            if t["task_id"] == task_id:
                return t
        raise HTTPException(404, f"작업 {task_id} 없음")

    @app.post("/tasks")
    def submit(body: TaskIn):
        ok, tid, msg = backend.submit(body.type, body.targets, body.priority, body.robot_id, body.requested_by)
        if not ok:
            raise HTTPException(400, msg)
        return {"task_id": tid, "message": msg}

    @app.delete("/tasks/{task_id}")
    def cancel(task_id: str, reason: str = "api 취소"):
        ok, msg = backend.cancel(task_id, reason)
        if not ok:
            raise HTTPException(400, msg)
        return {"task_id": task_id, "message": msg}

    @app.get("/zones")
    def zones():
        s = backend.snapshot()
        return {"zones": s["zones"], "elevator": s["elevator"], "blocked_edges": s["blocked_edges"]}

    @app.get("/events")
    def events(robot: str = "", n: int = 20):
        return backend.events(robot, n)

    @app.get("/places")
    def places():
        return backend.places()

    @app.post("/inject")
    def inject(cmd: dict):
        return {"result": backend.inject(cmd)}

    @app.get("/", response_class=HTMLResponse)
    def dashboard():
        return DASHBOARD_HTML

    return app


DASHBOARD_HTML = """<!doctype html><html lang="ko"><head><meta charset="utf-8"><title>AMR 관제</title>
<style>
body{font-family:system-ui,sans-serif;margin:16px;color:#222}
table{border-collapse:collapse;margin:8px 0;font-size:13px}td,th{border:1px solid #ccc;padding:4px 8px}
th{background:#f3f3f3}.IDLE{color:#2a7}.BUSY{color:#26c}.WAITING{color:#c80}.CHARGING{color:#83c}
.ERROR{color:#c22;font-weight:600}.OFFLINE{color:#888}svg{border:1px solid #ccc;background:#fafafa}
</style></head><body>
<h2>AMR 관제 화면</h2><div id="t"></div>
<svg id="map" width="640" height="400" viewBox="0 0 16 10"></svg>
<h3>로봇</h3><table id="robots"></table><h3>작업</h3><table id="tasks"></table>
<h3>구역</h3><table id="zones"></table><h3>최근 이벤트</h3><table id="events"></table>
<script>
const racks=[[3,2.6,10,0.8],[3,4.6,10,0.8],[3,6.6,10,0.8]];
function row(cells,th){return '<tr>'+cells.map(c=>(th?'<th>':'<td>')+c+(th?'</th>':'</td>')).join('')+'</tr>'}
async function refresh(){
 const [robots,tasks,zones,events]=await Promise.all(['/robots','/tasks','/zones','/events?n=12']
   .map(u=>fetch(u).then(r=>r.json())));
 document.getElementById('robots').innerHTML=row(['ID','상태','위치','배터리','작업','설명','점유 구역'],1)+
  robots.map(r=>row([r.robot_id,'<span class="'+r.state+'">'+r.state+'</span>',r.floor+' '+r.node,
   Math.round(r.battery*100)+'%',r.task_id,r.detail,r.held_zones.join(',')])).join('');
 document.getElementById('tasks').innerHTML=row(['ID','유형','목표','우선순위','상태','로봇','결과'],1)+
  tasks.slice(-10).reverse().map(t=>row([t.task_id,t.type,t.targets.join(' > '),t.priority,t.status,t.robot_id,t.result])).join('');
 document.getElementById('zones').innerHTML=row(['구역','점유','대기'],1)+
  Object.entries(zones.zones).map(([k,v])=>row([k,v.holders.join(','),v.queue.join(',')])).join('')+
  row(['엘리베이터',zones.elevator.floor+' '+zones.elevator.state,zones.elevator.queue.join(',')]);
 document.getElementById('events').innerHTML=row(['t','유형','로봇','작업','내용'],1)+
  events.slice().reverse().map(e=>row([e.t,e.type,e.robot,e.task,e.detail])).join('');
 let s='';racks.forEach(r=>s+=`<rect x="${r[0]}" y="${10-r[1]-r[3]}" width="${r[2]}" height="${r[3]}" fill="#bbb"/>`);
 const col={IDLE:'#2a7',BUSY:'#26c',WAITING:'#c80',CHARGING:'#83c',ERROR:'#c22',OFFLINE:'#888'};
 robots.filter(r=>r.floor=='1F').forEach(r=>{s+=`<circle cx="${r.x}" cy="${10-r.y}" r="0.25" fill="${col[r.state]||'#000'}"/>
  <text x="${r.x+0.3}" y="${10-r.y-0.3}" font-size="0.35">${r.robot_id}</text>`});
 document.getElementById('map').innerHTML=s;
 document.getElementById('t').textContent='갱신 '+new Date().toLocaleTimeString();
}
setInterval(refresh,1000);refresh();
</script></body></html>"""
