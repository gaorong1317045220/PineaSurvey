"""One sensor reader. Keep the newest frame for UI, record every actual frame."""
import threading,time

class FramePump:
    def __init__(self,cam,stopping,box,poses,lock,exp,gain,hist,timing):
        self.latest=None
        self.ready=threading.Event()
        self.abort=threading.Event()
        self.error=None
        self.n=0
        def worker():
            try:
                while not stopping.is_set() and not self.abort.is_set():
                    ts,seq,jpeg,usec=cam.packet()
                    self.n+=1
                    hist.append(ts)
                    with lock:
                        rec=box[0]
                    if rec is not None and ts*1e-9>=rec.start_wall:
                        timing['jpeg'].append(usec*1e-6)
                        timing['arrival'].append((time.monotonic_ns()-ts)*1e-9)
                        with lock:
                            if rec is box[0]:
                                rec.push_img(ts,seq,640,480,exp,gain,jpeg)
                                if poses[0] is not None:
                                    poses[0].feed_img(ts,seq,640,480,exp,gain,jpeg)
                    elif rec is not None:
                        continue
                    self.latest=(None,ts,seq,jpeg,rec)
                    self.ready.set()
            except Exception as exc:
                if not stopping.is_set() and not self.abort.is_set():
                    self.error=exc
                    self.ready.set()
        self.thread=threading.Thread(target=worker,daemon=True)
        self.thread.start()
    def next(self):
        if not self.ready.wait(1.2):
            raise TimeoutError('camera stalled')
        self.ready.clear()
        if self.error is not None: raise self.error
        return self.latest
    def stop(self):
        self.abort.set()
        self.thread.join(1.3)

def review_draw(hud,canvas,draw_rect,center,palette,width,height,guide,page,elapsed,ack,can_resume):
    bg,border,white,gray,cyan,yellow,green,red,dark=palette
    rows=guide.checklist()
    pages=max(1,(len(rows)+4)//5)
    page=page%pages
    hud.draw_rect(0,0,width,height,bg,thickness=-1)
    hud.draw_string(18,16,"离场前检查",white,scale=1.15)
    center(hud,(252,7,372,42),f"已核 {len(guide.closed_spoken)}   待查 {len(rows)}   面壁复核 {guide.received} 次",cyan,.84)
    hud.draw_line(18,56,width-18,56,border,thickness=1)
    if not rows:
        hud.draw_string(20,96,"本段未检出待补项，仍需核对房间边界",green,scale=.93)
    for i,row in enumerate(rows[page*5:page*5+5]):
        draw_rect(hud,14,64+i*48,width-28,43,9,fill_col=dark)
        center(hud,(18,64+i*48,width-36,43),row,yellow if row.startswith("待补") else white,.88)
    from field67 import acknowledged
    mode='停测已应答' if acknowledged(ack) else ('请核对关光' if ack else '激光待机')
    hud.draw_string(18,315,f"{mode}  ·  相机仍在录制  ·  {max(0,int(17-elapsed))} 秒后保存",green if '核对' not in mode else red,scale=.85)
    from assistant68 import progress
    snap=progress(guide)
    line="%s  ·  观测 %s 分  ·  %s"%(snap['room'],snap['score'],snap['reason'])
    center(hud,(12,341,width-24,44),line,gray,.80)
    choice="长按上 · 补扫出光" if guide.laser else "长按上 · 无光补扫"
    for i,(label,color) in enumerate([(f"左右翻页 {page+1}/{pages}",cyan),(choice if can_resume else "即将保存",yellow),("中键 · 保存结束",green)]):
        rect=(8+i*212,height-80,200,66)
        draw_rect(hud,*rect,10,fill_col=dark,border_col=color,border_w=2)
        center(hud,rect,label,color,scale=.79)
