"""On-device safeguards. Idle preview never issues an L1 start command."""
import time
import threading
from l1_laser import L1LaserReader

class GuardedLaser(L1LaserReader):
    def __init__(self,**kwargs):
        super().__init__(**kwargs)
        self.finishing=threading.Lock()
        self.ack={'iHALT':False,'iLD:0':False}
        self.done=threading.Event()
        self.deadline=0
        self.heartbeat=0
        self.expired=False
    def _send_wait_ok(self,cmd,timeout_s=2.5):
        raw=super()._send_wait_ok(cmd,timeout_s)
        if self.done.is_set() and cmd in ('iHALT','iLD:0'):
            self.ack[cmd]='OK' in raw.decode('ascii','ignore')
        return raw
    def arm(self,seconds):
        self.heartbeat=time.monotonic()
        self.deadline=self.heartbeat+seconds
        def watchdog():
            while not self.done.wait(.15):
                now=time.monotonic()
                if now>=self.deadline or now-self.heartbeat>4.0:
                    self.expired=True
                    self.stop()
                    return
        threading.Thread(target=watchdog,daemon=True).start()
    def stop(self):
        with self.finishing:
            if not self.done.is_set():
                self.done.set()
                super().stop()
            return dict(self.ack)
