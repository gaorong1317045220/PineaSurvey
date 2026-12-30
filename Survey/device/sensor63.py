"""Dedicated sensor process. UNIX socket only. Timestamps captured at Maix read return."""
import os,socket,struct,sys,time,subprocess,threading,queue
HEADER=struct.Struct("<QIII")

class FrameSender:
    """Keep cam.read() independent of short UNIX socket stalls. FIFO, no eviction."""
    def __init__(self,sock,capacity=48):
        self.sock=sock
        self.q=queue.Queue(capacity)
        self.failed=threading.Event()
        self.thread=threading.Thread(target=self._run,name='jpeg-tx',daemon=True)
        self.thread.start()
    def _run(self):
        try:
            while True:
                b=self.q.get()
                if b is None:return
                self.sock.sendall(b)
        except OSError:
            self.failed.set()
    def put(self,item):
        while not self.failed.is_set():
            try:
                self.q.put(item,timeout=.08)
                return
            except queue.Full:continue
        raise BrokenPipeError('closed camera consumer')
    def close(self):
        try:self.q.put(None,timeout=.20)
        except queue.Full:
            try:self.sock.shutdown(socket.SHUT_RDWR)
            except OSError:pass
        self.thread.join(.25)

def stream(fd):
    from maix import camera,image
    sock=socket.socket(fileno=fd)
    try:
        os.nice(-4)
    except OSError:
        pass
    cam=camera.Camera(640,480,image.Format.FMT_RGB888,fps=30,buff_num=4)
    sender=None
    try:
        cam.awb_mode(camera.AwbMode.Auto)
        for _ in range(20): cam.read()
        cam.exp_mode(camera.AeMode.Manual)
        cam.awb_mode(camera.AwbMode.Manual)
        cam.exposure(10000)
        cam.gain(2048)
        for _ in range(8): cam.read()
        sock.sendall(struct.pack('<II',int(cam.exposure()),int(cam.gain())))
        sender=FrameSender(sock)
        seq=0
        while True:
            frame=cam.read()
            ts=time.monotonic_ns()
            jpeg=frame.to_jpeg(quality=80).to_bytes()
            usec=(time.monotonic_ns()-ts)//1000
            sender.put(HEADER.pack(ts,seq,len(jpeg),usec)+jpeg)
            seq+=1
    except (BrokenPipeError,ConnectionResetError):
        pass
    finally:
        cam.close()
        sock.close()
        if sender:sender.close()

class Sensor:
    def __init__(self):
        self.rx,tx=socket.socketpair()
        tx.setsockopt(socket.SOL_SOCKET,socket.SO_SNDBUF,512*1024)
        self.proc=subprocess.Popen([sys.executable,'-B',__file__,str(tx.fileno())],
                                   pass_fds=(tx.fileno(),),stdout=subprocess.DEVNULL)
        tx.close()
        self.rx.settimeout(10)
        try:
            self.exp,self.gain=struct.unpack('<II',self.readn(8))
        except Exception:
            self.close()
            raise
        self.rx.settimeout(1)
    def readn(self,size):
        buf=self.rx.recv(size)
        while len(buf)<size:
            chunk=self.rx.recv(size-len(buf))
            if not chunk: raise EOFError('sensor closed')
            buf+=chunk
        return buf
    def packet(self):
        ts,seq,n,usec=HEADER.unpack(self.readn(HEADER.size))
        if not 0<n<=1024*1024: raise ValueError('jpeg size')
        return ts,seq,self.readn(n),usec
    def close(self):
        self.rx.close()
        try: self.proc.wait(2)
        except subprocess.TimeoutExpired:
            self.proc.terminate()
            self.proc.wait(2)

if __name__=='__main__':
    stream(int(sys.argv[1]))
