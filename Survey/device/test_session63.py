"""Exercise native scanner control flow with isolated, inert hardware adapters."""
import importlib.util, json, signal, struct, sys, time, tempfile, unittest
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch, MagicMock
import p63_guide
from verify63 import simulate,gap_test
from health63 import PoseGuard

class Session63(unittest.TestCase):
    def test_latch(self):
        a=PoseGuard()
        self.assertTrue(a.update(1,(0,0,0)))
        self.assertFalse(a.update(2,(3,0,0)))
        self.assertFalse(a.update(3,(3,0,0)))
    def test_synthetic_loop(self):
        for k in ('door','wall','window'):
            self.assertEqual(simulate(k)['verified'],1)
        self.assertFalse(simulate('door',False)['verified'])
        self.assertEqual(gap_test()['filled'],1)
    def test_buttons_and_save(self):
        self._exercise('touch')

    def test_r2_learn(self):
        self._exercise('fit')

    def test_r2_armed_then_tap(self):
        self._exercise('cancel')

    def test_r2_start_stop_and_save(self):
        self._exercise('link')

    def test_handle_only_rescan_and_save(self):
        self._exercise('rescan')

    def test_handle_only_zone_voice_and_save(self):
        self._exercise('grip')

    def test_r2_touch_disconnected(self):
        self._exercise('offline')

    def _exercise(self,case):
        with ExitStack() as st:
            tmp=Path(st.enter_context(tempfile.TemporaryDirectory()))
            maix=MagicMock()
            dsp=maix.display.Display.return_value
            dsp.width.return_value=640
            dsp.height.return_value=480
            sensor=MagicMock()
            sensor.Sensor.return_value.exp=10000
            sensor.Sensor.return_value.gain=2048
            start=time.monotonic()
            counter=[0]
            # Voice start can only request readiness. User manually initiates the silent trial.
            # Idle -> camera only -> checklist -> non-laser rescan -> checklist -> save.
            clicks={2:(313,445,1),4:(65,135,1),6:(60,445,1),10:(280,443,1),13:(505,445,1),18:(334,433,1),21:(280,443,1),25:(505,445,1),30:(540,448,1),32:(70,437,1),34:(500,430,1)}
            if case!='touch':clicks={}
            if case=='touch':clicks[4]=(65,90,1)
            if case=='cancel':clicks={8:(180,442,1)}
            if case=='offline':clicks={3:(180,442,1),10:(180,442,1)}
            maix.touchscreen.TouchScreen.return_value.read.side_effect=lambda:clicks.get(counter[0],(0,0,0))
            maix.app.need_exit.side_effect=lambda:counter[0]>36
            dev=SimpleNamespace(GuardedLaser=MagicMock(side_effect=AssertionError("laser forbidden")),take_test_request=lambda:None)
            modules=dict(maix=maix,sensor63=sensor,p63_device=dev,l1_laser=SimpleNamespace(LASER_SAMPLE_STRUCT=struct.Struct('<qiiBBH')))
            st.enter_context(patch.dict(sys.modules,modules))
            st.enter_context(patch.object(sys,'path',list(sys.path)))
            st.enter_context(patch.object(signal,'signal'))
            st.enter_context(patch.object(p63_guide.p63_map,'ask',side_effect=AssertionError("offline")))
            proc=st.enter_context(patch.object(p63_guide.subprocess,'Popen'))
            proc.return_value.poll.return_value=0
            proc.return_value.stdout.fileno.return_value=0
            spec=importlib.util.spec_from_file_location('_scannerTest',Path(__file__).parent/'main.py')
            app=importlib.util.module_from_spec(spec)
            spec.loader.exec_module(app)
            app.os=SimpleNamespace(**{k:getattr(app.os,k) for k in dir(app.os) if not k.startswith('__')})
            app.os.read=lambda *args:b''
            app.VIO_ROOT=app.DATA_ROOT=str(tmp)
            app.BUSY_PATH=str(tmp/'busy')
            app.CALIB_JSON=str(tmp/'no.json')
            app.status=MagicMock()
            app.LiveLocalVIO=None
            app.key_ready=lambda:case=='grip'
            live_capture=[]
            hw=st.enter_context(patch.object(app.r2io,'Board')).return_value
            startup=[]
            hw.open.side_effect=lambda:startup.append('laser_off')
            sensor.Sensor.side_effect=lambda:startup.append('sensor_ready') or sensor.Sensor.return_value
            hw.start_keys.side_effect=lambda:startup.append('i2c7') or True
            hw.snapshot.return_value=dict(online=False,stable=False,low=True)
            hw.events.return_value=[]
            hw.check.return_value='手柄未接'
            hw.off.return_value=True
            hw.close.return_value=None
            fake=MagicMock()
            fake.expired=False
            fake.last_error_code=fake.last_raw_line=''
            fake.stop.return_value={'iLD:0':True,'iHALT':True,'L_ON_low':True}
            factory=st.enter_context(patch.object(app.r2io,'checked_laser')).return_value
            factory.return_value=fake
            keyframes={}
            if case in ('fit','link','cancel','rescan','grip'):
                hw.snapshot.return_value=dict(online=True,stable=True,low=True,ready=True,det=True,keys=[])
                hw.check.return_value=''
                if case=='fit':
                    keyframes={1:('PREV','long'),2:('OK','long'),12:('OK','long'),15:('MEAS','long')}
                    keyframes.update({i+4:(k,'short') for i,k in enumerate(('MEAS','OK','NEXT','PREV','DOWN','UP'))})
                if case in ('link','cancel'):
                    keyframes={3:('MEAS','long'),10:('OK','short'),20:('MEAS','short'),24:('OK','short')}
                if case in ('rescan','grip'):
                    (tmp/'r2_keys69.json').write_text(json.dumps({k:k for k in ('UP','DOWN','PREV','NEXT')}))
                if case=='rescan':
                    keyframes={2:('MEAS','long'),9:('OK','short'),14:('MEAS','short'),17:('UP','long'),
                               24:('OK','short'),29:('MEAS','short'),32:('OK','short')}
                if case=='grip':
                    keyframes={2:('NEXT','short'),4:('DOWN','short'),8:('OK','short'),11:('NEXT','short'),
                           14:('OK','long'),20:('UP','short'),23:('DOWN','short'),25:('MEAS','short'),
                           28:('OK','short'),31:('NEXT','short'),34:('OK','short')}
                hw.events.side_effect=lambda:[keyframes[counter[0]]] if counter[0] in keyframes else []
            if case!='touch':
                app.time=SimpleNamespace(**{k:getattr(time,k) for k in dir(time) if not k.startswith('__')})
                app.time.monotonic=lambda:start+.1*counter[0]
                app.read_battery_pct=lambda:80
                stamp=time.monotonic_ns()
                samples=iter([app.IMU_SAMPLE.pack(stamp,0,0,0,9.8,0,0,0),b''])
                app.os.read=lambda *args:next(samples)
                st.enter_context(patch.object(app.field,'space_mib',return_value=12000))
                st.enter_context(patch.object(app.field,'net_label',return_value='offline'))
            class Speech:
                busy=False
                def preview(self,jpg):self.last=jpg
                def __init__(self):
                    self.reply=None
                    self.tasks=iter(['start','door','check'])
                def begin(self):
                    self.reply={'action':next(self.tasks),'message':'test'}
                    return True
                def begin_live(self):
                    live_capture.append(counter[0])
                    return True
                def poll(self):
                    prev,self.reply=self.reply,None
                    return prev
                def cancel(self):self.reply=None
                def close(self):self.cancel()
            st.enter_context(patch.object(app.speech68,'Speech',Speech))
            draw=st.enter_context(patch.object(app.hud67,'result_map',wraps=app.hud67.result_map))
            app.read_battery_pct=lambda:80
            class Pump:
                def __init__(self,cam,stop,box,*args):
                    self.box=box
                    self.n=0
                def next(self):
                    self.n+=1
                    counter[0]=self.n
                    rec=self.box[0]
                    jpeg=b'\xff\xd8demo\xff\xd9'
                    t=int((start+self.n/30)*1e9)
                    if case!='touch':
                        t=stamp
                        if self.n==1:time.sleep(.03)
                    if rec: rec.push_img(t,self.n,640,480,10000,2048,jpeg)
                    return None,t,self.n,jpeg,rec
                def stop(self):pass
            app.FramePump=Pump
            with patch('builtins.print'):
                app.run_scanner()
            hw.close.assert_called_once()
            self.assertEqual(startup[:3],['laser_off','sensor_ready','i2c7'])
            if case in ('fit','cancel','offline'):
                self.assertFalse(list(tmp.glob("rec_*")))
                factory.assert_not_called()
                hw.power_for_confirmed_start.assert_not_called()
                if case=='fit':
                    direction=json.loads((tmp/'r2_keys69.json').read_bytes())
                    self.assertEqual(direction,dict(NEXT='UP',PREV='DOWN',DOWN='PREV',UP='NEXT'))
                return
            d=next(tmp.glob("rec_*"))
            if case=='rescan':
                self.assertEqual(fake.start_confirmed.call_count,2)
                self.assertEqual(fake.stop.call_count,2)
                self.assertTrue(json.loads((d/'quality63.json').read_bytes())['laser_stop']['L_ON_low'])
                return
            if case=='grip':
                factory.assert_not_called()
                self.assertEqual(live_capture,[14])
                msgs=[json.loads(x) for x in (d/'coverage_p63.jsonl').read_bytes().splitlines()]
                self.assertEqual([m['label'] for m in msgs if m['event']=='zone_mark'],['房间一','房间二'])
                self.assertTrue(any(m['event']=='field_mark' for m in msgs))
                self.assertTrue(draw.called)
                self.assertTrue((d/'quality63.json').is_file())
                return
            if case=='link':
                factory.assert_called_once()
                self.assertEqual(factory.call_args.kwargs['dev'],'/dev/ttyS2')
                fake.start_confirmed.assert_called_once()
                fake.stop.assert_called_once()
                self.assertFalse((tmp/'busy').exists())
                q=json.loads((d/'quality63.json').read_bytes())
                self.assertTrue(q['laser_stop']['L_ON_low'])
                self.assertFalse(q['status']['laser_extrinsics_verified'])
                for name in ('outline68.json','assistant68.json'):
                    f=json.loads((d/name).read_bytes())
                    self.assertEqual((f['version'],f['acquisition']),('P6.8','P6.9'))
                    self.assertFalse(f['laser_extrinsics_verified'])
                return
            factory.assert_not_called()
            msgs=[json.loads(x) for x in (d/'coverage_p63.jsonl').read_text('utf8').splitlines()]
            self.assertEqual([x['event'] for x in msgs if x['event'] in ('review','resume','stop')],['review','resume','review','stop'])
            self.assertFalse(dev.GuardedLaser.called)
            self.assertEqual([x['intent'] for x in msgs if x['event']=='command'],['door','check'])
            self.assertTrue(draw.called)
            marks=json.loads((d/'assistant68.json').read_bytes())['marks']
            self.assertEqual([m['kind'] for m in marks],['door'])
            self.assertEqual(marks[0]['seq'],10)
            self.assertFalse(json.loads((d/'coverage_p63.json').read_text(encoding='utf8'))['requested'])
            self.assertEqual(json.loads((d/'quality63.json').read_text('utf8'))['status']['saved'],[24,0,0])
            self.assertTrue((d/'session.pvio').stat().st_size>0)
            self.assertFalse((tmp/'busy').exists())

if __name__=='__main__': unittest.main()
