import unittest
from unittest.mock import patch
from types import SimpleNamespace as Obj
import mission as m
import numpy as np
import cv2


class Tests(unittest.TestCase):
    def test_images(self):
        frame = np.zeros((300, 300, 3), np.uint8)
        cv2.circle(frame, (150,150), 115, (255,255,255), 6)
        self.assertFalse(m.sees_h(frame))
        for x in (104,176):
            frame[90:210,x:x+20] = 255
        self.assertFalse(m.sees_h(frame))
        frame[140:160,104:196] = 255
        for angle in range(0,180,10):
            rotated = cv2.warpAffine(frame, cv2.getRotationMatrix2D((150,150),angle,1), (300,300))
            self.assertTrue(m.sees_h(rotated), angle)

    def test_east(self):
        start = Obj(x=2,y=3)
        n,e = m.travel(start,start,m.math.pi/2)
        self.assertAlmostEqual(n,0)
        self.assertEqual(e,.75)
        with self.assertRaises(RuntimeError):
            m.travel(start,Obj(x=4,y=5),m.math.pi/2)

    def simulate(self, event):
        now = [0.]
        x = [0.]
        speed = [0.]
        land = []
        airborne = []
        def sleep(dt):
            now[0] += dt
            x[0] += speed[0]*dt
        def msg(kind, **kw):
            return Obj(get_srcComponent=lambda:1,get_srcSystem=lambda:1,get_type=lambda:kind,**kw)
        def packets():
            while True:
                armed = now[0] >= .5 and not land
                mode = 9 if land else 5 if event=='pilot' and x[0]>2 else 4
                yield msg('HEARTBEAT', custom_mode=mode, base_mode=128 if armed else 0)
                yield msg('LOCAL_POSITION_NED',x=x[0],y=0,z=0,vz=0)
                yield msg('GLOBAL_POSITION_INT',hdg=0,relative_alt=3000 if airborne else 0)
                yield msg('EXTENDED_SYS_STATE',landed_state=1)
                yield None
        stream = packets()
        def command(*args):
            if args[2]==22:
                airborne.append(args[-1])
        def check():
            if event=='failure' and x[0]>2:
                raise RuntimeError('Camera')
            return 0
        cam=Obj(check=check, detected=Obj(is_set=lambda:event=='marker' and x[0]>2))
        mav=Obj(command_long_send=command, heartbeat_send=lambda *a:None,
                set_mode_send=lambda *a:land.append(a[-1]),
                set_position_target_local_ned_send=lambda *a:speed.__setitem__(0,a[8]))
        link=Obj(mav=mav,recv_match=lambda **kw:next(stream))
        with patch.object(m,'clock',lambda:now[0]), patch.object(m.time,'sleep',sleep):
            if event=='failure':
                with self.assertRaisesRegex(RuntimeError,'Camera'):
                    m.mission(link,cam,3)
            else:
                m.mission(link,cam,3)
        self.assertEqual(airborne,[3])
        self.assertEqual(land,[] if event=='pilot' else [9])
        self.assertAlmostEqual(x[0],10 if event=='normal' else 2,delta=.3)

    def test_flights(self):
        for event in ['normal','marker','failure','pilot']:
            with self.subTest(event=event):
                self.simulate(event)


if __name__ == '__main__':
    unittest.main()
