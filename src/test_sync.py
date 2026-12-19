import unittest
from dual_probe import pair, steady

def run(ts, imu, cuts=()):
    frames=[(i,t,0,100,2.0) for i,t in enumerate(ts)]
    return [(k,dt) for _,k,dt in pair(frames,[(t,) for t in imu],cuts)]

from calibration import RestInput

class TestRest(unittest.TestCase):
    def test_filter_acc_only(self):
        r=RestInput()
        def one(n,x):
            return r.feed((n,n*50,x,0,16384,100+n,210,320,1000))
        for i in range(4):
            one(i,0)
        self.assertEqual(one(4,500),(4,200,100,0,16384,104,210,320,1000))
        self.assertEqual(one(5,3000)[2],3000)
        self.assertEqual(one(12,250)[2],250)
    def test_gyro_motion_not_accepted(self):
        import sys
        from dual_probe import CAN
        sys.path.insert(0,str(CAN/"host"))
        from pose import Pose
        r=RestInput()
        p=Pose()
        for i in range(61):
            self.assertFalse(p.add(r.feed((i,i*50,0,0,16384,0,0,1500,1000))))
        for i in range(61,115):
            p.add(r.feed((i,i*50,0,0,16384,0,0,0,1000)))
        self.assertIsNotNone(p.q)

class TestHead(unittest.TestCase):
    def test_reference_and_body_axes(self):
        import math,sys
        from dual_probe import CAN
        sys.path.insert(0,str(CAN/"host"))
        from pose import delta,mul
        from robot import relative,view_matrix
        base=delta((.18,.6,-.3))
        for v,expected in [((0,0,0),(0,0,1)),((0,math.pi/2,0),(0,-1,0)),
                           ((0,0,math.pi/2),(1,0,0)),((math.pi/2,0,0),(0,0,1))]:
            m=view_matrix(relative(base,mul(base,delta(v))))
            for a,b in zip(m[2::3],expected):
                self.assertAlmostEqual(a,b)
        m=view_matrix(delta((math.pi/2,0,0)))
        self.assertAlmostEqual(m[1],-1)
        self.assertAlmostEqual(m[4],0)

class TestTracking(unittest.TestCase):
    def setUp(self):
        import sys
        from dual_probe import CAN
        sys.path.insert(0,str(CAN/"host"))
        from tracking import Tracking
        self.t=Tracking()
        for i in range(51):
            self.t.add(i*50000,(i,i*50,0,0,16384,3,2,1,1000))
        self.assertIsNotNone(self.t.pose.q)

    def test_resume_without_integrating_gap(self):
        old=self.t.pose.q
        for tag in ("CAN_RETRY","CAN_VERIFY","CAN_VERIFY","CAN_RESUMED"):
            self.t.event(tag)
        self.assertEqual(self.t.add(3150000,(83,3150,0,0,16384,0,0,12000,1000)),(True,True))
        self.assertEqual(old,self.t.pose.q)
        self.assertEqual(self.t.epoch,0)
        self.assertEqual(self.t.reused,1)
        self.t.add(3200000,(85,3200,0,0,16384,0,0,12000,1000))
        self.assertNotEqual(old,self.t.pose.q)

    def test_reset_during_retry(self):
        self.t.event("CAN_RETRY")
        self.assertFalse(self.t.add(3150000,(2,40,0,0,16384,0,0,0,1000))[0])
        self.assertIsNone(self.t.pose.bias)

    def test_outage_and_stale(self):
        from tracking import recent
        self.assertIsNone(recent([(1000,)],251000))
        self.assertIsNotNone(recent([(1000,)],250999))
        self.t.event("CAN_WAIT")
        self.t.event("CAN_WAIT")
        self.assertEqual(self.t.epoch,1)
        self.assertFalse(self.t.add(3150000,(83,3150,0,0,16384,0,0,0,1000))[0])

    def test_long_gap(self):
        self.assertFalse(self.t.add(4000000,(125,4000,0,0,16384,0,0,0,1000))[0])

class TestPan(unittest.TestCase):
    def test_lag_sign_and_gates(self):
        from motion_check import estimate
        import math
        def spin(t):
            return 20*math.sin(t*5.3)+12*math.sin(t*10.8)
        imu=[(t,0.,0.,spin(t/1e6)) for t in range(0,12000000,50000)]
        for lag in (-70000,90000):
            flow=[(t,30,-2*spin((t-lag)/1e6),0.) for t in range(0,12000000,40000)]
            s,_=estimate(flow,imu)
            self.assertIn(f"{lag//1000:+d} ms",s)
            stronger=[(t,50*math.cos(t/1e6*2),0,gz) for t,_,_,gz in imu]
            self.assertIn("Z 轴",estimate(flow,stronger)[0])
            still=[(t,n,x if t<5e6 else 0.,y) for t,n,x,y in flow]
            self.assertNotIn("运动对应",estimate(still,imu)[0])
        self.assertNotIn("运动对应",estimate(flow,[(t,0,0,0) for t,*_ in imu])[0])
        self.assertNotIn("运动对应",estimate(flow,imu[:50]+imu[60:])[0])
        self.assertNotIn("运动对应",estimate([(t,0,0,0) for t,*_ in flow],imu)[0])
        self.assertNotIn("运动对应",estimate([(t,30,50*math.sin(t/1e6*1.9),0) for t,*_ in flow],imu)[0])

class TestFusion(unittest.TestCase):
    def test_direction_scale_and_reject(self):
        import math
        from motion_check import estimate
        def spin(t): return 20*math.sin(t*5.3)+12*math.sin(t*10.8)
        imu=[(t,0.,0.,spin(t/1e6)) for t in range(0,12000000,50000)]
        flow=[(t,30,-2*spin((t+30000)/1e6),0.) for t in range(0,12000000,40000)]
        models=[]
        estimate(flow,imu,models)
        self.assertEqual((models[0].axis,models[0].lag_ms),(3,-30))
        self.assertAlmostEqual(models[0].gain,-2,delta=.09)
        for bad in ([(t,n,v*(1 if t<6000000 else .38),0) for t,n,v,_ in flow],
                    [(t,n,v if t<6000000 else 0,0) for t,n,v,_ in flow]):
            reject=[]
            estimate(bad,imu,reject)
            self.assertFalse(reject)

    def test_bracket_and_fallback(self):
        from fusion import Model,Assist
        m=Model(3,-30,-2)
        a=Assist()
        gy=[(950000,0,0,10),(1000000,0,0,10),(1050000,0,0,20)]
        dx,used=a.horizontal(m,1000000,40000,-.8,24,gy,0,1050000)
        self.assertTrue(used)
        self.assertAlmostEqual(dx,-.872)
        for readings,cut,clock in [(gy,990000,1050000),(gy[:-1],0,1050000),(gy,0,1390000)]:
            self.assertEqual(a.horizontal(m,1000000,40000,-.8,24,readings,cut,clock),(-.8,False))
        self.assertEqual(a.horizontal(m,1000000,40000,3,24,gy,0,1050000),(3,False))
        self.assertEqual(a.horizontal(m,1000000,40000,0,0,gy,0,1050000),(0,False))

    def test_recalibration_invalidates_previous_profile(self):
        from fusion import Model
        from motion_check import Pan
        from tempfile import TemporaryDirectory
        from pathlib import Path
        with TemporaryDirectory() as d:
            p=Path(d)/'cal.json'
            m=Model(2,10,-1.2)
            m.save(p)
            pan=Pan(profile=p)
            pan.begin(1000000,False)
            self.assertEqual(Model.load(p),m)
            pan.begin(1000000,True)
            self.assertEqual(Model.load(pan.path/'previous-calibration.json'),m)
            self.assertIsNone(Pan(profile=p).model)
            pan.update(13000000)
            self.assertIsNone(pan.model)
            self.assertIsNone(Pan(profile=p).model)

    def test_rolling_recovery_and_restart(self):
        from motion_check import Pan
        from tempfile import TemporaryDirectory
        from pathlib import Path
        import math
        with TemporaryDirectory() as d:
            p=Path(d)/'cal.json'
            pan=Pan(automatic=True,profile=p)
            pan.begin(1000000,True)
            pan.update(13000000)
            self.assertIsNone(pan.model)
            def spin(t): return 20*math.sin(t*5.3)+12*math.sin(t*10.8)
            pan.gyro.extend((t,0.,0.,spin(t/1e6)) for t in range(3000000,15000000,50000))
            pan.flow.extend((t,30,-2*spin((t+30000)/1e6),0.) for t in range(3000000,15000000,40000))
            pan.update(15000000)
            self.assertIsNone(pan.start)
            self.assertEqual(pan.model.lag_ms,-30)
            self.assertEqual(Pan(profile=p).model,pan.model)

    def test_profile(self):
        from fusion import Model
        from tempfile import TemporaryDirectory
        from pathlib import Path
        with TemporaryDirectory() as d:
            p=Path(d)/'cal.json'
            m=Model(2,10,-1.2)
            m.save(p)
            self.assertEqual(Model.load(p),m)
            p.write_text('{"axis":0,"lag_ms":10,"gain":2}')
            self.assertIsNone(Model.load(p))

class TestStabilizer(unittest.TestCase):
    def test_crop_and_recenter(self):
        from stabilizer import Stabilizer,transform
        f=Stabilizer()
        for dx in (30.,-30.,25.,-25.):
            xy=f.update(40000,25,dx,-dx)
            for w,h in ((500,250),(440,320),(900,400)):
                left,up,cw,ch,tx,ty,s=transform(w,h,1280,720,xy,True)
                self.assertLessEqual(tx,left)
                self.assertLessEqual(ty,up)
                self.assertGreaterEqual(tx+1280*s,left+cw)
                self.assertGreaterEqual(ty+720*s,up+ch)
                self.assertEqual(transform(w,h,1280,720,xy,False)[4:6],(left,up))
        for _ in range(16):
            xy=f.update(40000,0,25.,30.)
        self.assertLess(max(map(abs,xy)),.01)
        self.assertEqual(f.update(250000,25,1,2),(0.,0.))

    def test_jitter_and_pan(self):
        import math
        from stabilizer import Stabilizer
        filt=Stabilizer()
        motion=[2*math.sin(i*.04*math.tau*5) for i in range(101)]
        result=[0.]
        for a,b in zip(motion,motion[1:]):
            result.append(b+filt.update(40000,30,b-a,0.)[0])
        self.assertLess(sum(x*x for x in result),.16*sum(x*x for x in motion))
        for _ in range(80):
            shift=filt.update(40000,30,1.,0.)
        self.assertGreater(80+shift[0],72)

class TestAdaptive(unittest.TestCase):
    def test_shorter_wait_and_guard(self):
        from stabilizer import preview_wait
        from fusion import Model
        self.assertEqual(preview_wait(None),45000)
        self.assertEqual(preview_wait(Model(3,-20,2.46)),52000)
        self.assertEqual(preview_wait(Model(3,-80,2.46)),65000)
        self.assertEqual(preview_wait(Model(3,100,2.46)),45000)

    def test_lookahead_fallback(self):
        from stabilizer import Stabilizer
        f=Stabilizer()
        expected=f.update(33333,42,1,0)
        for bad in [(0,42,1,0),(70000,45,2,0),(34000,3,0,2),(33000,42,float("nan"),0)]:
            g=Stabilizer()
            self.assertEqual(g.update(33333,42,1,0,bad),expected)
            self.assertFalse(g.previewed)
        f.update(33333,42,1,0,(33333,42,1,0))
        self.assertTrue(f.previewed)
        self.assertEqual(f.update(81000,42,-5,0),(0.,0.))
        self.assertFalse(f.previewed)

    def test_slow_rate_and_dropout(self):
        from stabilizer import Stabilizer,continuous_gap
        f=Stabilizer()
        self.assertFalse(continuous_gap(81000,33333))
        self.assertTrue(continuous_gap(81000,80000))
        self.assertFalse(continuous_gap(90001,80000))
        for dt in (79990,80006,80070,79900,86000,74000):
            self.assertLess(f.update(dt,30,1.,0.)[0],0.)
        self.assertEqual(f.update(120000,30,1.,0.),(0.,0.))
        self.assertEqual(f.update(81000,30,1.,0.),(0.,0.))
        self.assertLess(f.update(81000,30,1.,0.)[0],0.)

    def test_record_policy(self):
        from capture_quality import usable_clip,guide
        self.assertFalse(usable_clip([0,600037292],range(15)))
        self.assertFalse(usable_clip([0,2_000_000_000],range(9)))
        self.assertTrue(usable_clip([0,1_900_000_000],range(40)))
        self.assertEqual([guide(t).split()[0] for t in [0,2,6,10,12]],
                         ["静止","小幅轻晃","慢转往返","放稳","正在保存"])

    def test_imu_hole(self):
        from capture_quality import annotate_imu
        rows=[dict(t_us=x) for x in (0,40000,90000,160000)]
        q=annotate_imu(rows,[1000,161000],1000,40000)
        self.assertEqual(q["imu_gaps"],[[0.,.16]])
        self.assertEqual(q["imu_paired"],3)
        self.assertEqual([r["imu_paired"] for r in rows],[1,1,0,1])

    def test_coverage(self):
        from capture_quality import quality
        rows=[dict(t_us=i*50000,raw_res=0.,dt_us=50000,reset=0) for i in range(120)]
        self.assertTrue(quality(rows)["coverage_ok"])
        for row in rows[40:80]:
            row["raw_res"]=None
        self.assertFalse(quality(rows)["coverage_ok"])
        self.assertEqual(quality(rows)["windows"][1]["valid"],0)

    def test_pan_then_stop(self):
        from stabilizer import Stabilizer
        for d in (.4,1.,4.,8.,-8.):
            f=Stabilizer()
            for i in range(20):
                x,_=f.update(33333,30,d,0,(33333,30,d if i<19 else 0,0))
            self.assertLess(abs(x),6.02)
            for _ in range(20):
                y,_=f.update(33333,30,0,0,(33333,30,0,0))
                self.assertLessEqual(abs(y),abs(x))
                self.assertGreaterEqual(y*x,0.)
                x=y
            self.assertLess(abs(x),.05)

    def test_small_shake(self):
        from stabilizer import Baseline,Stabilizer
        from math import sin,tau
        path=[2*sin(i*.04*tau*5) for i in range(103)]
        base,new=Baseline(),Stabilizer()
        a=b=0.
        for i in range(1,len(path)-1):
            d=path[i]-path[i-1]
            a+=(path[i]+base.update(40000,30,d,0)[0])**2
            b+=(path[i]+new.update(40000,30,d,0,(40000,30,path[i+1]-path[i],0))[0])**2
        self.assertLess(b,a)

class TestHybrid(unittest.TestCase):
    def test_interval_integral_and_bounds(self):
        from fusion import interval_rate
        samples=[(10000,0),(30000,10),(70000,0)]
        self.assertAlmostEqual(interval_rate(samples,1,10000,70000),5.)
        self.assertAlmostEqual(interval_rate(samples,1,20000,50000),7.5)
        self.assertIsNone(interval_rate(samples,1,5000,40000))
        self.assertIsNone(interval_rate(samples,1,10000,71000))
        self.assertIsNone(interval_rate([(10000,2),(110000,4)],1,40000,60000))

    def test_time_alignment(self):
        from fusion import Model,AlignedAssist
        m=Model(1,-20,1.)
        a=AlignedAssist()
        g=[(980000,0),(1000000,20),(1020000,0)]
        x,used=a.horizontal(m,1000000,40000,.6,30,g,0,1052000)
        self.assertTrue(used)
        self.assertEqual(a.method,"integral")
        self.assertAlmostEqual(x,.55)
        # Future samples must never affect the current estimate.
        b=AlignedAssist()
        x,used=b.horizontal(m,1000000,40000,.6,30,g,0,1010000)
        self.assertEqual(b.method,"midpoint")
        self.assertAlmostEqual(x,.65)

    def test_reentry(self):
        from fusion import Model,AlignedAssist
        m=Model(1,0,1.)
        a=AlignedAssist()
        g=[(900000,10),(950000,10),(1000000,10)]
        a.horizontal(m,1000000,40000,.6,30,g,0,1052000)
        self.assertEqual(a.horizontal(m,1150000,40000,.6,30,g,0,1202000),(.6,False))
        self.assertEqual(a.state,"fallback")
        g.extend([(1300000+i*50000,10) for i in range(5)])
        for i in range(3):
            t=1350000+i*50000
            x,used=a.horizontal(m,t,40000,.6,30,g,0,t+52000)
            self.assertTrue(used)
            self.assertAlmostEqual(a.weight,.25*(i+1)/3)
        self.assertEqual((a.gaps,a.resumed),(1,1))
        self.assertEqual(a.horizontal(m,t,40000,.6,30,g,t,t+52000),(.6,False))

    def test_static_and_slow_sweep(self):
        from stabilizer import Stabilizer
        f=Stabilizer()
        for _ in range(15):
            self.assertEqual(f.update(33333,30,0,0),(0.,0.))
        history=[i*.8+f.update(33333,30,.8,0,(33333,30,.8,0))[0] for i in range(95)]
        self.assertAlmostEqual((history[-1]-history[-31])/24,1.,delta=.01)
        self.assertEqual(f.fast,0.)
        f.update(33333,30,8,0)
        self.assertEqual(f.fast,1.)
        for _ in range(35):
            f.update(33333,30,0,0)
        self.assertEqual(f.fast,0.)

class TestPanResponse(unittest.TestCase):
    def test_rapid_reversals(self):
        from stabilizer import Stabilizer
        import math
        for hz in (4,5,6,8,10):
            path=[2*math.sin(i*.04*math.tau*hz) for i in range(103)]
            f=Stabilizer()
            power=0.
            for i in range(1,len(path)-1):
                x,_=f.update(40000,36,path[i]-path[i-1],0,
                             (40000,36,path[i+1]-path[i],0))
                power+=(x+path[i])**2
            self.assertLess(power,.05*sum(x*x for x in path))
            self.assertGreater(f.turns,1.5)
            f.update(40000,0,0,0)
            self.assertEqual(f.turns,0)

    def test_preview_timestamp_jitter(self):
        from stabilizer import Stabilizer
        # Equal displacement in the next image should not jump with USB arrival jitter.
        def first(gap):
            return Stabilizer().update(33333,32,.45,0,(gap,32,.4,0))[0]
        self.assertAlmostEqual(first(30000),first(37000))

    def test_gyro_confidence(self):
        from fusion import AlignedAssist, Model
        def weight(rate,n):
            a=AlignedAssist()
            g=[(950000,rate),(1000000,rate)]
            a.horizontal(Model(1,0,1.),1000000,40000,1.,n,g,0,1040000)
            return a.weight
        self.assertGreater(weight(25,12),weight(25,42))
        self.assertGreater(weight(25,42),weight(45,42))
        self.assertGreater(weight(45,42),weight(54,42))
        self.assertEqual(weight(60,42),0.)

class TestInertialBridge(unittest.TestCase):
    def observe(self,helper,rate=18.,**kwargs):
        from fusion import Model
        args=dict(model=Model(1,0,1.),t=1000000,dt=40000,dx=0,n=0,
                  gyro=[(950000,rate),(1000000,rate)],cut=0,now=1052000)
        args.update(kwargs)
        return helper.horizontal(**args)

    def test_lost_flow_uses_real_rate_only(self):
        from fusion import AlignedAssist
        for rate in (-18.,18.):
            a=AlignedAssist()
            x,used=self.observe(a,rate)
            self.assertTrue(used)
            self.assertTrue(0<x/(rate*.04)<=1.)
            self.assertEqual(a.state,"inertial")
            self.assertEqual(a.bridged,1)
            self.assertFalse(self.observe(AlignedAssist(bridge=False),rate)[1])
            self.assertFalse(self.observe(a,rate,model=None)[1])
            self.assertEqual(a.weight,0)

    def test_no_stale_motion(self):
        from fusion import AlignedAssist
        for args in [dict(rate=.1),dict(rate=float("nan")),dict(rate=600),
                     dict(cut=980000),dict(gyro=[]),dict(gyro=[(950000,4),(1060000,4)]),
                     dict(gyro=[(950000,4),(970000,4)]),dict(now=1100000),
                     dict(dt=110000)]:
            a=AlignedAssist()
            self.assertEqual(self.observe(a,**args),(0,False))
            self.assertEqual(a.bridged,0)

    def test_ease_after_quiet_wall(self):
        from fusion import AlignedAssist
        a=AlignedAssist()
        weights=[]
        for i,rate in enumerate([0,0,0,80,80,80,80]):
            t=1000000+i*40000
            _,used=self.observe(a,t=t,now=t+40000,gyro=[(t-40000,rate),(t,rate)])
            self.assertEqual(used,rate>0)
            weights.append(a.weight)
        self.assertTrue(0<weights[3]<weights[4]<weights[5])
        self.assertAlmostEqual(weights[5],weights[6])
        self.assertLessEqual(weights[3],.3)

    def test_no_vertical_injection_or_drift(self):
        from stabilizer import Stabilizer,ZOOM
        s=Stabilizer()
        s.update(33000,36,.5,1.)
        for _ in range(200):
            before=abs(s.y)
            x,y=s.update(33000,0,6.,-90.,inertial=True)
            self.assertLessEqual(abs(x),160*.46*(1-1/ZOOM))
            self.assertLessEqual(abs(y),before)
        for _ in range(25):
            x,y=s.update(33000,0,0,0)
        self.assertLess(abs(x)+abs(y),.001)

    def test_recovery_does_not_reuse_stale_rate(self):
        from fusion import AlignedAssist
        a=AlignedAssist()
        self.observe(a)
        self.assertFalse(self.observe(a,gyro=[],cut=1010000)[1])
        weights=[]
        for j in range(3):
            t=1150000+j*50000
            self.assertTrue(self.observe(a,t=t,now=t+40000,gyro=[(t-50000,18),(t,18)])[1])
            weights.append(a.weight)
        self.assertTrue(0<weights[0]<weights[1]<weights[2]<=1)
        self.assertTrue(self.observe(a,n=30,dx=.72,t=1300000,now=1340000,
                                     gyro=[(1250000,18),(1300000,18)])[1])
        self.assertEqual(a.state,"fusion")

class TestSync(unittest.TestCase):
    def test_nearest_previous_and_next(self):
        self.assertEqual(run([5,6,7,10],[1,11]),[(0,-4),(0,-5),(1,4),(1,1)])
    def test_cut(self):
        self.assertEqual(run([8,10,11],[9,15],[10]),[(0,1),(1,5),(1,4)])
        self.assertEqual(run([15],[9],[10]),[(None,None)])
    def test_limit(self):
        self.assertEqual(run([40001,40002],[1]),[(0,-40000),(None,None)])
        self.assertEqual(run([3],[]),[(None,None)])
    def test_bad_frame(self):
        self.assertEqual(list(pair([(5,20,10,0,-2)],[(21,)],[])),[(5,None,None)])
    def test_stale(self):
        self.assertEqual(list(pair([(5,120001,10000,1,2)],[(120002,)],[])),[(5,None,None)])
    def test_startup_only(self):
        f=[(0,120001,1,1,2),(1,250000,2,1,1),(2,270000,260000,1,2)]
        self.assertEqual(steady(f), f[1:])
        self.assertEqual(steady(f[2:]),f[2:])
    def test_clock_order(self):
        with self.assertRaises(ValueError): run([9,8],[10])
        with self.assertRaises(ValueError): run([9],[8,8])


class TestPreviewPerf(unittest.TestCase):
    def test_counts_only_selected_images_and_their_first_paint(self):
        from acceptance import summarize
        ev={'rx':[(1,1,2),(8,2,9),(10,3,11),(40,5,45),(100,6,101)],
            'gui':[(10,18,19,True,False),(40,50,52,True,True)],
            'draw':[(10,25),(40,73),(100,107)]}
        x=summarize(ev,[],8,100)
        self.assertEqual((x['accepted'],x['selected'],x['rendered']),(3,2,2))
        self.assertEqual(x['seq_gaps'],1)
        self.assertEqual(x['bridge_selected'],1)
        self.assertEqual(x['dq_to_paint_ms']['p95'],.033)
        self.assertEqual(x['draw_gap_ms']['max'],.048)

    def test_no_window_and_no_memory_controller(self):
        from acceptance import summarize
        ev=dict(rx=[],gui=[],draw=[])
        x=summarize(ev,[(10,20,None,0),(60,120,None,1)],0,100)
        self.assertEqual(x['cpu_cores'],2)
        self.assertEqual(x['ros_drops_between_samples'],1)
        self.assertNotIn('peak_anon_MiB',x)
        self.assertIsNone(x['dq_to_paint_ms'])

if __name__=="__main__":
    unittest.main(verbosity=2)
