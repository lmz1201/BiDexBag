import unittest,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from touch import Hand,route,choose,ZERO,Feed,next_tick

class Tests(unittest.TestCase):
    def test_all_motors(self):
        for j in range(16):
            h=Hand()
            e=[0.]*16
            e[j]=-402.
            ma=h.update(1,1.01,[0]*16,[0]*16,e)
            self.assertAlmostEqual(ma[j],-300)
            self.assertEqual([i for i,v in enumerate(h.level) if v>0],[(j//4+1)%4])
            self.assertLessEqual(max(h.level),.5)
    def test_timeout(self):
        h=Hand()
        h.update(1,1.01,*[[300]*16,[0]*16,[300]*16])
        self.assertGreater(max(h.output(1.1,1.09)),0)
        self.assertEqual(h.output(1.3,1.29),ZERO)
        self.assertEqual(h.output(1.1,.8),ZERO)
    def test_invalid(self):
        for v,t in [([0]*15,1),([float('nan')]*16,1),([1]*16,1.3)]:
            with self.assertRaises(ValueError): Hand().update(1,t,[0]*16,[0]*16,v)
    def test_motion(self):
        def peak(vel,e):
            h=Hand()
            h.update(1,1,[0]*16,[vel]*16,[e]*16)
            return max(h.level)
        self.assertEqual(peak(0,50),0)
        self.assertEqual(peak(3,200),peak(0,200))
    def test_step(self):
        h=Hand(divisor=1)
        for i,(ma,want) in enumerate([(65,0),(157.5,.25),(300,.5),(0,0)]):
            t=1+i*.01
            h.update(t,t,[0]*16,[2]*16,[-ma]*16)
            self.assertEqual(h.level,[want]*4+[0.])
    def test_rate(self):
        self.assertAlmostEqual(next_tick(1.,1.0006,.01),1.01)
        self.assertAlmostEqual(next_tick(1.,1.09,.01),1.10)
    def test_route(self):
        a={0:('left',1),1:('right',1)}
        self.assertEqual(route('right',a,1.1),1)
        self.assertIsNone(route('left',a,1.3))
        a[0]=a[1]
        self.assertIsNone(route('right',a,1.1))
    def test_service(self):
        types=['leap_hand/srv/LeapPosVelEff']
        g=[('/left/leap_pos_vel',types),('/right/leap_pos_vel_eff',types)]
        self.assertIsNone(choose(g,'left'))
        self.assertEqual(choose(g,'right'),g[1][0])
        self.assertIsNone(choose(g+g,'right'))
if __name__=='__main__': unittest.main()
