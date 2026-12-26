"""Independent full-grid oracle, boundary, mirror and finite/limit tests. No simulation."""
from pathlib import Path
import sys,json,unittest,math
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import numpy as np
from trajectory import PositionTrajectory,JOINT_NAMES
class Contract(unittest.TestCase):
    stats={}
    @classmethod
    def setUpClass(cls):cls.lib=PositionTrajectory()
    def test_01_full_authoritative_oracle(self):
        path=ROOT/'samples/reference_100Hz_rad.csv';header=path.open(encoding='utf8').readline().strip().split(',')
        self.assertEqual(header,['time_s']+[j+'_rad' for j in JOINT_NAMES]);data=np.loadtxt(path,delimiter=',',skiprows=1)
        self.assertEqual(data.shape,(6701,17));actual=np.array([self.lib.reference(t) for t in data[:,0]])
        error=float(abs(actual-data[:,1:]).max());self.assertLessEqual(error,1e-12)
        self.assertTrue(np.allclose(data[:,0],np.arange(6701)/100.,atol=1e-14,rtol=0));self.stats.update(oracle_samples=6701,oracle_axis_values=107216,max_error_rad=error)
    def test_02_finite_and_limits_full_1ms_math_grid(self):
        q=np.array([self.lib.reference(k/1000.) for k in range(67001)])
        self.assertTrue(np.all(np.isfinite(q)));self.assertTrue(np.all(q>=self.lib._impl.minimum));self.assertTrue(np.all(q<=self.lib._impl.maximum));self.assertLess(float(abs(q[:,2::4]+.9*q[:,0::4]).max()),1e-12)
        self.stats['finite_limit_grid_samples']=len(q)
    def test_03_C2_and_HOME(self):
        result=self.lib._impl.preflight();self.assertTrue(result['passed']);self.stats['C2_numeric_residual']=result['numeric_C2_residual']
        for t in (0,1,2.99,3):self.assertTrue(np.array_equal(self.lib.reference(t),np.zeros(16)))
        self.assertLess(float(abs(self.lib.reference(3+1e-5)).max()),1e-9)
    def test_04_mirrors_and_support_timing(self):
        side=np.array([1,-1,1,-1])
        for t in np.linspace(3,67,321):
            q=self.lib.reference(t).reshape(4,4);self.assertTrue(np.allclose(q[0],-q[3],atol=1e-12));self.assertTrue(np.allclose(q[1],-q[2],atol=1e-12))
        for h in range(16):
            t=3+4*h+.7;phase=self.lib.phase(t);delta=(self.lib.reference(t)-self.lib._impl.uncompensated(t))[1::4]
            s=phase['support'];self.assertTrue(np.allclose(delta[s],math.radians(-2)*side[s],atol=1e-12))
            self.assertEqual(phase['swing'],[0,3] if h%2==0 else [1,2])
            self.assertEqual(self.lib.phase(3+4*h+.25)['stage'],'PRELOAD');self.assertEqual(self.lib.phase(3+4*h+.5)['stage'],'LIFT_SWING_LOWER')
    def test_05_startup_and_steady_boundary(self):
        self.assertFalse(np.allclose(self.lib.reference_at_phase(0,startup=True),self.lib.reference_at_phase(8,startup=True)))
        for t in (11,19,27,67):self.assertTrue(np.allclose(self.lib.reference(t),self.lib.reference(11),atol=1e-12))
        for t in np.linspace(11,19,101):self.assertTrue(np.allclose(self.lib.reference(t),self.lib.reference(t+8),atol=1e-12))
        data=np.array([q for _,q in self.lib.samples_100hz()]);jump=float(abs(np.diff(data,axis=0)).max());bound=max(self.lib._impl.preflight()['reference_vmax_deg_s'])*math.pi/180*.0101
        self.assertLess(jump,bound);self.stats['max_100hz_step_rad']=jump
        self.assertEqual(len(list(self.lib.samples_100hz(1))),1101);self.assertEqual(len(list(self.lib.samples_100hz(1,include_endpoint=False))),1100)
    def test_06_interface_and_import_isolation(self):
        p=self.lib.parameters();self.assertEqual(p['period_s'],8);self.assertFalse(p['hardware_execution_permitted']);p['period_s']=0;self.assertEqual(self.lib.parameters()['period_s'],8)
        self.assertEqual(self.lib.reference(4).shape,(16,))
        for t in (-1,float('nan'),float('inf')):
            with self.assertRaises(ValueError):self.lib.reference(t)
        for t in (-1,8.1,float('nan')):
            with self.assertRaises(ValueError):self.lib.reference_at_phase(t)
        self.assertFalse(any(x in sys.modules for x in ('mujoco','glfw','mujoco_backend','antifold_frozen_v1','core')))
        for name,module in list(sys.modules.items()):
            if name=='trajectory' or name.startswith('trajectory.'):self.assertTrue(Path(module.__file__).resolve().is_relative_to(ROOT))
if __name__=='__main__':
    r=unittest.TextTestRunner(stream=sys.stderr,verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Contract))
    print(json.dumps(dict(passed=r.wasSuccessful(),tests_run=r.testsRun,numpy_version=np.__version__,**Contract.stats)));sys.exit(0 if r.wasSuccessful() else 1)
