import unittest
import numpy as np
from research.delayed_horizontal import native,scenario


class DelayedHorizontalTests(unittest.TestCase):
    def test_history_integrals_against_independent_quadrature(self):
        rng=np.random.default_rng(18);commands=[];expected=[]
        time=np.arange(0,4001,8);height=.6+.12*np.sin(time*.003);yaw=3.1+.5*np.sin(time*.004)
        coefficients=np.c_[np.cos(yaw)/height,np.sin(yaw)/height]
        nodes,weights=np.polynomial.legendre.leggauss(5)
        for i,t in enumerate(time):
            commands.append(f'S {t} {height[i]:.10g} {yaw[i]:.10g} 1 0 1')
            if t<320:continue
            for _ in range(3):
                width=int(rng.integers(2,51));delay=int(rng.integers(0,201));end=t-delay;start=end-width
                boundaries=np.r_[start,time[(time>start)&(time<end)],end];integral=np.zeros(2);energy=0
                for left,right in zip(boundaries[:-1],boundaries[1:]):
                    x=(left+right)*.5+nodes*(right-left)*.5
                    value=np.c_[np.interp(x,time,coefficients[:,0]),np.interp(x,time,coefficients[:,1])]
                    integral+=np.sum(value*weights[:,None],axis=0)*(right-left)*.5
                    energy+=np.sum(np.sum(value**2,axis=1)*weights)*(right-left)*.5
                mean=integral/width;norm=mean@mean
                expected.append([*mean,1/np.sqrt(norm),max(0,(energy/width-norm)/norm),0])
                commands.append(f'Q {t} {width} {delay}')
        rows,report=native('geometry',commands);self.assertTrue(rows[:,0].all());self.assertEqual(report['geometry_bytes'],644)
        np.testing.assert_allclose(rows[:,1:],expected,rtol=2e-5,atol=1.5e-6)

    def test_conditional_geometry_velocity_covariance_bound(self):
        # Integrate the piecewise-linear coefficient law against a linearly
        # changing world velocity. Gauss quadrature is independent of C++ energy formulas.
        rng=np.random.default_rng(103);nodes,weights=np.polynomial.legendre.leggauss(5)
        for _ in range(30):
            time=np.arange(0,57,8);h=.5+.03*np.sin(time*.001*20+rng.uniform(-3,3));yaw=3+.05*np.cos(time*.001*30)
            commands=[f'S {t} {hh:.10g} {yy:.10g} 1 0 1' for t,hh,yy in zip(time,h,yaw)]+['Q 56 50 0']
            rows,_=native('geometry',commands);self.assertEqual(rows[0,0],1);x,y,eff,variation,_=rows[0,1:]
            acceleration=rng.normal(size=2);acceleration*=2/np.linalg.norm(acceleration)
            origin=rng.normal(size=2)*.2;integral=np.zeros(2);vmean=np.zeros(2)
            coeff=np.c_[np.cos(yaw)/h,np.sin(yaw)/h];boundaries=np.r_[6,time[(time>6)&(time<56)],56]
            for left,right in zip(boundaries[:-1],boundaries[1:]):
                q=(left+right)*.5+nodes*(right-left)*.5;v=origin+(q[:,None]-31)*.001*acceleration
                c=np.c_[np.interp(q,time,coeff[:,0]),np.interp(q,time,coeff[:,1])]
                z=np.c_[c[:,0]*v[:,0]+c[:,1]*v[:,1],-c[:,1]*v[:,0]+c[:,0]*v[:,1]]
                integral+=np.sum(z*weights[:,None],axis=0)*(right-left)*.5/50
                vmean+=np.sum(v*weights[:,None],axis=0)*(right-left)*.5/50
            estimate=np.array([[x,-y],[y,x]])@integral*(eff**2)
            bound=2*.05*np.sqrt(variation/12)
            self.assertLessEqual(np.linalg.norm(estimate-vmean),bound+2e-6)

    def test_causal_history_cutoff_and_coverage_barriers(self):
        # Future samples, even invalid ones, must not alter a query's answer.
        samples=[f'S {t} .5 {t*.001} 1 0 1' for t in range(0,161,8)]
        queries=[f'Q {t} {width} {delay}' for t in range(32,81) for width,delay in ((2,0),(8,0),(17,9))]
        expected=[]
        for query in queries:
            cutoff=int(query.split()[1]);prefix=samples[:cutoff//8+1]
            row,_=native('geometry',prefix+[query]);expected.append(row[0])
        rows,_=native('geometry',samples+['S 168 .5 0 .2 0 1']+queries)
        np.testing.assert_array_equal(rows,expected)
        barriers=['S 0 .5 0 1 0 1','S 8 .5 0 1 101 1','S 16 .5 0 1 0 1',
                  'S 24 .5 0 1 0 1','Q 16 8 0','Q 24 8 0']
        rows,_=native('geometry',barriers);np.testing.assert_array_equal(rows[:,0],[0,1])

    def test_raw_optical_pipeline_with_separate_gyro_alignment(self):
        for delay,gyro,width in ((0,24,8),(72,24,32),(160,48,50)):
            report,trace=scenario(delay,gyro,width,seconds=8)
            candidate=report['metrics']['candidate'];point=report['metrics']['current_geometry_lpf_point']
            self.assertEqual(report['counters']['gyro_rejected'],0)
            self.assertEqual(report['counters']['geometry_rejected'],0)
            self.assertEqual(report['counters']['innovation_rejected'],0)
            self.assertTrue(trace[:,1].all());self.assertLessEqual(report['counters']['maximum_replay_steps'],42)
            self.assertLess(candidate['velocity_rmse_mps'],.035)
            self.assertLess(candidate['velocity_rmse_mps'],point['velocity_rmse_mps']*.6)
            self.assertLess(candidate['position_rmse_m'],.05)

    def test_low_quality_dropout_and_recovery(self):
        report,trace=scenario(seconds=10,dropout=True)
        bad=(trace[:,0]>=5000)&(trace[:,0]<6200)
        self.assertEqual(report['counters']['optical_rejected'],int(bad.sum()))
        self.assertFalse(trace[bad,1].any());self.assertTrue(trace[~bad,1].all())
        self.assertLess(report['metrics']['candidate']['velocity_rmse_mps'],.05)
        self.assertEqual(report['counters']['innovation_rejected'],0)

    def test_external_position_constrains_optical_scale_drift(self):
        without,_=scenario(travel=True,flow_scale_error=.08)
        with_reference,_=scenario(travel=True,flow_scale_error=.08,external=True)
        self.assertLess(with_reference['metrics']['candidate']['position_rmse_m'],.03)
        self.assertLess(with_reference['metrics']['candidate']['position_rmse_m'],without['metrics']['candidate']['position_rmse_m']/3)
        self.assertEqual(with_reference['native']['external_accepted'],300)
        self.assertEqual(with_reference['native']['external_rejected'],0)
        self.assertEqual(with_reference['counters']['innovation_rejected'],0)


if __name__=='__main__':unittest.main()
