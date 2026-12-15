"""Vectorized interval gyro means for calibration, with firmware boundary rules.
Values are piecewise linear, max gap 8ms; newest tail may hold for at most 2ms.
Returns NaN for uncovered windows. Does not fabricate samples across gaps.
"""
import numpy as np

ALIGNMENT='interval-linear-v1'

def interval_mean(t, values, end, duration, *, available_at=None):
    values=np.asarray(values,dtype=float)
    if values.ndim!=2 or values.shape[1]!=2:raise ValueError('Expected x/y gyro history')
    return linear_window_mean(t,values,end,duration,maximum_gap=.008,maximum_tail=.002,available_at=available_at)


def linear_window_mean(t,values,end,duration,*,maximum_gap,maximum_tail=0.,available_at=None,sample_valid=None):
    """Integrate finite piecewise-linear columns; invalid endpoints break coverage.

    Reference histories may use different gap/tail limits from firmware gyro.
    This helper does not make independent reference data into a control input.
    """
    t=np.asarray(t,dtype=float);v=np.asarray(values,dtype=float)
    end=np.asarray(end,dtype=float);duration=np.broadcast_to(np.asarray(duration,dtype=float),end.shape)
    if t.ndim!=1 or len(t)<2 or v.ndim!=2 or len(v)!=len(t) or v.shape[1]<1 or end.ndim!=1 or not np.isfinite(t).all() or not np.isfinite(v).all():
        raise ValueError('Expected finite timestamped vector history and one-dimensional windows')
    if not np.isfinite(maximum_gap) or maximum_gap<=0 or not np.isfinite(maximum_tail) or maximum_tail<0:
        raise ValueError('Invalid history gap/tail limits')
    good=np.ones(len(t),dtype=bool) if sample_valid is None else np.asarray(sample_valid,dtype=bool)
    if good.shape!=t.shape:raise ValueError('History validity mask shape mismatch')
    steps=np.diff(t)
    if np.any(steps<=0):raise ValueError('Gyro timestamps must increase')
    # Freeze each query at its observation time, even if the offline file has
    # future IMU rows. With no cutoff this retains the original batch interface.
    cutoff=np.full(end.shape,t[-1]) if available_at is None else np.broadcast_to(np.asarray(available_at,dtype=float),end.shape)
    latest=np.searchsorted(t,cutoff+1e-9,side='right')-1
    limit=t[np.clip(latest,0,len(t)-1)]
    start=end-duration
    area=np.vstack([np.zeros(v.shape[1]),np.cumsum((v[:-1]+v[1:])*.5*steps[:,None],axis=0)])
    def integral(at,last):
        boundary=t[last];clipped=np.minimum(at,boundary)
        index=np.clip(np.searchsorted(t,clipped,side='right')-1,0,len(t)-2)
        offset=clipped-t[index]
        result=area[index]+v[index]*offset[:,None]+.5*(v[index+1]-v[index])*(offset**2/steps[index])[:,None]
        tail=at>boundary
        result[tail]=area[last[tail]]+v[last[tail]]*(at[tail]-boundary[tail])[:,None]
        return result
    valid=np.isfinite(end)&np.isfinite(duration)&np.isfinite(cutoff)&(latest>=1)&(duration>=.002-1e-9)&(duration<=.05+1e-9)&(start>=t[0]-1e-9)&(end<=limit+maximum_tail+1e-9)
    bad=np.r_[0,np.cumsum((steps>maximum_gap+1e-9)|~good[:-1]|~good[1:])]
    left=np.clip(np.searchsorted(t,start+1e-9,side='right')-1,0,len(t)-1)
    right=np.clip(np.searchsorted(t,np.minimum(end,limit)-1e-9,side='left'),0,len(t)-1)
    valid&=(bad[right]-bad[left])==0
    valid&=good[np.clip(latest,0,len(t)-1)]|(end<=limit)
    result=np.full((len(end),v.shape[1]),np.nan)
    result[valid]=(integral(end[valid],latest[valid])-integral(start[valid],latest[valid]))/duration[valid,None]
    return result
