"""Render a joint-delay research report to standalone PNG/SVG (optional Matplotlib)."""
import argparse
import json
from pathlib import Path
import numpy as np


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('report',type=Path);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--label',default='Research fit; measurement provenance is recorded in the report');a=p.parse_args(argv)
    report=json.loads(a.report.read_text(encoding='utf-8-sig'))
    if report.get('schema')!='g9.flow_delay_fit.v1':raise ValueError('Expected joint-delay research report')
    outputs=[a.output.with_suffix(suffix) for suffix in ('.png','.svg')]
    if any(out.resolve()==a.report.resolve() or (out.exists() and out.samefile(a.report)) for out in outputs):raise ValueError('Plot must not overwrite input report')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    x=report['image_grid_ms'];y=report['gyro_grid_ms'];z=np.full((len(y),len(x)),np.nan)
    for row in report['candidates']:
        if row['usable']:z[y.index(row['gyro_alignment_ms']),x.index(row['image_delay_ms'])]=row['training_count_rms']
    fig,axes=plt.subplots(1,2,figsize=(10,4.2),layout='constrained')
    decision='Identified on this grid; independent residual passed' if report['identified'] else 'NOT IDENTIFIED: inspect report reasons'
    fig.suptitle(a.label+'\n'+decision,fontsize=11)
    heat=axes[0].pcolormesh(x,y,z,shading='nearest',cmap='viridis')
    fig.colorbar(heat,ax=axes[0],label='Training RMS (counts)')
    axes[0].set(xlabel='Image/reference delay (ms)',ylabel='Gyro alignment delay (ms)')
    if report['model']:
        m=report['model'];axes[0].plot(m['image_delay_ms'],m['gyro_alignment_ms'],'x',color='white',ms=9,mew=2)
        axes[0].set_title(f"Best grid point: {m['image_delay_ms']} / {m['gyro_alignment_ms']} ms")
    else:axes[0].set_title('No usable fit')
    for name,label in (('image_delay_ms','Image delay'),('gyro_alignment_ms','Gyro alignment')):
        profile=report.get('profiles',{}).get(name,{}).get('scores',[])
        if profile:axes[1].plot([s['delay_ms'] for s in profile],[s['rms_counts'] for s in profile],'.-',label=label)
    axes[1].set(xlabel='Delay (ms)',ylabel='Profile minimum RMS (counts)',title='Training profiles; not confidence intervals')
    axes[1].grid(alpha=.2)
    if axes[1].lines:axes[1].legend(frameon=False)
    fig.text(.5,-.025,'Held-out validation does not select the grid point. Research only; not a firmware patch.',ha='center',fontsize=9)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    for out in outputs:fig.savefig(out,dpi=180,bbox_inches='tight');print(out)
    plt.close(fig);return 0


if __name__=='__main__':raise SystemExit(main())
