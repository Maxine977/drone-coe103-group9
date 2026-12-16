"""Regenerate independent Keil source snapshots, preserving local .uvoptx settings."""
from pathlib import Path
import xml.etree.ElementTree as ET
import copy,shutil
root=Path(__file__).resolve().parents[1]
base=root/'build/keil'
base.mkdir(parents=True,exist_ok=True)
work=root/'work/自主飞行程序'
rc=root/'work/遥控器程序'
project=ET.parse(work/'Project.uvprojx')
targets=project.find('Targets')
t=targets.find('Target')
remote=copy.deepcopy(t)
targets.append(remote)
for target,name in [(t,'Drone'),(remote,'Remote')]:
    for k,v in {'TargetName':name,'OutputDirectory':'.\\Objects\\'+name+'\\','ListingPath':'.\\Listings\\'+name+'\\','OutputName':name,'CreateHexFile':'1','umfTarg':'0','ScatterFile':'.\\stm32f103c8.sct','v6Lang':'3','v6LangP':'1','Optim':'1','wLevel':'1','BrowseInformation':'0'}.items():
        target.find('.//'+k).text=v
    files=target.find('Groups')
    rows=[Path(f.text.replace('\\','/')) for f in files.iter('FilePath')]
    if name=='Remote':
        rows=[f for f in rows if f.parts[0] in ['Start','Library'] or f.name=='PlatformIntrinsics.c']
        rows+=[p.relative_to(rc) for p in rc.glob('*/*') if p.suffix in ['.c','.h']]
        rows+=[Path('User/Pair.h')]
    if name=='Drone':
        rows.extend(x.relative_to(work) for folder in ('User','Hardware','Module','System') for x in (work/folder).rglob('*') if x.suffix in ('.hpp','.h'))
    files.clear()
    bydir={}
    for f in sorted(set(rows)):
        source=(rc if name=='Remote' and f.parts[0] not in ['Start','Library'] and f.name not in ['PlatformIntrinsics.c','Pair.h'] else work)/f
        if not source.is_file():
            raise FileNotFoundError(source)
        dst=base/name/f
        dst.parent.mkdir(exist_ok=True,parents=True)
        shutil.copyfile(source,dst)
        group=str(f.parent)
        if group not in bydir:
            g=ET.SubElement(files,'Group')
            ET.SubElement(g,'GroupName').text=group.replace('\\',' ')
            bydir[group]=ET.SubElement(g,'Files')
        item=ET.SubElement(bydir[group],'File')
        ET.SubElement(item,'FileName').text=f.name
        ET.SubElement(item,'FileType').text={'.s':'2','.c':'1','.cpp':'8'}.get(f.suffix.lower(),'5')
        ET.SubElement(item,'FilePath').text='.\\'+name+'\\'+str(f)
    target.find('.//Cads/VariousControls/IncludePath').text=';'.join('.\\'+name+'\\'+k for k in ('Start','Library','User','System','Hardware','Module','User\\Core'))
    for d in ('Listings','Objects'):(base/d/name).mkdir(exist_ok=True,parents=True)
shutil.copyfile(root/'firmware/stm32f103c8.sct',base/'stm32f103c8.sct')
ET.indent(project)
for target in targets:
    other=copy.deepcopy(project)
    nodes=other.find('Targets')
    nodes.clear()
    nodes.append(copy.deepcopy(target))
    other.write(base/(target.find('TargetName').text+'.uvprojx'),encoding='UTF-8',xml_declaration=True)
