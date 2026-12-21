"""Execute selected methods from the verified AC6 flight BIN under Cortex-M3 emulation.

No recompilation, hardware startup, peripheral mapping or timing-cycle claim.
Optional dependencies: research/arm-requirements.txt. ARM symbols/layout come
from the same ELF whose hash is bound by the flight build manifest.
"""
from __future__ import annotations
import argparse
from collections import Counter
import hashlib
import io
import json
import math
from pathlib import Path
import struct
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
FLIGHT=ROOT/'work'/'自主飞行程序'
SYMBOLS={
 'reset':'_ZN2g911DelayedAxis5resetEjff',
 'predict':'_ZN2g911DelayedAxis7predictEjf',
 'prepare_flow':'_ZN2g911DelayedAxis14prepareAverageEffjtfRNS0_8PreparedE',
 'commit_flow':'_ZN2g911DelayedAxis6commitERKNS0_8PreparedE',
 'prepare_position':'_ZN2g911DelayedAxis15preparePositionEffjfRNS0_8PreparedE',
 'commit_position':'_ZN2g911DelayedAxis14commitPositionERKNS0_8PreparedEff',
}
FLASH=0x08000000;RAM=0x20000000;OBJECT=RAM+0x3000;PREPARED=RAM+0x3400
STACK=RAM+0x4400;TOP=RAM+0x5000;RETURN=FLASH+0xfff0
# Internal LTO methods are NOT a stable public AAPCS interface. This exact image
# was inspected with fromelf and DWARF: preparePosition has gate=5 specialized
# out, so its result reference occupies the first stack word. Reset also has
# position=velocity=0 specialized out. Rebind explicitly
# after rebuilding, rather than guessing an ABI from the unchanged mangled name.
BOUND_BINARY='4b2fe63a56aceede37ee6bc42d8f6feedf2688b30a7614726d466fbb5b2c1329'
# AC6 fromelf: fuse takes Optical in r0, loads the worker directly (r8 or r9).
# Pin both addresses and check the embedded filter layout against DWARF.
WORKER_BINARIES={
    # Three queued/active frames now include the gravity vector and range offset.
    '6c8cbb578de1ad5bde19c75799dc60922153d513dfcd382dec010b542ba94846':(0x20000fb0,0x08007c01,3704,924),
    '5c18b4bc7512a35c598b2a7d0229c6d1e19a20d6d1dbe0b751770bef0a119931':(0x20000f90,0x080078c5),
    'd2f033994785646d927e668cd1a38c3946d79b7d1c8668e182ca678ff91d8c09':(0x20000f14,0x0800862d),
    'be58ff63cc0288c43c0498996caa4d7e76531596c19c0215f1dd7449452fa98d':(0x20000f14,0x0800860d),
    '84bb0cec15790dec6ecfa29bd0047cd4294116dc5afa477877b308cfd5156fd4':(0x20000f0c,0x08008569),
    'fe1b4339bc9471355f0ea1e62e20585eac81e1bfd45d2f1ef55fed7a551f13d5':(0x20000f0c,0x08008371),
    '9429db2cba9b37f4e284236f9a54e107ebe68230d99b35a8f3fcda562cb33fb9':(0x20000e94,0x0800831d),
    '712bbc30791f6d3c31c5c690e5510d7a16a278d03280bbc4ad1ea8ff3187fb24':(0x20000e8c,0x08008359),
    'e8502b3e38f260de9cf99e052f0eeb06eac9aa4ab0c78643590439aa98ad36d8':(0x20000e8c,0x0800819d),
    'c9838026d07d388ca233f08b477b574f25e662acf4feab44cf323ed14a25edc9':(0x20000ec8,0x080081c5),
    '5616c33b735f336c5daa561dcd27b8ebb4742d8686ed76727a8f1d3f018bfedc':(0x20000ebc,0x08008175),
    '7a5619d128ff0726c568f5b25c2d17492582da8f1e2375a8f7d2efd1e1f292ef':(0x20000ebc,0x08008175),
    '0b7fcf6ea7fc83fd32d212cc24b8987c45cbef1b65981a31051d692cbe74c8a3':(0x20000e40,0x08007f39),
    '1922b4c734064a19ad96e7a9c7e68a5437b3d1875372c602a10af72336482ae9':(0x20000f1c,0x08007dbd),
    'f05814652218bc064273403cd0e5b6b33f615f2eaab64aeb42ec8f1eee55ae20':(0x20000f5c,0x080080dd)}
HORIZONTAL_BINARIES={BOUND_BINARY:'scalar',**dict.fromkeys(WORKER_BINARIES,'factored'),
    '650fcf53579b9311980f4a6d02470653c586a05351144a7246e833617d633fe4':'shared',
    '3c155465aaf656a3efcdf387f5109fee6dfb4a35fa368b0592d1e2f25863199f':'shared',
    '62211ff4548b8cffe50ea8632c0603bd11f44630ade20a1cea1c97f8b7e0de66':'factored',
    # Phase30 fromelf: 0x08008bb4 loads global 0x20001168 into r8;
    # r0 -> r11 is Optical. processOne passes only that reference in r0.
    'af9aa1f23de876de3ec84d5145e092c82ec5012703c28cc8c9b6aaa7bbb41757':'factored',
    # Phase31: entry 0x08008654 retains r0=Optical and global 0x20001168;
    # inspected fromelf prologue and independently checked DWARF/replay.
    'd2e7ed181f5a6f8e5eda7a225bba3bbff8ec558e8436039a4e1a31756a12ba3c':'factored'}
OPTICAL=RAM+0x3b00

def sha(data):return hashlib.sha256(data).hexdigest()
def word(v):return struct.unpack('<I',struct.pack('<f',v))[0]

def verified_image(build,source_root=FLIGHT):
    build=Path(build);manifest=json.loads((build/'manifest.json').read_text(encoding='utf-8'))
    source_root=Path(source_root)
    if manifest['build_mode']!='flight':raise ValueError('Requires normal flight image, not a resource probe')
    for group in ('sources_sha256','headers_sha256'):
        for name,digest in manifest[group].items():
            if sha((source_root/name).read_bytes())!=digest:raise ValueError('Stale firmware input: '+name)
    for path,key in ((source_root/'Project.uvprojx','project_sha256'),(ROOT/'firmware/stm32f103c8.sct','scatter_sha256'),
                     (build/'drone.bin','binary_sha256'),(build/'drone.axf','image_sha256')):
        if sha(path.read_bytes())!=manifest[key]:raise ValueError('Manifest mismatch: '+str(path))
    binary=(build/'drone.bin').read_bytes()
    if not 236<=len(binary)<=0xf800:raise ValueError('Flight image crosses reserved parameters')
    return manifest,binary,(build/'drone.axf').read_bytes()

class ArmCore:
    def __init__(self,build=ROOT/'build/firmware-lto',*,instruction_hook=True,profile='axis',source_root=FLIGHT):
        from elftools.elf.elffile import ELFFile
        import unicorn as uc
        from unicorn import arm_const as arm
        self.manifest,binary,elf_bytes=verified_image(build,source_root)
        self.profile=profile
        if profile=='axis':bound=sha(binary)==BOUND_BINARY;required=SYMBOLS
        elif profile=='horizontal':
            bound=sha(binary) in HORIZONTAL_BINARIES
            # Inspected LTO images specialize `this` to the global object;
            # R0 holds only the Optical reference. Never relocate this object.
            required={'fuse':'_ZN2g917DelayedHorizontal4fuseERKNS0_7OpticalE'}
        else:raise ValueError('Unknown execution profile')
        if not bound:raise ValueError('Unbound LTO method ABI; inspect the new image before use')
        self.image_bytes=len(binary);self.ucmod=uc;self.arm=arm
        elf=ELFFile(io.BytesIO(elf_bytes))
        if elf.elfclass!=32 or not elf.little_endian or elf['e_machine']!='EM_ARM' or elf['e_flags']&0x400:
            raise ValueError('Expected little-endian ARM32 soft-float ELF')
        symbols={s.name:(int(s['st_value']),int(s['st_size'])) for s in elf.get_section_by_name('.symtab').iter_symbols() if s['st_info']['type']=='STT_FUNC'}
        self.object_address=OBJECT
        embedded=profile=='horizontal' and WORKER_BINARIES.get(sha(binary))
        if profile=='horizontal' and not embedded:
            objects=[s for s in elf.get_section_by_name('.symtab').iter_symbols()
                     if s['st_info']['type']=='STT_OBJECT' and s['st_value']==RAM+0x1168 and s['st_size']==2768]
            if len(objects)!=1:raise ValueError('Missing exact LTO global horizontal object')
            self.object_address=objects[0]['st_value']
        self.functions={}
        for name,symbol in required.items():
            address,size=symbols[symbol]
            if not address&1 or not size or not FLASH<address<FLASH+len(binary) or (address&~1)+size>FLASH+len(binary):
                raise ValueError('Missing/unbounded Thumb function: '+symbol)
            self.functions[name]=address
        # Bind layout to DWARF rather than silently assuming host C++ offsets.
        self.layout={}
        for cu in elf.get_dwarf_info().iter_CUs():
            for die in cu.iter_DIEs():
                n=die.attributes.get('DW_AT_name');size=die.attributes.get('DW_AT_byte_size')
                if not n or not size or n.value not in (b'DelayedAxis',b'AxisFilter',b'Prepared',b'DelayedHorizontal',b'Optical',b'NavigationWorker'):continue
                fields={}
                for member in die.iter_children():
                    if member.tag=='DW_TAG_member' and 'DW_AT_data_member_location' in member.attributes:
                        fields[member.attributes['DW_AT_name'].value.decode()]=member.attributes['DW_AT_data_member_location'].value
                name=n.value.decode();entry=dict(bytes=size.value,fields=fields)
                if name in self.layout and self.layout[name]!=entry:raise ValueError('Ambiguous DWARF layout')
                self.layout[name]=entry
        if embedded:
            workers=elf.get_section_by_name('.symtab').get_symbol_by_name('_ZL16navigationWorker') or []
            layout=self.layout.get('NavigationWorker',{})
            worker_size, delayed_offset = embedded[2:] or (3668, 888)
            if (len(workers)!=1 or workers[0]['st_info']['type']!='STT_OBJECT' or
                    workers[0]['st_value']!=embedded[0] or workers[0]['st_size']!=worker_size or
                    layout.get('bytes')!=worker_size or layout['fields'].get('delayed')!=delayed_offset or
                    self.functions['fuse']!=embedded[1]):
                raise ValueError('Unexpected navigation worker binding')
            self.object_address=workers[0]['st_value']+layout['fields']['delayed']
        if self.layout['AxisFilter']!=dict(bytes=52,fields=dict(position=0,velocity=4,bias=8,P=12,rejected=48)):
            raise ValueError('Unsupported AxisFilter layout')
        if self.layout['Prepared']!=dict(bytes=108,fields=dict(anchor=0,current=52,end=104)):
            raise ValueError('Unsupported transaction layout')
        if self.layout['DelayedAxis']['bytes']>PREPARED-OBJECT or self.layout['DelayedAxis']['fields']['current']!=0:
            raise ValueError('Object exceeds emulation arena')
        self.cpu=uc.Uc(uc.UC_ARCH_ARM,uc.UC_MODE_THUMB|uc.UC_MODE_MCLASS)
        self.cpu.ctl_set_cpu_model(arm.UC_CPU_ARM_CORTEX_M3)
        self.cpu.mem_map(FLASH,0x10000);self.cpu.mem_write(FLASH,binary)
        self.cpu.mem_protect(FLASH,0x10000,uc.UC_PROT_READ|uc.UC_PROT_EXEC)
        # Leave globals/peripherals unmapped. Page granularity cannot protect
        # every byte inside these two pages; guard bytes detect stray writes.
        self.cpu.mem_map(OBJECT,0x2000,uc.UC_PROT_READ|uc.UC_PROT_WRITE)
        self.cpu.mem_write(OBJECT,b'\xa5'*0x2000)
        if profile=='horizontal':
            self.cpu.mem_map(RAM+0x1000,0x1000,uc.UC_PROT_READ|uc.UC_PROT_WRITE)
            self.cpu.mem_write(RAM+0x1000,b'\xa5'*0x1000)
        self.cpu.reg_write(arm.UC_ARM_REG_XPSR,0x01000000)
        self.soft_entries={}
        for name,(address,size) in symbols.items():
            if name.startswith('__aeabi_') and size:self.soft_entries.setdefault(address&~1,[]).append(name)
        self.instruction_hook=instruction_hook
        if instruction_hook:self.cpu.hook_add(uc.UC_HOOK_CODE,self._instruction)
        # Do not attach successful-access memory hooks: Unicorn 2.1.4 changed
        # execution in this image when read/write instrumentation was enabled.
        # Each measured run is checked against an execution with NO hooks.
        if profile=='axis':
            self.guards=((OBJECT+self.layout['DelayedAxis']['bytes'],PREPARED),
                         (PREPARED+self.layout['Prepared']['bytes'],STACK))
        else:
            if self.layout['DelayedHorizontal']['bytes']!=2768 or self.layout['Optical']!=dict(bytes=32,fields=dict(vx=0,vy=4,variance=8,bound=12,gate=16,end=20,read=24,width=28)):
                raise ValueError('Unsupported horizontal/optical layout')
            self.guards=((RAM+0x1000,self.object_address),(self.object_address+2768,RAM+0x2000),
                         (OBJECT,OPTICAL),(OPTICAL+32,STACK))
        self.stats={};self.failure=None

    def _instruction(self,cpu,address,size,data):
        self.stats['instruction_hooks']+=1
        sp=cpu.reg_read(self.arm.UC_ARM_REG_SP);self.stats['minimum_sp']=min(self.stats['minimum_sp'],sp)
        if not FLASH<=address<FLASH+self.image_bytes or not STACK<=sp<=TOP:
            self.failure='Execution escaped image or reserved stack';cpu.emu_stop();return
        for name in self.soft_entries.get(address,()):self.stats['abi_helper_entries'][name]+=1

    def call(self,name,args,*,limit=1000000):
        if name not in self.functions or not 1<=limit<=10000000:raise ValueError('Invalid function or instruction limit')
        if name=='reset' and self.profile=='axis':
            if len(args)!=4 or args[2:]!=[0,0]:raise ValueError('Production LTO reset requires zero position and velocity')
            args=args[:2]
        a=self.arm;u=self.cpu;extra=args[4:];sp=TOP-((len(extra)*4+7)//8)*8
        u.mem_write(STACK,bytes([0xa5])*(TOP-STACK))
        if extra:u.mem_write(sp,struct.pack('<'+'I'*len(extra),*extra))
        u.reg_write(a.UC_ARM_REG_SP,sp);u.reg_write(a.UC_ARM_REG_LR,RETURN|1)
        # Fresh function entry, never resume an interrupted Thumb IT block.
        u.reg_write(a.UC_ARM_REG_XPSR,0x01000000)
        for reg,value in zip((a.UC_ARM_REG_R0,a.UC_ARM_REG_R1,a.UC_ARM_REG_R2,a.UC_ARM_REG_R3),list(args[:4])+[0]*4):u.reg_write(reg,value)
        saved=[getattr(a,'UC_ARM_REG_R'+str(i)) for i in range(4,12)]
        for i,reg in enumerate(saved):u.reg_write(reg,0x44440000+i)
        self.stats=dict(instruction_hooks=0,minimum_sp=sp,abi_helper_entries=Counter());self.failure=None
        try:u.emu_start(self.functions[name],RETURN,count=limit,timeout=10000000)
        except self.ucmod.UcError as e:raise RuntimeError('ARM execution fault in '+name+': '+str(e)) from e
        if self.failure:raise RuntimeError(self.failure)
        if u.reg_read(a.UC_ARM_REG_PC)!=RETURN:raise RuntimeError('ARM execution did not return within budget')
        if u.reg_read(a.UC_ARM_REG_SP)!=sp or any(u.reg_read(reg)!=0x44440000+i for i,reg in enumerate(saved)):
            raise RuntimeError('AAPCS callee-saved register/stack violation')
        if any(bytes(u.mem_read(start,end-start))!=b'\xa5'*(end-start) for start,end in self.guards):
            raise RuntimeError('Write crossed object/transaction/stack guard')
        stats=dict(self.stats);stats['stack_bytes_including_arguments']=TOP-stats.pop('minimum_sp')
        if not self.instruction_hook:
            stats['instruction_hooks']=None;stats['stack_bytes_including_arguments']=None
        stats['abi_helper_entries']=dict(stats['abi_helper_entries']);stats['method']=name
        return u.reg_read(a.UC_ARM_REG_R0),stats

    def scalar(self,name,fmt='I'):
        offset=self.layout['DelayedAxis']['fields'][name]
        return struct.unpack('<'+fmt,self.cpu.mem_read(OBJECT+offset,struct.calcsize(fmt)))[0]

    def row(self,ok):
        return [int(ok),self.scalar('valid','B'),self.scalar('currentTime'),self.scalar('accepted'),
                self.scalar('rejectedPredictions'),self.scalar('rejectedObservations'),self.scalar('lastReplaySteps','H'),
                self.scalar('maximumReplaySteps','H'),*struct.unpack('<12f',self.cpu.mem_read(OBJECT,48)),
                self.scalar('acceptedPositions'),self.scalar('rejectedPositions'),self.scalar('pointCount','B'),
                self.scalar('anchorTime'),self.scalar('positionTime')]

    def event(self,line):
        fields=line.split();kind=fields[0];calls=[];stamp=int(fields[1])
        if kind=='P':result,s=self.call('predict',[OBJECT,stamp,word(float(fields[2]))]);calls.append(s)
        elif kind=='E':
            value,variance,gate=map(float,fields[2:])
            if gate!=5:raise ValueError('Production LTO position gate is specialized to 5')
            result,s=self.call('prepare_position',[OBJECT,word(value),word(variance),stamp,PREPARED]);calls.append(s)
            if result:_,s=self.call('commit_position',[OBJECT,PREPARED,word(value),word(variance)]);calls.append(s)
        elif kind=='O':
            width=int(fields[2]);value,variance,gate=map(float,fields[3:]);result,s=self.call('prepare_flow',[OBJECT,word(value),word(variance),stamp,width,word(gate),PREPARED]);calls.append(s)
            if result:_,s=self.call('commit_flow',[OBJECT,PREPARED]);calls.append(s)
        else:raise ValueError('Unknown event')
        return self.row(result),dict(event=line,
                    instruction_hooks=sum(s['instruction_hooks'] for s in calls) if self.instruction_hook else None,
                    stack_bytes_including_arguments=max(s['stack_bytes_including_arguments'] for s in calls) if self.instruction_hook else None,calls=calls)

    def object_bytes(self):
        return bytes(self.cpu.mem_read(OBJECT,self.layout['DelayedAxis']['bytes']))


def fixtures(long=False):
    inputs=[f'P {t} {.15*math.sin(t*.07):.10g}' for t in range(20,801,20)]
    positions=[f'E {t} 0 .01 5' for t in (703,717,729,741,753,767,779,793)]
    yield 'full_history','0 0 0',inputs+positions+['O 797 50 0 .0025 5']
    yield 'long_without_position','0 0 0',inputs+['O 600 50 0 .0025 5']
    epoch=0xfffffff0;stamp=lambda t:(epoch+t)&0xffffffff;commands=[]
    for t in range(8,801,8):
        commands.append(f'P {stamp(t)} {.1+.02*math.cos(t*.003):.10g}')
        if t>=48 and t%40==8:commands.append(f'E {stamp(t-25)} {.05*((t-25)*.001)**2:.10g} .0025 5')
        if t>=80 and (t-56)%24==0 and not 300<=t<600:commands.append(f'O {stamp(t-56)} 24 {.1*(t-68)*.001:.10g} .001 5')
    commands.extend([f'E {stamp(801)} 0 .01 5',f'O {stamp(599)} 8 0 .001 5',f'P {stamp(821)} 0',f'P {stamp(829)} 0'])
    yield 'wrap_dropout_rejection',f'{epoch} 0 0',commands
    yield 'gate_and_fault','0 0 0',[
        *[f'P {t} 0' for t in range(8,161,8)],
        'E 100 0 .0001 5','E 101 2 .0001 5','E 101 0 .0001 5',
        'E 101 0 .0001 5','E 161 0 .0001 5',
        'O 120 24 2 .0001 5','O 120 24 0 .0001 5',
        'O 120 24 0 .0001 5','E 119 0 .0001 5',
        'P 160 0','P 181 0','P 189 0']
    if long:
        stream=[]
        for t in range(8,8001,8):
            stream.append(f'P {t} {-.125*math.sin((t-4)*.0005):.10g}')
            if t>=48 and t%40==8:stream.append(f'E {t-25} {.5*math.sin((t-25)*.0005):.10g} .0025 5')
            if t>=88:stream.append(f'O {t-72} 8 {(.5*math.sin((t-72)*.0005)-.5*math.sin((t-80)*.0005))/.008:.10g} .001 5')
        yield 'eight_seconds','0 0 0',stream


def run_case(build,native,name,initial,commands,out,source_root=FLIGHT):
    payload='external\n'+initial+'\n'+'\n'.join(commands)+'\n'
    reference=subprocess.run([str(native.resolve())],input=payload,text=True,capture_output=True,check=True)
    rows=[[float(v) for v in line.split()] for line in reference.stdout.splitlines()]
    if len(rows)!=len(commands) or any(len(r)!=25 for r in rows):raise ValueError('Invalid native reference')
    core=ArmCore(build,source_root=source_root);unhooked=ArmCore(build,instruction_hook=False,source_root=source_root)
    time,position,velocity=initial.split()
    _,reset=core.call('reset',[OBJECT,int(time),word(float(position)),word(float(velocity))])
    unhooked.call('reset',[OBJECT,int(time),word(float(position)),word(float(velocity))])
    traces=[];actual=[];difference=0
    for index,(line,expected) in enumerate(zip(commands,rows)):
        observed,trace=core.event(line);traces.append(trace);actual.append(observed)
        plain,_=unhooked.event(line)
        if observed!=plain or core.object_bytes()!=unhooked.object_bytes():
            raise ValueError(f'Instruction hook changed ARM execution at {name}:{index}')
        for column,(a,b) in enumerate(zip(observed,expected)):
            if 8<=column<20:
                if not math.isclose(a,b,rel_tol=8e-5,abs_tol=4e-6):raise ValueError(f'ARM/reference numeric mismatch at {name}:{index}:{column}: {a} != {b}')
                difference=max(difference,abs(a-b))
            elif a!=b:raise ValueError(f'ARM/reference discrete mismatch at {name}:{index}:{column}: {a} != {b}')
    (out/(name+'.txt')).write_text(payload,encoding='utf-8')
    (out/(name+'-trace.json')).write_text(json.dumps(dict(reset=reset,events=traces,rows=actual),indent=2),encoding='utf-8')
    peaks={}
    for kind in ('P','E','O'):
        selected=[t for t in traces if t['event'].startswith(kind+' ')]
        if selected:peaks[kind]=max(selected,key=lambda t:t['instruction_hooks'])
    return dict(name=name,events=len(commands),input_sha256=sha(payload.encode()),
                uninstrumented_object_bytes_equal=True,
                maximum_state_covariance_difference=difference,peaks=peaks,
                maximum_isolated_stack_bytes=max(t['stack_bytes_including_arguments'] for t in traces),
                total_instruction_hooks=sum(t['instruction_hooks'] for t in traces),layout=core.layout,
                methods={k:hex(v) for k,v in core.functions.items()})


def main(argv=None):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--build',type=Path,default=ROOT/'build/firmware-lto')
    p.add_argument('--native-build',type=Path,default=ROOT/'build/host-lto')
    p.add_argument('--source-root',type=Path,default=FLIGHT,help='explicit archived source root for historical images')
    p.add_argument('--output',type=Path,default=ROOT/'build/arm-core')
    p.add_argument('--long',action='store_true');a=p.parse_args(argv)
    a.output.mkdir(parents=True,exist_ok=True)
    # A failed new run must not leave a stale successful report at this path.
    (a.output/'report.json').unlink(missing_ok=True)
    manifest,_,_=verified_image(a.build,a.source_root)
    native=a.native_build/('delayed_axis_native.exe' if sys.platform=='win32' else 'delayed_axis_native')
    cases=[]
    for name,initial,commands in fixtures(a.long):
        case=run_case(a.build,native,name,initial,commands,a.output,a.source_root);cases.append(case)
        print(json.dumps(dict(case=name,events=case['events'],maximum_state_covariance_difference=case['maximum_state_covariance_difference'],
             peak_hooks={k:v['instruction_hooks'] for k,v in case['peaks'].items()})),flush=True)
    import unicorn
    report=dict(schema='g9.arm_core_emulation.v1',hardware_tested=False,production_binary=True,emulator='Unicorn '+unicorn.__version__,
        cpu='Cortex-M3',binary_sha256=manifest['binary_sha256'],elf_sha256=manifest['image_sha256'],
        native_sha256=sha(native.read_bytes()),tool_sha256=sha(Path(__file__).read_bytes()),cases=cases,
        instruction_hook_checked_against_no_hooks=True,
        memory_protection='RX image; RW/NX object/stack pages; unmapped global RAM/peripherals; write guards. No successful-access memory hooks.',
        abi='Exact binary binding; LTO reset p/v specialized to zero; preparePosition gate specialized to 5, removed stack argument.',
        limitations=['Selected actual flight-image methods; runtime startup, main scheduling, ISR entry and peripherals are not executed.',
                     'Instruction-hook events are not measured cycles, WCET or a real-time guarantee.',
                     'Isolated call stack plus arguments excludes caller frames and interrupt nesting.',
                     'Synthetic states and selected paths do not enumerate every reachable worst-case path.',
                     'Guard bytes detect writes after return; reads within allocated page padding are not monitored.',
                     'Instruction hooks exclude some condition-failed Thumb instructions; events are not an architectural retirement count.'])
    (a.output/'report.json').write_text(json.dumps(report,indent=2),encoding='utf-8');return 0

if __name__=='__main__':raise SystemExit(main())
