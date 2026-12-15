/* Feed the paired transaction and two independent scalar prepares the same
 * state. This fixture code is host-only; the ARM runner executes production BIN. */
#include "DelayedHorizontal.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <new>
namespace g9 {
struct DelayedPairAccess {
    static void check(bool value){if(!value){std::fprintf(stderr,"paired scalar-reference mismatch\n");std::exit(1);}}
    static unsigned offset(const DelayedHorizontal& h,const void* field){return unsigned(static_cast<const char*>(field)-reinterpret_cast<const char*>(&h));}
    static bool independent(DelayedHorizontal& h,const DelayedHorizontal::Optical& o){
        h.meas_vel=Vec3(o.vx,o.vy,0);h.model_lim=o.bound;h.meas_var=o.variance;
        DelayedAxis::Prepared a,b;
        bool goodX=h.x.prep_avg(o.vx,o.variance,o.end,o.width,o.gate,a);
        bool goodY=h.y.prep_avg(o.vy,o.variance,o.end,o.width,o.gate,b);
        if(!goodX||!goodY){++h.rej_innov;return false;}
        h.x.commit(a);h.y.commit(b);++h.accepted;h.fused=true;h.fuse_read=o.read;h.fuse_end=o.end;return true;
    }
    static void bytes(const std::filesystem::path& path,const void* value,unsigned size){
        std::ofstream file(path,std::ios::binary);file.write(static_cast<const char*>(value),size);check(bool(file));
    }
    static void readBytes(const std::filesystem::path& path,void* value,unsigned size){
        std::ifstream file(path,std::ios::binary);file.read(static_cast<char*>(value),size);check(bool(file));
        char extra;check(!file.get(extra));
    }
    static int run(const char* directory,const char* seedDirectory=0){
        const char* names[]={"full_history","long_without_position","right_gate","left_gate","both_gate","stale","short_window","wrap","varying_inputs"};
        std::ofstream metadata;
        if(directory){std::filesystem::create_directories(directory);metadata.open(std::filesystem::path(directory)/"fixtures.json");metadata<<"{\"cases\":[";}
        for(unsigned scenario=0;scenario<9;++scenario){
            alignas(DelayedHorizontal) unsigned char arena[sizeof(DelayedHorizontal)];std::memset(arena,0,sizeof(arena));
            DelayedHorizontal& h=*new(arena) DelayedHorizontal;
            uint32_t epoch=scenario==7?0xfffffff0UL:0;h.reset(epoch);
            FlowConfig config;config.rad_count=.001f;check(h.configure(config,0,10));
            for(unsigned t=20;t<=800;t+=20){
                float ax=.15f*sinf(float(t)*.07f),ay=-.12f*cosf(float(t)*.043f);
                if(scenario==8){ax=(t%60==0?3.0f:-1.3f);ay=(t%100==0?-2.0f:.7f);}
                check(h.predict(epoch+t,ax,ay,.5f,.2f,1,epoch+t,true));
            }
            if(scenario!=1){
                const unsigned times[]={703,717,729,741,753,767,779,793};
                for(unsigned i=0;i<8;++i)check(h.external(.001f*sinf(float(i)),.003f*cosf(float(i)*.4f),.01f,epoch+times[i]));
            }
            DelayedHorizontal::Optical o={0,0,.0025f,0,5,epoch+797,epoch+800,50};
            if(scenario==1)o.end=epoch+600;
            if(scenario==2||scenario==4)o.vy=2;
            if(scenario==3||scenario==4)o.vx=2;
            if(scenario==5)o.end=epoch+200;
            if(scenario==6)o.width=1;
            if(scenario==8){o.vx=-.1f;o.vy=.2f;o.gate=100;}
            if(seedDirectory){
                // The exact same bounded historical state is executed by old
                // and new machine code. Host and target layouts are checked.
                std::filesystem::path seed=std::filesystem::path(seedDirectory)/names[scenario];
                readBytes(seed.string()+"-before.bin",&h,sizeof(h));readBytes(seed.string()+"-optical.bin",&o,sizeof(o));
            }
            DelayedHorizontal scalar=h,shared=h;
            bool reference=independent(scalar,o),paired=shared.fuse(o);check(reference==paired);
            unsigned xoff=offset(h,&h.x),yoff=offset(h,&h.y),steps=unsigned(reinterpret_cast<const char*>(&h.x.lastReplaySteps)-reinterpret_cast<const char*>(&h.x));
            const unsigned char* a=reinterpret_cast<const unsigned char*>(&scalar);
            const unsigned char* b=reinterpret_cast<const unsigned char*>(&shared);
            for(unsigned i=0;i<sizeof(h);++i){
                // Shared work can stop before an otherwise-successful axis's
                // unused forecast. These two work counters intentionally differ.
                if((i>=xoff+steps&&i<xoff+steps+4)||(i>=yoff+steps&&i<yoff+steps+4))continue;
                check(a[i]==b[i]);
            }
            check(std::memcmp(shared.x.current.P,shared.y.current.P,sizeof(shared.x.current.P))==0);
            if(directory){
                std::filesystem::path base=std::filesystem::path(directory)/names[scenario];
                bytes(base.string()+"-before.bin",&h,sizeof(h));bytes(base.string()+(seedDirectory?"-factored.bin":"-shared.bin"),&shared,sizeof(h));
                bytes(base.string()+"-scalar.bin",&scalar,sizeof(h));bytes(base.string()+"-optical.bin",&o,sizeof(o));
                if(scenario)metadata<<',';
                metadata<<"{\"name\":\""<<names[scenario]<<"\",\"accepted\":"<<(paired?1:0)<<",\"bytes\":"<<sizeof(h)
                    <<",\"x\":"<<xoff<<",\"y\":"<<yoff<<",\"steps\":"<<steps<<",\"optical_bytes\":"<<sizeof(o)<<"}";
            }
            h.~DelayedHorizontal();
        }
        if(directory){metadata<<"]}";check(bool(metadata));}
        std::puts("PASS 9 shared/independent scalar transactions, including asymmetric gates; instance 2768 bytes");return 0;
    }
};
}
int main(int argc,char** argv){
    if(argc==2&&std::strcmp(argv[1],"--self-test")==0)return g9::DelayedPairAccess::run(0);
    if(argc==2)return g9::DelayedPairAccess::run(argv[1]);
    if(argc==3)return g9::DelayedPairAccess::run(argv[1],argv[2]);
    std::fprintf(stderr,"usage: paired_fusion_native --self-test | OUTPUT_DIRECTORY [SEED_DIRECTORY]\n");return 2;
}
