#include "factory_navigation.hpp"
#include <string.h>
namespace g9 {
static float shift(float *buffer,unsigned n,float input){
    for(unsigned i=0;i<n-1;++i)buffer[i]=buffer[i+1];
    buffer[n-1]=input;return buffer[0]; // Factory shifts first: N entries delay N-1 calls.
}
static float median(float b[3],float input){
    shift(b,3,input);float t[3]={b[0],b[1],b[2]};
    for(unsigned i=0;i<2;++i)for(unsigned j=0;j<2-i;++j)if(t[j]>t[j+1]){float v=t[j];t[j]=t[j+1];t[j+1]=v;}
    return t[1];
}
static void gains(BaselinePid& p,float kp,float ki,float kd,float maximum){
    p.kp=kp;p.ki=ki;p.kd=kd;p.minimum=-maximum;p.maximum=maximum;p.reset();
}
void BaselineNavigation::reset(){
    // This object contains scalar arithmetic states and fixed arrays only.
    memset(this,0,sizeof(*this));baroOffset=-1000;
    gains(vertical,1.5f,2,.1f,100);gains(forward,.2f,.05f,0,10);gains(right,.2f,.05f,0,10);
}
void BaselineNavigation::step(const float in[18],float out[23]){
    const unsigned phase=unsigned(in[0]),mode=unsigned(in[1]);const bool running=in[2]==2;
    if(unsigned(in[17])&1U)baroFlag=1;
    if(unsigned(in[17])&2U)redefineFlag=1;
    vertical.target=in[14];forward.target=in[15];right.target=in[16];
    if(phase==3&&(mode==1||mode==2)){
        float sr=sinf(in[3]*(pi/180.0f)),cr=cosf(in[3]*(pi/180.0f));
        float sp=sinf(in[4]*(pi/180.0f)),cp=cosf(in[4]*(pi/180.0f));
        a[0]=in[5]*cp+in[6]*sr*sp+in[7]*cr*sp;
        a[1]=in[6]*cr-in[7]*sr;
        a[2]=-in[5]*sp+in[6]*cp*sr+in[7]*cp*cr;
        a[0]=a[0]*9.8f*100.0f;a[1]=a[1]*9.8f*100.0f;a[2]=(a[2]-1.0f)*9.8f*100.0f;
        if(mode==1){
            float altitude=44330.0f*(1.0f-powf(in[10]/101325.0f,1.0f/5.255f));
            if(baroFlag){baroOffset=altitude;baroFlag=0;}
            if(baroOffset>-999.0f)baroHeight=(altitude-baroOffset)*100.0f;
            height=baroHeight;
        }else{if(in[11]!=-1)laserHeight=in[11]/10.0f;height=laserHeight;}
        if(redefineFlag){redefineFlag=0;position=height;}
        float error=height-position;if(error>10.0f)error=10.0f;else if(error<-10.0f)error=-10.0f;
        bias+=.01f*error;downAcceleration=a[2]+bias;
        velocity+=downAcceleration*.008f;velocity+=.02f*error;
        position+=velocity*.008f;position+=.04f*error;
        if(running){vertical.actual=velocity;vertical.update(.008f);throttle=int16_t(vertical.out);}
    }
    if(phase==7&&mode==2){
        int16_t dx=int16_t(median(xHistory,in[12])),dy=int16_t(median(yHistory,in[13]));
        float gx=shift(gxHistory,6,in[8]),gy=shift(gyHistory,6,in[9]);
        float ff=-dx-gy*.10f,rf=-dy-(-gx*.10f);
        forwardLpf+=.1f*(ff-forwardLpf);rightLpf+=.1f*(rf-rightLpf);
        float hm=median(heightHistory,laserHeight);heightLpf+=.1f*(hm-heightLpf);
        float fv=forwardLpf*heightLpf,rv=rightLpf*heightLpf;
        float fe=fv-forwardVelocity;forwardBias+=.01f*fe;forwardAcceleration=-a[0]*2.5f+forwardBias;
        forwardVelocity+=forwardAcceleration*.008f;forwardVelocity+=.02f*fe;
        float re=rv-rightVelocity;rightBias+=.01f*re;rightAcceleration=-a[1]*2.5f+rightBias;
        rightVelocity+=rightAcceleration*.008f;rightVelocity+=.02f*re;
        if(running){
            forward.actual=forwardVelocity;forward.update(.008f);pitchTarget=-forward.out;
            right.actual=rightVelocity;right.update(.008f);rollTarget=right.out;
        }
    }
    const float values[23]={height,position,velocity,downAcceleration,bias,forwardVelocity,rightVelocity,
        forwardAcceleration,rightAcceleration,forwardBias,rightBias,laserHeight,baroHeight,vertical.out,
        forward.out,right.out,pitchTarget,rollTarget,float(throttle),a[0],a[1],a[2],baroOffset};
    memcpy(out,values,sizeof(values));
}
}
