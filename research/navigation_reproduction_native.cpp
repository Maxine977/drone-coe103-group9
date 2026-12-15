#include "factory_navigation.hpp"
#include <cstdio>
#include <cmath>
extern "C" void FactoryNavigationStep(const float in[18],float out[23]);
int main(){
    g9::BaselineNavigation state;float in[18],c[23],cpp[23];unsigned count=0;
    for(;;){
        int first=std::scanf("%f",in);if(first==EOF)break;if(first!=1)return 2;
        for(unsigned i=1;i<18;++i)if(std::scanf("%f",in+i)!=1)return 2;
        for(unsigned i=0;i<18;++i)if(!std::isfinite(in[i]))return 2;
        if((in[0]!=3&&in[0]!=7)||in[1]<0||in[1]>2||in[1]!=int(in[1])||in[2]<0||in[2]>2||in[2]!=int(in[2])||
            std::fabs(in[3])>85||std::fabs(in[4])>85||std::fabs(in[5])>4||std::fabs(in[6])>4||std::fabs(in[7])>4||
            std::fabs(in[8])>2000||std::fabs(in[9])>2000||in[10]<10000||in[10]>150000||(in[11]<0&&in[11]!=-1)||in[11]>4000||
            in[12]<-32768||in[12]>32767||in[13]<-32768||in[13]>32767||in[12]!=int(in[12])||in[13]!=int(in[13])||
            std::fabs(in[14])>100||std::fabs(in[15])>1000||std::fabs(in[16])>1000||in[17]<0||in[17]>3||in[17]!=int(in[17]))return 2;
        FactoryNavigationStep(in,c);state.step(in,cpp);
        for(unsigned i=0;i<23;++i)if(!std::isfinite(c[i])||!std::isfinite(cpp[i]))return 3;
        for(unsigned i=0;i<23;++i)std::printf("%.9g ",c[i]);
        for(unsigned i=0;i<23;++i)std::printf("%.9g%c",cpp[i],i==22?'\n':' ');
        if(++count>200000)return 2;
    }
    return count?0:2;
}
