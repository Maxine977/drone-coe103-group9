#include "factory_navigation.hpp"
#include <cassert>
#include <cstring>
#include <cstdio>
int main(){
    g9::BaselineNavigation a,b;
    float in[18]={3,2,2,0,0,0,0,1,0,0,101325,477,-3,2,0,50,-40,3};
    float x[23],y[23];
    for(unsigned i=0;i<1000;++i){
        in[0]=i%2?7.0f:3.0f;in[17]=i==0?3.0f:0.0f;
        a.step(in,x);b.step(in,y);assert(!std::memcmp(x,y,sizeof(x)));
    }
    g9::BaselineNavigation saved=a;
    in[0]=7;in[12]=100;b.step(in,y); // changing b must not alter a's filter history
    in[12]=-3;a.step(in,x);saved.step(in,y);assert(!std::memcmp(x,y,sizeof(x)));
    a.reset();g9::BaselineNavigation clean;in[0]=3;in[17]=3;
    for(unsigned i=0;i<200;++i){
        in[0]=i%2?7.0f:3.0f;in[17]=i==0?3.0f:0.0f;
        a.step(in,x);clean.step(in,y);assert(!std::memcmp(x,y,sizeof(x)));
    }
    std::printf("PASS original-navigation port: independent instances, reset; %lu host bytes\n",(unsigned long)sizeof(a));
    return 0;
}
