#include "Vspectrum.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <array>
#include <algorithm>
#include <complex>
#include <vector>
#include <random>
static constexpr int N=2016;
using C=std::complex<double>;
int main(){
 Vspectrum d;
 std::vector<C> input;
 std::mt19937 rng(173);
 int last=0,count=0,frames=0;
 std::array<int,320> y{};
 for(int t=0;t<22000000;t++){
  d.clk_441k=(t%160==0);
  if(t%1120==960){
    int n=input.size();
    C a;
    if(n<2016) a=C(0,0);
    else if(n<4536) a=std::polar(4194304.,-2*M_PI*32*n/N);
    else if(n<7056) a=std::polar(1048576.,2*M_PI*640*n/N);
    else if(n<9576) a=std::polar(8300000.,-2*M_PI*637*n/N);
    else if(n<12096) a=1000000;
    else if(n<14616) a=std::polar(123456.,2*M_PI*157.42*n/N);
    else a=C((int)(rng()%2000000)-1000000,(int)(rng()%2000000)-1000000);
    int i=std::lround(a.real()),q=std::lround(a.imag());
    input.emplace_back(i,q);
    d.in_I=i&0xffffff;d.in_Q=q&0xffffff;
  }
  d.clk_70M=0;d.eval();d.clk_70M=1;d.eval();
  if(d.pixel_we){
    if(d.pixel_x!=count||d.pixel_y>39)return 2;
    y[count++]=d.pixel_y;
  }
  if(d.frame_done){
    if(count!=320||(last && t-last!=1411200))return 3;
    int start=frames*1260,err=0;
    for(int x=0;x<320;x++){
      double peak=0;
      for(int k=4*(x-160)-2;k<4*(x-160)+2;k++){
        C z=0,w=std::polar(1.,2*M_PI*k/N),phase=1;
        for(int i=0;i<N;i++){z+=input[start+i]*phase;phase*=w;}
        peak=std::max(peak,std::norm(z/512.));
      }
      int h=peak<2048?0:std::min(39,int(floor(log2(peak)))-10);
      if(abs(y[x]-h)>1){if(err++<4)printf("mismatch at %d: %d != %d\n",x,y[x],h);}
    }
    printf("t=%d peak=%ld level=%d errors>1px=%d\n",t,std::max_element(y.begin(),y.end())-y.begin(),*std::max_element(y.begin(),y.end()),err);
    if(err)return 4;
    count=0;last=t;
    if(++frames==14)return 0;
  }
 }
 return 1;
}
