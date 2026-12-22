#include "Vspi_interface.h"
#include <cassert>
#include <cstdio>
Vspi_interface d;
void cycles(int n){
 while(n--){ d.clk_70M=0; d.eval(); d.clk_70M=1; d.eval(); }
}
void frame(int k){
 d.pixel_we=1;
 for(int i=0;i<320;i++){
  d.pixel_x=i; d.pixel_y=(i+k)%40;cycles(1);
 }
 d.pixel_we=0; d.frame_done=1;cycles(1);d.frame_done=0;cycles(10);
}
void exchange(int n,int id,int inject=0){
 d.spi_cs=0;cycles(75);
 for(int j=0;j<n;j++){
  int data=j==0?0x74:j==1?13:j>=40?255:j,v=0;
  if(inject && j==36)frame(inject);
  for(int b=7;b>=0;b--){
    d.spi_mosi=(data>>b)&1;
    d.spi_sck=0;cycles(2);v=v*2+d.spi_miso;
    d.spi_sck=1;cycles(2);
  }
  int expected=j==0?9:j==1?187:j==2?(id?165:0):j==3?id:(j-4+id)%40;
  if((id||j<4) && v!=expected){printf("byte %d got %d expected %d\n",j,v,expected);std::abort();}
 }
 d.spi_cs=1;cycles(80);
 if(n<40)return;
 assert(d.modulation_out==4 && d.bandwidth_out==2);
 assert(d.rec_start && d.rec_stop && d.volume_out==13 && d.f0_word_out==0x02030405);
 for(int i=0;i<34;i++)assert(((d.file_name[i/4]>>((i%4)*8))&255)==39-i);
}
int main(){
 d.spi_cs=1;d.spi_sck=1;d.status_byte_in=9;d.s_meter_value_in=187;cycles(100);
 exchange(12,0); assert(!d.rec_start);
 exchange(40,0);frame(1);exchange(324,1,2);
 exchange(40,2);exchange(324,2);frame(3);exchange(324,3);
 puts("SPI control, abort, short, long, snapshot and publication OK");
}
