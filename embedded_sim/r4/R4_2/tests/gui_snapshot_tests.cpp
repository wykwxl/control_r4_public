#include "gui_scheduler.hpp"
#include <iostream>
#include <stdexcept>
int main(){
  GuiScheduler serial(60),async(60);int old=0,current=0;
  for(int ms=0;ms<1000;++ms){
    const double wall=ms*.001;
    // A worker can be 50ms behind, but publishing a copy still must not freeze
    // the independently rendered image for 250ms.
    old+=serial.due(std::max(0.,wall-.05),wall);
    current+=async.snapshot_due(wall);
  }
  if(old>8||current<58||current>60)throw std::runtime_error("async snapshot cadence regression");
  std::cout<<"serial_catchup="<<old<<" async_latest_state="<<current<<" / second; no physics or reference calls\n";
}
