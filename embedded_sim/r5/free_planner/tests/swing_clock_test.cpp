// 功能与用途：独立验证前进摆腿时钟的单调性、反函数及首尾原速，不访问硬件。
#include "../src/swing_clock.hpp"
#include <iostream>
#include <limits>

void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
int main() {
  try {
    for (double cycle : {1., 2.95, 20.}) for (double saving : {0., .03, .04, .06, .08}) {
      r5_swing::Clock clock(cycle, saving);
      require(clock.timeAt(0)==0 && std::abs(clock.timeAt(1)-cycle*(1-saving))<1e-12,
              "clock endpoints changed");
      double previous = -1;
      for (int tick=0; tick<=10000; ++tick) {
        const double u=tick/10000., t=clock.timeAt(u);
        require(t>previous,"clock reversed"); previous=t;
        require(std::abs(clock.progressAt(t)-u)<1e-12,"inverse clock mismatch");
        if (u<=clock.begin) require(t==cycle*u,"initial lift timing changed");
        if (u>=clock.end)
          require(std::abs((clock.timeAt(1)-t)-cycle*(1-u))<1e-12,"terminal descent timing changed");
      }
      for (double u : {clock.begin,clock.end}) {
        constexpr double h=1e-5;
        const double slope=(clock.timeAt(u+h)-clock.timeAt(u-h))/(2*h);
        const double curvature=(clock.timeAt(u+h)+clock.timeAt(u-h)-2*clock.timeAt(u))/(h*h);
        require(std::abs(slope-cycle)<1e-7 && std::abs(curvature)<.002,"non-C2 clock boundary");
      }
      require(clock.progressAt(-1)==0 && clock.progressAt(cycle+1)==1,"clock not clamped");
    }
    for(double bad : {-.01,.081,std::numeric_limits<double>::infinity(),
                      std::numeric_limits<double>::quiet_NaN()}) {
      bool refused=false;
      try {r5_swing::Clock clock(2.95,bad);} catch(const std::exception&) {refused=true;}
      require(refused,"invalid saving admitted");
    }
    std::cout<<"PASS: monotone C2 forward clock, inverse, endpoint timing and invalid values\n";
    return 0;
  } catch(const std::exception& e) {std::cerr<<"FAIL: "<<e.what()<<'\n';return 1;}
}
