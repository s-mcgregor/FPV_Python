#include "imu_quaternion.hpp"
#include <iomanip>
#include <iostream>
// Text protocol for offline synthetic parity tests; never opens devices.
// C starts calibration; S ms ax ay az gx gy gz alpha updates one sample.
int main() {
    imu_viewer::IMUQuaternion filter;
    std::cout << std::setprecision(17);
    char command;
    while(std::cin>>command) {
        if(command=='C') { filter.calibrate(); continue; }
        imu_viewer::Sample p{}; double alpha;
        if(command!='S' || !(std::cin>>p.ms>>p.accel[0]>>p.accel[1]>>p.accel[2]
            >>p.gyro[0]>>p.gyro[1]>>p.gyro[2]>>alpha)) return 2;
        auto result=filter.update(p,alpha);
        std::cout<<(result?1:0);
        if(result) for(double v:*result) std::cout<<' '<<v;
        else std::cout<<" 0 0 0";
        for(double v:filter.q) std::cout<<' '<<v;
        for(double v:filter.bias) std::cout<<' '<<v;
        std::cout<<' '<<filter.calibrating()<<'\n';
    }
}
