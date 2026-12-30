#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace imu_viewer {
using Vec3 = std::array<double, 3>;
using Quaternion = std::array<double, 4>; // w, x, y, z; body to world, Z up
struct Sample { double ms; Vec3 accel; Vec3 gyro; }; // milliseconds, g, degrees/s
class IMUQuaternion {
    static Quaternion mul(const Quaternion& a, const Quaternion& b) {
        return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
                a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
                a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
                a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};
    }
    static Quaternion conjugate(Quaternion q) { return {q[0],-q[1],-q[2],-q[3]}; }
    static Quaternion normalize(Quaternion q) {
        const double n=std::hypot(std::hypot(q[0],q[1]),std::hypot(q[2],q[3]));
        for(auto& v:q) v/=n;
        return q;
    }
    static double length(const Vec3& v) { return std::hypot(v[0],v[1],v[2]); }
    std::optional<std::vector<Sample>> calibration_;
    std::optional<double> last_, previous_yaw_, origin_;
    double yaw_=0;
public:
    Quaternion q{1,0,0,0};
    Vec3 bias{0,0,0}; // degrees/s; zero until an accepted calibration
    std::string bias_status;
    bool calibrating() const { return calibration_.has_value(); }
    void calibrate() { calibration_.emplace(); }
    // Null output throughout calibration, including its final sample.
    // Valid finite inputs and alpha in [0,1] are caller preconditions, as in JS.
    std::optional<Vec3> update(const Sample& p, double alpha=0.5) {
        constexpr double pi=3.14159265358979323846;
        double dt=last_ ? (p.ms-*last_)/1000 : 0;
        last_=p.ms;
        if(dt<0 || dt>0.25) { dt=0; previous_yaw_.reset(); }
        if(calibration_) {
            calibration_->push_back(p);
            if(calibration_->size()>=150) {
                Vec3 mean{};
                for(const auto& r:*calibration_) for(int i=0;i<3;++i) mean[i]+=r.gyro[i];
                for(auto& v:mean) v/=calibration_->size();
                double spread=0; bool gravity=true;
                for(const auto& r:*calibration_) {
                    Vec3 delta{}; for(int i=0;i<3;++i) delta[i]=r.gyro[i]-mean[i];
                    spread=std::max(spread,length(delta));
                    gravity=gravity && std::abs(length(r.accel)-1)<0.08;
                }
                if(spread<1 && length(mean)<5 && gravity) {
                    bias=mean; bias_status="Bias estimated from 150 still samples";
                } else bias_status="Calibration rejected: keep sensor still and retry";
                calibration_.reset();
            }
            return std::nullopt;
        }
        Vec3 g{}; for(int i=0;i<3;++i) g[i]=(p.gyro[i]-bias[i])*pi/180;
        const double om=length(g),h=om*dt/2;
        Quaternion dq{1,0,0,0};
        if(om>1e-9) dq={std::cos(h),g[0]*std::sin(h)/om,g[1]*std::sin(h)/om,g[2]*std::sin(h)/om};
        auto next=normalize(mul(q,dq));
        const double an=length(p.accel);
        if(an>1e-6) {
            const auto v=mul(mul(next,{0,p.accel[0]/an,p.accel[1]/an,p.accel[2]/an}),conjugate(next));
            const double n=std::hypot(v[2],v[1]);
            if(n>1e-9) {
                const double half=0.5*(1-alpha)*std::acos(std::clamp(v[3],-1.0,1.0));
                next=normalize(mul({std::cos(half),v[2]/n*std::sin(half),-v[1]/n*std::sin(half),0},next));
            }
        }
        q=next;
        const auto up=mul(mul(conjugate(q),{0,0,0,1}),q);
        const double deg=180/pi;
        const double heading=std::atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]))*deg;
        if(!origin_) { origin_=heading; yaw_=0; }
        else if(previous_yaw_) yaw_+=std::fmod(heading-*previous_yaw_+540,360)-180;
        previous_yaw_=heading;
        return Vec3{std::atan2(-up[1],up[3])*deg,std::atan2(up[2],std::hypot(up[1],up[3]))*deg,yaw_};
    }
};
} // namespace imu_viewer
