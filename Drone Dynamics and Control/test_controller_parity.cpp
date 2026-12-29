// Compare C++ port against generated JS reference fixtures on stdin.
#include "controller.hpp"
#include <cassert>
#include <iostream>
#include <limits>
#include <string>

int main(){
    using namespace offline_quad;
    std::string name,mode;
    unsigned count=0;
    while(std::cin>>name){
        State state{};
        Parameters P{};
        for(auto& v:state) std::cin>>v;
        std::cin>>P.m>>P.xRef>>P.yRef>>P.zRef>>P.gammaMax>>mode;
        assert(std::cin && (mode=="ok"||mode=="error"));
        std::array<double,8> expect{};
        bool sat=false,tilt=false,az=false;
        if(mode=="ok"){
            for(auto& v:expect) std::cin>>v;
            std::cin>>sat>>tilt>>az;
            assert(std::cin);
        }
        try {
            auto r=controller(state,P);
            assert(mode=="ok");
            for(unsigned i=0;i<4;++i){
                assert(std::abs(r.gamma[i]-expect[i])<=1e-8+1e-12*std::abs(expect[i]));
                assert(std::abs(r.speed[i]-expect[i+4])<=1e-8+1e-12*std::abs(expect[i+4]));
            }
            if(!(r.saturated==sat && r.tiltLimited==tilt && r.azLimited==az)){std::cerr<<name<<" flags actual "<<r.saturated<<r.tiltLimited<<r.azLimited<<" expected "<<sat<<tilt<<az<<"\n";return 1;}
        } catch(const std::exception&) { assert(mode=="error"); }
        ++count;
    }
    assert(count==9);
    Parameters bad{}; bad.m=0;
    bool caught=false;
    try { controller(State{},bad); } catch(const std::invalid_argument&) { caught=true; }
    assert(caught);
    State state{}; state[0]=std::numeric_limits<double>::quiet_NaN(); caught=false;
    try { controller(state); } catch(const std::invalid_argument&) { caught=true; }
    assert(caught);
    std::cout<<"C++: "<<count<<" JS parity cases and invalid-input checks passed.\n";
}
