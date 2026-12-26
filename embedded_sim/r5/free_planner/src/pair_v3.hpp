// Imported V3 kinematics and branch validation only. No motor dispatch,
// runtime config, manual-permit driver, device commands or suction routes.
// Source hashes are recorded in SOURCE_PROVENANCE.json.
// Finite set of stationary endpoints. No IO or state reset between permits.
#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace pairv3 {
using Axes=std::array<double,16>;
constexpr double unit=3.14159265358979323846/180.;
enum Pose { Home, FrontA, FrontB, TurnL, TurnR, ExitW, ExitS,
    W1A, W1B, W2A, W2B, LongWA, LongWB,
    S1A, S1B, S2A, S2B, LongSA, LongSB, Count };
struct Move {Pose from,to; char key; bool groupA;};
inline Move ordinary(Pose p,char key) {
    if(p< Home || p>=Count)throw std::runtime_error("invalid pair pose");
    if(key=='W'||key=='S'){
        if(p==TurnL||p==TurnR)return {p,key=='W'?ExitW:ExitS,key,false};
        if(p==ExitW||p==ExitS){
            if((p==ExitW)!=(key=='W'))return {p,key=='W'?ExitW:ExitS,key,false};
            return {p,key=='W'?FrontA:FrontB,key,true};
        }
        // Reverse by retracing the last arc with its same unloaded pair.
        bool a=p!=FrontA;
        return {p,a?FrontA:FrontB,key,key=='W'?a:!a};
    }
    if(key!='A'&&key!='D')throw std::runtime_error("invalid pair direction");
    if(p==ExitW||p==ExitS)return {p,key=='A'?TurnL:TurnR,key,key=='D'};
    const bool second=p==TurnL||p==TurnR;
    return {p,second?Home:(key=='A'?TurnL:TurnR),key,(key=='D')!=second};
}

inline Pose nominal(Pose p) {
    if(p<W1A || p>=Count)return p;
    return (p-W1A)%2 ? FrontB : FrontA;
}
inline Move plan(Pose p,char key){
    auto m=ordinary(nominal(p),key);
    m.from=p;
    if((key=='W'||key=='S') && (m.to==FrontA || m.to==FrontB)){
        const int first=key=='W'?W1A:S1A;
        const int stage=(p>=first && p<first+6)?std::min(2,1+(p-first)/2):0;
        m.to=static_cast<Pose>(first+2*stage+(m.to==FrontB));
    }
    return m;
}
inline Axes makeEndpoint(Pose pose){
    const bool forward=pose==LongWA || pose==LongWB;
    const bool backward=pose==LongSA || pose==LongSB;
    pose=nominal(pose);

    Axes q{};
    for(int l=0;l<4;l++){
        const bool a=l==0||l==3;
        const double side=l%2?-1.:1.;
        const int j=4*l;
        if(pose==ExitW||pose==ExitS){
            // Preserve the supporting diagonal's turn offset while the other
            // pair changes to the straight gait. Unwind on the next lift.
            const double dx=pose==ExitW?8.:-8.;
            q[j]=(a?-30.+side*dx:-side*(pose==ExitW?18.:-3.))*unit;
            q[j+2]=a?(17.8-.9*side*dx)*unit:-.9*q[j];
        }else if(pose==FrontA||pose==FrontB){
            const double trim=forward?0.0:backward?1.5:0.;
            const double angle=forward?0.0:backward?4.0:0.;
            q[j]=(-side*((pose==FrontA)==a?25.+side*trim:-3.)+(pose==FrontB?angle:0.))*unit;
            q[j+2]=-.9*q[j];
        }else if(pose==TurnL||pose==TurnR){
            const bool left=pose==TurnL;
            q[j]=(a?-1.:1.)*(left?40.75:42.)*(1.-side*(left?.01:.005))*unit;
            q[j+2]=(left?-.58:-.60)*q[j];
        }
    }
    return q;
}

inline const Axes& endpoint(Pose pose){
    static const auto table=[] {
        std::array<Axes,Count> q{};
        for(int i=0;i<Count;++i)q[i]=makeEndpoint(static_cast<Pose>(i));
        return q;
    }();
    return table.at(static_cast<std::size_t>(pose));
}
struct Curve{double q,d;};
inline Curve ramp(double t,double dur,bool shaped=false){
    const double u=std::clamp(t/dur,0.,1.),w=u*(1-u);
    return {u*u*u*(10+u*(-15+6*u))+(shaped?w*w*w:0.),
            w*w*(30+(shaped?3*(1-2*u):0.))/dur};
}
struct Sample{Axes q{},dq{};std::array<double,4> load{1,1,1,1};};
inline Sample at(const Move& m,int i){
    if(i<0||i>=350)throw std::runtime_error("bad half frame");
    Sample r;
    const auto& start=endpoint(m.from); const auto& end=endpoint(m.to);
    const double t=.01*i;
    const bool turn=m.key=='A'||m.key=='D';
    const double apex=turn?1.67:77./46;
    const bool cross=m.from==ExitW||m.from==ExitS||(turn&&(m.from==FrontA||m.from==FrontB))||
                     (!turn&&(m.from==TurnL||m.from==TurnR));
    const auto travel=(turn||cross)?ramp(t-.96,1.43,true):ramp(t-189./184,119./92,true);
    const auto lift=ramp(std::min(t,2*apex-t),apex);
    const auto a=ramp(t-1.85,.64),b=ramp(t-2.92,.42);
    for(int l=0;l<4;l++){
        const double side=l%2?-1.:1.;
        for(int j:{4*l,4*l+2}){
            double delta=end[j]-start[j];
            r.q[j]=travel.q==0.?start[j]:travel.q==1.?end[j]:start[j]+delta*travel.q;
            r.dq[j]=delta*travel.d;
        }
        if((l==0||l==3)!=m.groupA)continue;
        r.load[l]=i<(turn?334:335)?0.:1.;
        r.q[4*l+1]=60*unit*side*lift.q;
        r.dq[4*l+1]=60*unit*side*lift.d*(t>apex?-1:1);
        if(turn){
            r.q[4*l+3]=-4*unit*side*a.q*(1-b.q);
            r.dq[4*l+3]=-4*unit*side*(a.d*(1-b.q)-a.q*b.d);
        }
    }
    return r;
}
}

#include "../../../../controllers/r4/r5_biped_stages.hpp"
namespace r4 {
struct PairBank {
    struct Branch {
        pairv3::Move move{};
        std::vector<Reference> rows;
    };
    std::array<std::array<Branch,4>,pairv3::Count> bank{};
    static constexpr char keys[]="WSAD";
    explicit PairBank(const Config& c) {
        if(auto why=turn30Mismatch(c))throw std::runtime_error(std::string("V3 P002 mismatch: ")+why);
        for(int p=0;p<pairv3::Count;++p)for(int d=0;d<4;++d){
            auto& b=bank[p][d];
            b.move=pairv3::plan(static_cast<pairv3::Pose>(p),keys[d]);
            const auto& m=b.move;
            b.rows.resize(350);
            const auto first=pairv3::endpoint(m.from),last=pairv3::endpoint(m.to);
            const Loads swing=m.groupA?Loads{{0,1,1,0}}:Loads{{1,0,0,1}};
            const int touchdown=(m.key=='A'||m.key=='D')?334:335;
            for(int i=0;i<350;i++){
                const auto v=pairv3::at(m,i);
                auto& r=b.rows[i];
                r.t=i*.01;r.q=v.q;r.dq=v.dq;r.load=v.load;
                const bool turn=m.key=='A'||m.key=='D';
                const bool cross=p==pairv3::ExitW||p==pairv3::ExitS||p==pairv3::TurnL||p==pairv3::TurnR;
                const int begin=(turn||cross)?96:103,end=(turn||cross)?239:233;
                r.phase=std::string("PV3_")+m.key+"_"+(m.groupA?"A":"B")+
                    (i>=touchdown?"_HOLD":i<begin?"_LIFT":i<end?"_MOVE":"_LOW");
                if(r.load!=(i<touchdown?swing:Loads{{1,1,1,1}}))
                    throw std::runtime_error("pair support identity");
                for(int j=0;j<16;j++){
                    if(!std::isfinite(r.q[j])||!std::isfinite(r.dq[j])||
                       std::abs(r.q[j])>(j%4==1?60:90)*deg+1e-9||std::abs(r.dq[j])>100*deg+1e-9||
                       (i&&std::abs(r.q[j]-b.rows[i-1].q[j])>1.00001*deg))
                        throw std::runtime_error("pair position/speed limit");
                    if(j%4==1){
                        const int leg=j/4;
                        const double h=(leg%2?-1.:1.)*r.q[j]/deg;
                        if(h< -1e-8||(swing[leg]&&h!=0.)||
                           (i==167&&!swing[leg]&&std::abs(h-60.)>.001))
                            throw std::runtime_error("pair lift identity");
                    }
                    command(c.ids[j],r.q[j],r.dq[j],c.stanceKp[j],c.stanceKd[j],0.);
                }
                bounds(r.q,c,"V3 half target");
            }
            if(first!=b.rows.front().q||last!=b.rows.back().q||last!=b.rows[348].q||
               largestSpeed(b.rows.front().dq)>1e-10||largestSpeed(b.rows.back().dq)>1e-10||
               largestSpeed(b.rows[348].dq)>1e-10||!allSupport(b.rows.back().load))
                throw std::runtime_error("pair endpoint");
        }
    }
    const Branch* find(pairv3::Pose p,char key)const{
        if(p>=pairv3::Home&&p<pairv3::Count)
            for(int k=0;k<4;k++)if(keys[k]==key)return &bank[p][k];
        return nullptr;
    }
};
} // namespace r4
