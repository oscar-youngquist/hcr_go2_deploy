#include "fixtures.hpp"
#include <algorithm>
#include <chrono>
#include <limits>
using namespace hardpact;
using namespace hardpact::test;
int main(int argc,char** argv) try {
    require(argc>=2,"usage: hardpact_core_test BUNDLE");
    const std::string root=argv[1]; Settings settings(root); Fixtures f(root); Dynamics dyn(root+"/go2.urdf");
    Problem p,r(true); Solver solver;
    // Mechanics is checked BEFORE assembly/solver, including off-diagonal mass.
    for(int i=0;i<4;++i) {
        auto in=f.input(i); Q19 q=f.get("source_q_xyzw",i); V18 v=f.get("source_velocity_world",i);
        v.head<3>()=in.orientation.conjugate()*Eigen::Vector3d(v.head<3>());
        v.segment<3>(3)=in.orientation.conjugate()*Eigen::Vector3d(v.segment<3>(3));
        Mechanics m;dyn.compute(q,v,m);
        compare("M",m.M,in.mechanics.M);compare("h",m.h,in.mechanics.h);
        compare("Jfoot",m.J,in.mechanics.J);compare("Jbase",m.Jb,in.mechanics.Jb);
        compare("foot_bias",m.foot_bias,in.mechanics.foot_bias);
    }
    // Use the archived M/h/J here so any matrix mismatch is attributable to
    // assembly, not to compounded Pinocchio differences from the preceding test.
    for(int i=0;i<4;++i) {
        auto in=f.input(i);assemble(settings,in,p,r);
        for(auto pair:{std::make_pair("primary",&p),std::make_pair("recovery",&r)}) {
            const std::string prefix=pair.first;const auto& m=*pair.second;
            // Double assembly from rounded float32 mechanics: measured cancellation
            // warrants 2e-5 for Q only; no solver acceptance tolerance changes.
            compare(prefix+"_Q",m.Q,f.get(prefix+"_Q",i),2e-5,2e-5);compare(prefix+"_p",m.p,f.get(prefix+"_p",i));
            compare(prefix+"_G",m.G,f.get(prefix+"_G",i));compare(prefix+"_h",m.h,f.get(prefix+"_h",i));
            compare(prefix+"_scale",m.scale,f.get(prefix+"_variable_scale"));
            compare(prefix+"_row_scale",m.row_scale,f.get(prefix+"_inequality_row_scale",i));
            compare(prefix+"_acceleration_map",m.acceleration_map,f.get(prefix+"_acceleration_map",i));
            compare(prefix+"_acceleration_offset",m.acceleration_offset,f.get(prefix+"_acceleration_offset",i));
            compare(prefix+"_native_G",m.G.middleRows(24,68),f.get(prefix+"_native_G",i));
            compare(prefix+"_native_h",m.h.segment(24,68),f.get(prefix+"_native_h",i));
            compare(prefix+"_native_torque_lower",-settings.limits/settings.torque_scale,f.get(prefix+"_native_lower",i).topRows(12));
            compare(prefix+"_native_torque_upper",settings.limits/settings.torque_scale,f.get(prefix+"_native_upper",i).topRows(12));
        }
        auto out=solver.solve(settings,in,p,r);
        const int expected=static_cast<int>(f.get("output_stage")(i));
        std::cout<<"case="<<i<<" stage="<<out.stage<<" expected="<<expected<<" residual="<<out.residual<<" objective="<<out.objective<<" gap="<<out.gap<<" iterations="<<out.iterations<<'\n';
        require(out.stage==expected,"solver stage mismatch");
        // Also solve the supplied matrices directly. This separates solver
        // acceptance/quality differences from our reconstruction of Q,p,G,h.
        Problem exported_primary=p,exported_recovery=r;
        for(auto pair:{std::make_pair("primary",&exported_primary),std::make_pair("recovery",&exported_recovery)}) {
            const std::string name=pair.first;
            pair.second->Q=f.get(name+"_Q",i);pair.second->p=f.get(name+"_p",i);
            pair.second->G=f.get(name+"_G",i);pair.second->h=f.get(name+"_h",i);
        }
        Solver direct;auto raw=direct.solve(settings,in,exported_primary,exported_recovery);
        require(raw.stage==expected,"solver on supplied matrices stage mismatch");
        std::cout<<"supplied_matrices stage="<<raw.stage<<" objective="<<raw.objective<<" residual="<<raw.residual<<'\n';
        require(out.stage==2||out.residual<=settings.feasibility,"certificate");
        // Different solvers may choose different weakly weighted forces. Report
        // their effect without requiring identical IPM trajectories.
        std::cout<<"torque_diff="<<(out.torque-f.get("output_tau_safe",i)).cwiseAbs().maxCoeff()
            <<" force_diff="<<(out.force-Eigen::Map<V12>(f.get("output_force_world",i).data())).cwiseAbs().maxCoeff()<<'\n';
        if(out.stage!=2) {
            auto expectedObj=f.get(out.stage==0?"primary_selected_objective":"recovery_selected_objective");
            std::cout<<"reference_objective="<<expectedObj(i)<<" objective_delta="<<out.objective-expectedObj(i)<<'\n';
            // The reference rollout stops at 20 IPM iterations and allows .001
            // normalized violation. A lower objective is not a regression; a
            // stricter solve can need slightly more recovery slack/cost.
            require(out.objective<=expectedObj(i)+.001*(1+std::abs(expectedObj(i))),"objective regression beyond 0.1 percent");
        }
        // Execution parity uses the archived selected candidate: solver-specific
        // choices among weakly weighted forces cannot obscure cap semantics.
        Result fixture;
        fixture.stage=expected;fixture.torque=f.get("output_tau_safe",i);
        compare("execution cap",execute(settings,in.nominal,fixture),f.get("output_executed_torque",i));
        auto selected=execute(settings,in.nominal,out);
        V12 pd=V12::LinSpaced(-10,10), gains=V12::LinSpaced(.5,1.5);
        compare("reconstruction",pd+gains.cwiseProduct(reconstructFF(selected,pd,gains)),selected,1e-12,1e-12);
    }
    // Zero gain cannot reproduce an arbitrary selected torque. Verify explicit
    // rejection instead of accepting an FF division-by-zero or hidden clamp.
    bool rejected=false;
    try {reconstructFF(V12::Zero(),V12::Zero(),V12::Zero());} catch(...) {rejected=true;}
    require(rejected,"zero gain must reject");
    // Invalid mechanics must bypass both stages and retain deterministic
    // bounded nominal torque; a nonfinite nominal component becomes zero.
    auto invalid=f.input(3);invalid.mechanics.M(0,0)=std::numeric_limits<double>::quiet_NaN();
    assemble(settings,invalid,p,r);
    auto pinned_fallback=solver.solve(settings,invalid,p,r);
    require(pinned_fallback.stage==2,"pinned fallback stage");
    compare("pinned fallback",pinned_fallback.torque,f.get("fallback_torque"));
    invalid.nominal[0]=std::numeric_limits<double>::infinity();assemble(settings,invalid,p,r);
    auto fallback=solver.solve(settings,invalid,p,r);
    require(fallback.stage==2&&fallback.torque[0]==0&&fallback.torque.allFinite(),"nonfinite fallback");
    // Changing contact patterns, row normalization, dynamics and resets exercise
    // ownership and update paths. Check the first 16 against independent cold
    // solves; the full 160-sample sweep measures both backends with/without warm
    // starts, including recovery. These are host timings, not robot WCET bounds.
    for(int backend:{1,2}) for(bool warm:{false,true}) {
        Solver rolling(backend,warm);std::vector<double> times, primary_times, recovery_times;
        for(int n=0;n<160;++n) {
            // Repeated cases permit warm reuse, small qd changes alter assembly
            // and normalization, and periodic contacts/resets invalidate seeds.
            auto in=f.input((n/20)%4);in.qd[0]+=.01*(n%7);
            if(n%8==0) in.contact[0]=0;
            if(n%31==0) rolling.reset();
            assemble(settings,in,p,r);
            auto start=std::chrono::steady_clock::now();auto out=rolling.solve(settings,in,p,r);
            times.push_back(std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count());
            if(out.primary_us>0) primary_times.push_back(out.primary_us);
            if(out.recovery_us>0) recovery_times.push_back(out.recovery_us);
            if(n<16) {
                Solver cold(backend,false);auto ref=cold.solve(settings,in,p,r);
                require(out.stage==ref.stage,"warm/cold stage mismatch");
                if(out.stage!=2) require(std::abs(out.objective-ref.objective)<.01*(1+std::abs(ref.objective)),"warm/cold objective mismatch");
            }
        }
        for(auto pair:{std::make_pair("primary",&primary_times),std::make_pair("recovery",&recovery_times)}) {
            auto values=*pair.second;if(values.empty()) continue;std::sort(values.begin(),values.end());
            auto pct=[&](double quantile){return values[std::min(values.size()-1,size_t(quantile*values.size()))];};
            std::cout<<pair.first<<"_us backend="<<backend<<" warm="<<warm<<" n="<<values.size()<<" p50="<<pct(.5)<<" p95="<<pct(.95)<<" p99="<<pct(.99)<<" max="<<values.back()<<'\n';
        }
        std::sort(times.begin(),times.end());
        std::cout<<"solver_us backend="<<backend<<" warm="<<warm<<" p50="<<times[80]<<" p95="<<times[152]<<" p99="<<times[158]<<" max="<<times.back()
            <<" misses_5ms="<<std::count_if(times.begin(),times.end(),[](double t){return t>5000;})<<'\n';
    }
    std::cout<<"PASS core fixtures and transitions\n";return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
