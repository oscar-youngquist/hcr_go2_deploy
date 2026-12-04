#include "HardwareBridge.hpp"
#include "hardpact_controller.hpp"
#include "actuator_bridge.hpp"
#include "go2_state_snapshot.hpp"
#include "go2_startup.hpp"
#include "fixtures.hpp"
#include <mujoco/mujoco.h>
#include <algorithm>
#include <chrono>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <random>
#include <thread>
using namespace hardpact::test;
using Packet=unitree_go::msg::dds_::LowCmd_;
// Deterministic completed-late injection for plant tests, without sleeping in
// production or adding a runtime fault switch. Only this synchronous test owns
// the bridge. The simulated start time is just beyond its configured deadline.
struct HardwareBridgeTestAccess {
    static Packet forceLate(HardwareBridge& bridge) {
        const auto now=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
        bridge.CommitControl(now-bridge.command_deadline_ns-1'000'000);
        return bridge.cmd;
    }
};

// All statistics are accumulated outside the timed bridge call. RMS/peaks of
// executed torque use EVERY 1 ms actuator sample, not selected 5 ms QP torque.
struct Stats {
    uint64_t n=0; double sum=0,squared=0,absolute=0,peak=0;
    void add(double x) {++n;sum+=x;squared+=x*x;absolute+=std::abs(x);peak=std::max(peak,std::abs(x));}
    void print(const std::string& name) const {
        std::cout<<name<<" n="<<n<<" mean="<<(n?sum/n:0)<<" rms="<<(n?std::sqrt(squared/n):0)
                 <<" mae="<<(n?absolute/n:0)<<" max_abs="<<peak<<'\n';
    }
};
void timing(const std::string& name,std::vector<double> values) {
    if(values.empty()) return;std::sort(values.begin(),values.end());
    auto pct=[&](double p){return values[std::min(values.size()-1,size_t(p*values.size()))];};
    std::cout<<name<<"_us n="<<values.size()<<" p50="<<pct(.5)<<" p95="<<pct(.95)<<" p99="<<pct(.99)<<" max="<<values.back()
        <<" misses_5ms="<<std::count_if(values.begin(),values.end(),[](double v){return v>5000;})<<'\n';
}
Eigen::Quaterniond orientation(const mjData* data) {
    return {data->qpos[3],data->qpos[4],data->qpos[5],data->qpos[6]};
}

int main(int argc,char** argv) try {
    require(argc>=3,"usage: hardpact_mujoco_test CONFIG SCENE [seconds=3] [vx=0] [qp=1] [push_N=0] [--random SEED] [--hold SEC] [--range VX VY WZ] [--command VX VY WZ] [--csv PREFIX] [--visual-startup] [--control-thread]");
    const double seconds=argc>3?std::stod(argv[3]):3;
    std::array<float,3> fixed{argc>4?std::stof(argv[4]):0,0,0},range{1,.5,1};
    const bool qp=argc>5?std::stoi(argv[5]):true;
    const double push=argc>6?std::stod(argv[6]):0;
    bool random=false,visual_startup=false,control_thread=false;unsigned seed=0;double hold=3;std::string prefix;int force_deadline_every=0;
    for(int i=7;i<argc;++i) {
        std::string arg=argv[i];
        if(arg=="--random"&&i+1<argc) {random=true;seed=std::stoul(argv[++i]);}
        else if(arg=="--hold"&&i+1<argc) hold=std::stod(argv[++i]);
        else if((arg=="--range"||arg=="--command")&&i+3<argc) {
            auto& values=arg=="--range"?range:fixed;
            for(auto& value:values) value=std::stof(argv[++i]);
        } else if(arg=="--csv"&&i+1<argc) prefix=argv[++i];
        else if(arg=="--visual-startup") visual_startup=true;
        else if(arg=="--control-thread") control_thread=true;
        else if(arg=="--force-deadline-every"&&i+1<argc) {
            force_deadline_every=std::stoi(argv[++i]);require(force_deadline_every>0,"deadline injection interval must be positive");
        }
        else throw std::runtime_error("Unknown/incomplete option: "+arg);
    }
    require(std::isfinite(seconds)&&seconds>0&&seconds<=600&&std::isfinite(push)&&std::abs(push)<=100,"bounded test duration/disturbance");
    require(std::isfinite(hold)&&hold>=1&&hold<=30,"command hold must be 1--30 s");
    auto config=YAML::LoadFile(argv[1]);auto limits=config["command_limit_max_abs"].as<std::vector<float>>();
    for(int a=0;a<3;++a) require(std::isfinite(range[a])&&range[a]>=0&&range[a]<=limits.at(a)&&
        std::isfinite(fixed[a])&&std::abs(fixed[a])<=limits.at(a),"command exceeds configured bounds");

    // Real native controller/estimator/bridge, synchronous mock packets. No DDS
    // channel or motion service is initialized; no simulator velocity enters it.
    HardwareBridge bridge(argv[1],"/tmp/hardpact-mujoco.csv",false);bridge.initializeDryRun();
    auto& controller=dynamic_cast<const unitree::common::HardPACTController&>(bridge.controller());
    const_cast<unitree::common::HardPACTController&>(controller).setQPEnabled(qp);
    const char* plugins=std::getenv("MUJOCO_PLUGIN_DIR");
    if(plugins) mj_loadAllPluginLibraries(plugins,nullptr);
    char error[1024];mjModel* model=mj_loadXML(argv[2],nullptr,error,sizeof(error));require(model,error);
    mjData* data=mj_makeData(model);model->opt.timestep=.001;
    require(model->nq==19&&model->nv==18&&model->nu==12,"expected Go2 free-joint scene");
    const int base=mj_name2id(model,mjOBJ_BODY,"base_link");require(base>=0,"missing Go2 base_link");
    std::array<int,12> joint_q{},joint_v{};
    data->qpos[2]=.36;data->qpos[3]=1;
    for(int j=0;j<12;++j) {
        int joint=mj_name2id(model,mjOBJ_JOINT,hardpact::joints[j]);require(joint>=0,"MuJoCo joint mapping");
        require(model->actuator_trnid[2*j]==joint,"actuator order is not canonical");
        joint_q[j]=model->jnt_qposadr[joint];joint_v[j]=model->jnt_dofadr[joint];
        data->qpos[joint_q[j]]=controller.stand_pos[j];
    }
    mj_forward(model,data);ActuatorBridge<Packet> transport;Packet packet{};
    for(int j=0;j<12;++j) {packet.motor_cmd()[j].q()=controller.stand_pos[j];packet.motor_cmd()[j].kp()=60;packet.motor_cmd()[j].kd()=3;}
    // Verify a held packet recomputes PD on each physics step, clamps TOTAL
    // PD+FF, and expires to damping without receiving a replacement command.
    auto now=ActuatorBridge<Packet>::nowNs();transport.receive(packet,now);transport.apply(model,data,now);double first=data->ctrl[0];
    data->qvel[joint_v[0]]=1;transport.apply(model,data,now+1);
    require(std::abs(data->ctrl[0]-first+3)<1e-6,"PD not recomputed on physics step");data->qvel[joint_v[0]]=0;
    packet.motor_cmd()[0].tau()=1000;transport.receive(packet,now);transport.apply(model,data,now);
    require(data->ctrl[0]==model->actuator_ctrlrange[1],"actuator limit");packet.motor_cmd()[0].tau()=0;
    transport.apply(model,data,now+101'000'000);require(data->ctrl[0]==0,"expired packet damping");
    if(visual_startup) {
        // Reproduce the GUI's reset -> wait -> START/damping -> STAND path
        // before testing actual HardPACT. This catches startup failures that
        // the older pre-positioned, already-powered stand setup could not.
        resetSimulationPose(model,data);resetSimulationCommands(model,data,transport);
        Packet damping{};for(auto& motor:damping.motor_cmd()) motor.kd()=3;
        double minz=1,maxangle=0;
        for(int tick=0;tick<20000;++tick) {
            if(tick>=10000) transport.receive(damping);
            transport.apply(model,data);mj_step(model,data);
            minz=std::min(minz,double(data->qpos[2]));
            maxangle=std::max(maxangle,std::acos(std::clamp((orientation(data)*Eigen::Vector3d::UnitZ()).z(),-1.,1.)));
        }
        require(minz>.24&&maxangle<.10,"visual startup/START waiting collapsed");
        std::array<double,12> start{};for(int j=0;j<12;++j) start[j]=data->qpos[joint_q[j]];
        for(int tick=0;tick<1000;++tick) {
            for(int j=0;j<12;++j) {packet.motor_cmd()[j].q()=start[j]+tick*.001*(controller.stand_pos[j]-start[j]);packet.motor_cmd()[j].kd()=5;}
            transport.receive(packet);transport.apply(model,data);mj_step(model,data);
        }
        for(int j=0;j<12;++j) packet.motor_cmd()[j].q()=controller.stand_pos[j];
        std::cout<<"PASS visual startup: 10 s no controller, 10 s START damping, 1 s stand ramp; min_height="<<minz<<" max_tilt_rad="<<maxangle<<'\n';
    }
    // One second of mechanical stand settling precedes reset/policy entry.
    for(int tick=0;tick<1000;++tick) {transport.receive(packet);transport.apply(model,data);mj_step(model,data);}

    std::ofstream csv,torque_csv;
    if(!prefix.empty()) {
        auto parent=std::filesystem::path(prefix).parent_path();if(!parent.empty()) std::filesystem::create_directories(parent);
        csv.open(prefix+".csv");torque_csv.open(prefix+".torque.csv");require(bool(csv)&&bool(torque_csv),"cannot open telemetry");
        csv<<std::setprecision(10);torque_csv<<std::setprecision(10);
        csv<<"time,cmd_vx,cmd_vy,cmd_wz,true_vx,true_vy,true_wz,est_vx,est_vy,est_wz,z,tilt,stage,residual,objective,gap,iterations,inference_us,dynamics_us,assembly_us,primary_us,recovery_us,controller_us,bridge_us,deadline_misses,deadline_nominal";
        for(const char* kind:{"requested","selected","packet_total"}) for(const char* joint:hardpact::joints) csv<<','<<kind<<'_'<<joint;
        for(const char* kind:{"q","qd"}) for(const char* joint:hardpact::joints) csv<<','<<kind<<'_'<<joint;
        csv<<'\n';torque_csv<<"time";for(const char* joint:hardpact::joints) torque_csv<<','<<joint;torque_csv<<'\n';
    }
    std::map<std::string,std::vector<double>> samples;
    std::array<Stats,3> tracking{},settled{},truth_stats{},command_stats{},estimator_error{};
    std::array<Stats,12> executed{},selected{},requested{},hold_error{};
    std::array<uint64_t,12> saturation{},capped{};
    int stages[3]={},completed=0,segment=-1;uint64_t physics_samples=0;
    double min_height=1,max_tilt=0,max_reconstruction_error=0,max_actuator_violation=0,max_joint_violation=0;
    int worst_joint=-1;double worst_joint_time=0,worst_joint_position=0;
    const auto base_epoch=ActuatorBridge<Packet>::nowNs();const double initial_x=data->qpos[0];
    const double initial_y=data->qpos[1];double changed=0;
    std::array<float,12> previous_total{};std::array<float,3> command=fixed;
    std::mt19937 rng(seed);std::string failure="none";
    std::cout<<std::setprecision(10)<<"scenario seconds="<<seconds<<" qp="<<qp<<" random="<<random<<" seed="<<seed<<" hold="<<hold
        <<" range="<<range[0]<<','<<range[1]<<','<<range[2]<<" control_thread="<<control_thread<<" force_deadline_every="<<force_deadline_every<<" scene="<<argv[2]<<'\n';
    auto rollout=[&] {
    for(int step=0;step<int(std::round(seconds/.005));++step) {
        const double time=step*.005;
        // Seeded, piecewise-constant body commands. Two initial standing seconds
        // allow startup; every eighth sampled segment is an explicit stop.
        // Mapping mt19937 integers directly avoids library-dependent uniform
        // distribution implementations. Log every segment for exact replay.
        if(random) {
            if(time<2) command={0,0,0};
            else {
                int next=int((time-2+1e-9)/hold);
                if(next!=segment) {
                    segment=next;changed=time;
                    for(int a=0;a<3;++a) command[a]=range[a]*(2.0*(double(rng())/4294967296.0)-1.0);
                    if(segment%8==7) command={0,0,0};
                    std::cout<<"command_segment time="<<time<<" vx="<<command[0]<<" vy="<<command[1]<<" wz="<<command[2]<<'\n';
                }
            }
        }
        // Refresh sensors at current q/v before snapshotting. Tracking/estimator
        // comparisons below use THIS same timestamp, rather than truth after
        // the following five steps. Saved previous_total remains the actuator
        // force from the last COMPLETED step, not this diagnostic mj_forward.
        mj_forward(model,data);
        unitree_go::msg::dds_::LowState_ state{};fillGo2LowState(model,data,state);
        const auto rotation=orientation(data);
        const Eigen::Vector3d velocity=rotation.conjugate()*Eigen::Map<Eigen::Vector3d>(data->qvel);
        // MuJoCo free-joint translation rates are world aligned; angular rates
        // are body aligned. Track body wz, not Euler heading derivative.
        const std::array<double,3> actual{velocity[0],velocity[1],data->qvel[5]};
        auto started=std::chrono::steady_clock::now();
        try {
            packet=bridge.dryRunStep(state,command,step==0,base_epoch+step*5'000'000,&previous_total);
            if(force_deadline_every&&step%force_deadline_every==0) packet=HardwareBridgeTestAccess::forceLate(bridge);
        }
        catch(const std::exception& e) {failure="controller_exception";std::cout<<"exception time="<<time<<" message="<<e.what()<<'\n';break;}
        double bridge_us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-started).count();
        samples["bridge_complete"].push_back(bridge_us);
        const auto& diag=controller.diagnostics();const auto& robot=bridge.dryRunRobot();
        if(diag.inference_us>0) samples["inference"].push_back(diag.inference_us);
        samples["dynamics"].push_back(diag.dynamics_us);samples["assembly"].push_back(diag.assembly_us);
        if(qp) samples["primary"].push_back(diag.result.primary_us);
        if(diag.result.recovery_us>0) samples["recovery"].push_back(diag.result.recovery_us);
        samples["controller_complete"].push_back(diag.total_us);++stages[diag.result.stage];
        double tilt=std::acos(std::clamp((rotation*Eigen::Vector3d::UnitZ()).z(),-1.,1.));
        for(int a=0;a<3;++a) {
            tracking[a].add(actual[a]-command[a]);truth_stats[a].add(actual[a]);command_stats[a].add(command[a]);
            estimator_error[a].add((a<2?robot.torso_vel_body_est[a]:robot.gyro[2])-actual[a]);
            // Report both all-sample error (includes transitions) and error
            // after >=1 s at a held command, excluding initial 2 s startup.
            if(time>=2&&time-changed>=1) settled[a].add(actual[a]-command[a]);
        }
        std::array<double,12> physical{};
        for(int j=0;j<12;++j) {
            const auto& motor=packet.motor_cmd()[j];
            physical[j]=std::clamp(double(motor.kp())*(motor.q()-state.motor_state()[j].q())+
                double(motor.kd())*(motor.dq()-state.motor_state()[j].dq())+motor.tau(),
                -double(controller.jtau_lim[j]),double(controller.jtau_lim[j]));
            max_reconstruction_error=std::max(max_reconstruction_error,std::abs(physical[j]-robot.selected_total_torque[j]));
            requested[j].add(robot.requested_total_torque[j]);selected[j].add(robot.selected_total_torque[j]);
            double nominal=std::clamp(double(robot.requested_total_torque[j]),-double(controller.jtau_lim[j]),double(controller.jtau_lim[j]));
            if(qp&&diag.result.stage!=2&&std::abs(diag.result.torque[j]-nominal)>(j%3==2?18:12)+1e-6) ++capped[j];
        }
        if(csv) {
            csv<<time;for(auto v:command) csv<<','<<v;for(auto v:actual) csv<<','<<v;
            csv<<','<<robot.torso_vel_body_est[0]<<','<<robot.torso_vel_body_est[1]<<','<<robot.gyro[2]<<','<<data->qpos[2]<<','<<tilt
                <<','<<diag.result.stage<<','<<diag.result.residual<<','<<diag.result.objective<<','<<diag.result.gap<<','<<diag.result.iterations
                <<','<<diag.inference_us<<','<<diag.dynamics_us<<','<<diag.assembly_us<<','<<diag.result.primary_us<<','<<diag.result.recovery_us
                <<','<<diag.total_us<<','<<bridge_us<<','<<bridge.deadlineMisses()<<','<<diag.deadline_nominal;
            for(auto v:robot.requested_total_torque) csv<<','<<v;for(auto v:robot.selected_total_torque) csv<<','<<v;for(auto v:physical) csv<<','<<v;
            for(int j=0;j<12;++j) csv<<','<<data->qpos[joint_q[j]];
            for(int j=0;j<12;++j) csv<<','<<data->qvel[joint_v[j]];
            csv<<'\n';
        }
        // Report handled nominal overruns and continue. An unhandled completion
        // fault still fails the test; never reset/re-enter control automatically.
        if(bridge.deadlineMisses()>bridge.nominalDeadlineFallbacks()) {failure="deadline";break;}
        if(max_reconstruction_error>1e-3) {failure="torque_reconstruction";break;}
        transport.receive(packet);
        for(int sub=0;sub<5;++sub) {
            data->xfrc_applied[6*base+1]=(step>=200&&step<240)?push:0;
            transport.apply(model,data);mj_step(model,data);++physics_samples;
            if(torque_csv) torque_csv<<time+(sub+1)*.001;
            for(int j=0;j<12;++j) {
                double tau=data->actuator_force[j];previous_total[j]=tau;
                if(!std::isfinite(tau)) failure="nonfinite_torque";
                executed[j].add(tau);hold_error[j].add(tau-robot.selected_total_torque[j]);
                double limit=controller.jtau_lim[j];
                if(std::abs(tau)>=limit-1e-4) ++saturation[j];
                max_actuator_violation=std::max(max_actuator_violation,std::abs(tau)-limit);
                // Record actual inter-step joint-limit excursions even if the
                // QP candidate was feasible. Model mismatch, held PD and capped
                // execution prevent treating that certificate as a plant bound.
                const double violation=std::max(double(controller.jpos_lim_min[j])-data->qpos[joint_q[j]],
                    data->qpos[joint_q[j]]-double(controller.jpos_lim_max[j]));
                if(violation>max_joint_violation) {
                    max_joint_violation=violation;worst_joint=j;
                    worst_joint_time=time+(sub+1)*.001;worst_joint_position=data->qpos[joint_q[j]];
                }
                if(torque_csv) torque_csv<<','<<tau;
            }
            if(torque_csv) torque_csv<<'\n';
            if(!Eigen::Map<Eigen::VectorXd>(data->qpos,model->nq).allFinite()||!Eigen::Map<Eigen::VectorXd>(data->qvel,model->nv).allFinite()) failure="nonfinite_state";
            tilt=std::acos(std::clamp((orientation(data)*Eigen::Vector3d::UnitZ()).z(),-1.,1.));
            min_height=std::min(min_height,data->qpos[2]);max_tilt=std::max(max_tilt,tilt);
            if(failure=="none"&&(data->qpos[2]<.12||tilt>1.2)) failure="fall";
            if(failure=="none"&&max_actuator_violation>1e-3) failure="actuator_limit";
            for(int w=0;w<mjNWARNING;++w) if(data->warning[w].number&&failure=="none") failure="mujoco_warning";
            if(failure!="none") break;
        }
        ++completed;if(failure!="none") break;
    }
    };
    if(control_thread) {
        // Model/policy loading above happens on main, as in deployment. Move
        // the whole rollout to one new owner and run the production preparation
        // hook there before timing. Main joins before inspecting state/stats;
        // neither Torch nor mjData is accessed concurrently by this harness.
        // This remains unpaced mock transport, not a DDS scheduling test.
        std::exception_ptr error;
        std::thread worker([&] {
            try {const_cast<unitree::common::HardPACTController&>(controller).prepareControlThread();rollout();}
            catch(...) {error=std::current_exception();}
        });
        worker.join();if(error) std::rethrow_exception(error);
    } else rollout();
    std::cout<<"mujoco qp="<<qp<<" requested_s="<<seconds<<" completed_s="<<physics_samples*.001<<" control_samples="<<samples["bridge_complete"].size()
        <<" min_height="<<min_height<<" max_tilt_rad="<<max_tilt<<" displacement_x="<<data->qpos[0]-initial_x<<" displacement_y="<<data->qpos[1]-initial_y
        <<" stages="<<stages[0]<<','<<stages[1]<<','<<stages[2]<<" deadline_misses="<<bridge.deadlineMisses()<<" nominal_fallbacks="<<bridge.nominalDeadlineFallbacks()<<" failure="<<failure<<'\n';
    const char* axes[]={"vx","vy","wz"};
    for(int a=0;a<3;++a) {
        tracking[a].print(std::string("tracking_all_")+axes[a]);settled[a].print(std::string("tracking_settled_")+axes[a]);
        truth_stats[a].print(std::string("actual_")+axes[a]);command_stats[a].print(std::string("command_")+axes[a]);
        estimator_error[a].print(std::string("estimator_error_")+axes[a]);
    }
    for(int j=0;j<12;++j) {
        executed[j].print(std::string("executed_")+hardpact::joints[j]);selected[j].print(std::string("selected_")+hardpact::joints[j]);
        requested[j].print(std::string("requested_")+hardpact::joints[j]);hold_error[j].print(std::string("hold_error_")+hardpact::joints[j]);
        std::cout<<"limits_"<<hardpact::joints[j]<<" saturated_samples="<<saturation[j]<<" physics_samples="<<physics_samples<<" capped_updates="<<capped[j]<<'\n';
    }
    std::cout<<"torque_checks reconstruction_max_nm="<<max_reconstruction_error<<" actuator_violation_max_nm="<<max_actuator_violation
        <<" joint_envelope_violation_max_rad="<<max_joint_violation<<'\n';
    if(worst_joint>=0) std::cout<<"joint_envelope_worst joint="<<hardpact::joints[worst_joint]<<" time_s="<<worst_joint_time
        <<" position_rad="<<worst_joint_position<<" lower_rad="<<controller.jpos_lim_min[worst_joint]<<" upper_rad="<<controller.jpos_lim_max[worst_joint]<<'\n';
    for(const auto& [name,values]:samples) timing(name,values);
    mj_deleteData(data);mj_deleteModel(model);
    // Tracking error is reported, not hidden behind an arbitrary pass threshold.
    // Success means completing the requested duration without the faults above.
    // Joint-envelope excursions are reported separately, not silently counted
    // as proven-safe because this duration/survival check returns success.
    require(failure=="none","closed-loop "+failure);
    std::cout<<"PASS headless controller/bridge mock transport\n";return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
