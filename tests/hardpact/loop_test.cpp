#include "hardpact_controller.hpp"
#include "command_watchdog.hpp"
#include "linear_kf_observer.hpp"
#include "fixtures.hpp"
#include <torch/script.h>
#include <thread>
#include <filesystem>
#include <chrono>
#include <limits>
using namespace unitree::common;
using namespace hardpact::test;
int main(int argc,char** argv) try {
    require(argc==2,"usage: hardpact_loop_test CONFIG");
    HardPACTController controller(argv[1]);controller.loadParam();controller.loadPolicy();
    BasicRobotInterface robot;Gamepad gamepad;
    robot.jpos=controller.stand_pos;robot.jvel.fill(0);robot.gyro.fill(0);robot.torso_vel_body_est.fill(0);
    robot.completed_total_torque.fill(0);
    controller.reset(robot,gamepad);
    std::array<float,12> held{};
    // Vary joint velocity every substep while demanding held position targets.
    // Check the physical packet equation independently of reconstructFF itself,
    // and feed the preceding packet's total back into the next observation.
    for(int tick=0;tick<12;++tick) {
        robot.jvel[0]=.1f*tick;
        controller.GetInput(robot,gamepad);controller.Calculate();
        if(tick%4==0) held=controller.jpos_des;
        else require(held==controller.jpos_des,"position target changed between policy timestamps");
        for(int i=0;i<12;++i) {
            const double pd=controller.ctrl_kp*(controller.jpos_des[i]-robot.jpos[i])-controller.ctrl_kd*robot.jvel[i];
            require(std::abs(pd+controller.jtau_des[i]-controller.diagnostics().selected_total[i])<2e-5,"physical packet reconstruction");
            robot.completed_total_torque[i]=pd+controller.jtau_des[i];
        }
    }
    require(controller.diagnostics().policy_updates==3&&controller.diagnostics().substeps==12,"50/200 Hz scheduling");
    // Leave a nonzero prior completed torque in robot, then repeat reset on the
    // same sample. Reset must discard it together with history and prior action.
    controller.reset(robot,gamepad);controller.GetInput(robot,gamepad);controller.Calculate();auto first=controller.jpos_des;
    controller.reset(robot,gamepad);controller.GetInput(robot,gamepad);controller.Calculate();
    require(first==controller.jpos_des,"reset history/issued action/previous torque");
    // Deterministic clock tests isolate fresh arrivals, old source samples and
    // old command generations. None requires DDS or wall-clock sleeps.
    const int64_t now=1'000'000'000;
    require(commandCanPublish(now,now-1,now-1,now-1,30'000'000,15'000'000),"fresh packet rejected");
    require(!commandCanPublish(now,now-1,now-16'000'000,now-1,30'000'000,15'000'000),"stalled solver stale command accepted");
    require(!commandCanPublish(now,now-1,now-1,now-31'000'000,30'000'000,15'000'000),"old source state accepted");
    require(!commandCanPublish(now,now-31'000'000,now-1,now-1,30'000'000,15'000'000),"stale sensor accepted");
    require(!freshTimestamp(now,now+1,100),"future timestamp accepted");
    // Tilted quaternion: body velocity must be inverse-rotated world velocity.
    LinearKFObserver observer(argv[1],.005,true);
    const auto config=YAML::LoadFile(argv[1]);
    auto bundle=(std::filesystem::absolute(argv[1]).parent_path()/config["hardpact_bundle"].as<std::string>()).lexically_normal();
    // Independently evaluate the export on a reset observation. Verify the
    // controller's velocity source/units against actual model output, then
    // perturb only KF diagnostics, including NaN: neither QP nor issued packet
    // may depend on them. This catches reintroducing the old KF control input.
    {
        torch::InferenceMode guard;
        auto policy=torch::jit::load(bundle.string()+"/policy.pt");policy.eval();
        robot.jvel.fill(0);robot.completed_total_torque.fill(0);
        auto q_tensor=torch::from_blob(robot.jpos.data(),{1,12},torch::kFloat32).clone();
        auto obs=policy.get_method("observation")({torch::zeros({1,3}),torch::tensor({{0.f,0.f,-1.f}}),
            torch::zeros({1,3}),q_tensor,torch::zeros({1,12}),torch::zeros({1,24})}).toTuple();
        auto history=policy.get_method("append_history")({torch::zeros({1,1140}),obs->elements()[1]}).toTensor();
        auto explicit_state=policy.forward({obs->elements()[0],history}).toTuple()->elements()[2].toTensor();
        const Eigen::Vector3d expected_velocity=Eigen::Map<Eigen::Vector3f>(explicit_state.data_ptr<float>()).cast<double>()/
            policy.attr("lin_scale").toDouble();
        controller.reset(robot,gamepad);controller.GetInput(robot,gamepad);controller.Calculate();
        compare("controller neural velocity",controller.diagnostics().neural_velocity_body,expected_velocity,2e-6,2e-6);
        const auto baseline=controller.diagnostics();
        for(float diagnostic:{123.f,std::numeric_limits<float>::quiet_NaN()}) {
            robot.torso_vel_body_est.fill(diagnostic);
            controller.reset(robot,gamepad);controller.GetInput(robot,gamepad);controller.Calculate();
            require((controller.diagnostics().selected_total-baseline.selected_total).norm()<1e-8&&
                std::abs(controller.diagnostics().result.objective-baseline.result.objective)<1e-8,
                "diagnostic KF velocity changed QP or issued torque");
        }
        for(int substep=1;substep<4;++substep) {
            // A changing orientation between policy calls must not rotate the
            // held BODY components themselves. World conversion is downstream.
            Eigen::Quaternionf rotation(Eigen::AngleAxisf(.1f*substep,Eigen::Vector3f::UnitZ()));
            robot.quat={rotation.w(),rotation.x(),rotation.y(),rotation.z()};
            controller.GetInput(robot,gamepad);controller.Calculate();
            require((controller.diagnostics().neural_velocity_body-baseline.neural_velocity_body).norm()==0,
                "body neural velocity changed between policy updates");
        }
        require(controller.diagnostics().policy_updates==1,"velocity hold reran inference");
        robot.quat={1,0,0,0};robot.torso_vel_body_est.fill(0);

        // Compare the actual host/decoder boundary against an independent
        // exported rollout across three policy timestamps. Fresh q/qd and a
        // different preceding total arrive EVERY substep, while decoded GRF
        // must remain held. A large initial rate exercises nominal saturation;
        // sentinels distinguish previous-substep torque from current QP output.
        const bool v3=policy.get_method("physics").function().getSchema().arguments().size()==5;
        auto history_ref=torch::zeros({1,1140}),action_ref=torch::zeros({1,24});
        torch::Tensor nominal_ref,previous_ref,grf_ref;
        auto limits=torch::from_blob(controller.jtau_lim.data(),{1,12},torch::kFloat32).clone();
        controller.reset(robot,gamepad);
        for(int tick=0;tick<9;++tick) {
            robot.jpos=controller.stand_pos;robot.jpos[0]+=.001f*tick;
            robot.jvel[0]=tick==0?100.f:.2f*tick;
            robot.completed_total_torque.fill(.5f*(tick+1));
            if(tick%4==0) {
                auto q_ref=torch::from_blob(robot.jpos.data(),{1,12},torch::kFloat32).clone();
                auto qd_ref=torch::from_blob(robot.jvel.data(),{1,12},torch::kFloat32).clone();
                auto observation=policy.get_method("observation")({torch::zeros({1,3}),torch::tensor({{0.f,0.f,-1.f}}),
                    torch::zeros({1,3}),q_ref,qd_ref,action_ref}).toTuple();
                history_ref=policy.get_method("append_history")({history_ref,observation->elements()[1]}).toTensor();
                auto network=policy.forward({observation->elements()[0],history_ref}).toTuple();
                auto actions=policy.get_method("action_commands")({network->elements()[0]}).toTuple();
                action_ref=actions->elements()[0].toTensor();
                // Independently reconstruct bounded nominal in float32 Nm.
                nominal_ref=(controller.ctrl_kp*(actions->elements()[1].toTensor()-q_ref)-
                    controller.ctrl_kd*qd_ref+actions->elements()[2].toTensor()).clamp(-limits,limits);
                previous_ref=tick==0?torch::zeros({1,12}):torch::from_blob(robot.completed_total_torque.data(),{1,12},torch::kFloat32).clone();
                std::vector<torch::jit::IValue> args{network->elements()[1],network->elements()[2],previous_ref};
                if(v3) args.push_back(nominal_ref);
                grf_ref=policy.get_method("physics")(args).toTuple()->elements()[0].toTensor().reshape({1,12});
            }
            controller.GetInput(robot,gamepad);controller.Calculate();
            auto vector=[](torch::Tensor t)->hardpact::V12 {return Eigen::Map<Eigen::Matrix<float,12,1>>(t.data_ptr<float>()).cast<double>();};
            compare("held previous decoder torque",controller.diagnostics().decoder_previous_total,vector(previous_ref),1e-7,1e-7);
            if(v3) compare("held initial nominal decoder torque",controller.diagnostics().decoder_nominal_total,vector(nominal_ref),2e-6,2e-6);
            compare("host decoder GRF",controller.diagnostics().predicted_grf_yaw,vector(grf_ref),2e-6,2e-6);
        }
        require(controller.diagnostics().policy_updates==3,"decoder policy cadence");
        robot.jpos=controller.stand_pos;robot.jvel.fill(0);robot.completed_total_torque.fill(0);
    }
    hardpact::Dynamics mechanics(bundle.string()+"/go2.urdf");
    hardpact::Q19 q=hardpact::Q19::Zero();q[6]=1;
    for(int i=0;i<12;++i) q[i+7]=controller.stand_pos[i];
    hardpact::Mechanics model;mechanics.compute(q,hardpact::V18::Zero(),model);
    // With an identity base orientation, analytic body-frame leg geometry and
    // canonical joint derivatives must agree with the nominal URDF. Central
    // differences separately detect a Jacobian sign error shared by neither model.
    for(int leg=0;leg<4;++leg) {
        Eigen::Vector3f joint=q.segment<3>(7+3*leg).cast<float>(),position;Eigen::Matrix3f J;
        observer.LegKinematics(joint,leg,position,J);
        compare("estimator foot frame",position.cast<double>(),model.foot_position_body.segment<3>(3*leg),1e-6,1e-6);
        compare("estimator joint signs",J.cast<double>(),model.J.block<3,3>(3*leg,6+3*leg),1e-6,1e-6);
        for(int axis=0;axis<3;++axis) {
            Eigen::Vector3f shifted=joint,pplus,pminus;Eigen::Matrix3f unused;
            shifted[axis]+=.001f;observer.LegKinematics(shifted,leg,pplus,unused);
            shifted[axis]-=.002f;observer.LegKinematics(shifted,leg,pminus,unused);
            compare("finite difference",((pplus-pminus)/.002f).cast<double>(),J.col(axis).cast<double>(),3e-5,1e-4);
        }
    }
    unitree_go::msg::dds_::LowState_ state{};
    Eigen::Quaternionf rotation(Eigen::AngleAxisf(.3,Eigen::Vector3f::UnitX())*Eigen::AngleAxisf(.2,Eigen::Vector3f::UnitZ()));
    state.imu_state().quaternion()={rotation.w(),rotation.x(),rotation.y(),rotation.z()};
    // A stationary tilted IMU reports R^T*g, not world g. Zero foot trust below
    // isolates the gravity rotation/integration check; it does not establish
    // estimator accuracy during slipping or impact-rich locomotion.
    auto proper_acc=rotation.conjugate()*Eigen::Vector3f(0,0,9.81);
    for(int i=0;i<3;++i) state.imu_state().accelerometer()[i]=proper_acc[i];
    for(int i=0;i<12;++i) state.motor_state()[i].q()=controller.stand_pos[i];
    for(int i=0;i<4;++i) state.foot_force()[i]=0;
    for(int i=0;i<100;++i) observer.Update(state,now+5'000'000*i);
    auto world=observer.GetEstimatedVelocityWorld(),body=observer.GetEstimatedVelocityBody();
    Eigen::Vector3f v(world[0],world[1],world[2]);
    require(v.norm()<1e-4,"stationary tilted IMU acquires velocity (rotation error)");
    auto expected=rotation.conjugate()*v;
    require((expected-Eigen::Vector3f(body[0],body[1],body[2])).norm()<1e-6,"world/body estimator rotation");
    // Exercise the actual YAML -> controller -> QP path without editing the
    // checksummed handoff. Relative model paths must resolve from this temp YAML.
    struct TemporaryConfig {
        std::filesystem::path path=std::filesystem::temp_directory_path()/
            ("hardpact-height-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())+".yaml");
        ~TemporaryConfig() {std::error_code error;std::filesystem::remove(path,error);}
    } temporary;
    auto cfg=YAML::Clone(config);cfg["hardpact_bundle"]=bundle.string();
    auto write_config=[&] {std::ofstream file(temporary.path);file<<cfg;require(bool(file),"write temporary height config");};
    robot.jvel.fill(0);robot.completed_total_torque.fill(0);
    controller.reset(robot,gamepad);controller.GetInput(robot,gamepad);controller.Calculate();
    const auto baseline=controller.diagnostics();
    auto evaluate=[&] {
        write_config();HardPACTController other(temporary.path.string());other.loadParam();other.loadPolicy();
        other.reset(robot,gamepad);other.GetInput(robot,gamepad);other.Calculate();return other.diagnostics();
    };
    cfg.remove("hardpact_height_target");const auto omitted=evaluate();
    require((baseline.selected_total-omitted.selected_total).norm()<1e-8&&
        std::abs(baseline.result.objective-omitted.result.objective)<1e-8,"height default differs from bundle fallback");
    cfg["hardpact_height_target"]=.34;const auto changed=evaluate();
    require((baseline.requested_total-changed.requested_total).norm()<1e-8,"height target changed neural nominal action");
    require(baseline.result.stage!=2&&changed.result.stage!=2,"height test requires accepted QP candidates");
    require(std::abs(baseline.result.objective-changed.result.objective)>1e-8,"height YAML override did not reach QP objective");
    for(double invalid:{0.,-.1,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
        cfg["hardpact_height_target"]=invalid;write_config();bool rejected=false;
        try {HardPACTController other(temporary.path.string());other.loadParam();}
        catch(const std::exception&) {rejected=true;}
        require(rejected,"invalid height target accepted");
    }
    std::cout<<"PASS scheduling, reconstruction, reset, watchdog, IMU frames, neural velocity source/hold, KF independence, YAML height objective/default/validation\n";return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
