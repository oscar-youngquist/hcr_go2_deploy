#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "unitree/robot/channel/channel_factory.hpp"

#include "HardwareBridge.hpp"

namespace fs = std::filesystem;
using namespace unitree::robot;

int main(int argc, char **argv)
{
    const fs::path executable = fs::weakly_canonical(fs::absolute(argv[0]));
    const fs::path package_root = executable.parent_path().parent_path();
    // HardPACT builds follow the current deployment checkpoint. Keep the
    // legacy-only build usable without HardPACT or its model dependencies.
#ifdef HARDPACT_ENABLED
    constexpr const char* default_config = "hardpact_rss_config.yaml";
#else
    constexpr const char* default_config = "pact_config.yaml";
#endif
    fs::path config_file = package_root / "params" / default_config;
    // Support nested build directories without assuming executable depth.
    if (!fs::exists(config_file)) config_file = fs::path(GO2_SOURCE_ROOT) / "params" / default_config;
    std::string interface;
    int dry_steps = 0;
    // Track presence separately from the step count: --dry-run 0 must reject,
    // rather than falling through to DDS initialization and live transport.
    bool dry_requested=false;
    for(int i=1;i<argc;++i) {
        const std::string arg=argv[i];
        if(arg=="--hardpact") config_file=fs::path(GO2_SOURCE_ROOT)/"params"/"hardpact_rss_config.yaml";
        else if(arg=="--config"&&i+1<argc) config_file=argv[++i];
        else if(arg=="--dry-run"&&i+1<argc) {dry_requested=true;dry_steps=std::stoi(argv[++i]);}
        else if(arg=="--help") {
            std::cout<<"go2_deploy [hardware_interface] [--hardpact] [--config YAML] [--dry-run STEPS]\n";
            std::cout<<"Default config: "<<default_config<<"; --hardpact selects hardpact_rss_config.yaml\n";
            return 0;
        } else if(arg.rfind("--",0)==0) {std::cerr<<"Unknown option: "<<arg<<'\n';return 1;}
        else interface=arg;
    }
    if (!fs::is_regular_file(config_file))
    {
        std::cerr << "PACT config file not found: " << config_file << std::endl;
        return 1;
    }

    const bool real_robot = !interface.empty();
    if(dry_requested&&dry_steps<=0) {std::cerr<<"--dry-run steps must be positive\n";return 1;}
    std::cout << "Using controller config: " << config_file << std::endl;
    // Dry run never initializes a DDS channel, regardless of interface args.
    if(!dry_requested) {
        if (real_robot) ChannelFactory::Instance()->Init(0, interface);
        else ChannelFactory::Instance()->Init(1, "lo");
    }

    const auto now = std::chrono::system_clock::now();
    const auto time = std::chrono::system_clock::to_time_t(now);
    std::stringstream timestamp;
    timestamp << std::put_time(std::localtime(&time), "%Y%m%d-%H%M%S");
    const fs::path log_folder = package_root / "build" / "logs" / timestamp.str();
    fs::create_directories(log_folder);

    try
    {
        HardwareBridge hardware_bridge(config_file.string(), log_folder / "log.csv", real_robot);
        if(dry_steps) {
            hardware_bridge.initializeDryRun();
            // Constant upright mock sample, including stationary proper IMU
            // acceleration. This checks native execution and packet finiteness;
            // it is not a plant simulation or a real-time scheduling test.
            unitree_go::msg::dds_::LowState_ state{};
            state.imu_state().quaternion()[0]=1;
            state.imu_state().accelerometer()[2]=9.81;
            for(int leg=0;leg<4;++leg) state.foot_force()[leg]=35;
            for(int j=0;j<12;++j) state.motor_state()[j].q()=hardware_bridge.controller().stand_pos[j];
            for(int step=0;step<dry_steps;++step) {
                auto command=hardware_bridge.dryRunStep(state,{0,0,0},step==0);
                for(int j=0;j<12;++j)
                    if(!std::isfinite(command.motor_cmd()[j].tau())) throw std::runtime_error("Nonfinite dry-run packet");
            }
            std::cout<<"Dry run completed "<<dry_steps<<" mocked hardware snapshots; no DDS transport initialized.\n";
        } else hardware_bridge.run();
    }
    catch (const std::exception &error)
    {
        std::cerr << "FATAL: " << error.what() << std::endl;
        return 1;
    }
    return 0;
}
