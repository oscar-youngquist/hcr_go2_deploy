#pragma once
#include "hardpact/core.hpp"
#include <yaml-cpp/yaml.h>
#include <fstream>
#include <iostream>
#include <stdexcept>
namespace hardpact::test {
// Read the export's JSON-indexed binary arrays directly, without a Python test
// dependency or regenerated expectations. Files are little-endian float32,
// int64 or bool; these deployment tests assume a little-endian host. Row-major
// storage preserves the export's contiguous flattening when reshaping tensors.
struct Fixtures {
    std::string root;
    YAML::Node index;
    explicit Fixtures(std::string path):root(std::move(path)),index(YAML::LoadFile(root+"/array_index.json")){}
    Mat get(const std::string& key,int sample=0) const {
        auto item=index[key]; if(!item) throw std::runtime_error("Unknown fixture "+key);
        auto shape=item["shape"].as<std::vector<int>>();
        // Leading axis is the sample/batch axis for rank >= 2; collapse the
        // remaining trailing axes into columns. Rank-one arrays (scales/stages)
        // are shared vectors and are returned whole, regardless of sample.
        int rows=shape.size()>1?shape[1]:1, cols=1;
        for(size_t i=2;i<shape.size();++i) cols*=shape[i];
        if(shape.size()==1) {rows=shape[0];sample=0;}
        std::ifstream in(root+"/"+item["file"].as<std::string>(),std::ios::binary);
        const auto dtype=item["dtype"].as<std::string>();
        Mat out(rows,cols);
        int bytes=dtype=="<i8"?8:dtype=="|b1"?1:4;
        in.seekg(sample*rows*cols*bytes);
        for(int i=0;i<rows*cols;++i) {
            if(dtype=="<f4") {float v;in.read(reinterpret_cast<char*>(&v),4);out.data()[i]=v;}
            else if(dtype=="<i8") {int64_t v;in.read(reinterpret_cast<char*>(&v),8);out.data()[i]=static_cast<double>(v);}
            else {uint8_t v;in.read(reinterpret_cast<char*>(&v),1);out.data()[i]=v;}
        }
        if(!in) throw std::runtime_error("Truncated fixture "+key);
        return out;
    }
    // Inject bundled mechanics to test assembly independently of Pinocchio.
    // Separate mechanics comparisons must pass before trusting solver parity.
    Input input(int n) const {
        Input in;
        in.mechanics.M=get("input_mass_matrix",n);in.mechanics.h=get("input_bias",n);
        auto jf=get("input_foot_jacobians",n); in.mechanics.J=Eigen::Map<Mat>(jf.data(),12,18);
        in.mechanics.Jb=get("input_base_jacobian",n);
        auto bias=get("input_foot_acceleration_bias",n); in.mechanics.foot_bias=Eigen::Map<V12>(bias.data());
        in.q=get("input_joint_position",n);in.qd=get("input_joint_velocity",n);in.nominal=get("input_tau_nom",n);
        auto f=get("input_force_pred_world",n);in.force=Eigen::Map<V12>(f.data());
        in.wrench=get("input_wrench_pred_world",n);in.contact=get("input_contact_probability",n);
        in.kp=get("input_effective_kp",n);in.kd=get("input_effective_kd",n);
        // Bundled orientation storage is XYZW; Eigen's constructor takes WXYZ.
        // Bundled base velocities are world aligned, whereas Input expects the
        // free-flyer's body linear/angular rates.
        auto q=get("input_base_quaternion",n);in.orientation=Eigen::Quaterniond(q(3),q(0),q(1),q(2));
        in.velocity_body=in.orientation.conjugate()*Eigen::Vector3d(get("input_base_linear_velocity_world",n));
        in.omega_body=in.orientation.conjugate()*Eigen::Vector3d(get("input_base_angular_velocity_world",n));
        in.command=get("input_velocity_command",n);in.estimated_velocity_world=get("input_estimated_base_linear_velocity_world",n);
        in.height=get("input_estimated_height",n)(0);return in;
    }
};
inline void require(bool value,const std::string& what) {if(!value) throw std::runtime_error(what);}
// Elementwise fixture criterion: |actual-reference| <= atol+rtol*|reference|.
// This tolerance ratio is distinct from the QP's normalized row residual and
// must not change rollout acceptance or be mistaken for a solver certificate.
inline void compare(const std::string& what,const Mat& actual,const Mat& expected,double atol=1e-5,double rtol=1e-5) {
    require(actual.rows()==expected.rows()&&actual.cols()==expected.cols(),what+" shape");
    double err=(actual-expected).cwiseAbs().maxCoeff();
    double normalized=((actual-expected).array().abs()/(atol+rtol*expected.array().abs())).maxCoeff();
    std::cout<<what<<" max_abs="<<err<<" tolerance_ratio="<<normalized<<'\n';
    require(actual.allFinite()&&normalized<=1,what+" mismatch");
}
}
