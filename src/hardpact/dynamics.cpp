#include "hardpact/core.hpp"
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <stdexcept>
namespace hardpact {
// Pinocchio Model/Data and all index maps are created once, then confined to
// the control thread. Reusing Data avoids reparsing the URDF and allocating a
// new dynamics cache on each 5 ms update. The model stays nominal: no armature,
// payload randomization or simulator-truth parameter adaptation is injected.
struct Dynamics::Impl {
    pinocchio::Model model;
    std::unique_ptr<pinocchio::Data> data;
    Eigen::VectorXd q, v, zero;
    Eigen::Matrix<double,6,Eigen::Dynamic> jacobian;
    std::array<int,18> permutation;
    std::array<int,12> qindex;
    std::array<pinocchio::FrameIndex,4> feet;
    pinocchio::FrameIndex base;
    explicit Impl(const std::string& urdf) {
        pinocchio::urdf::buildModel(urdf,pinocchio::JointModelFreeFlyer(),model);
        if(model.nq!=19 || model.nv!=18) throw std::runtime_error("Expected Go2 free-flyer model");
        data=std::make_unique<pinocchio::Data>(model);
        q=Eigen::VectorXd::Zero(19); v=zero=Eigen::VectorXd::Zero(18); jacobian.resize(6,18);
        // permutation maps CANONICAL velocity indices to URDF velocity indices.
        // Configuration indices are separate: a free flyer's quaternion has
        // four coordinates but only three angular velocity coordinates.
        for(int i=0;i<6;++i) permutation[i]=i;
        for(int i=0;i<12;++i) {
            if(!model.existJointName(joints[i])) throw std::runtime_error("Missing Go2 joint");
            const auto id=model.getJointId(joints[i]);
            qindex[i]=model.joints[id].idx_q(); permutation[6+i]=model.joints[id].idx_v();
        }
        // Foot/base origins are part of the numerical contract. A toe contact
        // point or CoM frame is not interchangeable with these named URDF frames.
        const char* names[]={"FR_foot","FL_foot","RR_foot","RL_foot"};
        for(int i=0;i<4;++i) {
            if(!model.existFrame(names[i])) throw std::runtime_error("Missing foot frame");
            feet[i]=model.getFrameId(names[i]);
        }
        if(!model.existFrame("base")) throw std::runtime_error("Missing base frame");
        base=model.getFrameId("base");
    }
};
Dynamics::Dynamics(const std::string& urdf):impl_(std::make_unique<Impl>(urdf)){}
Dynamics::~Dynamics()=default;
void Dynamics::compute(const Q19& q,const V18& v,Mechanics& out) {
    auto& t=*impl_;
    if(!q.allFinite()||!v.allFinite()||std::abs(q.segment<4>(3).norm()-1)>1e-5)
        throw std::runtime_error("Invalid free-flyer state");
    // Caller already supplied a normalized XYZW body-to-world quaternion and
    // a BODY-frame root twist. Permute joints only; rotating this twist again
    // would apply the world/body conversion twice.
    t.q.head<7>()=q.head<7>(); t.v.head<6>()=v.head<6>();
    for(int i=0;i<12;++i) { t.q[t.qindex[i]]=q[7+i]; t.v[t.permutation[6+i]]=v[6+i]; }
    pinocchio::crba(t.model,*t.data,t.q);
    // CRBA guarantees the upper triangle. Fill the lower triangle explicitly
    // before permuting BOTH axes; h needs the same velocity-index permutation.
    t.data->M.triangularView<Eigen::StrictlyLower>()=t.data->M.transpose().triangularView<Eigen::StrictlyLower>();
    pinocchio::nonLinearEffects(t.model,*t.data,t.q,t.v);
    for(int i=0;i<18;++i) {
        out.h[i]=t.data->nle[t.permutation[i]];
        for(int j=0;j<18;++j) out.M(i,j)=t.data->M(t.permutation[i],t.permutation[j]);
    }
    // Refresh Jacobians and zero-a forward kinematics at the same q/v. The
    // latter provides the affine acceleration term, not a simulated next state.
    pinocchio::computeJointJacobians(t.model,*t.data,t.q);
    pinocchio::forwardKinematics(t.model,*t.data,t.q,t.v,t.zero);
    pinocchio::updateFramePlacements(t.model,*t.data);
    for(int f=0;f<4;++f) {
        out.foot_position_body.segment<3>(3*f)=t.data->oMf[t.base].actInv(t.data->oMf[t.feet[f]].translation());
        t.jacobian.setZero();
        // LOCAL_WORLD_ALIGNED keeps the foot origin but rotates axes to world.
        // WORLD would also shift the spatial origin, changing wrench/Jacobian
        // pairing. Pinocchio returns linear rows before angular rows.
        pinocchio::getFrameJacobian(t.model,*t.data,t.feet[f],pinocchio::LOCAL_WORLD_ALIGNED,t.jacobian);
        for(int j=0;j<18;++j) out.J.block<3,1>(3*f,j)=t.jacobian.block<3,1>(0,t.permutation[j]);
        // Deliberately spatial acceleration, matching pinned BARD and its
        // Pinocchio adapter. Do not substitute classical acceleration here.
        out.foot_bias.segment<3>(3*f)=pinocchio::getFrameAcceleration(t.model,*t.data,t.feet[f],pinocchio::LOCAL_WORLD_ALIGNED).linear();
    }
    t.jacobian.setZero();
    // Keep all six base rows: Jb^T pairs world force AND moment about this exact
    // origin with generalized forces. A decoder moment requires no lever-arm shift.
    pinocchio::getFrameJacobian(t.model,*t.data,t.base,pinocchio::LOCAL_WORLD_ALIGNED,t.jacobian);
    for(int j=0;j<18;++j) out.Jb.col(j)=t.jacobian.col(t.permutation[j]);
}
}
