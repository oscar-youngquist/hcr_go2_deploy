#include "hardpact/core.hpp"
#include <Eigen/Cholesky>
namespace hardpact {
// Dimensions stay fixed for every contact pattern. Swing force columns remain
// allocated, which lets each persistent ProxQP instance retain its workspace.
Problem::Problem(bool recovery) {
    const int n=recovery?36:24, m=recovery?104:92;
    Q=Mat::Zero(n,n); G=physical_G=Mat::Zero(m,n); acceleration_map=Mat::Zero(18,n);
    p=scale=Vec::Zero(n); h=physical_h=row_scale=Vec::Zero(m);
}
namespace {
// First substitute x = D*z, then normalize each inequality by
// max(||G_phys[row]*D||_2, |h_phys[row]|, 1). The RHS participates in scaling:
// large joint-envelope bounds therefore change the meaning of a dual warm
// start even when the corresponding physical coefficients stay unchanged.
void normalize(Problem& p) {
    p.G=p.physical_G*p.scale.asDiagonal();
    for(int i=0;i<p.G.rows();++i) {
        p.row_scale[i]=std::max({p.G.row(i).norm(),std::abs(p.physical_h[i]),1.});
        p.G.row(i)/=p.row_scale[i]; p.h[i]=p.physical_h[i]/p.row_scale[i];
    }
}
}
void assemble(const Settings& s,const Input& in,Problem& p,Problem& r) {
    // Invalidate before touching scratch storage: an early return must never
    // expose matrices left over from an earlier, successfully assembled state.
    p.valid=r.valid=false;
    const auto& m=in.mechanics;
    if(!m.M.allFinite()||!m.h.allFinite()||!m.J.allFinite()||!m.Jb.allFinite()||!m.foot_bias.allFinite()||
       !in.q.allFinite()||!in.qd.allFinite()||!in.nominal.allFinite()||!in.force.allFinite()||!in.wrench.allFinite()||
       !in.kp.allFinite()||!in.kd.allFinite()||!in.contact.allFinite()||!in.orientation.coeffs().allFinite()||
       !in.velocity_body.allFinite()||!in.omega_body.allFinite()||!in.command.allFinite()||
       !in.estimated_velocity_world.allFinite()||!std::isfinite(in.height)) return;
    // A nominal rigid-body mass matrix should be positive definite. Reject
    // nonpositive/tiny pivots and extreme pivot ratios before solving. The
    // ratio is a numerical guard, not an exact matrix condition-number estimate.
    Eigen::LDLT<Eigen::Matrix<double,18,18>> factor(m.M);
    if(factor.info()!=Eigen::Success||factor.vectorD().minCoeff()<1e-10||
       factor.vectorD().maxCoeff()/factor.vectorD().minCoeff()>1e12) return;
    // Dm repeats each learned stance decision over its XYZ force coordinates.
    // Sensor foot forces and simulator contact truth do not decide QP stance.
    V12 mask;
    for(int f=0;f<4;++f) mask.segment<3>(f*3).setConstant(in.contact[f]>=s.threshold?1.:0.);
    // Eliminate acceleration using a single factorization, with x=[tau,tilde_f]:
    // A = solve(M, [S^T, J^T*Dm]), b = solve(M, Jb^T*W-h), a = A*x+b.
    // The bottom 12 rows of S^T select actuated joints; all six floating-base
    // equations remain coupled through the full M. No inverse is constructed.
    Eigen::Matrix<double,18,24> rhs=Eigen::Matrix<double,18,24>::Zero();
    rhs.bottomLeftCorner<12,12>().setIdentity(); rhs.rightCols<12>()=m.J.transpose()*mask.asDiagonal();
    p.acceleration_map=factor.solve(rhs);
    p.acceleration_offset=factor.solve(m.Jb.transpose()*in.wrench-m.h);
    if(!p.acceleration_map.allFinite()||!p.acceleration_offset.allFinite()) return;
    // Build the physical-coordinate quadratic first. For w*||(x-target)/u||^2,
    // the Hessian diagonal is 2*w/u^2 and the linear term is -diagonal*target.
    // Costs sum components (no dimension averaging). Swing reference force is
    // zero but retains positive curvature, so unused force coordinates are tame.
    p.Q.setZero(); p.p.setZero();
    p.Q.diagonal().head<12>().setConstant(2*s.torque_weight/(s.torque_scale*s.torque_scale));
    p.Q.diagonal().tail<12>().setConstant(2*s.force_weight/(s.force_scale*s.force_scale));
    p.p.head<12>()=-p.Q.diagonal().head<12>().cwiseProduct(in.nominal);
    p.p.tail<12>()=-p.Q.diagonal().tail<12>().cwiseProduct(in.force.cwiseProduct(mask));
    // Any weighted residual w*||C*x+e||^2 contributes 2*w*C^T*C and
    // 2*w*C^T*e to the .5*x^T*Q*x+p^T*x objective; its constant is irrelevant.
    const auto add=[&](const auto& C,const auto& e,double weight) {
        p.Q.noalias()+=2*weight*C.transpose()*C;
        p.p.noalias()+=2*weight*C.transpose()*e;
    };
    // Soft stance-foot acceleration objective. Apply Dm to both J and bias so
    // a swing foot contributes no residual. There is no stance equality row.
    const Eigen::Matrix<double,12,18> contactJ=mask.asDiagonal()*m.J;
    const Eigen::Matrix<double,12,24> contactC=contactJ*p.acceleration_map/s.contact_scale;
    const V12 contactE=(contactJ*p.acceleration_offset+m.foot_bias.cwiseProduct(mask))/s.contact_scale;
    add(contactC,contactE,s.contact_weight);
    // Attitude feedback uses a physical tilt vector, z_world cross body_up,
    // expressed in instantaneous yaw-local XY axes. H maps generalized a to
    // angular acceleration in those axes; no Euler-angle second derivatives
    // or derivative of the yaw coordinate transform enters this objective.
    const auto R=in.orientation.toRotationMatrix();
    const auto omega_world=R*in.omega_body;
    const double yaw=std::atan2(R(1,0),R(0,0));
    Eigen::Matrix<double,2,3> yaw_from_world;
    yaw_from_world<<std::cos(yaw),std::sin(yaw),0,-std::sin(yaw),std::cos(yaw),0;
    const Eigen::Vector3d up=R.col(2), tilt=Eigen::Vector3d::UnitZ().cross(up);
    const Eigen::Vector2d desired=-s.attitude_kp*yaw_from_world*tilt-s.attitude_kd*yaw_from_world*omega_world;
    const Eigen::Matrix<double,2,18> H=yaw_from_world*m.Jb.bottomRows<3>();
    const Eigen::Matrix<double,2,24> attitudeC=H*p.acceleration_map/s.attitude_scale;
    const Eigen::Vector2d attitudeE=(H*p.acceleration_offset-desired)/s.attitude_scale;
    add(attitudeC,attitudeE,s.attitude_weight);
    // a[0:3] differentiates body velocity. World transport terms cancel in
    // body vx/vy tracking; only the height objective needs omega_W cross vhat_W.
    const int index[]={0,1,5};
    for(int i=0;i<3;++i) {
        const double units=i<2?s.planar_scale:s.yaw_scale;
        const Eigen::Matrix<double,1,24> C=s.horizon*p.acceleration_map.row(index[i])/units;
        Eigen::Matrix<double,1,1> e;
        e[0]=((i<2?in.velocity_body[i]:in.omega_body[2])+s.horizon*p.acceleration_offset[index[i]]-in.command[i])/units;
        add(C,e,i<2?s.planar_weight:s.yaw_weight);
    }
    // Height uses classical WORLD vertical acceleration. For body-coordinate
    // free-flyer derivatives this adds (omega_W cross vhat_W)_z. The held neural
    // velocity vhat_W is intentional: swapping in fresh KF velocity changes the
    // pinned height objective. External wrench already enters b, exactly once.
    const Eigen::Matrix<double,1,24> heightC=m.Jb.row(2)*p.acceleration_map/s.height_scale;
    Eigen::Matrix<double,1,1> heightE;
    heightE[0]=(m.Jb.row(2).dot(p.acceleration_offset)+omega_world.cross(in.estimated_velocity_world)[2]
        -s.height_kp*(s.height_target-in.height)+s.height_kd*in.estimated_velocity_world[2])/s.height_scale;
    add(heightC,heightE,s.height_weight);
    // Substitute x=D*z in the objective: Qz=D*Qx*D, pz=D*px. Add the
    // checkpoint regularizer in normalized coordinates, after symmetrization.
    // Looping over the triangle avoids a dynamic temporary for Q+Q.transpose().
    p.scale.head<12>().setConstant(s.torque_scale); p.scale.tail<12>().setConstant(s.force_scale);
    for(int i=0;i<24;++i) for(int j=i;j<24;++j) {
        const double value=.5*(p.Q(i,j)+p.Q(j,i))*p.scale[i]*p.scale[j];
        p.Q(i,j)=p.Q(j,i)=value;
    }
    p.Q.diagonal().array()+=s.regularization;
    p.p.array()*=p.scale.array();
    // One-step joint envelope, using H=.005 and the checkpoint's beta=1:
    // qd_H=qd+H*a_j, q_H=q+H*qd+beta*H^2*a_j.
    // Intersect the velocity- and position-derived acceleration intervals.
    // These are derived bounds, not independent acceleration-limit settings;
    // they may be empty when an already-violated joint cannot recover in one H.
    p.lower_acceleration=((-s.vmax-in.qd)/substep).cwiseMax((s.qmin-in.q-substep*in.qd)/(s.beta*substep*substep));
    p.upper_acceleration=((s.vmax-in.qd)/substep).cwiseMin((s.qmax-in.q-substep*in.qd)/(s.beta*substep*substep));
    // Canonical row layout (half-open ranges), kept unchanged for fixtures:
    //   0:12 +tau, 12:24 -tau; 24:36 +a_joint, 36:48 -a_joint;
    //   48:68 five friction rows per foot; 68:80 +tau_H, 80:92 -tau_H.
    // ProxQP solves all canonical inequalities, including coordinate bounds.
    p.physical_G.setZero(); p.physical_h.setZero();
    p.physical_G.topLeftCorner<12,12>().setIdentity(); p.physical_G.block<12,12>(12,0)=-Eigen::Matrix<double,12,12>::Identity();
    p.physical_h.head<12>()=p.physical_h.segment<12>(12)=s.limits;
    p.physical_G.middleRows<12>(24)=p.acceleration_map.bottomRows<12>();
    p.physical_G.middleRows<12>(36)=-p.acceleration_map.bottomRows<12>();
    p.physical_h.segment<12>(24)=p.upper_acceleration-p.acceleration_offset.tail<12>();
    p.physical_h.segment<12>(36)=p.acceleration_offset.tail<12>()-p.lower_acceleration;
    // WORLD-axis square friction pyramid: fz>=0, |fx|<=mu*fz, |fy|<=mu*fz.
    // This is not a circular cone or a terrain-normal cone. A swing block is
    // replaced with 0<=1 rather than a hard zero-force equality; its dynamics
    // columns are masked above, and its physical output is zeroed before certifying.
    Eigen::Matrix<double,5,3> friction;
    friction<<0,0,-1,1,0,-s.friction,-1,0,-s.friction,0,1,-s.friction,0,-1,-s.friction;
    for(int f=0;f<4;++f) {
        p.physical_G.block<5,3>(48+5*f,12+3*f)=mask[3*f]*friction;
        p.physical_h.segment<5>(48+5*f).setConstant(1-mask[3*f]);
    }
    // Predict total torque at H for a held q target and reconstructed FF:
    // tau_H = tau - kp*H*qd - (kp*beta*H^2 + kd*H)*a_joint.
    // This is the physical PD change during a hold, not a torque-rate bound.
    // Endpoint actuator constraints stay hard even in joint-slack recovery.
    const V12 factorPD=in.kp*(s.beta*substep*substep)+in.kd*substep;
    p.physical_G.middleRows<12>(68)=p.physical_G.topRows<12>()-factorPD.asDiagonal()*p.acceleration_map.bottomRows<12>();
    p.physical_G.middleRows<12>(80)=-p.physical_G.middleRows<12>(68);
    const V12 offsetPD=-substep*in.kp.cwiseProduct(in.qd)-factorPD.cwiseProduct(p.acceleration_offset.tail<12>());
    p.physical_h.segment<12>(68)=s.limits-offsetPD; p.physical_h.segment<12>(80)=s.limits+offsetPD;
    normalize(p);
    // Recovery preserves all hard actuator, friction and endpoint rows. Only
    // the same joint acceleration slack enters both sides of each envelope.
    // Physical recovery variables append s_j >= 0 in rad/s^2. The normalized
    // slack variable is s_j/slack_scale, hence the added Hessian is
    // (2*slack_weight+regularization)*I without another division by slack_scale.
    // Copy the already-normalized primary Q unchanged; only new slack curvature
    // is added, so primary regularization is not applied twice.
    r.Q.setZero(); r.Q.topLeftCorner<24,24>()=p.Q;
    r.Q.bottomRightCorner<12,12>().diagonal().setConstant(2*s.slack_weight+s.regularization);
    r.p.setZero(); r.p.head<24>()=p.p;
    r.scale.head<24>()=p.scale; r.scale.tail<12>().setConstant(s.slack_scale);
    r.physical_G.setZero(); r.physical_G.topLeftCorner(92,24)=p.physical_G;
    // The SAME slack coordinate subtracts from both +a_j and -a_j rows.
    // Last 12 rows enforce -s<=0. Recovery cannot relax friction, actuator
    // bounds or endpoint PD torque by placing slack in any of their columns.
    r.physical_G.block<12,12>(24,24)=-Eigen::Matrix<double,12,12>::Identity();
    r.physical_G.block<12,12>(36,24)=-Eigen::Matrix<double,12,12>::Identity();
    r.physical_G.block<12,12>(92,24)=-Eigen::Matrix<double,12,12>::Identity();
    r.physical_h.setZero(); r.physical_h.head(92)=p.physical_h;
    r.acceleration_map.setZero(); r.acceleration_map.leftCols(24)=p.acceleration_map;
    r.acceleration_offset=p.acceleration_offset;
    r.lower_acceleration=p.lower_acceleration; r.upper_acceleration=p.upper_acceleration;
    // Adding slack columns changes row norms. Reusing primary normalized rows
    // would change the recovery problem and invalidate dual warm-start scaling.
    normalize(r);
    // Finite mechanics may produce an empty hard envelope: reject primary but
    // let explicit recovery attempt it. Both stages remain invalid if any of
    // the preceding mechanics/objective construction checks returned early.
    r.valid=p.Q.allFinite()&&p.G.allFinite()&&p.p.allFinite()&&p.h.allFinite();
    p.valid=r.valid&&(p.lower_acceleration.array()<=p.upper_acceleration.array()).all();
}
}
