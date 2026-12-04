#include "hardpact/core.hpp"
#include <proxsuite/proxqp/dense/dense.hpp>
#include <chrono>
#include <limits>
namespace hardpact {
namespace pq=proxsuite::proxqp;
using Clock=std::chrono::steady_clock;
struct Solver::Impl {
    // Primary and recovery own separate models, factorization workspaces and
    // accepted warm starts. Sharing them would mix 24/36-dimensional primals,
    // 92/104 multipliers and differently normalized joint-envelope rows.
    struct Stage {
        pq::dense::QP<double> qp;
        Mat equality;
        // ProxQP calls its primal "x"; our x buffer stores normalized z.
        // candidate holds physical x=D*z. dual contains canonical normalized
        // inequality multipliers, before ProxQP's internal Ruiz equilibration.
        Vec empty, lower, x, dual, old_rows, old_scale, candidate, residual, product;
        // initialized: a ProxQP model has been installed. valid: an accepted
        // prior candidate plus finite multipliers may seed a later warm start.
        // Neither flag certifies the current Problem or permits stale factors.
        bool initialized=false, valid=false;
        Stage(int n,int rows,pq::DenseBackend backend):qp(n,0,rows,false,pq::HessianType::Dense,backend),
            equality(0,n), empty(0), lower(Vec::Constant(rows,-std::numeric_limits<double>::infinity())),
            x(Vec::Zero(n)),dual(Vec::Zero(rows)),old_rows(Vec::Ones(rows)),old_scale(Vec::Ones(n)),candidate(Vec::Zero(n)),residual(Vec::Zero(rows)),product(Vec::Zero(n)) {
            // ProxQP outer/inner iterations are not cuPIQP IPM iterations.
            // Bound both; retain rollout .001 acceptance regardless of status.
            qp.settings.eps_abs=1e-6; qp.settings.eps_rel=1e-6;
            qp.settings.max_iter=40; qp.settings.max_iter_in=40;
            qp.settings.check_duality_gap=false;
            // Infeasibility must trigger our explicit, joint-only recovery.
            // ProxQP's closest-primal-feasible option would relax a different
            // problem and could undermine hard actuator/friction constraints.
            qp.settings.primal_infeasibility_solving=false;
        }
        bool run(const Settings& s,const Input& in,const Problem& p,bool warm,Result& out) {
            if(!p.valid) {valid=false;return false;}
            // Q and C change every substep. Full update refactorizes and updates
            // Ruiz scaling; cached factors must never survive a matrix change.
            if(!initialized) {qp.init(p.Q,p.p,equality,empty,p.G,lower,p.h,true);initialized=true;}
            else qp.update(p.Q,p.p,equality,empty,p.G,lower,p.h,true);
            // Internal Ruiz scales and the handoff's D/row scales are distinct.
            // solve(x,y,z) accepts warm starts in the model coordinates supplied
            // to init/update, so convert handoff scales here and let ProxQP
            // apply its own freshly updated preconditioner afterward.
            if(warm&&valid) {
                // x_phys=D z, lambda_phys=lambda_normalized/row_scale.
                // Transfer both primal and dual to the NEW normalization.
                x.array()*=old_scale.array()/p.scale.array();
                dual.array()*=p.row_scale.array()/old_rows.array();
                qp.solve(x,empty,dual);
            } else {
                qp.settings.initial_guess=pq::InitialGuessStatus::NO_INITIAL_GUESS;
                qp.solve();
            }
            // Invalidate the old seed before inspecting the new result. NaNs,
            // failed certification or an unusable solve must not be recycled.
            valid=false;
            if(!qp.results.x.allFinite()) return false;
            // Match rollout acceptance ordering: require a finite ORIGINAL
            // solver primal, convert to physical units, clamp actuator torque,
            // mask swing force, then test the MODIFIED candidate. Checking the
            // unconstrained solver output and modifying it afterward is unsafe.
            candidate=qp.results.x.cwiseProduct(p.scale);
            candidate.head<12>()=candidate.head<12>().cwiseMax(-s.limits).cwiseMin(s.limits);
            for(int f=0;f<4;++f) if(in.contact[f]<s.threshold) candidate.segment<3>(12+3*f).setZero();
            x=candidate.cwiseQuotient(p.scale);
            // Canonical G contains every bound and recovery slack row. The
            // largest positive G*z-h is dimensionless because assembly scaled
            // rows; .001 cannot be interpreted as .001 Nm or rad/s^2.
            residual.noalias()=p.G*x;residual-=p.h;
            product.noalias()=p.Q*x;
            out.residual=std::max(0.,residual.maxCoeff());
            out.objective=.5*x.dot(product)+p.p.dot(x);
            // Conventional gap expression |z^T*Q*z+p^T*z+h^T*lambda| for this
            // projected candidate and the returned multipliers. It represents
            // an objective gap near stationarity; projection/solver error can
            // leave a stationarity residual, so treat it as a diagnostic rather
            // than an independent certificate. PPO's gap gate is not imposed.
            out.gap=std::abs(x.dot(product)+p.p.dot(x)+p.h.dot(qp.results.z));
            out.iterations=static_cast<int>(qp.results.info.iter);
            if(!std::isfinite(out.residual)||out.residual>s.feasibility) return false;
            out.torque=candidate.head<12>(); out.force=candidate.segment<12>(12);
            if(candidate.size()==36) out.slack=candidate.tail<12>();
            out.acceleration=p.acceleration_map*candidate+p.acceleration_offset;
            // Finite primal feasibility can be accepted even if multipliers
            // are unusable. In that case return the candidate, report the gap,
            // but disable warm starting rather than adding a rollout gap gate.
            dual=qp.results.z; old_rows=p.row_scale; old_scale=p.scale; valid=dual.allFinite();
            return true;
        }
    };
    Stage primary,recovery;
    bool warm;
    int contacts=-1;
    Impl(int backend,bool use_warm):primary(24,92,choose(backend)),recovery(36,104,choose(backend)),warm(use_warm){}
    static pq::DenseBackend choose(int value) {
        return value==1?pq::DenseBackend::PrimalLDLT:value==2?pq::DenseBackend::PrimalDualLDLT:pq::DenseBackend::Automatic;
    }
};
Solver::Solver(int backend,bool warm):impl_(std::make_unique<Impl>(backend,warm)){}
Solver::~Solver()=default;
// Keep allocated capacity; next Stage::run supplies NO_INITIAL_GUESS and a full
// matrix update. No stale primal/dual seed is trusted after reset.
void Solver::reset() {impl_->primary.valid=impl_->recovery.valid=false;impl_->contacts=-1;}
Result Solver::solve(const Settings& s,const Input& in,const Problem& p,const Problem& r) {
    auto& t=*impl_;
    // Fixed dimensions do not imply fixed active contact geometry. A change
    // in learned stance invalidates both stages' warm-start history; this is
    // deliberately conservative even when only one foot toggles.
    int contacts=0; for(int f=0;f<4;++f) if(in.contact[f]>=s.threshold) contacts|=1<<f;
    if(contacts!=t.contacts) {reset();t.contacts=contacts;}
    // Start with a deterministic bounded actuator fallback. Timing below
    // includes each stage's update, solve, projection and certification work.
    Result out; out.torque=boundedNominal(in.nominal,s.limits);
    auto start=Clock::now();
    bool accepted=t.primary.run(s,in,p,t.warm,out);
    out.primary_us=std::chrono::duration<double,std::micro>(Clock::now()-start).count();
    if(accepted) {out.stage=0;return out;}
    // Recovery is attempted only after primary rejection. It retains hard
    // torque/endpoint/friction rows while softening the joint envelope alone.
    start=Clock::now(); accepted=t.recovery.run(s,in,r,t.warm,out);
    out.recovery_us=std::chrono::duration<double,std::micro>(Clock::now()-start).count();
    if(accepted) {out.stage=1;return out;}
    // Neither stage certified a candidate. Force/acceleration/slack zeros are
    // diagnostic placeholders, not claims about measured contact or motion.
    // execute() sends this fallback unblended with the original nominal target.
    out.stage=2; out.torque=boundedNominal(in.nominal,s.limits);
    out.force.setZero();out.slack.setZero();out.acceleration.setZero();
    return out;
}
}
