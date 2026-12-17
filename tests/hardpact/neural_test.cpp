#include "fixtures.hpp"
#include <torch/script.h>
#include <ATen/Parallel.h>
#include <sstream>
using namespace hardpact::test;
int main(int argc,char** argv) try {
    require(argc==2||argc==3,"usage: hardpact_neural_test BUNDLE [REFERENCE_BUNDLE]");
    hardpact::verifyBundle(argv[1]);Fixtures f(argv[1]);
    at::set_num_threads(1);at::set_num_interop_threads(1);torch::InferenceMode guard;
    auto module=torch::jit::load(std::string(argv[1])+"/policy.pt");module.eval();
    const auto& physics_args=module.get_method("physics").function().getSchema().arguments();
    require(physics_args.size()==4||physics_args.size()==5,"unsupported physics argument count");
    const bool physics_with_nominal=physics_args.size()==5;
    // A replacement checkpoint may change weights, but must retain every
    // public schema and all physical scales/defaults used by the native host.
    // Compare actual loaded artifacts, not only their accompanying metadata.
    if(argc==3) {
        hardpact::verifyBundle(argv[2]);
        auto reference=torch::jit::load(std::string(argv[2])+"/policy.pt");
        require(module.get_methods().size()==reference.get_methods().size(),"public method count changed");
        for(const auto& method:reference.get_methods()) {
            auto current=module.find_method(method.name());require(bool(current),"missing method "+method.name());
            auto expected=method.function().getSchema();
            // Only this named v3 extension is permitted. Retain exact schema
            // comparisons for all other methods and all existing arguments.
            if(method.name()=="physics"&&physics_with_nominal) {
                auto args=expected.arguments();
                args.emplace_back("current_nominal_total_nm",c10::TensorType::get());
                expected=expected.cloneWithArguments(std::move(args));
            }
            std::ostringstream a,b;a<<expected;b<<current->function().getSchema();
            require(a.str()==b.str(),"schema changed: "+method.name());
        }
        for(const char* name:{"obs_dim","history_dim"})
            require(module.attr(name).toInt()==reference.attr(name).toInt(),std::string("dimension changed: ")+name);
        for(const char* name:{"epsilon","clip_obs","clip_actions","position_scale","torque_scale","lin_scale","ang_scale","q_scale","v_scale"})
            require(module.attr(name).toDouble()==reference.attr(name).toDouble(),std::string("scale changed: ")+name);
        for(const char* name:{"default_q","grf_scale","wrench_scale","wrench_clip"})
            require(torch::equal(module.attr(name).toTensor(),reference.attr(name).toTensor()),std::string("buffer changed: ")+name);
        std::cout<<"PASS checkpoint API, dimensions, scales and physical buffers match reference\n";
    }
    // Preserve fixture float32 bits and the entire batch shape at the neural
    // boundary; the double-valued mechanics fixture reader is not used here.
    auto tensor=[&](const std::string& name) {
        auto shape=f.index[name]["shape"].as<std::vector<int64_t>>();
        auto out=torch::empty(shape,torch::kFloat32);
        std::ifstream in(f.root+"/"+f.index[name]["file"].as<std::string>(),std::ios::binary);
        in.read(reinterpret_cast<char*>(out.data_ptr<float>()),out.numel()*sizeof(float));return out;
    };
    // Keep the strict 2e-6 absolute/relative export comparison. Count failures
    // while continuing through all outputs and history/frame checks so a known
    // batch-8 CPU decoder discrepancy remains visible, not silently tolerated.
    int failures=0;
    auto check=[&](const std::string& name,torch::Tensor actual) {
        auto expected=tensor(name);
        auto ratio=((actual-expected).abs()/(2e-6+2e-6*expected.abs())).max().item<float>();
        std::cout<<name<<" max_abs="<<(actual-expected).abs().max().item<float>()<<" tolerance_ratio="<<ratio<<'\n';if(!(ratio<=1)) ++failures;
    };
    // Exercise exactly the deployed forward/physics methods at batch sizes 1
    // and 8. No stochastic actor sampling or DACT act_inference path is involved.
    for(const std::string prefix:{"b1_","b8_"}) {
        auto result=module.forward({tensor(prefix+"obs"),tensor(prefix+"history")}).toTuple();
        check(prefix+"action",result->elements()[0].toTensor());check(prefix+"latent",result->elements()[1].toTensor());check(prefix+"explicit",result->elements()[2].toTensor());
        std::vector<torch::jit::IValue> inputs{result->elements()[1],result->elements()[2],tensor(prefix+"previous_executed_total_nm")};
        if(physics_with_nominal) inputs.push_back(tensor(prefix+"current_nominal_total_nm"));
        auto physics=module.get_method("physics")(inputs).toTuple();
        check(prefix+"grf_yaw_n",physics->elements()[0].toTensor());check(prefix+"wrench_yaw_raw",physics->elements()[1].toTensor());check(prefix+"wrench_yaw_qp",physics->elements()[2].toTensor());
        if(physics_with_nominal) {
            inputs.back()=inputs.back().toTensor()+5.f;
            auto changed=module.get_method("physics")(inputs).toTuple();
            require(!torch::equal(changed->elements()[0].toTensor(),physics->elements()[0].toTensor()),"GRF ignores nominal torque");
            require(torch::equal(changed->elements()[1].toTensor(),physics->elements()[1].toTensor()),"nominal torque changed wrench");
        }
    }
    // Extreme velocity proves current clipping and RAW history differ.
    auto zero3=torch::zeros({1,3}),zero12=torch::zeros({1,12});
    auto obs=module.get_method("observation")({zero3,zero3,zero3,zero12,torch::full({1,12},4000.),torch::zeros({1,24})}).toTuple();
    require(obs->elements()[0].toTensor()[0][21].item<float>()==100,"observation clip");
    require(obs->elements()[1].toTensor()[0][21].item<float>()==200,"raw observation");
    auto history=module.get_method("append_history")({torch::zeros({1,1140}),obs->elements()[1]}).toTensor();
    // Newest raw observation is slot 19; velocity starts at offset 21:
    // 19*57+21 = 1104. Older unfilled slots must remain zero.
    require(history[0][1104].item<float>()==200&&history[0][0].item<float>()==0,"history order/zero padding");
    // XYZW +90-degree yaw: +X force AND +X moment become +Y. Moment is
    // rotated about the same base origin, with no force-induced translation.
    auto rotation=torch::tensor({{0.f,0.f,float(std::sqrt(.5)),float(std::sqrt(.5))}});
    auto force=torch::tensor({{{1.f,0.f,0.f},{1.f,0.f,0.f},{1.f,0.f,0.f},{1.f,0.f,0.f}}});
    auto wrench=torch::tensor({{1.f,0.f,0.f,1.f,0.f,0.f}});
    auto world=module.get_method("world_inputs")({rotation,force,wrench}).toTuple();
    require((world->elements()[0].toTensor()-torch::tensor({{{0.f,1.f,0.f},{0.f,1.f,0.f},{0.f,1.f,0.f},{0.f,1.f,0.f}}})).abs().max().item<float>()<2e-6,"yaw GRF rotation");
    require((world->elements()[1].toTensor()-torch::tensor({{0.f,1.f,0.f,0.f,1.f,0.f}})).abs().max().item<float>()<2e-6,"yaw wrench moment rotation");
    require(failures==0,std::to_string(failures)+" neural outputs exceed strict 2e-6 CPU tolerance");
    std::cout<<"PASS neural fixtures/history\n";return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
