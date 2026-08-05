#include "drone_dynamics.h"

#include "drone_aero.h"
#include "drone_controller.h"

#include <cmath>
#include <iostream>
#include <limits>

namespace Dynamics {

DroneDynamics::DroneDynamics(const std::string& yaml_file)
    : parameters_(true, 10UL, 0.002, 0.9, 1e-5, 1e-3) {
    load_parameters(yaml_file);

    input_history_.fill(Inputs{});

    x_dot_dbody_ = omega_dbody_.cross(x_dbody_);

    auto dbody_node_id =
        model_.AddNode()
            .SetPosition(x_dbody_[0], x_dbody_[1], x_dbody_[2], 1., 0., 0., 0.)
            .SetVelocity(x_dot_dbody_[0], x_dot_dbody_[1], x_dot_dbody_[2], omega_dbody_[0], omega_dbody_[1], omega_dbody_[2])
            .SetAcceleration(
                x_ddot_dbody_[0], x_ddot_dbody_[1], x_ddot_dbody_[2], omega_dot_dbody_[0], omega_dot_dbody_[1], omega_dot_dbody_[2]
            )
            .Build();

    auto rotor1_node_id = model_.AddNode().SetPosition(x_dbody_[0] - 0.5 * l_, x_dbody_[1] + 0.5 * l_, x_dbody_[2], 1., 0., 0., 0.).Build();
    auto rotor2_node_id = model_.AddNode().SetPosition(x_dbody_[0] + 0.5 * l_, x_dbody_[1] + 0.5 * l_, x_dbody_[2], 1., 0., 0., 0.).Build();
    auto rotor3_node_id = model_.AddNode().SetPosition(x_dbody_[0] + 0.5 * l_, x_dbody_[1] - 0.5 * l_, x_dbody_[2], 1., 0., 0., 0.).Build();
    auto rotor4_node_id = model_.AddNode().SetPosition(x_dbody_[0] - 0.5 * l_, x_dbody_[1] - 0.5 * l_, x_dbody_[2], 1., 0., 0., 0.).Build();

    model_.AddMassElement(
        dbody_node_id, {{
                            {mass_dbody_, 0., 0., 0., 0., 0.},
                            {0., mass_dbody_, 0., 0., 0., 0.},
                            {0., 0., mass_dbody_, 0., 0., 0.},
                            {0., 0., 0., inertia_dbody_[0], 0., 0.},
                            {0., 0., 0., 0., inertia_dbody_[1], 0.},
                            {0., 0., 0., 0., 0., inertia_dbody_[2]},
                        }}
    );

    model_.AddMassElement(
        rotor1_node_id, {{
                             {mass_rotor_, 0., 0., 0., 0., 0.},
                             {0., mass_rotor_, 0., 0., 0., 0.},
                             {0., 0., mass_rotor_, 0., 0., 0.},
                             {0., 0., 0., inertia_rotor_[0], 0., 0.},
                             {0., 0., 0., 0., inertia_rotor_[1], 0.},
                             {0., 0., 0., 0., 0., inertia_rotor_[2]},
                         }}
    );

    model_.AddMassElement(
        rotor2_node_id, {{
                             {mass_rotor_, 0., 0., 0., 0., 0.},
                             {0., mass_rotor_, 0., 0., 0., 0.},
                             {0., 0., mass_rotor_, 0., 0., 0.},
                             {0., 0., 0., inertia_rotor_[0], 0., 0.},
                             {0., 0., 0., 0., inertia_rotor_[1], 0.},
                             {0., 0., 0., 0., 0., inertia_rotor_[2]},
                         }}
    );

    model_.AddMassElement(
        rotor3_node_id, {{
                             {mass_rotor_, 0., 0., 0., 0., 0.},
                             {0., mass_rotor_, 0., 0., 0., 0.},
                             {0., 0., mass_rotor_, 0., 0., 0.},
                             {0., 0., 0., inertia_rotor_[0], 0., 0.},
                             {0., 0., 0., 0., inertia_rotor_[1], 0.},
                             {0., 0., 0., 0., 0., inertia_rotor_[2]},
                         }}
    );

    model_.AddMassElement(
        rotor4_node_id, {{
                             {mass_rotor_, 0., 0., 0., 0., 0.},
                             {0., mass_rotor_, 0., 0., 0., 0.},
                             {0., 0., mass_rotor_, 0., 0., 0.},
                             {0., 0., 0., inertia_rotor_[0], 0., 0.},
                             {0., 0., 0., 0., inertia_rotor_[1], 0.},
                             {0., 0., 0., 0., 0., inertia_rotor_[2]},
                         }}
    );

    [[maybe_unused]] auto rotor1_const_id = model_.AddRevoluteJointConstraint(
        std::array{dbody_node_id, rotor1_node_id},
        std::array{0., 0.0, 1.0}, &torque_1_
    );

    [[maybe_unused]] auto rotor2_const_id = model_.AddRevoluteJointConstraint(
        std::array{dbody_node_id, rotor2_node_id},
        std::array{0., 0.0, 1.0}, &torque_2_
    );

    [[maybe_unused]] auto rotor3_const_id = model_.AddRevoluteJointConstraint(
        std::array{dbody_node_id, rotor3_node_id},
        std::array{0., 0.0, 1.0}, &torque_3_
    );

    [[maybe_unused]] auto rotor4_const_id = model_.AddRevoluteJointConstraint(
        std::array{dbody_node_id, rotor4_node_id},
        std::array{0., 0.0, 1.0}, &torque_4_
    );

    model_.SetGravity(0., 0., -9.81);
    system_ = std::make_unique<SystemType>(model_.CreateSystemWithSolver<>());
}

DroneDynamics::Inputs& DroneDynamics::input_at(const TimeLevel level) { return input_history_[idx(level)]; }

const DroneDynamics::Inputs& DroneDynamics::input_at(const TimeLevel level) const { return input_history_[idx(level)]; }

DroneDynamics::Outputs& DroneDynamics::outputs() { return outputs_; }

const DroneDynamics::Outputs& DroneDynamics::outputs() const { return outputs_; }

void DroneDynamics::set_inputs(const Inputs& input_np1) {
    input_history_[idx(TimeLevel::NP1)] = input_np1;

    auto& [state, elements, constraints, solver] = *system_;
    // TODO: This is technically wrong. I need to predict the state at the next time step and use that information to set the forces direction. But this will do for now. 
    auto f = Kokkos::create_mirror_view_and_copy(Kokkos::HostSpace{}, state.f);
    const auto q = Kokkos::create_mirror_view_and_copy(Kokkos::HostSpace{}, state.q);
    
    // Helper lambda to normalize a quaternion in-place
    auto normalize_quat = [](double& w, double& x, double& y, double& z) {
        const auto norm = std::sqrt(w*w + x*x + y*y + z*z);
        if (norm > 1e-12) {
            w /= norm;
            x /= norm;
            y /= norm;
            z /= norm;
        }
    };
    
    // Helper lambda to rotate a vector (0, 0, 1) by a quaternion
    // Computes: v' = q * v * q^*, where v = (0, 0, 1)
    auto rotate_unit_z = [](double qw, double qx, double qy, double qz,
                             double& outx, double& outy, double& outz) {
        // q * (0, 0, 0, 1) = (qw*0 - qx*0 - qy*0 - qz*1,  qw*0 + qx*0 + qy*1 - qz*0,  ...)
        // Simplified: q * (0, 0, 1) = (-qz, qy, qx*0 + qw*1, qz*0 - qy*0 + qw*0 - qx*1)
        // Better: Use formula for rotating (0, 0, 1):
        double qw2 = qw * qw;
        double qx2 = qx * qx;
        double qy2 = qy * qy;
        double qz2 = qz * qz;
        outx = 2.0 * (qx * qz - qw * qy);
        outy = 2.0 * (qy * qz + qw * qx);
        outz = qw2 - qx2 - qy2 + qz2;
    };
    
    // Apply drag force to main body (node 0)
    // For the main body, apply [f_drag[0], f_drag[1], f_drag[2]] to the force input [f(0,0), f(0,1), f(0,2)]
    f(0, 0) = input_np1.f_drag[0];
    f(0, 1) = input_np1.f_drag[1];
    f(0, 2) = input_np1.f_drag[2];
    // No moments on main body from these inputs
    f(0, 3) = 0.0;
    f(0, 4) = 0.0;
    f(0, 5) = 0.0;
    
    // For each rotor (nodes 1-4), apply thrust and aerodynamic torque
    // For each rotor, q(i,3), q(i,4), q(i,5), q(i,6) is a quaternion containing orientation - apply this to (0,0,1) to get the direction of the thrust
    // Since the quaternions are predicted, normalize the quaternion before applying it to (0,0,1)
    for (int i = 0; i < 4; ++i) {
        int node_idx = i + 1;  // Rotor nodes are 1-4, body is 0
        
        // Extract and normalize the rotor's quaternion
        double qw = q(node_idx, 3);
        double qx = q(node_idx, 4);
        double qy = q(node_idx, 5);
        double qz = q(node_idx, 6);
        normalize_quat(qw, qx, qy, qz);
        
        // Rotate the unit z-vector (thrust direction) by this quaternion
        double thrust_dir_x, thrust_dir_y, thrust_dir_z;
        rotate_unit_z(qw, qx, qy, qz, thrust_dir_x, thrust_dir_y, thrust_dir_z);
        
        // For each rotor, multiply the f_thrust[i] in the input_np1 and create the force input
        // Fill the input force array [f(i,0), f(i,1), f(i, 2)] to set the force
        f(node_idx, 0) = input_np1.f_thrust[i] * thrust_dir_x;
        f(node_idx, 1) = input_np1.f_thrust[i] * thrust_dir_y;
        f(node_idx, 2) = input_np1.f_thrust[i] * thrust_dir_z;
        
        // Similarly, multiply tau_aero[i] by the same direction to set the moment [f(i,3), f(i,4), f(i,5)]
        f(node_idx, 3) = input_np1.tau_aero[i] * thrust_dir_x;
        f(node_idx, 4) = input_np1.tau_aero[i] * thrust_dir_y;
        f(node_idx, 5) = input_np1.tau_aero[i] * thrust_dir_z;
    }

    
    // I'm a little puzzled by the control torque setting for Revolute Joint 
    // constraint in FMB. 
    // At the time of creation of the joint constraint, there's a pointer to a torque
    // variable that's specified. However, that's clearly on host. In the 
    // turbine_interface for example, this is stored in turbine.hpp as a variable called
    // torque_control. However, this variable is only ever set by the controller and never
    // seems to be used by any other part of the code to set any forces on the constraints.
    // So, based on this, I'm thinking the constraint has it's own way of transferring
    // this information to device. So I'm just going to set the host variables directly 
    // for now. May be we can check it by getting the constraint force back using the
    // accessors provided?  

    // Set control torques for each rotor's revolute joint
    torque_1_ = input_np1.tau_control[0];
    torque_2_ = input_np1.tau_control[1];
    torque_3_ = input_np1.tau_control[2];
    torque_4_ = input_np1.tau_control[3];

    // Copy modified forces back to device
    Kokkos::deep_copy(state.f, f);
}

DroneDynamics::Inputs DroneDynamics::predict_inputs() {
    const auto& nm2 = input_history_[idx(TimeLevel::NM2)];
    const auto& nm1 = input_history_[idx(TimeLevel::NM1)];
    const auto& n = input_history_[idx(TimeLevel::N)];

    Inputs predicted{};
    predicted.f_thrust = predict_array4(nm2.f_thrust, nm1.f_thrust, n.f_thrust);
    predicted.tau_aero = predict_array4(nm2.tau_aero, nm1.tau_aero, n.tau_aero);
    predicted.tau_control = predict_array4(nm2.tau_control, nm1.tau_control, n.tau_control);
    predicted.f_drag = predict_array<3>(nm2.f_drag, nm1.f_drag, n.f_drag);

    set_inputs(predicted);
    return predicted;
}

void DroneDynamics::advance_time_step() {
    input_history_[idx(TimeLevel::NM2)] = input_history_[idx(TimeLevel::NM1)];
    input_history_[idx(TimeLevel::NM1)] = input_history_[idx(TimeLevel::N)];
    input_history_[idx(TimeLevel::N)] = input_history_[idx(TimeLevel::NP1)];
}

bool DroneDynamics::step() {
    auto& [state, elements, constraints, solver] = *system_;
    auto converged = kynema_fmb::Step(parameters_, solver, elements, state, constraints);

    const auto q = Kokkos::create_mirror_view_and_copy(Kokkos::HostSpace{}, state.q);
    const auto v = Kokkos::create_mirror_view_and_copy(Kokkos::HostSpace{}, state.v);

    for (auto i = 0; i < 3; ++i) {
        outputs_.pos[i] = q(0, i);
        outputs_.vel[i] = v(0, i);
        outputs_.omega[i] = v(0, i+3);
    }
    
    for (auto i = 0; i < 4; ++i) {
        outputs_.q[i] = q(0, i+3);
        outputs_.rotor_omega[i] = std::sqrt(v(i+1, 3) * v(i+1, 3) 
                                    + v(i+1, 4) * v(i+1, 4) 
                                    + v(i+1, 5) * v(i+1, 5));
    }
    
    return converged;
}

void DroneDynamics::print_state(const int i) const {
    const auto& [state, elements, constraints, solver] = *system_;
    (void)elements;
    (void)constraints;
    (void)solver;
    [[maybe_unused]] const auto q = Kokkos::create_mirror_view_and_copy(Kokkos::HostSpace{}, state.q);    

    std::cout << "Time step :" << i << ", body position = " << q(0, 0) << ", "
              << q(0, 1) << ", " << q(0, 2) << ", " << q(0, 3) << ", "
              << q(0, 4) << ", " << q(0, 5) << ", " << q(0, 6) << std::endl;
    std::cout << ", rotor 1 position = " << q(1, 0) << ", " << q(1, 1) << ", "
              << q(1, 2) << ", " << q(1, 3) << ", " << q(1, 4) << ", "
              << q(1, 5) << ", " << q(1, 6) << std::endl;
    std::cout << ", rotor 2 position = " << q(2, 0) << ", " << q(2, 1) << ", "
              << q(2, 2) << ", " << q(2, 3) << ", " << q(2, 4) << ", "
              << q(2, 5) << ", " << q(2, 6) << std::endl;
    std::cout << ", rotor 3 position = " << q(3, 0) << ", " << q(3, 1) << ", "
              << q(3, 2) << ", " << q(3, 3) << ", " << q(3, 4) << ", "
              << q(3, 5) << ", " << q(3, 6) << std::endl;
    std::cout << ", rotor 4 position = " << q(4, 0) << ", " << q(4, 1) << ", "
              << q(4, 2) << ", " << q(4, 3) << ", " << q(4, 4) << ", "
              << q(4, 5) << ", " << q(4, 6) << std::endl;
}

std::size_t DroneDynamics::idx(const TimeLevel level) { return static_cast<std::size_t>(level); }

template <std::size_t N>
std::array<double, N> DroneDynamics::predict_array(
    const std::array<double, N>& nm2,
    const std::array<double, N>& nm1,
    const std::array<double, N>& n
) {
    std::array<double, N> np1{};
    for (std::size_t i = 0; i < N; ++i) {
        const auto d1 = n[i] - nm1[i];
        const auto d0 = nm1[i] - nm2[i];
        const auto dd = d1 - d0;
        np1[i] = n[i] + d1 + 0.5 * dd;
    }
    return np1;
}

std::array<double, 4> DroneDynamics::predict_array4(
    const std::array<double, 4>& nm2,
    const std::array<double, 4>& nm1,
    const std::array<double, 4>& n
) {
    return predict_array<4>(nm2, nm1, n);
}

double DroneDynamics::predict_scalar(const double nm2, const double nm1, const double n) {
    const auto d1 = n - nm1;
    const auto d0 = nm1 - nm2;
    const auto dd = d1 - d0;
    return n + d1 + 0.5 * dd;
}

std::array<double, 3> DroneDynamics::read_array3(const YAML::Node& cfg, const std::string& key) {
    const auto values = cfg[key];
    assert(values && values.IsSequence() && values.size() == 3);
    return {values[0].as<double>(), values[1].as<double>(), values[2].as<double>()};
}

Eigen::Matrix<double, 3, 1> DroneDynamics::read_vec3(const YAML::Node& cfg, const std::string& key) {
    const auto values = read_array3(cfg, key);
    return Eigen::Matrix<double, 3, 1>(values[0], values[1], values[2]);
}

void DroneDynamics::load_parameters(const std::string& yaml_file) {
    const auto cfg = YAML::LoadFile(yaml_file);
    l_ = cfg["l"].as<double>();
    mass_rotor_ = cfg["mass_rotor"].as<double>();
    inertia_rotor_ = read_array3(cfg, "inertia_rotor");
    mass_dbody_ = cfg["mass_dbody"].as<double>();
    inertia_dbody_ = read_array3(cfg, "inertia_dbody");
    x_dbody_ = read_vec3(cfg, "x_dbody");
    omega_dbody_ = read_vec3(cfg, "omega_dbody");
    omega_dot_dbody_ = read_array3(cfg, "omega_dot_dbody");
    x_ddot_dbody_ = read_array3(cfg, "x_ddot_dbody");
}

}  // namespace Dynamics