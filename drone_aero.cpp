#include "drone_aero.h"

#include "drone_controller.h"
#include "drone_dynamics.h"

#include <cmath>
#include <limits>

namespace Aero {

DroneAero::DroneAero(const std::string& yaml_file) {
    load_parameters(yaml_file);
    input_history_.fill(Inputs{});
}

DroneAero::Inputs& DroneAero::input_at(const TimeLevel level) { return input_history_[idx(level)]; }

const DroneAero::Inputs& DroneAero::input_at(const TimeLevel level) const { return input_history_[idx(level)]; }

DroneAero::Outputs& DroneAero::outputs() { return outputs_; }

const DroneAero::Outputs& DroneAero::outputs() const { return outputs_; }

void DroneAero::set_inputs(const Inputs& input_np1) {
    input_history_[idx(TimeLevel::NP1)] = input_np1;
}

DroneAero::Inputs DroneAero::predict_inputs() {
    const auto& nm2 = input_history_[idx(TimeLevel::NM2)];
    const auto& nm1 = input_history_[idx(TimeLevel::NM1)];
    const auto& n = input_history_[idx(TimeLevel::N)];

    Inputs predicted{};
    predicted.pos = predict_array3(nm2.pos, nm1.pos, n.pos);
    predicted.vel = predict_array3(nm2.vel, nm1.vel, n.vel);
    predicted.q = predict_array4(nm2.q, nm1.q, n.q);
    predicted.omega = predict_array3(nm2.omega, nm1.omega, n.omega);
    predicted.rotor_omega = predict_array4(nm2.rotor_omega, nm1.rotor_omega, n.rotor_omega);

    set_inputs(predicted);
    return predicted;
}

void DroneAero::step() {
    const auto& in = input_history_[idx(TimeLevel::NP1)];
    
    for (std::size_t i = 0; i < in.rotor_omega.size(); ++i) {
        // Dynamics provides non-negative rotor speed magnitude.
        // Thrust depends on speed magnitude only, while aero torque opposes
        // the rotor spin direction defined by rotor_spin_signs_.
        const auto omega_mag = std::abs(in.rotor_omega[i]);
        outputs_.f_thrust[i] = thrust_from_omega(omega_mag);
        outputs_.tau_aero[i] = -rotor_spin_signs_[i] * torque_from_omega(omega_mag);
    }
    
    outputs_.f_drag = {0.0, 0.0, 0.0};
}

void DroneAero::advance_time_step() {
    input_history_[idx(TimeLevel::NM2)] = input_history_[idx(TimeLevel::NM1)];
    input_history_[idx(TimeLevel::NM1)] = input_history_[idx(TimeLevel::N)];
    input_history_[idx(TimeLevel::N)] = input_history_[idx(TimeLevel::NP1)];
}

std::size_t DroneAero::idx(const TimeLevel level) { return static_cast<std::size_t>(level); }

std::array<double, 3> DroneAero::predict_array3(
    const std::array<double, 3>& nm2,
    const std::array<double, 3>& nm1,
    const std::array<double, 3>& n
) {
    std::array<double, 3> np1{};
    for (std::size_t i = 0; i < np1.size(); ++i) {
        const auto d1 = n[i] - nm1[i];
        const auto d0 = nm1[i] - nm2[i];
        const auto dd = d1 - d0;
        np1[i] = n[i] + d1 + 0.5 * dd;
    }
    return np1;
}

std::array<double, 4> DroneAero::predict_array4(
    const std::array<double, 4>& nm2,
    const std::array<double, 4>& nm1,
    const std::array<double, 4>& n
) {
    std::array<double, 4> np1{};
    for (std::size_t i = 0; i < np1.size(); ++i) {
        const auto d1 = n[i] - nm1[i];
        const auto d0 = nm1[i] - nm2[i];
        const auto dd = d1 - d0;
        np1[i] = n[i] + d1 + 0.5 * dd;
    }
    return np1;
}

double DroneAero::thrust_from_omega(const double omega) const {
    const auto x = omega / sigma_;
    return -0.23 * x * x * x + 0.562 * x * x - 0.043 * x;
}

double DroneAero::torque_from_omega(const double omega) const {
    const auto x = omega / sigma_;
    return 1e-4 * (-3.4 * x * x * x + 8.7 * x * x + 2.9 * x);
}

void DroneAero::load_parameters(const std::string& yaml_file) {
    try {
        const auto cfg = YAML::LoadFile(yaml_file);
        sigma_ = cfg["controller_aero_sigma"] ? cfg["controller_aero_sigma"].as<double>() : 2.9e3;
    } catch (const std::exception&) {
        sigma_ = 2.9e3;
    }
}

}  // namespace Aero