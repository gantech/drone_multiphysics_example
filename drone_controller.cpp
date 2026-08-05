#include <cassert>
#include "drone_controller.h"

#include "drone_aero.h"
#include "drone_dynamics.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace Control {

DroneController::DroneController(const std::string& yaml_file) {
    load_from_yaml(yaml_file);
    state_history_.fill(State{});
    input_history_.fill(Inputs{});
    for (auto& input : input_history_) {
        input.q = {1.0, 0.0, 0.0, 0.0};
    }
    if (!waypoints_.empty()) {
        for (auto& s : state_history_) {
            s.target_pos = waypoints_.front();
        }
    }
}

DroneController::Inputs& DroneController::input_at(const TimeLevel level) { return input_history_[idx(level)]; }

const DroneController::Inputs& DroneController::input_at(const TimeLevel level) const { return input_history_[idx(level)]; }

DroneController::State& DroneController::state_at(const TimeLevel level) { return state_history_[idx(level)]; }

const DroneController::State& DroneController::state_at(const TimeLevel level) const { return state_history_[idx(level)]; }

DroneController::Outputs& DroneController::outputs() { return outputs_; }

const DroneController::Outputs& DroneController::outputs() const { return outputs_; }

void DroneController::set_inputs(const Inputs& input_np1) {
    input_history_[idx(TimeLevel::NP1)] = input_np1;
}

DroneController::Inputs DroneController::predict_inputs() {
    const auto& nm2 = input_history_[idx(TimeLevel::NM2)];
    const auto& nm1 = input_history_[idx(TimeLevel::NM1)];
    const auto& n = input_history_[idx(TimeLevel::N)];

    Inputs predicted{};
    predicted.pos = predict_array3(nm2.pos, nm1.pos, n.pos);
    predicted.vel = predict_array3(nm2.vel, nm1.vel, n.vel);
    predicted.q = normalize_quaternion(predict_array4(nm2.q, nm1.q, n.q));
    predicted.omega = predict_array3(nm2.omega, nm1.omega, n.omega);
    predicted.rotor_omega = predict_array4(nm2.rotor_omega, nm1.rotor_omega, n.rotor_omega);

    set_inputs(predicted);
    return predicted;
}

void DroneController::step() {
    const auto& in = input_history_[idx(TimeLevel::NP1)];
    auto next = state_history_[idx(TimeLevel::N)];
    update_target(in.pos, next.current_wp_idx, next.target_pos);

    const auto pos_error = sub3(next.target_pos, in.pos);
    const auto vel_error = mul3(-1.0, in.vel);
    next.acc_des = add3(hadamard3(kp_pos_, pos_error), hadamard3(kd_pos_, vel_error));
    next.acc_des[2] += g_;

    auto acc_cmd = next.acc_des;
    acc_cmd[2] = std::max(acc_cmd[2], 1e-3);
    const auto lat_acc = std::sqrt(acc_cmd[0] * acc_cmd[0] + acc_cmd[1] * acc_cmd[1]);
    const auto max_lat_acc = acc_cmd[2] * std::tan(max_tilt_rad_);
    if (lat_acc > max_lat_acc && lat_acc > 1e-12) {
        const auto scale = max_lat_acc / lat_acc;
        acc_cmd[0] *= scale;
        acc_cmd[1] *= scale;
    }

    const auto q_current = normalize_quaternion(in.q);
    auto thrust_des = mass_ * acc_cmd[2];
    if (thrust_des < 0.1) {
        thrust_des = 0.1;
    }

    const auto q_des = desired_quaternion_from_acceleration(acc_cmd, 0.0);
    next.q_des = q_des;

    const auto q_error = quaternion_multiply(q_des, quaternion_conjugate(q_current));
    const auto attitude_error = quaternion_error_vector(q_error);
    const auto omega_des = hadamard3(kp_att_, attitude_error);

    const auto rate_error = sub3(omega_des, in.omega);
    auto moments_des = hadamard3(kp_rate_, rate_error);
    moments_des[0] *= inertia_[0];
    moments_des[1] *= inertia_[1];
    moments_des[2] *= inertia_[2];
    next.moments_des = moments_des;

    auto yaw_ratio = 0.0;
    for (std::size_t i = 0; i < in.rotor_omega.size(); ++i) {
        const auto omega_i = clamp(in.rotor_omega[i], min_omega_, max_omega_);
        const auto d_f = daero_thrust_domega(omega_i);
        const auto d_tau = daero_torque_domega(omega_i);
        if (std::abs(d_f) > 1e-12) {
            yaw_ratio += d_tau / d_f;
        }
    }
    yaw_ratio /= static_cast<double>(in.rotor_omega.size());
    if (!std::isfinite(yaw_ratio) || yaw_ratio <= 0.0) {
        yaw_ratio = (k_f_ > 0.0) ? (k_m_ / k_f_) : 1e-6;
    }

    const auto f_t = thrust_des / 4.0;
    const auto f_x = moments_des[0] / l_;
    const auto f_y = moments_des[1] / l_;
    const auto f_z = moments_des[2] / (4.0 * yaw_ratio);

    std::array<double, 4> motor_forces{
        f_t + f_x + f_y + f_z,
        f_t + f_x - f_y - f_z,
        f_t - f_x - f_y + f_z,
        f_t - f_x + f_y - f_z,
    };

    for (auto& f : motor_forces) {
        if (f < 0.0) {
            f = 0.0;
        }
    }

    for (std::size_t i = 0; i < next.desired_omega.size(); ++i) {
        next.desired_omega[i] = solve_omega_from_thrust(motor_forces[i], in.rotor_omega[i]);
        next.tau_control[i] = aero_torque_from_omega(next.desired_omega[i]) + rotor_inertia_ * ((next.desired_omega[i] - in.rotor_omega[i]) / motor_time_constant_);
    }
    
    outputs_.tau_control = next.tau_control;

    state_history_[idx(TimeLevel::NP1)] = next;
}

void DroneController::advance_timestep() {
    input_history_[idx(TimeLevel::NM2)] = input_history_[idx(TimeLevel::NM1)];
    input_history_[idx(TimeLevel::NM1)] = input_history_[idx(TimeLevel::N)];
    input_history_[idx(TimeLevel::N)] = input_history_[idx(TimeLevel::NP1)];

    state_history_[idx(TimeLevel::NM2)] = state_history_[idx(TimeLevel::NM1)];
    state_history_[idx(TimeLevel::NM1)] = state_history_[idx(TimeLevel::N)];
    state_history_[idx(TimeLevel::N)] = state_history_[idx(TimeLevel::NP1)];
}

std::size_t DroneController::idx(const TimeLevel level) { return static_cast<std::size_t>(level); }

double DroneController::clamp(const double v, const double lo, const double hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

std::array<double, 3> DroneController::add3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

std::array<double, 3> DroneController::sub3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

std::array<double, 3> DroneController::mul3(const double s, const std::array<double, 3>& a) {
    return {s * a[0], s * a[1], s * a[2]};
}

std::array<double, 3> DroneController::hadamard3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
    return {a[0] * b[0], a[1] * b[1], a[2] * b[2]};
}

std::array<double, 3> DroneController::predict_array3(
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

std::array<double, 4> DroneController::normalize_quaternion(const std::array<double, 4>& q_in) {
    const auto norm = std::sqrt(q_in[0] * q_in[0] + q_in[1] * q_in[1] + q_in[2] * q_in[2] + q_in[3] * q_in[3]);
    assert(norm > 0.0);
    return {q_in[0] / norm, q_in[1] / norm, q_in[2] / norm, q_in[3] / norm};
}

std::array<double, 4> DroneController::quaternion_conjugate(const std::array<double, 4>& q) {
    return {q[0], -q[1], -q[2], -q[3]};
}

std::array<double, 4> DroneController::quaternion_multiply(const std::array<double, 4>& a, const std::array<double, 4>& b) {
    return {
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    };
}

std::array<double, 3> DroneController::quaternion_error_vector(std::array<double, 4> q_error) {
    if (q_error[0] < 0.0) {
        for (auto& value : q_error) {
            value = -value;
        }
    }
    return {2.0 * q_error[1], 2.0 * q_error[2], 2.0 * q_error[3]};
}

std::array<double, 4> DroneController::predict_array4(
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

std::array<double, 4> DroneController::desired_quaternion_from_acceleration(const std::array<double, 3>& acc_des, const double yaw_des) {
    auto b3_des = normalize3(acc_des);
    auto x_c = std::array<double, 3>{std::cos(yaw_des), std::sin(yaw_des), 0.0};
    auto b2_des = cross3(b3_des, x_c);
    if (norm3(b2_des) < 1e-12) {
        x_c = {0.0, 1.0, 0.0};
        b2_des = cross3(b3_des, x_c);
    }
    b2_des = normalize3(b2_des);
    const auto b1_des = cross3(b2_des, b3_des);

    const std::array<double, 9> r{
        b1_des[0], b2_des[0], b3_des[0],
        b1_des[1], b2_des[1], b3_des[1],
        b1_des[2], b2_des[2], b3_des[2],
    };

    return normalize_quaternion(rotation_matrix_to_quaternion(r));
}

std::array<double, 3> DroneController::cross3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
    return {
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    };
}

double DroneController::norm3(const std::array<double, 3>& a) {
    return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
}

std::array<double, 3> DroneController::normalize3(const std::array<double, 3>& a) {
    const auto n = norm3(a);
    assert(n > 0.0);
    return {a[0] / n, a[1] / n, a[2] / n};
}

std::array<double, 4> DroneController::rotation_matrix_to_quaternion(const std::array<double, 9>& r) {
    const auto trace = r[0] + r[4] + r[8];
    std::array<double, 4> q{};
    if (trace > 0.0) {
        const auto s = std::sqrt(trace + 1.0) * 2.0;
        q[0] = 0.25 * s;
        q[1] = (r[7] - r[5]) / s;
        q[2] = (r[2] - r[6]) / s;
        q[3] = (r[3] - r[1]) / s;
    } else if ((r[0] > r[4]) && (r[0] > r[8])) {
        const auto s = std::sqrt(1.0 + r[0] - r[4] - r[8]) * 2.0;
        q[0] = (r[7] - r[5]) / s;
        q[1] = 0.25 * s;
        q[2] = (r[1] + r[3]) / s;
        q[3] = (r[2] + r[6]) / s;
    } else if (r[4] > r[8]) {
        const auto s = std::sqrt(1.0 + r[4] - r[0] - r[8]) * 2.0;
        q[0] = (r[2] - r[6]) / s;
        q[1] = (r[1] + r[3]) / s;
        q[2] = 0.25 * s;
        q[3] = (r[5] + r[7]) / s;
    } else {
        const auto s = std::sqrt(1.0 + r[8] - r[0] - r[4]) * 2.0;
        q[0] = (r[3] - r[1]) / s;
        q[1] = (r[2] + r[6]) / s;
        q[2] = (r[5] + r[7]) / s;
        q[3] = 0.25 * s;
    }
    return q;
}

std::array<double, 3> DroneController::read_array3(const YAML::Node& cfg, const std::string& key) {
    const auto values = cfg[key];
    assert(values && values.IsSequence() && values.size() == 3);
    return {values[0].as<double>(), values[1].as<double>(), values[2].as<double>()};
}

std::array<double, 4> DroneController::read_array4(const YAML::Node& cfg, const std::string& key) {
    const auto values = cfg[key];
    assert(values && values.IsSequence() && values.size() == 4);
    return {values[0].as<double>(), values[1].as<double>(), values[2].as<double>(), values[3].as<double>()};
}

std::vector<std::array<double, 3>> DroneController::read_waypoints(const YAML::Node& cfg) {
    std::vector<std::array<double, 3>> points;
    const auto waypoints = cfg["waypoints"];
    assert(waypoints && waypoints.IsSequence() && waypoints.size() > 0);
    points.reserve(waypoints.size());
    for (const auto& wp : waypoints) {
        assert(wp.IsSequence() && wp.size() == 3);
        points.push_back({wp[0].as<double>(), wp[1].as<double>(), wp[2].as<double>()});
    }
    return points;
}

double DroneController::aero_thrust_from_omega(const double omega) const {
    const auto x = omega / aero_sigma_;
    return (-0.23 * x * x * x) + (0.562 * x * x) - (0.043 * x);
}

double DroneController::aero_torque_from_omega(const double omega) const {
    const auto x = omega / aero_sigma_;
    return 1e-4 * ((-3.4 * x * x * x) + (8.7 * x * x) + (2.9 * x));
}

double DroneController::daero_thrust_domega(const double omega) const {
    const auto x = omega / aero_sigma_;
    return ((-0.69 * x * x) + (1.124 * x) - 0.043) / aero_sigma_;
}

double DroneController::daero_torque_domega(const double omega) const {
    const auto x = omega / aero_sigma_;
    return 1e-4 * ((-10.2 * x * x) + (17.4 * x) + 2.9) / aero_sigma_;
}

double DroneController::solve_omega_from_thrust(const double thrust_des, const double omega_hint) const {
    if (thrust_des <= 0.0) {
        return min_omega_;
    }

    // Start from a better initial guess: use hint if nonzero, otherwise try middle of the range
    auto omega = (omega_hint > 100.0) ? omega_hint : (max_omega_ * 0.5);
    omega = clamp(omega, min_omega_, max_omega_);
    
    for (int iter = 0; iter < 24; ++iter) {
        const auto f = aero_thrust_from_omega(omega) - thrust_des;
        if (std::abs(f) < 1e-8) {
            return omega;
        }
        const auto df = daero_thrust_domega(omega);
        if (std::abs(df) < 1e-12) {
            break;
        }
        const auto omega_next = clamp(omega - f / df, min_omega_, max_omega_);
        if (std::abs(omega_next - omega) < 1e-8) {
            return omega_next;
        }
        omega = omega_next;
    }

    // Fallback: grid search if Newton-Raphson doesn't converge
    auto best = min_omega_;
    auto best_err = std::abs(aero_thrust_from_omega(best) - thrust_des);
    constexpr int n_samples = 128;
    for (int i = 1; i <= n_samples; ++i) {
        const auto alpha = static_cast<double>(i) / static_cast<double>(n_samples);
        const auto candidate = min_omega_ + alpha * (max_omega_ - min_omega_);
        const auto err = std::abs(aero_thrust_from_omega(candidate) - thrust_des);
        if (err < best_err) {
            best = candidate;
            best_err = err;
        }
    }
    return best;
}

void DroneController::load_from_yaml(const std::string& yaml_file) {
    const auto cfg = YAML::LoadFile(yaml_file);

    dt_ = cfg["controller_dt"] ? cfg["controller_dt"].as<double>() : cfg["step_size"].as<double>();
    waypoints_ = read_waypoints(cfg);
    wp_threshold_ = cfg["wp_threshold"].as<double>();

    l_ = cfg["l"].as<double>();

    mass_ = cfg["mass_dbody"].as<double>() + (4.0 * cfg["mass_rotor"].as<double>());
    inertia_ = read_array3(cfg, "inertia_dbody");

    g_ = cfg["controller_gravity"].as<double>();

    aero_sigma_ = cfg["controller_aero_sigma"] ? cfg["controller_aero_sigma"].as<double>() : 2.9e3;
    motor_time_constant_ = cfg["controller_motor_time_constant"] ? cfg["controller_motor_time_constant"].as<double>() : 0.05;
    const auto inertia_rotor = read_array3(cfg, "inertia_rotor");
    rotor_inertia_ = inertia_rotor[2];

    k_f_ = cfg["controller_kF"] ? cfg["controller_kF"].as<double>() : 1.5e-6;
    k_m_ = cfg["controller_kM"] ? cfg["controller_kM"].as<double>() : 3.0e-8;

    kp_pos_ = read_array3(cfg, "controller_kp_pos");
    kd_pos_ = read_array3(cfg, "controller_kd_pos");
    kp_att_ = read_array3(cfg, "controller_kp_att");
    kp_rate_ = read_array3(cfg, "controller_kp_rate");

    max_tilt_rad_ = cfg["controller_max_tilt_deg"].as<double>() * kPi / 180.0;
    max_omega_ = cfg["controller_max_omega"] ? cfg["controller_max_omega"].as<double>() : cfg["controller_max_rpm"].as<double>();
    min_omega_ = cfg["controller_min_omega"] ? cfg["controller_min_omega"].as<double>() : cfg["controller_min_rpm"].as<double>();

    const auto omega0 = cfg["controller_initial_omega"] ? read_array4(cfg, "controller_initial_omega") : read_array4(cfg, "controller_initial_rpm");
    for (auto& in : input_history_) {
        in.rotor_omega = omega0;
    }
}

void DroneController::update_target(const std::array<double, 3>& current_pos, std::size_t& wp_idx, std::array<double, 3>& target_pos) const {
    if (wp_idx < waypoints_.size()) {
        target_pos = waypoints_[wp_idx];
        const auto delta = sub3(target_pos, current_pos);
        const auto dist = std::sqrt(delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]);
        if (dist < wp_threshold_) {
            ++wp_idx;
            if (wp_idx < waypoints_.size()) {
                target_pos = waypoints_[wp_idx];
            }
        }
    } else {
        target_pos = waypoints_.back();
    }
}

}  // namespace Control
