#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>



namespace Control {

struct Inputs {
    std::array<double, 3> pos{};
    std::array<double, 3> vel{};
    std::array<double, 4> q{};
    std::array<double, 3> omega{};
    std::array<double, 4> rotor_omega{};
};

struct Outputs {
    std::array<double, 4> tau_control{};
};

class DroneController {
public:
    enum class TimeLevel : std::size_t { NM2 = 0, NM1 = 1, N = 2, NP1 = 3 };
    using Inputs = Control::Inputs;
    using Outputs = Control::Outputs;

    struct State {
        std::size_t current_wp_idx{0};
        std::array<double, 3> target_pos{};
        std::array<double, 3> acc_des{};
        std::array<double, 4> q_des{};
        std::array<double, 3> moments_des{};
        std::array<double, 4> desired_omega{};
        std::array<double, 4> tau_control{};
    };

    explicit DroneController(const std::string& yaml_file);

    Inputs& input_at(const TimeLevel level);
    const Inputs& input_at(const TimeLevel level) const;

    State& state_at(const TimeLevel level);
    const State& state_at(const TimeLevel level) const;
    Outputs& outputs();
    const Outputs& outputs() const;

    void set_inputs(const Inputs& input_np1);
    Inputs predict_inputs();
    void step();
    void advance_timestep();

private:
    static std::size_t idx(const TimeLevel level);
    static double clamp(const double v, const double lo, const double hi);
    static std::array<double, 3> add3(const std::array<double, 3>& a, const std::array<double, 3>& b);
    static std::array<double, 3> sub3(const std::array<double, 3>& a, const std::array<double, 3>& b);
    static std::array<double, 3> mul3(const double s, const std::array<double, 3>& a);
    static std::array<double, 3> hadamard3(const std::array<double, 3>& a, const std::array<double, 3>& b);
    static std::array<double, 3> predict_array3(
        const std::array<double, 3>& nm2,
        const std::array<double, 3>& nm1,
        const std::array<double, 3>& n
    );
    static std::array<double, 4> normalize_quaternion(const std::array<double, 4>& q_in);
    static std::array<double, 4> quaternion_conjugate(const std::array<double, 4>& q);
    static std::array<double, 4> quaternion_multiply(const std::array<double, 4>& a, const std::array<double, 4>& b);
    static std::array<double, 3> quaternion_error_vector(std::array<double, 4> q_error);
    static std::array<double, 4> predict_array4(
        const std::array<double, 4>& nm2,
        const std::array<double, 4>& nm1,
        const std::array<double, 4>& n
    );
    static std::array<double, 4> desired_quaternion_from_acceleration(const std::array<double, 3>& acc_des, const double yaw_des);
    static std::array<double, 3> cross3(const std::array<double, 3>& a, const std::array<double, 3>& b);
    static double norm3(const std::array<double, 3>& a);
    static std::array<double, 3> normalize3(const std::array<double, 3>& a);
    static std::array<double, 4> rotation_matrix_to_quaternion(const std::array<double, 9>& r);
    static std::array<double, 3> read_array3(const YAML::Node& cfg, const std::string& key);
    static std::array<double, 4> read_array4(const YAML::Node& cfg, const std::string& key);
    static std::vector<std::array<double, 3>> read_waypoints(const YAML::Node& cfg);
    double aero_thrust_from_omega(const double omega) const;
    double aero_torque_from_omega(const double omega) const;
    double daero_thrust_domega(const double omega) const;
    double daero_torque_domega(const double omega) const;
    double solve_omega_from_thrust(const double thrust_des, const double omega_hint) const;
    void load_from_yaml(const std::string& yaml_file);
    void update_target(const std::array<double, 3>& current_pos, std::size_t& wp_idx, std::array<double, 3>& target_pos) const;

    static constexpr double kPi = 3.14159265358979323846;

    double dt_{};
    std::vector<std::array<double, 3>> waypoints_{};
    double wp_threshold_{};

    double mass_{};
    std::array<double, 3> inertia_{};
    double g_{};
    double l_{};

    double aero_sigma_{};
    double motor_time_constant_{};
    double rotor_inertia_{};
    std::array<double, 4> rotor_spin_signs_{{1.0, -1.0, 1.0, -1.0}};

    // Legacy quadratic model coefficients retained for fallback compatibility.
    double k_f_{};
    double k_m_{};

    std::array<double, 3> kp_pos_{};
    std::array<double, 3> kd_pos_{};
    std::array<double, 3> kp_att_{};
    std::array<double, 3> kp_rate_{};

    double max_tilt_rad_{};
    double max_omega_{};
    double min_omega_{};

    Outputs outputs_{};

    std::array<Inputs, 4> input_history_{};
    std::array<State, 4> state_history_{};
};

}  // namespace Control
