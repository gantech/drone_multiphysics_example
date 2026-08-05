#pragma once

#include <array>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>

#include <Eigen/Dense>
#include <Kokkos_Core.hpp>
#include <model/model.hpp>
#include <step/step.hpp>
#include <yaml-cpp/yaml.h>

namespace Dynamics {

struct Inputs {
    std::array<double, 4> f_thrust{};
    std::array<double, 4> tau_aero{};
    std::array<double, 4> tau_control{};
    std::array<double, 3> f_drag{};
};

struct Outputs {
    std::array<double, 3> pos{};
    std::array<double, 3> vel{};
    std::array<double, 4> q{};
    std::array<double, 3> omega{};
    std::array<double, 4> rotor_omega{};
};

class DroneDynamics {
public:
    enum class TimeLevel : std::size_t { NM2 = 0, NM1 = 1, N = 2, NP1 = 3 };
    using Inputs = Dynamics::Inputs;
    using Outputs = Dynamics::Outputs;
    
    explicit DroneDynamics(const std::string& yaml_file);

    Inputs& input_at(const TimeLevel level);
    const Inputs& input_at(const TimeLevel level) const;
    Outputs& outputs();
    const Outputs& outputs() const;

    void set_inputs(const Inputs& input_np1);
    Inputs predict_inputs();
    void advance_time_step();
    bool step();
    void print_state(const int i) const;

private:
    using SystemType = decltype(std::declval<kynema_fmb::Model&>().CreateSystemWithSolver<>());

    static std::size_t idx(const TimeLevel level);

    template <std::size_t N>
    static std::array<double, N> predict_array(
        const std::array<double, N>& nm2,
        const std::array<double, N>& nm1,
        const std::array<double, N>& n
    );

    static std::array<double, 4> predict_array4(
        const std::array<double, 4>& nm2,
        const std::array<double, 4>& nm1,
        const std::array<double, 4>& n
    );

    static double predict_scalar(const double nm2, const double nm1, const double n);
    static std::array<double, 3> read_array3(const YAML::Node& cfg, const std::string& key);
    static Eigen::Matrix<double, 3, 1> read_vec3(const YAML::Node& cfg, const std::string& key);
    void load_parameters(const std::string& yaml_file);

    double l_{};
    double mass_rotor_{};
    std::array<double, 3> inertia_rotor_{};
    double mass_dbody_{};
    std::array<double, 3> inertia_dbody_{};
    Eigen::Matrix<double, 3, 1> x_dbody_{};
    Eigen::Matrix<double, 3, 1> omega_dbody_{};
    Eigen::Matrix<double, 3, 1> x_dot_dbody_{};
    std::array<double, 3> omega_dot_dbody_{};
    std::array<double, 3> x_ddot_dbody_{};

    double torque_1_{-1.0e-4};
    double torque_2_{1.1e-3};
    double torque_3_{-1.0e-4};
    double torque_4_{1.1e-3};

    kynema_fmb::Model model_{};
    std::unique_ptr<SystemType> system_{};
    kynema_fmb::StepParameters parameters_;
    Outputs outputs_{};
    std::array<Inputs, 4> input_history_{};
};

}  // namespace Dynamics
