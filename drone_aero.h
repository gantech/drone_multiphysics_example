#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <yaml-cpp/yaml.h>



namespace Aero {

struct Inputs {
    std::array<double, 3> pos{};
    std::array<double, 3> vel{};
    std::array<double, 4> q{};
    std::array<double, 3> omega{};
    std::array<double, 4> rotor_omega{};
};

struct Outputs {
    std::array<double, 4> f_thrust{};
    std::array<double, 4> tau_aero{};
    std::array<double, 3> f_drag{};
};

class DroneAero {
public:
    enum class TimeLevel : std::size_t { NM2 = 0, NM1 = 1, N = 2, NP1 = 3 };
    using Inputs = Aero::Inputs;
    using Outputs = Aero::Outputs;

    explicit DroneAero(const std::string& yaml_file);

    Inputs& input_at(const TimeLevel level);
    const Inputs& input_at(const TimeLevel level) const;

    void set_inputs(const Inputs& input_np1);
    Inputs predict_inputs();
    Outputs& outputs();
    const Outputs& outputs() const;
    void step();
    void advance_time_step();

private:
    static std::size_t idx(const TimeLevel level);
    static std::array<double, 3> predict_array3(
        const std::array<double, 3>& nm2,
        const std::array<double, 3>& nm1,
        const std::array<double, 3>& n
    );
    static std::array<double, 4> predict_array4(
        const std::array<double, 4>& nm2,
        const std::array<double, 4>& nm1,
        const std::array<double, 4>& n
    );

    double thrust_from_omega(const double omega) const;
    double torque_from_omega(const double omega) const;
    void load_parameters(const std::string& yaml_file);

    double sigma_{2.9e3};
    std::array<double, 4> rotor_spin_signs_{{1.0, -1.0, 1.0, -1.0}};
    Outputs outputs_{};

    std::array<Inputs, 4> input_history_{};
};

}  // namespace Aero
