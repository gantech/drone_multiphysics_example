#include <cassert>
#include <cmath>
#include <string>

#include <Kokkos_Core.hpp>
#include <yaml-cpp/yaml.h>

#include "drone_aero.h"
#include "drone_dynamics.h"
#include "drone_controller.h"
#include "drone_input_factories.h"

int main(int argc, char** argv) {
    const std::string yaml_file = (argc > 1) ? argv[1] : "drone.yaml";
    const auto cfg = YAML::LoadFile(yaml_file);

    const auto step_size = cfg["step_size"].as<double>();
    const auto total_time = cfg["total_time"].as<double>();
    assert(step_size > 0.0);
    assert(total_time >= 0.0);

    const auto n_steps = static_cast<int>(std::llround(total_time / step_size));

    [[maybe_unused]] auto controller = Control::DroneController(yaml_file);
    [[maybe_unused]] auto aero = Aero::DroneAero(yaml_file);

    Kokkos::initialize();
    {
        auto drone = Dynamics::DroneDynamics(yaml_file);
        for (auto i = 0; i < n_steps; ++i) {

            // Predict inputs for this timestep (extrapolate from time history)
            controller.predict_inputs();
            drone.predict_inputs();
            aero.predict_inputs();

            // Step the systems using predicted inputs
            controller.step();
            [[maybe_unused]] const auto converged = drone.step();
            aero.step();

            // Exchange outputs as inputs for next iteration
            controller.set_inputs(send_controller_inputs(controller.outputs(), drone.outputs(), aero.outputs()));
            drone.set_inputs(send_dynamics_inputs(controller.outputs(), drone.outputs(), aero.outputs()));
            aero.set_inputs(send_aero_inputs(controller.outputs(), drone.outputs(), aero.outputs()));

            // Advance time for next iteration
            controller.advance_timestep();
            drone.advance_time_step();
            aero.advance_time_step();

            assert(converged);
            drone.print_state(i);
        }
    }
    Kokkos::finalize();

    return 0;
}
