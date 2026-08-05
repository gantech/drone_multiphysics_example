#pragma once

#include "drone_controller.h"
#include "drone_dynamics.h"
#include "drone_aero.h"

// Bridge functions to convert outputs from one module into inputs for another

/** Creates Control::Inputs from Dynamics::Outputs.
 *  The controller reads the current drone state (position, velocity, attitude, rates).
 */
inline Control::Inputs send_controller_inputs(
    const Control::Outputs& ctrl_out,
    const Dynamics::Outputs& dyn_out,
    const Aero::Outputs& aero_out
) {
    (void)ctrl_out;
    (void)aero_out;
    Control::Inputs inputs{};
    inputs.pos = dyn_out.pos;
    inputs.vel = dyn_out.vel;
    inputs.q = dyn_out.q;
    inputs.omega = dyn_out.omega;
    inputs.rotor_omega = dyn_out.rotor_omega;

    std::cout << "Rotor omega (from dynamics): ";
    for (const auto& omega : dyn_out.rotor_omega) {
        std::cout << omega << " ";
    }
    std::cout << std::endl;
    return inputs;
}

/** Creates Aero::Inputs from Dynamics::Outputs.
 *  The aerodynamics module reads the current drone state.
 */
inline Aero::Inputs send_aero_inputs(
    const Control::Outputs& ctrl_out,
    const Dynamics::Outputs& dyn_out,
    const Aero::Outputs& aero_out
) {
    (void)ctrl_out;
    (void)aero_out;
    Aero::Inputs inputs{};
    inputs.pos = dyn_out.pos;
    inputs.vel = dyn_out.vel;
    inputs.q = dyn_out.q;
    inputs.omega = dyn_out.omega;
    inputs.rotor_omega = dyn_out.rotor_omega;
    return inputs;
}

/** Creates Dynamics::Inputs from Control::Outputs and Aero::Outputs.
 *  The dynamics module receives control torques and aerodynamic forces/torques.
 */
inline Dynamics::Inputs send_dynamics_inputs(
    const Control::Outputs& ctrl_out,
    const Dynamics::Outputs& dyn_out,
    const Aero::Outputs& aero_out
) {
    (void)dyn_out;
    Dynamics::Inputs inputs{};
    inputs.f_thrust = aero_out.f_thrust;
    inputs.tau_aero = aero_out.tau_aero;
    inputs.tau_control = ctrl_out.tau_control;
    inputs.f_drag = aero_out.f_drag;
    std::cout << "tau_control: ";
    for (const auto& tau : ctrl_out.tau_control) {
        std::cout << tau << " ";
    }
    std::cout << std::endl;
    return inputs;
}
