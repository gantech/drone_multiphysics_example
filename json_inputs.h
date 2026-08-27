#pragma once
#include <iostream>

#include "nlohmann/json.hpp"
using json = nlohmann::json;

namespace InputsOutputsJson{
  inline constexpr int CURRENT_SCHEMA_VERSION = 1;
}
// WJH : Note that we have a lot of repeated code here. We can abstract this much more for sanity.
// I think a wrapper class of some sort, or some type erasure might be in order.

namespace Control {
struct Inputs {
    std::array<double, 3> pos{};
    std::array<double, 3> vel{};
    std::array<double, 4> q{};
    std::array<double, 3> omega{};
    std::array<double, 4> rotor_omega{};
};

inline nlohmann::json migrate_input_versions(const nlohmann::json& j) {
  auto converted_json = j;
  // v0 didn't have a quaternion in our example here.
  // We can also check "version" in the input to know what to specifically change.
  if (!j.contains("q")) {
    converted_json["q"] = std::array<double, 4>{0.0, 0.0, 0.0, 0.0};
  }
  return converted_json;
}

inline void from_json(const nlohmann::json& j, Inputs& i) {

    // Default to version 0 if not given.
    int version = j.value("version", 0);

    if (version != InputsOutputsJson::CURRENT_SCHEMA_VERSION) {
      auto cj = migrate_input_versions(j);
      i.pos = cj.value("pos", std::array<double, 3>{});
      i.vel = cj.value("vel", std::array<double, 3>{});
      i.q = cj.value("q", std::array<double, 4>{});
      i.omega = cj.value("omega", std::array<double, 3>{});
      i.rotor_omega = cj.value("rotor_omega", std::array<double, 4>{});
    } else {
      i.pos = j.value("pos", std::array<double, 3>{});
      i.vel = j.value("vel", std::array<double, 3>{});
      i.q = j.value("q", std::array<double, 4>{});
      i.omega = j.value("omega", std::array<double, 3>{});
      i.rotor_omega = j.value("rotor_omega", std::array<double, 4>{});
    }
}

inline void to_json(nlohmann::json &j, const Inputs& i) {
    j = nlohmann::json{
        {"version", InputsOutputsJson::CURRENT_SCHEMA_VERSION},
        {"pos", i.pos},
        {"vel", i.vel},
        {"q", i.q},
        {"omega", i.omega},
        {"rotor_omega", i.rotor_omega},
    };
}
struct Outputs {
    std::array<double, 4> tau_control{};
};

inline nlohmann::json migrate_output_versions(const nlohmann::json& j) {
  auto converted_json = j;
  // v0 output is the same as v1.
  return converted_json;
}

inline void from_json(const nlohmann::json& j, Outputs& i) {

    // Default to version 0 if not given.
    int version = j.value("version", 0);

    if (version != InputsOutputsJson::CURRENT_SCHEMA_VERSION) {
      auto cj = migrate_output_versions(j);
      i.tau_control = cj.value("tau_control", std::array<double,4>{});
    } else {
      i.tau_control = j.value("tau_control", std::array<double,4>{});
    }
}

inline void to_json(nlohmann::json &j, const Outputs& i) {
    j = nlohmann::json{
        {"version", InputsOutputsJson::CURRENT_SCHEMA_VERSION},
        {"tau_control", i.tau_control}
    };
}
}


namespace Dynamics {

struct Inputs {
    std::array<double, 4> f_thrust{};
    std::array<double, 4> tau_aero{};
    std::array<double, 4> tau_control{};
    std::array<double, 3> f_drag{};
};

inline nlohmann::json migrate_input_versions(const nlohmann::json& j) {
  auto converted_json = j;
  // v0 didn't have f_thrust.
  // We can also check "version" in the input to know what to specifically change.
  if (!j.contains("f_thrust")) {
    converted_json["f_thrust"] = std::array<double, 4>{0.0, 0.0, 0.0, 0.0};
  }
  return converted_json;
}

inline void from_json(const nlohmann::json& j, Inputs& i) {

    // Default to version 0 if not given.
    int version = j.value("version", 0);

    if (version != InputsOutputsJson::CURRENT_SCHEMA_VERSION) {
      auto cj = migrate_input_versions(j);
      i.f_thrust = cj.value("f_thrust", std::array<double, 4>{});
      i.tau_aero = cj.value("tau_aero", std::array<double, 4>{});
      i.tau_control = cj.value("tau_control", std::array<double, 4>{});
      i.f_drag = cj.value("f_drag", std::array<double, 3>{});
    } else {
      i.f_thrust = j.value("f_thrust", std::array<double, 4>{});
      i.tau_aero = j.value("tau_aero", std::array<double, 4>{});
      i.tau_control = j.value("tau_control", std::array<double, 4>{});
      i.f_drag = j.value("f_drag", std::array<double, 3>{});
    }
}

inline void to_json(nlohmann::json &j, const Inputs& i) {
    j = nlohmann::json{
        {"version", InputsOutputsJson::CURRENT_SCHEMA_VERSION},
        {"f_thrust", i.f_thrust},
        {"tau_aero", i.tau_aero},
        {"tau_control", i.tau_control},
        {"f_drag", i.f_drag},
    };
}

struct Outputs {
    std::array<double, 3> pos{};
    std::array<double, 3> vel{};
    std::array<double, 4> q{};
    std::array<double, 3> omega{};
    std::array<double, 4> rotor_omega{};
};

inline nlohmann::json migrate_output_versions(const nlohmann::json& j) {
  auto converted_json = j;
  return converted_json;
}

inline void from_json(const nlohmann::json& j, Outputs& i) {

    // Default to version 0 if not given.
    int version = j.value("version", 0);

    if (version != InputsOutputsJson::CURRENT_SCHEMA_VERSION) {
      auto cj = migrate_input_versions(j);
      i.pos = cj.value("pos", std::array<double, 3>{});
      i.vel = cj.value("vel", std::array<double, 3>{});
      i.q = cj.value("q", std::array<double, 4>{});
      i.omega = cj.value("omega", std::array<double, 3>{});
      i.rotor_omega = cj.value("rotor_omega", std::array<double, 4>{});
    } else {
      i.pos = j.value("pos", std::array<double, 3>{});
      i.vel = j.value("vel", std::array<double, 3>{});
      i.q = j.value("q", std::array<double, 4>{});
      i.omega = j.value("omega", std::array<double, 3>{});
      i.rotor_omega = j.value("rotor_omega", std::array<double, 4>{});
    }
}

inline void to_json(nlohmann::json &j, const Outputs& i) {
    j = nlohmann::json{
        {"version", InputsOutputsJson::CURRENT_SCHEMA_VERSION},
        {"pos", i.pos},
        {"vel", i.vel},
      {"q", i.q},
      {"omega", i.omega},
      {"rotor_omega", i.rotor_omega}
    };
}

}

namespace Aero {

struct Inputs {
    std::array<double, 3> pos{};
    std::array<double, 3> vel{};
    std::array<double, 4> q{};
    std::array<double, 3> omega{};
    std::array<double, 4> rotor_omega{};
};

inline nlohmann::json migrate_input_versions(const nlohmann::json& j) {
  auto converted_json = j;
  return converted_json;
}

inline void from_json(const nlohmann::json& j, Inputs& i) {

    // Default to version 0 if not given.
    int version = j.value("version", 0);

    if (version != InputsOutputsJson::CURRENT_SCHEMA_VERSION) {
      auto cj = migrate_input_versions(j);
      i.pos = cj.value("pos", std::array<double, 3>{});
      i.vel = cj.value("vel", std::array<double, 3>{});
      i.q = cj.value("q", std::array<double, 4>{});
      i.omega = cj.value("omega", std::array<double, 3>{});
      i.rotor_omega = cj.value("rotor_omega", std::array<double, 4>{});
    } else {
      i.pos = j.value("pos", std::array<double, 3>{});
      i.vel = j.value("vel", std::array<double, 3>{});
      i.q = j.value("q", std::array<double, 4>{});
      i.omega = j.value("omega", std::array<double, 3>{});
      i.rotor_omega = j.value("rotor_omega", std::array<double, 4>{});
    }
}

inline void to_json(nlohmann::json &j, const Inputs& i) {
    j = nlohmann::json{
        {"version", InputsOutputsJson::CURRENT_SCHEMA_VERSION},
        {"pos", i.pos},
        {"vel", i.vel},
        {"q", i.q},
        {"omega", i.omega},
        {"rotor_omega", i.rotor_omega},
    };
}


struct Outputs {
    std::array<double, 4> f_thrust{};
    std::array<double, 4> tau_aero{};
    std::array<double, 3> f_drag{};
};

inline nlohmann::json migrate_output_versions(const nlohmann::json& j) {
  auto converted_json = j;
  return converted_json;
}

inline void from_json(const nlohmann::json& j, Outputs& i) {

    // Default to version 0 if not given.
    int version = j.value("version", 0);

    if (version != InputsOutputsJson::CURRENT_SCHEMA_VERSION) {
      auto cj = migrate_input_versions(j);
      i.f_thrust = cj.value("f_thrust", std::array<double, 4>{});
      i.tau_aero = cj.value("tau_aero", std::array<double, 4>{});
      i.f_drag = cj.value("f_drag", std::array<double, 3>{});
    } else {
      i.f_thrust = j.value("f_thrust", std::array<double, 4>{});
      i.tau_aero = j.value("tau_aero", std::array<double, 4>{});
      i.f_drag = j.value("f_drag", std::array<double, 3>{});
    }
}

inline void to_json(nlohmann::json &j, const Outputs& i) {
    j = nlohmann::json{
        {"version", InputsOutputsJson::CURRENT_SCHEMA_VERSION},
        {"f_thrust", i.f_thrust},
        {"tau_aero", i.tau_aero},
        {"f_drag", i.f_drag},
    };
}
}
