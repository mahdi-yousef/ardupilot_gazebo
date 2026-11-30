#pragma once
#include <cstdint>
#include <gz/math/Vector3.hh>
#include <gz/sim/EntityComponentManager.hh>

namespace tarot_telemetry {
// Called after each instrumented blade's unchanged aerodynamic update, including
// zero-force early returns. Force and moment are WORLD vectors, about LINK ORIGIN.
void Submit(gz::sim::Entity model, unsigned rotor, unsigned blade,
            int64_t stamp, gz::sim::Entity link,
            const gz::math::Vector3d &force,
            const gz::math::Vector3d &moment,
            const gz::math::Vector3d &airVelocity, double alpha, double signedLift,
            const gz::sim::EntityComponentManager &ecm);
}
