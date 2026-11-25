#include "vehicles/spawn_overrides.hpp"

namespace spade::vehicles {

Result<void> validate_vehicle_spawn_overrides(const VehicleSpawnOverrides& overrides, const ModelType* model) {
    (void)overrides;
    (void)model;
    return {};  // RED: the stub accepts everything
}

}  // namespace spade::vehicles
