# Headless simulation core (Phase 1)

This directory will hold the headless C++ / pybind11 simulation core:
- Orchestrator (step-synced, paced, and real-time clock modes)
- Vehicle dynamics backend interface (default: TUMFTM Open-Car-Dynamics via PacSim `IVehicleModel`)
- Race control (missions, AS state machine, timing, cone-hit/off-course penalties)
- Inertial / GNSS / vehicle sensor models and headless mesh LiDAR ray-caster
- Manual and auto-follow driving controllers
