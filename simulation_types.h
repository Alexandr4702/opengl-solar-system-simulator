#ifndef SIMULATION_TYPES_H
#define SIMULATION_TYPES_H

#include <eigen/Eigen/Core>
#include <eigen/Eigen/Geometry>

#include <cstdint>

using BodyId = std::uint64_t;

struct BodyState
{
    Eigen::Vector3d postition = {0, 0, 0};
    Eigen::Vector3d velocity = {0, 0, 0};
    Eigen::Vector3d acceleration = {0, 0, 0};
    Eigen::Vector3d force = {0, 0, 0};
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    Eigen::Vector3d angularVelocity = {0, 0, 0};
    Eigen::Vector3d angularAcceleration = {0, 0, 0};
    Eigen::Vector3d torque = {0, 0, 0};
};

struct SimulationBody
{
    BodyId id = 0;
    double mass = 0.0;
    BodyState state;
};

struct BodySnapshot
{
    BodyId id = 0;
    BodyState state;
};

#endif // SIMULATION_TYPES_H
