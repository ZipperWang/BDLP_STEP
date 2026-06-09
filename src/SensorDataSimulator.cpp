#include "SensorDataSimulator.h"

#include <algorithm>
#include <cmath>

RunningSensorSimulator::RunningSensorSimulator(const SensorSimulationParams& params)
    : params_(params),
      rng_(std::random_device{}()) {
    GenerateStepTimes();
}

SensorFrame RunningSensorSimulator::InitialFrame() {
    SensorFrame frame = {};
    frame.t_sec = 0.0;
    frame.timestamp_ns = 0;
    frame.orientation = SimulateOrientation(0.0);
    frame.accel = SimulateAccelerometer(0.0, frame.orientation);
    frame.gyro.status = SensorSimulationDefaults::kDefaultSensorStatus;
    return frame;
}

SensorFrame RunningSensorSimulator::NextFrame(double t_sec,
                                              const OrientationSample& prev_orientation,
                                              double dt_sec) {
    SensorFrame frame = {};
    frame.t_sec = t_sec;
    frame.timestamp_ns = static_cast<int64_t>(t_sec * 1000000000.0);
    frame.orientation = SimulateOrientation(t_sec);
    frame.gyro = SimulateGyro(prev_orientation, frame.orientation, dt_sec);
    frame.accel = SimulateAccelerometer(t_sec, frame.orientation);
    return frame;
}

OrientationSample RunningSensorSimulator::SimulateOrientation(double t_sec) {
    double f = params_.cadence_spm / 60.0;
    double w = 2.0 * SensorSimulationDefaults::kPi * f;

    double yaw_amp = 4.0 * params_.amplitude_scale;
    double pitch_amp = 8.0 * params_.amplitude_scale;
    double roll_amp = 10.0 * params_.amplitude_scale;
    double slow_drift = 2.5 * sin(2.0 * SensorSimulationDefaults::kPi * 0.035 * t_sec);

    OrientationSample sample = {};
    sample.azimuth = Wrap360(
        params_.heading_deg
        + slow_drift
        + yaw_amp * sin(0.5 * w * t_sec + 0.3)
        + 0.35 * yaw_amp * sin(w * t_sec + 1.1)
        + Normal(0.0, 0.8)
    );
    sample.pitch =
        -5.0
        + pitch_amp * sin(w * t_sec + 1.2)
        + 0.25 * pitch_amp * sin(2.0 * w * t_sec + 0.5)
        + Normal(0.0, 1.2);
    sample.roll =
        roll_amp * sin(w * t_sec + 2.4)
        + 0.25 * roll_amp * sin(2.0 * w * t_sec + 1.0)
        + Normal(0.0, 1.2);
    sample.status = SensorSimulationDefaults::kDefaultSensorStatus;
    return sample;
}

GyroSample RunningSensorSimulator::SimulateGyro(const OrientationSample& prev,
                                                const OrientationSample& cur,
                                                double dt_sec) {
    GyroSample sample = {};

    double d_azimuth = AngleDiffDeg(cur.azimuth, prev.azimuth);
    double d_pitch = cur.pitch - prev.pitch;
    double d_roll = cur.roll - prev.roll;

    sample.x = Deg2Rad(d_roll) / dt_sec + Normal(0.0, 0.025);
    sample.y = Deg2Rad(d_pitch) / dt_sec + Normal(0.0, 0.025);
    sample.z = Deg2Rad(d_azimuth) / dt_sec + Normal(0.0, 0.025);
    sample.status = SensorSimulationDefaults::kDefaultSensorStatus;
    return sample;
}

AccelSample RunningSensorSimulator::SimulateAccelerometer(
    double t_sec,
    const OrientationSample& orientation) {
    double f = params_.cadence_spm / 60.0;
    double w = 2.0 * SensorSimulationDefaults::kPi * f;

    Vec3Sample dynamic_world = {};
    dynamic_world.x =
        0.7 * params_.amplitude_scale * sin(w * t_sec + 0.4)
        + 0.25 * params_.amplitude_scale * sin(2.0 * w * t_sec + 1.1);
    dynamic_world.y =
        0.9 * params_.amplitude_scale * sin(w * t_sec + 2.0)
        + 0.30 * params_.amplitude_scale * sin(2.0 * w * t_sec + 0.7);
    dynamic_world.z =
        1.2 * params_.amplitude_scale * sin(w * t_sec)
        + 0.55 * params_.amplitude_scale * sin(2.0 * w * t_sec + 0.8)
        + StepImpact(t_sec);

    Vec3Sample total_world = {};
    total_world.x = dynamic_world.x;
    total_world.y = dynamic_world.y;
    total_world.z = SensorSimulationDefaults::kGravity + dynamic_world.z;

    Vec3Sample device = RotateWorldToDevice(total_world, orientation);
    device.x += Normal(0.0, 0.20);
    device.y += Normal(0.0, 0.20);
    device.z += Normal(0.0, 0.25);
    device.status = SensorSimulationDefaults::kDefaultSensorStatus;
    return device;
}

double RunningSensorSimulator::Normal(double mean, double stddev) {
    std::normal_distribution<double> dist(mean, stddev);
    return dist(rng_);
}

double RunningSensorSimulator::Deg2Rad(double deg) {
    return deg * SensorSimulationDefaults::kPi / 180.0;
}

double RunningSensorSimulator::AngleDiffDeg(double cur, double prev) {
    double d = cur - prev;
    if (d > 180.0) {
        d -= 360.0;
    }
    if (d < -180.0) {
        d += 360.0;
    }
    return d;
}

double RunningSensorSimulator::Wrap360(double deg) {
    while (deg < 0.0) {
        deg += 360.0;
    }
    while (deg >= 360.0) {
        deg -= 360.0;
    }
    return deg;
}

void RunningSensorSimulator::GenerateStepTimes() {
    step_times_.clear();

    double base_period = 60.0 / params_.cadence_spm;
    double t_sec = 0.0;
    while (t_sec < params_.duration_sec) {
        double jitter = Normal(0.0, 0.025);
        double period = std::max(0.22, base_period + jitter);

        t_sec += period;
        if (t_sec <= params_.duration_sec) {
            step_times_.push_back(t_sec);
        }
    }
}

double RunningSensorSimulator::StepImpact(double t_sec) {
    double sum = 0.0;
    constexpr double kSigma = 0.030;
    double amp = 2.2 * params_.amplitude_scale;

    for (double step_time : step_times_) {
        double dt = t_sec - step_time;
        if (fabs(dt) < 0.12) {
            sum += amp * exp(-(dt * dt) / (2.0 * kSigma * kSigma));
        }
    }
    return sum;
}

Vec3Sample RunningSensorSimulator::RotateWorldToDevice(
    const Vec3Sample& world,
    const OrientationSample& orientation) {
    double yaw = Deg2Rad(orientation.azimuth);
    double pitch = Deg2Rad(orientation.pitch);
    double roll = Deg2Rad(orientation.roll);

    double cy = cos(yaw);
    double sy = sin(yaw);
    double cp = cos(pitch);
    double sp = sin(pitch);
    double cr = cos(roll);
    double sr = sin(roll);

    double rz[3][3] = {
        {cy, -sy, 0.0},
        {sy,  cy, 0.0},
        {0.0, 0.0, 1.0},
    };
    double ry[3][3] = {
        { cp, 0.0, sp},
        {0.0, 1.0, 0.0},
        {-sp, 0.0, cp},
    };
    double rx[3][3] = {
        {1.0, 0.0,  0.0},
        {0.0,  cr, -sr},
        {0.0,  sr,  cr},
    };

    double rzy[3][3] = {};
    double r[3][3] = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            for (int k = 0; k < 3; ++k) {
                rzy[i][j] += rz[i][k] * ry[k][j];
            }
        }
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            for (int k = 0; k < 3; ++k) {
                r[i][j] += rzy[i][k] * rx[k][j];
            }
        }
    }

    Vec3Sample device = {};
    device.x = r[0][0] * world.x + r[1][0] * world.y + r[2][0] * world.z;
    device.y = r[0][1] * world.x + r[1][1] * world.y + r[2][1] * world.z;
    device.z = r[0][2] * world.x + r[1][2] * world.y + r[2][2] * world.z;
    return device;
}
