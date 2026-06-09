#ifndef SENSOR_DATA_SIMULATOR_H_
#define SENSOR_DATA_SIMULATOR_H_

#include <cstdint>
#include <random>
#include <vector>

struct SensorSimulationDefaults {
    inline static constexpr int kTypeAccelerometer = 1;  // Android SENSOR_TYPE_ACCELEROMETER。
    inline static constexpr int kTypeOrientation = 3;  // Android SENSOR_TYPE_ORIENTATION。
    inline static constexpr int kTypeGyroscope = 4;  // Android SENSOR_TYPE_GYROSCOPE。

    inline static constexpr int kHandleAccelerometer = 0x0100000b;  // 日志中抓到的加速度计 sensor handle。
    inline static constexpr int kHandleOrientation = 0x0100001f;  // 日志中抓到的方向传感器 sensor handle。
    inline static constexpr int kHandleGyroscope = 0x01000029;  // 日志中抓到的陀螺仪 sensor handle。

    inline static constexpr double kPi = 3.14159265358979323846;  // 角度/弧度换算使用的圆周率。
    inline static constexpr double kGravity = 9.80665;  // 标准重力加速度，单位 m/s^2。

    inline static constexpr double kDefaultDurationSec = 1200.0;  // 默认模拟时长，单位秒。
    inline static constexpr double kDefaultSampleRateHz = 15.0;  // 默认下发采样率，单位 Hz。
    inline static constexpr double kDefaultCadenceSpm = 160.0;  // 默认跑步步频，单位 steps/min。
    inline static constexpr double kDefaultHeadingDeg = 150.0;  // 默认运动朝向/方位角基准，单位 degree。
    inline static constexpr double kDefaultAmplitudeScale = 5.0;  // 默认摆幅放大倍数，影响三类传感器波动幅度。
    inline static constexpr uint8_t kDefaultSensorStatus = 3;  // SENSOR_STATUS_ACCURACY_HIGH。
};

struct Vec3Sample {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    uint8_t status = SensorSimulationDefaults::kDefaultSensorStatus;
};

struct OrientationSample {
    double azimuth = 0.0;
    double pitch = 0.0;
    double roll = 0.0;
    uint8_t status = SensorSimulationDefaults::kDefaultSensorStatus;
};

using AccelSample = Vec3Sample;
using GyroSample = Vec3Sample;

struct SensorFrame {
    double t_sec = 0.0;
    int64_t timestamp_ns = 0;
    AccelSample accel;
    OrientationSample orientation;
    GyroSample gyro;
};

struct SensorSimulationParams {
    double duration_sec = SensorSimulationDefaults::kDefaultDurationSec;  // 运行时可通过 -s 覆盖。
    double sample_rate_hz = SensorSimulationDefaults::kDefaultSampleRateHz;  // 运行时可通过 -f 覆盖。
    double cadence_spm = SensorSimulationDefaults::kDefaultCadenceSpm;  // 运行时可通过 -c 覆盖。
    double heading_deg = SensorSimulationDefaults::kDefaultHeadingDeg;  // 运行时可通过 -d 覆盖。
    double amplitude_scale = SensorSimulationDefaults::kDefaultAmplitudeScale;  // 运行时可通过 -a 覆盖。
};

class RunningSensorSimulator {
public:
    explicit RunningSensorSimulator(const SensorSimulationParams& params);

    SensorFrame InitialFrame();
    SensorFrame NextFrame(double t_sec,
                          const OrientationSample& prev_orientation,
                          double dt_sec);

private:
    OrientationSample SimulateOrientation(double t_sec);
    GyroSample SimulateGyro(const OrientationSample& prev,
                            const OrientationSample& cur,
                            double dt_sec);
    AccelSample SimulateAccelerometer(double t_sec,
                                      const OrientationSample& orientation);

    double Normal(double mean, double stddev);
    static double Deg2Rad(double deg);
    static double AngleDiffDeg(double cur, double prev);
    static double Wrap360(double deg);
    void GenerateStepTimes();
    double StepImpact(double t_sec);
    static Vec3Sample RotateWorldToDevice(const Vec3Sample& world,
                                          const OrientationSample& orientation);

    SensorSimulationParams params_;
    std::mt19937 rng_;
    std::vector<double> step_times_;
};

#endif  // SENSOR_DATA_SIMULATOR_H_
