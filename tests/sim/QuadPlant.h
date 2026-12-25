#pragma once

#include <array>
#include <cmath>
#include <cstdint>

namespace Sim
{

struct Vec3
{
    double x = 0.0, y = 0.0, z = 0.0;
};

struct Quat
{
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
};

inline Vec3 Cross(const Vec3& a, const Vec3& b)
{
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

// Rotate v by q (body -> world)
inline Vec3 Rotate(const Quat& q, const Vec3& v)
{
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 t = Cross(u, v);
    const Vec3 t2{2.0 * t.x, 2.0 * t.y, 2.0 * t.z};
    const Vec3 c = Cross(u, t2);
    return {v.x + q.w * t2.x + c.x, v.y + q.w * t2.y + c.y, v.z + q.w * t2.z + c.z};
}

inline Quat Conj(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }

struct QuadParams
{
    double mass_kg        = 0.60;
    double arm_m          = 0.11;     // motor-to-center distance
    double ixx            = 0.0025;   // kg m^2
    double iyy            = 0.0025;
    double izz            = 0.0045;
    double max_thrust_n   = 12.0;     // per motor at full throttle (T/W ~ 8)
    double motor_tau_s    = 0.025;    // first-order motor/prop spin-up lag
    double yaw_per_thrust = 0.02;     // reaction torque / thrust (m)
    double max_rpm        = 30000.0;  // mechanical RPM at full speed (for BDShot telemetry)
    double gravity        = 9.80665;
};

/**
 * Rigid-body quadcopter (Betaflight X layout, FRD body frame, NED world, z down).
 *   Motor 1 = rear-right  (CCW prop), Motor 2 = front-right (CW),
 *   Motor 3 = rear-left   (CW),       Motor 4 = front-left  (CCW).
 * Thrust acts along -z_body. Motors are first-order lagged; thrust = Tmax * speed^2.
 * Ground is the plane altitude = 0 (no tip-over modelling: sits flat until thrust > weight).
 */
class QuadPlant
{
public:
    explicit QuadPlant(const QuadParams& p = QuadParams{}) : p_(p) { Reset(); }

    void Reset()
    {
        q_ = Quat{};
        w_ = Vec3{};
        pos_ = Vec3{};
        vel_ = Vec3{};
        speed_.fill(0.0);
        thrust_n_.fill(0.0);
        on_ground_ = true;
        a_world_ = Vec3{};
    }

    // motor_cmd: normalized 0..1 per motor (Betaflight numbering M1..M4)
    void Step(double dt, const std::array<double, 4>& motor_cmd)
    {
        const double d = p_.arm_m / std::sqrt(2.0);
        const double px[4] = {-d, +d, -d, +d}; // forward (+x)
        const double py[4] = {+d, +d, -d, -d}; // right   (+y)
        const double spin[4] = {+1.0, -1.0, -1.0, +1.0}; // +1: CCW prop -> +yaw (FRD) reaction torque

        const double alpha = 1.0 - std::exp(-dt / p_.motor_tau_s);
        double total_t = 0.0, tx = 0.0, ty = 0.0, tz = 0.0;
        for (int i = 0; i < 4; ++i)
        {
            const double cmd = (motor_cmd[i] < 0.0) ? 0.0 : (motor_cmd[i] > 1.0 ? 1.0 : motor_cmd[i]);
            speed_[i] += (cmd - speed_[i]) * alpha;
            thrust_n_[i] = p_.max_thrust_n * speed_[i] * speed_[i];
            total_t += thrust_n_[i];
            tx += -py[i] * thrust_n_[i];
            ty += px[i] * thrust_n_[i];
            tz += spin[i] * p_.yaw_per_thrust * thrust_n_[i];
        }
        total_thrust_n_ = total_t;

        // Linear dynamics (NED, z down; gravity +z)
        const Vec3 f_world = Rotate(q_, Vec3{0.0, 0.0, -total_t});
        Vec3 a{f_world.x / p_.mass_kg, f_world.y / p_.mass_kg, f_world.z / p_.mass_kg + p_.gravity};

        const bool lift_off = (a.z < 0.0);
        if (on_ground_ && !lift_off)
        {
            // Resting on the ground: rigid, no motion, rates held at zero
            a_world_ = Vec3{};
            vel_ = Vec3{};
            w_ = Vec3{};
            return;
        }
        on_ground_ = false;

        // Angular dynamics: I w' = tau - w x (I w)
        const Vec3 iw{p_.ixx * w_.x, p_.iyy * w_.y, p_.izz * w_.z};
        const Vec3 gyro_term = Cross(w_, iw);
        w_.x += (tx - gyro_term.x) / p_.ixx * dt;
        w_.y += (ty - gyro_term.y) / p_.iyy * dt;
        w_.z += (tz - gyro_term.z) / p_.izz * dt;

        // Quaternion kinematics: q' = 0.5 q (x) (0, w)
        const Quat dq{
            0.5 * (-q_.x * w_.x - q_.y * w_.y - q_.z * w_.z),
            0.5 * (q_.w * w_.x + q_.y * w_.z - q_.z * w_.y),
            0.5 * (q_.w * w_.y - q_.x * w_.z + q_.z * w_.x),
            0.5 * (q_.w * w_.z + q_.x * w_.y - q_.y * w_.x)};
        q_.w += dq.w * dt; q_.x += dq.x * dt; q_.y += dq.y * dt; q_.z += dq.z * dt;
        const double n = std::sqrt(q_.w * q_.w + q_.x * q_.x + q_.y * q_.y + q_.z * q_.z);
        q_.w /= n; q_.x /= n; q_.y /= n; q_.z /= n;

        vel_.x += a.x * dt; vel_.y += a.y * dt; vel_.z += a.z * dt;
        pos_.x += vel_.x * dt; pos_.y += vel_.y * dt; pos_.z += vel_.z * dt;
        a_world_ = a;

        if (pos_.z > 0.0) // Touched down
        {
            pos_.z = 0.0;
            vel_ = Vec3{};
            w_ = Vec3{};
            on_ground_ = true;
        }
    }

    // ---- Sensor truth (ideal; tests add bias/noise on top) ----
    Vec3 GyroRads() const { return w_; }

    // Specific force in body frame (what an accelerometer reads): resting level => (0, 0, -g)
    Vec3 AccelMps2() const
    {
        const Vec3 g{0.0, 0.0, p_.gravity};
        const Vec3 f{a_world_.x - g.x, a_world_.y - g.y, a_world_.z - g.z};
        return Rotate(Conj(q_), f);
    }

    double AltitudeM() const { return -pos_.z; }
    double ClimbRateMps() const { return -vel_.z; }
    bool   OnGround() const { return on_ground_; }
    double Speed(int i) const { return speed_[i]; }
    double TotalThrustN() const { return total_thrust_n_; }
    const QuadParams& Params() const { return p_; }

    double RollRad() const  { return std::atan2(2.0 * (q_.w * q_.x + q_.y * q_.z), 1.0 - 2.0 * (q_.x * q_.x + q_.y * q_.y)); }
    double PitchRad() const { return std::asin(2.0 * (q_.w * q_.y - q_.z * q_.x)); }
    double YawRad() const   { return std::atan2(2.0 * (q_.w * q_.z + q_.x * q_.y), 1.0 - 2.0 * (q_.y * q_.y + q_.z * q_.z)); }

    // Mechanical RPM of each motor (for Bidirectional DShot telemetry)
    double MotorRpm(int i) const { return speed_[i] * p_.max_rpm; }

private:
    QuadParams p_;
    Quat q_;
    Vec3 w_, pos_, vel_, a_world_;
    std::array<double, 4> speed_{};
    std::array<double, 4> thrust_n_{};
    double total_thrust_n_ = 0.0;
    bool on_ground_ = true;
};

} // namespace Sim
