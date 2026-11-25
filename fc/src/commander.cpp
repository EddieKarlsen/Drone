#include "commander.hpp"

#include <math.h>

namespace commander {

namespace {

bool finite(const Sample &s)
{
    return isfinite(s.roll_rad) && isfinite(s.pitch_rad) && isfinite(s.altitude_m) && isfinite(s.climb_rate_m_s) &&
           isfinite(s.thrust_n);
}

}  // namespace

const char *mode_name(Mode m)
{
    switch (m) {
    case Mode::kDisarmed:
        return "DISARMED";
    case Mode::kIdle:
        return "IDLE";
    case Mode::kTakeoff:
        return "TAKEOFF";
    case Mode::kHover:
        return "HOVER";
    case Mode::kOffboard:
        return "OFFBOARD";
    case Mode::kLand:
        return "LAND";
    case Mode::kFailsafe:
        return "FAILSAFE";
    }
    return "?";
}

const char *fault_name(Fault f)
{
    switch (f) {
    case Fault::kNone:
        return "inget";
    case Fault::kSensorTimeout:
        return "sensor-timeout";
    case Fault::kSensorGap:
        return "glapp i sensordata";
    case Fault::kSensorInvalid:
        return "ogiltig sensordata";
    case Fault::kTilt:
        return "lutning";
    }
    return "?";
}

bool Commander::armed() const
{
    return mode_ == Mode::kIdle || mode_ == Mode::kTakeoff || mode_ == Mode::kHover || mode_ == Mode::kOffboard ||
           mode_ == Mode::kLand;
}

bool Commander::sensors_healthy() const
{
    return have_sample_ && healthy_since_valid_ && last_.timestamp_us - healthy_since_us_ >= cfg_.healthy_time_us;
}

Output Commander::output() const
{
    Output o{};
    o.mode = mode_;
    o.motors_armed = armed();
    o.control_active =
        mode_ == Mode::kTakeoff || mode_ == Mode::kHover || mode_ == Mode::kOffboard || mode_ == Mode::kLand;
    o.altitude_setpoint_m = setpoint_m_;
    if (mode_ == Mode::kOffboard) {
        o.offboard = true;
        o.velocity_setpoint_m_s[0] = offboard_.velocity_xy_m_s[0];
        o.velocity_setpoint_m_s[1] = offboard_.velocity_xy_m_s[1];
        o.yaw_setpoint_rad = offboard_.yaw_rad;
    }
    return o;
}

void Commander::enter(Mode m)
{
    mode_ = m;
    tilted_ = false;
    landed_us_ = 0;
}

void Commander::trigger_fault(Fault f)
{
    // Räkningen av friska sensorer börjar om vid nästa giltiga sample.
    healthy_since_valid_ = false;
    if (armed()) {
        fault_ = f;
        enter(Mode::kFailsafe);
    }
}

Output Commander::sensor_timeout()
{
    trigger_fault(Fault::kSensorTimeout);
    return output();
}

Output Commander::update(const Sample &s, const OffboardSetpoint &offboard)
{
    offboard_ = offboard;
    if (!finite(s)) {
        trigger_fault(Fault::kSensorInvalid);
        return output();
    }

    int64_t dt_us = 0;
    if (have_sample_) {
        dt_us = s.timestamp_us - last_.timestamp_us;
        if (dt_us > cfg_.sensor_gap_us) {
            trigger_fault(Fault::kSensorGap);
            dt_us = 0;  // ingen ramp över glappet
        }
    }
    if (!healthy_since_valid_) {
        healthy_since_valid_ = true;
        healthy_since_us_ = s.timestamp_us;
    }
    have_sample_ = true;
    last_ = s;
    const float dt_s = dt_us > 0 ? float(dt_us) * 1e-6f : 0.0f;

    if (armed()) {
        if (fabsf(s.roll_rad) > cfg_.max_tilt_rad || fabsf(s.pitch_rad) > cfg_.max_tilt_rad) {
            if (!tilted_) {
                tilted_ = true;
                tilted_since_us_ = s.timestamp_us;
            }
            if (s.timestamp_us - tilted_since_us_ >= cfg_.max_tilt_time_us) {
                trigger_fault(Fault::kTilt);
            }
        } else {
            tilted_ = false;
        }
    }

    switch (mode_) {
    case Mode::kDisarmed:
    case Mode::kIdle:
    case Mode::kHover:
        break;
    case Mode::kOffboard:
        if (offboard_.valid) {
            setpoint_m_ = ground_altitude_m_ + offboard_.altitude_m;
        } else {
            // The planner went silent: hover at its last altitude setpoint,
            // which setpoint_m_ already holds. Not the estimated altitude,
            // which can be decimetres off with barometer noise and would
            // make the drone jump at the switch.
            enter(Mode::kHover);
        }
        break;
    case Mode::kTakeoff: {
        const float target = ground_altitude_m_ + cfg_.takeoff_altitude_m;
        setpoint_m_ = fminf(setpoint_m_ + cfg_.climb_rate_m_s * dt_s, target);
        if (setpoint_m_ >= target && fabsf(s.altitude_m - target) < cfg_.takeoff_tolerance_m) {
            enter(Mode::kHover);
        }
        break;
    }
    case Mode::kLand: {
        setpoint_m_ = fmaxf(setpoint_m_ - cfg_.descent_rate_m_s * dt_s, ground_altitude_m_ - cfg_.land_below_ground_m);
        const bool on_ground = s.thrust_n < cfg_.landed_max_thrust_n && fabsf(s.climb_rate_m_s) < cfg_.landed_speed_m_s;
        landed_us_ += on_ground ? dt_us : -dt_us;
        if (landed_us_ < 0) {
            landed_us_ = 0;
        }
        if (landed_us_ >= cfg_.landed_time_us) {
            enter(Mode::kDisarmed);
        }
        break;
    }
    case Mode::kFailsafe:
        if (sensors_healthy()) {
            enter(Mode::kDisarmed);
        }
        break;
    }
    return output();
}

bool Commander::request(Command c)
{
    switch (c) {
    case Command::kArm:
        if (mode_ != Mode::kDisarmed || !sensors_healthy() || fabsf(last_.roll_rad) > cfg_.arm_max_tilt_rad ||
            fabsf(last_.pitch_rad) > cfg_.arm_max_tilt_rad || fabsf(last_.climb_rate_m_s) > cfg_.landed_speed_m_s) {
            return false;
        }
        ground_altitude_m_ = last_.altitude_m;
        setpoint_m_ = ground_altitude_m_;
        enter(Mode::kIdle);
        return true;
    case Command::kTakeoff:
        if (mode_ != Mode::kIdle) {
            return false;
        }
        setpoint_m_ = ground_altitude_m_;
        enter(Mode::kTakeoff);
        return true;
    case Command::kOffboard:
        if (mode_ != Mode::kHover || !offboard_.valid) {
            return false;
        }
        setpoint_m_ = ground_altitude_m_ + offboard_.altitude_m;
        enter(Mode::kOffboard);
        return true;
    case Command::kLand:
        if (mode_ != Mode::kTakeoff && mode_ != Mode::kHover && mode_ != Mode::kOffboard) {
            return false;
        }
        // Från uppmätt höjd: ett börvärde som ligger före under
        // stigningen skulle annars ge en knuff uppåt.
        setpoint_m_ = last_.altitude_m;
        enter(Mode::kLand);
        return true;
    case Command::kDisarm:
        enter(Mode::kDisarmed);
        return true;
    }
    return false;
}

bool Mission::step(int64_t timestamp_us, Mode mode, Command &cmd, bool offboard_available)
{
    if (stage_ == Stage::kDone) {
        return false;
    }
    if (!have_t0_) {
        have_t0_ = true;
        t0_us_ = timestamp_us;
    }
    // Varje steg väntar på att commandern bytt läge. Ett oväntat läge
    // (failsafe, disarm, eller landad i LAND) avslutar uppdraget.
    auto advance = [&](Stage next) {
        stage_ = next;
        stage_since_us_ = timestamp_us;
    };
    const int64_t in_stage_us = timestamp_us - stage_since_us_;

    switch (stage_) {
    case Stage::kWaitArm:
        if (mode == Mode::kIdle) {
            advance(Stage::kIdle);
        } else if (mode == Mode::kDisarmed && timestamp_us - t0_us_ >= cfg_.arm_at_us) {
            cmd = Command::kArm;
            return true;
        }
        return false;
    case Stage::kIdle:
        if (mode == Mode::kTakeoff) {
            advance(Stage::kClimb);
        } else if (mode != Mode::kIdle) {
            stage_ = Stage::kDone;
        } else if (in_stage_us >= cfg_.idle_time_us) {
            cmd = Command::kTakeoff;
            return true;
        }
        return false;
    case Stage::kClimb:
        if (mode == Mode::kHover) {
            advance(Stage::kHover);
        } else if (mode != Mode::kTakeoff) {
            stage_ = Stage::kDone;
        }
        return false;
    case Stage::kHover:
        if (mode == Mode::kOffboard) {
            advance(Stage::kOffboard);
        } else if (mode == Mode::kLand) {
            advance(Stage::kLand);
        } else if (mode != Mode::kHover) {
            stage_ = Stage::kDone;
        } else if (offboard_available) {
            cmd = Command::kOffboard;
            return true;
        } else if (in_stage_us >= cfg_.hover_time_us) {
            cmd = Command::kLand;
            return true;
        }
        return false;
    case Stage::kOffboard:
        // Planeraren styr. Tillbaka i HOVER börjar hover-tiden om.
        if (mode == Mode::kHover) {
            advance(Stage::kHover);
        } else if (mode == Mode::kLand) {
            advance(Stage::kLand);
        } else if (mode != Mode::kOffboard) {
            stage_ = Stage::kDone;
        }
        return false;
    case Stage::kLand:
        if (mode != Mode::kLand) {
            stage_ = Stage::kDone;
        }
        return false;
    case Stage::kDone:
        break;
    }
    return false;
}

}  // namespace commander
