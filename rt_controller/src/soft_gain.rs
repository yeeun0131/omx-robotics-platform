//! DYNAMIXEL RAM Soft-Gain Scheduler (Smooth Gain Ramping by Motion Phase).
//!
//! Hardware notes (verified on physical OMX-F via `/dev/ttyACM0`):
//! - IDs 11..=13 (XL430-W250, Mode 4/3): Position P/I/D, Feedforward 1st/2nd, Profile Vel/Acc
//! - IDs 14..=15 (XL330-M288, Mode 3):   Position P/I/D, Feedforward 1st/2nd, Profile Vel/Acc
//! - ID  16      (XL330-M288, Mode 5):   Current-based Position Control -> `Goal Current`

use crate::trajectory::MotionPhase;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GainPhase {
    Idle,
    Approach,
    Landing,
    Drawing,
    Lift,
    ReturnHome,
    EStop,
}

impl From<MotionPhase> for GainPhase {
    fn from(p: MotionPhase) -> Self {
        match p {
            MotionPhase::Idle => GainPhase::Idle,
            MotionPhase::Approach => GainPhase::Approach,
            MotionPhase::Landing => GainPhase::Landing,
            MotionPhase::Drawing => GainPhase::Drawing,
            MotionPhase::Lift => GainPhase::Lift,
            MotionPhase::ReturnHome => GainPhase::ReturnHome,
        }
    }
}

impl GainPhase {
    pub fn as_str(&self) -> &'static str {
        match self {
            GainPhase::Idle => "IDLE",
            GainPhase::Approach => "APPROACH",
            GainPhase::Landing => "LANDING",
            GainPhase::Drawing => "DRAWING",
            GainPhase::Lift => "LIFT",
            GainPhase::ReturnHome => "HOME",
            GainPhase::EStop => "ESTOP",
        }
    }
}

/// DYNAMIXEL RAM gain profile values (matching Control Table units).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RamGainProfile {
    pub pos_p: f64,
    pub pos_i: f64,
    pub pos_d: f64,
    pub ff_1st: f64,
    pub ff_2nd: f64,
    pub profile_vel: f64,
    pub profile_acc: f64,
    /// Gripper (ID 16, Mode 5) Goal Current (DYNAMIXEL raw unit, ~1mA/unit on XL330).
    pub gripper_current: f64,
}

impl RamGainProfile {
    pub fn for_phase(phase: GainPhase) -> Self {
        match phase {
            GainPhase::Idle => Self {
                pos_p: 750.0,
                pos_i: 0.0,
                pos_d: 600.0,
                ff_1st: 60.0,
                ff_2nd: 15.0,
                profile_vel: 80.0,
                profile_acc: 25.0,
                gripper_current: 120.0,
            },
            GainPhase::Approach => Self {
                pos_p: 680.0,
                pos_i: 20.0,
                pos_d: 650.0,
                ff_1st: 90.0,
                ff_2nd: 20.0,
                profile_vel: 100.0,
                profile_acc: 30.0,
                gripper_current: 140.0,
            },
            // Soft compliance when touching down onto paper/board to avoid impact bounce
            GainPhase::Landing => Self {
                pos_p: 520.0,
                pos_i: 30.0,
                pos_d: 820.0,
                ff_1st: 70.0,
                ff_2nd: 15.0,
                profile_vel: 60.0,
                profile_acc: 20.0,
                gripper_current: 160.0,
            },
            // Crisp high-stiffness tracking + feedforward during continuous spline drawing
            GainPhase::Drawing => Self {
                pos_p: 1050.0,
                pos_i: 110.0,
                pos_d: 520.0,
                ff_1st: 180.0,
                ff_2nd: 55.0,
                profile_vel: 0.0, // 0 = follow real-time 250-500 Hz stream directly
                profile_acc: 0.0,
                gripper_current: 170.0,
            },
            GainPhase::Lift => Self {
                pos_p: 680.0,
                pos_i: 20.0,
                pos_d: 680.0,
                ff_1st: 80.0,
                ff_2nd: 20.0,
                profile_vel: 80.0,
                profile_acc: 25.0,
                gripper_current: 150.0,
            },
            GainPhase::ReturnHome => Self {
                pos_p: 720.0,
                pos_i: 10.0,
                pos_d: 650.0,
                ff_1st: 70.0,
                ff_2nd: 15.0,
                profile_vel: 70.0,
                profile_acc: 20.0,
                gripper_current: 120.0,
            },
            // High damping, reduced stiffness on E-Stop to halt smoothly without jerk
            GainPhase::EStop => Self {
                pos_p: 420.0,
                pos_i: 0.0,
                pos_d: 950.0,
                ff_1st: 0.0,
                ff_2nd: 0.0,
                profile_vel: 30.0,
                profile_acc: 10.0,
                gripper_current: 100.0,
            },
        }
    }

    fn lerp(a: Self, b: Self, alpha: f64) -> Self {
        let u = alpha.clamp(0.0, 1.0);
        let mix = |x: f64, y: f64| x + (y - x) * u;
        Self {
            pos_p: mix(a.pos_p, b.pos_p),
            pos_i: mix(a.pos_i, b.pos_i),
            pos_d: mix(a.pos_d, b.pos_d),
            ff_1st: mix(a.ff_1st, b.ff_1st),
            ff_2nd: mix(a.ff_2nd, b.ff_2nd),
            profile_vel: mix(a.profile_vel, b.profile_vel),
            profile_acc: mix(a.profile_acc, b.profile_acc),
            gripper_current: mix(a.gripper_current, b.gripper_current),
        }
    }

    pub fn quantized(&self) -> [u32; 8] {
        [
            self.pos_p.round().max(0.0) as u32,
            self.pos_i.round().max(0.0) as u32,
            self.pos_d.round().max(0.0) as u32,
            self.ff_1st.round().max(0.0) as u32,
            self.ff_2nd.round().max(0.0) as u32,
            self.profile_vel.round().max(0.0) as u32,
            self.profile_acc.round().max(0.0) as u32,
            self.gripper_current.round().max(0.0) as u32,
        ]
    }
}

/// Smoothly ramps RAM gains between phases and rate-limits outgoing updates (~12-15 Hz)
/// so DYNAMIXEL bus bandwidth is never saturated.
pub struct SoftGainScheduler {
    phase: GainPhase,
    start_profile: RamGainProfile,
    target_profile: RamGainProfile,
    current_profile: RamGainProfile,
    ramp_duration: f64,
    ramp_elapsed: f64,
    emit_interval: f64,
    since_last_emit: f64,
    last_emitted: Option<[u32; 8]>,
}

impl SoftGainScheduler {
    pub fn new(ramp_duration_sec: f64, emit_hz: f64) -> Self {
        let init = RamGainProfile::for_phase(GainPhase::Idle);
        Self {
            phase: GainPhase::Idle,
            start_profile: init,
            target_profile: init,
            current_profile: init,
            ramp_duration: ramp_duration_sec.max(0.05),
            ramp_elapsed: ramp_duration_sec.max(0.05),
            emit_interval: 1.0 / emit_hz.max(1.0),
            since_last_emit: 1.0,
            last_emitted: None,
        }
    }

    pub fn set_phase(&mut self, new_phase: GainPhase) {
        if new_phase == self.phase {
            return;
        }
        self.phase = new_phase;
        self.start_profile = self.current_profile;
        self.target_profile = RamGainProfile::for_phase(new_phase);
        self.ramp_elapsed = 0.0;
        // E-Stop ramps quickly (0.08 s) while normal drawing transitions ramp smoothly
        if new_phase == GainPhase::EStop {
            self.ramp_duration = 0.08;
        } else {
            self.ramp_duration = 0.30;
        }
    }

    pub fn phase(&self) -> GainPhase {
        self.phase
    }

    pub fn current_profile(&self) -> RamGainProfile {
        self.current_profile
    }

    /// Advances ramping by `dt` seconds. Returns `Some((phase, [p,i,d,ff1,ff2,pvel,pacc,gcur]))`
    /// only when quantized RAM values changed and the emit interval has elapsed.
    pub fn update(&mut self, dt: f64) -> Option<(GainPhase, [u32; 8])> {
        if self.ramp_elapsed < self.ramp_duration {
            self.ramp_elapsed = (self.ramp_elapsed + dt).min(self.ramp_duration);
            let u = self.ramp_elapsed / self.ramp_duration;
            // Smoothstep easing: 3u^2 - 2u^3 (no sudden slope jump at start/end of ramp)
            let smooth = u * u * (3.0 - 2.0 * u);
            self.current_profile = RamGainProfile::lerp(self.start_profile, self.target_profile, smooth);
        } else {
            self.current_profile = self.target_profile;
        }

        self.since_last_emit += dt;
        if self.since_last_emit < self.emit_interval {
            return None;
        }

        let q = self.current_profile.quantized();
        if self.last_emitted == Some(q) {
            return None;
        }
        self.last_emitted = Some(q);
        self.since_last_emit = 0.0;
        Some((self.phase, q))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_soft_gain_ramps_smoothly_without_step_jump() {
        let mut sched = SoftGainScheduler::new(0.30, 15.0);
        // Initial emit
        let first = sched.update(0.1).expect("Initial profile should emit");
        assert_eq!(first.0, GainPhase::Idle);

        // Transition to Drawing (pos_p: 750 -> 1050)
        sched.set_phase(GainPhase::Drawing);
        let mut p_values = Vec::new();
        for _ in 0..200 {
            if let Some((_, vals)) = sched.update(0.002) {
                p_values.push(vals[0]);
            }
        }
        assert!(p_values.len() >= 3, "Expected multiple smooth ramp steps, got {:?}", p_values);
        assert_eq!(*p_values.last().unwrap(), 1050);
        // Monotonically increasing without overshoot
        for w in p_values.windows(2) {
            assert!(w[1] >= w[0], "Non-monotonic ramp: {:?}", p_values);
        }
    }
}
