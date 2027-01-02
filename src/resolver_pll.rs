use core::f32::consts::{PI, TAU};

pub struct ResolverPll {
    kp: f32,
    ki: f32,
    dt: f32,
    integrator: f32,
    theta_est: f32, // Estimated angle in radians [0, TAU)
    omega_est: f32, // Estimated velocity in rad/s
}

impl ResolverPll {
    /// Creates a new Resolver PLL tuned for a target bandwidth (in Hz)
    /// and damping ratio (typically 0.707 to 1.0).
    pub fn new(bandwidth_hz: f32, damping: f32, sample_rate_hz: f32) -> Self {
        let wn = TAU * bandwidth_hz;
        let kp = 2.0 * damping * wn;
        let ki = wn * wn;
        let dt = 1.0 / sample_rate_hz;

        Self {
            kp,
            ki,
            dt,
            integrator: 0.0,
            theta_est: 0.0,
            omega_est: 0.0,
        }
    }

    /// Updates the PLL with demodulated `sin` and `cos` values.
    /// Note: `sin` and `cos` should be normalized (roughly -1.0 to 1.0)
    /// so loop gains remain consistent across excitation amplitudes.
    pub fn update(&mut self, sin_theta: f32, cos_theta: f32) -> (f32, f32) {
        // Compute sin(theta_est) and cos(theta_est) using libm or hardware CORDIC
        let (sin_est, cos_est) = libm::sincosf(self.theta_est);

        // Phase error: sin(theta - theta_est)
        let error = (sin_theta * cos_est) - (cos_theta * sin_est);

        // Loop filter (PI controller)
        self.integrator += self.ki * error * self.dt;
        self.omega_est = (self.kp * error) + self.integrator;

        // VCO / Angle integrator
        self.theta_est += self.omega_est * self.dt;

        // Wrap angle to [0, TAU)
        if self.theta_est >= TAU {
            self.theta_est -= TAU;
        } else if self.theta_est < 0.0 {
            self.theta_est += TAU;
        }

        (self.theta_est, self.omega_est)
    }

    pub fn angle(&self) -> f32 {
        self.theta_est
    }

    pub fn velocity(&self) -> f32 {
        self.omega_est
    }
}
