// Copyright (C) 2026 Jorge Andre Castro
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 2 or the License, or
// (at your option) any later version.
#![no_std] // We use no_std to ensure our library can be used in embedded environments without the Rust standard library.
#![forbid(unsafe_code)]
//! A robust PID controller implementation with Anti-Windup and Derivative filtering.
//! Designed for reliability and protection against code privatization.

/// Core PID Controller structure.
/// Maintains internal state for integral and derivative calculations.
/// # Example
///
/// ```
/// 
/// // This example demonstrates how to create a PID controller and update it with a measurement.
/// use pidfrees::PidController;
/// 
/// let mut pid = PidController::new(1.0, 0.1, 0.01, 100.0, -100.0, 100.0);
/// let output = pid.update(50.0, 0.1);
/// assert!(output > 0.0);
/// ```
// This optionally uses f32 for reduced memory usage, but defaults to f64 for better precision.
#[cfg(feature = "f32")]
pub type Float = f32;
// By default, we use f64 for better precision in control calculations.
#[cfg(not(feature = "f32"))]
pub type Float = f64;

pub struct PidController {
    pub kp: Float,
    pub ki: Float,
    pub kd: Float,
    first_run: bool,// We can use this flag to handle the first update call for derivative calculation.
    setpoint: Float,
    integral: Float,
    last_measurement: Float,
    output_min: Float,
    output_max: Float,
    //New 
    feedforward: Float,
}

impl PidController {
    /// Creates a new PID controller instance.
    /// 
    /// # Arguments
    /// * `kp`, `ki`, `kd` - PID gains.
    /// * `setpoint` - The target value to reach.
    /// * `min`, `max` - Hard limits for the output and integral term (Anti-Windup).
    pub fn new(kp: Float, ki: Float, kd: Float, setpoint: Float, min: Float, max: Float) -> Self {
        Self {
            kp,
            ki,
            kd,
            setpoint,
            integral: 0.0,
            last_measurement: 0.0,
            output_min: min,
            output_max: max,
            first_run: true,// We initialize the first_run flag to true to handle the first update call correctly.
            //NEW
            feedforward: 0.0,
        }
    }

    /// Computes the control output based on a new measurement.
    /// 
    /// # Arguments
    /// * `measurement` - The current process value (PV).
    /// * `dt` - Delta time since the last update.
    pub fn update(&mut self, measurement: Float, dt: Float) -> Float {
        // Prevent division by zero and handle invalid time steps
        if dt <= 0.0 {
            return 0.0;
        }

        // Handle the first run to initialize last_measurement without calculating a derivative kick.
        if self.first_run {
            self.last_measurement = measurement;
            self.first_run = false;
        }

        let error = self.setpoint - measurement;

        // 1. Proportional Term
        let p = self.kp * error;

        // 2. Integral Term with Anti-Windup protection
        self.integral += self.ki * error * dt;
        self.integral = self.integral.clamp(self.output_min, self.output_max);

        // 3. Derivative Term on Measurement
        // Avoids "derivative kicks" during setpoint changes.
        let d = -self.kd * (measurement - self.last_measurement) / dt;
        
        self.last_measurement = measurement;

        // 4. Feedforward Term (if applicable)
         (p + self.integral + d + self.feedforward).clamp(self.output_min, self.output_max)
    }

    /// Updates the target setpoint dynamically.
    pub fn set_target(&mut self, setpoint: Float) {
        self.setpoint = setpoint;
    }

    /// Returns the current setpoint.
    pub fn get_target(&self) -> Float {
        self.setpoint
    }

    pub fn set_kp(&mut self, kp: Float) {
        self.kp = kp;
    }

    /// Updates the Integral gain at runtime.
    pub fn set_ki(&mut self, ki: Float) {
        self.ki = ki;
    }

    /// Updates the Derivative gain at runtime.
    pub fn set_kd(&mut self, kd: Float) {
        self.kd = kd;
    }

    // ⬇️ New methods for feedforward control
    pub fn set_feedforward(&mut self, ff: Float) {
        self.feedforward = ff;
    }

    pub fn get_feedforward(&self) -> Float {
        self.feedforward
    }

    pub fn clear_feedforward(&mut self) {
        self.feedforward = 0.0;
    }

   /// Returns the current integral term value.
   pub fn get_integral(&self) -> Float {
    self.integral
   }

   /// Sets the integral term directly (useful for feedforward or bumpless transfer).
   pub fn set_integral(&mut self, integral: Float) {
    self.integral = integral.clamp(self.output_min, self.output_max);
  } 

   /// Returns the current proportional gain.
   pub fn get_kp(&self) -> Float {
    self.kp
   }  

   /// Returns the current integral gain.
   pub fn get_ki(&self) -> Float {
    self.ki
    }

   /// Returns the current derivative gain.
   pub fn get_kd(&self) -> Float {
    self.kd
   }

   /// Returns the current output limits.
   pub fn get_limits(&self) -> (Float, Float) {
    (self.output_min, self.output_max)
   }

}

#[cfg(test)]
mod tests {
   // We need to import the standard library for testing purposes, as `no_std` is used for the main crate.
    extern crate std;
    use std::println;
    use super::*;

    #[test]
    fn test_pid_stability() {
        let mut pid = PidController::new(2.0, 0.5, 0.1, 50.0, 0.0, 100.0);
        let mut system_value = 0.0; 
        let dt = 0.1;

        for _ in 0..100 {
            let power = pid.update(system_value, dt);
            system_value += (power * 0.1) - (system_value * 0.05);
        }

        println!("Final system value: {}", system_value);
        
        assert!((50.0 - system_value).abs() < 2.0);
    }

    #[test]
    fn test_zero_dt_safety() {
        let mut pid = PidController::new(1.0, 1.0, 1.0, 100.0, -100.0, 100.0);
        let output = pid.update(50.0, 0.0);
        assert_eq!(output, 0.0);
    }

    #[test]
    fn test_dynamic_tuning() {
      let mut pid = PidController::new(1.0, 0.0, 0.0, 100.0, -100.0, 100.0);
      let out1 = pid.update(50.0, 0.1); // Erreur 50, Kp 1.0 -> Out 50
      assert_eq!(out1, 50.0);

      pid.set_kp(2.0); // On double le gain
      let out2 = pid.update(50.0, 0.1); // Erreur 50, Kp 2.0 -> Out 100
      assert_eq!(out2, 100.0);
}

    #[test]
    fn test_feedforward_basic() {
        let mut pid = PidController::new(1.0, 0.0, 0.0, 0.0, -100.0, 100.0);
        
        // Sans feedforward
        let out1 = pid.update(10.0, 0.1);
        assert_eq!(out1, -10.0);  // Kp * error = 1.0 * (0 - 10)
        
        // Avec feedforward
        pid.set_feedforward(5.0);
        let out2 = pid.update(10.0, 0.1);
        assert_eq!(out2, -5.0);   // (Kp * error) + feedforward = -10 + 5
        
        // Clear feedforward
        pid.clear_feedforward();
        let out3 = pid.update(10.0, 0.1);
        assert_eq!(out3, -10.0);
    }


    #[test]
    fn test_feedforward_clamping() {
        let mut pid = PidController::new(1.0, 0.0, 0.0, 0.0, -10.0, 10.0);
        
        // Feedforward dépasse la limite max
        pid.set_feedforward(20.0);
        let out = pid.update(0.0, 0.1);
        assert_eq!(out, 10.0);  // Clampé à max
        
        // Feedforward dépasse la limite min
        pid.set_feedforward(-20.0);
        let out = pid.update(0.0, 0.1);
        assert_eq!(out, -10.0);  // Clampé à min
    }

    #[test]
    fn test_feedforward_anti_windup() {
        let mut pid = PidController::new(1.0, 10.0, 0.0, 100.0, -10.0, 10.0);
        
        // Feedforward sature la sortie
        pid.set_feedforward(10.0);
        
        // L'intégral ne peut pas s'accumuler à cause de la saturation
        for _ in 0..10 {
            pid.update(0.0, 0.1);
        }
        
        // Intégral clampé à la limite
        assert!(pid.get_integral() <= 10.0);
        assert!(pid.get_integral() >= -10.0);
    }

    #[test]
    fn test_feedforward_dynamic_update() {
        let mut pid = PidController::new(1.0, 1.0, 0.0, 50.0, -100.0, 100.0);
        
        // Simulation d'une perturbation variable (comme le vent)
        let perturbations = [5.0, -3.0, 7.0, -2.0, 4.0];
        
        for (i, &ff) in perturbations.iter().enumerate() {
            pid.set_feedforward(ff);
            let measurement = 40.0 + (i as Float) * 2.0;
            let output = pid.update(measurement, 0.1);
            
            // La sortie inclut le feedforward
            assert!(output >= -100.0 && output <= 100.0);
            
            // Vérifier que le feedforward est bien stocké
            assert_eq!(pid.get_feedforward(), ff);
        }
    }

    #[test]
    fn test_feedforward_with_zero_gains() {
        let mut pid = PidController::new(0.0, 0.0, 0.0, 50.0, -100.0, 100.0);
        
        // Seul le feedforward produit une sortie
        pid.set_feedforward(25.0);
        let out = pid.update(50.0, 0.1);
        assert_eq!(out, 25.0);  // Output = feedforward seulement
        
        // Sans feedforward, sortie nulle
        pid.clear_feedforward();
        let out = pid.update(50.0, 0.1);
        assert_eq!(out, 0.0);
    }

    #[test]
    fn test_feedforward_pid_interaction() {
        let mut pid = PidController::new(2.0, 0.5, 0.1, 100.0, 0.0, 100.0);
        let mut system_value = 0.0;
        let dt = 0.1;
        
        // Avec feedforward constant pour compenser une charge
        pid.set_feedforward(10.0);
        
        for _ in 0..50 {
            let power = pid.update(system_value, dt);
            system_value += (power * 0.1) - (system_value * 0.05);
        }
        
        // Le système devrait converger plus vite avec le feedforward
        assert!((100.0 - system_value).abs() < 5.0);
        println!("Feedforward test final value: {}", system_value);
    }

    #[test]
   fn test_feedforward_with_integral() {
     let mut pid = PidController::new(1.0, 1.0, 0.0, 100.0, -100.0, 100.0);
    
     // The feedforward term should not prevent the integral from accumulating when the output is saturated.
     pid.set_feedforward(50.0);
    
    // First call: error = 100 - 50 = 50
    // Output = Kp*50 + Ki*0 + FF = 50 + 50 = 100 (saturated)
    let out = pid.update(50.0, 0.1);
    assert_eq!(out, 100.0);  // Saturated at max
    assert!(pid.get_integral() > 0.0);  // Integral starts accumulating
   }   

  #[test]
  fn test_feedforward_bumpless_transfer() {
    let mut pid = PidController::new(1.0, 1.0, 0.0, 50.0, -100.0, 100.0);
    
    // Activating feedforward should not cause a sudden jump in output if the integral is already compensating.
    pid.set_feedforward(20.0);
    let out1 = pid.update(40.0, 0.1);
    
    // Store the integral value before clearing feedforward
    let integral_before = pid.get_integral();
    
    // Now clear the feedforward and check that the output doesn't jump abruptly
    pid.clear_feedforward();
    let out2 = pid.update(40.0, 0.1);
    
    // the difference between the two outputs should be reasonable, indicating no abrupt jump
    let diff = (out1 - out2).abs();
    assert!(diff < 30.0);  // No abrupt jump, should be less than 30.0
    
    // The integral should not have changed drastically, indicating that the controller is handling the transition smoothly.
    assert!((pid.get_integral() - integral_before).abs() < 5.0);
   }




}