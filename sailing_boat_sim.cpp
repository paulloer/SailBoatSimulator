#include <iostream>
#include <cmath>
#include <vector>

class SailingBoatSimulator {
private:
    // Physical constants
    static constexpr double PI = 3.14159265359;
    static constexpr double WATER_DENSITY = 1025.0;  // kg/m³
    static constexpr double AIR_DENSITY = 1.225;     // kg/m³
    static constexpr double GRAVITY = 9.81;          // m/s²
    
    // Boat physical properties
    double boat_mass;           // kg
    double boat_length;         // m
    double boat_beam;           // m
    double draft;               // m
    double mast_height;         // m
    double main_sail_area;      // m²
    double jib_sail_area;       // m²
    double keel_area;           // m²
    double rudder_area;         // m²
    double moment_of_inertia;   // kg⋅m²
    
    // Drag coefficients
    double hull_drag_coeff;
    double keel_drag_coeff;
    double rudder_drag_coeff;
    
public:
    // State variables
    struct BoatState {
        // Position and orientation
        double x, y;                    // Position in world coordinates (m)
        double heading;                 // Boat heading angle (radians, 0 = North)
        double yaw, roll, pitch;        // Euler angles (radians)
        
        // Velocities
        double velocity_x, velocity_y;  // Linear velocities (m/s)
        double angular_velocity_yaw;    // Yaw rate (rad/s)
        double angular_velocity_roll;   // Roll rate (rad/s)
        double angular_velocity_pitch;  // Pitch rate (rad/s)
        
        // Derived quantities
        double speed;                   // Total speed (m/s)
        double course;                  // Course over ground (radians)
        double leeway_angle;            // Angle between heading and velocity vector
        double heel_angle;              // Current heel angle (radians)
    };
    
    // Control inputs
    struct ControlInputs {
        double rudder_angle;            // Rudder angle (radians, positive = starboard)
        double main_sheet_position;     // Main sail sheet position (0-100%)
        double jib_sheet_position;      // Jib sail sheet position (0-100%)
    };
    
    // Environmental conditions
    struct Environment {
        double wind_speed;              // Wind speed (m/s)
        double wind_direction;          // Wind direction (radians, 0 = North)
        double wave_height;             // Significant wave height (m)
        double wave_period;             // Wave period (s)
        double current_speed;           // Current speed (m/s)
        double current_direction;       // Current direction (radians)
        double water_depth;             // Water depth (m)
    };
    
    BoatState state;
    ControlInputs controls;
    Environment env;
    
    SailingBoatSimulator() {
        // Initialize boat parameters (typical 10m sailboat)
        boat_mass = 5000.0;         // kg
        boat_length = 10.0;         // m
        boat_beam = 3.5;            // m
        draft = 1.8;                // m
        mast_height = 12.0;         // m
        main_sail_area = 35.0;      // m²
        jib_sail_area = 15.0;       // m²
        keel_area = 1.5;            // m²
        rudder_area = 0.8;          // m²
        moment_of_inertia = boat_mass * boat_length * boat_length / 12.0;
        
        // Drag coefficients
        hull_drag_coeff = 0.3;
        keel_drag_coeff = 1.2;
        rudder_drag_coeff = 1.5;
        
        // Initialize state
        state = {};
        controls = {};
        env = {};
        
        // Default environmental conditions
        env.wind_speed = 5.0;       // 5 m/s wind
        env.wind_direction = 0.0;   // North wind
        env.wave_height = 0.5;      // Small waves
        env.current_speed = 0.0;    // No current
        env.water_depth = 50.0;     // Deep water
    }
    
    // Convert degrees to radians
    double deg_to_rad(double degrees) {
        return degrees * PI / 180.0;
    }
    
    // Convert radians to degrees
    double rad_to_deg(double radians) {
        return radians * 180.0 / PI;
    }
    
    // Normalize angle to [-π, π]
    double normalize_angle(double angle) {
        while (angle > PI) angle -= 2 * PI;
        while (angle < -PI) angle += 2 * PI;
        return angle;
    }
    
    // Calculate apparent wind
    std::pair<double, double> calculate_apparent_wind() {
        // True wind components
        double true_wind_x = env.wind_speed * sin(env.wind_direction);
        double true_wind_y = env.wind_speed * cos(env.wind_direction);
        
        // Boat velocity components
        double boat_wind_x = -state.velocity_x;  // Negative because it opposes motion
        double boat_wind_y = -state.velocity_y;
        
        // Apparent wind components
        double apparent_wind_x = true_wind_x + boat_wind_x;
        double apparent_wind_y = true_wind_y + boat_wind_y;
        
        double apparent_wind_speed = sqrt(apparent_wind_x * apparent_wind_x + 
                                        apparent_wind_y * apparent_wind_y);
        double apparent_wind_angle = atan2(apparent_wind_x, apparent_wind_y);
        
        return {apparent_wind_speed, apparent_wind_angle};
    }
    
    // Calculate sail forces
    std::pair<double, double> calculate_sail_forces() {
        auto [apparent_wind_speed, apparent_wind_direction] = calculate_apparent_wind();
        
        // Angle of apparent wind relative to boat heading
        double apparent_wind_angle = normalize_angle(apparent_wind_direction - state.heading);
        
        // Calculate sail angles based on sheet positions
        double main_sail_angle = (controls.main_sheet_position / 100.0) * deg_to_rad(90);
        double jib_sail_angle = (controls.jib_sheet_position / 100.0) * deg_to_rad(90);
        
        // Adjust sail angles based on wind direction (automatic trimming simulation)
        double optimal_main_angle = std::min(main_sail_angle, abs(apparent_wind_angle) * 0.8);
        double optimal_jib_angle = std::min(jib_sail_angle, abs(apparent_wind_angle) * 0.7);
        
        if (apparent_wind_angle < 0) {
            optimal_main_angle = -optimal_main_angle;
            optimal_jib_angle = -optimal_jib_angle;
        }
        
        // Calculate angle of attack for each sail
        double main_attack_angle = apparent_wind_angle - optimal_main_angle;
        double jib_attack_angle = apparent_wind_angle - optimal_jib_angle;
        
        // Lift and drag coefficients (simplified and more stable)
        auto calc_lift_drag = [this](double attack_angle) -> std::pair<double, double> {
            double abs_angle = abs(attack_angle);
            
            // Clamp angle to prevent extreme values
            abs_angle = std::min(abs_angle, deg_to_rad(90));
            
            // More conservative lift coefficient
            double cl = std::min(1.2, 2.0 * sin(attack_angle) * cos(attack_angle));
            double cd = 0.1 + 0.3 * sin(abs_angle) * sin(abs_angle);
            
            // Gradual stall
            if (abs_angle > deg_to_rad(15)) {
                double stall_factor = std::max(0.1, 1.0 - (abs_angle - deg_to_rad(15)) / deg_to_rad(45));
                cl *= stall_factor;
                cd += 0.3 * (1.0 - stall_factor);
            }
            
            return {cl, cd};
        };
        
        auto [main_cl, main_cd] = calc_lift_drag(main_attack_angle);
        auto [jib_cl, jib_cd] = calc_lift_drag(jib_attack_angle);
        
        // Calculate forces with limits to prevent instability
        double dynamic_pressure = 0.5 * AIR_DENSITY * apparent_wind_speed * apparent_wind_speed;
        
        // Limit dynamic pressure to reasonable values
        dynamic_pressure = std::min(dynamic_pressure, 500.0); // Max ~32 m/s wind equivalent
        
        double main_lift = main_cl * main_sail_area * dynamic_pressure;
        double main_drag = main_cd * main_sail_area * dynamic_pressure;
        double jib_lift = jib_cl * jib_sail_area * dynamic_pressure;
        double jib_drag = jib_cd * jib_sail_area * dynamic_pressure;
        
        // Convert to boat coordinate system
        double wind_angle_boat = apparent_wind_angle;
        
        double total_force_x = (main_lift + jib_lift) * (-sin(wind_angle_boat)) + 
                              (main_drag + jib_drag) * cos(wind_angle_boat);
        double total_force_y = (main_lift + jib_lift) * cos(wind_angle_boat) + 
                              (main_drag + jib_drag) * sin(wind_angle_boat);
        
        return {total_force_x, total_force_y};
    }
    
    // Calculate hydrodynamic forces
    std::pair<double, double> calculate_hydrodynamic_forces() {
        double water_speed = sqrt(state.velocity_x * state.velocity_x + 
                                state.velocity_y * state.velocity_y);
        
        if (water_speed < 0.01) return {0.0, 0.0};
        
        // Limit water speed for stability
        water_speed = std::min(water_speed, 15.0); // ~30 knot max
        
        // Hull drag - quadratic with speed
        double hull_drag = 0.5 * WATER_DENSITY * water_speed * water_speed * 
                          (boat_length * draft * 0.01) * hull_drag_coeff; // Reduced area factor
        
        // Lateral resistance from keel
        double velocity_angle = atan2(state.velocity_y, state.velocity_x);
        double leeway_angle = normalize_angle(velocity_angle - state.heading);
        
        // Limit leeway angle
        leeway_angle = std::max(-deg_to_rad(30), std::min(deg_to_rad(30), leeway_angle));
        
        double keel_lift_coeff = std::min(1.0, 4.0 * sin(leeway_angle)); // Reduced and limited
        double keel_lift = keel_lift_coeff * 0.5 * WATER_DENSITY * 
                          water_speed * water_speed * (keel_area * 0.5); // Reduced effectiveness
        
        // Rudder forces
        double rudder_angle_effective = std::max(-deg_to_rad(35), std::min(deg_to_rad(35), 
                                               controls.rudder_angle + leeway_angle * 0.3));
        double rudder_lift_coeff = std::min(0.8, 3.0 * sin(rudder_angle_effective)); // Limited
        double rudder_lift = rudder_lift_coeff * 0.5 * WATER_DENSITY * 
                           water_speed * water_speed * rudder_area * 0.3; // Reduced effectiveness
        
        // Convert to world coordinates
        double drag_x = -hull_drag * (state.velocity_x / water_speed);
        double drag_y = -hull_drag * (state.velocity_y / water_speed);
        
        double lateral_force_x = -keel_lift * sin(state.heading) - rudder_lift * sin(state.heading);
        double lateral_force_y = keel_lift * cos(state.heading) + rudder_lift * cos(state.heading);
        
        return {drag_x + lateral_force_x, drag_y + lateral_force_y};
    }
    
    // Calculate heeling moment
    double calculate_heeling_moment() {
        auto [sail_force_x, sail_force_y] = calculate_sail_forces();
        
        // Heeling moment from sail forces (simplified)
        double lateral_sail_force = sail_force_x * (-sin(state.heading)) + 
                                  sail_force_y * cos(state.heading);
        
        double heeling_moment = lateral_sail_force * (mast_height * 0.6); // Center of effort height
        
        // Righting moment from keel
        double righting_moment = boat_mass * GRAVITY * 0.5 * sin(state.heel_angle); // Simplified
        
        return heeling_moment - righting_moment;
    }
    
    // Update boat state using numerical integration
    void update(double dt) {
        // Calculate forces
        auto [sail_force_x, sail_force_y] = calculate_sail_forces();
        auto [hydro_force_x, hydro_force_y] = calculate_hydrodynamic_forces();
        
        // Total forces with limits
        double total_force_x = std::max(-10000.0, std::min(10000.0, sail_force_x + hydro_force_x));
        double total_force_y = std::max(-10000.0, std::min(10000.0, sail_force_y + hydro_force_y));
        
        // Accelerations
        double accel_x = total_force_x / boat_mass;
        double accel_y = total_force_y / boat_mass;
        
        // Limit accelerations
        accel_x = std::max(-5.0, std::min(5.0, accel_x));
        accel_y = std::max(-5.0, std::min(5.0, accel_y));
        
        // Yaw moment from rudder and sail forces (reduced)
        double rudder_moment = hydro_force_y * (boat_length * 0.2); // Reduced lever arm
        double sail_moment = sail_force_x * 0.05; // Much smaller offset
        double total_yaw_moment = std::max(-1000.0, std::min(1000.0, rudder_moment + sail_moment));
        
        double angular_accel_yaw = total_yaw_moment / moment_of_inertia;
        angular_accel_yaw = std::max(-0.5, std::min(0.5, angular_accel_yaw)); // Limit angular acceleration
        
        // Heeling dynamics (simplified and limited)
        double heeling_moment = calculate_heeling_moment();
        heeling_moment = std::max(-5000.0, std::min(5000.0, heeling_moment));
        double roll_damping = -state.angular_velocity_roll * 100.0; // Increased damping
        double angular_accel_roll = (heeling_moment + roll_damping) / (moment_of_inertia * 2.0);
        angular_accel_roll = std::max(-0.2, std::min(0.2, angular_accel_roll));
        
        // Integrate velocities with stronger damping
        state.velocity_x += accel_x * dt;
        state.velocity_y += accel_y * dt;
        state.angular_velocity_yaw += angular_accel_yaw * dt;
        state.angular_velocity_roll += angular_accel_roll * dt;
        
        // Apply stronger damping to prevent runaway
        state.velocity_x *= 0.995;
        state.velocity_y *= 0.995;
        state.angular_velocity_yaw *= 0.98;
        state.angular_velocity_roll *= 0.90;
        
        // Limit maximum velocities
        double max_speed = 12.0; // ~23 knots max
        double current_speed = sqrt(state.velocity_x * state.velocity_x + state.velocity_y * state.velocity_y);
        if (current_speed > max_speed) {
            state.velocity_x *= (max_speed / current_speed);
            state.velocity_y *= (max_speed / current_speed);
        }
        
        // Limit angular velocities
        state.angular_velocity_yaw = std::max(-0.3, std::min(0.3, state.angular_velocity_yaw));
        state.angular_velocity_roll = std::max(-0.2, std::min(0.2, state.angular_velocity_roll));
        
        // Integrate positions
        state.x += state.velocity_x * dt;
        state.y += state.velocity_y * dt;
        state.heading += state.angular_velocity_yaw * dt;
        state.roll += state.angular_velocity_roll * dt;
        
        // Normalize angles
        state.heading = normalize_angle(state.heading);
        state.roll = normalize_angle(state.roll);
        
        // Limit roll angle
        state.roll = std::max(-deg_to_rad(45), std::min(deg_to_rad(45), state.roll));
        
        // Update derived quantities
        state.speed = sqrt(state.velocity_x * state.velocity_x + 
                         state.velocity_y * state.velocity_y);
        state.course = atan2(state.velocity_x, state.velocity_y);
        state.leeway_angle = normalize_angle(state.course - state.heading);
        state.heel_angle = state.roll;
    }
    
    // Set wind conditions
    void set_wind(double speed, double direction_deg) {
        env.wind_speed = speed;
        env.wind_direction = deg_to_rad(direction_deg);
    }
    
    // Set control inputs
    void set_controls(double rudder_deg, double main_sheet_pct, double jib_sheet_pct) {
        controls.rudder_angle = deg_to_rad(rudder_deg);
        controls.main_sheet_position = std::max(0.0, std::min(100.0, main_sheet_pct));
        controls.jib_sheet_position = std::max(0.0, std::min(100.0, jib_sheet_pct));
    }
    
    // Print current state
    void print_state() {
        std::cout << "Position: (" << state.x << ", " << state.y << ") m\n";
        std::cout << "Heading: " << rad_to_deg(state.heading) << "°\n";
        std::cout << "Speed: " << state.speed << " m/s (" << state.speed * 1.944 << " knots)\n";
        std::cout << "Heel angle: " << rad_to_deg(state.heel_angle) << "°\n";
        std::cout << "Leeway angle: " << rad_to_deg(state.leeway_angle) << "°\n";
        
        auto [aws, awa] = calculate_apparent_wind();
        std::cout << "Apparent wind: " << aws << " m/s at " << rad_to_deg(awa - state.heading) << "° relative\n";
        std::cout << "Controls - Rudder: " << rad_to_deg(controls.rudder_angle) 
                  << "°, Main: " << controls.main_sheet_position 
                  << "%, Jib: " << controls.jib_sheet_position << "%\n\n";
    }
};

    // Example usage
int main() {
    SailingBoatSimulator boat;
    
    // Set initial conditions
    boat.set_wind(8.0, 45.0);  // 8 m/s wind from NE (45°)
    boat.set_controls(0.0, 50.0, 40.0);  // Straight rudder, sails more sheeted in
    
    // Give the boat some initial forward velocity to start sailing
    boat.state.velocity_x = 0.5;  // Small initial velocity
    boat.state.velocity_y = 1.0;
    boat.state.heading = boat.deg_to_rad(30);  // Point boat at 30 degrees
    
    std::cout << "Sailing Boat Simulation\n";
    std::cout << "=======================\n\n";
    
    std::cout << "Initial state:\n";
    boat.print_state();
    
    // Simulate for 60 seconds
    double dt = 0.1;  // 100ms time steps
    double total_time = 0.0;
    
    for (int i = 0; i < 600; i++) {  // 60 seconds
        boat.update(dt);
        total_time += dt;
        
        // Print state every 5 seconds for more frequent updates
        if (i % 50 == 49) {
            std::cout << "Time: " << total_time << "s\n";
            boat.print_state();
        }
        
        // Example: Change course after 20 seconds
        if (i == 200) {
            boat.set_controls(-15.0, 40.0, 30.0);  // Turn to starboard, adjust sails
            std::cout << "--- Turning to starboard ---\n";
        }
        
        // Another course change after 40 seconds
        if (i == 400) {
            boat.set_controls(10.0, 60.0, 50.0);  // Turn to port, sheet in more
            std::cout << "--- Turning to port, sheeting in ---\n";
        }
    }
    
    std::cout << "\nFinal state:\n";
    boat.print_state();
    
    return 0;
}