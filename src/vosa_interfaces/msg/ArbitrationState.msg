# Current state of the VOSA arbitration system
# Published by vosa_arbitration at control rate

std_msgs/Header header

# State machine
string state                    # Current state: IDLE, SENSING, APPROACHING, GRASPING, PLACING, DONE
string previous_state           # Previous state for transition tracking

# Control authority
float32 alpha                   # Current blending weight [0.0, alpha_max]: 0=full human, max=mostly robot
float32 alpha_raw               # Pre-smoothing alpha value
string alpha_method             # "linear", "sigmoid", or "piecewise"

# Target information
string target_id                # Currently inferred target object
geometry_msgs/Vector3 target_direction  # Unit direction toward target
float32 target_distance         # Distance to target (meters)

# Human input
geometry_msgs/Vector3 human_direction   # Current joystick direction (normalized)
float32 human_input_magnitude   # Magnitude of human input [0.0, 1.0]
bool human_input_active         # Whether human is actively providing input

# Blended output
geometry_msgs/Twist blended_cmd # The blended velocity command sent to robot
