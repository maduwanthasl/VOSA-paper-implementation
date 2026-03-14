# Experiment event for logging
# Records significant events during a user study trial

std_msgs/Header header

string event_type               # EVENT types: TRIAL_START, TRIAL_END, GRASP, PLACE, STATE_CHANGE, RESET
string task_name                # e.g., "PickAndPlace", "Shelving", "DeceptiveGrasping"
string treatment                # "A" (Teleop), "B" (SAG baseline), "C" (VOSA)
int32 user_id                   # Participant ID
int32 trial_number              # Trial number within task

# Metrics at event time
float32 elapsed_time            # Seconds since trial start
float32 cumulative_input        # Accumulated joystick input magnitude
float32 alpha_at_event          # Alpha value at event time
string details                  # JSON string with additional event-specific data
