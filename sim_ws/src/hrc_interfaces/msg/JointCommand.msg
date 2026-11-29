# Joint-side SI units in the configured hip order. All arrays must have length 4.
# Only the safety node may publish enabled commands to joint_commands_safe.
std_msgs/Header header
string[4] joint_names
float64[4] position
float64[4] velocity
float64[4] effort
float64[4] kp
float64[4] kd
bool enable
# A manually requested reset, accepted only with enable=false and zero gains/effort.
bool reset_fault
