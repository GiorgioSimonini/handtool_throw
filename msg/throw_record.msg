# One throw of the objects sequence (choice 7 of the testing node), published on
# /throw_record at the blow. Enough to redo the throw offline: what was aimed at, what the
# planner answered, what was commanded and where the tool really was.
# Every pose and point is in the robot base frame (panda_link0) unless said otherwise.
Header header                       # stamp: the blow command

uint32 iteration                    # 1..iterations
uint32 object_index                 # 1..number of objects, order of the yaml
string object_name
float64 mass                        # [kg]
float64 energy                      # [J] horizontal launch energy E0 sent to the planner
float64 energy_pitch_coeff          # [m] c of E(theta) = E0 + c*m*g*sin(theta), /optimization/energy_pitch_coeff
uint32 valve_us                     # [us] valve opening time sent to the arduino

# --- target. With a fixed target of the yaml the qualisys fields are left zero --- #
bool target_from_qualisys
geometry_msgs/Point target          # [m] aimed point
geometry_msgs/Pose base_qualisys    # 'mpc_franka' in the qualisys frame, the one the target was computed with
geometry_msgs/Pose box_qualisys     # 'box_target' in the qualisys frame, same measure
geometry_msgs/Vector3 box_target_offset   # [m] aimed point in the 'box_target' frame

# --- aim and execution --- #
float64 theta                       # [rad] launch angle over the horizon, from the planner
float64 azimuth                     # [rad] atan2 of the target seen from the throwing point
geometry_msgs/Pose pose_cmd         # commanded throwing pose: position = throw_position,
                                    # tube axis = x of the tip frame
geometry_msgs/Pose pose_measured    # /backstepping_controller/franka_pose at the blow
bool settled                        # false: thrown after throw_settle_timeout, tube not within throw_angle_tol
float64 settle_time                 # [s] wait on the throwing pose before the blow
