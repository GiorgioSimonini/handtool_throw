#include <ros/ros.h>
#include <ros/time.h>
#include <std_msgs/Empty.h>
#include <std_msgs/UInt8.h>
#include <std_msgs/UInt32.h>
#include <eigen3/Eigen/Dense>
#include <limits>
#include <string>
#include <vector>
#include <xmlrpcpp/XmlRpcValue.h>
#include "handtool_throw/throwing_par_srv.h"
#include "handtool_throw/throw_record.h"
#include "handtool_throw/yaml_helpers.h"

// #include <tf/transform_broadcaster.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Point.h>
#include <visualization_msgs/MarkerArray.h>
#include "panda_controllers/desTrajEE.h"
#include <franka_msgs/FrankaState.h>
// #include <eigen_conversions/eigen_msg.h>

// #include<tf_conversions/tf_eigen.h>

using namespace std;
using Eigen::VectorXd;

// functions
VectorXd get_q_minj(double t, double tf, VectorXd q_i, VectorXd q_f, VectorXd dq_i, VectorXd dq_f, VectorXd ddq_i, VectorXd ddq_f){
		VectorXd q_t = q_i + dq_i*t + (ddq_i*pow(t,2))/2 - (pow(t,5)*(12*q_i - 12*q_f + 6*dq_f*tf + 6*dq_i*tf - ddq_f*pow(tf,2) + ddq_i*pow(tf,2)))/(2*pow(tf,5)) - (pow(t,3)*(20*q_i - 20*q_f + 8*dq_f*tf + 12*dq_i*tf - ddq_f*pow(tf,2) + 3*ddq_i*pow(tf,2)))/(2*pow(tf,3)) + (pow(t,4)*(30*q_i - 30*q_f + 14*dq_f*tf + 16*dq_i*tf - 2*ddq_f*pow(tf,2) + 3*ddq_i*pow(tf,2)))/(2*pow(tf,4));
		return q_t;
}
VectorXd get_dq_minj(double t, double tf, VectorXd q_i, VectorXd q_f, VectorXd dq_i, VectorXd dq_f, VectorXd ddq_i, VectorXd ddq_f){
		VectorXd dq_t = dq_i + ddq_i*t - (5*pow(t,4)*(12*q_i - 12*q_f + 6*dq_f*tf + 6*dq_i*tf - ddq_f*pow(tf,2) + ddq_i*pow(tf,2)))/(2*pow(tf,5)) - (3*pow(t,2)*(20*q_i - 20*q_f + 8*dq_f*tf + 12*dq_i*tf - ddq_f*pow(tf,2) + 3*ddq_i*pow(tf,2)))/(2*pow(tf,3)) + (2*pow(t,3)*(30*q_i - 30*q_f + 14*dq_f*tf + 16*dq_i*tf - 2*ddq_f*pow(tf,2) + 3*ddq_i*pow(tf,2)))/pow(tf,4);
		return dq_t;
}

VectorXd get_ddq_minj(double t, double tf, VectorXd q_i, VectorXd q_f, VectorXd dq_i, VectorXd dq_f, VectorXd ddq_i, VectorXd ddq_f){
		VectorXd ddq_t = ddq_i - (3*t*(20*q_i - 20*q_f + 8*dq_f*tf + 12*dq_i*tf - ddq_f*pow(tf,2) + 3*ddq_i*pow(tf,2)))/pow(tf,3) - (10*pow(t,3)*(12*q_i - 12*q_f + 6*dq_f*tf + 6*dq_i*tf - ddq_f*pow(tf,2) + ddq_i*pow(tf,2)))/pow(tf,5) + (6*pow(t,2)*(30*q_i - 30*q_f + 14*dq_f*tf + 16*dq_i*tf - 2*ddq_f*pow(tf,2) + 3*ddq_i*pow(tf,2)))/pow(tf,4);
		return ddq_t;
}

// Callback for franka base
void frankaBaseCallback(const geometry_msgs::PoseStamped::ConstPtr &msg);
void targetCallback(const geometry_msgs::PoseStamped::ConstPtr &msg);
void frankaCallback(const geometry_msgs::PoseStamped::ConstPtr &msg);

// int counter = 0;
std_msgs::Empty empty_msg;
std_msgs::UInt32 valve_msg;
std_msgs::UInt8 regulator_msg;
geometry_msgs::Point target;
Eigen::Affine3d franka_pose;	// measured robot pose
Eigen::Affine3d franka_pose_d;	// desired throwing pose, from the handtool service
// last pose this node commanded, the next motion starts from it: starting from the measured
// pose stepped the command by the error at rest. Assumes no other node commands the
// controller while this one runs, a stale pose would make the robot jump to it
Eigen::Affine3d pose_cmd;
bool has_pose_cmd = false;	// false: nothing commanded yet, the first motion starts from the measured pose

Eigen::Vector3d franka_pos_qualisys;
Eigen::Quaterniond franka_quat_qualisys;
// [m] point the ball aims at, in the frame of the 'box_target' body: the box can be moved
// and turned, the point follows it. '/testing/box_target_offset', zero = the body origin
Eigen::Vector3d box_target_offset(0.0, 0.0, 0.0);
// raw qualisys poses the last target was computed from, kept for /throw_record
geometry_msgs::Pose base_qualisys_used;
geometry_msgs::Pose box_qualisys_used;

double pre_suct_time = 2.0;
double suct_time = 0.5;
int valve_us = 50000; 	// valve time opering in microseconds
int duty_regulator = 255; // 255: bypass regulator

bool has_frankaBase_pose = false;
bool has_franka_pose = false;
bool has_target_pose = false;

// --- object sequence (choice 7), all the poses are in the robot base frame --- //
Eigen::Affine3d default_pose;						// pose the sequence starts from and returns to
bool has_default_pose = false;						// false: the yaml does not carry a valid one
Eigen::Vector3d approach_offset(-0.1, 0.0, 0.0);	// [m] grasping pose -> approach pose, tip frame
double move_time = 3.0;								// [s] duration of the long motions
double approach_time = 1.5;							// [s] duration of the approach/retreat motions
double throw_angle_tol = 1.0;						// [deg] tube axis error accepted at the blow
double throw_settle_timeout = 10.0;					// [s] longest wait for it on the throwing pose
Eigen::Vector3d throw_position(0.0, 0.0, 0.0);		// [m] base frame, throwing point of every object
bool has_throw_position = false;					// false: the yaml does not carry one, choice 7 is disabled
// [m] c of E(theta) = E0 + c*m*g*sin(theta). The planner uses it, this node only copies it
// into /throw_record: the bag does not keep the parameters. NaN: not on the server
double energy_pitch_coeff = std::numeric_limits<double>::quiet_NaN();

// --- '/testing/throw_pose'. THIS NODE OWNS THE THROWING POINT: the parameters service
//     solves a planar problem around the origin, so the throwing point is subtracted from
//     the target before asking and added back to build the robot pose, see getThrowingPar().
//     position     throwing point of choices 5 and 6. Choice 7 throws every object from
//                  '/testing/throw_position' instead.
//     orientation  the reference the tube starts from, horizontal along the base +x with
//                  the roll (flange side) the throw has to keep: the aiming azimuth and the
//                  launch angle are applied on top of it. Used by every choice.
//     The defaults are the ones the throwing service used to hard-code --- //
Eigen::Affine3d throw_pose;

// --- one entry of the object list of the yaml --- //
struct Object {
	string name;					// only used in the printouts
	double m_obj;					// [kg] mass, sent to the throwing parameters service
	double e_obj;					// [J] horizontal launch energy E0, sent to the service. Needed
									//     only when optimization/energy_source is 'measured'
	Eigen::Affine3d grasp_pose;		// pose the suction cup grabs the object from
	bool has_target;				// true: the yaml carries a target, qualisys is not needed
	geometry_msgs::Point target;	// [m] target box position

	Object() : m_obj(0.0), e_obj(0.0), has_target(false) {
		grasp_pose.setIdentity();
	}
};


// ----- yaml helpers: getDouble, getVector3, getQuaternion, getPose ----- //
using namespace handtool_throw;

// --- reads the object list, a malformed entry is skipped instead of killing the sequence --- //
bool loadObjects(ros::NodeHandle &nh, vector<Object> &objects)
{
	objects.clear();
	XmlRpc::XmlRpcValue list;
	if (!nh.getParam("/testing/objects", list)){
		ROS_ERROR("No '/testing/objects' on the parameter server, load the objects yaml");
		return false;
	}
	if (list.getType() != XmlRpc::XmlRpcValue::TypeArray){
		ROS_ERROR("'/testing/objects' must be a list of objects");
		return false;
	}

	for (int i = 0; i < list.size(); i++){
		XmlRpc::XmlRpcValue &item = list[i];
		Object obj;
		obj.name = "object_" + to_string(i);

		if (item.getType() != XmlRpc::XmlRpcValue::TypeStruct){
			ROS_ERROR("objects[%d]: not a dictionary, skipped", i);
			continue;
		}
		if (item.hasMember("name") && (item["name"].getType() == XmlRpc::XmlRpcValue::TypeString)){
			obj.name = static_cast<string>(item["name"]);
		}
		// - mass, required by the throwing parameters service - //
		if ((!item.hasMember("mass")) || (!getDouble(item["mass"], obj.m_obj)) || (obj.m_obj <= 0.0)){
			ROS_ERROR("objects[%d] (%s): 'mass' missing, malformed or not positive, skipped", i, obj.name.c_str());
			continue;
		}
		// - horizontal launch energy E0, optional: the service rejects the object if it needs it - //
		if (item.hasMember("energy") && ((!getDouble(item["energy"], obj.e_obj)) || (obj.e_obj <= 0.0))){
			ROS_ERROR("objects[%d] (%s): 'energy' malformed or not positive, skipped", i, obj.name.c_str());
			continue;
		}
		// - grasping pose, required - //
		if ((!item.hasMember("grasp_pose")) || (!getPose(item["grasp_pose"], obj.grasp_pose))){
			ROS_ERROR("objects[%d] (%s): 'grasp_pose' missing or malformed, skipped", i, obj.name.c_str());
			continue;
		}
		// - target, optional: without it the one measured by qualisys is used - //
		if (item.hasMember("target")){
			Eigen::Vector3d target_par;
			if (!getVector3(item["target"], target_par)){
				ROS_ERROR("objects[%d] (%s): 'target' malformed, skipped", i, obj.name.c_str());
				continue;
			}
			obj.target.x = target_par(0);
			obj.target.y = target_par(1);
			obj.target.z = target_par(2);
			obj.has_target = true;
		}
		objects.push_back(obj);
	}

	if (objects.empty()){
		ROS_ERROR("'/testing/objects' holds no usable object");
		return false;
	}
	ROS_INFO("loaded %d objects", (int)objects.size());
	return true;
}


// ----- motion and hand-tool helpers, shared by the menu entries ----- //

// --- waits for a fresh robot pose, and for the qualisys target if requested --- //
bool waitForPoses(bool need_target)
{
	has_franka_pose = false;
	if (need_target){
		// the target is rejected by its callback until the base pose is known, reset both
		has_frankaBase_pose = false;
		has_target_pose = false;
	}
	auto start_time = ros::Time::now();
	while (ros::ok() && ((!has_franka_pose) || (need_target && (!has_target_pose)))){
		ros::spinOnce();
		// the poses come at the controller rate, warn only if one is really not published
		if ((ros::Time::now() - start_time).toSec() > 1.0){
			ROS_WARN_THROTTLE(2.0, "waiting for poses: robot %s, target %s",
				has_franka_pose ? "ok" : "missing",
				(!need_target) ? "not needed" : (has_target_pose ? "ok" : "missing"));
		}
		ros::Duration(0.01).sleep();
	}
	return ros::ok();
}

// --- robot mode, from /franka_state_controller/franka_states. ROBOT_MODE_OTHER until the
//     first message: no motion before the robot is known to be in move mode --- //
uint8_t robot_mode = franka_msgs::FrankaState::ROBOT_MODE_OTHER;
bool robot_stopped = false;	// set by robotReady(): the robot left the move mode, choice 7 is aborted
void robotModeCallback(const franka_msgs::FrankaState::ConstPtr &msg)
{
	robot_mode = msg->robot_mode;
}

geometry_msgs::Pose poseMsg(const Eigen::Affine3d &pose)
{
	geometry_msgs::Pose msg;
	msg.position.x = pose.translation()(0);
	msg.position.y = pose.translation()(1);
	msg.position.z = pose.translation()(2);
	Eigen::Quaterniond quat(pose.linear());
	msg.orientation.x = quat.x();
	msg.orientation.y = quat.y();
	msg.orientation.z = quat.z();
	msg.orientation.w = quat.w();
	return msg;
}

// --- command holding pose, velocities and accelerations zero --- //
panda_controllers::desTrajEE holdCommand(const Eigen::Affine3d &pose)
{
	panda_controllers::desTrajEE cmd;
	cmd.header.stamp = ros::Time::now();
	cmd.position.x = pose.translation()(0);
	cmd.position.y = pose.translation()(1);
	cmd.position.z = pose.translation()(2);
	Eigen::Quaterniond quat(pose.linear());
	cmd.orientation.x = quat.x();
	cmd.orientation.y = quat.y();
	cmd.orientation.z = quat.z();
	cmd.orientation.w = quat.w();
	return cmd;
}

// --- true while the robot is in move mode. Otherwise (reflex, user stop, hand guiding, no
//     franka_states yet) it sets robot_stopped and commands the measured pose until the
//     robot is back in move mode, so that the error recovery does not pull it back to the
//     last commanded pose. The caller must then stop: no motion, no suction, no blow.
//     2026-11-30: after a collision reflex the sequence went on and blew --- //
bool robotReady(ros::Publisher &pub_command)
{
	ros::spinOnce();
	if (robot_mode == franka_msgs::FrankaState::ROBOT_MODE_MOVE) return true;
	robot_stopped = true;
	ROS_ERROR("robot not in move mode (robot_mode %d, see franka_msgs/FrankaState): sequence "
		"aborted, no suction and no blow. Recover the robot, it holds where it is", robot_mode);
	ros::Rate rate(100);
	while (ros::ok() && (robot_mode != franka_msgs::FrankaState::ROBOT_MODE_MOVE)){
		if (has_franka_pose){
			pub_command.publish(holdCommand(franka_pose));
			pose_cmd = franka_pose;
			has_pose_cmd = true;
		}
		rate.sleep();
		ros::spinOnce();
	}
	if (has_franka_pose){
		pub_command.publish(holdCommand(franka_pose));
		pose_cmd = franka_pose;
		has_pose_cmd = true;
	}
	cout<<"robot back in move mode, holding the pose"<<endl;
	return false;
}

// --- minimum jerk cartesian motion, from the last commanded pose (the measured one for the
//     first motion) to pose_d in T seconds --- //
bool moveToPose(ros::Publisher &pub_command, const Eigen::Affine3d &pose_d, double T)
{
	if (T <= 0.0){
		ROS_ERROR("motion duration must be positive, got %f s", T);
		return false;
	}
	// nothing commanded yet: start from where the robot is, ask for a fresh measure
	if (!has_pose_cmd){
		if (!waitForPoses(false)) return false;
		pose_cmd = franka_pose;
		has_pose_cmd = true;
	}
	// frozen copy: pose_cmd changes along the trajectory
	const Eigen::Affine3d pose_start = pose_cmd;

	// - declarations - //
	Eigen::VectorXd pos_start(3), pos_end(3), theta_start(1), theta_end(1);
	Eigen::VectorXd vel_start(3), vel_end(3), dtheta_start(1), dtheta_end(1);
	Eigen::VectorXd pos_t(3), vel_t(3), acc_t(3), theta_t(1), dtheta_t(1), ddtheta_t(1);
	Eigen::VectorXd ZERO_1 = Eigen::VectorXd::Zero(1);
	Eigen::VectorXd ZERO_3 = Eigen::VectorXd::Zero(3);
	Eigen::Quaterniond franka_quat;

	// - common parts - //
	// from the start pose to the desired one
	pos_start << pose_start.translation();
	pos_end << pose_d.translation();
	Eigen::Matrix3d franka_rot = pose_start.linear().transpose() * pose_d.linear();

	// the orientation moves as a single rotation around a fixed axis of the starting frame
	Eigen::AngleAxisd franka_angleAxis(franka_rot);
	double franka_angle = franka_angleAxis.angle();
	Eigen::Vector3d franka_axis = franka_angleAxis.axis();
	// the same axis in the base frame, the one of the commanded angular velocity and
	// acceleration. 2026-11-30: they used the start frame one, ~70 deg off on the tube flips,
	// and the tube lagged up to 37 deg mid-motion
	const Eigen::Vector3d franka_axis_base = pose_start.linear() * franka_axis;
	theta_start << 0.0;
	theta_end << franka_angle;

	// rest to rest motion
	vel_start.setZero();
	vel_end.setZero();
	dtheta_start.setZero();
	dtheta_end.setZero();

	// - trajectory cycle - //
	panda_controllers::desTrajEE cmd;
	ros::Rate rate(500);
	auto start_time = ros::Time::now();

	double t = (ros::Time::now() - start_time).toSec();
	while ((ros::ok()) && (t <= T)) {
		if (!robotReady(pub_command)) return false;
		// interpolation
		pos_t = get_q_minj(t, T, pos_start, pos_end, vel_start, vel_end, ZERO_3, ZERO_3);
		vel_t = get_dq_minj(t, T, pos_start, pos_end, vel_start, vel_end, ZERO_3, ZERO_3);
		acc_t = get_ddq_minj(t, T, pos_start, pos_end, vel_start, vel_end, ZERO_3, ZERO_3);
		theta_t = get_q_minj(t, T, theta_start, theta_end, dtheta_start, dtheta_end, ZERO_1, ZERO_1);
		dtheta_t = get_dq_minj(t, T, theta_start, theta_end, dtheta_start, dtheta_end, ZERO_1, ZERO_1);
		ddtheta_t = get_ddq_minj(t, T, theta_start, theta_end, dtheta_start, dtheta_end, ZERO_1, ZERO_1);

		franka_quat = Eigen::Quaterniond(pose_start.linear()) * Eigen::Quaterniond(Eigen::AngleAxisd(theta_t(0), franka_axis));

		// filling message
		cmd.header.stamp = ros::Time::now();
		cmd.position.x = pos_t(0);
		cmd.position.y = pos_t(1);
		cmd.position.z = pos_t(2);
		cmd.orientation.x = franka_quat.x();
		cmd.orientation.y = franka_quat.y();
		cmd.orientation.z = franka_quat.z();
		cmd.orientation.w = franka_quat.w();
		// velocities
		cmd.velocity.x = vel_t(0);
		cmd.velocity.y = vel_t(1);
		cmd.velocity.z = vel_t(2);
		cmd.ang_vel.x = franka_axis_base(0)*dtheta_t(0);
		cmd.ang_vel.y = franka_axis_base(1)*dtheta_t(0);
		cmd.ang_vel.z = franka_axis_base(2)*dtheta_t(0);
		// accelerations
		cmd.acceleration.x = acc_t(0);
		cmd.acceleration.y = acc_t(1);
		cmd.acceleration.z = acc_t(2);
		cmd.ang_acc.x = franka_axis_base(0)*ddtheta_t(0);
		cmd.ang_acc.y = franka_axis_base(1)*ddtheta_t(0);
		cmd.ang_acc.z = franka_axis_base(2)*ddtheta_t(0);

		// publish message
		pub_command.publish(cmd);
		pose_cmd.translation() = pos_t;
		pose_cmd.linear() = franka_quat.toRotationMatrix();
		rate.sleep();
		// update time
		t = (ros::Time::now() - start_time).toSec();
	}
	return ros::ok();
}

// --- asks the service for the valve time and the launch angle of one throw, and
//     turns them into the robot pose to throw from.
//     target_req and throw_pos are in the ROBOT BASE frame, the service wants the target
//     measured from the throwing point: this is the only place where the two frames meet --- //
bool getThrowingPar(ros::ServiceClient &handtool_client, double m_obj, double e_obj,
					const geometry_msgs::Point &target_req, const Eigen::Vector3d &throw_pos,
					int &valve_us_out, Eigen::Affine3d &pose_d_out,
					double &theta_out, double &azimuth_out)
{
	// - the throw leaves from throw_pos, everything the service sees is relative to it - //
	Eigen::Vector3d target_rel = Eigen::Vector3d(target_req.x, target_req.y, target_req.z)
								- throw_pos;

	handtool_throw::throwing_par_srv srv;
	srv.request.m_obj = m_obj;
	srv.request.energy = e_obj;
	srv.request.target.x = target_rel(0);
	srv.request.target.y = target_rel(1);
	srv.request.target.z = target_rel(2);
	if (!handtool_client.call(srv)){
		ROS_ERROR("Failed to call throw parameters service");
		return false;
	}
	if (!srv.response.answer){
		ROS_ERROR("Throw parameters service could not compute the throwing parameters for this request");
		return false;
	}

	valve_us_out = srv.response.result_valve_us;
	// the service owns the physics only: it answers with the valve time and the launch
	// angle over the horizon, the aiming azimuth is ours and comes from the same vector
	double theta = srv.response.result_theta;
	double azimuth = atan2(target_rel(1), target_rel(0));
	theta_out = theta;
	azimuth_out = azimuth;

	// - aim = reference orientation, tilted up by theta, then turned to the azimuth.
	//   throw_pose.linear() holds the tube horizontal along +x, so it only decides the roll
	//   of the tool (which side the flange stays on) and is left untouched by the aiming - //
	Eigen::Matrix3d aim = Eigen::Matrix3d(Eigen::AngleAxisd(azimuth, Eigen::Vector3d::UnitZ()))
						* Eigen::Matrix3d(Eigen::AngleAxisd(-theta, Eigen::Vector3d::UnitY()))
						* throw_pose.linear();

	pose_d_out.setIdentity();
	pose_d_out.translation() = throw_pos;
	pose_d_out.linear() = aim;

	Eigen::Quaterniond quat(aim);
	std::cout << "Valve time in us:" << valve_us_out << std::endl;
	std::cout << "Aim:" << std::endl;
	std::cout << "  target from the throwing point [m]: [" << target_rel(0) << ", "
		<< target_rel(1) << ", " << target_rel(2) << "]" << std::endl;
	std::cout << "  theta   [deg]: " << theta*180.0/M_PI << std::endl;
	std::cout << "  azimuth [deg]: " << azimuth*180.0/M_PI << std::endl;
	std::cout << "  tube direction: [" << aim(0,0) << ", " << aim(1,0) << ", " << aim(2,0) << "]" << std::endl;
	std::cout << "Position:" << std::endl;
	std::cout << "  x: " << pose_d_out.translation()(0) << std::endl;
	std::cout << "  y: " << pose_d_out.translation()(1) << std::endl;
	std::cout << "  z: " << pose_d_out.translation()(2) << std::endl;
	std::cout << "Orientation:" << std::endl;
	std::cout << "  x: " << quat.x() << std::endl;
	std::cout << "  y: " << quat.y() << std::endl;
	std::cout << "  z: " << quat.z() << std::endl;
	std::cout << "  w: " << quat.w() << std::endl;
	return true;
}

// --- rviz markers of the targets, latched: a flat disc on the target and its name.
//     Visualization only, nothing of the throw depends on it --- //
void addTargetMarker(vector<visualization_msgs::Marker> &markers, const string &name,
					 const geometry_msgs::Point &target)
{
	visualization_msgs::Marker disc;
	disc.header.frame_id = "panda_link0";	// the robot base frame of every target
	disc.header.stamp = ros::Time::now();
	disc.ns = "targets";
	disc.id = markers.size();
	disc.type = visualization_msgs::Marker::CYLINDER;
	disc.action = visualization_msgs::Marker::ADD;
	disc.pose.position = target;
	disc.pose.orientation.w = 1.0;
	disc.scale.x = 0.1;
	disc.scale.y = 0.1;
	disc.scale.z = 0.005;
	disc.color.r = 0.9;
	disc.color.a = 0.8;
	markers.push_back(disc);

	visualization_msgs::Marker text = disc;
	text.ns = "target_names";
	text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
	text.text = name;
	text.pose.position.z += 0.1;
	text.scale.z = 0.06;
	text.color.g = text.color.b = 0.9;
	text.color.a = 1.0;
	markers.push_back(text);
}

void publishTargetMarkers(ros::Publisher &pub_targets, const vector<visualization_msgs::Marker> &markers)
{
	// the latched array replaces the previous one, the markers already in rviz are cleared first
	visualization_msgs::MarkerArray msg;
	visualization_msgs::Marker clear;
	clear.action = visualization_msgs::Marker::DELETEALL;
	msg.markers.push_back(clear);
	msg.markers.insert(msg.markers.end(), markers.begin(), markers.end());
	pub_targets.publish(msg);
}

// --- grabs the object, the vacuum then holds it until the release --- //
void graspObject(ros::Publisher &pub_suct)
{
	// wait
	ros::Duration(pre_suct_time).sleep();
	// suctioning
	pub_suct.publish(empty_msg);
	// time the cup needs to hold the object
	ros::Duration(suct_time).sleep();
}

// --- releases the object: the blow frees the cup and throws --- //
void throwObject(ros::Publisher &pub_throw)
{
	// throwing
	pub_throw.publish(empty_msg);
	ros::Duration(0.1).sleep();
}

// --- waypoint between two poses that turn the tube by up to ~180 deg (pointing down <->
//     aiming up): on the position 'at', with the orientation halfway from a to b, so each
//     of the two segments turns at most ~90 deg. In one segment the backstepping lags more
//     than 60 deg behind (its L is singular at 90 deg) and, close to 180 deg, the rotation
//     axis is barely defined --- //
Eigen::Affine3d halfwayPose(const Eigen::Vector3d &at, const Eigen::Affine3d &a, const Eigen::Affine3d &b)
{
	Eigen::Affine3d pose = Eigen::Affine3d::Identity();
	pose.translation() = at;
	pose.linear() = Eigen::Quaterniond(a.linear()).slerp(0.5, Eigen::Quaterniond(b.linear())).toRotationMatrix();
	return pose;
}

// --- waits on the pose_d until the measured tube axis (x of the tip frame) is within
//     tol_deg of the commanded one, or until timeout. The roll around the tube is not
//     checked, it does not change the throw. err_deg: the last measured error [deg].
//     false: timeout or ros shut down --- //
bool waitTubeAxis(const Eigen::Affine3d &pose_d, double tol_deg, double timeout, double &err_deg)
{
	const Eigen::Vector3d axis_d = pose_d.linear() * Eigen::Vector3d::UnitX();
	const ros::Time start = ros::Time::now();
	ros::Rate rate(100);
	err_deg = 180.0;
	has_franka_pose = false;
	while (ros::ok()){
		ros::spinOnce();
		if (has_franka_pose){
			const Eigen::Vector3d axis = franka_pose.linear() * Eigen::Vector3d::UnitX();
			err_deg = atan2(axis.cross(axis_d).norm(), axis.dot(axis_d)) * 180.0 / M_PI;
			if (err_deg <= tol_deg) return true;
		}
		if ((ros::Time::now() - start).toSec() >= timeout) return false;
		rate.sleep();
	}
	return false;
}

// --- blocks until the user presses enter, false on closed input --- //
bool waitKeyPress(const string &message)
{
	string line;
	cout << message << endl;
	getline(cin, line);
	return !cin.eof();
}


int main(int argc, char **argv)
{       
	ros::init(argc, argv, "testing");
	ros::NodeHandle nh_;

	// a default constructed Affine3d is uninitialized
	franka_pose.setIdentity();
	franka_pose_d.setIdentity();
	default_pose.setIdentity();
	// the throwing pose the service used to hard-code, replaced by '/testing/throw_pose'
	throw_pose.setIdentity();
	throw_pose.translation() = Eigen::Vector3d(0.3, -0.4, 0.35);
	throw_pose.linear() = Eigen::Matrix3d(Eigen::AngleAxisd(M_PI/2.0, Eigen::Vector3d::UnitX()));

	// Subscribers
	ros::Subscriber sub_target = nh_.subscribe("/qualisys/box_target/pose", 1, &targetCallback);
	ros::Subscriber sub_franka_base = nh_.subscribe("/qualisys/mpc_franka/pose", 1, &frankaBaseCallback);
	ros::Subscriber sub_franka = nh_.subscribe("/backstepping_controller/franka_pose", 1, &frankaCallback);
	ros::Subscriber sub_mode = nh_.subscribe("/franka_state_controller/franka_states", 1, &robotModeCallback);

	// Publishers
	ros::Publisher pub_throw = nh_.advertise<std_msgs::Empty>("arduino/blowing_off", 1); 
	ros::Publisher pub_suct = nh_.advertise<std_msgs::Empty>("arduino/suctioning", 1); 
	ros::Publisher pub_reg = nh_.advertise<std_msgs::UInt8>("arduino/duty_cycle", 1); 
	ros::Publisher pub_valve = nh_.advertise<std_msgs::UInt32>("arduino/valve", 1);
	ros::Publisher pub_command = nh_.advertise<panda_controllers::desTrajEE>("/backstepping_controller/command_cartesian", 1);
	ros::Publisher pub_targets = nh_.advertise<visualization_msgs::MarkerArray>("throw_targets", 1, true);
	// one message per throw of choice 7, for the rosbag of the experiment
	ros::Publisher pub_record = nh_.advertise<handtool_throw::throw_record>("throw_record", 10);
	// handtool service
	ros::ServiceClient handtool_client = nh_.serviceClient<handtool_throw::throwing_par_srv>("handtool_throw_service");
	// parameters from yaml
	if (!nh_.getParam("/testing/pre_suct_time", pre_suct_time)) {
		ROS_WARN("Failed to get param");
	}
	if (!nh_.getParam("/testing/suct_time", suct_time)) {
		ROS_WARN("Failed to get param");
	}
	if (!nh_.getParam("/testing/valve_us", valve_us)) {
		ROS_WARN("Failed to get param");
	}
	if (!nh_.getParam("/testing/duty_regulator", duty_regulator)) {
		ROS_WARN("Failed to get param");
	}
	// - object sequence parameters, the object list itself is read at every run of choice 7 - //
	XmlRpc::XmlRpcValue default_pose_par;
	if (!nh_.getParam("/testing/default_pose", default_pose_par)){
		ROS_WARN("Failed to get param '/testing/default_pose', choice 7 stays disabled");
	}else if (!getPose(default_pose_par, default_pose)){
		ROS_WARN("Malformed param '/testing/default_pose', choice 7 stays disabled");
	}else{
		has_default_pose = true;
	}
	vector<double> approach_offset_par;
	if (nh_.getParam("/testing/approach_offset", approach_offset_par) && (approach_offset_par.size() == 3)){
		approach_offset = Eigen::Vector3d(approach_offset_par[0], approach_offset_par[1], approach_offset_par[2]);
	}else{
		ROS_WARN("Failed to get param '/testing/approach_offset', keeping [%f, %f, %f] m",
			approach_offset(0), approach_offset(1), approach_offset(2));
	}
	vector<double> box_target_offset_par;
	if (nh_.getParam("/testing/box_target_offset", box_target_offset_par) && (box_target_offset_par.size() == 3)){
		box_target_offset = Eigen::Vector3d(box_target_offset_par[0], box_target_offset_par[1], box_target_offset_par[2]);
	}
	ROS_INFO("qualisys targets: box_target origin + [%.3f, %.3f, %.3f] m in the box frame",
		box_target_offset(0), box_target_offset(1), box_target_offset(2));
	vector<double> throw_position_par;
	if (nh_.getParam("/testing/throw_position", throw_position_par) && (throw_position_par.size() == 3)){
		throw_position = Eigen::Vector3d(throw_position_par[0], throw_position_par[1], throw_position_par[2]);
		has_throw_position = true;
	}else{
		ROS_WARN("Failed to get param '/testing/throw_position' [x, y, z], choice 7 stays disabled");
	}
	if (!nh_.getParam("/testing/move_time", move_time)) {
		ROS_WARN("Failed to get param");
	}
	if (!nh_.getParam("/testing/approach_time", approach_time)) {
		ROS_WARN("Failed to get param");
	}
	if (!nh_.getParam("/testing/throw_angle_tol", throw_angle_tol)) {
		ROS_WARN("Failed to get param '/testing/throw_angle_tol', keeping %.1f deg", throw_angle_tol);
	}
	if (!nh_.getParam("/testing/throw_settle_timeout", throw_settle_timeout)) {
		ROS_WARN("Failed to get param '/testing/throw_settle_timeout', keeping %.1f s", throw_settle_timeout);
	}
	if (!nh_.getParam("/optimization/energy_pitch_coeff", energy_pitch_coeff)) {
		ROS_WARN("Failed to get param '/optimization/energy_pitch_coeff', /throw_record will carry NaN");
	}
	// - pose the object is thrown from, the built in one is kept if the yaml has none - //
	XmlRpc::XmlRpcValue throw_pose_par;
	if (!nh_.getParam("/testing/throw_pose", throw_pose_par)){
		ROS_WARN("Failed to get param '/testing/throw_pose', using the default");
	}else if (!getPose(throw_pose_par, throw_pose)){
		ROS_WARN("Malformed param '/testing/throw_pose', using the default");
	}
	ROS_INFO("choices 5 and 6 throw from [%.3f, %.3f, %.3f] m, choice 7 from [%.3f, %.3f, %.3f] m",
		throw_pose.translation()(0), throw_pose.translation()(1), throw_pose.translation()(2),
		throw_position(0), throw_position(1), throw_position(2));
	// - the aiming is R_throw = Rz(azimuth)*Ry(-theta)*throw_pose.orientation, it points the
	//   tube at the target only if the reference keeps the tube horizontal along the base +x - //
	Eigen::Vector3d ref_tube = throw_pose.linear() * Eigen::Vector3d::UnitX();
	if ((ref_tube - Eigen::Vector3d::UnitX()).norm() > 1e-3){
		ROS_WARN("the orientation of '/testing/throw_pose' puts the tube along [%.3f, %.3f, %.3f] "
			"instead of [1, 0, 0]: the throws will NOT aim at the target. It must keep the tube "
			"horizontal along the base +x, it only decides the roll around the tube axis",
			ref_tube(0), ref_tube(1), ref_tube(2));
	}
	// wait
	ros::Duration(1.0).sleep();

	std::cout << "Welcome to the hand-tool testing"<< std::endl;
	int choice;
	while(ros::ok()){
		cout<<"choice:   (1: set times (pre-suct,suct),  2: set regulator,  3: set valve time (us),  4: suck&throw,  5: get throw par,  6: throw loop,  7: objects sequence) "<<endl;
		cin>>choice;
		// stop on closed input, do not spin on a bad one
		if (cin.eof()){
			cout<<"input closed, exiting"<<endl;
			break;
		}
		if (cin.fail()){
			cin.clear();
			cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
			ROS_WARN("Invalid choice, expected a number");
			continue;
		}
		// while (!ready) ros::spinOnce();
		if (choice == 1){
			// --- set times --- //
			cin >> pre_suct_time;
			cin >> suct_time;
			ros::Duration(0.1).sleep();
		}else if (choice == 2){
			// --- set duty-cycle of regulator --- //
			cin >> duty_regulator;
			regulator_msg.data = duty_regulator;
			pub_reg.publish(regulator_msg);
			ros::Duration(0.1).sleep();
		}else if (choice == 3){
			// --- set valve time --- //
			cin >> valve_us;
			valve_msg.data = valve_us;
			pub_valve.publish(valve_msg);
			ros::Duration(0.1).sleep();
		}else if (choice == 4){
			// --- suck and throw cycle --- //
			graspObject(pub_suct);
			throwObject(pub_throw);
		}else if (choice == 5){
			// --- get parameters for handtool throwing --- //
			cout << "insert object weight, horizontal launch energy E0 and target x, y, z positions (m_obj E0 x y z):" << endl;
			double m_obj, e_obj;
			geometry_msgs::Point target_req;
			cin >> m_obj;
			cin >> e_obj;
			cin >> target_req.x;
			cin >> target_req.y;
			cin >> target_req.z;
			// the solution is printed by the helper, nothing else to do here
			int valve_opt;
			Eigen::Affine3d pose_opt;
			double theta_opt, azimuth_opt;
			getThrowingPar(handtool_client, m_obj, e_obj, target_req, throw_pose.translation(), valve_opt, pose_opt, theta_opt, azimuth_opt);
			vector<visualization_msgs::Marker> markers;
			addTargetMarker(markers, "target", target_req);
			publishTargetMarkers(pub_targets, markers);
			ros::Duration(0.1).sleep();
		}else if (choice == 6){
			// --- Complete throwing cycle --- //
			// - get mass of object - //
			cout<<"insert object weight and horizontal launch energy E0 (m_obj E0): "<<endl;
			double m_obj, e_obj;
			cin >> m_obj;
			cin >> e_obj;

			// - get target box position and current robot pose - //
			cout<<"waiting for target and robot poses..."<<endl;
			if (!waitForPoses(true)) break;

			// - get throwing parameters - //
			vector<visualization_msgs::Marker> markers;
			addTargetMarker(markers, "target", target);
			publishTargetMarkers(pub_targets, markers);
			double theta_d, azimuth_d;
			if (!getThrowingPar(handtool_client, m_obj, e_obj, target, throw_pose.translation(), valve_us, franka_pose_d, theta_d, azimuth_d)){
				ROS_ERROR("no throwing parameters, no command is sent");
				continue;
			}
			// - set valve optimal time - //
			valve_msg.data = valve_us;
			pub_valve.publish(valve_msg);

			// --- go to throwing pose, back to the menu without throwing if the motion fails --- //
			if (!moveToPose(pub_command, franka_pose_d, move_time)) continue;

			// - throw - //
			graspObject(pub_suct);
			throwObject(pub_throw);
		}else if (choice == 7){
			// --- automatic sequence over the objects listed in the yaml --- //
			// default pose, then for every object:
			//   approach -> grasp -> suck -> retreat -> waypoint -> throwing pose -> throw
			//   -> key press
			// and back to the default pose at the end. The robot goes from one throwing pose
			// to the next approach pose directly, through the waypoint: the default pose is
			// low and the trip there passes close to the rack.
			// every object is thrown from the same point, throw_position
			if (!has_default_pose){
				ROS_ERROR("no valid '/testing/default_pose', fill it in the objects yaml first");
				continue;
			}
			if (!has_throw_position){
				ROS_ERROR("no valid '/testing/throw_position', fill it in the objects yaml first");
				continue;
			}
			// re-read the list at every run, the yaml can be reloaded with rosparam meanwhile
			vector<Object> objects;
			if (!loadObjects(nh_, objects)) continue;
			// the whole list is thrown 'iterations' times, always in the order of the yaml
			int iterations = 1;
			nh_.getParam("/testing/iterations", iterations);
			if (iterations < 1){
				ROS_ERROR("'/testing/iterations' is %d, it must be at least 1", iterations);
				continue;
			}

			// - the targets known in advance on rviz, the measured ones are added when known - //
			vector<visualization_msgs::Marker> target_markers;
			for (const Object &obj : objects){
				if (obj.has_target) addTargetMarker(target_markers, obj.name, obj.target);
			}
			publishTargetMarkers(pub_targets, target_markers);

			// drop the newline left by 'cin >> choice', the first key press would eat it
			cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

			robot_stopped = false;
			cout<<"going to the default position..."<<endl;
			if (!moveToPose(pub_command, default_pose, move_time)) continue;
			// the robot leaves every throw on its throwing pose: the next motion starts
			// from there, through the waypoint
			bool at_throw_pose = false;
			Eigen::Affine3d last_throw_pose;

			// one flat loop over iterations x objects: a 'break' still aborts the whole run
			const size_t n_throws = iterations * objects.size();
			for (size_t n = 0; (n < n_throws) && ros::ok(); n++){
				const size_t i = n % objects.size();
				const int iteration = n / objects.size() + 1;
				const Object &obj = objects[i];
				cout<<"--- iteration "<<iteration<<"/"<<iterations<<", object "<<(i+1)<<"/"<<objects.size()
					<<": "<<obj.name<<" (mass "<<obj.m_obj<<" kg, energy "<<obj.e_obj<<" J) ---"<<endl;

				// what /throw_record keeps of this throw, filled along the way and published at the blow
				handtool_throw::throw_record record;
				record.iteration = iteration;
				record.object_index = i + 1;
				record.object_name = obj.name;
				record.mass = obj.m_obj;
				record.energy = obj.e_obj;
				record.energy_pitch_coeff = energy_pitch_coeff;

				// - target: the one of the yaml, or the measured one if the yaml has none - //
				geometry_msgs::Point target_obj;
				if (obj.has_target){
					target_obj = obj.target;
				}else{
					cout<<"no target in the yaml, waiting for the qualisys poses..."<<endl;
					if (!waitForPoses(true)) break;
					target_obj = target;	// filled by targetCallback, robot base frame
					record.target_from_qualisys = true;
					record.base_qualisys = base_qualisys_used;
					record.box_qualisys = box_qualisys_used;
					record.box_target_offset.x = box_target_offset(0);
					record.box_target_offset.y = box_target_offset(1);
					record.box_target_offset.z = box_target_offset(2);
					addTargetMarker(target_markers, obj.name, target_obj);
					publishTargetMarkers(pub_targets, target_markers);
				}
				cout<<"target: ["<<target_obj.x<<", "<<target_obj.y<<", "<<target_obj.z<<"] m"<<endl;

				// - throwing parameters first: a failure must not leave the object grabbed - //
				int valve_obj;
				Eigen::Affine3d throw_pose_obj;
				double theta_obj, azimuth_obj;
				if (!getThrowingPar(handtool_client, obj.m_obj, obj.e_obj, target_obj, throw_position, valve_obj, throw_pose_obj, theta_obj, azimuth_obj)){
					ROS_ERROR("%s: no throwing parameters, object skipped", obj.name.c_str());
					continue;
				}
				// - set valve optimal time - //
				valve_us = valve_obj;
				valve_msg.data = valve_us;
				pub_valve.publish(valve_msg);

				// - the object is approached and left along approach_offset, expressed in the
				//   TIP frame of the grasping pose: -x moves the tool away from the object - //
				Eigen::Affine3d approach_pose = obj.grasp_pose * Eigen::Translation3d(approach_offset);

				// - reach the object, through the approach pose. From the last throwing pose
				//   the tube turns from aiming up to pointing down: waypoint first - //
				cout<<"reaching the object..."<<endl;
				if (at_throw_pose){
					if (!moveToPose(pub_command, halfwayPose(last_throw_pose.translation(), last_throw_pose, approach_pose), move_time)) break;
					at_throw_pose = false;
				}
				if (!moveToPose(pub_command, approach_pose, move_time)) break;
				if (!moveToPose(pub_command, obj.grasp_pose, approach_time)) break;

				// - grab it, the vacuum holds until the throw - //
				if (!robotReady(pub_command)) break;
				cout<<"grabbing the object..."<<endl;
				graspObject(pub_suct);

				// - leave the grasping place before moving away - //
				if (!moveToPose(pub_command, approach_pose, approach_time)) break;

				// - to the throwing pose, through the waypoint on the throwing position - //
				cout<<"going to the throwing pose..."<<endl;
				if (!moveToPose(pub_command, halfwayPose(throw_position, approach_pose, throw_pose_obj), move_time)) break;
				if (!moveToPose(pub_command, throw_pose_obj, move_time)) break;

				// - the trajectory ends with the tube 20-30 deg short of the commanded pitch on
				//   the steep throws, and on a lob every degree too flat sends the object
				//   3-11 cm long: blow only once the tube points where commanded - //
				double axis_err;
				const ros::Time settle_start = ros::Time::now();
				const bool settled = waitTubeAxis(throw_pose_obj, throw_angle_tol, throw_settle_timeout, axis_err);
				const double settle_time = (ros::Time::now() - settle_start).toSec();
				if (!ros::ok() || !robotReady(pub_command)) break;
				if (settled){
					cout<<"tube axis within "<<axis_err<<" deg of the command after "<<settle_time<<" s"<<endl;
				}else{
					ROS_WARN("%s: tube axis still %.2f deg from the command after %.1f s, thrown anyway",
						obj.name.c_str(), axis_err, throw_settle_timeout);
				}

				// - throw - //
				cout<<"throwing..."<<endl;
				// the measured pose is the last one waitTubeAxis and robotReady spun in
				record.header.stamp = ros::Time::now();
				record.target = target_obj;
				record.valve_us = valve_obj;
				record.theta = theta_obj;
				record.azimuth = azimuth_obj;
				record.pose_cmd = poseMsg(throw_pose_obj);
				record.pose_measured = poseMsg(franka_pose);
				record.settled = settled;
				record.settle_time = settle_time;
				throwObject(pub_throw);
				pub_record.publish(record);
				at_throw_pose = true;
				last_throw_pose = throw_pose_obj;

				// - the next object is started by hand, the robot waits on the throwing pose - //
				if (!waitKeyPress("object thrown, press enter to continue")) break;
			}
			// - back to the default position, from the last throwing pose through its waypoint - //
			if (at_throw_pose && ros::ok() && !robot_stopped){
				cout<<"going back to the default position..."<<endl;
				if (moveToPose(pub_command, halfwayPose(last_throw_pose.translation(), last_throw_pose, default_pose), move_time)){
					moveToPose(pub_command, default_pose, move_time);
				}
			}
			cout<<"objects sequence ended"<<endl;
		}
	}
}

// Callback for franka base
void frankaBaseCallback(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
	franka_pos_qualisys = Eigen::Vector3d(
		msg->pose.position.x,
		msg->pose.position.y,
		msg->pose.position.z);
		
	franka_quat_qualisys = Eigen::Quaterniond(
		msg->pose.orientation.w,
		msg->pose.orientation.x,
		msg->pose.orientation.y,
		msg->pose.orientation.z);
		
	has_frankaBase_pose = true;
}

// callback for target box
void targetCallback(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
	if (!has_frankaBase_pose)
	{
		ROS_WARN_THROTTLE(1.0, "Qualisys: robot pose not yet received");
		return;
	}

	// - box pose in the qualisys frame, the aimed point is offset in the box frame - //
	Eigen::Vector3d p_box_qualisys(
		msg->pose.position.x,
		msg->pose.position.y,
		msg->pose.position.z);
	Eigen::Quaterniond quat_box_qualisys(
		msg->pose.orientation.w,
		msg->pose.orientation.x,
		msg->pose.orientation.y,
		msg->pose.orientation.z);
	Eigen::Vector3d p_target_qualisys = p_box_qualisys + quat_box_qualisys.normalized() * box_target_offset;

	// - then in the robot base frame: the 'mpc_franka' body is panda_link0 - //
	Eigen::Vector3d p_rel = franka_quat_qualisys.normalized().inverse() *
							(p_target_qualisys - franka_pos_qualisys);

	target.x = p_rel(0);
	target.y = p_rel(1);
	target.z = p_rel(2);
	// the measure this target comes from, for /throw_record
	base_qualisys_used.position.x = franka_pos_qualisys(0);
	base_qualisys_used.position.y = franka_pos_qualisys(1);
	base_qualisys_used.position.z = franka_pos_qualisys(2);
	base_qualisys_used.orientation.x = franka_quat_qualisys.x();
	base_qualisys_used.orientation.y = franka_quat_qualisys.y();
	base_qualisys_used.orientation.z = franka_quat_qualisys.z();
	base_qualisys_used.orientation.w = franka_quat_qualisys.w();
	box_qualisys_used = msg->pose;

	has_target_pose = true;

}

// Callback for franka robot
void frankaCallback(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
	franka_pose.translation() = Eigen::Vector3d(
		msg->pose.position.x,
		msg->pose.position.y,
		msg->pose.position.z);
		
	Eigen::Quaterniond quat(
		msg->pose.orientation.w,
		msg->pose.orientation.x,
		msg->pose.orientation.y,
		msg->pose.orientation.z);
	franka_pose.linear() = quat.toRotationMatrix();
		
	has_franka_pose = true;
}
