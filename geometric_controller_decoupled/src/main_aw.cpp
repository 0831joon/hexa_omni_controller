#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/actuator_motors.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_control_mode.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <px4_msgs/msg/vehicle_angular_velocity.hpp>
#include <px4_msgs/msg/vehicle_attitude.hpp>
#include <px4_msgs/msg/vehicle_thrust_setpoint.hpp>
#include <px4_msgs/msg/vehicle_torque_setpoint.hpp>
#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/srv/vehicle_command.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <stdint.h>
#include <Eigen/Dense>
#include <unsupported/Eigen/MatrixFunctions>
#include <chrono>
#include <iostream>
#include <string>
#include <std_msgs/msg/int32.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include "so3_utils.hpp"
#include <cmath>

using namespace std::chrono;
using namespace std::chrono_literals;
using namespace px4_msgs::msg;

class MotorControl : public rclcpp::Node
{
   public:
      MotorControl(std::string px4_namespace) :
         Node("motor_control_srv"),
            state_{State::init},
            service_result_{0},
            service_done_{false}
	{
      // QoS setup
      rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
      auto qos_sub = rclcpp::QoS(
         rclcpp::QoSInitialization(qos_profile.history, qos_profile.depth),
         qos_profile
      );

      rclcpp::QoS qos_pub(rclcpp::KeepLast(10));   // 최신 10개 메시지 유지
      qos_pub.reliable();                          // 신뢰성 높은 전송
      qos_pub.durability_volatile();               // 데이터  지속성 없음

      // Subscribe
      vehicle_odometry_subscriber_ = this->create_subscription<VehicleOdometry>(
         px4_namespace + "out/vehicle_odometry", qos_sub,
         std::bind(&MotorControl::vehicle_odometry_callback, this, std::placeholders::_1));
      vehicle_angular_velocity_subscriber_ = this->create_subscription<VehicleAngularVelocity>(
         px4_namespace + "out/vehicle_angular_velocity", qos_sub,
         std::bind(&MotorControl::vehicle_angular_velocity_callback, this, std::placeholders::_1));
      vehicle_attitude_subscriber_ = this->create_subscription<VehicleAttitude>(
         px4_namespace + "out/vehicle_attitude", qos_sub,
         std::bind(&MotorControl::vehicle_attitude_callback, this, std::placeholders::_1));
      ui_command_subscriber_ = this->create_subscription<std_msgs::msg::Int32>(
         "ui_command", qos_sub,
         std::bind(&MotorControl::ui_command_callback, this, std::placeholders::_1));
      
      // Publish
      offboard_control_mode_publisher_ = this->create_publisher<OffboardControlMode>(px4_namespace+"in/offboard_control_mode", qos_pub);
      actuator_motors_publisher_ = this->create_publisher<ActuatorMotors>(px4_namespace+"in/actuator_motors", qos_pub);
      actuator_servos_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("/actuator_servos", qos_pub);
      // thrust_publisher_ = this->create_publisher<VehicleThrustSetpoint>(px4_namespace+"in/vehicle_thrust_setpoint", qos_pub);
      // torque_publisher_ = this->create_publisher<VehicleTorqueSetpoint>(px4_namespace+"in/vehicle_torque_setpoint", qos_pub);
      
      // Publish for Record
      // pos_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/record/pos", qos_pub);
      // rpy_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/record/rpy", qos_pub);
      // vel_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/record/vel", qos_pub);
      // omg_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/record/omg", qos_pub);
      // pos_des_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/record/pos_des", qos_pub);
      // vel_des_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/record/vel_des", qos_pub);
      // omg_des_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/record/omg_des", qos_pub);
      // rpy_des_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/record/rpy_des", qos_pub);
      odometry_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/record/odometry", qos_pub);
      odometry_des_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("/record/odometry_des", qos_pub);
      body_force_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/record/force", qos_pub);
      body_torque_publisher_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/record/torque", qos_pub);

      // Client
      vehicle_command_client_ = this->create_client<px4_msgs::srv::VehicleCommand>(px4_namespace+"vehicle_command");

      // Wait for PX4 connection
      RCLCPP_INFO(this->get_logger(), "Starting Direct Motor Control example with PX4 services");
      RCLCPP_INFO_STREAM(this->get_logger(), "Waiting for " << px4_namespace << "vehicle_command service");
      while (!vehicle_command_client_->wait_for_service(1s)) {
      if (!rclcpp::ok()) {
            RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting for the service. Exiting.");
            return;
         }
         RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
      }
      load_parameters();

      Flightflag = false;

      pos_des(0,0) = 0.0;
      pos_des(1,0) = 0.0;
      pos_des(2,0) = 0.0;

      vel_des(0,0) = 0.0;
      vel_des(1,0) = 0.0;
      vel_des(2,0) = 0.0;

      Rotation_matrix_des.setIdentity();
      prev_Rotation_matrix_des.setIdentity();

      omega_des(0,0) = 0.0;
      omega_des(1,0) = 0.0;
      omega_des(2,0) = 0.0;

      omega_des_dot(0,0) = 0.0;
      omega_des_dot(1,0) = 0.0;
      omega_des_dot(2,0) = 0.0;

      prev_omega_des(0,0) = 0.0;
      prev_omega_des(1,0) = 0.0;
      prev_omega_des(2,0) = 0.0;

      offboard_e1 = 0;
      offboard_e2 = 0;
      offboard_e3 = 0;

      ui_flag = 0;
      offboard_cm = 0;

      Thrust_Torque(0,0) = 0.0;
      Thrust_Torque(1,0) = 0.0;
      Thrust_Torque(2,0) = 0.0;
      Thrust_Torque(3,0) = 0.0;
      Thrust_Torque(4,0) = 0.0;
      Thrust_Torque(5,0) = 0.0;
      Actuator_motors(0,0) = 0.0;
      Actuator_motors(1,0) = 0.0;
      Actuator_motors(2,0) = 0.0;
      Actuator_motors(3,0) = 0.0;
      Actuator_motors(4,0) = 0.0;
      Actuator_motors(5,0) = 0.0;
      Actuator_servos(0,0) = 0.0;
      Actuator_servos(1,0) = 0.0;
      Actuator_servos(2,0) = 0.0;
      Actuator_servos(3,0) = 0.0;
      Actuator_servos(4,0) = 0.0;
      Actuator_servos(5,0) = 0.0;

      R_vehicle_odometry_init.setIdentity();
      R_vehicle_attitude_init.setIdentity();
      p_vehicle_odometry_init(0,0) = 0.0;
      p_vehicle_odometry_init(1,0) = 0.0;
      p_vehicle_odometry_init(2,0) = 0.0;

      e_t_i.setZero();
      e_r_i.setZero();
      e3.setZero();
      e3(2,0) = 1.0;

      timestamp_sec = 0;
      prev_timestamp_sec = 0;

      // Main timer callback function
      timer_ = this->create_wall_timer(5ms, std::bind(&MotorControl::timer_callback, this));
   }

   	void switch_to_offboard_mode();
   	void arm();
   	void disarm();
	   void declare_parameters();
      void load_parameters();
   	void initialize_des();

private:
   enum class State{
      init,
      offboard_requested,
      offboard_entered,
      wait_for_stable_offboard_mode,
      arm_requested,
      armed,
      flight
   } state_;
   	
   uint8_t service_result_;
   bool service_done_;
   rclcpp::TimerBase::SharedPtr timer_;

   // Publisher
	rclcpp::Publisher<OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
	rclcpp::Publisher<ActuatorMotors>::SharedPtr actuator_motors_publisher_;
	rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr actuator_servos_publisher_;
   // rclcpp::Publisher<VehicleThrustSetpoint>::SharedPtr thrust_publisher_;
	// rclcpp::Publisher<VehicleTorqueSetpoint>::SharedPtr torque_publisher_;

   // Publisher for Record
   rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
   rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_des_publisher_;
	rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr body_force_publisher_;
	rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr body_torque_publisher_;

   // Subscriber
	// rclcpp::Subscription<VehicleOdometry>::SharedPtr vehicle_visual_odometry_subscriber_;
	rclcpp::Subscription<VehicleOdometry>::SharedPtr vehicle_odometry_subscriber_;
	rclcpp::Subscription<VehicleAttitude>::SharedPtr vehicle_attitude_subscriber_;
	rclcpp::Subscription<VehicleAngularVelocity>::SharedPtr vehicle_angular_velocity_subscriber_;
	// rclcpp::Subscription<SensorCombined>::SharedPtr imu_subscriber_;
	// rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr optitrack_odometry_subscriber_;
	rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr ui_command_subscriber_;
	rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedPtr vehicle_command_client_;

   // Variables
   double m_b;
   Eigen::Matrix<double, 3, 3> J_b;
   double g;
   double t_max;
   double d, c_tau_f;
   // double T_max;
   // Eigen::Matrix<double, 3, 1> Tau_max;

   double aw_pos_freeze_on{0.35};
   double aw_pos_freeze_off{0.25};
   double aw_rot_freeze_on{0.60};
   double aw_rot_freeze_off{0.45};

   bool pos_int_frozen_{false};
   bool rot_int_frozen_{false};



   Eigen::Matrix<double, 3, 3> K_t_p, K_t_i, K_t_d, K_r_p, K_r_i, K_r_d;
   Eigen::Matrix<double, 3, 1> pos, vel, pos_des, vel_des;
	Eigen::Matrix<double, 3, 3> Rotation_matrix, Rotation_matrix_des, prev_Rotation_matrix_des;
	Eigen::Matrix<double, 3, 1> omega, omega_des, prev_omega_des, omega_des_dot;
   Eigen::Matrix<double, 3, 1> e_t_p, e_t_d, e_t_i, e_r_p, e_r_d, e_r_i, e3;
   Eigen::Matrix<double, 6, 12> A;
   Eigen::Matrix<double, 12, 6> A_pinv;
   Eigen::Matrix<double, 12, 12> W;

	Eigen::Matrix<double, 6, 1> Thrust_Torque;
	Eigen::Matrix<double, 6, 1> Actuator_motors, Actuator_servos;

   bool wall_flag;

	bool Flightflag;

	double prev_timestamp_sec;
	double timestamp_sec;

	double dz_takeoff, dxy, dz, drot;
	double offboard_e1, offboard_e2, offboard_e3, offboard_cm, ui_flag;
	Eigen::Matrix<double, 3, 3> R_vehicle_odometry_init, R_vehicle_attitude_init;
   Eigen::Matrix<double, 3, 1> p_vehicle_odometry_init;

	void publish_offboard_control_mode(double offboard_cm);
	void publish_actuator_motors();
   void publish_actuator_servos();
	// void publish_thrust();
	// void publish_torque();

   void record_state();

	void vehicle_odometry_callback(const VehicleOdometry::SharedPtr msg);
	// void vehicle_visual_odometry_callback(const VehicleOdometry::SharedPtr msg);
	void vehicle_attitude_callback(const VehicleAttitude::SharedPtr msg);
	void vehicle_angular_velocity_callback(const VehicleAngularVelocity::SharedPtr msg);
	// void imu_callback(const SensorCombined::SharedPtr msg);
	// void optitrack_odometry_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
	void request_vehicle_command(uint16_t command, float param1 = 0.0, float param2 = 0.0);
	void response_callback(rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedFuture future);
	void timer_callback(void);
	void compute_actuator_thrust_torque();
   void compute_actuator_thrust_servo();
	void ui_command_callback(const std_msgs::msg::Int32::SharedPtr msg);
};

void MotorControl::load_parameters()
{
   // Initialize parameters
	this->declare_parameter<double>("m_b", 1.0);
	this->declare_parameter<std::vector<double>>("K_t_p", {1.0, 1.0, 1.0});
	this->declare_parameter<std::vector<double>>("K_t_i", {1.0, 1.0, 1.0});
	this->declare_parameter<std::vector<double>>("K_t_d", {1.0, 1.0, 1.0});
	this->declare_parameter<std::vector<double>>("K_r_p", {1.0, 1.0, 1.0});
	this->declare_parameter<std::vector<double>>("K_r_i", {1.0, 1.0, 1.0});
	this->declare_parameter<std::vector<double>>("K_r_d", {1.0, 1.0, 1.0});
	this->declare_parameter<double>("g", 9.81);
	this->declare_parameter<double>("J_bx", 0.01);
	this->declare_parameter<double>("J_by", 0.01);
	this->declare_parameter<double>("J_bz", 0.01);
	// this->declare_parameter<double>("T_max", 1.0);
	// this->declare_parameter<double>("Tau_max_x", 1.0);
	// this->declare_parameter<double>("Tau_max_y", 1.0);
	// this->declare_parameter<double>("Tau_max_z", 1.0);
	this->declare_parameter<double>("d", 1.0);
	this->declare_parameter<double>("c_tau_f", 1.0);
	this->declare_parameter<std::vector<double>>("W_diag", {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0});
	this->declare_parameter<double>("t_max", 1.0);
	this->declare_parameter<double>("dz_takeoff", 1.0);
	this->declare_parameter<double>("dxy", 1.0);
	this->declare_parameter<double>("dz", 1.0);
	this->declare_parameter<double>("drot", 1.0);

   this->declare_parameter<double>("aw_pos_freeze_on",  0.35);
   this->declare_parameter<double>("aw_pos_freeze_off", 0.25);
   this->declare_parameter<double>("aw_rot_freeze_on",  0.60);
   this->declare_parameter<double>("aw_rot_freeze_off", 0.45);
   
   // Load parameters
   m_b = this->get_parameter("m_b").as_double();
   J_b = Eigen::Matrix3d::Zero();
   J_b(0, 0) = this->get_parameter("J_bx").as_double();
   J_b(1, 1) = this->get_parameter("J_by").as_double();
   J_b(2, 2) = this->get_parameter("J_bz").as_double();
   g = this->get_parameter("g").as_double();
	// T_max = this->get_parameter("T_max").as_double();
	// Tau_max(0, 0) = this->get_parameter("Tau_max_x").as_double();
	// Tau_max(1, 0) = this->get_parameter("Tau_max_y").as_double();
	// Tau_max(2, 0) = this->get_parameter("Tau_max_z").as_double();
	t_max = this->get_parameter("t_max").as_double();
	dz_takeoff = this->get_parameter("dz_takeoff").as_double();
	dxy = this->get_parameter("dxy").as_double();
	dz = this->get_parameter("dz").as_double();
	drot = this->get_parameter("drot").as_double();
	drot = drot * M_PI / 180.0;

   std::vector<double> k_t_p = this->get_parameter("K_t_p").as_double_array();
   K_t_p = Eigen::Matrix3d::Zero();
   for (int i = 0; i < 3; ++i) {
      K_t_p(i, i) = k_t_p[i];
   }
   std::vector<double> k_t_i = this->get_parameter("K_t_i").as_double_array();
   K_t_i = Eigen::Matrix3d::Zero();
   for (int i = 0; i < 3; ++i) {
      K_t_i(i, i) = k_t_i[i];
   }
   std::vector<double> k_t_d = this->get_parameter("K_t_d").as_double_array();
   K_t_d = Eigen::Matrix3d::Zero();
   for (int i = 0; i < 3; ++i) {
      K_t_d(i, i) = k_t_d[i];
   }
   std::vector<double> k_r_p = this->get_parameter("K_r_p").as_double_array();
   K_r_p = Eigen::Matrix3d::Zero();
   for (int i = 0; i < 3; ++i) {
      K_r_p(i, i) = k_r_p[i];
   }
   std::vector<double> k_r_i = this->get_parameter("K_r_i").as_double_array();
   K_r_i = Eigen::Matrix3d::Zero();
   for (int i = 0; i < 3; ++i) {
      K_r_i(i, i) = k_r_i[i];
   }
   std::vector<double> k_r_d = this->get_parameter("K_r_d").as_double_array();
   K_r_d = Eigen::Matrix3d::Zero();
   for (int i = 0; i < 3; ++i) {
      K_r_d(i, i) = k_r_d[i];
   }

   aw_pos_freeze_on  = this->get_parameter("aw_pos_freeze_on").as_double();
   aw_pos_freeze_off = this->get_parameter("aw_pos_freeze_off").as_double();
   aw_rot_freeze_on  = this->get_parameter("aw_rot_freeze_on").as_double();
   aw_rot_freeze_off = this->get_parameter("aw_rot_freeze_off").as_double();


   std::vector<double> w_diag = this->get_parameter("W_diag").as_double_array();
   W = Eigen::Matrix<double, 12, 12>::Zero();
   for (int i = 0; i < 12; ++i) {
      W(i, i) = w_diag[i];
   }

   A = Eigen::Matrix<double, 6, 12>::Zero();
   d = this->get_parameter("d").as_double();
   c_tau_f = this->get_parameter("c_tau_f").as_double();
   double c60 = 0.5;
   double s60 = 0.5 * std::sqrt(3.0);
   
   // ---- A1 (cols 0~5) ----
                        A(0,1) = -c60;                               A(0,3) = -1;                              A(0,5) = -c60;
                        A(1,1) = -s60;                                                                         A(1,5) =  s60;
   A(2,0) = -1;                                 A(2,2) = -1;                              A(2,4) = -1;
   A(3,0) = -d*c60;     A(3,1) =  c_tau_f*c60;  A(3,2) = -d;         A(3,3) = -c_tau_f;   A(3,4) = -d*c60;     A(3,5) =  c_tau_f*c60;
   A(4,0) = -d*s60;     A(4,1) =  c_tau_f*s60;                                            A(4,4) =  d*s60;     A(4,5) = -c_tau_f*s60;
   A(5,0) =  c_tau_f;   A(5,1) =  d;            A(5,2) = -c_tau_f;   A(5,3) =  d;         A(5,4) =  c_tau_f;   A(5,5) =  d;

   // ---- A2 (cols 6~11) ----
                        A(0,7)  =  c60;                              A(0,9)  =  1;                             A(0,11) =  c60;
                        A(1,7)  =  s60;                                                                        A(1,11) = -s60;
   A(2,6)  =  -1;                               A(2,8)  =  -1;                            A(2,10) = -1;
   A(3,6)  =  d*c60;    A(3,7) =  c_tau_f*c60;  A(3,8)  =  d;        A(3,9) = -c_tau_f;   A(3,10) =  d*c60;    A(3,11)=  c_tau_f*c60;
   A(4,6)  =  d*s60;    A(4,7) =  c_tau_f*s60;                                            A(4,10) = -d*s60;    A(4,11)= -c_tau_f*s60;
   A(5,6)  = -c_tau_f;  A(5,7) =  d;            A(5,8)  =  c_tau_f;  A(5,9) =  d;         A(5,10) = -c_tau_f;  A(5,11)=  d;

   Eigen::Matrix<double,6,6> A_temp = A * W * A.transpose();
   // Eigen::Matrix<double,6,6> A_temp_inv = ldlt.solve(Eigen::Matrix<double,6,6>::Identity());
   // Eigen::LDLT<Eigen::Matrix<double,6,6>> ldlt(A_temp_inv);
   Eigen::Matrix<double,6,6> A_temp_inv = A_temp.inverse();
   A_pinv = W * A.transpose() * A_temp_inv;

	RCLCPP_INFO(this->get_logger(), "loaded parameters");
}

void MotorControl::switch_to_offboard_mode(){
   RCLCPP_INFO(this->get_logger(), "requesting switch to Offboard mode");
   request_vehicle_command(VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
}

void MotorControl::arm()
{
   RCLCPP_INFO(this->get_logger(), "requesting arm");
   request_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0);
}

void MotorControl::disarm()
{
   RCLCPP_INFO(this->get_logger(), "requesting disarm");
   request_vehicle_command(VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0);
}

void MotorControl::initialize_des()
{
   RCLCPP_INFO(this->get_logger(), "Initializing desired position and attitude");
   if (timestamp_sec == 0){
      RCLCPP_WARN(this->get_logger(), "Odometry data not yet received. Waiting for valid data...");
      return;
   }
   pos_des = pos;
   e_t_i(0,0) = 0;
   e_t_i(1,0) = 0;
   e_t_i(2,0) = 0;
   e_r_i(0,0) = 0;
   e_r_i(1,0) = 0;
   e_r_i(2,0) = 0;

   pos_int_frozen_ = false;
   rot_int_frozen_ = false;

   // heading_axis_direction_B1 = Rotation_matrix.col(0);
   // RCLCPP_INFO(this->get_logger(), "Desired position initialized to: [%.3f, %.3f, %.3f]", pos_des(0, 0), pos_des(1, 0), pos_des(2, 0));
   // RCLCPP_INFO(this->get_logger(), "Desired attitude initialized to: [%.3f, %.3f, %.3f]", heading_axis_direction_B1(0,0), heading_axis_direction_B1(1,0), heading_axis_direction_B1(2,0));
}

void MotorControl::publish_offboard_control_mode(double offboard_cm)
{
	OffboardControlMode msg{};
	msg.velocity = false;
	msg.acceleration = false;
	msg.attitude = false;
	msg.body_rate = false;
   msg.thrust_and_torque = false;
   if (offboard_cm == 0){
		msg.position = true;
      msg.direct_actuator = false;
   }
	else{
      msg.position = false;
      msg.direct_actuator = true;
   }
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	offboard_control_mode_publisher_->publish(msg);
   // RCLCPP_INFO(this->get_logger(), "Published Offboard Control Mode");
}

void MotorControl::publish_actuator_motors()
{
	ActuatorMotors msg{};
	msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
	msg.timestamp_sample = this->get_clock()->now().nanoseconds() / 1000;
   msg.control[0] = Actuator_motors(0,0);
   msg.control[1] = Actuator_motors(1,0);
   msg.control[2] = Actuator_motors(2,0);
   msg.control[3] = Actuator_motors(3,0);
   msg.control[4] = Actuator_motors(4,0);
   msg.control[5] = Actuator_motors(5,0);
   actuator_motors_publisher_->publish(msg);
   // RCLCPP_INFO(this->get_logger(), "Published actuator motors");
   // RCLCPP_INFO(this->get_logger(), "PWM: %.3f, %.3f, %.3f, %.3f", Thrust_motor(0,0), Thrust_motor(1,0), Thrust_motor(2,0), Thrust_motor(3,0));
}

void MotorControl::publish_actuator_servos()
{
   sensor_msgs::msg::JointState msg{};
   msg.header.stamp = this->get_clock()->now();
   msg.position = {Actuator_servos(0,0), Actuator_servos(1,0), Actuator_servos(2,0), Actuator_servos(3,0), Actuator_servos(4,0), Actuator_servos(5,0)};
   actuator_servos_publisher_->publish(msg);
}

// void MotorControl::publish_thrust()
// {
//     px4_msgs::msg::VehicleThrustSetpoint msg{};
//     msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
//     msg.xyz[0] = 0;
//     msg.xyz[1] = 0;
//     msg.xyz[2] = -Thrust_Torque(0, 0) / T_max;
//     thrust_publisher_->publish(msg);
// }

// void MotorControl::publish_torque()
// {
//     px4_msgs::msg::VehicleTorqueSetpoint msg{};
//     msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
//     msg.xyz[0] = Thrust_Torque(1, 0) / Tau_max(0,0);
//     msg.xyz[1] = Thrust_Torque(2, 0) / Tau_max(1,0);
//     msg.xyz[2] = Thrust_Torque(3, 0) / Tau_max(2,0);
//     torque_publisher_->publish(msg);
// }

void MotorControl::record_state()
{
   nav_msgs::msg::Odometry msg1{};
   msg1.header.stamp = this->get_clock()->now();
   msg1.header.frame_id = "odom";
   msg1.child_frame_id  = "base_link";
   msg1.pose.pose.position.x = pos(0,0);
   msg1.pose.pose.position.y = pos(1,0);
   msg1.pose.pose.position.z = pos(2,0);
   Eigen::Quaternion<double> q_ = so3::R2q(Rotation_matrix);
   msg1.pose.pose.orientation.x = q_.x();
   msg1.pose.pose.orientation.y = q_.y();
   msg1.pose.pose.orientation.z = q_.z();
   msg1.pose.pose.orientation.w = q_.w();
   msg1.twist.twist.linear.x = vel(0,0);
   msg1.twist.twist.linear.y = vel(1,0);
   msg1.twist.twist.linear.z = vel(2,0);
   msg1.twist.twist.angular.x = omega(0,0);
   msg1.twist.twist.angular.y = omega(1,0);
   msg1.twist.twist.angular.z = omega(2,0);
   odometry_publisher_->publish(msg1);

   nav_msgs::msg::Odometry msg2{};
   msg2.header.stamp = this->get_clock()->now();
   msg2.header.frame_id = "odom";
   msg2.child_frame_id  = "base_link";
   msg2.pose.pose.position.x = pos_des(0,0);
   msg2.pose.pose.position.y = pos_des(1,0);
   msg2.pose.pose.position.z = pos_des(2,0);
   Eigen::Quaternion<double> q_des_ = so3::R2q(Rotation_matrix_des);
   msg2.pose.pose.orientation.x = q_des_.x();
   msg2.pose.pose.orientation.y = q_des_.y();
   msg2.pose.pose.orientation.z = q_des_.z();
   msg2.pose.pose.orientation.w = q_des_.w();
   msg2.twist.twist.linear.x = vel_des(0,0);
   msg2.twist.twist.linear.y = vel_des(1,0);
   msg2.twist.twist.linear.z = vel_des(2,0);
   msg2.twist.twist.angular.x = omega_des(0,0);
   msg2.twist.twist.angular.y = omega_des(1,0);
   msg2.twist.twist.angular.z = omega_des(2,0);
   odometry_des_publisher_->publish(msg2);

   geometry_msgs::msg::Vector3Stamped msg3{};
   msg3.header.stamp = this->get_clock()->now();
   msg3.header.frame_id = "base_link";
   msg3.vector.x = Thrust_Torque(0,0);
   msg3.vector.y = Thrust_Torque(1,0);
   msg3.vector.z = Thrust_Torque(2,0);
   body_force_publisher_->publish(msg3);

   geometry_msgs::msg::Vector3Stamped msg4{};
   msg4.header.stamp = this->get_clock()->now();
   msg4.header.frame_id = "base_link";
   msg4.vector.x = Thrust_Torque(3,0);
   msg4.vector.y = Thrust_Torque(4,0);
   msg4.vector.z = Thrust_Torque(5,0);
   body_torque_publisher_->publish(msg4);


   // geometry_msgs::msg::Vector3Stamped msg1{};
   // msg1.header.stamp = this->get_clock()->now();
   // msg1.header.frame_id = "base_link";
   // msg1.vector.x = pos(0,0);
   // msg1.vector.y = pos(1,0);
   // msg1.vector.z = pos(2,0);
   // pos_publisher_->publish(msg1);

}

void MotorControl::compute_actuator_thrust_torque()
{
   double DT = 0.005; // 200Hz for Vehicle_Attitude
   e_t_p = pos - pos_des;
   e_t_d = vel - vel_des;

   const double epos_norm = e_t_p.norm();
   if (!pos_int_frozen_ && epos_norm > aw_pos_freeze_on) {
      pos_int_frozen_ = true;
      RCLCPP_INFO(this->get_logger(), "Position error diverged! Anti-windup");
   } else if (pos_int_frozen_ && epos_norm < aw_pos_freeze_off) {
      pos_int_frozen_ = false;
   }

   if (!pos_int_frozen_) {
      e_t_i += e_t_p * DT;
   }
   else{
      e_t_i *= 0.999;
   }
   
   // Discontinuos desired rotation matrix
   if(ui_flag == 1){
      prev_Rotation_matrix_des = Rotation_matrix_des;
      ui_flag = 0;
   }
   Eigen::Matrix<double, 3, 3> temp_R;
   temp_R = prev_Rotation_matrix_des.transpose() * Rotation_matrix_des;
   prev_Rotation_matrix_des = Rotation_matrix_des;
   omega_des = so3::vee(temp_R.log()/DT);
   prev_omega_des = omega_des;

   e_r_p = so3::vee(0.5*(Rotation_matrix_des.transpose()*Rotation_matrix - Rotation_matrix.transpose()*Rotation_matrix_des));
   e_r_d = omega - Rotation_matrix.transpose()*Rotation_matrix_des*omega_des;

   const double eR_norm = e_r_p.norm();
   if (!rot_int_frozen_ && eR_norm > aw_rot_freeze_on) {
      rot_int_frozen_ = true;
      RCLCPP_INFO(this->get_logger(), "Rotation error diverged! Anti-windup");
   } else if (rot_int_frozen_ && eR_norm < aw_rot_freeze_off) {
      rot_int_frozen_ = false;
   }

   if (!rot_int_frozen_) {
      e_r_i += e_r_p * DT;
   }
   else{
      e_r_i *= 0.999;
   }

   Eigen::Matrix<double, 3, 1> Force_temp_, Torque_temp_;
   Force_temp_ = Rotation_matrix.transpose()*(-K_t_p*e_t_p -K_t_d*e_t_d -K_t_i*e_t_i -m_b*g*e3);
   Torque_temp_ = -K_r_p*e_r_p -K_r_d*e_r_d -K_r_i*e_r_i + omega.cross(J_b*omega) - J_b*(so3::hat(omega)*Rotation_matrix.transpose()*Rotation_matrix_des*omega_des - Rotation_matrix.transpose()*Rotation_matrix_des*omega_des_dot);
   Thrust_Torque(0,0) = Force_temp_(0,0);
   Thrust_Torque(1,0) = Force_temp_(1,0);
   Thrust_Torque(2,0) = Force_temp_(2,0);
   Thrust_Torque(3,0) = Torque_temp_(0,0);
   Thrust_Torque(4,0) = Torque_temp_(1,0);
   Thrust_Torque(5,0) = Torque_temp_(2,0);
}

void MotorControl::compute_actuator_thrust_servo()
{
   // Control Allocation
   Eigen::Matrix<double, 12, 1> b_temp_;
   b_temp_ = A_pinv * Thrust_Torque;
   for(int i=0; i<6; i++){
      double x = b_temp_(2*i, 0);
      double y = b_temp_(2*i+1, 0);
      Actuator_motors(i,0) = std::sqrt(x*x + y*y);
      Actuator_motors(i,0) = Actuator_motors(i,0)/t_max;
      Actuator_servos(i,0) = std::atan2(y,x);
   }
   // if (std::isnan(Actuator_motors(0,0)) || std::isnan(Actuator_motors(1,0)) || std::isnan(Actuator_motors(2,0)) || std::isnan(Actuator_motors(3,0))){
   //    RCLCPP_WARN(this->get_logger(), "PWM: %.3f, %.3f, %.3f, %.3f", Actuator_motors(0,0), Actuator_motors(1,0), Actuator_motors(2,0), Actuator_motors(3,0));
   // }
   // RCLCPP_INFO(this->get_logger(), "PWM: %.3f, %.3f, %.3f, %.3f", Actuator_motors(0,0), Actuator_motors(1,0), Actuator_motors(2,0), Actuator_motors(3,0));
}

void MotorControl::vehicle_odometry_callback(const VehicleOdometry::SharedPtr msg)
{
   // position, quaternion, velocity
   timestamp_sec = msg->timestamp;
   if (offboard_e1 == 0){
      pos(0,0) = msg->position[0];
      pos(1,0) = msg->position[1];
      pos(2,0) = msg->position[2];
      vel(0,0) = msg->velocity[0];
      vel(1,0) = msg->velocity[1];
      vel(2,0) = msg->velocity[2];   
   }
   else if(offboard_e1 == 1){
      pos(0,0) = msg->position[0];
      pos(1,0) = msg->position[1];
      pos(2,0) = msg->position[2];
      vel(0,0) = msg->velocity[0];
      vel(1,0) = msg->velocity[1];
      vel(2,0) = msg->velocity[2];   
      p_vehicle_odometry_init = pos;
      Eigen::Quaternion<double> quat;
      quat.w() = msg->q[0];
      quat.x() = msg->q[1];
      quat.y() = msg->q[2];
      quat.z() = msg->q[3];
      R_vehicle_odometry_init = quat.toRotationMatrix();
      offboard_e1 = 2;
   }
   else{
      pos(0,0) = msg->position[0];
      pos(1,0) = msg->position[1];
      pos(2,0) = msg->position[2];
      pos = R_vehicle_odometry_init.transpose()*(pos - p_vehicle_odometry_init);
      vel(0,0) = msg->velocity[0];
      vel(1,0) = msg->velocity[1];
      vel(2,0) = msg->velocity[2];
      vel = R_vehicle_odometry_init.transpose()*vel;
   }
}

void MotorControl::vehicle_attitude_callback(const VehicleAttitude::SharedPtr msg)
{  
   if (offboard_e2 == 0){
      Eigen::Quaternion<double> quat;
      quat.w() = msg->q[0];
      quat.x() = msg->q[1];
      quat.y() = msg->q[2];
      quat.z() = msg->q[3];
      Rotation_matrix = quat.toRotationMatrix();
   }
   else if (offboard_e2 == 1){
      Eigen::Quaternion<double> quat;
      quat.w() = msg->q[0];
      quat.x() = msg->q[1];
      quat.y() = msg->q[2];
      quat.z() = msg->q[3];
      Rotation_matrix = quat.toRotationMatrix();
      R_vehicle_attitude_init = quat.toRotationMatrix();
      offboard_e2 = 2;
   }
   else{
      Eigen::Quaternion<double> quat;
      quat.w() = msg->q[0];
      quat.x() = msg->q[1];
      quat.y() = msg->q[2];
      quat.z() = msg->q[3];
      Rotation_matrix = quat.toRotationMatrix();
      Rotation_matrix = R_vehicle_attitude_init.transpose()*Rotation_matrix;
   }
}

void MotorControl::vehicle_angular_velocity_callback(const VehicleAngularVelocity::SharedPtr msg)
{  
   omega(0,0) = msg->xyz[0];
   omega(1,0) = msg->xyz[1];
   omega(2,0) = msg->xyz[2];
}

void MotorControl::request_vehicle_command(uint16_t command, float param1, float param2)
{
   auto request = std::make_shared<px4_msgs::srv::VehicleCommand::Request>();

   VehicleCommand msg{};
   msg.param1 = param1;
   msg.param2 = param2;
   msg.command = command;
   msg.target_system = 1;
   msg.target_component = 1;
   msg.source_system = 1;
   msg.source_component = 1;
   msg.from_external = true;
   msg.timestamp = this->get_clock()->now().nanoseconds() / 1000;
   request->request = msg;

   service_done_ = false;
   auto result = vehicle_command_client_->async_send_request(request, std::bind(&MotorControl::response_callback, this, std::placeholders::_1));
   RCLCPP_INFO(this->get_logger(), "Command send");
}

void MotorControl::ui_command_callback(const std_msgs::msg::Int32::SharedPtr msg)
{
   int command = msg->data;

   Eigen::Matrix<double, 3, 3> Rot_;
   Rot_.setIdentity();
   
   switch (command){
      case 1:
         RCLCPP_WARN(this->get_logger(), "UI_COMMAND: Kill-Switch Engaged");
            request_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_FLIGHTTERMINATION, 1.0, 0.0);
            break;
      case 2:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Switch to Offboard Mode");
         switch_to_offboard_mode();
         state_ = State::offboard_requested;
         break;
      case 3:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Arming");
         state_ = State::wait_for_stable_offboard_mode;
         break;
      case 4:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Takeoff");
         Flightflag = true;
         pos_des(2,0) -= dz_takeoff;
         break;
      // case 5:
      //    RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Disarming");
      //    disarm();
      //    state_ = State::offboard_requested;
      //    break;
      case 11:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Forward");
         pos_des(0,0) += dxy;
         ui_flag = 1;
         break;
      case 12:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Backward");
         pos_des(0,0) -= dxy;
         ui_flag = 1;
         break;
      case 13:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Left");
         pos_des(1,0) -= dxy;
         ui_flag = 1;
         break;
      case 14:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Right");
         pos_des(1,0) += dxy;
         ui_flag = 1;
         break;
      case 15:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Up");
         pos_des(2,0) -= dz;
         ui_flag = 1;
         break;
      case 16:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Down");
         pos_des(2,0) += dz;
         ui_flag = 1;
         break;
      case 21:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Roll +");
         Rot_ << 1, 0, 0, 0, cos(drot), -sin(drot), 0, sin(drot), cos(drot);
         Rotation_matrix_des = Rot_ * Rotation_matrix_des;
         ui_flag = 1;
         break;
      case 22:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Roll -");
         Rot_ << 1, 0, 0, 0, cos(drot), sin(drot), 0, -sin(drot), cos(drot);
         Rotation_matrix_des = Rot_ * Rotation_matrix_des;
         ui_flag = 1;
         break;
      case 23:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Pitch +");
         Rot_ << cos(drot), 0, sin(drot), 0, 1, 0, -sin(drot), 0, cos(drot);
         Rotation_matrix_des = Rot_ * Rotation_matrix_des;
         ui_flag = 1;
         break;
      case 24:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: Pitch -");
         Rot_ << cos(drot), 0, -sin(drot), 0, 1, 0, sin(drot), 0, cos(drot);
         Rotation_matrix_des = Rot_ * Rotation_matrix_des;
         ui_flag = 1;
         break;
      case 25:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: YAW + (CW)");
         Rot_ << cos(drot), -sin(drot), 0, sin(drot), cos(drot), 0, 0, 0, 1;
         Rotation_matrix_des = Rot_ * Rotation_matrix_des;
         ui_flag = 1;
         break;
      case 26:
         RCLCPP_INFO(this->get_logger(), "UI_COMMAND: YAW - (CCW)");
         Rot_ << cos(drot), sin(drot), 0, -sin(drot), cos(drot), 0, 0, 0, 1;
         Rotation_matrix_des = Rot_ * Rotation_matrix_des;
         ui_flag = 1;
         break;

         
      // 1 : Emergency, 2 : Offboard, 3 : Arming, 4 : Takeoff
      // 11 : Foward, 12 : Backward, 13 : Left, 14 : Right, 15 : Up, 16 : Down,

   }
}

void MotorControl::timer_callback(void){
   static uint8_t num_of_steps = 0;
   static uint8_t num_of_steps_arm = 0;

   // offboard_control_mode needs to be paired with actuator_motors
   if (state_!=State::init){
      publish_offboard_control_mode(offboard_cm);
   }

   switch (state_)
   {
   case State::init :
      break;
   case State::offboard_requested :
      if(service_done_){
         if (service_result_==0){
            RCLCPP_INFO(this->get_logger(), "Entered offboard mode");
            state_ = State::offboard_entered;        
         }
         else{
            RCLCPP_ERROR(this->get_logger(), "Failed to enter offboard mode, exiting");
            rclcpp::shutdown();
         }
      }
      break;
   case State::offboard_entered :
      offboard_e1 = 1;
      offboard_e2 = 1;
      offboard_e3 = 1;
      break;
   case State::wait_for_stable_offboard_mode :
      if (++num_of_steps>10){
         arm();
         state_ = State::arm_requested;
      }
      break;
   case State::arm_requested :
      if(service_done_){
         if (service_result_==0){
            RCLCPP_INFO(this->get_logger(), "Vehicle is armed");
            initialize_des();
            state_ = State::armed;
         }
         else{
            RCLCPP_ERROR(this->get_logger(), "Failed to arm, exiting");
            rclcpp::shutdown();
         }
      }
      break;
   case State::armed :
   		if (++num_of_steps_arm>10){
            if(num_of_steps_arm==11){
            RCLCPP_INFO(this->get_logger(), "Switch to Offboard Arming");
            }
            offboard_cm = 1;
            Actuator_motors(0,0) = 0.1;	// Minimal Arm PWM
            Actuator_motors(1,0) = 0.1;
            Actuator_motors(2,0) = 0.1;
            Actuator_motors(3,0) = 0.1;
            Actuator_motors(4,0) = 0.1;
            Actuator_motors(5,0) = 0.1;
            Actuator_servos(0,0) = 0.0;	// Minimal Arm PWM
            Actuator_servos(1,0) = 0.0;
            Actuator_servos(2,0) = 0.0;
            Actuator_servos(3,0) = 0.0;
            Actuator_servos(4,0) = 0.0;
            Actuator_servos(5,0) = 0.0;
            publish_actuator_motors();
            publish_actuator_servos();
            // publish_thrust();
            // publish_torque();
            record_state();
            if(Flightflag == true){
               state_ = State::flight;
            }
		}
      break;
   case State::flight :
      compute_actuator_thrust_torque();
      compute_actuator_thrust_servo();
      publish_actuator_motors();
      publish_actuator_servos();
      // publish_thrust();
      // publish_torque();  
      record_state();
      break;
   default:
      break;
   }
}

void MotorControl::response_callback(rclcpp::Client<px4_msgs::srv::VehicleCommand>::SharedFuture future) {
    auto status = future.wait_for(1s);
    if (status == std::future_status::ready) {
     auto reply = future.get()->reply;
     service_result_ = reply.result;
      switch (service_result_)
      {
      case reply.VEHICLE_CMD_RESULT_ACCEPTED:
         RCLCPP_INFO(this->get_logger(), "command accepted");
         break;
      case reply.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED:
         RCLCPP_WARN(this->get_logger(), "command temporarily rejected");
         break;
      case reply.VEHICLE_CMD_RESULT_DENIED:
         RCLCPP_WARN(this->get_logger(), "command denied");
         break;
      case reply.VEHICLE_CMD_RESULT_UNSUPPORTED:
         RCLCPP_WARN(this->get_logger(), "command unsupported");
         break;
      case reply.VEHICLE_CMD_RESULT_FAILED:
         RCLCPP_WARN(this->get_logger(), "command failed");
         break;
      case reply.VEHICLE_CMD_RESULT_IN_PROGRESS:
         RCLCPP_WARN(this->get_logger(), "command in progress");
         break;
      case reply.VEHICLE_CMD_RESULT_CANCELLED:
         RCLCPP_WARN(this->get_logger(), "command cancelled");
         break;
      default:
         RCLCPP_WARN(this->get_logger(), "command reply unknown");
         break;
      }
      service_done_ = true;
    }
    else {
      RCLCPP_INFO(this->get_logger(), "Service In-Progress...");
    }
}

int main(int argc, char *argv[])
{
   setvbuf(stdout, NULL, _IONBF, BUFSIZ);
   rclcpp::init(argc, argv);
   rclcpp::spin(std::make_shared<MotorControl>("/fmu/"));

   rclcpp::shutdown();
   return 0;
}