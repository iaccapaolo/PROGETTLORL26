// Copyright  (C)  2007  Francois Cauwe <francois at cauwe dot org>
 
// This library is free software; you can redistribute it and/or
// modify it under the terms of the GNU Lesser General Public
// License as published by the Free Software Foundation; either
// version 2.1 of the License, or (at your option) any later version.
 
#include <chrono>
#include <memory>
#include <algorithm>
#include <stdexcept>
#include <thread>

#include "std_msgs/msg/float64_multi_array.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "std_msgs/msg/string.hpp"

#include "rclcpp/rclcpp.hpp"

#include "rclcpp_action/rclcpp_action.hpp"
#include "husky_ur_interfaces/action/move_arm.hpp"

#include "kdl_robot.h"
#include "kdl_control.h"
#include "kdl_planner.h"
#include "kdl_parser/kdl_parser.hpp"
 
using namespace KDL;
using FloatArray = std_msgs::msg::Float64MultiArray;
using namespace std::chrono_literals;
using MoveArm = husky_ur_interfaces::action::MoveArm;
using GoalHandleMoveArm = rclcpp_action::ServerGoalHandle<MoveArm>;


class ArmControlNode : public rclcpp::Node
{
    public:
        ArmControlNode()
        : Node("arm_control_node"),
        // puntatore a questo nodo che non ne è proprietario, per il client dei parametri e spin_some nel costruttore:
        // il nodo appartiene allo shared_ptr del main, quindi il deleter non fa nulla (altrimenti lo cancellerebbe due volte)
        node_handle_(std::shared_ptr<ArmControlNode>(this, [](ArmControlNode*){}))
        {
            // oggetto afferrato: massa, baricentro e inerzia rispetto al baricentro, nel frame del grasp point
            declare_parameter("payload_mass", 0.0);
            get_parameter("payload_mass", payload_mass_);
            declare_parameter("payload_com", std::vector<double>{0.0, 0.0, 0.0});
            get_parameter("payload_com", payload_com_);
            declare_parameter("payload_inertia", std::vector<double>{0.0, 0.0, 0.0});
            get_parameter("payload_inertia", payload_inertia_);
            
            // legge della traiettoria: trapezoidal o cubic
            declare_parameter("s_type", "trapezoidal");
            get_parameter("s_type", s_type_);
            RCLCPP_INFO(get_logger(),"Current s type is: '%s'", s_type_.c_str());
            if (!(s_type_ == "trapezoidal" || s_type_ == "cubic"))
            {
                throw std::invalid_argument("s_type '" + s_type_ + "' not valid: use trapezoidal or cubic"); 
            }

            declare_parameter("traj_duration", 1.5);
            get_parameter("traj_duration", traj_duration_);

            declare_parameter("acc_duration", 0.5);
            get_parameter("acc_duration", acc_duration_);

            declare_parameter("trajectory_len", 150);
            get_parameter("trajectory_len", trajectory_len_);

            declare_parameter("Kp", 5.0);
            get_parameter("Kp", Kp_);

            // catena KDL, nomi dei giunti del braccio, guadagni della dinamica inversa nello spazio dei giunti
            declare_parameter("base_link", "arm_base_link");
            get_parameter("base_link", base_link_);
            declare_parameter("tip_link", "arm_tool0");
            get_parameter("tip_link", tip_link_);
            declare_parameter("joint_names", std::vector<std::string>{});
            get_parameter("joint_names", joint_names_);
            declare_parameter("Kp_joint", 100.0);
            get_parameter("Kp_joint", Kp_joint_);
            declare_parameter("Kd_joint", 20.0);
            get_parameter("Kd_joint", Kd_joint_);
            declare_parameter("start_delay", 2.0);               
            get_parameter("start_delay", start_delay_);

            // parametri dell'orientamento
            declare_parameter("Ko", 10.0);
            get_parameter("Ko", Ko_);
            declare_parameter("max_reach", 0.80);
            get_parameter("max_reach", max_reach_);

            // tempi della traiettoria: il profilo trapezoidale divide per t_c^2 - T t_c e vale solo per 0 < t_c <= T/2
            if (traj_duration_ <= 0.0) {
                throw std::invalid_argument("traj_duration must be positive");
            }
            if (s_type_ == "trapezoidal" && (acc_duration_ <= 0.0 || acc_duration_ > 0.5*traj_duration_)) {
                throw std::invalid_argument("acc_duration must be in (0, traj_duration/2]");
            }
            if (trajectory_len_ <= 0) {
                throw std::invalid_argument("trajectory_len must be positive");
            }

            t_ = 0;
            joint_state_available_ = false; 

            // legge il parametro robot_description
            auto parameters_client = std::make_shared<rclcpp::SyncParametersClient>(node_handle_, "robot_state_publisher");
            while (!parameters_client->wait_for_service(1s)) {
                if (!rclcpp::ok()) {
                    throw std::runtime_error("interrupted while waiting for robot_state_publisher");
                }
                RCLCPP_INFO(this->get_logger(), "service not available, waiting again...");
            }
            auto parameter = parameters_client->get_parameters({"robot_description"});

            // crea il modello KDLRobot
            KDL::Tree robot_tree;
            if (!kdl_parser::treeFromString(parameter[0].value_to_string(), robot_tree)){
                throw std::runtime_error("robot_description is not a valid URDF");
            }
            // la catena deve esistere: KDLRobot ne legge l'ultimo segmento nel costruttore
            KDL::Chain chain;
            if (!robot_tree.getChain(base_link_, tip_link_, chain)){
                throw std::runtime_error("no KDL chain from '" + base_link_ + "' to '" + tip_link_ + "'");
            }
            robot_ = std::make_shared<KDLRobot>(robot_tree, base_link_, tip_link_);  // catena tra i due link indicati

            // vettori dei giunti
            unsigned int nj = robot_->getNrJnts();
            if (joint_names_.size() != nj){
                throw std::invalid_argument("joint_names has " + std::to_string(joint_names_.size()) +
                                            " names, the chain has " + std::to_string(nj) + " joints");
            }
            joint_positions_.resize(nj);
            joint_velocities_.resize(nj);
            // riferimenti dei giunti per la dinamica inversa: velocità e accelerazione partono da zero
            joint_positions_cmd_.resize(nj);
            joint_velocities_cmd_.resize(nj);     joint_velocities_cmd_.data.setZero();
            joint_accelerations_cmd_.resize(nj); joint_accelerations_cmd_.data.setZero();

            // iscrizione allo stato dei giunti
            jointSubscriber_ = this->create_subscription<sensor_msgs::msg::JointState>(
                "/platform/joint_states", 10, std::bind(&ArmControlNode::joint_state_subscriber, this, std::placeholders::_1));

            // attesa del primo stato dei giunti (la simulazione parte in pausa): una breve pausa a ogni giro, non un ciclo a vuoto
            while(!joint_state_available_){
                if (!rclcpp::ok()){
                    throw std::runtime_error("interrupted while waiting for the joint states");
                }
                RCLCPP_INFO_ONCE(this->get_logger(), "No data received yet! ...");
                rclcpp::spin_some(node_handle_);
                std::this_thread::sleep_for(10ms);
            }

            // modello KDL nella configurazione misurata; l'end-effector è la punta della catena (arm_grasp_point)
            robot_->addEE(KDL::Frame::Identity());
            robot_->update(joint_positions_.data, joint_velocities_.data);
            controller_ = std::make_shared<KDLController>(*robot_);

            // nuovi goal (posizione e orientamento del grasp point) mentre il nodo è in esecuzione
            goalSubscriber_ = this->create_subscription<geometry_msgs::msg::Pose>(
                "/arm/goal_pose", 10, std::bind(&ArmControlNode::goal_subscriber, this, std::placeholders::_1));

            // gli stessi goal come action: feedback durante il moto, risultato alla fine, annullamento
            moveArmServer_ = rclcpp_action::create_server<MoveArm>(this, "/arm/move_arm",
                std::bind(&ArmControlNode::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
                std::bind(&ArmControlNode::handle_cancel, this, std::placeholders::_1),
                std::bind(&ArmControlNode::handle_accepted, this, std::placeholders::_1));

            // stato della pinza, per aggiungere o togliere il carico dal modello dinamico
            gripperSubscriber_ = this->create_subscription<std_msgs::msg::String>(
                "/arm/gripper/state", 10, std::bind(&ArmControlNode::gripper_subscriber, this, std::placeholders::_1));

            // coppie al controller del braccio (l'unica interfaccia di comando del braccio), un passo di controllo per
            // ogni messaggio dello stato dei giunti
            torque_publisher_ = this->create_publisher<FloatArray>("/arm_effort_controller/commands", 10);

            // nessun moto all'avvio: la traiettoria risulta finita e il braccio tiene la configurazione misurata finché non arriva un goal
            t_ = traj_duration_;
            joint_positions_cmd_ = joint_positions_;
            publish_command(compute_torques());
            RCLCPP_INFO(get_logger(), "Holding the home pose, waiting for goals on /arm/move_arm");
        }

    private:

        // coppie della dinamica inversa nello spazio dei giunti che inseguono i riferimenti
        Eigen::VectorXd compute_torques(){
            return controller_->idCntr(joint_positions_cmd_, joint_velocities_cmd_,
                                       joint_accelerations_cmd_, Kp_joint_, Kd_joint_);
        }

        void publish_command(const Eigen::VectorXd& tau){
            std_msgs::msg::Float64MultiArray cmd_msg;
            cmd_msg.data = toStdVector(tau);
            torque_publisher_->publish(cmd_msg);
        }

        // un passo di controllo: riferimento sul segmento, CLIK, riferimenti dei giunti, dinamica inversa
        void control_step(){

            // periodo di controllo misurato dagli stamp dello stato dei giunti (joint_state_subscriber)
            const double dt = dt_;
            elapsed_ += dt;

            // aggiorna il modello con l'ultima misura prima di calcolare il comando
            robot_->update(joint_positions_.data, joint_velocities_.data);

            // tiene la configurazione iniziale mentre il robot si assesta a terra
            if (elapsed_ <= start_delay_){
                publish_command(compute_torques());
                return;
            }
            t_ += dt;

            // moto annullato dal client dell'action: la traiettoria finisce qui e il braccio tiene l'ultimo riferimento
            if (goal_handle_ && goal_handle_->is_canceling()){
                t_ = traj_duration_;
                moving_ = false;
                end_motion(true);
                RCLCPP_INFO(get_logger(), "Motion canceled");
            }

            if (t_ < traj_duration_){

                // primo passo di un moto: azzera le statistiche dell'errore
                if (!moving_){
                    moving_ = true;
                    err_sum_ = 0.0; err_max_ = 0.0;
                    o_err_sum_ = 0.0; o_err_max_ = 0.0;
                    err_steps_ = 0;
                    RCLCPP_INFO(get_logger(), "Motion started (%.1f s)", traj_duration_);
                }

                // legge oraria s(t), la stessa per la posizione sul segmento e per la rotazione attorno all'asse fisso
                double s, s_dot, s_ddot;
                if (s_type_ == "trapezoidal") planner_.trapezoidal_vel(t_, acc_duration_, s, s_dot, s_ddot);
                else planner_.cubic_polynomial(t_, s, s_dot, s_ddot);
                const trajectory_point p = planner_.compute_linear_trajectory(s, s_dot, s_ddot);
                const KDL::Rotation R_d = R_init_*KDL::Rotation::Rot(rot_axis_, s*rot_angle_);
                const Eigen::Vector3d omega_d = s_dot*rot_angle_*toEigen(R_init_*rot_axis_);

                // errori del grasp point
                const KDL::Frame cartpos = robot_->getEEFrame();
                const Eigen::Vector3d error = computeLinearError(p.pos, Eigen::Vector3d(cartpos.p.data));
                const Eigen::Vector3d o_error = computeOrientationError(toEigen(R_d), toEigen(cartpos.M));

                // statistiche dell'errore del moto, stampate alla fine
                err_sum_ += error.norm();      err_max_ = std::max(err_max_, error.norm());
                o_err_sum_ += o_error.norm();  o_err_max_ = std::max(o_err_max_, o_error.norm());
                err_last_ = error.norm();      o_err_last_ = o_error.norm();
                err_steps_++;

                // feedback dell'action ogni 50 passi di controllo (circa 7 Hz con lo stato dei giunti a 333 Hz)
                if (goal_handle_ && err_steps_ % 50 == 0){
                    auto feedback = std::make_shared<MoveArm::Feedback>();
                    feedback->elapsed = t_;
                    feedback->position_error = err_last_;
                    goal_handle_->publish_feedback(feedback);
                }

                // CLIK: velocità dei giunti dalla velocità cartesiana desiderata più la correzione sull'errore
                Vector6d cartvel; cartvel << p.vel + Kp_*error, omega_d + Ko_*o_error;
                const Eigen::VectorXd dq_new = pseudoinverse(robot_->getEEJacobian().data)*cartvel;

                // riferimenti dei giunti: posizione integrando la velocità, accelerazione derivandola
                joint_accelerations_cmd_.data = (dq_new - joint_velocities_cmd_.data)/dt;
                joint_velocities_cmd_.data = dq_new;
                joint_positions_cmd_.data += joint_velocities_cmd_.data*dt;
            }
            else{
                // primo passo dopo un moto: stampa una volta le statistiche dell'errore
                if (moving_){
                    moving_ = false;
                    RCLCPP_INFO(get_logger(),
                        "Motion completed. Position error [mm]: mean %.3f, max %.3f, final %.3f. "
                        "Orientation error [mrad]: mean %.3f, max %.3f, final %.3f",
                        1000*err_sum_/err_steps_, 1000*err_max_, 1000*err_last_,
                        1000*o_err_sum_/err_steps_, 1000*o_err_max_, 1000*o_err_last_);
                    end_motion(false);
                }
                // tiene l'ultimo riferimento, da fermo
                joint_velocities_cmd_.data.setZero();
                joint_accelerations_cmd_.data.setZero();
            }

            publish_command(compute_torques());
        }


        // motivo per cui un goal non si può eseguire ora, vuoto se si può (goal dal topic e dall'action)
        std::string check_goal(const geometry_msgs::msg::Pose& pose){
            if (t_ < traj_duration_) return "the arm is still moving";
            Eigen::Vector3d end_position(pose.position.x, pose.position.y, pose.position.z);
            if (end_position.norm() > max_reach_){
                return std::to_string(end_position.norm()) + " m from the arm base, beyond max_reach";
            }
            return "";
        }

        // segmento dalla posa attuale del grasp point alla posa del goal
        void start_motion(const geometry_msgs::msg::Pose& pose){
            Eigen::Vector3d end_position(pose.position.x, pose.position.y, pose.position.z);
            // il nuovo moto parte dalla posa attuale del grasp point
            KDL::Frame cartpos = robot_->getEEFrame();
            Eigen::Vector3d init_position(cartpos.p.data);
            // rotazione dall'orientamento attuale a quello del goal, come asse (nel frame attuale) e angolo
            R_init_ = cartpos.M;
            KDL::Rotation R_end = KDL::Rotation::Quaternion(pose.orientation.x, pose.orientation.y,
                                                            pose.orientation.z, pose.orientation.w);
            rot_angle_ = (R_init_.Inverse()*R_end).GetRotAngle(rot_axis_);

            planner_ = KDLPlanner(traj_duration_, acc_duration_, init_position, end_position);
            t_ = 0;
            RCLCPP_INFO(get_logger(), "New goal: [%f, %f, %f], rotation of %.1f deg",
                        end_position[0], end_position[1], end_position[2], rot_angle_*180.0/M_PI);
        }

        void goal_subscriber(const geometry_msgs::msg::Pose& msg){
            std::string reason = check_goal(msg);
            if (!reason.empty()){
                RCLCPP_WARN(get_logger(), "Goal rejected: %s", reason.c_str()); return;
            }
            start_motion(msg);
        }

        // server dell'action (tutorial "Writing an action server and client (C++)"): stessi controlli del topic
        rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & uuid,
                                                std::shared_ptr<const MoveArm::Goal> goal){
            (void)uuid;
            std::string reason = check_goal(goal->pose);
            if (!reason.empty()){
                RCLCPP_WARN(get_logger(), "Action goal rejected: %s", reason.c_str());
                return rclcpp_action::GoalResponse::REJECT;
            }
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        }

        rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleMoveArm> goal_handle){
            (void)goal_handle;
            RCLCPP_INFO(get_logger(), "Cancel request received");
            return rclcpp_action::CancelResponse::ACCEPT;
        }

        // niente thread di esecuzione come nel tutorial: è il ciclo di controllo (control_step) a eseguire il moto,
        // pubblicare il feedback e chiudere il goal
        void handle_accepted(const std::shared_ptr<GoalHandleMoveArm> goal_handle){
            goal_handle_ = goal_handle;
            start_motion(goal_handle->get_goal()->pose);
        }

        // chiude il goal dell'action in esecuzione, se c'è, con l'errore finale del moto
        void end_motion(bool canceled){
            if (!goal_handle_) return;
            auto result = std::make_shared<MoveArm::Result>();
            result->success = !canceled;
            result->message = canceled ? "Motion canceled" : "Motion completed";
            result->final_error = err_last_;
            if (canceled) goal_handle_->canceled(result);
            else goal_handle_->succeed(result);
            goal_handle_.reset();
        }
        
        void gripper_subscriber(const std_msgs::msg::String& msg){
            if (msg.data == "attached"){
                KDL::RigidBodyInertia payload(payload_mass_,
                    KDL::Vector(payload_com_[0], payload_com_[1], payload_com_[2]),
                    KDL::RotationalInertia(payload_inertia_[0], payload_inertia_[1], payload_inertia_[2], 0, 0, 0));
                robot_->setPayload(payload);
                RCLCPP_INFO(get_logger(), "Object attached: payload of %.2f kg added to the model", payload_mass_);
            }
            else if (msg.data == "detached"){
                robot_->setPayload(KDL::RigidBodyInertia::Zero());
                RCLCPP_INFO(get_logger(), "Object detached: payload removed from the model");
            }
        }



        void joint_state_subscriber(const sensor_msgs::msg::JointState& sensor_msg){

            std::vector<size_t> index(joint_names_.size());
            for (unsigned int i = 0; i < joint_names_.size(); i++){
                auto it = std::find(sensor_msg.name.begin(), sensor_msg.name.end(), joint_names_[i]);
                if (it == sensor_msg.name.end()) return;
                index[i] = std::distance(sensor_msg.name.begin(), it);
                if (index[i] >= sensor_msg.position.size() || index[i] >= sensor_msg.velocity.size()){
                    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Joint state without position or velocity");
                    return;
                }
            }
            for (unsigned int i = 0; i < joint_names_.size(); i++){
                joint_positions_.data[i] = sensor_msg.position[index[i]];
                joint_velocities_.data[i] = sensor_msg.velocity[index[i]];
            }
            // periodo di controllo dagli stamp dello stato dei giunti (tempo di simulazione): un messaggio in ritardo o perso
            // non allunga la traiettoria. Periodo nominale se manca lo stamp
            const double nominal_dt = traj_duration_ / trajectory_len_;
            const rclcpp::Time stamp(sensor_msg.header.stamp);
            dt_ = nominal_dt;
            if (has_stamp_ && stamp.nanoseconds() > 0){
                const double d = (stamp - last_stamp_).seconds();
                if (d <= 0.0) return;                    // misura uguale o più vecchia: nessun nuovo passo
                dt_ = std::min(d, 5.0*nominal_dt);       // un buco lungo (pausa) non deve far saltare il riferimento
            }
            last_stamp_ = stamp;
            has_stamp_ = true;
            joint_state_available_ = true;

            // un passo di controllo per ogni nuova misura, quando il publisher esiste già
            if (torque_publisher_) control_step();
        }

        rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr jointSubscriber_;
        rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr goalSubscriber_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gripperSubscriber_;
        rclcpp::Publisher<FloatArray>::SharedPtr torque_publisher_;
        rclcpp::Node::SharedPtr node_handle_;
        rclcpp_action::Server<MoveArm>::SharedPtr moveArmServer_;
        std::shared_ptr<GoalHandleMoveArm> goal_handle_;   // goal dell'action in esecuzione, nullo se non c'è

        KDL::JntArray joint_positions_;
        KDL::JntArray joint_velocities_;

        KDL::JntArray joint_positions_cmd_;
        KDL::JntArray joint_velocities_cmd_;
        KDL::JntArray joint_accelerations_cmd_;                  

        std::shared_ptr<KDLRobot> robot_;
        KDLPlanner planner_;

        bool joint_state_available_;
        double t_;
        double dt_ = 0.0;              // s, tempo dallo stato dei giunti precedente (periodo di controllo)
        double elapsed_ = 0.0;         // s, tempo dal primo passo di controllo, per start_delay
        bool has_stamp_ = false;
        rclcpp::Time last_stamp_;      // stamp dello stato dei giunti precedente

        std::string s_type_;


        double traj_duration_;
        double acc_duration_;
        int    trajectory_len_;
        double Kp_;
        
        
        std::string base_link_, tip_link_;
        std::vector<std::string> joint_names_;
        double Kp_joint_, Kd_joint_;
        double start_delay_;            
        double Ko_, max_reach_;
        KDL::Rotation R_init_;     // orientamento all'inizio del moto
        KDL::Vector rot_axis_;     // asse di rotazione da R_init_ al goal, nel frame R_init_
        double rot_angle_;         // angolo di rotazione da R_init_ al goal                  
        
        // statistiche dell'errore del moto in corso
        bool moving_ = false;
        int err_steps_ = 0;
        double err_sum_ = 0.0, err_max_ = 0.0, err_last_ = 0.0;
        double o_err_sum_ = 0.0, o_err_max_ = 0.0, o_err_last_ = 0.0;
        std::shared_ptr<KDLController> controller_;              

        double payload_mass_;
        std::vector<double> payload_com_, payload_inertia_;
};

 
int main( int argc, char** argv )
{
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        rclcpp::spin(std::make_shared<ArmControlNode>());
    } catch (const std::exception & e) {
        // errori di configurazione nel costruttore: il nodo si ferma e ne stampa il motivo
        RCLCPP_FATAL(rclcpp::get_logger("arm_control_node"), "%s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}