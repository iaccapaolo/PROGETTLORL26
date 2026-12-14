// Sequenza di presa guidata dalla posa del muro, come server dell'action /arm/grasp_step.
// Tiene l'ultima posa del muro (topic wall_pose, che il launch rimappa sul marker ArUco di aruco_ros o sul
// rilevatore senza marker wall_detector_node) e, per ogni passo, manda goal all'action MoveArm di arm_control_node e
// richieste di attach/detach alla pinza, dopo aver controllato con la TF che la pinza sia dove deve essere.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_kdl/tf2_kdl.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "husky_ur_interfaces/action/move_arm.hpp"
#include "husky_ur_interfaces/action/grasp_step.hpp"
#include <kdl/frames.hpp>


using std::placeholders::_1;
using std::placeholders::_2;
using MoveArm = husky_ur_interfaces::action::MoveArm;
using GraspStep = husky_ur_interfaces::action::GraspStep;
using GoalHandleMoveArm = rclcpp_action::ClientGoalHandle<MoveArm>;     // lato client: un goal inviato
using GoalHandleGraspStep = rclcpp_action::ServerGoalHandle<GraspStep>; // lato server: un goal ricevuto


class WallGraspNode : public rclcpp::Node
{
    public:
        WallGraspNode()
        : Node("wall_grasp_node")
        {
            // pose lungo la verticale, rispetto all'altezza della piastra del muro (m)
            declare_parameter("approach_height", 0.30);   // la telecamera deve ancora vedere il muro
            get_parameter("approach_height", approach_height_);
            declare_parameter("grasp_depth", 0.001);
            get_parameter("grasp_depth", grasp_depth_);
            declare_parameter("lift_height", 0.35);
            get_parameter("lift_height", lift_height_);
            declare_parameter("drop_height", 0.008);
            get_parameter("drop_height", drop_height_);
            declare_parameter("retreat_height", 0.25);
            get_parameter("retreat_height", retreat_height_);
            // punto di deposito (x, y) e yaw del muro posato lì
            declare_parameter("deposit_position", std::vector<double>{0.35, 0.55});
            get_parameter("deposit_position", deposit_position_);
            declare_parameter("deposit_yaw", 1.5708);
            get_parameter("deposit_yaw", deposit_yaw_);
            // controlli: arrivo, posizione e yaw della pinza, muro spostato, età del rilevamento
            declare_parameter("arrive_tol", 0.005);
            get_parameter("arrive_tol", arrive_tol_);
            declare_parameter("xy_tol", 0.01);
            get_parameter("xy_tol", xy_tol_);
            declare_parameter("z_tol", 0.005);
            get_parameter("z_tol", z_tol_);
            declare_parameter("yaw_tol", 0.05);
            get_parameter("yaw_tol", yaw_tol_);
            declare_parameter("move_tol", 0.01);
            get_parameter("move_tol", move_tol_);
            declare_parameter("max_pose_age", 0.5);
            get_parameter("max_pose_age", max_pose_age_);
            // frame: dei goal e della posa del muro, e della pinza
            declare_parameter("reference_frame", "arm_base_link");
            get_parameter("reference_frame", reference_frame_);
            declare_parameter("gripper_frame", "arm_grasp_point");
            get_parameter("gripper_frame", gripper_frame_);

            // TF: posa misurata della pinza
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            // posa del muro, da uno qualsiasi dei rilevatori (rimappata dal launch)
            wallSubscriber_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
                "wall_pose", 10, std::bind(&WallGraspNode::wall_pose_subscriber, this, _1));
            gripperSubscriber_ = this->create_subscription<std_msgs::msg::String>(
                "/arm/gripper/state", 10, std::bind(&WallGraspNode::gripper_subscriber, this, _1));
            attachPublisher_ = this->create_publisher<std_msgs::msg::Empty>("/arm/gripper/attach", 10);
            detachPublisher_ = this->create_publisher<std_msgs::msg::Empty>("/arm/gripper/detach", 10);


            // client dei moti del braccio di arm_control_node, server dei passi di presa
            move_client_ = rclcpp_action::create_client<MoveArm>(this, "/arm/move_arm");
            step_server_ = rclcpp_action::create_server<GraspStep>(this, "/arm/grasp_step",
                std::bind(&WallGraspNode::handle_goal, this, _1, _2),
                std::bind(&WallGraspNode::handle_cancel, this, _1),
                std::bind(&WallGraspNode::handle_accepted, this, _1));
            // chiude un passo annullato che non ha un moto del braccio da annullare (attach e release aspettano la pinza)
            cancelTimer_ = this->create_wall_timer(std::chrono::milliseconds(100),
                std::bind(&WallGraspNode::check_cancel, this));

            RCLCPP_INFO(get_logger(), "Grasp steps on /arm/grasp_step: "
                        "approach, grasp, attach, lift, place, lower, release");
        }

    private:

        // come finisce un passo
        enum class Outcome { kSucceeded, kAborted, kCanceled };

        // ultima posa del muro, con il suo stamp
        void wall_pose_subscriber(const geometry_msgs::msg::PoseStamped& msg){
            if (msg.header.frame_id != reference_frame_){
                RCLCPP_WARN_ONCE(get_logger(), "Wall pose in frame '%s', expected '%s': ignored",
                                 msg.header.frame_id.c_str(), reference_frame_.c_str());
                return;
            }
            last_wall_ = msg;
            wall_seen_ = true;
        }

        // stato del giunto staccabile: chiude il passo attach; dopo un release, risale quando il muro è libero
        void gripper_subscriber(const std_msgs::msg::String& msg){
            attached_ = (msg.data == "attached");
            if (attached_ && waiting_attach_){
                finish_step(Outcome::kSucceeded, "Wall attached");
            }
            if (msg.data == "detached" && releasing_){
                releasing_ = false;
                send_move(backed_off(place_, retreat_height_));
            }
        }

        // server dell'action (tutorial "Writing an action server and client (C++)"): un passo alla volta
        rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID & uuid,
                                                std::shared_ptr<const GraspStep::Goal> goal){
            (void)uuid;
            static const std::vector<std::string> commands =
                {"approach", "grasp", "attach", "lift", "place", "lower", "release"};
            if (std::find(commands.begin(), commands.end(), goal->command) == commands.end()){
                RCLCPP_WARN(get_logger(), "Step rejected: unknown command '%s'", goal->command.c_str());
                return rclcpp_action::GoalResponse::REJECT;
            }
            if (goal->command == "place" && !goal->side.empty() && goal->side != "left" && goal->side != "right"){
                RCLCPP_WARN(get_logger(), "Step rejected: unknown side '%s'", goal->side.c_str());
                return rclcpp_action::GoalResponse::REJECT;
            }
            if (step_handle_){
                RCLCPP_WARN(get_logger(), "Step rejected: another step is running");
                return rclcpp_action::GoalResponse::REJECT;
            }
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        }

        // Ogni passo si può annullare. Se c'è un moto del braccio in corso, l'annullamento passa ad arm_control_node e il
        // passo finisce con il suo risultato. Un passo che aspetta la pinza (attach, release) potrebbe non ricevere mai
        // lo stato della pinza, per esempio quando magnet_gripper.py rifiuta l'attach: lo chiude check_cancel, così i
        // passi successivi non vengono rifiutati
        rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleGraspStep> goal_handle){
            (void)goal_handle;
            if (move_handle_){
                move_client_->async_cancel_goal(move_handle_);
                RCLCPP_INFO(get_logger(), "Cancel request forwarded to arm_control_node");
            } else {
                RCLCPP_INFO(get_logger(), "Cancel request received");
            }
            return rclcpp_action::CancelResponse::ACCEPT;
        }

        // un passo in annullamento, senza moti del braccio in corso o in partenza, finisce qui
        void check_cancel(){
            if (step_handle_ && step_handle_->is_canceling() && !move_handle_ && !move_pending_){
                finish_step(Outcome::kCanceled, "Step canceled");
            }
        }

        // qui si fanno i controlli del passo: se uno fallisce, il passo finisce con il motivo
        void handle_accepted(const std::shared_ptr<GoalHandleGraspStep> goal_handle){
            step_handle_ = goal_handle;
            const std::string cmd = goal_handle->get_goal()->command;
            side_ = goal_handle->get_goal()->side;
            RCLCPP_INFO(get_logger(), "Step '%s'", cmd.c_str());
            if (cmd != "attach" && !move_client_->action_server_is_ready()){
                finish_step(Outcome::kAborted, "MoveArm action server not available");
                return;
            }
            std::string reason = run_step(cmd);
            if (!reason.empty()){
                finish_step(Outcome::kAborted, reason);
            }
        }

        // goal del grasp point mandato ad arm_control_node
        void send_move(const KDL::Frame& goal_frame){
            MoveArm::Goal goal;
            goal.pose = tf2::toMsg(goal_frame);
            last_goal_ = goal_frame.p;

            // lato client del tutorial: tre callback, nessuna blocca l'executor
            auto options = rclcpp_action::Client<MoveArm>::SendGoalOptions();
            options.goal_response_callback = std::bind(&WallGraspNode::move_response, this, _1);
            options.feedback_callback = std::bind(&WallGraspNode::move_feedback, this, _1, _2);
            options.result_callback = std::bind(&WallGraspNode::move_result, this, _1);
            move_pending_ = true;   // finché arm_control_node non lo accetta o lo rifiuta
            move_client_->async_send_goal(goal, options);
            RCLCPP_INFO(get_logger(), "Goal sent: [%.4f, %.4f, %.4f]",
                        goal_frame.p.x(), goal_frame.p.y(), goal_frame.p.z());
        }

        // arm_control_node ha accettato o rifiutato il moto
        void move_response(const GoalHandleMoveArm::SharedPtr & goal_handle){
            move_pending_ = false;
            if (!goal_handle){
                if (step_handle_) finish_step(Outcome::kAborted, "arm goal rejected by arm_control_node (see its log)");
                return;
            }
            move_handle_ = goal_handle;
            // passo annullato mentre il goal era in viaggio: annulla anche il moto
            if (step_handle_ && step_handle_->is_canceling()){
                move_client_->async_cancel_goal(move_handle_);
            }
        }

        // errore del moto del braccio, inoltrato come feedback del passo
        void move_feedback(GoalHandleMoveArm::SharedPtr, const std::shared_ptr<const MoveArm::Feedback> feedback){
            if (!step_handle_) return;
            auto step_feedback = std::make_shared<GraspStep::Feedback>();
            step_feedback->position_error = feedback->position_error;
            step_handle_->publish_feedback(step_feedback);
        }

        // fine del moto del braccio: fine del passo
        void move_result(const GoalHandleMoveArm::WrappedResult & result){
            move_handle_.reset();
            if (!step_handle_) return;
            if (result.code == rclcpp_action::ResultCode::CANCELED){
                finish_step(Outcome::kCanceled, "Step canceled");
            }
            else if (result.code != rclcpp_action::ResultCode::SUCCEEDED){
                finish_step(Outcome::kAborted, "arm motion failed: " + result.result->message);
            }
            else if (retry_){
                finish_step(Outcome::kAborted, "the wall moved: new approach done, send 'grasp' again");
            }
            else {
                finish_step(Outcome::kSucceeded, "Motion completed");
            }
        }

        // chiude il passo in esecuzione con il suo risultato
        void finish_step(Outcome outcome, const std::string& message){
            auto result = std::make_shared<GraspStep::Result>();
            result->success = (outcome == Outcome::kSucceeded);
            result->message = message;
            if (outcome == Outcome::kSucceeded){
                step_handle_->succeed(result);
                RCLCPP_INFO(get_logger(), "Step done: %s", message.c_str());
            } else if (outcome == Outcome::kAborted){
                step_handle_->abort(result);
                RCLCPP_WARN(get_logger(), "Step failed: %s", message.c_str());
            } else {
                step_handle_->canceled(result);
                RCLCPP_INFO(get_logger(), "Step canceled");
            }
            step_handle_.reset();
            waiting_attach_ = false;
            releasing_ = false;
            retry_ = false;
        }

        // orientamento della pinza per la presa: asse z dell'utensile verso l'interno della piastra. La sommità del muro
        // è orizzontale, quindi della rotazione del muro resta solo lo yaw (rollio e beccheggio sono rumore del
        // rilevamento); per un muro inclinato diventerebbe R_wall * Ry(pi)
        static KDL::Rotation grasp_rotation(const KDL::Rotation& R_wall){
            double roll, pitch, yaw;
            R_wall.GetRPY(roll, pitch, yaw);
            return KDL::Rotation::RotZ(yaw)*KDL::Rotation::RotY(M_PI);
        }

        // frame di presa su una posa del muro: centro della piastra, orientamento della pinza
        static KDL::Frame grasp_frame(const geometry_msgs::msg::Pose& wall){
            KDL::Frame F;
            tf2::fromMsg(wall, F);
            return KDL::Frame(grasp_rotation(F.M), F.p);
        }

        // frame a distanza h da F, all'indietro lungo l'asse z dell'utensile (sopra F se la pinza guarda in basso)
        static KDL::Frame backed_off(const KDL::Frame& F, double h){
            return KDL::Frame(F.M, F.p - h*F.M.UnitZ());
        }

        // angolo della rotazione da Ra a Rb: tutto l'errore di orientamento in un numero
        static double rotation_angle(const KDL::Rotation& Ra, const KDL::Rotation& Rb){
            KDL::Vector axis;
            return (Ra.Inverse()*Rb).GetRotAngle(axis);
        }

        // frame di presa sul muro e al deposito (punto e yaw dati, all'altezza della piastra)
        void set_target(const geometry_msgs::msg::Pose& wall){
            target_ = grasp_frame(wall);
            place_ = KDL::Frame(KDL::Rotation::RotZ(deposit_yaw_)*KDL::Rotation::RotY(M_PI),
                                KDL::Vector(deposit_position_[0], deposit_position_[1], target_.p.z()));
            target_set_ = true;
        }

        // l'ultima posa del muro è recente (il muro è inquadrato adesso)
        bool wall_fresh(){
            if (!wall_seen_) return false;
            double age = (this->get_clock()->now() - rclcpp::Time(last_wall_.header.stamp)).seconds();
            return age < max_pose_age_;
        }

        // posa misurata della pinza dalla TF
        bool measured_gripper(KDL::Frame& G){
            try {
                G = tf2::transformToKDL(
                    tf_buffer_->lookupTransform(reference_frame_, gripper_frame_, tf2::TimePointZero));
                return true;
            } catch (const tf2::TransformException& ex) {
                RCLCPP_WARN(get_logger(), "No gripper pose from TF: %s", ex.what());
                return false;
            }
        }

        // la pinza è entro arrive_tol dall'ultimo goal inviato
        bool arrived(){
            KDL::Frame G;
            if (!measured_gripper(G)) return false;
            double d = (G.p - last_goal_).Norm();
            if (d >= arrive_tol_){
                RCLCPP_WARN(get_logger(), "Gripper %.1f mm from the last goal (tolerance %.1f mm)",
                            1000*d, 1000*arrive_tol_);
            }
            return d < arrive_tol_;
        }

        // avvia un passo; restituisce perché non si può fare, vuoto se è partito
        std::string run_step(const std::string& cmd){
            if (cmd == "approach"){
                if (!wall_fresh()) return "wall not visible";
                // fotografia della posa del muro, il bersaglio di tutta la presa
                set_target(last_wall_.pose);
                RCLCPP_INFO(get_logger(), "Wall at [%.4f, %.4f, %.4f]",
                            target_.p.x(), target_.p.y(), target_.p.z());
                send_move(backed_off(target_, approach_height_));
            }
            else if (cmd == "grasp"){
                if (!target_set_) return "send 'approach' first";
                if (!arrived()) return "the arm is not at the approach pose";
                if (!wall_fresh()) return "wall not visible from the approach pose";
                // guarda di nuovo il muro: se si è spostato, si avvicina alla nuova posa
                const KDL::Frame seen = grasp_frame(last_wall_.pose);
                double d = (seen.p - target_.p).Norm();
                double angle = rotation_angle(target_.M, seen.M);
                if (d > move_tol_ || angle > yaw_tol_){
                    RCLCPP_WARN(get_logger(), "The wall moved (%.1f mm, %.3f rad): new approach", 1000*d, angle);
                    set_target(last_wall_.pose);
                    retry_ = true;   // il passo finisce con success false quando il braccio è alla nuova posa di avvicinamento
                    send_move(backed_off(target_, approach_height_));
                    return "";
                }
                send_move(backed_off(target_, -grasp_depth_));   // grasp_depth dentro la piastra
            }
            else if (cmd == "attach"){
                if (!target_set_) return "no target";
                if (!arrived()) return "the arm has not reached the grasp pose";
                KDL::Frame G;
                if (!measured_gripper(G)) return "no gripper pose from TF";
                // il magnete tiene solo se la pinza è sulla piastra: scarto lungo l'asse di avvicinamento (altezza),
                // scarto trasversale (centratura) e rotazione rispetto al frame di presa
                const KDL::Vector e = G.p - target_.p;
                const KDL::Vector axis = target_.M.UnitZ();
                double dz = std::fabs(KDL::dot(e, axis));
                double dxy = (e - KDL::dot(e, axis)*axis).Norm();
                double angle = rotation_angle(target_.M, G.M);
                if (dxy > xy_tol_ || dz > z_tol_ || angle > yaw_tol_){
                    char reason[100];
                    std::snprintf(reason, sizeof(reason), "gripper off the plate (xy %.1f mm, z %.1f mm, %.3f rad)",
                                  1000*dxy, 1000*dz, angle);
                    return reason;
                }
                waiting_attach_ = true;   // il passo finisce quando lo stato della pinza diventa 'attached'
                attachPublisher_->publish(std_msgs::msg::Empty());
                RCLCPP_INFO(get_logger(), "Attach sent (xy %.1f mm, z %.1f mm, %.3f rad)",
                            1000*dxy, 1000*dz, angle);
            }
            else if (cmd == "lift" || cmd == "place" || cmd == "lower"){
                if (!attached_) return "the wall is not attached";
                if (cmd == "lift")
                    send_move(backed_off(target_, lift_height_));
                else if (cmd == "place"){
                    // deposito sul lato scelto dal coordinatore: quello a destra è quello a sinistra
                    // (deposit_position, deposit_yaw) specchiato rispetto all'asse della base
                    const double sign = (side_ == "right") ? -1.0 : 1.0;
                    place_ = KDL::Frame(KDL::Rotation::RotZ(sign*deposit_yaw_)*KDL::Rotation::RotY(M_PI),
                                        KDL::Vector(deposit_position_[0], sign*deposit_position_[1], target_.p.z()));
                    RCLCPP_INFO(get_logger(), "Deposit on the %s", sign > 0 ? "left" : "right");
                    send_move(backed_off(place_, lift_height_));
                }
                else
                    send_move(backed_off(place_, drop_height_));
            }
            else if (cmd == "release"){
                if (!attached_) return "the wall is not attached";
                if (!arrived()) return "the arm has not reached the drop pose";
                releasing_ = true;   // la risalita parte quando lo stato diventa 'detached'
                detachPublisher_->publish(std_msgs::msg::Empty());
                RCLCPP_INFO(get_logger(), "Detach sent");
            }
            return "";
        }


        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr wallSubscriber_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr gripperSubscriber_;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr attachPublisher_;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr detachPublisher_;
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
        rclcpp_action::Client<MoveArm>::SharedPtr move_client_;
        rclcpp_action::Server<GraspStep>::SharedPtr step_server_;
        GoalHandleMoveArm::SharedPtr move_handle_;            // moto del braccio del passo, nullo se non c'è
        std::shared_ptr<GoalHandleGraspStep> step_handle_;    // passo in esecuzione, nullo se non c'è
        rclcpp::TimerBase::SharedPtr cancelTimer_;

        double approach_height_, grasp_depth_, lift_height_, drop_height_, retreat_height_;
        std::vector<double> deposit_position_;
        double deposit_yaw_;
        double arrive_tol_, xy_tol_, z_tol_, yaw_tol_, move_tol_, max_pose_age_;
        std::string reference_frame_, gripper_frame_;

        geometry_msgs::msg::PoseStamped last_wall_;   // ultima posa del muro
        KDL::Frame target_;                          // frame di presa sul muro, fissato all'avvicinamento
        KDL::Frame place_;                           // frame di presa al deposito
        KDL::Vector last_goal_;                      // posizione dell'ultimo goal mandato a MoveArm
        bool wall_seen_ = false;
        bool target_set_ = false;
        bool attached_ = false;
        bool releasing_ = false;
        bool waiting_attach_ = false;   // attach inviato, in attesa dello stato della pinza
        bool retry_ = false;            // il muro si è spostato durante 'grasp': nuovo avvicinamento in corso
        bool move_pending_ = false;     // goal di MoveArm inviato, non ancora accettato o rifiutato
        std::string side_;              // lato del deposito nel passo in esecuzione (place)
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WallGraspNode>());
    rclcpp::shutdown();
    return 0;
}