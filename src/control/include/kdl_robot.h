#ifndef KDLROBOT
#define KDLROBOT

#include <iostream>
#include <memory>
#include <string>

#include <kdl/chain.hpp>
#include <kdl/chaindynparam.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/tree.hpp>
#include <kdl/frames.hpp>
#include <kdl/frames_io.hpp>
#include <kdl/solveri.hpp>

#include "utils.h"

// modello KDL di una catena seriale: cinematica e dinamica nella configurazione data a update().
// Si calcola solo quello che legge il controllore: M, C, g, posa e jacobiano dell'end-effector
class KDLRobot
{
public:
    KDLRobot(KDL::Tree &robot_tree, const std::string &base_link, const std::string &tip_link);

    void update(const Eigen::VectorXd &_jnt_values, const Eigen::VectorXd &_jnt_vel);
    unsigned int getNrJnts();
    void addEE(const KDL::Frame &_f_tip);
    void setPayload(const KDL::RigidBodyInertia &_payload);

    // giunti
    Eigen::MatrixXd getJsim();
    Eigen::VectorXd getCoriolis();
    Eigen::VectorXd getGravity();
    Eigen::VectorXd getJntValues();
    Eigen::VectorXd getJntVelocities();

    // end-effector
    KDL::Frame getEEFrame();
    KDL::Jacobian getEEJacobian();

private:
    void createChain(KDL::Tree &robot_tree, const std::string &base_link, const std::string &tip_link);
    std::string strError(const int error);

    // catena e solutori (tengono un riferimento a chain_)
    unsigned int n_;
    KDL::Chain chain_;
    KDL::RigidBodyInertia tip_inertia_;   // inerzia dell'ultimo segmento senza carico
    std::unique_ptr<KDL::ChainDynParam> dynParam_;
    std::unique_ptr<KDL::ChainJntToJacSolver> jacSol_;
    std::unique_ptr<KDL::ChainFkSolverPos_recursive> fkPosSol_;

    // giunti
    KDL::JntSpaceInertiaMatrix jsim_;
    KDL::JntArray jntArray_;
    KDL::JntArray jntVel_;
    KDL::JntArray coriol_;
    KDL::JntArray grav_;

    // end-effector
    KDL::Frame f_F_ee_;             // frame dell'end-effector nel frame della flangia
    KDL::Frame s_F_ee_;             // frame dell'end-effector nel frame spaziale
    KDL::Jacobian s_J_f_;           // jacobiano della flangia nel frame spaziale (allocato una volta, usato da update)
    KDL::Jacobian s_J_ee_;          // jacobiano dell'end-effector nel frame spaziale
};

#endif
