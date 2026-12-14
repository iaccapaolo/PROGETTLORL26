#include "kdl_robot.h"

KDLRobot::KDLRobot(KDL::Tree &robot_tree, const std::string &base_link, const std::string &tip_link)
{
    createChain(robot_tree, base_link, tip_link);
    n_ = chain_.getNrOfJoints();
    tip_inertia_ = chain_.segments.back().getInertia();
    jntArray_ = KDL::JntArray(n_);
    jntVel_ = KDL::JntArray(n_);
    coriol_ = KDL::JntArray(n_);
    grav_ = KDL::JntArray(n_);
    jsim_.resize(n_);
    s_J_f_ = KDL::Jacobian(n_);   s_J_f_.data.setZero();
    s_J_ee_ = KDL::Jacobian(n_);  s_J_ee_.data.setZero();
    dynParam_ = std::make_unique<KDL::ChainDynParam>(chain_, KDL::Vector(0, 0, -9.81));
    jacSol_ = std::make_unique<KDL::ChainJntToJacSolver>(chain_);
    fkPosSol_ = std::make_unique<KDL::ChainFkSolverPos_recursive>(chain_);
}

// modello nella configurazione misurata, una volta per passo di controllo: M, C, g nello spazio dei giunti, posa e
// jacobiano dell'end-effector. Niente twist, derivata del jacobiano o jacobiano nel frame del corpo: il controllore non li usa
void KDLRobot::update(const Eigen::VectorXd &_jnt_values, const Eigen::VectorXd &_jnt_vel)
{
    int err;
    jntArray_.data = _jnt_values;
    jntVel_.data = _jnt_vel;

    // spazio dei giunti
    err = dynParam_->JntToMass(jntArray_, jsim_); if(err != 0) {std::cout << strError(err);};
    err = dynParam_->JntToCoriolis(jntArray_, jntVel_, coriol_); if(err != 0) {std::cout << strError(err);};
    err = dynParam_->JntToGravity(jntArray_, grav_); if(err != 0) {std::cout << strError(err);};

    // flangia del robot
    KDL::Frame s_F_f;
    err = fkPosSol_->JntToCart(jntArray_, s_F_f); if(err < 0) {std::cout << strError(err);};
    err = jacSol_->JntToJac(jntArray_, s_J_f_); if(err != 0) {std::cout << strError(err);};

    // end-effector: stesso orientamento del jacobiano, punto di riferimento spostato dalla flangia all'end-effector
    s_F_ee_ = s_F_f*f_F_ee_;
    KDL::changeRefPoint(s_J_f_, s_F_ee_.p - s_F_f.p, s_J_ee_);
}


////////////////////////////////////////////////////////////////////////////////
//                                 CATENA                                     //
////////////////////////////////////////////////////////////////////////////////

void KDLRobot::createChain(KDL::Tree &robot_tree, const std::string &base_link, const std::string &tip_link)
{
    if(!robot_tree.getChain(base_link, tip_link, chain_))
    {
        std::cout << "Failed to create KDL robot" << std::endl;
        return;
    }
    std::cout << "KDL robot model created" << std::endl;
    std::cout << "with " << chain_.getNrOfJoints() << " joints" << std::endl;
    std::cout << "and " << chain_.getNrOfSegments() << " segments" << std::endl;
}

unsigned int KDLRobot::getNrJnts()
{
    return n_;
}

////////////////////////////////////////////////////////////////////////////////
//                                 GIUNTI                                     //
////////////////////////////////////////////////////////////////////////////////

Eigen::VectorXd KDLRobot::getJntValues()
{
    return jntArray_.data;
}

Eigen::VectorXd KDLRobot::getJntVelocities()
{
    return jntVel_.data;
}

Eigen::MatrixXd KDLRobot::getJsim()
{
    return jsim_.data;
}

Eigen::VectorXd KDLRobot::getCoriolis()
{
    return coriol_.data;
}

Eigen::VectorXd KDLRobot::getGravity()
{
    return grav_.data;
}

////////////////////////////////////////////////////////////////////////////////
//                              END-EFFECTOR                                  //
////////////////////////////////////////////////////////////////////////////////

KDL::Frame KDLRobot::getEEFrame()
{
    return s_F_ee_;
}

KDL::Jacobian KDLRobot::getEEJacobian()
{
    return s_J_ee_;
}

void KDLRobot::addEE(const KDL::Frame &_f_F_ee)
{
    f_F_ee_ = _f_F_ee;
    this->update(jntArray_.data, jntVel_.data);
}

// carico tenuto in punta (inerzia nel frame della punta), aggiunto all'ultimo segmento della catena.
// I solutori della dinamica tengono un riferimento a chain_, quindi M, C e g lo includono dal prossimo update.
void KDLRobot::setPayload(const KDL::RigidBodyInertia &_payload)
{
    chain_.segments.back().setInertia(tip_inertia_ + _payload);
}


////////////////////////////////////////////////////////////////////////////////
//                              ALTRE FUNZIONI                                //
////////////////////////////////////////////////////////////////////////////////
// implementazione copiata da <kdl/isolveri.hpp> perché
// KDL::ChainDynSolver eredita *privatamente* da SolverI ... -.-'
std::string KDLRobot::strError(const int error) {

  // clang-format off
  switch(error) {
  case KDL::SolverI::E_NOERROR:                 return "No error \n"; break;
  case KDL::SolverI::E_NO_CONVERGE:             return "[ERROR] Failed to converge \n"; break;
  case KDL::SolverI::E_UNDEFINED:               return "[ERROR] Undefined value \n"; break;
  case KDL::SolverI::E_DEGRADED:                return "[ERROR] Converged but degraded solution \n"; break;

  // introdotti in melodic
  case KDL::SolverI::E_NOT_UP_TO_DATE:          return "[ERROR] Internal data structures not up to date with Chain \n"; break;
  case KDL::SolverI::E_SIZE_MISMATCH:           return "[ERROR] The size of the input does not match the internal state \n"; break;
  case KDL::SolverI::E_MAX_ITERATIONS_EXCEEDED: return "[ERROR] The maximum number of iterations is exceeded \n"; break;
  case KDL::SolverI::E_OUT_OF_RANGE:            return "[ERROR] The requested index is out of range \n"; break;
  case KDL::SolverI::E_NOT_IMPLEMENTED:         return "[ERROR] The requested function is not yet implemented \n"; break;
  case KDL::SolverI::E_SVD_FAILED:              return "[ERROR] SVD failed \n"; break;

  default: return "UNKNOWN ERROR";
  }
  // clang-format on
}
