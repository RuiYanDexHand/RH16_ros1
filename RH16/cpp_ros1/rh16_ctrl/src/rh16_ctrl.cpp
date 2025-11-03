#include <ros/ros.h>
#include <ros/package.h>
#include <string>
#include <thread>
#include <Eigen/Dense>
#include <unistd.h>

#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>

#include "rh16_cmd/Rh16Cmd.h"
#include "rh16_msg/Rh16Msg.h"
#include "rh16_cmd/Rh16fk.h"
#include "rh16_cmd/Rh16ik.h"

extern "C" {
  #include "ryhandlib_port.h"
  #include "can_socket.h"
}

static pthread_t thread_id;
static volatile int thread_go = 1;

namespace ruiyan { namespace rh16 {

class Rh16CtrlRos1 {
public:
  Rh16CtrlRos1(ros::NodeHandle& nh)
  : nh_(nh) {
    nh_.param<std::string>("ryhand_pub_topic_name", pub_name_, "ryhand_status");
    nh_.param<std::string>("ryhand_sub_topic_name", sub_name_, "ryhand_cmd");
    nh_.param<std::string>("control_type", control_type_, "normal");

    nh_.param<int>("force_lr", force_lr_, -1); // -1: follow message; 0: force left; 1: force right
    ROS_INFO("[rh16_ctrl_ros1] Params: pub='%s' sub='%s' control_type='%s' force_lr=%d", pub_name_.c_str(), sub_name_.c_str(), control_type_.c_str(), force_lr_);

    // Adjustable params to avoid thumb/index interference and lock pos tuning
    nh_.param<int>("lock_pos_16", lock_pos_16_, 1024);
    double tmp_deg = 0.0;
    nh_.param<double>("thumb_abd_bias_deg", tmp_deg, 0.0); thumb_abd_bias_rad_ = tmp_deg * M_PI / 180.0;
    nh_.param<double>("index_abd_bias_deg", tmp_deg, 0.0); index_abd_bias_rad_ = tmp_deg * M_PI / 180.0;

    // Resolve URDF path directly from package share via rospack
    std::string pkg_path;
    if (!ros::package::getPath("rh16_ctrl").empty()) 
    {
      pkg_path = ros::package::getPath("rh16_ctrl");
    } 
    else 
    {
      ROS_WARN("[rh16_ctrl_ros1] rospack getPath failed, using runtime CWD fallback");
      char cwd[4096]; getcwd(cwd, sizeof(cwd));
      pkg_path = std::string(cwd);
    }
    urdf_dir_ = pkg_path + "/urdf";

    urdf_filename_l_ = urdf_dir_ + "/rh1621hand_z.urdf";
    urdf_filename_r_ = urdf_dir_ + "/rh1621hand_y.urdf";
    ROS_INFO("[rh16_ctrl_ros1] URDF L='%s' R='%s'", urdf_filename_l_.c_str(), urdf_filename_r_.c_str());

    fingertip_l_[0] = "fz1615"; fingertip_l_[1] = "fz1625"; fingertip_l_[2] = "fz1635"; fingertip_l_[3] = "fz1645"; fingertip_l_[4] = "fz1655";
    fingertip_r_[0] = "fy1615"; fingertip_r_[1] = "fy1625"; fingertip_r_[2] = "fy1635"; fingertip_r_[3] = "fy1645"; fingertip_r_[4] = "fy1655";

    try {
      pinocchio::urdf::buildModel(urdf_filename_l_, model_l_);
      data_l_ = pinocchio::Data(model_l_);
      pinocchio::urdf::buildModel(urdf_filename_r_, model_r_);
      data_r_ = pinocchio::Data(model_r_);
      ROS_INFO("[rh16_ctrl_ros1] Loaded URDFs: nq(L)=%d nq(R)=%d", (int)model_l_.nq, (int)model_r_.nq);
    } 
    catch (const std::exception& e) {
      ROS_ERROR("[rh16_ctrl_ros1] URDF load failed: %s", e.what());
    }

      q_.resize(model_l_.nq); q_.setZero();
      q_fk_.resize(model_l_.nq); q_fk_.setZero();
      q_ik_.resize(model_l_.nq); q_ik_.setZero();
      q_iik_.resize(model_l_.nq); q_iik_.setZero();

      // poly coefficients copied as-is
      poly_coeff_[0][0] = -1.426426e-08;
      poly_coeff_[0][1] = 1.511570e-06;
      poly_coeff_[0][2] = -5.745938e-05;
      poly_coeff_[0][3] = 3.579750e-03;
      poly_coeff_[0][4] = 7.370831e-01;
      poly_coeff_[0][5] = 1.932756e-02;

      poly_coeff_[1][0] = -1.330914e-08;
      poly_coeff_[1][1] = 1.241940e-06;
      poly_coeff_[1][2] = -3.936331e-05;
      poly_coeff_[1][3] = 3.103138e-03;
      poly_coeff_[1][4] = 7.492099e-01;
      poly_coeff_[1][5] = 4.704934e-03;

      poly_coeff_[2][0] = -1.366696e-08;
      poly_coeff_[2][1] = 1.374499e-06;
      poly_coeff_[2][2] = -4.831522e-05;
      poly_coeff_[2][3] = 3.334065e-03;
      poly_coeff_[2][4] = 7.416797e-01;
      poly_coeff_[2][5] = 1.207550e-02;

      poly_coeff_[3][0] = -1.330914e-08;
      poly_coeff_[3][1] = 1.241940e-06;
      poly_coeff_[3][2] = -3.936331e-05;
      poly_coeff_[3][3] = 3.103138e-03;
      poly_coeff_[3][4] = 7.492099e-01;
      poly_coeff_[3][5] = 4.704934e-03;

      poly_coeff_[4][0] = -1.203748e-08;
      poly_coeff_[4][1] = 1.027438e-06;
      poly_coeff_[4][2] = -2.572295e-05;
      poly_coeff_[4][3] = 2.748458e-03;
      poly_coeff_[4][4] = 7.507384e-01;
      poly_coeff_[4][5] = 8.765663e-04;

    if (control_type_ == "normal") {
      pub_ = nh_.advertise<rh16_msg::Rh16Msg>(pub_name_, 10);
      sub_ = nh_.subscribe(sub_name_, 10, &Rh16CtrlRos1::cmdCallback, this);
      timer_ = nh_.createTimer(ros::Duration(0.01), &Rh16CtrlRos1::pubState, this);
      ROS_INFO("[rh16_ctrl_ros1] Started in 'normal' mode. Pub='%s' Sub='%s'", pub_name_.c_str(), sub_name_.c_str());
    } 
    else 
    {
      ROS_WARN("[rh16_ctrl_ros1] Started in '%s' mode: no periodic pub/sub", control_type_.c_str());
    }

    srv_fk_ = nh_.advertiseService("rh16_fk", &Rh16CtrlRos1::rh16fkCallback, this);
    srv_ik_ = nh_.advertiseService("rh16_ik", &Rh16CtrlRos1::rh16ikCallback, this);
    ROS_INFO("[rh16_ctrl_ros1] Services ready: rh16_fk, rh16_ik");
  }

  // Services (ROS1 signatures)
  bool rh16fkCallback(rh16_cmd::Rh16fk::Request& req, rh16_cmd::Rh16fk::Response& res) {
    ROS_DEBUG("[rh16_ctrl_ros1] rh16_fk request lr=%d base=(%.3f,%.3f,%.3f) rpy=(%.3f,%.3f,%.3f)", req.lr, req.x_base, req.y_base, req.z_base, req.roll_base, req.pitch_base, req.yaw_base);
    selectModelByLR(req.lr, model_fk_, data_fk_, fingertip_fk_);

    q_fk_.setZero();
    for (int i = 0; i < 20; i += 4) 
    {
      q_fk_[ i/4*5 + 0 ] = req.j_ang[i + 0];
      q_fk_[ i/4*5 + 1 ] = req.j_ang[i + 1];
      q_fk_[ i/4*5 + 2 ] = req.j_ang[i + 2];
      q_fk_[ i/4*5 + 3 ] = req.j_ang[i + 3];
    }

    forwardKinematics(model_fk_, data_fk_, q_fk_);
    ROS_DEBUG("[rh16_ctrl_ros1] rh16_fk computed FK");

    pinocchio::SE3 e1 = data_fk_.oMi[ model_fk_.getJointId(fingertip_fk_[0]) ];
    pinocchio::SE3 e2 = data_fk_.oMi[ model_fk_.getJointId(fingertip_fk_[1]) ];
    pinocchio::SE3 e3 = data_fk_.oMi[ model_fk_.getJointId(fingertip_fk_[2]) ];
    pinocchio::SE3 e4 = data_fk_.oMi[ model_fk_.getJointId(fingertip_fk_[3]) ];
    pinocchio::SE3 e5 = data_fk_.oMi[ model_fk_.getJointId(fingertip_fk_[4]) ];

    Eigen::Matrix3d Rb = rotFromRPY(req.roll_base, req.pitch_base, req.yaw_base);
    pinocchio::SE3 base_to_world(Rb, Eigen::Vector3d(req.x_base, req.y_base, req.z_base));

    std::vector<pinocchio::SE3> ends = { base_to_world * e1, base_to_world * e2, base_to_world * e3, base_to_world * e4, base_to_world * e5 };

    for (int i = 0; i < 5; ++i) {
      res.x[i] = ends[i].translation().x();
      res.y[i] = ends[i].translation().y();
      res.z[i] = ends[i].translation().z();
      Eigen::Quaterniond q(ends[i].rotation());
      res.w[i] = q.w(); res.i[i] = q.x(); res.j[i] = q.y(); res.k[i] = q.z();
      Eigen::Vector3d rpy = ends[i].rotation().eulerAngles(0,1,2);
      res.roll[i] = rpy[0]; res.pitch[i] = rpy[1]; res.yaw[i] = rpy[2];
    }
    return true;
  }

  bool rh16ikCallback(rh16_cmd::Rh16ik::Request& req, rh16_cmd::Rh16ik::Response& res) {
    ROS_DEBUG("[rh16_ctrl_ros1] rh16_ik request lr=%d", req.lr);
    selectModelByLR(req.lr, model_ik_, data_ik_, fingertip_ik_);
    rh16ik(model_ik_, data_ik_, q_ik_, fingertip_ik_, req, res);
    ROS_DEBUG("[rh16_ctrl_ros1] rh16_ik solved");
    return true;
  }

  void cmdCallback(const rh16_cmd::Rh16Cmd::ConstPtr& msg) {
    rh16_cmd::Rh16Cmd cmd = *msg;
    if (force_lr_ == 0) cmd.lr = 0; else if (force_lr_ == 1) cmd.lr = 1; // override if forced
    rh16msg_.lr = cmd.lr;
    ROS_INFO_THROTTLE(1.0, "[rh16_ctrl_ros1] cmd: mode=%d lr=%d (force_lr=%d)", (int)cmd.mode, (int)cmd.lr, force_lr_);

    // Set write buffers
    for (int i = 0; i < 16; ++i) 
    {
      sutServoDataW[i].stuCmd.usTp = cmd.m_pos[i];
      sutServoDataW[i].stuCmd.usTv = cmd.m_spd[i];
      sutServoDataW[i].stuCmd.usTc = cmd.m_curlimit[i];
    }

    switch (cmd.mode) {
      case 2: { // end pos -> IK -> motors
        selectModelByLR(cmd.lr, model_, data_, fingertip_);

        rh16_cmd::Rh16ik::Request req; rh16_cmd::Rh16ik::Response res;
        req.lr = cmd.lr;
        req.x_base = cmd.x_base; req.y_base = cmd.y_base; req.z_base = cmd.z_base;
        req.roll_base = cmd.roll_base; req.pitch_base = cmd.pitch_base; req.yaw_base = cmd.yaw_base;
        for (int i=0;i<5;++i){ req.x[i]=cmd.x[i]; req.y[i]=cmd.y[i]; req.z[i]=cmd.z[i]; req.roll[i]=cmd.roll[i]; req.pitch[i]=cmd.pitch[i]; req.yaw[i]=cmd.yaw[i]; }
        rh16ik(model_, data_, q_iik_, fingertip_, req, res);
        // Guard: if IK produced no valid joints, skip mapping to avoid bad motor targets
        bool any_valid=false; for(int i=0;i<20;++i){ if(std::fabs(res.j_ang[i])>1e-6){ any_valid=true; break; } }
        if(!any_valid){ ROS_WARN("[rh16_ctrl_ros1] IK produced no valid joints; skip mapping"); break; }
        for (int i=0;i<20;++i) cmd.j_ang[i] = res.j_ang[i];
        // fallthrough to rad mapping
      }
      case 1: { // rad -> motors
        for (int i = 0; i < 20; ++i) {
          if (i % 4 == 3) 
          {
            // Joint indices per finger: i-3 (abd/add), i-2 (prox flex), i-1 (mid flex), i-0 (dist flex)
            double j0 = cmd.j_ang[i - 3];
            double j1 = cmd.j_ang[i - 2];
            double j2 = cmd.j_ang[i - 1];
            double j3 = cmd.j_ang[i - 0];

            // Apply small abduction/adduction bias to thumb (finger 0) and index (finger 1)
            int finger = i/4;
            if (finger == 0) j0 += thumb_abd_bias_rad_;
            if (finger == 1) j0 += index_abd_bias_rad_;

            int p1 = map_rad_to_value_full_range(j0);
            int p2 = map_rad90_to_value(j1);
            int p3 = map_rad75_to_value(j2);
            int p4 = map_rad75_to_value(j3); (void)p4;

            if (p1 > 4095/4) p1 = 4095/4; if (p1 < -4095/4) p1 = -4095/4;
            int p5 = p2 - p1/2; int p6 = p2 + p1/2;
            clamp_0_4095(p5); clamp_0_4095(p6); clamp_0_4095(p3);

            sutServoDataW[(i/4*3)+0].stuCmd.usTp = p5;
            sutServoDataW[(i/4*3)+1].stuCmd.usTp = p6;
            sutServoDataW[(i/4*3)+2].stuCmd.usTp = p3;
            sutServoDataW[(i/4*3)+3].stuCmd.usTp = p4;
            ROS_DEBUG("[rh16_ctrl_ros1] finger=%d set Tp={%d,%d,%d,%d}", finger, p5, p6, p3, p4);
          }
        }
        ROS_INFO("[rh16_ctrl_ros1] Sending motor update");
        UpdataMotor();
        break;
      }
      case 0: { // raw
        UpdataMotor();
        break;
      }
      default: break;
    }
  }

  void pubState(const ros::TimerEvent&) {
    rh16_msg::Rh16Msg out;
    out.lr = rh16msg_.lr;

    for (int i = 0; i < 16; ++i) {
      out.status[i] = sutServoDataR[i].stuInfo.ucStatus;
      int p = sutServoDataR[i].stuInfo.ub_P;
      int v = sutServoDataR[i].stuInfo.ub_V; if (v>2047) v -= 4096;
      int t = sutServoDataR[i].stuInfo.ub_I; if (t>2047) t -= 4096;
      out.m_pos[i]=p; out.m_spd[i]=v; out.m_cur[i]=t; out.m_force[i]=sutServoDataR[i].stuInfo.ub_F;
      if (i % 4 == 3) {
        ROS_DEBUG_THROTTLE(0.5, "[rh16_ctrl_ros1] feedback group idx=%d p={%d,%d,%d,%d} v={%d,%d,%d,%d} cur={%d,%d,%d,%d}",
          i/4,
          (int)out.m_pos[i-3], (int)out.m_pos[i-2], (int)out.m_pos[i-1], (int)out.m_pos[i],
          (int)out.m_spd[i-3], (int)out.m_spd[i-2], (int)out.m_spd[i-1], (int)out.m_spd[i],
          (int)out.m_cur[i-3], (int)out.m_cur[i-2], (int)out.m_cur[i-1], (int)out.m_cur[i]
        );
      }

      if (i%4==2) {
        if(out.lr){ std::swap(out.m_pos[i-2], out.m_pos[i-1]); std::swap(out.m_spd[i-2], out.m_spd[i-1]); std::swap(out.m_cur[i-2], out.m_cur[i-1]); }
        int pcom=(out.m_pos[i-1]+out.m_pos[i-2])/2; int perr=(out.m_pos[i-1]-out.m_pos[i-2]);
        out.j_ang[(i/3*4)+0]= value_to_rad_full_range(perr);
        out.j_ang[(i/3*4)+1]= value_to_rad90(pcom);
        int p3 = out.m_pos[i];
        out.j_ang[(i/3*4)+2]= value_to_rad75(p3);
        out.j_ang[(i/3*4)+3]= deg_to_rad( evaluatePolynomial(poly_coeff_[i/3], 3, rad_to_deg(value_to_rad75(p3)) ) );
      }
    }

    selectModelByLR(out.lr, model_, data_, fingertip_);
    for (int i=0;i<20;i+=4){ q_[i/4*5+0]=out.j_ang[i+0]; q_[i/4*5+1]=out.j_ang[i+1]; q_[i/4*5+2]=out.j_ang[i+2]; q_[i/4*5+3]=out.j_ang[i+3]; }
    forwardKinematics(model_, data_, q_);

    pinocchio::SE3 e1 = data_.oMi[ model_.getJointId(fingertip_[0]) ];
    pinocchio::SE3 e2 = data_.oMi[ model_.getJointId(fingertip_[1]) ];
    pinocchio::SE3 e3 = data_.oMi[ model_.getJointId(fingertip_[2]) ];
    pinocchio::SE3 e4 = data_.oMi[ model_.getJointId(fingertip_[3]) ];
    pinocchio::SE3 e5 = data_.oMi[ model_.getJointId(fingertip_[4]) ];

    out.x_base = rh16cmd_.x_base; out.y_base=rh16cmd_.y_base; out.z_base=rh16cmd_.z_base;
    out.roll_base=rh16cmd_.roll_base; out.pitch_base=rh16cmd_.pitch_base; out.yaw_base=rh16cmd_.yaw_base;

    Eigen::Matrix3d Rb = rotFromRPY(out.roll_base, out.pitch_base, out.yaw_base);
    pinocchio::SE3 base_to_world(Rb, Eigen::Vector3d(out.x_base, out.y_base, out.z_base));

    std::vector<pinocchio::SE3> ends = { base_to_world * e1, base_to_world * e2, base_to_world * e3, base_to_world * e4, base_to_world * e5 };
    for (int i=0;i<5;++i){
      out.x[i]=ends[i].translation().x(); out.y[i]=ends[i].translation().y(); out.z[i]=ends[i].translation().z();
      Eigen::Quaterniond q(ends[i].rotation()); out.w[i]=q.w(); out.i[i]=q.x(); out.j[i]=q.y(); out.k[i]=q.z();
      Eigen::Vector3d rpy = ends[i].rotation().eulerAngles(0,1,2);
      out.roll[i]=rpy[0]; out.pitch[i]=rpy[1]; out.yaw[i]=rpy[2];
    }

    pub_.publish(out);
  }

  // Helpers/Math (decls matching ROS2 behavior; bodies provided by original C files or inline here)
  static inline double rad_to_deg(double r){ return r*180.0/M_PI; }
  static inline double deg_to_rad(double d){ return d*M_PI/180.0; }
  static inline void clamp_0_4095(int& v){ if(v<0)v=0; else if(v>4095)v=4095; }
  static inline Eigen::Matrix3d rotFromRPY(double r,double p,double y){
    // Compose rotations and explicitly convert to a rotation matrix
    Eigen::Matrix3d R = (Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX())
                       * Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY())
                       * Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ())).toRotationMatrix();
    return R;
  }

  void UpdataMotor(){
    for(int i=0;i<15;i++){
      ROS_DEBUG("[rh16_ctrl_ros1] MoveMix id=%d Tp=%u Tv=%u Tc=%u", i+1, (unsigned)sutServoDataW[i].stuCmd.usTp, (unsigned)sutServoDataW[i].stuCmd.usTv, (unsigned)sutServoDataW[i].stuCmd.usTc);
      RyMotion_ServoMove_Mix(&stuServoCan, i+1, sutServoDataW[i].stuCmd.usTp, sutServoDataW[i].stuCmd.usTv, sutServoDataW[i].stuCmd.usTc, &sutServoDataR[i], 1);
    }
    const uint16_t LOCK_POS_16 = static_cast<uint16_t>(lock_pos_16_);
    ROS_DEBUG("[rh16_ctrl_ros1] MoveMix id=16 Tp=%u Tv=%u Tc=%u", (unsigned)LOCK_POS_16, 1000u, 80u);
    RyMotion_ServoMove_Mix(&stuServoCan, 16, LOCK_POS_16, 1000, 80, &sutServoDataR[15], 1);
  }

  void selectModelByLR(uint8_t lr, pinocchio::Model& model, pinocchio::Data& data, std::string ftip[5]){
    if (lr){ model = model_r_; data = data_r_; for(int i=0;i<5;++i) ftip[i]=fingertip_r_[i]; }
    else { model = model_l_; data = data_l_; for(int i=0;i<5;++i) ftip[i]=fingertip_l_[i]; }
  }

  // IK core port (signature mirrors ROS2 version, but using ROS1 service req/res types)
  void rh16ik(pinocchio::Model& model, pinocchio::Data& data, Eigen::VectorXd& q_ik, std::string ftip[5],
              const rh16_cmd::Rh16ik::Request& request, rh16_cmd::Rh16ik::Response& response){
    Eigen::Vector3d translation(request.x_base, request.y_base, request.z_base);
    Eigen::Matrix3d rotation = rotFromRPY(request.roll_base, request.pitch_base, request.yaw_base);
    pinocchio::SE3 base_to_world(rotation, translation);

    Eigen::Vector3d target_pos[5]; Eigen::Matrix3d target_rot[5]; pinocchio::SE3 target_poses[5];
    for(int i=0;i<5;i++){
      Eigen::Vector3d pos(request.x[i], request.y[i], request.z[i]);
      Eigen::Matrix3d R = rotFromRPY(request.roll[i], request.pitch[i], request.yaw[i]);
      pinocchio::SE3 pose(R, pos);
      target_pos[i]=pose.translation(); target_rot[i]=R; target_poses[i]=base_to_world.actInv(pose);
    }

    const std::vector<std::pair<int,int>> coupled_joints = {{2,3},{7,8},{12,13},{17,18},{22,23}};
    const std::vector<int> fixed_joints = {4,9,14,19,24};
    Eigen::VectorXd minq = model.lowerPositionLimit; Eigen::VectorXd maxq = model.upperPositionLimit;

    // Preserve incoming q_ik as initial guess to aid convergence; only reset if size mismatch
    if ((int)q_ik.size() != (int)model.nq) { q_ik.resize(model.nq); q_ik = pinocchio::neutral(model); }
    const double eps=1e-4; const int IT_MAX=150; const double DT=0.2; const double damp=1e-4;

    auto solve_finger_ik = [&](int finger_idx, const pinocchio::SE3& oMdes, int target_joint_id, Eigen::VectorXd& q_ik, bool* success){
      pinocchio::Data local_data(model);
      pinocchio::Data::Matrix6x J(6, model.nv); J.setZero();
      Eigen::VectorXd v(model.nv); Eigen::Matrix<double,6,1> err;
      *success = false;
      for(int i=0; i<IT_MAX; ++i){
        pinocchio::forwardKinematics(model, local_data, q_ik);
        const pinocchio::SE3 iMd = local_data.oMi[target_joint_id].actInv(oMdes);
        err = pinocchio::log6(iMd).toVector();
        if(err.norm() < eps){ *success=true; break; }
        pinocchio::computeJointJacobian(model, local_data, q_ik, target_joint_id, J);
        // Merge coupled joint columns (slave into master); zero out slave columns
        for(const auto& pr : coupled_joints){ int master=pr.first, slave=pr.second; J.col(master) += J.col(slave); J.col(slave).setZero(); }
        // Fix specified joints by zeroing their Jacobian columns
        for(int id : fixed_joints) J.col(id).setZero();
        pinocchio::Data::Matrix6 Jlog; pinocchio::Jlog6(iMd.inverse(), Jlog); J = -Jlog * J;
        pinocchio::Data::Matrix6 JJt; JJt.noalias() = J * J.transpose(); JJt.diagonal().array() += damp;
        v.noalias() = -J.transpose() * JJt.ldlt().solve(err);
        // Enforce velocity coupling and fixed joints
        for(const auto& pr : coupled_joints){ int master=pr.first, slave=pr.second; v[slave] = v[master]; }
        for(int id : fixed_joints) v[id] = 0.0;
        q_ik = pinocchio::integrate(model, q_ik, v * DT);
        // Clamp within joint limits
        for(int k=0;k<q_ik.size();++k){ if(q_ik[k] < minq[k]) q_ik[k]=minq[k]; else if(q_ik[k] > maxq[k]) q_ik[k]=maxq[k]; }
        // Apply polynomial coupling to slave joints of this finger and clamp again
        for(const auto& pr : coupled_joints){ int master=pr.first, slave=pr.second; if(master/5==finger_idx){ q_ik[slave] = deg_to_rad( evaluatePolynomial(poly_coeff_[finger_idx], 5, rad_to_deg(q_ik[master]) ) ); } }
        for(int k=0;k<q_ik.size();++k){ if(q_ik[k] < minq[k]) q_ik[k]=minq[k]; else if(q_ik[k] > maxq[k]) q_ik[k]=maxq[k]; }
      }
    };

    // Per-finger IK
    uint8_t finger_done = 0; auto start = std::chrono::high_resolution_clock::now();
    for(int finger_idx = 0; finger_idx < 5; ++finger_idx){
      int target_joint_id = model.getJointId(ftip[finger_idx]);
      bool success=false; solve_finger_ik(finger_idx, target_poses[finger_idx], target_joint_id, q_ik, &success);
      if(!success){ ROS_WARN("[rh16_ctrl_ros1] IK finger %d failed to converge; skipping this finger", finger_idx); continue; }
      finger_done |= (1<<finger_idx);
      // poly coupling: copy from ROS2 algorithm
      for(const auto& pr : coupled_joints){ int master = pr.first; int slave = pr.second; if(master/5==finger_idx){ q_ik[slave] = deg_to_rad( evaluatePolynomial(poly_coeff_[finger_idx], 5, rad_to_deg(q_ik[master]) ) ); } }
    }

    // Pack first 4 joints of each finger into 20-length array safely (avoid overflow when nq != 25)
    for(int finger_idx=0; finger_idx<5; ++finger_idx){
      int base = finger_idx*5;
      // Guard against models where nq < base+4 (shouldn't happen, but be safe)
      if (base+3 >= q_ik.size()) break;
      response.j_ang[finger_idx*4 + 0] = q_ik[base + 0];
      response.j_ang[finger_idx*4 + 1] = q_ik[base + 1];
      response.j_ang[finger_idx*4 + 2] = q_ik[base + 2];
      response.j_ang[finger_idx*4 + 3] = q_ik[base + 3];
    }
  }

private:
  ros::NodeHandle nh_;
  std::string pub_name_, sub_name_, control_type_;
  ros::Publisher pub_; ros::Subscriber sub_;
  ros::ServiceServer srv_fk_, srv_ik_;
  ros::Timer timer_;

  pinocchio::Model model_fk_, model_ik_, model_, model_l_, model_r_;
  pinocchio::Data data_fk_, data_ik_, data_, data_l_, data_r_;
  Eigen::VectorXd q_fk_, q_ik_, q_iik_, q_;
  std::string urdf_dir_, urdf_filename_l_, urdf_filename_r_;
  std::string fingertip_l_[5], fingertip_r_[5];
  std::string fingertip_[5];
  std::string fingertip_fk_[5];
  std::string fingertip_ik_[5];
  double poly_coeff_[5][6];

  // Configurable biases/lock position
  int lock_pos_16_ = 2048;              // default same as ROS2
  double thumb_abd_bias_rad_ = 0.0;     // add small +/− bias (radians)
  double index_abd_bias_rad_ = 0.0;
  int force_lr_ = -1;                    // -1 follow message; 0 left; 1 right

  rh16_msg::Rh16Msg rh16msg_;
  rh16_cmd::Rh16Cmd rh16cmd_;
};

}}

// Threading and main similar to ROS2
static void BusReadAnduwTickTask(){
  ROS_INFO("[rh16_ctrl_ros1] CAN RX thread started");
  while (thread_go){
    auto now = std::chrono::system_clock::now();
    auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
    uwTick = static_cast<unsigned int>(now_ms) % 1000;
    struct can_frame frame; 

    if((sock>0) && receive_can_message(sock, &frame))
    {
      CanMsg_t received_msg; memset(&received_msg,0,sizeof(CanMsg_t));
      received_msg.ulId = frame.can_id; received_msg.ucLen = frame.can_dlc; memcpy(received_msg.pucDat, frame.data, frame.can_dlc);
      ROS_DEBUG("[rh16_ctrl_ros1] CAN RX id=0x%X len=%d", frame.can_id, frame.can_dlc);
      RyCanServoLibRcvMsg(&stuServoCan, received_msg);
    }

    std::this_thread::sleep_for(std::chrono::microseconds(100));
  }
  ROS_INFO("[rh16_ctrl_ros1] CAN RX thread stopped");
}

int main(int argc, char** argv)
{

  uint8_t ret=0; uint8_t i=0; const char* can_dev = "can0";
  if (argc>1 && strncmp(argv[1], "can", 3)==0) can_dev = argv[1];

  if(!open_can_socket(&sock, &addr, &ifr, can_dev)) { ROS_ERROR("[rh16_ctrl_ros1] open can socket failed for %s", can_dev); sock = 0; } else { ROS_INFO("[rh16_ctrl_ros1] CAN socket opened on %s", can_dev); }

  memset(&stuServoCan,0,sizeof(RyCanServoBus_t));
  stuServoCan.usHookNum = 5;
  stuServoCan.pstuHook = (MsgHook_t*)malloc(stuServoCan.usHookNum * sizeof(MsgHook_t)); memset(stuServoCan.pstuHook,0,stuServoCan.usHookNum * sizeof(MsgHook_t));
  stuServoCan.usListenNum = 31+1;
  stuServoCan.pstuListen = (MsgListen_t*)malloc(stuServoCan.usListenNum * sizeof(MsgListen_t)); memset(stuServoCan.pstuListen,0,stuServoCan.usListenNum * sizeof(MsgListen_t));

  ret = RyCanServoBusInit(&stuServoCan, BusWrite, (volatile u16_t*)&uwTick, 1000);
  if (ret == 0)
  {
    ROS_INFO("[rh16_ctrl_ros1] RyCanServoBusInit OK");
    for(i=0;i<16;i++){ stuListenMsg[i].ulId = SERVO_BACK_ID(i+1); stuListenMsg[i].pucDat[0]=0xAA; AddListen(&stuServoCan,stuListenMsg + i, CallBck0);} 
    for(i=0;i<16;i++){ stuListenMsg[16+i].ulId = SERVO_BACK_ID(i+1); stuListenMsg[16+i].pucDat[0]=0xA0; AddListen(&stuServoCan,stuListenMsg + i + 16, CallBck0);} 
  }
  else 
  { 
      ROS_ERROR("[rh16_ctrl_ros1] RyCanServoBusInit err %d", ret);
      return -1; 
  }

  sutServoDataW[0].pucDat[0]=0xaa; sutServoDataW[0].stuCmd.usTp=4095; sutServoDataW[0].stuCmd.usTv=1000; sutServoDataW[0].stuCmd.usTc=80; 
  for(i=1;i<16;i++){ sutServoDataW[i] = sutServoDataW[0]; }

  ros::init(argc, argv, "rh16");
  ros::NodeHandle nh("~");

  thread_go = 1; pthread_create(&thread_id, NULL, [](void*)->void*{ BusReadAnduwTickTask(); return NULL; }, NULL); pthread_detach(thread_id);

  RyParam_ClearFault(&stuServoCan, 0, 1);
  ROS_INFO("[rh16_ctrl_ros1] Cleared faults");

  ruiyan::rh16::Rh16CtrlRos1 node(nh);
  ros::AsyncSpinner spinner(2); spinner.start();
  ROS_INFO("[rh16_ctrl_ros1] Node started, spinning...");
  ros::waitForShutdown();

  thread_go = 0; if(sock>0) close_can_socket(sock);
  ROS_INFO("[rh16_ctrl_ros1] Shutdown complete");
  return 0;
}