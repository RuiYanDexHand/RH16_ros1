#include <ros/ros.h>
#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <Eigen/Dense>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Pose.h>
#include <unistd.h>

class PinocchioRh16Ros1 {
public:
  PinocchioRh16Ros1(ros::NodeHandle& nh): nh_(nh){
    std::string pkg_path; nh_.param<std::string>("urdf_pkg_path", pkg_path, std::string(""));
    if (pkg_path.empty()) { char cwd[4096]; getcwd(cwd, sizeof(cwd)); pkg_path = std::string(cwd) + "/../../../cpp_ros1/rh16_ctrl"; }
    std::string urdf_path = pkg_path + "/urdf/ruihand15z.urdf";

    pinocchio::urdf::buildModel(urdf_path, model_);
    data_ = pinocchio::Data(model_);

    q_.resize(model_.nq); q_.setZero();

    pub_ = nh_.advertise<geometry_msgs::PoseArray>("fk_result", 10);
    sub_ = nh_.subscribe("ik_target", 10, &PinocchioRh16Ros1::ikCallback, this);
    timer_ = nh_.createTimer(ros::Duration(0.05), &PinocchioRh16Ros1::fkCallback, this);
  }

private:
  void fkCallback(const ros::TimerEvent&){
    static double t=0.0; t += 0.05; q_(2) = 35*M_PI/180.0 + (35.0*M_PI/180.0)*std::sin(t);
    forwardKinematics(model_, data_, q_);

    pinocchio::SE3 e1 = data_.oMi[ model_.getJointId("fz16") ];
    pinocchio::SE3 e2 = data_.oMi[ model_.getJointId("fz25") ];
    pinocchio::SE3 e3 = data_.oMi[ model_.getJointId("fz35") ];
    pinocchio::SE3 e4 = data_.oMi[ model_.getJointId("fz45") ];
    pinocchio::SE3 e5 = data_.oMi[ model_.getJointId("fz55") ];

    double x=0.1,y=0.1,z=0.1, roll=0, pitch=0, yaw=0;
    Eigen::Vector3d translation(x,y,z);
    Eigen::Matrix3d R = (Eigen::AngleAxisd(roll,Eigen::Vector3d::UnitX())
                       * Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY())
                       * Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ())).toRotationMatrix();
    pinocchio::SE3 base_to_world(R, translation);

    std::vector<pinocchio::SE3> ends = { base_to_world*e1, base_to_world*e2, base_to_world*e3, base_to_world*e4, base_to_world*e5 };
    geometry_msgs::PoseArray arr; arr.header.stamp = ros::Time::now(); arr.header.frame_id = "world";
    for (auto& ee : ends){
      geometry_msgs::Pose p; p.position.x = ee.translation().x(); p.position.y = ee.translation().y(); p.position.z = ee.translation().z();
      Eigen::Quaterniond q(ee.rotation()); p.orientation.w=q.w(); p.orientation.x=q.x(); p.orientation.y=q.y(); p.orientation.z=q.z();
      arr.poses.push_back(p);
    }
    pub_.publish(arr);
  }

  void ikCallback(const geometry_msgs::Pose::ConstPtr& msg){ (void)msg; }

  ros::NodeHandle nh_;
  ros::Publisher pub_;
  ros::Subscriber sub_;
  ros::Timer timer_;
  pinocchio::Model model_; pinocchio::Data data_; Eigen::VectorXd q_;
};

int main(int argc, char** argv){ ros::init(argc, argv, "rh16_kinematics"); ros::NodeHandle nh; PinocchioRh16Ros1 n(nh); ros::spin(); return 0; }