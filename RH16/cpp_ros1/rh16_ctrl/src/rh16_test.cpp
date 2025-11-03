#include <ros/ros.h>
#include "rh16_cmd/Rh16Cmd.h"
#include <cmath>

class Rh16TestRos1 {
public:
  Rh16TestRos1(ros::NodeHandle& nh): nh_(nh) 
  {
    // Publish to controller's absolute topic to avoid private-namespace mismatch
    pub_ = nh_.advertise<rh16_cmd::Rh16Cmd>("/rh16/ryhand_cmd", 1);
    timer_ = nh_.createTimer(ros::Duration(0.005), &Rh16TestRos1::tick, this);
    // allow runtime params to switch modes and LR
    nh_.param<int>("mode", param_mode_, 2);
    nh_.param<int>("lr", param_lr_, 0);
    cmd_.mode = static_cast<uint8_t>(param_mode_);
    cmd_.lr = static_cast<uint8_t>(param_lr_);
    for(int i=0;i<16;i++)
    { 
      cmd_.m_pos[i]=4095; cmd_.m_spd[i]=1000; cmd_.m_curlimit[i]=80; 
    }
  }

  void tick(const ros::TimerEvent&) {
    static int tick = 0; const int tspan_ms = 5;
    // fetch dynamic params each tick so user can 'rosparam set' at runtime
    nh_.getParam("mode", param_mode_); 
    cmd_.mode = static_cast<uint8_t>(param_mode_);
    nh_.getParam("lr", param_lr_);     
    cmd_.lr   = static_cast<uint8_t>(param_lr_);

    double fs = std::sin(2 * M_PI * tick / 4000.0);
    double fc = std::cos(2 * M_PI * tick / 4000.0);

    if (cmd_.mode == 0)
    {
      // raw mode: directly set motor target position and speed
      for(int i=0;i<16;i++)
      {
        double p1 = 1500 + 800*fs + 1000;
        double p2 = std::fabs(1000*fc) + 500;
        cmd_.m_pos[i]=p1; 
        cmd_.m_spd[i]=p2;
      }
    } 
    else if (cmd_.mode == 1)
    {
      // joint angle mode: fill j_ang in radians
      for(int i=0; i<20; i+=4)
      {
        double p1 = deg_to_rad(0  + 10*fs);
        double p2 = deg_to_rad(20 + 20*fs);
        double p3 = deg_to_rad(30 + 30*fs);
        double p4 = deg_to_rad(30 + 30*fs);
        cmd_.j_ang[i+0]=p1; cmd_.j_ang[i+1]=p2; cmd_.j_ang[i+2]=p3; cmd_.j_ang[i+3]=p4;
      }
    } 
    else if (cmd_.mode == 2)
    {
      // end pose mode: base frame and per-finger target poses (x,y,z, roll,pitch,yaw)
      cmd_.x_base = 0.0; cmd_.y_base = 0.0; cmd_.z_base = 0.0;
      cmd_.roll_base = 0.0; cmd_.pitch_base = 0.0; cmd_.yaw_base = 0.0;
      const double amp = 0.03;  // 3 cm oscillation
      const double z0  = 0.18;  // nominal height
      for(int i=0;i<5;i++)
      {
        cmd_.x[i] = 0.10 + amp * fs;         // forward/back
        cmd_.y[i] = (i-2) * 0.02;            // spread fingers across Y
        cmd_.z[i] = z0  + amp * fc;          // up/down
        cmd_.roll[i]  = 0.0;
        cmd_.pitch[i] = 0.0;
        cmd_.yaw[i]   = 0.0;
      }
      // keep reasonable speeds/limits
      for(int i=0;i<16;i++)
      { 
        cmd_.m_spd[i]=1000; cmd_.m_curlimit[i]=80; 
      }
    }

    pub_.publish(cmd_);
    tick = (tick + tspan_ms) % 100000;
  }

  static inline float deg_to_rad(float d)
  { 
    return d * M_PI / 180.0f; 
  }

private:
  ros::NodeHandle nh_;
  ros::Publisher pub_;
  ros::Timer timer_;
  rh16_cmd::Rh16Cmd cmd_;
  int param_mode_{0};
  int param_lr_{0};
};

int main(int argc, char** argv){
  ros::init(argc, argv, "rh16_test");
  ros::NodeHandle nh("~");
  Rh16TestRos1 node(nh);
  ros::spin();
  return 0;
}