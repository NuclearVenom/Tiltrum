#include "ros.hpp"
#include "TwoWheelRecovery.h"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <stdexcept>
using Packet=std_msgs::msg::Float64MultiArray;
struct Bridge::Impl {
  rclcpp::Node::SharedPtr robot, control;
  rclcpp::executors::SingleThreadedExecutor exec;
  rclcpp::Publisher<Packet>::SharedPtr sensing, output;
  rclcpp::Subscription<Packet>::SharedPtr sensor_in, command_in;
  std::vector<TwoWheelRecovery> active;
  std::vector<TwoWheelMonitor> passive;
  std::vector<double> received;
  void clear(){active.clear();passive.clear();received.clear();}
  template<typename T> void apply(T& controller,const double *s,std::vector<double>& a) {
      a.push_back(controller.update(s[0],s[1],s[2],s[3]));
      a.push_back(controller.margin());
      a.push_back(controller.warning());
      a.push_back(controller.intervention());
  }
  explicit Impl(const std::string &ns){
    rclcpp::NodeOptions opt;
    opt.use_intra_process_comms(true);
    robot=std::make_shared<rclcpp::Node>("simulated_robot",ns,opt);
    control=std::make_shared<rclcpp::Node>("uno_feedback",ns,opt);
    sensing=robot->create_publisher<Packet>("measurements",1);
    output=control->create_publisher<Packet>("motor",1);
    sensor_in=control->create_subscription<Packet>("measurements",1,[this](Packet::UniquePtr msg) {
        const auto& m=msg->data;
        const size_t count=(m.size()-1)/5;
        active.resize(count);passive.resize(count);
        auto out=std::make_unique<Packet>();out->data.reserve(1+count*4);out->data.push_back(m[0]);
        for(size_t j=0;j<count;++j){
            const double *s=m.data()+5*j+1;
            if(s[4]>0)apply(active[j],s,out->data);
            else apply(passive[j],s,out->data);
        }
        output->publish(std::move(out));
    });
    command_in=robot->create_subscription<Packet>("motor",1,[this](Packet::UniquePtr msg) {
        received=std::move(msg->data);
    });
    exec.add_node(robot);exec.add_node(control);exec.spin_some();
  }
};
Bridge::Bridge(const std::string& name){
    rclcpp::init(0,nullptr);
    p=std::make_unique<Impl>(name);
}
Bridge::~Bridge(){p.reset();rclcpp::shutdown();}
void Bridge::reset(){p->clear();}
std::vector<double> Bridge::step(const std::vector<double>& data){
    auto m=std::make_unique<Packet>();m->data=data;p->received.clear();
    p->sensing->publish(std::move(m));
    for(int i=0;i<200 && p->received.empty();++i)p->exec.spin_once(std::chrono::milliseconds(2));
    if(p->received.size()!=1+4*((data.size()-1)/5)||p->received.at(0)!=data.at(0))
        throw std::runtime_error("Missing or stale ROS 2 control packet, sent "+std::to_string(data.at(0))+" inputs "+std::to_string(data.size())+" received "+std::to_string(p->received.size())+" nodes "+std::to_string(p->active.size()));
    return std::move(p->received);
}
