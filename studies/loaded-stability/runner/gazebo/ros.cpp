#include "ros.hpp"

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <stdexcept>
using Packet=std_msgs::msg::Float64MultiArray;
struct Bridge::Impl {
  rclcpp::Node::SharedPtr robot, control;
  rclcpp::executors::SingleThreadedExecutor exec;
  rclcpp::Publisher<Packet>::SharedPtr sensing, output;
  rclcpp::Subscription<Packet>::SharedPtr sensor_in, command_in;
  Controls controls;
  std::vector<double> received;
  void clear(){controls.reset();received.clear();}
  explicit Impl(const std::string &ns){
    rclcpp::NodeOptions opt;
    opt.use_intra_process_comms(true);
    robot=std::make_shared<rclcpp::Node>("simulated_robot",ns,opt);
    control=std::make_shared<rclcpp::Node>("uno_feedback",ns,opt);
    sensing=robot->create_publisher<Packet>("measurements",1);
    output=control->create_publisher<Packet>("motor",1);
    sensor_in=control->create_subscription<Packet>("measurements",1,[this](Packet::UniquePtr msg) {
        const auto& m=msg->data;
        const size_t count=(m.size()-1)/NIN;
        
        auto out=std::make_unique<Packet>();out->data.reserve(1+count*NOUT);out->data.push_back(m[0]);
        for(size_t j=0;j<count;++j){
            controls.apply(j,m.data()+NIN*j+1,out->data);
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
    if(p->received.size()!=1+NOUT*((data.size()-1)/NIN)||p->received.at(0)!=data.at(0))
        throw std::runtime_error("Missing or stale ROS 2 control packet, sent "+std::to_string(data.at(0))+" inputs "+std::to_string(data.size())+" received "+std::to_string(p->received.size()));
    return std::move(p->received);
}
