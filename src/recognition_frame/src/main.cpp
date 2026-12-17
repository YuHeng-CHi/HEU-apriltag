
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include"recognition_node.hpp"

int main(int argc , const char** argv){
    rclcpp::init(argc,argv);
    auto node = std::make_shared<RecognitionFrameNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),3);
    executor.add_node(node);
    executor.spin();
}