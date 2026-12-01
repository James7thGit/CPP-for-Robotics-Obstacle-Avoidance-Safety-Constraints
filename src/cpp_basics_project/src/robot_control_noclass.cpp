// includes
// ros2 rclcpp includes
#include "rclcpp/executors.hpp"                         // executors
#include "rclcpp/executors/multi_threaded_executor.hpp" // multithreaded executor
#include "rclcpp/node.hpp"                              // base node
// header includes
#include "cpp_basics_project/robot_interface_class.hpp" // robot interface class
// standard cpp includes
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>


// instantiate robot interface program as a global variable
std::shared_ptr<RobotInterface> robot_interface;

//~//~// start your function definitions after this line //~//~//
using namespace std;

void sample_move(double linear, double angular) {
  // sample function to move the robot
  // this function can be deleted later!
  // access global variable robot_interface
  robot_interface->linear_velocity = linear;
  robot_interface->angular_velocity = angular;
  //ROS_INFO_STREAM("linear V: " << linear << "angular v: " << angular << endl);
  /*RCLCPP_INFO_STREAM(
        robot_interface->get_logger(),
        "linear: " << linear << endl);*/

}

void Motion_seq(double linear, double angular){
    robot_interface->linear_velocity = linear;  // robot_interface = make_shared<RobotInterface(); a pointer-like object
    robot_interface->angular_velocity = angular; // to access it (because robot_interface is a pointer), use ->

}

void print_dashboard() {
    // Move cursor up ## lines (must adjust if you add/remove lines)
    cout << "\033[16A";

    // Clear + print each line
    cout << "\033[2K" << "===== ROBOT STATUS =====" << "\n";

    cout << "\033[2K" << "Linear Velocity:      " 
              << robot_interface->linear_velocity << "\n";

    cout << "\033[2K" << "Angular Velocity:     " 
              << robot_interface->angular_velocity << "\n";

    cout << "\033[2K" << "Scan Angle Min:       " 
              << robot_interface->scan_angle_min << "\n";

    cout << "\033[2K" << "Scan Angle Max:       " 
              << robot_interface->scan_angle_max << "\n";

    cout << "\033[2K" << "Angle Increment:      " 
              << robot_interface->scan_angle_increment << "\n";

    cout << "\033[2K" << "Range Min:            " 
              << robot_interface->scan_range_min << "\n";

    cout << "\033[2K" << "Range Max:            " 
              << robot_interface->scan_range_max << "\n";

    // Print scan ranges (first 4 beams)
    const auto& ranges = robot_interface->scan_ranges;

    cout << "\033[2K" << "Scan size:            " << ranges.size() << "\n";
    auto scan_segments = ranges.size() / 4; 
    if (ranges.size() >= scan_segments*4) {
        cout << "\033[2K" << "Range[0] (Front):     " << ranges[scan_segments*2] << "\n";
        cout << "\033[2K" << "Range[1] (Right):     " << ranges[scan_segments] << "\n";
        cout << "\033[2K" << "Range[2] (Back):      " << ranges[0] << "\n";
        cout << "\033[2K" << "Range[3] (Left):      " << ranges[scan_segments*3] << "\n";
    } else {
        cout << "\033[2K" << "Scan ranges not ready\n";
        cout << "\033[2K" << "\n";
        cout << "\033[2K" << "\n";
        cout << "\033[2K" << "\n";
    }

    cout << "\033[2K"
        << "Position:             (x: " << robot_interface->odom_position_x
        << ", y: " << robot_interface->odom_position_y
        << ", z: " << robot_interface->odom_position_z
        << ")" << "\n";

    
    cout << "\033[2K"
        << "Orientation:          (p: " << robot_interface->odom_orientation_p
        << ", r: " << robot_interface->odom_orientation_r
        << ", y: " << robot_interface->odom_orientation_y
        << ")" << "\n";


    cout << "\033[2K" << "========================" << "\n";

    cout.flush();
}



//~//~// finish your function definitions before this line //~//~//

void sleep_ms(int milliseconds) {
  // function to sleep the main thread for specified milliseconds
  std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds));
}

void spin_node(rclcpp::executors::MultiThreadedExecutor *executor) {
  // make the robot interface program to run in a separate thread
  // NOTE: THE ROBOT WILL NOT WORK IF THIS FUNCTION IS REMOVED !!!
  executor->spin();
}

int main(int argc, char **argv) {

  // initialize ros2 with cpp
  rclcpp::init(argc, argv);
  // instantiate robot interface program module as a global variable
  // std::shared_ptr<RobotInterface>
  robot_interface = std::make_shared<RobotInterface>();      // THIS IS  where the object is created
  // start robot interface program execution
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(robot_interface);
  // run robot interface program in a separate thread
  std::thread executor_thread(spin_node, &executor);
  // wait for a few seconds for program to initialize
  std::cout << "Getting Ready in 5 Seconds... \n";
  sleep_ms(5000);
  std::cout << "READY !!! \n";

  // set global default decimal precision to 3
  std::cout << std::fixed << std::setprecision(3);

  try {
    //~//~// start your program after this line //~//~//
    //sample_move(-0.5, 0);
    

    //~//~// write code here to run only once //~//~//
    sleep_ms(500);
    //scan_info();
    sample_move(0.0, -0.5);
    sleep_ms(1000);
    sample_move(0.000, 0.000);
    sleep_ms(1000);
    

    //~//~// write code here to run continuously //~//~//
    while (true) {
      
      sample_move(0.300, 0.000);
      sleep_ms(1000);
      print_dashboard();
      sleep_ms(100);
      sample_move(-0.100, 0.000);
      sleep_ms(1000);
      print_dashboard();
      sleep_ms(100);
      cout << "Turning at -0.5..." << endl;
      sample_move(0.000, -0.5);
      sleep_ms(1000);
      print_dashboard();
      sleep_ms(100);
    }


    //~//~// finish your program before this line //~//~//
  } catch (...) {
    // stop the robot
    robot_interface->linear_velocity = 0.000;
    robot_interface->angular_velocity = 0.000;
    sleep_ms(500);
    // clean up before shutdown
    executor.cancel();
    executor.remove_node(robot_interface);
  }

  // shutdown ros2
  rclcpp::shutdown();

  return 0;
}

// End of Code
