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
#include <math.h>
#include <memory>
#include <string>
#include <thread>
#include <vector>

using namespace std;

//~//~// start your class after this line //~//~//

class RobotControl {
public:
  // class constructor
  RobotControl(std::shared_ptr<RobotInterface> robot_interface)
  : robot_interface(robot_interface){
    // write your initialization codes here if any
  }

  // class destructor
  ~RobotControl() {
    // write your termination codes here if any
  }


  //~//~// add public functions & variables after this line //~//~//

  // === Part 2 ===


    void print_dashboard() {
        cout << "\033[26A";

    // Clear + print each line while shifting the cursor up by ##A lines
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
        // 660 element
        auto scan_segments = ranges.size() /4;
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

        // Derived from robot_interface_class line #87, a timer is created ticking every 100 ms, so dt = 0.1
        double dt = 0.1;

        // Deriving acceleration (a) from velocity (v) based on dx^2/dt^2
        double v = robot_interface->linear_velocity;
        double a = (v - previous_v) / dt;
        previous_v = v;

        cout << "\033[2k" << "Obstacle type: " << obstacle_type << "\n";
        cout << "\033[2k" << "Orientation tendency: " << orientation_bias << "\n";
        cout << "\033[2k" << "Current velocity: " << v << "\n";
        cout << "\033[2k" << "Current acceleration: " << a << "\n";
        cout << "\033[2k" << "Total distance convered: " << total_distance << "\n";

        cout << "\033[2K" << "========================" << "\n";

        cout.flush();
    }

    // === Part 3 ===

    // Segmentation and Obstacle Prediciton

    // A function that creates a frontal LiDAR segment (90°) from any range.size()
    // This returns min_val, filtered_R, filtered_L 
    //(min scan value of the filtered 90° cone range >frontal left and right ranges<)

    tuple<double, vector<double>, vector<double>> segment_min() {    
    
        // === To avoid "Segmentation Fault" error where a vector is possibly empty: ===
        if (robot_interface->scan_ranges.empty() || robot_interface->scan_ranges.size() < 10) {
            cout << "Scan not ready, skipping cycle\n";
            return {0.0, {}, {}};
        }
        // === ===

        // read all ranges (reference from address, no copy)
        const auto& raw_ranges = robot_interface->scan_ranges;

        // Make a modifiable copy of the ranges
        vector<double> ranges = raw_ranges;

        // Find the index of angle 0° (front) by applying [front_index = - angle_min / angle increment]
        int front_index = (-robot_interface->scan_angle_min) / robot_interface->scan_angle_increment;

        // Based on trials, the index [0] is emits from the back of the robot,
        // Thus, rotate so that (ranges[0]) maps as front, where front_index represents 'how many indicies should we move until reaching [0]?'
        rotate(ranges.begin(), ranges.begin() + front_index, ranges.end());

        int segment_size = ranges.size() /8;           // Division by 8 gives equal 8 sections of a circle @ 45°

        if (segment_size == 0) {
            cout << "Scan is empty. \n";
            return {0.0, {}, {}};
        }

        // if (ranges.size() >= segment_size*8)  >>> No need to use this function because a vector is sent as a whole.

        // Extracting the right 45° segment
        vector<double> filtered_R; 

        for (int i=0; i < segment_size; ++i) {
            if (!isinf(ranges[i])) {
                filtered_R.push_back(ranges[i]);
            }
        }

        // Extracting the left 45° segment
        vector<double> filtered_L;

        int start = segment_size *7;            // Declaring the start of the left segment
        int end = start + segment_size;         // declaring the end of the left segment

        for (int i = start; i < end; ++i) {  // This gives 8/7 of the circle

            if(!isinf(ranges[i])){
                filtered_L.push_back(ranges[i]);
            }
        }

        // Merge both sides into full-front 90° cone
        vector<double> full_front_segment = filtered_R;
        full_front_segment.insert(full_front_segment.end(), filtered_L.begin(), filtered_L.end());

        if (full_front_segment.empty()) {
            cout << " All values are infinite... \n";
            return {0.0, {}, {}};

        }

        // = Finding the minimum range =
        double min_val = full_front_segment[0];
        for (int i = 1; i < full_front_segment.size() ; ++i) {
            if (full_front_segment[i] < min_val) {
                min_val = full_front_segment[i];
            }
        }
        
        // = Threshold check and scaling =
        if (min_val > 0.3){
            //cout << "No obstacle detected... \n";
            obstacle_type = "No obstacles ...";
            return {0.0, {}, {}};        }
        else if (min_val <= 0.3 ) {
            vector<double> scaled_front_segment; // declared to store values in meters
            double scaled_element;               // declared for element - by - element scale
            vector<double> filtered_front_scan;  // declared to store vector of > 1
            //bool found = false;                  // decale a boolean to return a zero if a vector do not meet a criteria 

        // = scaling =

            for (int j = 0; j < full_front_segment.size(); ++j ){
                scaled_element = full_front_segment[j] *100;
                scaled_front_segment.push_back(scaled_element);
            }
            // copy all values to this
            filtered_front_scan = scaled_front_segment;


            // = counting the criteria's occurance =

            // initiate an all-zero vector of felixble size to be updated with corrospoding counts
            vector<int> occourance_count(filtered_front_scan.size(), 0);
            
            for (int m = 0; m < filtered_front_scan.size(); ++m) {
                for ( int n = 0; n < filtered_front_scan.size() ; ++n) {
                    if (filtered_front_scan[m] == filtered_front_scan[n]){
                        occourance_count[m]++;
                    }
                }
            }

            // = Mapping occourance counts to LiDAR indcies =
            map<double, int> freq;

            for (int p = 0; p < occourance_count.size(); ++p ) {
                freq [filtered_front_scan[p]] = occourance_count[p];
                
            }

            // = Then evaluating the mapped values to distiguish obstacle vs wall =
            for (auto& entry : freq) {
                int value = entry.second;     // container = key -> value
                if ( value > 1){
                    //cout << "Obstacles detected" <<endl;
                    obstacle_type = "Obstacle <.> detected ";
                }
                else if (value <= 1) {
                    //cout << "Wall detected" << endl;
                    obstacle_type = "Wall [_] detected ";
                }         
            }
        }
        return {min_val, filtered_R, filtered_L}; // Return tuples for later use
    }


    // A function to return a continouse directional tracking (string)
    
    string direction_tracking() {
        // Get current orientation (odometry)
        // use yaw values from 0 to 3.14159 CCW (left), -3.14159 CW (right)
        // Divide it in 16 segments
        // -N-, NNW, N-W, etc, pring direction  [Hint : consider a list of strings and a vector, then loop into a container]
        // print current direction

        // Note: const double& odom_p = [ ] can be used to read-only from reference with no modification
        // However, trade off is that the speed of copying is much faster than reading reference
        // copying -> single step in CPU , referencing-> multi steps (storing address, dereferencing, load from memory)
        double odom_p = robot_interface -> odom_orientation_p;
        double odom_r = robot_interface -> odom_orientation_r;
        double odom_y = robot_interface -> odom_orientation_y;

        if ((odom_y * -1) < 0) {
            //cout << "CCW (left) " << endl;
            orientation_bias = "CCW (left) ";

        }
        else if ((odom_y * -1) > 0) {
            //cout << "CW (right) " << endl;
            orientation_bias = "CC (right) ";

        }
        else {
            //cout << "Straight (center) " << endl;
            orientation_bias = "Center ";
        }

        // (static constant) means this lookup table can not be altered and it will only load once.
        double Pi= 3.14159265358979323846;
        static const vector<string> y_ref = {"-S- (↓)", "SSW (↙)", "S-W (↙)", "WSW (↙)", "-W- (←)",
                             "WNW (↖)", "N-W (↖)", "NNW (↖)", "-N- (↑)", "NNE (↗)",
                         "N-E (↗)", "ENE (↗)", "-E- (→)", "ESE (↘)", "S-E (↘)", "SSE (↘)"};



        // floating-point remainder of divion: fmod(x, y) where x warps around the modulus y. [where does it land in one circle?]    
        double a = fmod(odom_y + 2*Pi, 2*Pi);
        double slice_size = 2*Pi/16;
        int slice_index = a / slice_size;

        // the mod is to make sure the index falls within 16 places
        string dir_index = y_ref[slice_index % 16];

        cout << "Direction: " << dir_index << endl;

        return dir_index;
    }


        // A helper fucntion to find minimum value of a vector

    double minimum_reading (vector<double>& v) {
        double min_val = v[0];
        for (int i = 1; i < v.size() ; ++i) {
            if (v[i] < min_val) {
                min_val = v[i];
            }
        }
        return min_val;
    }

    
        // A function for obstacle avoidance (Short version)

    void naive_obstacle_avoidance_3() {
        const auto& raw_ranges = robot_interface->scan_ranges; // read all ranges (reference from address, no copy)
        vector<double> ranges = raw_ranges;


        // === To prevent "Segmentation Fault" by removing possible d/by zero ===
        if (robot_interface->scan_angle_increment == 0) {
            cout << "Invalid scan increment\n";
            return;
        }
        // === ===

        int front_index = (-robot_interface->scan_angle_min) / robot_interface->scan_angle_increment;
        rotate(ranges.begin(), ranges.begin() + front_index, ranges.end());

        int segment_size_2 = ranges.size() /8;
        int half_segment = segment_size_2 /2;

        auto extract_segment = [&](int center_index) {
            vector<double> out;
            for (int k = -half_segment; k < half_segment; k++) {
                int idx = (center_index + k + ranges.size()) % ranges.size();
                if (!isinf(ranges[idx])) out.push_back(ranges[idx]);
            }
            return out;
        };

        // Segment centers (after rotation)
        int FW_center = 0;
        int FL_center = segment_size_2;
        int LL_center = 2 * segment_size_2;
        int FR_center = -segment_size_2;
        int RR_center = -2 * segment_size_2;

        // Extract segments
        vector<double> filtered_FW = extract_segment(FW_center);
        vector<double> filtered_FL = extract_segment(FL_center);
        vector<double> filtered_LL = extract_segment(LL_center);
        vector<double> filtered_FR = extract_segment(FR_center);
        vector<double> filtered_RR = extract_segment(RR_center);
        
        double min_FW = minimum_reading(filtered_FW);
        double min_FL = minimum_reading(filtered_FL);
        double min_LL = minimum_reading(filtered_LL);
        double min_FR = minimum_reading(filtered_FR);
        double min_RR = minimum_reading(filtered_RR);

        double current_position_x = robot_interface->odom_position_x;
        double current_position_y = robot_interface->odom_position_y;
        //double total_distance;  Moved to private
        

        // void sleep_ms(int milliseconds);   // declaring sleep fucntion that is in the free fucntion space

        static int stuck_count = 0;
        const int stuck_th = 12;

        // 1. All clear → move forward
        if (min_FL > 0.3 && min_FW > 0.3 && min_FR > 0.3) {
            sample_move(0.5, 0.0);
            stuck_count = 0;
            //sleep_ms(2000);
        }
        // 2. Front-left blocked → turn right
        else if (min_FL < 0.3) {
            sample_move(0.0, -0.6);
            stuck_count++;
            //sleep_ms(2000);
        }
        // 3. Front-right blocked → turn left
        else if (min_FR < 0.3) {
            sample_move(0.0, 0.6);
            stuck_count++;
            //sleep_ms(2000);
        }
        // 4. Front blocked (or all three blocked) → choose wider side
        else if (min_FW < 0.3) {
            if (min_RR >= min_LL) {
                sample_move(0.0, -0.6);
                stuck_count++;
                //sleep_ms(2000);
            } else if (min_RR < min_LL) {
                sample_move(0.0, 0.6);
                stuck_count++;
                //sleep_ms(2000);
            }
        }
        
        if (stuck_count >= stuck_th) {
            sample_move(-0.5, 0.0);
            sample_move(0.0, -0.6);
            sample_move(0.5, 0.0);
            stuck_count = 0;
        }
        


        double dx = current_position_x - previous_position_x;
        double dy = current_position_y - previous_position_y;

        double step_distance = sqrt(dx*dx + dy*dy);
        total_distance += step_distance;

        previous_position_x = current_position_x;
        previous_position_y = current_position_y;

        //cout << "Distance traveled: " << total_distance <<endl;

        
    }

        // A function for obstacle avoidance (Long version)
        
    void naive_obstacle_avoidance_2() {

        const auto& raw_ranges = robot_interface->scan_ranges; // read all ranges (reference from address, no copy)
        vector<double> ranges = raw_ranges;

        // === To prevent "Segmentation Fault" by removing possible d/by zero ===
        if (robot_interface->scan_angle_increment == 0) {
            cout << "Invalid scan increment\n";
            return;
        }
        // === ===

        int front_index = (-robot_interface->scan_angle_min) / robot_interface->scan_angle_increment;
        rotate(ranges.begin(), ranges.begin() + front_index, ranges.end());

        int segment_size_2 = ranges.size() /8;
        int half_segment = segment_size_2 /2;

        // === Front Segment ===

        vector<double> filtered_FW;

        // FRONT: 45 degree frontal cone (22.5 each, taken as INT), where *2 encodes 45 degrees

        // assuming front is centered at Zero (if nominal) or 190 (if fliped) for this robot, else adjust
        int front_center = 180;

        int start_f = front_center - half_segment;
        int end_f   = front_center + half_segment;

        // To handle wrapping when index is at the end and to avoid having duplicate zero index:
        if (start_f < 0) start_f += ranges.size();
        if (end_f >= ranges.size()) end_f -= ranges.size();
        
        // wrap back to zero when i = index size of the range

        for (int k = 0; k < segment_size_2; k++) {
            int i = (start_f + k) % ranges.size();

            if (!isinf(ranges[i]))
                filtered_FW.push_back(ranges[i]);
        }

        // === Front-Left Segment ===

        vector<double> filtered_FL;
        {
        int start = half_segment* 5;            // Declaring the start of the left segment 112.5°
        int end = start + half_segment *2;         // declaring the end of the left segment 157.5°

        for (int i = start; i < end; ++i) {  

            if(!isinf(ranges[i])){
                filtered_FL.push_back(ranges[i]);
            }
        }
        }

        // === Left Segment ===

        vector<double> filtered_LL;
        {
        int start = half_segment* 3;            // Declaring the start of the left segment 67.5°
        int end = start + half_segment *2;         // declaring the end of the left segment 112.5°

        for (int i = start; i < end; ++i) {  

            if(!isinf(ranges[i])){
                filtered_LL.push_back(ranges[i]);
            }
        }
        }
        // === Front-right Segment ===

        vector<double> filtered_FR;

        int start = half_segment *9;            // Declaring the start of the left segment 202.5°
        int end = start + half_segment *2;         // declaring the end of the left segment 247.5°
        {
        for (int i = start; i < end; ++i) {  

            if(!isinf(ranges[i])){
                filtered_FR.push_back(ranges[i]);
            }
        }
        }

        // === Right Segment ===    
        vector<double> filtered_RR;
        {
        int start = half_segment* 11;            // Declaring the start of the left segment 247.5°
        int end = start + half_segment *2;         // declaring the end of the left segment 292.5°

        for (int i = start; i < end; ++i) {  

            if(!isinf(ranges[i])){
                filtered_RR.push_back(ranges[i]);
            }
        }
        }

        double min_FW = minimum_reading(filtered_FW);
        double min_FL = minimum_reading(filtered_FL);
        double min_LL = minimum_reading(filtered_LL);
        double min_FR = minimum_reading(filtered_FR);
        double min_RR = minimum_reading(filtered_RR);

        double current_position_x = robot_interface->odom_position_x;
        double current_position_y = robot_interface->odom_position_y;
        //double total_distance;  Moved to private
        

       // void sleep_ms(int milliseconds);   // declaring sleep fucntion that is in the free fucntion space


        // 1. All clear → move forward
        if (min_FL > 0.3 && min_FW > 0.3 && min_FR > 0.3) {
            sample_move(0.5, 0.0);
            //sleep_ms(2000);
        }
        // 2. Front-left blocked → turn right
        else if (min_FL < 0.3) {
            sample_move(0.0, -0.6);
            //sleep_ms(2000);
        }
        // 3. Front-right blocked → turn left
        else if (min_FR < 0.3) {
            sample_move(0.0, 0.6);
            //sleep_ms(2000);
        }
        // 4. Front blocked (or all three blocked) → choose wider side
        else if (min_FW < 0.3) {
            if (min_RR >= min_LL) {
                sample_move(0.0, -0.6);
                //sleep_ms(2000);
            } else if (min_RR < min_LL) {
                sample_move(0.0, 0.6);
                //sleep_ms(2000);
            }
        }


        double dx = current_position_x - previous_position_x;
        double dy = current_position_y - previous_position_y;

        double step_distance = sqrt(dx*dx + dy*dy);
        total_distance += step_distance;

        previous_position_x = current_position_x;
        previous_position_y = current_position_y;

        //cout << "Distance traveled: " << total_distance <<endl;

    }

    // creat a new function for position and distance tracking


            // ====== End of useful Code =====


    void init_motion(double linear, double angular) {

        cout << "motion initiated..." << endl;
        robot_interface->linear_velocity = linear;
        robot_interface->angular_velocity = angular;
    //scan_info();
        
    
    }

    void stop_motion() {
        robot_interface->linear_velocity = 0;
        robot_interface->angular_velocity = 0;
    }

    void sample_move(double linear, double angular) {
        // sample function to move the robot
        
        robot_interface->linear_velocity = linear;
        robot_interface->angular_velocity = angular;
    }

   
protected:
  //~//~// add protected functions & variables after this line //~//~//

private:
  //~//~// add private functions & variables after this line //~//~//
    std::shared_ptr<RobotInterface> robot_interface;
    double linear;
    double angular;

    // positions must be initlized because: at zero time the robot has no data,
    // it will be overwritten later on by the dx/dy process.
    double previous_position_x = 0.0;
    double previous_position_y = 0.0; 

    double previous_v = 0.0;

    double total_distance = 0.0;

    string obstacle_type = "null ...";
    string orientation_bias = "null ...";

}; // class RobotControl

//~//~// finish your class before this line //~//~//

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
  std::shared_ptr<RobotInterface> robot_interface =
      std::make_shared<RobotInterface>();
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
    
    ////////// |~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~| //////////
    ////////// | ! YOU ARE ON YOUR OWN FROM HERE ! | //////////
    ////////// |~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~| //////////

    //~//~// write code here to run only once //~//~//
    RobotControl robot(robot_interface);
    sleep_ms(500);
    robot.init_motion(0, -0.5);
    sleep_ms(1000);
    robot.stop_motion();
    sleep_ms(1000);

    //~//~// write code here to run continuously //~//~//
    while (true) {

      //sleep_ms(100); // replace sleep with your program code

      /*robot.init_motion(0.3, 0);
      sleep_ms(1000);
      robot.segment_min();
      sleep_ms(100);
      robot.init_motion(-0.1, 0);
      sleep_ms(1000);
      robot.segment_min();
      sleep_ms(100);
      robot.init_motion(0, -0.5);
      sleep_ms(1000);*/
      robot.print_dashboard();
      robot.direction_tracking();
      robot.segment_min();
      robot.naive_obstacle_avoidance_3();
      sleep_ms(1000);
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
