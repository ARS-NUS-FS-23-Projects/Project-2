#include <ros/ros.h>
#include <stdio.h>
#include <stdlib.h>
#include <cmath>
#include <errno.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Bool.h>
#include <opencv2/core/core.hpp>
#include "common.hpp"
#define NaN std::numeric_limits<double>::quiet_NaN()

enum HectorState
{
    TAKEOFF,
    LAND,
    TURTLE,
    START,
    GOAL,
    TUNING
};
std::string to_string(HectorState state)
{
    switch (state)
    {
    case TAKEOFF:
        return "TAKEOFF";
    case LAND:
        return "LAND";
    case TURTLE:
        return "TURTLE";
    case START:
        return "START";
    case GOAL:
        return "GOAL";
    default:
        return "??";
    }
}

double target_dt;
bool enable_spline;
bool cubic_trajectory;

std::vector<Position> generate_trajectory(Position pos_begin, Position pos_end, double average_speed, double target_dt, bool cubic_trajectory, bool enable_spline) {
    // (1) estimate total duration
    double Dx = pos_end.x - pos_begin.x;
    double Dy = pos_end.y - pos_begin.y;
    double duration = sqrt(Dx*Dx + Dy*Dy) / average_speed;

    if (!enable_spline) {
        std::vector<Position> trajectory = {pos_begin};
        for (double time = target_dt; time <= duration; time += target_dt) {

            trajectory.emplace_back(
                pos_begin.x + time * Dx / duration, 
                pos_begin.y + time * Dy / duration
            );
        }
        return trajectory;
    }


    // (2) generate cubic / quintic trajectory
    double a0, a1, a2, a3, a4, a5;
    double b0, b1, b2, b3, b4, b5;

    double x_traj,y_traj;
    double curve_speed = average_speed * 0.2;   // lower the speed at the starting and ending points, which is 20%

    if (cubic_trajectory) {
        // Cubic hermite
        a0 = pos_begin.x;
        a1 = curve_speed;
        a2 = (-3.0/pow(duration, 2)) * pos_begin.x + (-2.0/duration) * curve_speed + (3.0/pow(duration, 2)) * pos_end.x + (-1.0/duration) * curve_speed;
        a3 = (2.0/pow(duration, 3)) * pos_begin.x + (1.0/pow(duration, 2)) * curve_speed + (-2.0/pow(duration, 3)) * pos_end.x + (1.0/pow(duration, 2)) * curve_speed;

        b0 = pos_begin.y;
        b1 = curve_speed;
        b2 = (-3.0/pow(duration, 2)) * pos_begin.y + (-2.0/duration) * curve_speed + (3.0/pow(duration, 2)) * pos_end.y + (-1.0/duration) * curve_speed;
        b3 = (2.0/pow(duration, 3)) * pos_begin.y + (1.0/pow(duration, 2)) * curve_speed + (-2.0/pow(duration, 3)) * pos_end.y + (1.0/pow(duration, 2)) * curve_speed;
        
        std::vector<Position> trajectory = {pos_begin};
        for (double time = target_dt; time <= duration; time += target_dt) {

            // cubic hermite
            x_traj = a0 + a1 * time + a2 * pow(time, 2) + a3 * pow(time, 3);
            y_traj = b0 + b1 * time + b2 * pow(time, 2) + b3 * pow(time, 3);

            trajectory.emplace_back(
                x_traj, y_traj
            );
        }
        return trajectory; 
    } else {
        //Qunintic hermite
        a0 = pos_begin.x;
        a1 = curve_speed;
        a2 = 0;  //set acceleration = 0
        a3 = (-10.0/pow(duration, 3)) * pos_begin.x + (-6.0/pow(duration, 2) * curve_speed) + 10.0/pow(duration, 3) * pos_end.x + (-4.0/pow(duration, 2) * curve_speed);
        a4 = (15.0/pow(duration, 4)) * pos_begin.x + (8.0/pow(duration, 3) * curve_speed) + (-15.0/pow(duration, 4) * pos_end.x) + (7.0/pow(duration, 3) * curve_speed);
        a5 = (-6.0/pow(duration, 5)) * pos_begin.x + (-3.0/pow(duration, 4) * curve_speed) + (6.0/pow(duration, 5) * pos_end.x) + (-3.0/pow(duration, 4) * curve_speed);

        b0 = pos_begin.y;
        b1 = curve_speed;
        b2 = 0;
        b3 = (-10.0/pow(duration, 3)) * pos_begin.y + (-6.0/pow(duration, 2) * curve_speed) + 10.0/pow(duration, 3) * pos_end.y + (-4.0/pow(duration, 2) * curve_speed);
        b4 = (15.0/pow(duration, 4)) * pos_begin.y + (8.0/pow(duration, 3) * curve_speed) + (-15.0/pow(duration, 4) * pos_end.y) + (7.0/pow(duration, 3) * curve_speed);
        b5 = (-6.0/pow(duration, 5)) * pos_begin.y + (-3.0/pow(duration, 4) * curve_speed) + (6.0/pow(duration, 5) * pos_end.y) + (-3.0/pow(duration, 4) * curve_speed);
    
        // generate targets for each target_dt
        std::vector<Position> trajectory = {pos_begin};
        for (double time = target_dt; time <= duration; time += target_dt) {          // only generate trajectory up to look_ahead time away

            //quintic hermite
            x_traj = a0 + a1 * time + a2 * pow(time, 2) + a3 * pow(time, 3) + a4 * pow(time, 4) + a5 * pow(time, 5);
            y_traj = b0 + b1 * time + b2 * pow(time, 2) + b3 * pow(time, 3) + b4 * pow(time, 4) + b5 * pow(time, 5);

            trajectory.emplace_back(
                x_traj, y_traj
            );
        }
        return trajectory; 
    }
}


bool verbose;
double initial_x, initial_y, initial_z;
double x = NaN, y = NaN, z = NaN, a = NaN;
void cbHPose(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr &msg)
{
    auto &p = msg->pose.pose.position;
    x = p.x;
    y = p.y;
    z = p.z;

    // euler yaw (ang_rbt) from quaternion <-- stolen from wikipedia
    auto &q = msg->pose.pose.orientation; // reference is always faster than copying. but changing it means changing the referenced object.
    double siny_cosp = 2 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z);
    a = atan2(siny_cosp, cosy_cosp);
}
double turtle_x = NaN, turtle_y = NaN;
void cbTPose(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
    auto &p = msg->pose.position;
    turtle_x = p.x;
    turtle_y = p.y;
}
double vx = NaN, vy = NaN, vz = NaN, va = NaN;
void cbHVel(const geometry_msgs::Twist::ConstPtr &msg)
{
    vx = msg->linear.x;
    vy = msg->linear.y;
    vz = msg->linear.z;
    va = msg->angular.z;
}
nav_msgs::Path turtle_traj;
void cbTTraj(const nav_msgs::Path::ConstPtr &msg)
{   
    turtle_traj = *msg;
    //turtle_traj.poses.
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "hector_main");
    ros::NodeHandle nh;

    // Make sure motion and move can run (fail safe)
    nh.setParam("run", true); // turns off other nodes

    double main_iter_rate;
    if (!nh.param("main_iter_rate", main_iter_rate, 25.0))
        ROS_WARN(" HMAIN : Param main_iter_rate not found, set to 25");
    if (!nh.param("initial_x", initial_x, 0.0))
        ROS_WARN(" HMAIN : Param initial_x not found, set initial_x to 0.0");
    if (!nh.param("initial_y", initial_y, 0.0))
        ROS_WARN(" HMAIN : Param initial_y not found, set initial_y to 0.0");
    if (!nh.param("initial_z", initial_z, 0.178))
        ROS_WARN(" HMAIN : Param initial_z not found, set initial_z to 0.178");
    double height;
    if (!nh.param("height", height, 2.0))
        ROS_WARN(" HMAIN : Param initial_z not found, set to 5");
    double look_ahead;
    if (!nh.param("look_ahead", look_ahead, 1.0))
        ROS_WARN(" HMAIN : Param look_ahead not found, set to 1");
    double close_enough;
    if (!nh.param("close_enough", close_enough, 0.1))
        ROS_WARN(" HMAIN : Param close_enough not found, set to 0.1");
    double average_speed;
    if (!nh.param("average_speed", average_speed, 2.0))
        ROS_WARN(" HMAIN : Param average_speed not found, set to 2.0");
    if (!nh.param("verbose_main", verbose, true))
        ROS_WARN(" HMAIN : Param verbose_main not found, set to false");
    // get the final goal position of turtle
    std::string goal_str;
    double goal_x = NaN, goal_y = NaN;
    if (nh.param("/turtle/goals", goal_str, std::to_string(initial_x) + "," + std::to_string(initial_y))) // set to initial hector positions
    {
        char goal_str_tok[goal_str.length() + 1];
        strcpy(goal_str_tok, goal_str.c_str()); // to tokenise --> convert to c string (char*) first
        char *tok = strtok(goal_str_tok, " ,");
        try
        {
            while (tok != nullptr)
            {
                goal_x = strtod(tok, nullptr);
                goal_y = strtod(strtok(nullptr, " ,"), nullptr);
                tok = strtok(nullptr, " ,");
            }
            ROS_INFO(" HMAIN : Last Turtle Goal is (%lf, %lf)", goal_x, goal_y);
        }
        catch (...)
        {
            ROS_ERROR(" HMAIN : Invalid Goals: %s", goal_str.c_str());
            ros::shutdown();
            return 1;
        }
    }
    else
        ROS_WARN(" HMAIN : Param goal not found, set to %s", goal_str.c_str());

    // --------- Subscribers ----------
    ros::Subscriber sub_hpose = nh.subscribe("pose", 1, &cbHPose);
    ros::Subscriber sub_tpose = nh.subscribe("/turtle/pose", 1, &cbTPose);
    ros::Subscriber sub_hvel = nh.subscribe("velocity", 1, &cbHVel);
    ros::Subscriber sub_ttraj = nh.subscribe("/turtle/trajectory", 1, &cbTTraj);

    // --------- Publishers ----------
    ros::Publisher pub_target = nh.advertise<geometry_msgs::PointStamped>("target", 1, true);
    geometry_msgs::PointStamped msg_target;
    msg_target.header.frame_id = "world";
    ros::Publisher pub_rotate = nh.advertise<std_msgs::Bool>("rotate", 1, true);
    std_msgs::Bool msg_rotate;
    ros::Publisher pub_traj = nh.advertise<nav_msgs::Path>("trajectory", 1, true);
    nav_msgs::Path msg_traj;
    msg_traj.header.frame_id = "world";

    // --------- Wait for Topics ----------
    while (ros::ok() && nh.param("run", true) && (std::isnan(x) || std::isnan(turtle_x) || std::isnan(vx))) // not dependent on main.cpp, but on motion.cpp
        ros::spinOnce();                                                                                    // update the topics

    // --------- Main loop ----------
    // change the state to TUNING to tune PID
    HectorState state = TAKEOFF;
    // x, y coordinates of hector at start of linear experiments
    double expt_x, expt_y;
    bool targetHeightReached = false;
    ros::Rate rate(main_iter_rate);
    while (ros::ok() && nh.param("run", true))
    {
        // get topics
        ros::spinOnce();

        //// IMPLEMENT ////
        if (state == TAKEOFF)
        {   // Initial State
            // Disable Rotate
            msg_rotate.data = false;
            pub_rotate.publish(msg_rotate);

            // Set target to be directly above
            msg_target.point.z = height;
            msg_target.point.x = initial_x;
            msg_target.point.y = initial_y;
            pub_target.publish(msg_target);
            
            // State transition when the height is reached
            if (z>=height) {
                state = TURTLE;
            }
        }
        else if (state == TURTLE)
        {   // flying to turtlebot
            // Enable Rotate
            msg_rotate.data = true;
            pub_rotate.publish(msg_rotate);

            // Set target to be predicted turtle pose
            msg_target.point.z = height;
            msg_target.point.x = turtle_x; //TODO
            msg_target.point.y = turtle_y; //TODO
            pub_target.publish(msg_target);

            // State transition when close enough to turtle
            if (dist_euc(x, y, turtle_x, turtle_y) <= close_enough) {
                state = GOAL;
            }
        }
        else if (state == START)
        {   // flying to hector's starting position
            // Enable Rotate
            msg_rotate.data = true;
            pub_rotate.publish(msg_rotate);

            // Set target to be starting position
            msg_target.point.z = height;
            msg_target.point.x = initial_x;
            msg_target.point.y = initial_y;
            pub_target.publish(msg_target);

            // State transition when close enough to starting position
            if (dist_euc(x, y, initial_x, initial_y) <= close_enough) {
                if (!nh.param("/turtle/run", false))
                { // use this if else case to track when the turtle reaches the final goal
                    state = LAND;
                } else {
                    state = TURTLE;
                }
            }
        }
        else if (state == GOAL)
        {   // flying to goal
            // Enable Rotate
            msg_rotate.data = true;
            pub_rotate.publish(msg_rotate);
            
            // Set target to be goal
            msg_target.point.z = height;
            msg_target.point.x = goal_x;
            msg_target.point.y = goal_y;
            pub_target.publish(msg_target);

            // State transition when close enough to goal
            if (dist_euc(x, y, goal_x, goal_y) <= close_enough) {
                state = START;
            }
        }
        else if (state == LAND)
        {   // reached hector's starting position, and trying to land. Can disable rotation.
            // Disable Rotate
            msg_rotate.data = false;
            pub_rotate.publish(msg_rotate);
            // Set target to be starting position
            msg_target.point.z = initial_z;
            msg_target.point.x = initial_x;
            msg_target.point.y = initial_y;
            pub_target.publish(msg_target);
        }
        else if (state == TUNING) {
            // unreachable state used to tune the PID controllers
            bool tuneVertical = false;
            // tune z axis
            if (tuneVertical) {
                // Disable Rotate
                msg_rotate.data = false;
                pub_rotate.publish(msg_rotate);

                // Set target to be directly above
                msg_target.point.z = height;
                msg_target.point.x = initial_x;
                msg_target.point.y = initial_y;
                pub_target.publish(msg_target);
            } else {
                // tune horizontal movement
                if (!targetHeightReached) {
                    // Disable Rotate
                    msg_rotate.data = false;
                    pub_rotate.publish(msg_rotate);
                } else {
                    // Enable Rotate
                    msg_rotate.data = false;
                    pub_rotate.publish(msg_rotate);
                }
                if (!targetHeightReached && z>=2) {
                    expt_x = x;
                    expt_y = y;
                }
                msg_target.point.z = height;

                if (z>=2) targetHeightReached = true;
                // Set target to be 2 units away
                if (targetHeightReached) { // reached target height
                    msg_target.point.x = expt_x+2;
                    msg_target.point.y = expt_y;
                } else { // yet to reach target height
                    msg_target.point.x = initial_x;
                    msg_target.point.y = initial_y;
                }
                pub_target.publish(msg_target);
            }
        }
        
        
	if (state != TAKEOFF && state != LAND && state != TUNING) {                        // trajectory no required during take off and landing
            std::vector<Position> traj = generate_trajectory(Position(x, y), Position(msg_target.point.x, msg_target.point.y), 
                                                            average_speed, target_dt, cubic_trajectory, enable_spline);

            // publish trajectroy to trajectory topic
            msg_traj.poses.clear();
            for (Position &pos : traj) {

                msg_traj.poses.push_back(geometry_msgs::PoseStamped()); // insert a posestamped initialised to all 0
                msg_traj.poses.back().pose.position.x = pos.x;
                msg_traj.poses.back().pose.position.y = pos.y;
                msg_traj.poses.back().pose.position.z = height;
            }
            Position look_ahead_pos = traj[std::min(int (traj.size() - 1), int(look_ahead / target_dt))];
            msg_target.point.x = look_ahead_pos.x;              // update target to the look ahead point
            msg_target.point.y = look_ahead_pos.y;              // update target to the look ahead point
            msg_target.point.z = height; 

        } else {

            msg_traj.poses.push_back(geometry_msgs::PoseStamped()); // insert a posestamped initialised to all 0
            msg_traj.poses.back().pose.position.x = msg_target.point.x;
            msg_traj.poses.back().pose.position.y = msg_target.point.y;
            msg_traj.poses.back().pose.position.z = height;
        }
        
        pub_traj.publish(msg_traj);

	
	
        if (verbose)
            ROS_INFO_STREAM(" HMAIN : " << to_string(state));

        rate.sleep();
    }

    nh.setParam("run", false); // turns off other nodes
    ROS_INFO(" HMAIN : ===== END =====");
    return 0;
}
