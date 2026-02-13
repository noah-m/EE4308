#include "ee4308_turtle/controller.hpp"

namespace ee4308::turtle
{
    void Controller::configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
        std::string name, const std::shared_ptr<tf2_ros::Buffer> tf,
        const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
    {
        (void)costmap_ros;

        // initialize states / variables
        this->node_ = parent.lock(); // this class is not a node_. It is instantiated as part of a node_ `parent`.
        this->tf_ = tf;
        this->plugin_name_ = name;

        // initialize parameters
        ee4308::initParam(this->node_, this->plugin_name_ + ".desired_linear_vel", this->desired_linear_vel_, 0.2);
        ee4308::initParam(this->node_, this->plugin_name_ + ".desired_lookahead_dist", this->desired_lookahead_dist_, 0.4);
        ee4308::initParam(this->node_, this->plugin_name_ + ".max_angular_vel", this->max_angular_vel_, 1.0);
        ee4308::initParam(this->node_, this->plugin_name_ + ".max_linear_vel", this->max_linear_vel_, 0.22);
        ee4308::initParam(this->node_, this->plugin_name_ + ".xy_goal_thres", this->xy_goal_thres_, 0.05);
        ee4308::initParam(this->node_, this->plugin_name_ + ".yaw_goal_thres", this->yaw_goal_thres_, 0.25);

        // initialize topics
        // this->sub_scan_ = this->node_->create_subscription<sensor_msgs::msg::LaserScan>(
        //     "scan", rclcpp::SensorDataQoS(),
        //     std::bind(&Controller::callbackSubScan_, this, std::placeholders::_1));
    }

    // void Controller::callbackSubScan_(sensor_msgs::msg::LaserScan::SharedPtr msg)
    // {
    //     this->scan_ranges_ = msg->ranges;
    // }

    geometry_msgs::msg::TwistStamped Controller::computeVelocityCommands(
        const geometry_msgs::msg::PoseStamped &rbt_pose_odom,
        const geometry_msgs::msg::Twist &velocity,
        nav2_core::GoalChecker *goal_checker)
    {
        (void)velocity;     // not used
        (void)goal_checker; // not used

        // -------------------------------- Check for Global Path -------------------------------
        // If no global path, then return (0,0) -> Zero linear and angular velocities
        
        // check if path exists
        if (global_plan_.poses.empty())
        {
            RCLCPP_WARN_STREAM(node_->get_logger(), "Global plan is empty!");
            return writeCmdVel(0, 0);
        }

        // -------------------------------- Check for Goal Proximity -------------------------------
        // If the robot is close to the goal, then return (0,0) -> Goal is the last point on the path
        
        // get rbt's pose in map frame (DO NOT DELETE --> need the next two lines for rbt_pose)
        geometry_msgs::msg::PoseStamped rbt_pose;
        tf_->transform(rbt_pose_odom, rbt_pose, "map");

        // get goal pose (contains the "clicked" goal rotation and position)
        geometry_msgs::msg::PoseStamped goal_pose = global_plan_.poses.back();

        // Cartesian robot coordinates in world frame
        double x_r = rbt_pose.pose.position.x;
        double y_r = rbt_pose.pose.position.y;
        double phi_r = ee4308::getYawFromQuaternion(rbt_pose.pose.orientation);

        // Cartesian goal coordinates in world frame
        double x_g = goal_pose.pose.position.x;
        double y_g = goal_pose.pose.position.y;
        // double phi_g = ee4308::getYawFromQuaternion(goal_pose.pose.orientation);
        
        double distance_to_goal = ee4308::getDistance(x_r, y_r, x_g, y_g);

        if (distance_to_goal < xy_goal_thres_) 
        {
            return writeCmdVel(0, 0);
        }

        // -------------------------------- Find Closest Point -------------------------------
        // Find the point along the path that is closest to the robot
        // TODO: optimize

        size_t closest_point_index = 0;
        double distance_to_closest = ee4308::getDistance(x_r, y_r, 
            global_plan_.poses[closest_point_index].pose.position.x,
            global_plan_.poses[closest_point_index].pose.position.y);
        double contending_distance;

        for (size_t i = 0; i < global_plan_.poses.size(); i++)
        {
            contending_distance = ee4308::getDistance(x_r, y_r, 
            global_plan_.poses[i].pose.position.x,
            global_plan_.poses[i].pose.position.y);

            if (distance_to_closest > contending_distance)
            {
                closest_point_index = i;
                distance_to_closest = contending_distance;
            }
        }
        
        // -------------------------------- Find Lookahead Point -------------------------------
        // From the closest point, find the lookahead point
        // If index of contending lookahead point is the index of the goal point (last index),
        // then that becomes the lookahead point instead.

        size_t goal_index = global_plan_.poses.size() - 1;
        double lookahead_distance;

        size_t lookahead_point_index = closest_point_index;

        while (true)
        {
            lookahead_distance = ee4308::getDistance(x_r, y_r, 
            global_plan_.poses[lookahead_point_index].pose.position.x,
            global_plan_.poses[lookahead_point_index].pose.position.y);

            if (lookahead_distance >= desired_lookahead_dist_ || lookahead_point_index == goal_index)
            {
                break;
            }
            
            lookahead_point_index++;
        }

        // -------------------------------- Transform lookahead point to robot frame (x_p, y_p) -------------------------------
        // Transform the lookahead point into the robot frame to get (x', y')

        double x_l = global_plan_.poses[lookahead_point_index].pose.position.x;
        double y_l = global_plan_.poses[lookahead_point_index].pose.position.y;
        
        double x_d = x_l - x_r;
        double y_d = y_l - y_r;

        double x_p = x_d * std::cos(phi_r) + y_d * std::sin(phi_r);
        double y_p = y_d * std::cos(phi_r) - x_d * std::sin(phi_r);

        // -------------------------------- Calculate Curvature c -------------------------------

        double denom = pow(x_p, 2) + pow(y_p, 2);
        denom = std::max(denom, 1e-6);
        double c = (double) 2 * y_p / denom;

        // -------------------------------- Calculate omega from v and c -------------------------------

        double linear_vel = desired_linear_vel_;

        double angular_vel = linear_vel * c;

        // -------------------------------- Constrain omega and v -------------------------------
        // Feels like if one gets clamped, the other should be lowered to maintain ratio. Not sure.
        // (For now, just clamp both independently. Heuristics are added in proj1)

        linear_vel = std::clamp(linear_vel, (double) 0, max_linear_vel_);
        
        angular_vel = std::clamp(angular_vel, -max_angular_vel_, max_angular_vel_);

        // get lookahead?
        //geometry_msgs::msg::PoseStamped lookahead_pose = goal_pose;

        //double linear_vel = 0 * (lookahead_pose.pose.position.x - rbt_pose.pose.position.x);
        //double angular_vel = 0 * ee4308::getYawFromQuaternion(goal_pose.pose.orientation);

        return writeCmdVel(linear_vel, angular_vel);
    }

    geometry_msgs::msg::TwistStamped Controller::writeCmdVel(double linear_vel, double angular_vel)
    {
        geometry_msgs::msg::TwistStamped cmd_vel;
        cmd_vel.header.frame_id = "odom";
        cmd_vel.header.stamp = this->node_->now();
        cmd_vel.twist.linear.x = linear_vel;
        cmd_vel.twist.angular.z = angular_vel;
        return cmd_vel;
    }

    // ======================================== DO NOT TOUCH =================================

    void Controller::cleanup() { RCLCPP_INFO_STREAM(this->node_->get_logger(), "Cleaning up plugin " << plugin_name_ << " of type ee4308::turtle::Controller"); }

    void Controller::activate() { RCLCPP_INFO_STREAM(this->node_->get_logger(), "Activating plugin " << plugin_name_ << " of type ee4308::turtle::Controller"); }

    void Controller::deactivate() { RCLCPP_INFO_STREAM(this->node_->get_logger(), "Deactivating plugin " << plugin_name_ << " of type ee4308::turtle::Controller"); }

    void Controller::setSpeedLimit(const double &speed_limit, const bool &percentage)
    {
        (void)speed_limit;
        (void)percentage;
    }

    void Controller::setPlan(const nav_msgs::msg::Path &path) { this->global_plan_ = path; }
}

PLUGINLIB_EXPORT_CLASS(ee4308::turtle::Controller, nav2_core::Controller)