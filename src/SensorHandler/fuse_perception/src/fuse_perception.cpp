#include "fuse_perception/fuse_perception.hpp"

using std::placeholders::_1;

FusePerceptionNode::FusePerceptionNode() : rclcpp::Node("fuse_perception") {
    using namespace std::chrono_literals;

    Global::setup_for_simulation(this);

    //: Transform broadcaster 
    broadcaster_TF = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    
    //: Create Publisher 
    fuse_PUB = this->create_publisher<alpha_msgs::msg::FusePerception>(Topic::FUSE_PERCEPTION, rclcpp::SensorDataQoS());

    //: Create Subscriber 
    odo_SUB = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
        Topic::Px4::VEHICLE_ODOMETRY,
        rclcpp::SensorDataQoS(),
        std::bind(&FusePerceptionNode::OdoCallback, this, _1)
    );

    //: Create wall timers 
    publish_TIM = this->create_timer(
        std::chrono::nanoseconds(Clock::LOOP_CYCLE_FAST_NANOSEC),
        std::bind(&FusePerceptionNode::PublishCallback, this)
    );
}

FusePerceptionNode::~FusePerceptionNode() {}

void FusePerceptionNode::doFrameTransform(alpha_msgs::msg::FusePerception msg) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header = msg.header;
    tf.child_frame_id = base_link.get();
    tf.transform.translation.x = msg.position_enu[0];
    tf.transform.translation.y = msg.position_enu[1];
    tf.transform.translation.z = msg.position_enu[2];
    tf.transform.rotation.w = msg.quaternion_wxyz[0];
    tf.transform.rotation.x = msg.quaternion_wxyz[1];
    tf.transform.rotation.y = msg.quaternion_wxyz[2];
    tf.transform.rotation.z = msg.quaternion_wxyz[3];
    broadcaster_TF->sendTransform(tf);
}

void FusePerceptionNode::PublishCallback() {
    auto msg = alpha_msgs::msg::FusePerception();
    
    // Odometry - stream
    odometry_status.missed();
    if(odometry_status.is_lost()) {
        if(last_odometry != nullptr) RCLCPP_WARN(this->get_logger(), YELLOW "Lost Odometry" RESET);
        last_odometry = nullptr;
    } else if(last_odometry == nullptr) RCLCPP_WARN(this->get_logger(), GREEN "Received Odometry" RESET);

    if(odometry_status.is_lost()) {
        msg.position_enu.fill(NO_DATA_f);
        msg.quaternion_wxyz.fill(NO_DATA_f);
        msg.velocity_enu.fill(NO_DATA_f);
        msg.velocity_flu.fill(NO_DATA_f);
        msg.sweep_enu.fill(NO_DATA_f);
        msg.sweep_flu.fill(NO_DATA_f);
        msg.header.stamp = this->get_clock()->now();
    } else {
        if (last_odometry->pose_frame != px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED ||
            last_odometry->velocity_frame != px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED
        ) {
            RCLCPP_ERROR(this->get_logger(), RED "Input odometry frame is not NED" RESET);
            throw std::runtime_error("Input odometry frame is not NED");
        };

        msg.position_enu = frame_utils::frameNEDtoENU(last_odometry->position);

        Eigen::Quaternionf quat_enu = frame_utils::quaternionNEDtoENU(frame_utils::arrayToQuaternion(last_odometry->q));
        msg.quaternion_wxyz = frame_utils::quaternionToArray(quat_enu);

        msg.velocity_enu = frame_utils::frameNEDtoENU(last_odometry->velocity);

        msg.velocity_flu = frame_utils::frameENUtoFLU(
            msg.velocity_enu[0],
            msg.velocity_enu[1],
            msg.velocity_enu[2],
            quat_enu
        );
        
        msg.sweep_flu = frame_utils::frameFRDtoFLU(last_odometry->angular_velocity);

        msg.sweep_enu = frame_utils::frameFLUtoENU(
            msg.sweep_flu[0],
            msg.sweep_flu[1],
            msg.sweep_flu[2],
            quat_enu
        );

        msg.header.stamp.sec = last_odometry->timestamp / 1'000'000ull;
        msg.header.stamp.nanosec = (last_odometry->timestamp % 1'000'000ull) * 1'000ull;
        msg.header.frame_id = "world";    
    }
    
    // Publish msg
    fuse_PUB->publish(msg);
    
    if(!odometry_status.is_lost()) doFrameTransform(msg);

    RCLCPP_INFO(
        this->get_logger(),
        GREEN "Published odo t = %d, at t = %ld" RESET,
        msg.header.stamp.nanosec, 
        static_cast<long>(this->get_clock()->now().nanoseconds()) % 1'000'000'000ull
    );
}

void FusePerceptionNode::OdoCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg) {
    last_odometry = msg;
    odometry_status.reset();
}

