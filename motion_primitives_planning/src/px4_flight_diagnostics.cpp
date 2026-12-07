#include <memory>
#include <string>
#include <utility>

#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/msgs/contacts.pb.h>
#include <gazebo/physics/Link.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo_msgs/ContactsState.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>

namespace gazebo
{
namespace
{
constexpr char kWorldFrame[] = "world";
const common::Time kOdometryPeriod(0, 10000000);

geometry_msgs::Vector3 ToRosVector(const ignition::math::Vector3d &vector)
{
  geometry_msgs::Vector3 result;
  result.x = vector.X();
  result.y = vector.Y();
  result.z = vector.Z();
  return result;
}

geometry_msgs::Vector3 ToRosVector(const msgs::Vector3d &vector)
{
  geometry_msgs::Vector3 result;
  result.x = vector.x();
  result.y = vector.y();
  result.z = vector.z();
  return result;
}
}  // namespace

class Px4FlightDiagnostics : public WorldPlugin
{
public:
  void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    if (!ros::isInitialized())
    {
      gzerr << "PX4 flight diagnostics requires libgazebo_ros_api_plugin.so\n";
      return;
    }

    world_ = std::move(world);
    if (sdf->HasElement("model_name"))
    {
      model_name_ = sdf->Get<std::string>("model_name");
    }
    model_collision_prefix_ = model_name_ + "::";
    world_collision_prefix_ = world_->Name() + "::" + model_collision_prefix_;

    node_ = std::make_unique<ros::NodeHandle>("/" + model_name_);
    odometry_ = node_->advertise<nav_msgs::Odometry>("gazebo_ground_truth", 100);
    contacts_ = node_->advertise<gazebo_msgs::ContactsState>("gazebo_contacts", 1000);

    transport_node_.reset(new transport::Node());
    transport_node_->Init(world_->Name());
    contact_subscription_ = transport_node_->Subscribe(
        "~/physics/contacts", &Px4FlightDiagnostics::OnContacts, this);
    update_connection_ = event::Events::ConnectWorldUpdateEnd(
        [this]() { PublishOdometry(world_->SimTime()); });

    ROS_INFO_STREAM_NAMED("px4_flight_diagnostics", "Gazebo flight diagnostics publishing "
                          << odometry_.getTopic() << " and " << contacts_.getTopic());
  }

private:
  void PublishOdometry(const common::Time &stamp)
  {
    const bool restart_schedule = !published_odometry_ || stamp < last_odometry_stamp_;
    if (!restart_schedule && stamp < next_odometry_stamp_)
    {
      return;
    }

    const auto model = world_->ModelByName(model_name_);
    if (!model)
    {
      return;
    }
    auto body = model->GetLink("base_link");
    if (!body)
    {
      body = model->GetLink();
    }
    if (!body)
    {
      return;
    }

    const auto pose = body->WorldPose();
    const auto &rotation = pose.Rot();
    nav_msgs::Odometry message;
    message.header.stamp = ros::Time(stamp.sec, stamp.nsec);
    message.header.frame_id = kWorldFrame;
    message.child_frame_id = model_name_ + "/" + body->GetName();
    message.pose.pose.position.x = pose.Pos().X();
    message.pose.pose.position.y = pose.Pos().Y();
    message.pose.pose.position.z = pose.Pos().Z();
    message.pose.pose.orientation.x = rotation.X();
    message.pose.pose.orientation.y = rotation.Y();
    message.pose.pose.orientation.z = rotation.Z();
    message.pose.pose.orientation.w = rotation.W();
    message.twist.twist.linear = ToRosVector(rotation.RotateVectorReverse(body->WorldLinearVel()));
    message.twist.twist.angular = ToRosVector(rotation.RotateVectorReverse(body->WorldAngularVel()));
    odometry_.publish(message);
    // Keep the 100 Hz average when the physics step does not divide 10 ms.
    if (restart_schedule || stamp >= next_odometry_stamp_ + kOdometryPeriod)
    {
      next_odometry_stamp_ = stamp;
    }
    next_odometry_stamp_ += kOdometryPeriod;
    last_odometry_stamp_ = stamp;
    published_odometry_ = true;
  }

  bool IsAircraftCollision(const std::string &name) const
  {
    return name.compare(0, model_collision_prefix_.size(), model_collision_prefix_) == 0 ||
           name.compare(0, world_collision_prefix_.size(), world_collision_prefix_) == 0;
  }

  void OnContacts(ConstContactsPtr &contacts)
  {
    gazebo_msgs::ContactsState message;
    message.header.frame_id = kWorldFrame;
    for (const auto &contact : contacts->contact())
    {
      if (!IsAircraftCollision(contact.collision1()) && !IsAircraftCollision(contact.collision2()))
      {
        continue;
      }

      const ros::Time stamp(contact.time().sec(), contact.time().nsec());
      if (!message.states.empty() && stamp != message.header.stamp)
      {
        contacts_.publish(message);
        message.states.clear();
      }
      message.header.stamp = stamp;
      message.states.emplace_back();
      auto &state = message.states.back();
      state.collision1_name = contact.collision1();
      state.collision2_name = contact.collision2();
      for (const auto &position : contact.position())
      {
        state.contact_positions.push_back(ToRosVector(position));
      }
      for (const auto &normal : contact.normal())
      {
        state.contact_normals.push_back(ToRosVector(normal));
      }
      state.depths.assign(contact.depth().begin(), contact.depth().end());
    }
    if (!message.states.empty())
    {
      contacts_.publish(message);
    }
  }

  physics::WorldPtr world_;
  std::string model_name_ = "suav1";
  std::string model_collision_prefix_;
  std::string world_collision_prefix_;
  common::Time last_odometry_stamp_;
  common::Time next_odometry_stamp_;
  bool published_odometry_ = false;
  std::unique_ptr<ros::NodeHandle> node_;
  ros::Publisher odometry_;
  ros::Publisher contacts_;
  transport::NodePtr transport_node_;
  transport::SubscriberPtr contact_subscription_;
  event::ConnectionPtr update_connection_;
};

GZ_REGISTER_WORLD_PLUGIN(Px4FlightDiagnostics)
}  // namespace gazebo
