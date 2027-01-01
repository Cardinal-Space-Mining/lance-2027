// Cardinal Space Mining Club, LANCE 2027. MIT license.

// Smaller versions of the messages that are worth it. In and out go messages as
// ROS serializes them, so the link itself doesn't know any type.

#pragma once

#include <rclcpp/serialized_message.hpp>

#include "link/channels.hpp"
#include "link/frame.hpp"


namespace lance::link
{

Bytes encode(Encoding encoding, const rclcpp::SerializedMessage& message);
rclcpp::SerializedMessage decode(Encoding encoding, const Bytes& bytes);

}  // namespace lance::link
