#include "request_handler.hpp"

RequestHandler::RequestHandler() : Node("request_handler")
{
    RCLCPP_INFO(get_logger(), "RequestHandler node initialized (idle). Routing is handled by eProsima DDS Router.");
}

RequestHandler::~RequestHandler()
{
}
