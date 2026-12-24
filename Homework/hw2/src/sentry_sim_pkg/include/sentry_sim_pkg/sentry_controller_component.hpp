#pragma once

#include "sentry_sim_pkg/sentry_controller.hpp"

namespace RM2027 {

class SentryControllerComponent : public SentryController
{
public:
    explicit SentryControllerComponent(
        const rclcpp::NodeOptions & options);
};

}
