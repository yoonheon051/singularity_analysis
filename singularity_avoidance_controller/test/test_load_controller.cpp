// controller_manager 가 쓰는 것과 같은 방법(pluginlib)으로 컨트롤러를 불러올 수 있는지
#include <gtest/gtest.h>

#include <memory>

#include <controller_interface/controller_interface.hpp>
#include <pluginlib/class_loader.hpp>

TEST(LoadController, CreatesFromPluginlib)
{
  pluginlib::ClassLoader<controller_interface::ControllerInterface> loader(
    "controller_interface", "controller_interface::ControllerInterface");
  const std::string name = "singularity_avoidance_controller/SingularityAvoidanceController";
  ASSERT_TRUE(loader.isClassAvailable(name));
  std::shared_ptr<controller_interface::ControllerInterface> controller;
  ASSERT_NO_THROW(controller = loader.createSharedInstance(name));
  ASSERT_NE(controller, nullptr);
}

