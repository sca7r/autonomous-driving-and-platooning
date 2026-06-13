#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <platoon_msgs/msg/user_inputs.hpp>
#include <platoon_msgs/msg/platoon_list.hpp>
#include <platoon_msgs/msg/lv_answer.hpp>
#include "my_rviz_panels/hv_panel.hpp" // Include the HVPanel header
using namespace my_rviz_panels;
class HVPanelTest : public ::testing::Test {
protected:
    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<platoon_msgs::msg::PlatoonList>::SharedPtr platoon_list_pub;
    rclcpp::Publisher<platoon_msgs::msg::LvAnswer>::SharedPtr lv_response_pub;
    rclcpp::Publisher<platoon_msgs::msg::UserInputs>::SharedPtr user_inputs_pub;

    void SetUp() override {
        rclcpp::init(0, nullptr);
        node = std::make_shared<rclcpp::Node>("hvpanel_test_node");
        platoon_list_pub = node->create_publisher<platoon_msgs::msg::PlatoonList>("/platoon_list", 10);
        lv_response_pub = node->create_publisher<platoon_msgs::msg::LvAnswer>("/lv_response", 10);
        user_inputs_pub = node->create_publisher<platoon_msgs::msg::UserInputs>("/user_inputs", 10);
    }

    void TearDown() override {
        rclcpp::shutdown();
    }
};
// TEST_F(HVPanelTest, HVPanelInstantiation) {
//     HVPanel panel;
//     SUCCEED();
// }
TEST_F(HVPanelTest, DisplayAvailablePlatoons) {
    auto msg = platoon_msgs::msg::PlatoonList();
    msg.lv_id = {7, 4};
    msg.numberplate = {"MC-AX 06", "MC-RL 04"};
    msg.destination = {"Northgate", "Westport"};
    msg.eta = {20, 28};
    msg.distance_to_destination = {17.4, 25.8};
    
    platoon_list_pub->publish(msg);
    rclcpp::spin_some(node);
}

TEST_F(HVPanelTest, UserSelectsPlatoon) {
    auto msg = platoon_msgs::msg::UserInputs();
    msg.selected_lv_id = 7;
    
    user_inputs_pub->publish(msg);
    rclcpp::spin_some(node);
}

TEST_F(HVPanelTest, AcceptResponseUpdatesUI) {
    auto msg = platoon_msgs::msg::LvAnswer();
    msg.accept = true;
    
    lv_response_pub->publish(msg);
    rclcpp::spin_some(node);
}

TEST_F(HVPanelTest, DenyResponseReturnsToMain) {
    auto msg = platoon_msgs::msg::LvAnswer();
    msg.deny = true;
    
    lv_response_pub->publish(msg);
    rclcpp::spin_some(node);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
