// Copyright 2025 IsaacBot
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "isaacbot_amr_msgs/msg/charging_status.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "udp_msgs/msg/udp_packet.hpp"

#include "isaacbot_amr_battery/domain/bms_frame.hpp"
#include "isaacbot_amr_battery/infrastructure/isaacbot_amr_battery_node.hpp"

using namespace std::chrono_literals;
using BatteryStateMsg = sensor_msgs::msg::BatteryState;
using ChargingStatusMsg = isaacbot_amr_msgs::msg::ChargingStatus;
using UdpPacketMsg = udp_msgs::msg::UdpPacket;

namespace
{

std::vector<uint8_t> makePacket(float soc, int status, int cells)
{
    isaacbot_amr_battery::domain::BmsFrame frame;
    frame.data.packVoltage = 52.0f;
    frame.data.packCurrent = 4.0f;
    frame.data.packSOC = soc;
    frame.data.chargeDischargeStatus = status;
    frame.data.numberOfCells = cells;
    frame.data.numOfTempSensors = 2;
    frame.data.resCapacitymAh = 24000;
    for (int i = 0; i < cells && i < static_cast<int>(isaacbot_amr_battery::domain::kBmsMaxCells); ++i) {
        frame.data.cellVmV[i] = 3300.0f;
    }

    std::vector<uint8_t> bytes(isaacbot_amr_battery::domain::kBmsPayloadSize);
    std::memcpy(bytes.data(), &frame.data, sizeof(frame.data));
    std::memcpy(bytes.data() + sizeof(frame.data), &frame.alarms, sizeof(frame.alarms));
    return bytes;
}

/** Sets alarm bit `bit` of alarm byte `byte` in a packet built by makePacket(). */
void setAlarmBit(std::vector<uint8_t> & packet, std::size_t byte, int bit)
{
    packet[sizeof(isaacbot_amr_battery::domain::BmsData) + byte] |=
        static_cast<uint8_t>(1u << bit);
}

class IsaacbotBatteryNodeTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
    static void TearDownTestSuite() {rclcpp::shutdown();}

    void startNode(const std::vector<rclcpp::Parameter> & overrides)
    {
        rclcpp::NodeOptions options;
        options.parameter_overrides(overrides);
        battery_node_ = std::make_shared<isaacbot_amr_battery::IsaacbotBatteryNode>(
            "isaacbot_amr_battery_node", "/isaacbot_amr_battery_test", options);
        battery_node_->init();

        tester_ = std::make_shared<rclcpp::Node>("tester", "/isaacbot_amr_battery_test");
        udp_pub_ = tester_->create_publisher<UdpPacketMsg>("battery_udp_data", 100);
        battery_sub_ = tester_->create_subscription<BatteryStateMsg>(
            "battery/battery_status", 10,
            [this](BatteryStateMsg::SharedPtr msg) {battery_msgs_.push_back(*msg);});
        charging_sub_ = tester_->create_subscription<ChargingStatusMsg>(
            "battery/charging_status", 10,
            [this](ChargingStatusMsg::SharedPtr msg) {charging_msgs_.push_back(*msg);});

        executor_.add_node(battery_node_);
        executor_.add_node(tester_);
    }

    void TearDown() override
    {
        executor_.remove_node(tester_);
        executor_.remove_node(battery_node_);
    }

    /** Spins until `done` returns true or `timeout` elapses; returns `done()`. */
    bool spinUntil(
        const std::function<bool()> & done, std::chrono::milliseconds timeout,
        const std::function<void()> & each_iteration = {})
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (!done() && std::chrono::steady_clock::now() < deadline) {
            if (each_iteration) {
                each_iteration();
            }
            executor_.spin_some(50ms);
        }
        return done();
    }

    bool waitForDiscovery()
    {
        return spinUntil(
            [this] {
                return udp_pub_->get_subscription_count() > 0 &&
                       battery_sub_->get_publisher_count() > 0 &&
                       charging_sub_->get_publisher_count() > 0;
            }, 5s);
    }

    void publishPacket(const std::vector<uint8_t> & bytes)
    {
        UdpPacketMsg msg;
        msg.data = bytes;
        udp_pub_->publish(msg);
    }

    rclcpp::executors::SingleThreadedExecutor executor_;
    std::shared_ptr<isaacbot_amr_battery::IsaacbotBatteryNode> battery_node_;
    rclcpp::Node::SharedPtr tester_;
    rclcpp::Publisher<UdpPacketMsg>::SharedPtr udp_pub_;
    rclcpp::Subscription<BatteryStateMsg>::SharedPtr battery_sub_;
    rclcpp::Subscription<ChargingStatusMsg>::SharedPtr charging_sub_;
    std::vector<BatteryStateMsg> battery_msgs_;
    std::vector<ChargingStatusMsg> charging_msgs_;
};

}  // namespace

TEST_F(IsaacbotBatteryNodeTest, PublishesStateForValidPacket)
{
    startNode({rclcpp::Parameter("serial_number", "TEST-SN")});
    ASSERT_TRUE(waitForDiscovery());

    const auto packet = makePacket(60.0f, 1, 8);
    ASSERT_TRUE(spinUntil(
        [this] {return !battery_msgs_.empty() && !charging_msgs_.empty();}, 5s,
        [&] {publishPacket(packet);}));

    const auto & state = battery_msgs_.front();
    EXPECT_TRUE(state.present);
    EXPECT_FLOAT_EQ(state.percentage, 0.6f);
    EXPECT_FLOAT_EQ(state.voltage, 52.0f);
    EXPECT_EQ(state.power_supply_status, BatteryStateMsg::POWER_SUPPLY_STATUS_CHARGING);
    EXPECT_EQ(state.power_supply_health, BatteryStateMsg::POWER_SUPPLY_HEALTH_GOOD);
    ASSERT_EQ(state.cell_voltage.size(), 8u);
    EXPECT_FLOAT_EQ(state.cell_voltage.front(), 3.3f);
    EXPECT_FLOAT_EQ(state.charge, 24.0f);
    EXPECT_TRUE(std::isnan(state.capacity));
    EXPECT_EQ(state.serial_number, "TEST-SN");

    const auto & charging = charging_msgs_.front();
    EXPECT_TRUE(charging.charging);
    EXPECT_EQ(charging.charger_type, ChargingStatusMsg::WIRED);
    EXPECT_FLOAT_EQ(charging.current, 4.0f);
}

TEST_F(IsaacbotBatteryNodeTest, IgnoresPacketWithWrongSize)
{
    startNode({});
    ASSERT_TRUE(waitForDiscovery());

    auto bad_packet = makePacket(60.0f, 1, 8);
    bad_packet.pop_back();
    spinUntil([] {return false;}, 500ms, [&] {publishPacket(bad_packet);});
    EXPECT_TRUE(battery_msgs_.empty());
    EXPECT_TRUE(charging_msgs_.empty());

    // The same node still answers a valid packet.
    const auto good_packet = makePacket(60.0f, 1, 8);
    ASSERT_TRUE(spinUntil(
        [this] {return !battery_msgs_.empty();}, 5s, [&] {publishPacket(good_packet);}));
    EXPECT_TRUE(battery_msgs_.front().present);
}

TEST_F(IsaacbotBatteryNodeTest, NoDataPayloadDoesNotFeedTheWatchdog)
{
    startNode({rclcpp::Parameter("watchdog_timeout_ms", 200)});
    ASSERT_TRUE(waitForDiscovery());

    // The bridge's "no BMS data" payload: correct size, all zero. It must never be decoded as a
    // reading, and it must not keep the watchdog alive.
    const std::vector<uint8_t> no_data(isaacbot_amr_battery::domain::kBmsPayloadSize, 0);
    ASSERT_TRUE(spinUntil(
        [this] {return !battery_msgs_.empty();}, 5s, [&] {publishPacket(no_data);}));

    for (const auto & state : battery_msgs_) {
        EXPECT_FALSE(state.present);
        EXPECT_EQ(state.power_supply_health,
                  BatteryStateMsg::POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE);
    }
}

TEST_F(IsaacbotBatteryNodeTest, WrongSizePacketsDoNotFeedTheWatchdog)
{
    startNode({rclcpp::Parameter("watchdog_timeout_ms", 200)});
    ASSERT_TRUE(waitForDiscovery());

    auto bad_packet = makePacket(60.0f, 1, 8);
    bad_packet.pop_back();
    ASSERT_TRUE(spinUntil(
        [this] {return !battery_msgs_.empty();}, 5s, [&] {publishPacket(bad_packet);}));
    EXPECT_EQ(battery_msgs_.front().power_supply_health,
              BatteryStateMsg::POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE);
}

TEST_F(IsaacbotBatteryNodeTest, PublishesWatchdogStateWithoutData)
{
    startNode({rclcpp::Parameter("watchdog_timeout_ms", 200)});
    ASSERT_TRUE(waitForDiscovery());

    ASSERT_TRUE(spinUntil([this] {return !battery_msgs_.empty();}, 5s));

    const auto & state = battery_msgs_.front();
    EXPECT_FALSE(state.present);
    EXPECT_EQ(state.power_supply_health,
              BatteryStateMsg::POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE);
    EXPECT_EQ(state.power_supply_status, BatteryStateMsg::POWER_SUPPLY_STATUS_UNKNOWN);
}

TEST_F(IsaacbotBatteryNodeTest, BatteryStatusDiagnosticReportsBatteryValues)
{
    startNode({rclcpp::Parameter("diagnostic_updater.period", 0.1)});
    ASSERT_TRUE(waitForDiscovery());

    // /diagnostics is absolute; keep the latest "Battery status" values once data has arrived.
    std::map<std::string, std::string> values;
    auto diagnostics_sub = tester_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10,
        [&values](const diagnostic_msgs::msg::DiagnosticArray & msg) {
            for (const auto & status : msg.status) {
                if (status.name != "isaacbot_amr_battery_node: Battery status" ||
                    status.level == diagnostic_msgs::msg::DiagnosticStatus::STALE)
                {
                    continue;
                }
                values.clear();
                for (const auto & kv : status.values) {
                    values[kv.key] = kv.value;
                }
            }
        });

    const auto packet = makePacket(60.0f, 1, 8);
    ASSERT_TRUE(spinUntil(
        [&values] {return values.count("Voltage (V)") > 0;}, 5s,
        [&] {publishPacket(packet);}));

    EXPECT_EQ(values["Voltage (V)"], "52.00");
    EXPECT_EQ(values["Current (A)"], "4.00");
    EXPECT_EQ(values["State of charge (%)"], "60.0");
    EXPECT_EQ(values["Charge state"], "Charging");
    EXPECT_EQ(values["Health"], "Good");
    EXPECT_EQ(values["Cell count"], "8");
    EXPECT_EQ(values["Charge (Ah)"], "24.00");
    EXPECT_EQ(values["Min cell voltage (V)"], "3.300");
    EXPECT_TRUE(values.count("Design capacity (Ah)") > 0);
}

TEST_F(IsaacbotBatteryNodeTest, BatteryErrorsDiagnosticGradesAlarmsByLevel)
{
    startNode({rclcpp::Parameter("diagnostic_updater.period", 0.1)});
    ASSERT_TRUE(waitForDiscovery());

    std::optional<diagnostic_msgs::msg::DiagnosticStatus> latest;
    auto diagnostics_sub = tester_->create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
        "/diagnostics", 10,
        [&latest](const diagnostic_msgs::msg::DiagnosticArray & msg) {
            for (const auto & status : msg.status) {
                if (status.name == "isaacbot_amr_battery_node: Battery errors" &&
                    status.level != diagnostic_msgs::msg::DiagnosticStatus::STALE)
                {
                    latest = status;
                }
            }
        });

    // Level one (early warning): levelOneCellVoltageTooHigh, byte 0 bit 0 -> WARN.
    auto warning_packet = makePacket(100.0f, 1, 8);
    setAlarmBit(warning_packet, 0, 0);
    ASSERT_TRUE(spinUntil(
        [&latest] {
            return latest && latest->level == diagnostic_msgs::msg::DiagnosticStatus::WARN;
        }, 5s, [&] {publishPacket(warning_packet);}));
    EXPECT_EQ(latest->message, "Battery has warning");

    // Level two (protection): levelTwoCellVoltageTooHigh, byte 0 bit 1 -> ERROR.
    auto error_packet = makePacket(100.0f, 1, 8);
    setAlarmBit(error_packet, 0, 1);
    ASSERT_TRUE(spinUntil(
        [&latest] {
            return latest && latest->level == diagnostic_msgs::msg::DiagnosticStatus::ERROR;
        }, 5s, [&] {publishPacket(error_packet);}));
    EXPECT_EQ(latest->message, "Battery has error");

    // Alarms cleared -> OK again.
    const auto clean_packet = makePacket(100.0f, 1, 8);
    ASSERT_TRUE(spinUntil(
        [&latest] {
            return latest && latest->level == diagnostic_msgs::msg::DiagnosticStatus::OK;
        }, 5s, [&] {publishPacket(clean_packet);}));
}

TEST(IsaacbotBatteryNodeParameters, RejectsOutOfRangeValues)
{
    rclcpp::init(0, nullptr);

    for (const auto & parameter : {rclcpp::Parameter("watchdog_timeout_ms", 0),
                                   rclcpp::Parameter("design_capacity", 0.0)})
    {
        rclcpp::NodeOptions options;
        options.parameter_overrides({parameter});
        EXPECT_THROW(
            isaacbot_amr_battery::IsaacbotBatteryNode("isaacbot_amr_battery_node", "/", options),
            rclcpp::exceptions::InvalidParameterValueException) << parameter.get_name();
    }

    rclcpp::shutdown();
}
