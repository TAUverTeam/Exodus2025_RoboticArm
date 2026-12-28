#include "cubemars_hardware/system.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace cubemars_hardware
{
CubeMarsSystemHardware::~CubeMarsSystemHardware()
{
  // If the controller manager is shutdown via Ctrl + C
  on_cleanup(rclcpp_lifecycle::State());
}

hardware_interface::CallbackReturn CubeMarsSystemHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (
    hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.hardware_parameters.count("can_interface") != 0) {
    can_itf_ = info_.hardware_parameters.at("can_interface");
  } else {
    RCLCPP_FATAL(
      rclcpp::get_logger("CubeMarsSystemHardware"),
      "No can_interface specified in URDF");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.hardware_parameters.count("feedback_timeout") != 0) {
    feedback_timeout_ = std::stod(info_.hardware_parameters.at("feedback_timeout"));
  }
  if (!parse_connected_joints()) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  last_frame_times_.resize(info_.joints.size());

  hw_states_positions_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_states_velocities_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_states_efforts_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_states_temperatures_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_positions_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_velocities_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_accelerations_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  hw_commands_efforts_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
  control_mode_.resize(info_.joints.size(), control_mode_t::UNDEFINED);

  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    if (!connected_[i])
    {
      hw_states_positions_[i] = 0.0;
      hw_states_velocities_[i] = 0.0;
      hw_states_efforts_[i] = 0.0;
      hw_states_temperatures_[i] = 0.0;
    }
  }

  for (const hardware_interface::ComponentInfo & joint : info_.joints)
  {
    if (joint.parameters.count("can_id") != 0 &&
      joint.parameters.count("kt") != 0 &&
      joint.parameters.count("pole_pairs") != 0 &&
      joint.parameters.count("gear_ratio") != 0)
    {
      can_ids_.emplace_back(std::stoul(joint.parameters.at("can_id")));
      torque_constants_.emplace_back(std::stof(joint.parameters.at("kt")));
      double erpm_conversion = std::stoi(joint.parameters.at("pole_pairs")) * 
        std::stoi(joint.parameters.at("gear_ratio")) * 60 / (2 * M_PI);
      erpm_conversions_.emplace_back(erpm_conversion);

      if (joint.parameters.count("acc_limit") != 0 &&
        joint.parameters.count("vel_limit") != 0)
      {
        std::pair<std::int32_t, std::int32_t> limits;
        limits.first = std::stof(joint.parameters.at("vel_limit")) / 10.0 * erpm_conversion;
        limits.second = std::stof(joint.parameters.at("acc_limit")) / 10.0 * erpm_conversion;
        if (limits.first >= 32767 || limits.first <= 0)
        {
          RCLCPP_ERROR(
            rclcpp::get_logger("CubeMarsSystemHardware"),
            "velocity limit is not in range 0-32767: %d for can_id %s", limits.first, joint.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
        else{
          RCLCPP_INFO(
            rclcpp::get_logger("CubeMarsSystemHardware"),
            "velocity limit for joint %s: %d", joint.name.c_str(), limits.first);
        }
        if (limits.second >= 32767 || limits.second <= 0)
        {
          RCLCPP_ERROR(
            rclcpp::get_logger("CubeMarsSystemHardware"),
            "acceleration limit is not in range 0-32767: %d for can_id %s", limits.second, joint.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
        else{
          RCLCPP_INFO(
            rclcpp::get_logger("CubeMarsSystemHardware"),
            "acceleration limit for joint %s: %d", joint.name.c_str(), limits.second);
        }
        limits_.emplace_back(limits);
      }
      else
      {
        limits_.emplace_back(std::make_pair(0, 0));
      }
    }
    else
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("CubeMarsSystemHardware"),
        "Missing parameters in URDF for %s", joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    if (joint.parameters.count("enc_off") != 0)
    {
      enc_offs_.emplace_back(std::stod(joint.parameters.at("enc_off")));
    }
    else
    {
      enc_offs_.emplace_back(0);
    }

    int direction = 1;
    if (joint.parameters.count("direction") != 0)
    {
      direction = std::stoi(joint.parameters.at("direction"));
      if (direction != 1 && direction != -1)
      {
        RCLCPP_FATAL(
          rclcpp::get_logger("CubeMarsSystemHardware"),
          "Invalid direction for %s: %d. Use 1 or -1.", joint.name.c_str(), direction);
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
    directions_.emplace_back(direction);

    if (joint.parameters.count("trq_limit") != 0 && std::stod(joint.parameters.at("trq_limit")) > 0)
    {
      trq_limits_.emplace_back(std::stod(joint.parameters.at("trq_limit")));
    }
    else
    {
      trq_limits_.emplace_back(0);
    }

    if (joint.parameters.count("read_only") != 0 && std::stoi(joint.parameters.at("read_only")) == 1)
    {
      read_only_.emplace_back(true);
    }
    else
    {
      read_only_.emplace_back(false);
    }
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

bool CubeMarsSystemHardware::parse_connected_joints()
{
  std::string list = "all";
  if (info_.hardware_parameters.count("connected_joints") != 0) {
    list = info_.hardware_parameters.at("connected_joints");
  }
  connected_.assign(info_.joints.size(), list == "all");
  if (list == "all") {
    return true;
  }

  std::stringstream stream(list);
  std::string name;
  while (std::getline(stream, name, ','))
  {
    const auto joint = std::find_if(info_.joints.begin(), info_.joints.end(),
      [&](const hardware_interface::ComponentInfo & j) { return j.name == name; });
    if (joint == info_.joints.end())
    {
      RCLCPP_FATAL(
        rclcpp::get_logger("CubeMarsSystemHardware"),
        "Unknown joint '%s' in connected_joints. Use 'all' or names separated by commas, "
        "without spaces.", name.c_str());
      return false;
    }
    connected_[std::distance(info_.joints.begin(), joint)] = true;
  }

  std::string simulated;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    if (!connected_[i]) {
      simulated += " " + info_.joints[i].name;
    }
  }
  if (std::find(connected_.begin(), connected_.end(), true) == connected_.end())
  {
    RCLCPP_FATAL(
      rclcpp::get_logger("CubeMarsSystemHardware"), "connected_joints names no joint.");
    return false;
  }
  if (!simulated.empty())
  {
    RCLCPP_WARN(
      rclcpp::get_logger("CubeMarsSystemHardware"),
      "BENCH TEST MODE, not for the assembled arm. These joints are simulated and their "
      "positions are not real:%s", simulated.c_str());
  }
  return true;
}

hardware_interface::CallbackReturn CubeMarsSystemHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const hardware_interface::CallbackReturn result = can_.connect(can_itf_, can_ids_, 0xFFU)
                                                      ? hardware_interface::CallbackReturn::SUCCESS
                                                      : hardware_interface::CallbackReturn::FAILURE;

  RCLCPP_INFO(rclcpp::get_logger("CubeMarsSystemHardware"), "Communication active");

  return result;
}

hardware_interface::CallbackReturn CubeMarsSystemHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  const hardware_interface::CallbackReturn result = can_.disconnect()
                                                      ? hardware_interface::CallbackReturn::SUCCESS
                                                      : hardware_interface::CallbackReturn::FAILURE;

  RCLCPP_INFO(rclcpp::get_logger("CubeMarsSystemHardware"), "Communication closed");

  return result;
}

std::vector<hardware_interface::StateInterface>
CubeMarsSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_states_positions_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_states_velocities_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_states_efforts_[i]));
    state_interfaces.emplace_back(hardware_interface::StateInterface(
      info_.joints[i].name, "temperature", &hw_states_temperatures_[i]));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
CubeMarsSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_commands_positions_[i]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_commands_velocities_[i]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_ACCELERATION, &hw_commands_accelerations_[i]));
    command_interfaces.emplace_back(hardware_interface::CommandInterface(
      info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_commands_efforts_[i]));
  }

  return command_interfaces;
}

hardware_interface::return_type CubeMarsSystemHardware::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  stop_modes_.clear();
  start_modes_.clear();

  stop_modes_.resize(info_.joints.size(), false);

  // Define allowed combination of command interfaces
  std::unordered_set<std::string> eff {"effort"};
  std::unordered_set<std::string> vel {"velocity"};
  std::unordered_set<std::string> pos {"position"};
  
  std::unordered_set<std::string> joint_interfaces;
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    // find stop modes
    for (std::string key : stop_interfaces)
    {
      RCLCPP_INFO(rclcpp::get_logger("CubeMarsSystemHardware"), "stop interface: %s", key.c_str());
      if (key.find(info_.joints[i].name) != std::string::npos)
      {
        stop_modes_[i] = true;
        break;
      }
    }

    // find start modes
    joint_interfaces.clear();
    for (std::string key : start_interfaces)
    {
      RCLCPP_INFO(rclcpp::get_logger("CubeMarsSystemHardware"), "start interface: %s", key.c_str());
      if (key.find(info_.joints[i].name) != std::string::npos)
      {
        joint_interfaces.insert(key.substr(key.find("/") + 1));
      }
    }
    if (joint_interfaces == eff)
    {
      start_modes_.push_back(CURRENT_LOOP);
    }
    else if (joint_interfaces == vel)
    {
      start_modes_.push_back(SPEED_LOOP);
    }
    else if (joint_interfaces == pos)
    {
      if (limits_[i].first == 0 || limits_[i].second == 0)
      {
        start_modes_.push_back(POSITION_LOOP);
      }
      else
      {
        start_modes_.push_back(POSITION_SPEED_LOOP);
      }
    }
    else if (joint_interfaces.empty())
    {
      if (stop_modes_[i])
      {
        start_modes_.push_back(UNDEFINED);
      }
      else
      {
        // don't change control mode
        start_modes_.push_back(control_mode_[i]);
      }
    }
    else
    {
      return hardware_interface::return_type::ERROR;
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type CubeMarsSystemHardware::perform_command_mode_switch(
  const std::vector<std::string> & /*start_interfaces*/,
  const std::vector<std::string> & /*stop_interfaces*/)
{
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    if (stop_modes_[i])
    {
      hw_commands_efforts_[i] = std::numeric_limits<double>::quiet_NaN();
      hw_commands_velocities_[i] = std::numeric_limits<double>::quiet_NaN();
      hw_commands_positions_[i] = std::numeric_limits<double>::quiet_NaN();
    }
    // switch control mode
    control_mode_[i] = start_modes_[i];
  }
  return hardware_interface::return_type::OK;
}


hardware_interface::CallbackReturn CubeMarsSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // Forget old commands and positions, then wait until every connected motor reports.
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    hw_commands_efforts_[i] = std::numeric_limits<double>::quiet_NaN();
    hw_commands_velocities_[i] = std::numeric_limits<double>::quiet_NaN();
    hw_commands_positions_[i] = std::numeric_limits<double>::quiet_NaN();
    if (connected_[i]) {
      hw_states_positions_[i] = std::numeric_limits<double>::quiet_NaN();
    }
  }

  std::string missing;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  do
  {
    if (read(rclcpp::Time(), rclcpp::Duration(0, 0)) != hardware_interface::return_type::OK) {
      return hardware_interface::CallbackReturn::ERROR;
    }
    missing.clear();
    for (std::size_t i = 0; i < info_.joints.size(); i++)
    {
      if (std::isnan(hw_states_positions_[i])) {
        missing += " " + info_.joints[i].name;
      }
    }
    if (missing.empty())
    {
      active_ = true;
      return hardware_interface::CallbackReturn::SUCCESS;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  } while (std::chrono::steady_clock::now() < deadline);

  RCLCPP_FATAL(
    rclcpp::get_logger("CubeMarsSystemHardware"),
    "Not starting, no data from:%s. Check power and CAN, or set connected_joints for a "
    "bench test.", missing.c_str());
  // ERROR and not FAILURE: after FAILURE ros2_control would still call write().
  return hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn CubeMarsSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::return_type CubeMarsSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  bool all_ids[can_ids_.size()] = { false };
  std::uint32_t read_id;
  std::uint8_t read_data[8];
  std::uint8_t read_len;

  std::int16_t pos_int;

  // read all buffered CAN messages
  while (can_.read_nonblocking(read_id, read_data, read_len))
  {
    if (read_data[7] != 0)
    {
      switch(read_data[7])
      {
        case 1:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Motor over-temperature fault.");
          break;
        case 2:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Over-current fault.");
          break;
        case 3:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Over-voltage fault.");
          break;
        case 4:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Under-voltage fault.");
          break;
        case 5:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Encoder fault.");
          break;
        case 6:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "MOSFET over-temperature fault.");
          break;
        case 7:
          RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"), "Motor stall.");
          break;
        return hardware_interface::return_type::ERROR;
      }
    }
    auto it = std::find(can_ids_.begin(), can_ids_.end(), read_id);
    if (it != can_ids_.end())
    {
      int i = std::distance(can_ids_.begin(), it);
      if (!connected_[i])
      {
        continue;
      }
      all_ids[i] = true;
      last_frame_times_[i] = std::chrono::steady_clock::now();
      pos_int = read_data[0] << 8 | read_data[1];
      if (std::abs(pos_int) >= 32000)
      {
        RCLCPP_INFO(
          rclcpp::get_logger("CubeMarsSystemHardware"),
          "Position has reached maximum possible value.");
      }
      hw_states_positions_[i] = pos_int;
      hw_states_velocities_[i] = std::int16_t (read_data[2] << 8 | read_data[3]);
      hw_states_efforts_[i] = std::int16_t (read_data[4] << 8 | read_data[5]);
    }
  }

  // check if all CAN IDs have received a message
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    if (!connected_[i])
    {
      // Simulated joint: it is always where it was told to be.
      if (!std::isnan(hw_commands_positions_[i])) {
        hw_states_positions_[i] = hw_commands_positions_[i];
      }
    }
    else if (!all_ids[i])
    {
      const std::chrono::duration<double> silence =
        std::chrono::steady_clock::now() - last_frame_times_[i];
      if (active_ && silence.count() > feedback_timeout_)
      {
        RCLCPP_FATAL(
          rclcpp::get_logger("CubeMarsSystemHardware"),
          "Stopping the arm: %s (CAN ID %u) sent no data for %.2f s.",
          info_.joints[i].name.c_str(), can_ids_[i], silence.count());
        active_ = false;
        return hardware_interface::return_type::ERROR;
      }
      RCLCPP_DEBUG(
        rclcpp::get_logger("CubeMarsSystemHardware"),
        "No CAN message received from CAN ID: %u. ",
        can_ids_[i]);
    }
    else
    {
      // Unit conversions
      hw_states_positions_[i] = directions_[i] * hw_states_positions_[i] * 0.1 * M_PI / 180 -
        enc_offs_[i];
      hw_states_velocities_[i] = directions_[i] * hw_states_velocities_[i] * 10 /
        erpm_conversions_[i];
      hw_states_efforts_[i] = directions_[i] * hw_states_efforts_[i] * 0.01 * torque_constants_[i] *
        std::stoi(info_.joints[i].parameters.at("gear_ratio"));
      hw_states_temperatures_[i] = read_data[6];
      if (trq_limits_[i] != 0 && hw_states_efforts_[i] > trq_limits_[i])
      {
        RCLCPP_ERROR(rclcpp::get_logger("CubeMarsSystemHardware"),
          "Joint %lu went over torque limit.", i);
        
        // disable motor
        std::uint8_t data[4] = {0, 0, 0, 0};
        can_.write_message(can_ids_[i] | CURRENT_LOOP << 8, data, 4);
        
        return hardware_interface::return_type::ERROR;
      }
      if (read_only_[i])
      {
        // RCLCPP_INFO(
        //   rclcpp::get_logger("CubeMarsSystemHardware"),
        //   "read states joint %lu: pos %f, spd %f, eff %f, temp %f",
        //   i, hw_states_positions_[i], hw_states_velocities_[i], hw_states_efforts_[i], hw_states_temperatures_[i]);
        RCLCPP_INFO(
          rclcpp::get_logger("CubeMarsSystemHardware"),
          "Joint %lu: pos: %f",
          i, hw_states_positions_[i]);

      }
    }
  }

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type CubeMarsSystemHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  for (std::size_t i = 0; i < info_.joints.size(); i++)
  {
    if (connected_[i] && !read_only_[i])
    {
      switch (control_mode_[i])
      {
        case UNDEFINED:
        {
            // RCLCPP_INFO(
            //   rclcpp::get_logger("CubeMarsSystemHardware"),
            //   "Nothing is using the hardware interface!");
            break;
        }
        case CURRENT_LOOP:
        {
          if (!std::isnan(hw_commands_efforts_[i]))
          {
            std::int32_t current = directions_[i] * hw_commands_efforts_[i] * 1000 /
              torque_constants_[i];
            if (std::abs(current) >= 60000)
            {
              RCLCPP_ERROR(
                rclcpp::get_logger("CubeMarsSystemHardware"),
                "current command is over maximal allowed value of 60000: %d", current);
              return hardware_interface::return_type::ERROR;
            }
            // RCLCPP_INFO(
            //   rclcpp::get_logger("CubeMarsSystemHardware"),
            //   "current command for joint %lu: %d", i, current);

            std::uint8_t data[4];
            data[0] = current >> 24;
            data[1] = current >> 16;
            data[2] = current >> 8;
            data[3] = current;

            can_.write_message(can_ids_[i] | CURRENT_LOOP << 8, data, 4);
          }
          break;
        }
        case SPEED_LOOP:
        {
          if (!std::isnan(hw_commands_velocities_[i]))
          {
            std::int32_t speed = directions_[i] * hw_commands_velocities_[i] *
              erpm_conversions_[i];
            if (std::abs(speed) >= 100000)
            {
              RCLCPP_ERROR(
                rclcpp::get_logger("CubeMarsSystemHardware"),
                "speed command is over maximal allowed value of 100000: %d", speed);
              return hardware_interface::return_type::ERROR;
            }
            // RCLCPP_INFO(
            //   rclcpp::get_logger("CubeMarsSystemHardware"),
            //   "speed command for joint %lu: %d", i, speed);

            std::uint8_t data[4];
            data[0] = speed >> 24;
            data[1] = speed >> 16;
            data[2] = speed >> 8;
            data[3] = speed;

            can_.write_message(can_ids_[i] | SPEED_LOOP << 8, data, 4);
          }
          break;
        }
        case POSITION_LOOP:
        {
          if (!std::isnan(hw_commands_positions_[i]))
          {
            std::int32_t position = directions_[i] * (hw_commands_positions_[i] + enc_offs_[i]) *
              10000 * 180 / M_PI;
            if (std::abs(position) >= 360000000)
            {
              RCLCPP_ERROR(
                rclcpp::get_logger("CubeMarsSystemHardware"),
                "speed command is over maximal allowed value of 360000000: %d", position);
              return hardware_interface::return_type::ERROR;
            }
            // RCLCPP_INFO(
            //   rclcpp::get_logger("CubeMarsSystemHardware"),
            //   "position command for joint %lu: %d", i, position);

            std::uint8_t data[4];
            data[0] = position >> 24;
            data[1] = position >> 16;
            data[2] = position >> 8;
            data[3] = position;

            can_.write_message(can_ids_[i] | POSITION_LOOP << 8, data, 4);
          }
          break;
        case POSITION_SPEED_LOOP:
        {
          if (!std::isnan(hw_commands_positions_[i]))
          {
            std::int32_t position = directions_[i] * (hw_commands_positions_[i] + enc_offs_[i]) *
              10000 * 180 / M_PI;
            std::int16_t vel = limits_[i].first;
            std::int16_t acc = limits_[i].second;
            if (std::abs(position) >= 360000000)
            {
              RCLCPP_ERROR(
                rclcpp::get_logger("CubeMarsSystemHardware"),
                "position command is over maximal allowed value of 360000000: %d", position);
              return hardware_interface::return_type::ERROR;
            }
            // RCLCPP_INFO(
            //   rclcpp::get_logger("CubeMarsSystemHardware"),
            //   "command for joint %lu: pos %d, vel %d, acc %d",
            //   i, position, vel, acc);

            std::uint8_t data[8];
            data[0] = position >> 24;
            data[1] = position >> 16;
            data[2] = position >> 8;
            data[3] = position;
            data[4] = vel >> 8;
            data[5] = vel;
            data[6] = acc >> 8;
            data[7] = acc;

            can_.write_message(can_ids_[i] | POSITION_SPEED_LOOP << 8, data, 8);
          }
          break;
        }
        }
      }
    }
  }

  return hardware_interface::return_type::OK;
}

}  // namespace cubemars_hardware

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
  cubemars_hardware::CubeMarsSystemHardware, hardware_interface::SystemInterface)
