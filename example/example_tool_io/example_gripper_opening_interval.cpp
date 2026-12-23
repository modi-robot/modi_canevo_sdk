/**
 * @file
 * @brief 直接通过 CanEvo SDK 比较 EG2 夹爪切换开度目标的指令间隔。
 * @details 每轮从全开发送 29%，按指定间隔发送 100%，记录应答和实际开度。
 *          passive 模式只订阅已有的状态应答，由现有控制进程查询状态。
 */

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <string_view>
#include <thread>

#include "modi_tool_io_canevo.h"

int main(int argc, char** argv) {
  if (argc == 2 && std::string_view(argv[1]) == "--help") {
    std::cout
        << "用法：example_gripper_opening_interval CAN接口 工具板节点 夹爪地址 "
           "间隔ms 轮数 [passive]\n"
        << "示例：example_gripper_opening_interval can1 41 1 50 3 passive\n"
        << "passive 复用外部状态查询。独占夹爪通信时可省略该参数。\n";
    return 0;
  }
  if (argc < 6 || argc > 7 ||
      (argc == 7 && std::string_view(argv[6]) != "passive")) {
    std::cerr << "参数错误，请用 --help 查看用法。\n";
    return 2;
  }

  std::array<int, 4> options{};
  for (std::size_t i = 0; i < options.size(); ++i) {
    const std::string_view value(argv[i + 2]);
    const auto result =
        std::from_chars(value.data(), value.data() + value.size(), options[i]);
    if (result.ec != std::errc{} || result.ptr != value.data() + value.size()) {
      std::cerr << "参数必须为整数。\n";
      return 2;
    }
  }
  const auto [tool_node, device_id, gap_ms, rounds] = options;
  if (tool_node < 1 || tool_node > 62 || device_id < 1 || device_id > 254 ||
      gap_ms < 5 || gap_ms > 1000 || rounds < 1 || rounds > 20) {
    std::cerr << "工具板节点须为 1~62，夹爪地址 1~254，间隔 5~1000 ms，轮数 1~20。\n";
    return 2;
  }
  const bool passive = argc == 7;
  const auto address = static_cast<std::uint8_t>(device_id);

  modi_bus_canevo bus;
  TaskConfig config;
  config.cpu_affinity = -1;
  config.sched_policy = SCHED_OTHER;
  config.sched_priority = 0;
  int ret = bus.Open(argv[1], config);
  if (ret != 0) {
    std::cerr << "打开 CAN 失败，返回码 " << ret << '\n';
    return 1;
  }
  modi_tool_io_canevo tool;
  ret = tool.NrtInit(bus, static_cast<std::uint8_t>(tool_node));
  if (ret != 0) {
    std::cerr << "绑定工具板失败，返回码 " << ret << '\n';
    return 1;
  }

  constexpr std::uint8_t kSetOpening = 0x54;
  constexpr std::uint8_t kReadState = 0x41;
  constexpr int kClosingTarget = 290;
  constexpr int kOpenTarget = 1000;
  using Clock = std::chrono::steady_clock;
  using namespace std::chrono_literals;

  const std::array<std::uint8_t, 6> query{
      0xeb, 0x90, address, 1, kReadState,
      static_cast<std::uint8_t>(address + 1 + kReadState)};
  std::uint32_t last_sequence = 0;
  int failed_rounds = 0;
  bool restore_required = false;

  // 阶段 0 等待全开，阶段 1 依次发闭合和全开，阶段 2 观察实际反馈。
  for (int round = 0; round <= rounds; ++round) {
    if (round == rounds && !restore_required) break;
    int phase = 0;
    int low_opening = -1;
    int opening = -1;
    int status = 0;
    int close_acks = 0;
    int open_acks = 0;
    int open_from_rest_acks = 0;
    bool baseline_requested = false;
    bool finished = false;
    auto next_query = Clock::now();
    auto next_send = Clock::now();
    auto deadline = Clock::now() + 4s;
    Clock::time_point last_state{};
    Clock::time_point close_sent{};
    Clock::time_point open_sent{};

    while (Clock::now() < deadline) {
      std::array<std::uint8_t, 60> response{};
      std::size_t size = 0;
      std::uint32_t sequence = 0;
      ret = tool.RtReceiveToolRs485(response.data(), response.size(), size, &sequence);
      const auto now = Clock::now();
      if (ret == 0 && sequence != last_sequence) {
        last_sequence = sequence;
        if (size >= 6 && response[0] == 0xee && response[1] == 0x16 &&
            response[2] == address && static_cast<std::size_t>(response[3]) + 5 == size) {
          std::uint8_t checksum = 0;
          for (std::size_t i = 2; i + 1 < size; ++i) checksum += response[i];
          if (checksum == response[size - 1]) {
            if (response[4] == kReadState && size == 13) {
              if (response[6] != 0) {
                std::cerr << "夹爪故障码 " << static_cast<int>(response[6]) << '\n';
                return 1;
              }
              status = response[5];
              opening = response[8] | (response[9] << 8);
              last_state = now;
              if (phase == 2 && opening <= 1020)
                low_opening = low_opening < 0 ? opening : std::min(low_opening, opening);
            } else if (response[4] == kSetOpening && size == 7) {
              if (response[5] != 1) {
                std::cerr << "设备拒绝开度指令，应答 " << static_cast<int>(response[5]) << '\n';
                return 1;
              }
              if (phase == 0) ++open_from_rest_acks;
              if (phase == 1 && close_sent != Clock::time_point{}) ++close_acks;
              if (phase == 2) ++open_acks;
            }
          }
        }
      } else if (ret != 0 && ret != static_cast<int>(CanEvoError::kPdoTimeout)) {
        std::cerr << "接收失败，返回码 " << ret << '\n';
        return 1;
      }

      int target = 0;
      if (phase == 0 && last_state != Clock::time_point{} && now - last_state < 100ms) {
        if (opening >= 990 && opening <= 1010 && status == 1) {
          restore_required = false;
          if (round == rounds) { finished = true; break; }
          phase = 1;
          next_send = now + 12ms;
        } else if (!baseline_requested && opening >= 0 && opening <= 1020 &&
                   status >= 1 && status <= 3) {
          target = kOpenTarget;
          baseline_requested = true;
        }
      } else if (phase == 1 && now >= next_send) {
        target = close_sent == Clock::time_point{} ? kClosingTarget : kOpenTarget;
      } else if (phase == 2 && now - open_sent >= 1800ms) {
        const bool valid = now - last_state < 150ms && last_state > open_sent &&
                           close_acks == 1 && open_acks == 1;
        const bool arrived = valid && opening >= 990 && opening <= 1010 && status == 1;
        if (!arrived) ++failed_rounds;
        restore_required = !arrived;
        const auto gap_us =
            std::chrono::duration_cast<std::chrono::microseconds>(open_sent - close_sent);
        std::cout << "轮次=" << round + 1 << " 实际发送间隔ms=" << std::fixed
                  << std::setprecision(3) << gap_us.count() / 1000.0
                  << " 闭合应答=" << close_acks << " 全开应答=" << open_acks
                  << " 最小反馈=" << low_opening << " 最终开度=" << opening
                  << " 运行状态=" << status
                  << " 结果=" << (arrived ? "到位" : valid ? "未到位" : "回包不完整")
                  << std::endl;
        finished = true;
        break;
      }
      if (target != 0) {
        const auto low = static_cast<std::uint8_t>(target);
        const auto high = static_cast<std::uint8_t>(target >> 8);
        const std::array<std::uint8_t, 8> request{
            0xeb, 0x90, address, 3, kSetOpening, low, high,
            static_cast<std::uint8_t>(address + 3 + kSetOpening + low + high)};
        const auto sent_at = Clock::now();
        ret = tool.RtSendToolRs485(request.data(), request.size());
        if (ret != 0) {
          std::cerr << "发送失败，返回码 " << ret << '\n';
          return 1;
        }
        if (target == kClosingTarget) {
          close_sent = sent_at;
          next_send = sent_at + std::chrono::milliseconds(gap_ms);
        } else if (phase == 1) {
          open_sent = sent_at;
          deadline = sent_at + 2s;
          phase = 2;
        }
        next_query = sent_at + 10ms;
      } else if (!passive && now >= next_query &&
                 (phase != 1 || next_send - now >= 5ms)) {
        ret = tool.RtSendToolRs485(query.data(), query.size());
        if (ret != 0) {
          std::cerr << "状态查询发送失败，返回码 " << ret << '\n';
          return 1;
        }
        next_query = now + 50ms;
      }
      std::this_thread::sleep_for(250us);
    }
    if (!finished) {
      std::cerr << "未收到有效全开状态，原始开度 " << opening
                << "，全开指令应答数 " << open_from_rest_acks << '\n';
      return 1;
    }
    std::this_thread::sleep_for(150ms);
  }
  std::cout << "汇总 间隔ms=" << gap_ms << " 到位=" << rounds - failed_rounds
            << '/' << rounds << '\n';
  return failed_rounds == 0 ? 0 : 3;
}
