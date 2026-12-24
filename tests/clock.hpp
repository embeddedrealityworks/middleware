#pragma once

// The timers behind hal::wait, on a clock that stands still: the test devices
// complete at once.
#include <hal/time.hpp>

#include <async/schedulers/timer_manager.hpp>

struct still_clock : erworks::hal::clock_base {
  [[nodiscard]] static auto now() -> erworks::hal::milliseconds {
    return {};
  }
};

template <>
inline auto async::injected_timer_manager<> =
  async::generic_timer_manager<erworks::hal::tick_timer<still_clock>>{};
