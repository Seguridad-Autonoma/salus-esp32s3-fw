// PPM parsing adapted from ESP32_SALUS@037c1ed fs_ia6.cpp.
#include "salus_rc.hpp"
#include <algorithm>
#include <cmath>
namespace salus {
static bool isMarkerSegment(uint8_t level, uint16_t duration, uint8_t marker) {
  return level == marker && duration >= 100 && duration <= 500;
}
PpmFrame parsePpm(const PpmSymbol *items, size_t itemCount,
                  uint8_t markerLevel) {
  PpmFrame bestFrame;
  if (!items || itemCount > 96)
    return bestFrame;
  std::array<uint16_t, 12> currentChannels{};
  uint8_t currentCount = 0;
  bool haveMarker = false;
  uint32_t markerToMarkerUs = 0;

  for (size_t i = 0; i < itemCount; ++i) {
    const PpmSymbol &item = items[i];
    const uint8_t levels[2] = {
        static_cast<uint8_t>(item.level0),
        static_cast<uint8_t>(item.level1),
    };
    const uint16_t durations[2] = {
        static_cast<uint16_t>(item.duration0),
        static_cast<uint16_t>(item.duration1),
    };

    for (uint8_t part = 0; part < 2; ++part) {
      const uint16_t durationUs = durations[part];
      if (durationUs == 0) {
        continue;
      }

      const uint8_t level = levels[part];
      if (isMarkerSegment(level, durationUs, markerLevel)) {
        if (haveMarker) {
          const uint32_t intervalUs = markerToMarkerUs;
          if (intervalUs >= 2700) {
            if (currentCount >= 4 && currentCount > bestFrame.channelCount) {
              bestFrame.valid = true;
              bestFrame.channelCount = currentCount;
              bestFrame.channels = currentChannels;
            }
            currentCount = 0;
          } else if (intervalUs >= 900 && intervalUs <= 2100) {
            if (currentCount < 12) {
              currentChannels[currentCount++] =
                  static_cast<uint16_t>(intervalUs);
            }
          } else {
            currentCount = 0;
          }
        }

        markerToMarkerUs = durationUs;
        haveMarker = true;
      } else if (haveMarker) {
        markerToMarkerUs += durationUs;
      }
    }
  }

  if (currentCount >= 4 && currentCount > bestFrame.channelCount) {
    bestFrame.valid = true;
    bestFrame.channelCount = currentCount;
    bestFrame.channels = currentChannels;
  }

  return bestFrame;
}

int ppmToPercent(uint32_t us) {
  // Arduino map uses signed integer division (truncation towards zero).
  const int pulse = std::clamp<uint32_t>(us, 950, 2050);
  return std::clamp((pulse - 1000) * 200 / 1000 - 100, -100, 100);
}
void PpmDecoder::resetTrust(bool polarity) {
  state_.trusted_frames = 0;
  state_.input.valid = false;
  if (polarity) {
    state_.polarity_locked = false;
    state_.marker_level = 0;
  }
}
bool PpmDecoder::consume(const PpmSymbol *symbols, size_t count,
                         uint64_t stamp) {
  ++state_.raw_bursts;
  state_.last_raw_us = stamp;
  if (!symbols || count == 0 || count > 96 ||
      (state_.last_frame_us && stamp < state_.last_frame_us)) {
    ++state_.decode_failures;
    resetTrust();
    return false;
  }
  if (state_.last_frame_us && stamp - state_.last_frame_us > 75000)
    resetTrust();
  auto low = parsePpm(symbols, count, 0), high = parsePpm(symbols, count, 1);
  PpmFrame chosen;
  uint8_t marker = state_.marker_level;
  if (state_.polarity_locked) {
    chosen = marker ? high : low;
    if (!chosen.valid) {
      marker ^= 1;
      chosen = marker ? high : low;
    }
  } else if (low.valid &&
             (!high.valid || low.channelCount >= high.channelCount)) {
    marker = 0;
    chosen = low;
  } else {
    marker = 1;
    chosen = high;
  }
  if (chosen.valid) {
    state_.polarity_locked = true;
    state_.marker_level = marker;
  }
  if (!chosen.valid || chosen.channelCount < 8) {
    ++state_.decode_failures;
    resetTrust();
    return false;
  }
  state_.channels = chosen.channels;
  state_.channel_count = chosen.channelCount;
  state_.last_frame_us = stamp;
  state_.trusted_frames = std::min<int>(3, state_.trusted_frames + 1);
  ++state_.decoded_frames;
  return true;
}
RcSnapshot PpmDecoder::snapshot(uint64_t now) {
  if (!state_.last_frame_us || now < state_.last_frame_us ||
      now - state_.last_frame_us > 75000)
    resetTrust();
  auto s = state_;
  s.input.timestamp_us = s.last_frame_us;
  s.input.valid = s.last_frame_us && s.trusted_frames >= 3 &&
                  now >= s.last_frame_us && now - s.last_frame_us <= 75000;
  if (s.input.valid) {
    s.input.steer = ppmToPercent(s.channels[0]);
    s.input.throttle = ppmToPercent(s.channels[1]);
    s.input.reverse_switch = ppmToPercent(s.channels[4]);
    s.input.safety_switch = ppmToPercent(s.channels[5]);
  }
  return s;
}
} // namespace salus
