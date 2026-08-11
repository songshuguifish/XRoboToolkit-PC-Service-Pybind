#include <cassert>
#include <cstdint>

#include "telemetry_v2_cache.hpp"

using pico_telemetry_v2::Cache;
using pico_telemetry_v2::json;

namespace {

json enterprise_payload(std::int64_t timestamp_ns) {
    return {
        {"Controller",
         {
             {"left",
              {
                  {"pose", "1,2,3,0,0,0,1"},
                  {"poseTimeStampNs", timestamp_ns},
              }},
             {"right",
              {
                  {"pose", "4,5,6,0,0,0,1"},
                  {"poseTimeStampNs", timestamp_ns},
              }},
         }},
    };
}

}  // namespace

int main() {
    Cache cache(2);
    assert(cache.update(enterprise_payload(100), 1000, 900));
    assert(cache.update(enterprise_payload(200), 2000, 901));
    assert(cache.update(enterprise_payload(300), 3000, 902));

    const auto latest = cache.frame();
    assert(latest.at("sample_sequence").get<std::uint64_t>() == 3);
    assert(latest.at("host_receive_timestamp_ns").get<std::int64_t>() == 3000);
    assert(latest.at("queue_overflow_count").get<std::uint64_t>() == 1);

    auto stats = cache.queue_stats();
    assert(stats.at("capacity").get<std::size_t>() == 2);
    assert(stats.at("queued_frames").get<std::size_t>() == 2);
    assert(stats.at("overflow_count").get<std::uint64_t>() == 1);
    assert(stats.at("oldest_sequence").get<std::uint64_t>() == 2);
    assert(stats.at("newest_sequence").get<std::uint64_t>() == 3);

    auto first = cache.drain(1);
    assert(first.size() == 1);
    assert(first.front().at("sample_sequence").get<std::uint64_t>() == 2);
    auto remainder = cache.drain(16);
    assert(remainder.size() == 1);
    assert(remainder.front().at("sample_sequence").get<std::uint64_t>() == 3);
    assert(cache.queue_stats().at("queued_frames").get<std::size_t>() == 0);
    return 0;
}
