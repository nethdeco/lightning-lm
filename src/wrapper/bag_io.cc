//
// Created by xiang on 23-12-14.
//

#include "bag_io.h"

#include <glog/logging.h>
#include <chrono>
#include <filesystem>
#include <thread>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>

namespace lightning {

void RosbagIO::Go(int sleep_usec) {
    std::filesystem::path p(bag_file_);
    rosbag2_cpp::Reader reader(std::make_unique<rosbag2_cpp::readers::SequentialReader>());
    rosbag2_cpp::ConverterOptions cv_options{"cdr", "cdr"};
    reader.open({bag_file_, "sqlite3"}, cv_options);

    // Playback pacing: wall-clock time and bag time of the first message.
    using Clock = std::chrono::steady_clock;
    Clock::time_point wall_start;
    int64_t bag_start_ns = -1;

    while (reader.has_next()) {
        auto msg = reader.read_next();

        // With a playback rate set, wait until this message is due:
        // (bag time since first message) / rate must have passed on the wall clock.
        if (playback_rate_ > 0) {
            const int64_t bag_ns = msg->time_stamp;  // recorded receive time, ns
            if (bag_start_ns < 0) {
                bag_start_ns = bag_ns;
                wall_start = Clock::now();
            }

            const auto due = wall_start + std::chrono::nanoseconds(
                                              static_cast<int64_t>((bag_ns - bag_start_ns) / playback_rate_));
            std::this_thread::sleep_until(due);
        }

        auto iter = process_func_.find(msg->topic_name);
        if (iter != process_func_.end()) {
            iter->second(msg);
        }

        if (sleep_usec > 0) {
            usleep(sleep_usec);
        }

        if (lightning::debug::flg_exit) {
            return;
        }
    }

    LOG(INFO) << "bag " << bag_file_ << " finished.";
}

}  // namespace lightning