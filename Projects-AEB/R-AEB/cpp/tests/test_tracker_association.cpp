#include <gtest/gtest.h>

#include "track/track_impl.hpp"

namespace {

cv::Mat make_detection(
    float x,
    float y,
    float score,
    float length,
    float width,
    float angle = 0.0f,
    float class_id = 1.0f
) {
    return (cv::Mat_<float>(1, 9) << x, y, 0.8f, length, width, 1.6f, score, class_id, angle);
}

TEST(CuboidTrackerAssociationTest, RejectsLowConfidenceDetectionBeyondInnovationLimit) {
    cuboid_tracker_impl::CuboidTracker tracker;
    constexpr float previous_x = 6.40117f;
    constexpr float previous_y = -5.74816f;

    tracker.update_and_estimate(1000, make_detection(previous_x, previous_y, 0.8f, 1.33f, 0.86f));
    auto second = tracker.update_and_estimate(1067, make_detection(previous_x, previous_y, 0.8f, 1.33f, 0.86f));
    const cv::Mat& second_track_info = std::get<0>(second);
    ASSERT_EQ(second_track_info.rows, 1);
    const int track_id = second_track_info.at<int>(0, 0);

    auto third = tracker.update_and_estimate(
        1134,
        make_detection(4.72689f, -3.41443f, 0.313183f, 2.49833f, 0.820583f)
    );
    const cv::Mat& third_track_info = std::get<0>(third);
    ASSERT_EQ(third_track_info.rows, 1);
    EXPECT_EQ(third_track_info.at<int>(0, 0), track_id);
    EXPECT_EQ(third_track_info.at<int>(0, 1), cuboid_tracker_impl::TRACK_LOST);
    EXPECT_EQ(third_track_info.at<int>(0, 3), -1);
}

TEST(CuboidTrackerAssociationTest, OmitsCarPredictionsButKeepsBicyclePredictions) {
    cuboid_tracker_impl::CuboidTracker tracker;
    const cv::Mat detections = (cv::Mat_<float>(2, 9) <<
        4.0f, 0.0f, 0.8f, 3.8f, 1.8f, 1.5f, 0.8f, 2.0f, 0.0f,
        8.0f, 0.0f, 0.8f, 1.8f, 0.7f, 1.5f, 0.8f, 1.0f, 0.0f);

    for (int frame = 0; frame < 12; ++frame) {
        tracker.update_and_estimate(1000 + frame * 67, detections);
    }

    auto result = tracker.update_and_estimate(1000 + 12 * 67, cv::Mat(0, 9, CV_32F));
    const cv::Mat& track_info = std::get<0>(result);
    const cv::Mat& tracked_cuboids = std::get<2>(result);
    ASSERT_EQ(track_info.rows, 1);
    ASSERT_EQ(tracked_cuboids.rows, 1);
    EXPECT_EQ(tracked_cuboids.at<float>(0, 7), 1.0f);
    EXPECT_EQ(track_info.at<int>(0, 3), -1);
}

TEST(CuboidTrackerAssociationTest, SmoothsAnglesAcrossWrapBoundary) {
    cuboid_tracker_impl::CuboidTracker tracker;
    constexpr float first_angle = 3.0f;
    constexpr float second_angle = -3.0f;

    tracker.update_and_estimate(1000, make_detection(4.0f, 0.0f, 0.8f, 3.8f, 1.8f, first_angle));
    auto result = tracker.update_and_estimate(
        1067,
        make_detection(4.0f, 0.0f, 0.8f, 3.8f, 1.8f, second_angle)
    );

    const cv::Mat& tracked_cuboids_raw = std::get<1>(result);
    const cv::Mat& tracked_cuboids = std::get<2>(result);
    ASSERT_EQ(tracked_cuboids.rows, 1);
    EXPECT_FLOAT_EQ(tracked_cuboids_raw.at<float>(0, 8), second_angle);
    EXPECT_GT(std::abs(tracked_cuboids.at<float>(0, 8)), 3.0f);
    EXPECT_NEAR(
        tracked_cuboids.at<float>(0, 8),
        first_angle + 0.30f * std::atan2(std::sin(second_angle - first_angle), std::cos(second_angle - first_angle)),
        1e-4f
    );
}

TEST(CuboidTrackerAssociationTest, RejectsAssociationWhenAngleChangesByAtLeastOneRadian) {
    cuboid_tracker_impl::CuboidTracker tracker;
    constexpr float first_angle = 2.08217f;
    constexpr float changed_angle = 0.386191f;

    tracker.update_and_estimate(1000, make_detection(4.0f, 0.0f, 0.8f, 3.8f, 1.8f, first_angle, 2.0f));
    auto second = tracker.update_and_estimate(
        1067,
        make_detection(4.0f, 0.0f, 0.8f, 3.8f, 1.8f, first_angle, 2.0f)
    );
    const cv::Mat& second_track_info = std::get<0>(second);
    ASSERT_EQ(second_track_info.rows, 1);
    const int original_track_id = second_track_info.at<int>(0, 0);

    auto third = tracker.update_and_estimate(
        1134,
        make_detection(4.0f, 0.0f, 0.8f, 3.8f, 1.8f, changed_angle, 2.0f)
    );
    const cv::Mat& third_track_info = std::get<0>(third);
    ASSERT_EQ(third_track_info.rows, 1);
    EXPECT_NE(third_track_info.at<int>(0, 0), original_track_id);
    EXPECT_EQ(third_track_info.at<int>(0, 1), cuboid_tracker_impl::TRACK_NEW);
    EXPECT_GE(third_track_info.at<int>(0, 3), 0);
}

TEST(CuboidTrackerAssociationTest, RejectsVehicleAssociationWhenLengthOrWidthFallsBelowHalf) {
    for (const float class_id : {1.0f, 2.0f}) {
        cuboid_tracker_impl::CuboidTracker tracker;
        tracker.update_and_estimate(1000, make_detection(4.0f, 0.0f, 0.8f, 3.8f, 1.8f, 0.0f, class_id));
        auto second = tracker.update_and_estimate(
            1067,
            make_detection(4.0f, 0.0f, 0.8f, 3.8f, 1.8f, 0.0f, class_id)
        );
        const cv::Mat& second_track_info = std::get<0>(second);
        ASSERT_EQ(second_track_info.rows, 1);
        const int original_track_id = second_track_info.at<int>(0, 0);

        auto third = tracker.update_and_estimate(
            1134,
            make_detection(4.0f, 0.0f, 0.8f, 1.8f, 0.8f, 0.0f, class_id)
        );
        const cv::Mat& third_track_info = std::get<0>(third);
        ASSERT_EQ(third_track_info.rows, 1);
        EXPECT_NE(third_track_info.at<int>(0, 0), original_track_id);
        EXPECT_EQ(third_track_info.at<int>(0, 1), cuboid_tracker_impl::TRACK_NEW);
        EXPECT_GE(third_track_info.at<int>(0, 3), 0);
    }
}

}  // namespace
