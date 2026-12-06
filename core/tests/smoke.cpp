#include <array>
#include <span>

#include <Eigen/Core>
#include <gtest/gtest.h>

TEST(Scaffold, FixedSizeEigenWithCpp20) {
    constexpr std::array coordinates{3.0, 4.0};
    const std::span<const double, 2> view{coordinates};
    const Eigen::Map<const Eigen::Vector2d> vector(view.data());

    const bool previous = Eigen::internal::is_malloc_allowed();
    Eigen::internal::set_is_malloc_allowed(false);
    const double length_squared = vector.squaredNorm();
    Eigen::internal::set_is_malloc_allowed(previous);

    EXPECT_DOUBLE_EQ(length_squared, 25.0);
}
