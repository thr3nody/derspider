#ifndef IK_HPP
#define IK_HPP

#include <algorithm>
#include <cmath>

#include "vec2.hpp"

inline Vec2 solve_knee(Vec2 hip, Vec2 foot, double l1, double l2, double side)
{
	const double dx{foot.x - hip.x};
	const double dy{foot.y - hip.y};
	const double d{std::clamp(std::hypot(dx, dy), std::abs(l1 - l2) + 1e-6,
				  l1 + l2 - 1e-6)};
	const double theta{std::atan2(dy, dx)};
	const double alpha{std::acos(std::clamp(
		(l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d), -1.0, 1.0))};
	const double ang{theta + side * alpha};
	return {hip.x + l1 * std::cos(ang), hip.y + l1 * std::sin(ang)};
}

#endif // !IK_HPP
