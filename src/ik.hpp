#ifndef IK_HPP
#define IK_HPP

#include <algorithm>
#include <cmath>
#include <vector>

#include "vec2.hpp"

/*
 * l1 -> hip to knee
 * l2 -> knee to foot
 */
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

inline Vec2 place_at_distance(Vec2 anchor, Vec2 p, double len)
{
	const double dx{p.x - anchor.x};
	const double dy{p.y - anchor.y};
	const double d{std::hypot(dx, dy)};
	if (d < 1e-12) {
		return {anchor.x + len, anchor.y};
	}
	return {anchor.x + dx / d * len, anchor.y + dy / d * len};
}

inline int fabrik(std::vector<Vec2> &joints, const std::vector<double> &lengths,
		  Vec2 target, int max_iteration = 16, double tol = 1e-3)
{
	const std::size_t n{joints.size() - 1};
	const Vec2 root{joints[0]};

	double reach{0.0};
	for (const double l : lengths)
		reach += l;

	if (std::hypot(target.x - root.x, target.y - root.y) >= reach) {
		for (std::size_t i{0}; i < n;
		     ++i) { // unreachable: stretch straight at it
			joints[i + 1] = place_at_distance(joints[i], target,
							  lengths[i]);
		}
		return 0;
	}

	int it{0};
	while (it < max_iteration && std::hypot(joints[n].x - target.x,
						joints[n].y - target.y) > tol) {
		joints[n] = target; // backward pass
		for (std::size_t i{n}; i-- > 0;) { // i = n-1 down to 0
			joints[i] = place_at_distance(joints[i + 1], joints[i],
						      lengths[i]);
		}
		joints[0] = root; // forward pass
		for (std::size_t i{0}; i < n; ++i) {
			joints[i + 1] = place_at_distance(
				joints[i], joints[i + 1], lengths[i]);
		}
		++it;
	}
	return it;
}

inline void enforce_bend(std::vector<Vec2> &joints, double side)
{
	const Vec2 a{joints.front()};
	const Vec2 b{joints.back()};
	const double len{std::hypot(b.x - a.x, b.y - a.y)};
	if (len < 1e-9) {
		return;
	}
	const Vec2 n{-(b.y - a.y) / len,
		     (b.x - a.x) / len}; // unit normal of the root-tip line

	double sum{0.0}; // total signed distance of the interior joints
	for (std::size_t i{1}; i + 1 < joints.size(); ++i) {
		sum += (joints[i].x - a.x) * n.x + (joints[i].y - a.y) * n.y;
	}
	if (sum * side >= 0.0) {
		return; // already on the wanted side
	}
	for (std::size_t i{1}; i + 1 < joints.size(); ++i) {
		const double s{(joints[i].x - a.x) * n.x +
			       (joints[i].y - a.y) * n.y};
		joints[i].x -= 2.0 * s * n.x;
		joints[i].y -= 2.0 * s * n.y;
	}
}

#endif // !IK_HPP
