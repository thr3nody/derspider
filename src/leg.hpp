#ifndef LEG_HPP
#define LEG_HPP

#include <algorithm>
#include <cmath>

#include "vec2.hpp"

struct Leg {
	double hip_offset{};
	Vec2 foot{};
	Vec2 from{};
	Vec2 to{};
	double t{};
	bool is_stepping{false};

	void begin_step(Vec2 target)
	{
		from = foot;
		to = target;
		t = 0.0;
		is_stepping = true;
	}

	void advance(double dt, double step_time, double lift)
	{
		t = std::min(1.0, t + dt / step_time);
		foot = {std::lerp(from.x, to.x, t),
			std::lerp(from.y, to.y, t) -
				4.0 * t * (1.0 - t) * lift};
		if (t >= 1.0)
			is_stepping = false;
	}
};

#endif // !LEG_HPP
