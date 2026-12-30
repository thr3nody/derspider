#ifndef BODY_HPP
#define BODY_HPP

#include "vec2.hpp"

struct Body {
	Vec2 position{};
	Vec2 velocity{};

	void integrate(Vec2 acceleration, double dt)
	{
		velocity.x += acceleration.x * dt;
		velocity.y += acceleration.y * dt;
		position.x += velocity.x * dt;
		position.y += velocity.y * dt;
	}
};

#endif // !BODY_HPP
