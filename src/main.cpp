#include <chrono>
#include <unistd.h>
#include <thread>
#include <cmath>
#include <sys/ioctl.h>
#include <csignal>
#include <vector>

#include "terminal.hpp"
#include "vec2.hpp"
#include "canvas.hpp"
#include "ik.hpp"
#include "leg.hpp"
#include "body.hpp"

namespace
{
volatile std::sig_atomic_t g_quit{0};

void on_signal(int)
{
	g_quit = 1;
}

double ground(double x, double base)
{
	return base + 7 * std::sin(x * 0.045) + 3.5 * std::sin(x * 0.13 + 1.7) +
	       1.5 * std::sin(x * 0.31 + 0.4);
}
} // namespace

int main()
{
	winsize ws{};
	if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) != 0 || ws.ws_col == 0) {
		ws.ws_col = 80;
		ws.ws_row = 24;
	}
	Canvas cv{ws.ws_col, ws.ws_row - 1};

	std::signal(SIGINT, on_signal);
	std::signal(SIGTERM, on_signal);
	Terminal term;

	constexpr double dt{1.0 / 60.0};
	constexpr double speed{40.0}; // measured in dots per second
	const double base{cv.h * 0.72};

	constexpr double l1{14.0};
	constexpr double l2{14.0};
	constexpr double rest_height{20.0};
	constexpr double stride{9.0};
	constexpr double step_time{0.18};
	constexpr double step_lift{8.0};
	constexpr double lead{6.0};

	std::vector<Leg> legs;
	for (const double off : {-21.0, -7.0, 7.0, 21.0}) {
		legs.push_back(Leg{off, Vec2{off, ground(off, base)}});
	}

	Body body{};
	body.position = Vec2{0.0, base - rest_height};
	double floor_y{body.position.y};
	bool grounded{false};

	constexpr double gravity{300.0};
	constexpr double move_rate{10.0};
	constexpr double jump_speed{120.0};

	double dir{0.0};

	auto next{std::chrono::steady_clock::now()};
	const auto tick{
		std::chrono::duration_cast<std::chrono::steady_clock::duration>(
			std::chrono::duration<double>{dt})};

	while (g_quit == 0) {
		// input stuff
		char buf[16];
		ssize_t n{0};
		while ((n = ::read(STDIN_FILENO, buf, sizeof buf)) > 0) {
			for (ssize_t i{0}; i < n; ++i) {
				switch (buf[i]) {
				case 'w':
					// lompat coy
					body.velocity.y = -jump_speed;
					break;
				case 'a':
					dir = -1.0; // move left
					break;
				case 'd':
					dir = 1.0; // move right
					break;
				case 's':
					dir = 0.0; // stop
					break;
				case 'q':
					g_quit = 1; // exit
					break;
				default:
					break;
				}
			}
		}

		const double ax{move_rate * (dir * speed - body.velocity.x)};
		body.integrate(Vec2{ax, gravity}, dt);

		for (std::size_t i{0}; i < legs.size(); ++i) {
			Leg &l{legs[i]};
			const double rest_x{body.position.x + l.hip_offset +
					    dir * lead};
			if (l.is_stepping)
				l.advance(dt, step_time, step_lift);
			else if (std::abs(l.foot.x - rest_x) > stride) {
				const bool left_ok{i == 0 ||
						   !legs[i - 1].is_stepping};
				const bool right_ok{i + 1 == legs.size() ||
						    !legs[i + 1].is_stepping};
				if (left_ok && right_ok)
					l.begin_step(
						{rest_x, ground(rest_x, base)});
			}
		}

		double mean_y{0.0};
		for (const Leg &l : legs)
			mean_y += l.foot.y;
		mean_y /= static_cast<double>(legs.size());
		floor_y += (mean_y - rest_height - floor_y) *
			   (1.0 - std::exp(-10 * dt));
		grounded = body.position.y >= floor_y;
		if (grounded) {
			body.position.y = floor_y;
			if (body.velocity.y > 0) {
				body.velocity.y = 0;
			}
		}

		// draw/render
		cv.clear();
		const double cam{body.position.x - cv.w / 2.0};
		for (int sx{0}; sx < cv.w; ++sx) {
			cv.dot(sx, static_cast<int>(std::lround(
					   ground(sx + cam, base))));
		}
		const double first{body.position.x + legs.front().hip_offset -
				   4.0 - cam};
		const double last{body.position.x + legs.back().hip_offset +
				  4.0 - cam};
		cv.line(Vec2{first, body.position.y},
			Vec2{last, body.position.y});
		cv.line(Vec2{first, body.position.y + 1.0},
			Vec2{last, body.position.y + 1.0});

		for (const Leg &l : legs) {
			const Vec2 hip{body.position.x + l.hip_offset - cam,
				       body.position.y};
			const Vec2 foot{l.foot.x - cam, l.foot.y};
			const Vec2 knee{
				solve_knee(hip, foot, l1, l2,
					   l.hip_offset < 0.0 ? 1.0 : -1.0)};
			cv.line(hip, knee);
			cv.line(knee, foot);
		}

		Terminal::emit(cv.render() +
			       "a/d walk, w jump,  s stop,  q quit");

		next += tick;
		std::this_thread::sleep_until(next);
	}
}
