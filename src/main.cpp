#include <chrono>
#include <unistd.h>
#include <thread>
#include <cmath>
#include <sys/ioctl.h>
#include <csignal>

#include "terminal.hpp"
#include "vec2.hpp"
#include "canvas.hpp"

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

	Vec2 body{0.0, base};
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

		body.x += dir * speed * dt; // update

		// draw/render
		cv.clear();
		const double cam{body.x - cv.w / 2.0};
		for (int sx{0}; sx < cv.w; ++sx) {
			cv.dot(sx, static_cast<int>(std::lround(
					   ground(sx + cam, base))));
		}
		const double bx{body.x - cam};
		const double by{ground(body.x, base) - 6.0};
		cv.line(Vec2{bx - 4.0, by}, Vec2{bx + 4.0, by});

		Terminal::emit(cv.render() + "a/d walk  s stop  q quit");

		next += tick;
		std::this_thread::sleep_until(next);
	}
}
