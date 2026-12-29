#include <iostream>
#include <chrono>
#include <termios.h>
#include <unistd.h>
#include <thread>
#include <cmath>
#include <sys/ioctl.h>
#include <csignal>

struct Terminal {
	termios saved{};
	static void emit(std::string const &s)
	{
		[[maybe_unused]]
		auto const r{::write(STDOUT_FILENO, s.data(), s.size())};
	}

	Terminal()
	{
		tcgetattr(STDIN_FILENO, &saved);
		termios raw{saved};
		raw.c_lflag &= ~static_cast<tcflag_t>(ICANON | ECHO);
		raw.c_cc[VMIN] = 0;
		raw.c_cc[VTIME] = 0;
		tcsetattr(STDIN_FILENO, TCSANOW, &raw);
		emit("\x1b[?1049h\x1b[?25l");
	}

	~Terminal()
	{
		emit("\x1b[?25h\x1b[?1049l");
		tcsetattr(STDIN_FILENO, TCSANOW, &saved);
	}
};

struct Vec2 {
	double x{};
	double y{};
};

struct Canvas {
	int cols{};
	int rows{};
	int w{}; // width in dots
	int h{}; // height in dots
	std::vector<std::uint8_t> cells;

	Canvas(int c, int r)
		: cols{c}
		, rows{r}
		, w{c * 2}
		, h{r * 4}
		, cells(static_cast<size_t>(c * r), 0)
	{
	}

	void clear()
	{
		std::fill(cells.begin(), cells.end(), uint8_t{0});
	}

	void dot(int x, int y)
	{
		static constexpr uint8_t bit[2][4]{{0x01, 0x02, 0x04, 0x40},
						   {0x08, 0x10, 0x20, 0x80}};

		if (x < 0 || y < 0 || x >= w || y >= h)
			return;

		const size_t i{static_cast<size_t>((y / 4) * cols + (x / 2))};
		cells[i] |= bit[x % 2][y % 4];
	}

	void line(int x0, int y0, int x1, int y1)
	{
		const int dx{abs(x1 - x0)};
		const int dy{-abs(y1 - y0)};
		const int sx{x0 < x1 ? 1 : -1};
		const int sy{y0 < y1 ? 1 : -1};
		int err{dx + dy};

		while (true) {
			dot(x0, y0);
			if (x0 == x1 && y0 == y1)
				break;
			const int e2{2 * err};
			if (e2 >= dy) {
				err += dy;
				x0 += sx;
			}
			if (e2 <= dx) {
				err += dx;
				y0 += sy;
			}
		}
	}

	void line(Vec2 a, Vec2 b)
	{
		line(static_cast<int>(std::lround(a.x)),
		     static_cast<int>(std::lround(a.y)),
		     static_cast<int>(std::lround(b.x)),
		     static_cast<int>(std::lround(b.y)));
	}

	const std::string render()
	{
		std::string out{"\x1b[H"};
		for (int r{0}; r < rows; ++r) {
			for (int c{0}; c < cols; ++c) {
				unsigned const cp{0x2800u +
						  cells[static_cast<size_t>(
							  r * cols + c)]};
				out += static_cast<char>(0xE0 | (cp >> 12));
				out += static_cast<char>(0x80 |
							 ((cp >> 6) & 0x3F));
				out += static_cast<char>(0x80 | (cp & 0x3F));
			}
			out += "\r\n";
		}

		return out;
	}
};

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
