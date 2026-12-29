#include <iostream>
#include <chrono>
#include <termios.h>
#include <unistd.h>
#include <thread>
#include <cmath>
#include <sys/ioctl.h>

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

int main()
{
	winsize ws{};
	if (ioctl(STDOUT_FILENO, TIOCGWINSZ, &ws) != 0 || ws.ws_col == 0) {
		ws.ws_col = 80;
		ws.ws_row = 24;
	}
	Canvas cv{ws.ws_col, ws.ws_row - 1};

	Terminal term;
	cv.line(0, 0, cv.w - 1, 0);
	cv.line(cv.w - 1, 0, cv.w - 1, cv.h - 1);
	cv.line(cv.w - 1, cv.h - 1, 0, cv.h - 1);
	cv.line(0, cv.h - 1, 0, 0);
	cv.line(0, 0, cv.w - 1, cv.h - 1);
	cv.line(0, cv.h - 1, cv.w - 1, 0);
	Terminal::emit(cv.render());
	std::this_thread::sleep_for(std::chrono::seconds{3});
}
