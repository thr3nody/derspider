#include <iostream>
#include <chrono>
#include <termios.h>
#include <unistd.h>
#include <thread>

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

int main()
{
	Terminal term;
	Terminal::emit("Hello ladies.");
	std::this_thread::sleep_for(std::chrono::seconds(3));
}
