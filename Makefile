CXX      ?= clang++
CXXFLAGS := -std=c++26 -O2 -Wall -Wextra -Wshadow -MMD -MP

TARGET    := derspider
SRC_DIR   := src
BUILD_DIR := build

SRCS := $(wildcard $(SRC_DIR)/*.cpp)
OBJS := $(SRCS:$(SRC_DIR)/%.cpp=$(BUILD_DIR)/%.o)
DEPS := $(OBJS:.o=.d)

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CXX) $(OBJS) -o $@

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD_DIR):
	mkdir -p $@

run: $(TARGET)
	./$(TARGET)

compdb:
	bear -- $(MAKE) -B

clean:
	rm -rf $(BUILD_DIR) $(TARGET)

fmt:
	clang-format -i $(wildcard $(SRC_DIR)/*.cpp $(SRC_DIR)/*.hpp)

-include $(DEPS)

.PHONY: all run compdb clean fmt
