# 编译 bt_demo.cpp 的简易 Makefile，默认使用 ROS 2 Jazzy 自带的 BehaviorTree.CPP。
CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra

# 如果 ROS 安装在别处，可以用 make ROS_PREFIX=/path/to/ros 覆盖。
ROS_PREFIX ?= /opt/ros/jazzy
CPPFLAGS += -I$(ROS_PREFIX)/include
# 加上 rpath，直接运行可执行文件时也能找到 libbehaviortree_cpp.so。
LDFLAGS += -L$(ROS_PREFIX)/lib -Wl,-rpath,$(ROS_PREFIX)/lib
LDLIBS += -lbehaviortree_cpp

TARGET := nav3_bt_demo

all: $(TARGET)

# 只依赖 bt_demo.cpp；源文件改动后重新编译。
$(TARGET): bt_demo.cpp
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< $(LDFLAGS) $(LDLIBS) -o $@

run: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET)

.PHONY: all run clean
