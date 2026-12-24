# 编译本目录的 BT.CPP 示例，默认使用 ROS 2 Jazzy 自带的 BehaviorTree.CPP。
CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra

# 如果 ROS 安装在别处，可以用 make ROS_PREFIX=/path/to/ros 覆盖。
ROS_PREFIX ?= /opt/ros/jazzy
CPPFLAGS += -I$(ROS_PREFIX)/include
# 加上 rpath，直接运行可执行文件时也能找到 libbehaviortree_cpp.so。
LDFLAGS += -L$(ROS_PREFIX)/lib -Wl,-rpath,$(ROS_PREFIX)/lib
LDLIBS += -lbehaviortree_cpp

TARGETS := nav3_bt_demo

all: $(TARGETS)

nav3_bt_demo: bt_demo.cpp
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< $(LDFLAGS) $(LDLIBS) -o $@

run: nav3_bt_demo
	./nav3_bt_demo

clean:
	rm -f $(TARGETS)

.PHONY: all run clean
