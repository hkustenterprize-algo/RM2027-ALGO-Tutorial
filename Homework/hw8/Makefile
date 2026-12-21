# 编译课后作业的 BT.CPP 决策树学生版，默认使用 ROS 2 Jazzy 自带的 BehaviorTree.CPP。
CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra

# 如果 ROS 安装在别处，可以用 make ROS_PREFIX=/path/to/ros 覆盖。
ROS_PREFIX ?= /opt/ros/jazzy
CPPFLAGS += -I$(ROS_PREFIX)/include
LDFLAGS += -L$(ROS_PREFIX)/lib -Wl,-rpath,$(ROS_PREFIX)/lib
LDLIBS += -lbehaviortree_cpp

TARGETS := nav3_decision_student

all: $(TARGETS)

nav3_decision_student: decision_student.cpp
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< $(LDFLAGS) $(LDLIBS) -o $@

run: nav3_decision_student
	./nav3_decision_student

clean:
	rm -f $(TARGETS)

.PHONY: all run clean
