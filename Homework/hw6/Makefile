CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -O2

EIGEN_CFLAGS := $(shell pkg-config --cflags eigen3 2>/dev/null || echo -I/usr/include/eigen3)
CPPFLAGS += $(EIGEN_CFLAGS)
ICPLIBS := -lceres -lglog -lpthread

TARGETS := icp_student pendulum_kf_student

all: $(TARGETS)

icp_student: icp_student.cpp
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< $(ICPLIBS) -o $@

pendulum_kf_student: pendulum_kf_student.cpp
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< -o $@

run-icp: icp_student
	./icp_student

run-kf: pendulum_kf_student
	./pendulum_kf_student

clean:
	rm -f $(TARGETS) icp_results.csv pendulum_kf_log.csv \
		icp_result.png pendulum_kf_result.png

.PHONY: all run-icp run-kf clean
