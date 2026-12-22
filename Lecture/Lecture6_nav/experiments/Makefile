CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -O2

EIGEN_CFLAGS := $(shell pkg-config --cflags eigen3 2>/dev/null || echo -I/usr/include/eigen3)
CPPFLAGS += $(EIGEN_CFLAGS)
ICPLIBS := -lceres -lglog -lpthread

TARGETS := icp_solution pendulum_kf_solution

all: $(TARGETS)

icp_solution: icp_solution.cpp
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< $(ICPLIBS) -o $@

pendulum_kf_solution: pendulum_kf_solution.cpp
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< -o $@

run-icp: icp_solution
	./icp_solution

run-kf: pendulum_kf_solution
	./pendulum_kf_solution

clean:
	rm -f $(TARGETS) icp_results.csv pendulum_kf_log.csv \
		icp_result.png pendulum_kf_result.png

.PHONY: all run-icp run-kf clean
