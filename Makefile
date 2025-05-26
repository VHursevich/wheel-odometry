CXXFLAGS = -Wall -Wextra -pedantic -std=c++17 -O2

odometer: odometer.cpp calibration.hpp encoder.hpp odometry.hpp
	$(CXX) $(CXXFLAGS) $< -o $@

check: test.cpp odometry.hpp
	$(CXX) $(CXXFLAGS) $< -o $@

drive-tests: test_drive.cpp calibration.hpp encoder.hpp odometry.hpp
	$(CXX) $(CXXFLAGS) $< -o $@

.PHONY: test demo
demo: odometer
	python3 compare.py

test: check drive-tests odometer
	./check
	./drive-tests
	python3 -m unittest -v
