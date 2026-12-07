#!/usr/bin/env bash
set -euo pipefail
repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
test_build_dir="$(mktemp -d)"
trap 'rm -rf -- "$test_build_dir"' EXIT
cd -- "$repo_dir"
"${CXX:-g++}" -std=c++11 -Wall -Wextra -Werror -Itests/fakes -Imain tests/logger_test.cpp main/logger.cpp -o "$test_build_dir/logger"
"$test_build_dir/logger"
"${CXX:-g++}" -std=c++11 -Wall -Wextra -Werror -Itests/fakes -Imain tests/ultrasonic_test.cpp main/ultrasonic.cpp -o "$test_build_dir/ultrasonic"
"$test_build_dir/ultrasonic"
"${CXX:-g++}" -std=c++11 -Wall -Wextra -Werror -Itests/fakes -Imain tests/main_loop_test.cpp -o "$test_build_dir/course"
"$test_build_dir/course"
"${CXX:-g++}" -std=c++11 -Wall -Wextra -Werror -DTEST_SENSOR_MODE -Itests/fakes -Imain tests/main_loop_test.cpp -o "$test_build_dir/sensor"
"$test_build_dir/sensor"
python3 -m unittest discover -s tests -p 'test_*.py'
