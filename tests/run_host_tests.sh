#!/usr/bin/env bash
set -euo pipefail

repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
test_build_dir="$(mktemp -d)"
trap 'rm -rf -- "$test_build_dir"' EXIT
cd -- "$repo_dir"

"${CXX:-g++}" -std=c++11 -Wall -Wextra -Werror -Itests/fakes -Imain \
    tests/fsm_bar_test.cpp main/fsm.cpp -o "$test_build_dir/fsm_bar_test"
"$test_build_dir/fsm_bar_test"

"${CXX:-g++}" -std=c++11 -Wall -Wextra -Werror -Itests/fakes -Imain \
    tests/ultrasonic_test.cpp main/ultrasonic.cpp -o "$test_build_dir/ultrasonic_test"
"$test_build_dir/ultrasonic_test"
