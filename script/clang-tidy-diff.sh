#!/bin/bash
# Run clang-tidy on the lines which were changed since a given commit.
#
# usage: script/clang-tidy-diff.sh <base commit> <build directory>
#
# The build directory has to be configured by CMake with
# -DCMAKE_EXPORT_COMPILE_COMMANDS=ON. The findings are shown as annotations if
# running as a GitHub action. The script fails for the checks which are listed as
# WarningsAsErrors in .clang-tidy or if clang-tidy is not able to process a file.
#
# Meant to be executed by pre-commit, which provides clang-tidy:
#   pre-commit run clang-tidy --hook-stage manual --all-files

set -euo pipefail

if [ $# -ne 2 ]; then
  echo "usage: $0 <base commit> <build directory>" >&2
  exit 2
fi
base=$1
build_dir=$(realpath "$2")
cd "$(git rev-parse --show-toplevel)"

if [ ! -f "${build_dir}/compile_commands.json" ]; then
  echo "${build_dir} does not contain compile_commands.json" >&2
  exit 2
fi

if ! command -v clang-tidy-diff.py > /dev/null; then
  echo "clang-tidy-diff.py not found, please run this script by pre-commit" >&2
  exit 2
fi

# The viewer, its tests, and the Python wrapper require additional dependencies,
# the parser is generated.
changes=$(git diff -U0 --no-color "${base}" -- '*.cpp' '*.h' '*.hpp' \
  ':!g2o/EXTERNAL' ':!g2o/apps/g2o_viewer' ':!unit_test/viewer' ':!python' \
  ':!g2o/examples/interactive_slam/slam_parser/parser')
if [ -z "${changes}" ]; then
  echo "No changes to check"
  exit 0
fi

status=0
output=$(echo "${changes}" | clang-tidy-diff.py -p1 -path "${build_dir}" \
  -j "${JOBS:-2}" -quiet \
  -iregex '.*\.(cpp|h|hpp)' 2>&1) || status=$?
echo "${output}"

# A header is reported once for each file including it. Strip the location of
# the repository to get relative paths.
findings=$(echo "${output}" | grep -E '^[^ ]+:[0-9]+:[0-9]+: (warning|error): ' |
  sed "s~^${PWD}/~~" | sort -u | sort -s -t: -k1,1 -k2,2n -k3,3n) || true
count=0
[ -n "${findings}" ] && count=$(echo "${findings}" | wc -l)
echo "clang-tidy: ${count} findings on the changed lines"

if [ "${GITHUB_ACTIONS:-}" = "true" ]; then
  echo "${findings}" | sed -nE \
    's~^([^:]+):([0-9]+):([0-9]+): (warning|error): (.*)$~::\4 file=\1,line=\2,col=\3::\5~p'
fi
# GitHub limits the number of annotations, the summary contains all of them
if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then
  {
    echo "### clang-tidy: ${count} findings on the changed lines"
    echo '```'
    echo "${findings}"
    echo '```'
  } >> "${GITHUB_STEP_SUMMARY}"
fi
exit ${status}
