#!/bin/bash
# Run clang-tidy on the lines which were changed since a given commit.
#
# usage: script/clang-tidy-diff.sh <base commit> <build directory>
#
# The build directory has to be configured by CMake with
# -DCMAKE_EXPORT_COMPILE_COMMANDS=ON. Warnings do not result in a failure, but
# are shown as annotations if running as a Github action. The script fails if
# clang-tidy is not able to process a file.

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

# The name of the script contains the version, take the latest
tidy_diff=$(find /usr/bin -name 'clang-tidy-diff-*.py' | sort -V | tail -n 1)
if [ -z "${tidy_diff}" ]; then
  echo "clang-tidy-diff not found, please install clang-tidy" >&2
  exit 2
fi
version=$(basename "${tidy_diff}" .py)
version=${version##*-}

# The viewer and the Python wrapper require additional dependencies
changes=$(git diff -U0 --no-color "${base}" -- '*.cpp' '*.h' '*.hpp' \
  ':!g2o/EXTERNAL' ':!g2o/apps/g2o_viewer' ':!python')
if [ -z "${changes}" ]; then
  echo "No changes to check"
  exit 0
fi

status=0
output=$(echo "${changes}" | "${tidy_diff}" -p1 -path "${build_dir}" \
  -clang-tidy-binary "clang-tidy-${version}" -j "${JOBS:-2}" -quiet \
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
