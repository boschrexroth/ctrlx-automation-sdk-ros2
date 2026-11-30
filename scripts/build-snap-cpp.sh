#!/bin/bash
set -e

ROOT_DIR="${ROOT_DIR:-$(git rev-parse --show-toplevel)}"

rm -rf install/
mkdir -p install/app
rm -rf build/
rm -rf log/

# shellcheck source=/dev/null
source "${ROOT_DIR}"/scripts/colcon-build.sh

if [ $? -eq 0 ]
then
    echo " "
else
    exit 1
fi

snapcraft clean
snapcraft pack --build-for=amd64 --verbosity=verbose
