#!/bin/bash
set -e

if [ "$INSIDE_DOCKER" = "true" ]; then
  snapcraft clean
  snapcraft pack --build-for=amd64 --verbosity=verbose
  echo "Running inside Docker container."
else
  # 'sudo' is required independently of the snapcraft version (here 8.x)
  sudo snapcraft clean
  sudo -E snapcraft pack --build-for=amd64 --verbosity=verbose
fi
