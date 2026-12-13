#!/usr/bin/env bash
set -euo pipefail

readonly MORAI_GRPC_REPOSITORY="https://github.com/MORAI-Autonomous/MORAI-DriveExample_GRPC.git"
readonly MORAI_GRPC_COMMIT="6eafbeb662ce2ed8928cae21b413c0553aaf9cee"
readonly MORAI_GRPC_ROOT="${MORAI_GRPC_EXAMPLE_ROOT:-/tmp/edgenode_morai_grpc_example}"

if [[ ! -d "${MORAI_GRPC_ROOT}/.git" ]]; then
  git clone "${MORAI_GRPC_REPOSITORY}" "${MORAI_GRPC_ROOT}"
fi

if [[ -n "$(git -C "${MORAI_GRPC_ROOT}" status --porcelain)" ]]; then
  echo "Refusing to change dirty MORAI dependency: ${MORAI_GRPC_ROOT}" >&2
  exit 1
fi

git -C "${MORAI_GRPC_ROOT}" fetch origin "${MORAI_GRPC_COMMIT}"
git -C "${MORAI_GRPC_ROOT}" checkout --detach "${MORAI_GRPC_COMMIT}"
echo "MORAI gRPC dependency ready: ${MORAI_GRPC_ROOT}@${MORAI_GRPC_COMMIT}"
