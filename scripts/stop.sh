#!/usr/bin/env bash
docker stop -t 5 "eow_primitive_${RBNX_INSTANCE_NAME:-${1:?which device?}}" >/dev/null 2>&1 || true
