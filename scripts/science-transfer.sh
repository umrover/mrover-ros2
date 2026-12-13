#!/bin/bash

if (( $# < 3 )); then
    echo "Usage: science-transfer <local-directory-path> <remote-address> <remote-directory-path>"
    echo "Will put the contents of <local-directory-path> into <remote-address>:<remote-directory-path>/science_transfer_<year-month-day_hour-min-sec>"
    exit 1
fi

SOURCE_FILE="$1"

if [[ "${SOURCE_FILE: -1}" != "/" ]]; then
    SOURCE_FILE+="/"
fi

rsync -a "$SOURCE_FILE" "$2":"$3"/science_transfer_"$(date +%Y-%m-%d_%H-%M-%S)"
