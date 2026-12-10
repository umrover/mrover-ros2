#!/bin/bash

if (( $# < 2 )); then
    echo "Usage: science-transfer <local-directory-path> <remote-address>"
    echo "Will put the contents of <local-directory-path> into <remote-address>:~/science_transfer_<year-month-day_hour-min-sec>"
    exit 1
fi

FOLDER=~/Desktop/science_transfer_$(date +%Y-%m-%d_%H-%M-%S)

rsync "$1" "$2":"$FOLDER"
