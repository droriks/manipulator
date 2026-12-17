#!/bin/bash
DEV=/dev/video2

# turn off automatic modes first
v4l2-ctl -d $DEV -c auto_exposure=1
v4l2-ctl -d $DEV -c exposure_dynamic_framerate=0
v4l2-ctl -d $DEV -c white_balance_automatic=0
v4l2-ctl -d $DEV -c focus_automatic_continuous=0
sleep 0.5

# nudge each value so the camera actually receives it
v4l2-ctl -d $DEV -c exposure_time_absolute=84
v4l2-ctl -d $DEV -c exposure_time_absolute=83
v4l2-ctl -d $DEV -c gain=36
v4l2-ctl -d $DEV -c gain=35
v4l2-ctl -d $DEV -c white_balance_temperature=4001
v4l2-ctl -d $DEV -c white_balance_temperature=4000
v4l2-ctl -d $DEV -c focus_absolute=5
v4l2-ctl -d $DEV -c focus_absolute=0

