#!/bin/bash
DEV=/dev/video2

# turn off automatic modes first
v4l2-ctl -d $DEV -c auto_exposure=1
v4l2-ctl -d $DEV -c exposure_dynamic_framerate=0
v4l2-ctl -d $DEV -c white_balance_automatic=0
v4l2-ctl -d $DEV -c focus_automatic_continuous=0
sleep 0.5

# nudge each value so the camera actually receives it
v4l2-ctl -d $DEV -c exposure_time_absolute=171
v4l2-ctl -d $DEV -c exposure_time_absolute=170
v4l2-ctl -d $DEV -c gain=251
v4l2-ctl -d $DEV -c gain=250
v4l2-ctl -d $DEV -c white_balance_temperature=3701
v4l2-ctl -d $DEV -c white_balance_temperature=3700
v4l2-ctl -d $DEV -c focus_absolute=5
v4l2-ctl -d $DEV -c focus_absolute=0

