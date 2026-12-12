#!/bin/bash
pkill -f t265_jetson.py && sleep 4
if [ "$1" = "stop" ]; then echo zatrzymano; exit 0; fi
setsid nohup python3 -u ~/t265_jetson.py "$@" > ~/t265_jetson.log 2>&1 < /dev/null &
sleep 6; tail -n 5 ~/t265_jetson.log
