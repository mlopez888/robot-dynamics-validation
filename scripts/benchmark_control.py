#!/usr/bin/env python3
"""Median end-to-end CPU timing of the controlled RK4 CLI."""
import argparse
import json
import platform
import statistics
import subprocess
import time


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("executable")
    parser.add_argument("--steps",type=int,default=20000)
    parser.add_argument("--runs",type=int,default=9)
    parser.add_argument("--warmups",type=int,default=2)
    args=parser.parse_args()
    if args.steps<1 or args.runs<3 or args.warmups<0:
        parser.error("steps >=1, runs >=3, and warmups >=0 are required")
    command=[args.executable,"rk4","1","1","1","1","0.5","0.5",
             "0.08333333333333333","0.08333333333333333","9.81","0.02","0.02",
             "0","0","0","0","20","20","5","5","0.5","0.3",
             "0.2","-0.1","0.1","0.08","2","0.001",str(args.steps)]
    times=[]
    for index in range(args.warmups+args.runs):
        begin=time.perf_counter_ns()
        subprocess.run(command,stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,check=True)
        elapsed=(time.perf_counter_ns()-begin)/1e9
        if index>=args.warmups:
            times.append(elapsed)
    median=statistics.median(times)
    print(json.dumps({"machine":platform.machine(),"system":platform.system(),
                      "workload":"controlled_two_link RK4, CSV to /dev/null",
                      "steps_per_run":args.steps,"runs":args.runs,"warmups":args.warmups,
                      "median_s":median,"min_s":min(times),"max_s":max(times),
                      "median_us_per_step":median*1e6/args.steps},indent=2,sort_keys=True))


if __name__=="__main__":
    main()
