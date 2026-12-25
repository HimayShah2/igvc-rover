#!/bin/bash
# usage: run.sh OUTDIR  (competition arm carry with the audit recorder; GUI + screenshots from comp_arm_carry)
OUT=$1; R=/home/himayspc/igvc-wt-armaudit
mkdir -p $OUT
source /opt/ros/jazzy/setup.bash; source $R/install/setup.bash
export ROS_DOMAIN_ID=96 IGVC_TEST_DOMAIN=96 IGVC_GZ_PARTITION=armaudit GZ_PARTITION=armaudit GZ_IP=127.0.0.1
python3 $R/tools/validation/robust/arm_audit/arm_rec.py $OUT > $OUT/rec.log 2>&1 &
REC=$!
python3 $R/tools/validation/robust/comp_arm_carry.py $OUT --period 20 > $OUT/carry.log 2>&1
echo "EXIT $?" >> $OUT/carry.log
kill -INT $REC
