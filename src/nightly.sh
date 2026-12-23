#!/bin/bash
# full clash check of the line: every region, every 0.2 s of the 41 s cycle, on a frozen copy of src/. usage: nightly.sh OUTDIR [offset] [region ...]
O=$1; OFF=${2:-0.05}; shift 2; mkdir -p $O; S=$O/src; [ -d $S ] || { cp -r "$(dirname "$0")" $S; sed -i "s#/home/claude/scripts#$S#" $S/sweep_box.py; }
cd $S
declare -A R=( [mainB]="builder -2300 1000 -700 700" [mainT]="tug -2300 1000 -700 700" [toolB]="builder -4300 -1750 -700 1700" [toolT]="tug -4300 -1750 -700 1700"
 [tpB]="builder -7500 -3300 -700 1100" [tpT]="tug -7500 -3300 -700 1100" [kitA]="builder 300 3500 0 4900" [kitB]="builder 300 3500 -4900 0"
 [unitA]="builder -2100 -1200 900 6000" [unitB]="builder -2100 -1200 -6000 -900" [chA]="builder -2100 -1200 4900 8200" [chB]="builder -2100 -1200 -8200 -4900"
 [leadA]="builder -1200 1000 600 5000" [leadB]="builder -1200 1000 -5000 -600" [armP]="placer -6900 -3000 -900 1100" [armL]="lifter -6900 -3000 -900 1100" [sidP]="placer -6900 -3000 -4300 -800" [toolP]="placer -4300 -1750 -700 1700" [toolL]="lifter -4300 -1750 -700 1700" [port]="builder 700 3000 -700 700" )
for k in ${@:-kitA chA mainB tpT toolB leadA port kitB unitB chB mainT toolT tpB leadB unitA armP toolP sidP armL toolL}; do
  case $k in unitB|chB|kitB|leadB|mainT|toolT|tpB|armL|sidP|toolL) ST=1.0; N=41;; *) ST=0.2; N=205;; esac          # mirrored side / same machine with the other tool: coarse
  for a in $(seq 0 60 $N); do e=$((a+60 > N ? N : a+60)); [ $a -lt $e ] && python3 sweep_box.py ${R[$k]} $(python3 -c "print(*[round(x*$ST+$OFF,2) for x in range($a,$e)])") >> $O/$k.txt 2>&1; done; done; echo done > $O/done
