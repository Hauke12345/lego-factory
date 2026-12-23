#!/bin/bash
# full clash check of the line: every region, every 0.2 s of the 41 s cycle, on a frozen copy of src/. usage: nightly.sh OUTDIR [offset] [region ...]
O=$1; OFF=${2:-0.05}; shift 2; mkdir -p $O; S=$O/src; [ -d $S ] || { cp -r "$(dirname "$0")" $S; sed -i "s#/home/claude/scripts#$S#" $S/sweep_box.py; }
cd $S; T() { python3 -c "print(*[round(x*.2+$OFF,2) for x in range($1,$2)])"; }
declare -A R=( [mainB]="builder -2300 1000 -700 700" [mainT]="tug -2300 1000 -700 700" [toolB]="builder -4300 -1750 -500 1700" [toolT]="tug -4300 -1750 -500 1700"
 [tpB]="builder -7500 -3300 -700 700" [tpT]="tug -7500 -3300 -700 700" [kitA]="builder 300 3500 0 4900" [kitB]="builder 300 3500 -4900 0"
 [unitA]="builder -2100 -1200 900 4700" [unitB]="builder -2100 -1200 -4700 -900" [chA]="builder -2100 -1200 3900 6900" [chB]="builder -2100 -1200 -6900 -3900"
 [leadA]="builder -1200 1000 600 5000" [leadB]="builder -1200 1000 -5000 -600" [port]="builder 700 3000 -700 700" )
for k in ${@:-mainB toolB unitA chA tpT kitA mainT toolT unitB chB tpB kitB leadA leadB port}; do
  for a in 0 103; do python3 sweep_box.py ${R[$k]} $(T $a $((a+103 > 205 ? 205 : a+103))) >> $O/$k.txt 2>&1; done; done; echo done > $O/done
