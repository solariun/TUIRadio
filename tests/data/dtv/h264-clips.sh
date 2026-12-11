#!/bin/sh
# Makes the H.264 Main / High test clips (h264_<name>.264) and their
# references (h264_<name>.md5: ffmpeg's framemd5 of the decoded pictures, one
# MD5 per picture in output order), as tests/test_dtv.cpp reads them.
# Needs x264 and ffmpeg; the "vt" clip needs macOS (VideoToolbox, a second,
# independent encoder; its bytes differ from run to run, its pictures do
# not).  Run from tests/data/dtv; sources are scratch files.
set -e
mk() { # name width height frames ffmpeg-filter x264-arguments...
  name=$1; w=$2; h=$3; n=$4; vf=$5; shift 5
  ffmpeg -loglevel error -y -f lavfi -i "testsrc2=size=${w}x${h}:rate=25" -vf "$vf" -frames:v $n -pix_fmt yuv420p -f yuv4mpegpipe src_$name.y4m
  x264 --quiet --threads 1 --no-progress "$@" -o h264_$name.264 src_$name.y4m
  rm -f src_$name.y4m
  ref $name
}
ref() {
  ffmpeg -loglevel error -threads 1 -i h264_$1.264 -f framemd5 - | grep -v '^#' | awk -F, '{gsub(/ /,"",$6); print $6}' > h264_$1.md5
}
mk main_p 320 240 24 null --profile main --bframes 0 --crf 30 --ref 3 --keyint 12
mk main_b 320 240 30 null --profile main --bframes 3 --b-pyramid normal --direct spatial --crf 30 --ref 4 --keyint 30
mk temporal 320 240 24 null --profile main --bframes 2 --b-pyramid none --direct temporal --crf 30 --ref 3
mk high8x8 320 240 24 null --profile high --8x8dct --partitions all --bframes 2 --crf 28 --ref 3
mk weighted 320 240 30 "fade=in:0:15,fade=out:18:12" --profile high --weightp 2 --weightb --bframes 3 --b-pyramid normal --crf 30
mk cqm 320 240 20 null --profile high --cqm jvt --bframes 2 --crf 30
mk cqmfile 320 240 20 null --profile high --cqmfile h264_cqmfile.cfg --bframes 2 --crf 30
mk slices 320 240 20 null --profile high --slices 4 --bframes 2 --crf 30
mk cavlc_b 320 240 24 null --profile main --no-cabac --bframes 3 --b-pyramid normal --crf 30 --ref 3
mk cavlc_high 320 240 20 null --profile high --no-cabac --8x8dct --bframes 2 --crf 28
mk crop 202 134 20 null --profile high --bframes 2 --crf 28
mk datv 320 240 20 null --profile high --preset veryfast --tune zerolatency --bframes 0 --8x8dct --crf 30 --keyint 10
mk interlaced 320 240 6 null --profile high --interlaced --bframes 0 --crf 30
rm -f h264_interlaced.md5  # refused: no reference needed
ffmpeg -loglevel error -y -f lavfi -i "testsrc2=size=320x240:rate=25" -frames:v 16 -c:v h264_videotoolbox -profile:v high -b:v 250k -bf 2 vt.mp4
ffmpeg -loglevel error -y -i vt.mp4 -c copy -bsf:v h264_mp4toannexb -f h264 h264_vt.264
rm -f vt.mp4
ref vt
