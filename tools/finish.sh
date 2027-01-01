#!/usr/bin/env bash
# Puts music under the recorded films: bash tools/finish.sh <folder with film/ and music/> [names]
# SOUND_ONLY=1 keeps the picture of media/<name>.mp4 as it is and only mixes the sound again.
# The first film gets a 3 second opening, tools/films/opening-ai.mp4. It was made with AI from a render of the model and says so.
# Needs: pip install imageio-ffmpeg
set -e
cd "$(dirname "$0")/.."
FF=$(python -c "import imageio_ffmpeg; print(imageio_ffmpeg.get_ffmpeg_exe())")
work=$1; shift
long() { { "$FF" -i "$1" 2>&1 || true; } | sed -n 's/.*Duration: \([0-9:.]*\),.*/\1/p' | awk -F: '{print $1*3600+$2*60+$3}'; }
peak() { "$FF" -hide_banner -nostats -i "$1" -map 0:a -af ebur128=peak=true -f null - 2>&1 | awk '/Peak:/{p=$2} END{print p}'; }
for f in ${@:-save machine play learn}; do
  film="$work/film/$f.mp4"
  picture="-c:v libx264 -preset slow -crf 20 -maxrate 2500k -bufsize 5000k -pix_fmt yuv420p"
  if [ -n "${SOUND_ONLY:-}" ]; then
    film="media/$f.mp4"; picture="-c:v copy"
  elif [ "$f" = save ]; then
    "$FF" -y -loglevel error -ss 0.7 -t 3 -i tools/films/opening-ai.mp4 -ss 0.4 -i "$film" -filter_complex \
      "[0:v]scale=1920:1080:flags=lanczos,unsharp=5:5:0.5,noise=alls=5:allf=t,fps=30,drawtext=fontfile='C\:/Windows/Fonts/seguisb.ttf':text='AI-generated clip':fontsize=46:fontcolor=white:x=88:y=h-128:box=1:boxcolor=black@0.82:boxborderw=20,format=yuv420p,settb=AVTB[a];[1:v]fps=30,format=yuv420p,settb=AVTB[b];[a][b]xfade=transition=fade:duration=0.4:offset=2.6[v]" \
      -map "[v]" -c:v libx264 -preset fast -crf 12 "$work/film/save-opened.mp4"
    film="$work/film/save-opened.mp4"
  fi
  d=$(long "$film")
  # The limiter works at 192 kHz so that it also sees peaks between the samples. Noise substitution and intensity stereo
  # of FFmpeg's AAC add spikes of up to 6 dB, so both are off. AAC still adds a little, so the finished
  # file is measured, and the limit goes down until the true peak is at -1 dB or below.
  for limit in 0.75 0.68 0.62 0.56 0.50 none; do
    if [ $limit = none ]; then echo "$f is still too loud"; exit 1; fi
    "$FF" -y -loglevel error -i "$film" -i "$work/music/$f.wav" -map 0:v -map 1:a -t "$d" \
      -af "afade=t=out:st=$(awk "BEGIN{print $d-1.2}"):d=1.2,aresample=192000,alimiter=limit=$limit:attack=3:release=80:level=false,aresample=48000" \
      $picture -c:a aac -b:a 192k -aac_pns 0 -aac_is 0 -movflags +faststart "$work/film/$f-mixed.mp4"
    p=$(peak "$work/film/$f-mixed.mp4")
    if awk "BEGIN{exit !($p <= -1)}"; then break; fi
    # The picture is ready now, only the sound has to be made again
    mv "$work/film/$f-mixed.mp4" "$work/film/$f-picture.mp4"; film="$work/film/$f-picture.mp4"; picture="-c:v copy"
  done
  mv "$work/film/$f-mixed.mp4" "media/$f.mp4"
  echo "$f $d s, true peak $p dB, limit $limit"
done
